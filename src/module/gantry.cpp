/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/module/gantry.h"

#include <algorithm>
#include <cmath>

namespace hr {
namespace {

constexpr float kTwoPi = 6.283185307179586F;
constexpr std::array<const char*, static_cast<std::size_t>(GantryPhase::None) + 1> kPhaseNames{{
	"raise_all", "raise_front", "raise_rear", "lower_rear", "lower_front", "lower_all",
	"retreat", "zero_raise", "latch_raise", "latch_return", "-"
}};

bool UsesGroup(GantryPhase phase, std::size_t group)
{
	switch (phase) {
	case GantryPhase::RaiseFront:
	case GantryPhase::LowerFront:
		return group == 0U;
	case GantryPhase::RaiseRear:
	case GantryPhase::LowerRear:
		return group == 1U;
	default:
		return true;
	}
}

float Limit(float value, float bound)
{
	return std::clamp(value, -bound, bound);
}

float Elapsed(std::uint64_t now_ns, std::uint64_t then_ns)
{
	return static_cast<float>(now_ns - then_ns) * 1e-9F;
}

bool Fresh(std::uint64_t now_ns, std::uint64_t sample_ns, unsigned int limit_ms)
{
	return sample_ns != 0U && sample_ns <= now_ns &&
	       now_ns - sample_ns <= static_cast<std::uint64_t>(limit_ms) * 1000000ULL;
}

bool Positive(float value)
{
	return std::isfinite(value) && value > 0.0F;
}

const char* ConfigurationError(const GantryConfig& config, const GantrySlots& slots)
{
	std::array<bool, kMaxJoints> used{};
	for (std::size_t slot : slots) {
		if (slot >= used.size() || used[slot]) {
			return "gantry requires two LiftFront and two LiftRear slots";
		}
		used[slot] = true;
	}
	if (!Positive(config.position_kp) || !Positive(config.pair_sync_kp) ||
	    !Positive(config.group_sync_kp) || !Positive(config.sync_speed_limit) ||
	    !Positive(config.speed_limit) || config.sync_speed_limit > config.speed_limit ||
	    !Positive(config.acceleration) || !Positive(config.stop_acceleration) ||
	    !Positive(config.position_tolerance_mm) || !Positive(config.velocity_tolerance_mm_s) ||
	    !Positive(config.sync_slow_mm) || !Positive(config.sync_stop_mm) ||
	    config.position_tolerance_mm >= config.sync_slow_mm ||
	    config.sync_slow_mm >= config.sync_stop_mm ||
	    !Positive(config.settle_s) || !Positive(config.phase_timeout_s) ||
	    config.settle_s >= config.phase_timeout_s || config.support_ms == 0U ||
	    config.support_ms > 10000U || config.feedback_ms == 0U ||
	    config.feedback_ms > wire::kFeedbackTimeoutMs ||
	    !std::isfinite(config.zero_raise_mm) || config.zero_raise_mm < 0.0F) {
		return "invalid gantry motion parameters";
	}
	for (const auto& gains : config.speed_gains) {
		if (!Positive(gains.kp) || !std::isfinite(gains.ki) || gains.ki < 0.0F) {
			return "invalid gantry speed PI gains";
		}
	}
	for (std::size_t i = 0; i < kGantryAxes; ++i) {
		const GantryAxisConfig& axis = config.axes[i];
		if ((axis.direction != -1 && axis.direction != 1) ||
		    !Positive(axis.reduction) || !Positive(axis.mm_per_turn) ||
		    !(std::isfinite(axis.min_mm) && axis.min_mm <= 0.0F &&
		      std::isfinite(axis.max_mm) && axis.max_mm >= 0.0F && axis.min_mm < axis.max_mm) ||
		    !Positive(axis.output_limit) || !(std::fabs(axis.support_bias) < axis.output_limit) ||
		    config.zero_raise_mm > axis.max_mm) {
			return "invalid gantry axis calibration or limits";
		}
		const float scale = axis.mm_per_turn / (kTwoPi * axis.reduction);
		if (!Positive(scale) || !Positive(1.0F / scale)) {
			return "invalid gantry feedback conversion";
		}
		const std::size_t group = i / kGantryGroupAxes;
		for (std::size_t phase = 0; phase < kGantryPhases; ++phase) {
			const float target = config.targets_mm[phase][group];
			if (UsesGroup(static_cast<GantryPhase>(phase), group) &&
			    !(target >= axis.min_mm && target <= axis.max_mm)) {
				return "gantry target unset or outside calibrated travel limits";
			}
		}
	}
	return nullptr;
}

} // namespace

GantryPhase RequestedPhase(GantryRequest request)
{
	switch (request) {
	case GantryRequest::RaiseAll: return GantryPhase::RaiseAll;
	case GantryRequest::RaiseFront: return GantryPhase::RaiseFront;
	case GantryRequest::RaiseRear: return GantryPhase::RaiseRear;
	case GantryRequest::LowerRear: return GantryPhase::LowerRear;
	case GantryRequest::LowerFront: return GantryPhase::LowerFront;
	case GantryRequest::LowerAll: return GantryPhase::LowerAll;
	case GantryRequest::Retreat: return GantryPhase::Retreat;
	default: return GantryPhase::None;
	}
}


const char* GantryPhaseName(GantryPhase phase)
{
	return kPhaseNames.at(static_cast<std::size_t>(phase));
}

const char* GantryStateName(GantryState state)
{
	switch (state) {
	case GantryState::Idle: return "idle";
	case GantryState::Moving: return "moving";
	case GantryState::Stopping: return "stopping";
	case GantryState::Holding: return "holding";
	case GantryState::Disarmed: return "disarmed";
	}
	return "unknown";
}

const char* GantryFaultName(GantryFault fault)
{
	switch (fault) {
	case GantryFault::None: return "-";
	case GantryFault::Stopped: return "stop_requested";
	case GantryFault::PermissionLost: return "motion_permission_lost";
	case GantryFault::Synchronization: return "sync_error";
	case GantryFault::Timeout: return "phase_timeout";
	case GantryFault::Feedback: return "feedback_unavailable";
	case GantryFault::Limit: return "travel_limit";
	}
	return "unknown";
}

Gantry::Gantry(const GantryConfig& config, const GantrySlots& slots)
	: config_(config), slots_(slots)
{
	if (!config_.enabled) {
		status_.request_result = "disabled in GantryConfig";
		return;
	}
	if (const char* error = ConfigurationError(config_, slots_)) {
		status_.request_result = error;
		return;
	}
	status_.configured = true;
	for (std::size_t i = 0; i < kGantryAxes; ++i) {
		const GantryAxisConfig& axis = config_.axes[i];
		scale_[i] = static_cast<float>(axis.direction) * axis.mm_per_turn /
			    (kTwoPi * axis.reduction);
	}
	const auto headroom = [&](std::size_t i) {
		return config_.axes[i].output_limit - std::fabs(config_.axes[i].support_bias);
	};
	for (std::size_t i = 0; i < speed_pi_.size(); ++i) {
		const auto& gains = config_.speed_gains[i];
		const float limit = headroom(i);
		speed_pi_[i].Configure({gains.kp, gains.ki, 0.0F}, limit, limit);
	}
}

bool Gantry::ReadFeedback(const RobotState& robot)
{
	status_.feedback_mask = 0U;
	if (!robot.operational || !robot.link_up)
	{
		return false;
	}
	AxisValues shaft_position{};
	AxisValues position{};
	AxisValues velocity{};
	for (std::size_t i = 0; i < kGantryAxes; ++i) {
		const std::size_t slot = slots_[i];
		if (slot >= robot.joint_count || slot >= robot.joints.size())
		{
			continue;
		}
		const JointState& joint = robot.joints[slot];
		if (!joint.valid || !Fresh(robot.time_ns, joint.feedback_time_ns, config_.feedback_ms) ||
		    !std::isfinite(joint.pos_total_rad) || !std::isfinite(joint.vel_rad_s)) {
			continue;
		}
		shaft_position[i] = joint.pos_total_rad;
		velocity[i] = joint.vel_rad_s * scale_[i];
		position[i] = (shaft_position[i] - zero_rad_[i]) * scale_[i];
		if (!std::isfinite(velocity[i]) || !std::isfinite(position[i])) {
			continue;
		}
		status_.feedback_mask |= 1U << i;
	}
	if (status_.feedback_mask != (1U << kGantryAxes) - 1U) {
		return false;
	}
	shaft_position_ = shaft_position;
	velocity_ = velocity;
	status_.velocity_mm_s = velocity;
	if (status_.zeroed) {
		status_.position_mm = position;
	}
	return true;
}

bool Gantry::Permit(const RobotState& robot, const GantrySupport& support,
		    unsigned int bit) const
{
	return (support.mask & bit) != 0U && Fresh(robot.time_ns, support.received_ns, config_.support_ms);
}

void Gantry::HandleRequest(const RobotState& robot, GantryRequest request,
			   const GantrySupport& support, bool allow_motion,
			   bool feedback_ok)
{
	if (request == GantryRequest::None) {return;}
	if (request == GantryRequest::Stop) 
	{
		if (status_.state == GantryState::Moving)
	    {
			BeginStop(GantryFault::Stopped, robot.time_ns);
		}
		status_.request_result = "stop request processed";
		return;
	} 
	if (request == GantryRequest::Release || request == GantryRequest::Zero) 
	{
		const bool can_release = request == GantryRequest::Release &&
			(status_.state == GantryState::Holding || status_.state == GantryState::Disarmed);
		const bool stopped = std::all_of(velocity_.begin(), velocity_.end(),
			[this](float speed) {return std::fabs(speed) <= config_.velocity_tolerance_mm_s;});
		if (!feedback_ok) {status_.request_result = "rejected: stale or missing gantry feedback";return;}
		if (!stopped) {status_.request_result = "rejected: gantry axes must be stopped";return;}
		if (!Permit(robot, support, kGantryUnloaded)) 
		{status_.request_result = "rejected: support permission missing or stale";return;}
		if (status_.OwnsAxes() && !can_release)
		{
			status_.request_result = "rejected: release only from holding or disarmed";
            return;
		}
		if (request == GantryRequest::Zero)
		{
			zero_rad_ = shaft_position_;
			status_.zeroed = true;
			status_.position_mm.fill(0.0F);
		}/*零点确认--必须保证有反馈，有权限，电机非运行，IDLE状态*/
		status_.state = GantryState::Idle;
		status_.phase = GantryPhase::None;
		status_.fault = GantryFault::None;
		status_.fault_sync_error_mm = 0.0F;
		reference_ = status_.position_mm;
		for (Pid& pi : speed_pi_)
		{
			pi.Reset();
		}
		if (request == GantryRequest::Zero && allow_motion)
		{
			BeginPhase(GantryPhase::ZeroRaise, robot.time_ns);
			status_.request_result = "zero recorded; auto raising";
		}
		else if (request == GantryRequest::Zero)
		{
			zero_raise_pending_ = true;
			status_.request_result = "zero recorded; auto raise waiting for motion enable";
		}
		else
		{
			zero_raise_pending_ = false;
			status_.request_result = "released";
		}
		return;
	}
	/*--电机运行命令--*/
	const bool retreat = request == GantryRequest::Retreat;/*回撤*/
	const bool idle = status_.state == GantryState::Idle;/*电机空闲*/
	const bool disarmed = status_.state == GantryState::Disarmed;/*遥控上电*/
	const bool can_move_from_hold = (status_.state == GantryState::Holding || disarmed) &&
		(status_.fault == GantryFault::None || retreat);/*可运行标志*/
		/*运行许可 状态正常确认*/
	if (!allow_motion || !feedback_ok || !status_.zeroed) 
	{
		status_.request_result = "rejected: start needs zero, fresh feedback and motion enable";
		return;
	}
	   /*可运行确认*/
	if (!(idle || can_move_from_hold)) 
	{
		status_.request_result = (status_.state == GantryState::Holding || disarmed) ?
			"rejected: fault is latched; retreat or release required" :
			"rejected: gantry is moving or stopping";
		return;
	}
	/*--无错误后获得request--*/
	const GantryPhase phase = RequestedPhase(request);
	if (phase == GantryPhase::None) {
		status_.request_result = "rejected: unknown motion command";
		return;
	}
	if (retreat && (!Permit(robot, support, kGantryRetreatPermit) ||
	    ((idle || disarmed) && !Permit(robot, support, kGantryUnloaded)))) {
		status_.request_result = "rejected: retreat needs live support permission";
		return;
	}
	if (!WithinLimits() ||
	    std::fabs(status_.position_mm[0] - status_.position_mm[1]) >= config_.sync_stop_mm ||
	    std::fabs(status_.position_mm[2] - status_.position_mm[3]) >= config_.sync_stop_mm) {
		status_.request_result = "rejected: check travel limits or pair alignment";
		return;
	}
	if (idle || disarmed) 
	{
		if (std::any_of(velocity_.begin(), velocity_.end(), [this](float speed)
		 {return std::fabs(speed) > config_.velocity_tolerance_mm_s;}))
		{
			status_.request_result = "rejected: starting axes must be stopped";
			return;
		}
		reference_ = status_.position_mm;
	}
	status_.fault = GantryFault::None;
	status_.fault_sync_error_mm = 0.0F;
	BeginPhase(phase, robot.time_ns);
	status_.request_result = "accepted";
}

void Gantry::BeginPhase(GantryPhase phase, std::uint64_t now_ns)
{
	const std::array<float, 2> pose = phase == GantryPhase::ZeroRaise
		? std::array<float, 2>{{config_.zero_raise_mm, config_.zero_raise_mm}}
		: config_.targets_mm[static_cast<std::size_t>(phase)];
	for (std::size_t i = 0; i < kGantryAxes; ++i)
	{
		const std::size_t group = i / kGantryGroupAxes;
		target_[i] = UsesGroup(phase, group) ? pose[group] : reference_[i];
	}
	BeginTrajectory(phase, now_ns);
}

void Gantry::SetLatchRaised(bool raised, std::uint64_t now_ns)
{
	const bool lifting = status_.phase == GantryPhase::LatchRaise;
	const bool adjusting = lifting || status_.phase == GantryPhase::LatchReturn;
	if (!status_.zeroed || status_.fault != GantryFault::None || raised == lifting ||
	    (status_.state != GantryState::Holding && !(adjusting && status_.state == GantryState::Moving)))
		return;

	// Preserve each axis's commanded height even if feedback is still settling.
	if (!adjusting) latch_base_ = reference_;
	AxisValues goal = latch_base_;
	if (raised) {
		if (!Positive(config_.latch_raise_mm)) return;
		for (std::size_t i = 0; i < kGantryAxes; ++i) {
			goal[i] += config_.latch_raise_mm;
			if (goal[i] > config_.axes[i].max_mm || goal[i] < config_.axes[i].min_mm) {
				status_.request_result = "latch lift outside travel limits";
				return;
			}
		}
	}
	target_ = goal;
	BeginTrajectory(raised ? GantryPhase::LatchRaise : GantryPhase::LatchReturn, now_ns);
}

void Gantry::BeginTrajectory(GantryPhase phase, std::uint64_t now_ns)
{
	zero_raise_pending_ = false;
	status_.phase = phase;
	status_.state = GantryState::Moving;
	phase_started_ns_ = now_ns;
	progress_mm_ = 0.0F;
	progress_speed_ = 0.0F;
	distance_ = 0.0F;
	phase_start_ = reference_;

	for (std::size_t i = 0; i < kGantryAxes; ++i) {
		distance_ = std::max(distance_, std::fabs(target_[i] - phase_start_[i]));
	}
}

void Gantry::BeginStop(GantryFault fault, std::uint64_t now_ns)
{
	status_.fault = fault;
	status_.fault_sync_error_mm = status_.sync_error_mm;
	status_.state = GantryState::Stopping;
	phase_started_ns_ = now_ns;
	reference_ = status_.position_mm;
	for (std::size_t i = 0; i < kGantryAxes; ++i) 
	{
		reference_speed_[i] = Limit(velocity_[i], config_.speed_limit);
	}
}

void Gantry::AdvanceTrajectory(float dt)
{
	const float remaining = std::max(0.0F, distance_ - progress_mm_);
	const float braking_speed = std::sqrt(2.0F * config_.acceleration * remaining);
	const float max_speed = status_.sync_error_mm >= config_.sync_slow_mm
	                 ? 0.5F * config_.speed_limit : config_.speed_limit;
	const float needed = std::min(max_speed, braking_speed);
	progress_speed_ += Limit(needed - progress_speed_, config_.acceleration * dt);
	progress_mm_ = std::min(distance_, progress_mm_ + progress_speed_ * dt);
	if (progress_mm_ >= distance_) 
	{
		progress_speed_ = 0.0F;
		reference_ = target_;
		reference_speed_.fill(0.0F);
		return;
	}
	for (std::size_t i = 0; i < kGantryAxes; ++i) 
	{
		const float ratio = (target_[i] - phase_start_[i]) / distance_;
		reference_[i] = phase_start_[i] + ratio * progress_mm_;
		reference_speed_[i] = ratio * progress_speed_;
	}
}

void Gantry::AdvanceStop(float dt)
{
	for (std::size_t i = 0; i < kGantryAxes; ++i) {
		const float old_speed = reference_speed_[i];
		reference_speed_[i] -= Limit(old_speed, config_.stop_acceleration * dt);
		const auto& axis = config_.axes[i];
		const float next = reference_[i] + 0.5F * (old_speed + reference_speed_[i]) * dt;
		reference_[i] = std::clamp(next, axis.min_mm, axis.max_mm);
		if (reference_[i] != next) {
			reference_speed_[i] = 0.0F;
		}
	}
	const bool reference_stopped = std::all_of(reference_speed_.begin(), reference_speed_.end(),
		[](float speed) { return speed == 0.0F; });
	const bool motors_stopped = std::all_of(velocity_.begin(), velocity_.end(),
		[this](float speed) { return std::fabs(speed) <= config_.velocity_tolerance_mm_s; });
	if (reference_stopped && motors_stopped) {
		status_.state = GantryState::Holding;
	}
}

float Gantry::SyncError() const
{
	const auto& x = status_.position_mm;
	const float front = x[0] - x[1];
	const float rear = x[2] - x[3];
	float error = std::max(std::fabs(front), std::fabs(rear));
	if (status_.state == GantryState::Moving) {
		const float separation_error =
			0.5F * ((x[0] + x[1] - x[2] - x[3]) -(reference_[0] + reference_[1] - reference_[2] - reference_[3]));
		error = std::max(error, std::fabs(separation_error));
	}
	return error;
}

bool Gantry::WithinLimits() const
{
	for (std::size_t i = 0; i < kGantryAxes; ++i) {
		if (status_.position_mm[i] < config_.axes[i].min_mm ||
		    status_.position_mm[i] > config_.axes[i].max_mm) {
			return false;
		}
	}
	return true;
}

void Gantry::WriteOutput(float dt, MotorOutput& output)
{
	AxisValues error{};
	for (std::size_t i = 0; i < kGantryAxes; ++i) {error[i] = reference_[i] - status_.position_mm[i];}
	/*组误差*/
	const std::array<float, 2> group_error{{0.5F * (error[0] + error[1]), 0.5F * (error[2] + error[3])}}; 
	/*前后误差*/
	const float mean_error = 0.5F * (group_error[0] + group_error[1]);
	const bool moving = status_.state == GantryState::Moving;
	const bool all = moving && UsesGroup(status_.phase, 0U) && UsesGroup(status_.phase, 1U);
	const auto at_limit = [&](std::size_t i, float speed) {
		const auto& axis = config_.axes[i];
		return (status_.position_mm[i] <= axis.min_mm && speed < 0.0F) ||
		       (status_.position_mm[i] >= axis.max_mm && speed > 0.0F);
	};
	output.enable = true;
	for (std::size_t i = 0; i < kGantryAxes; ++i)
	{
		const auto& axis = config_.axes[i];
		const std::size_t group = i / kGantryGroupAxes;
		float correction = config_.position_kp * error[i];
		if (moving && UsesGroup(status_.phase, group)) {
			const float pair = config_.pair_sync_kp * (error[i] - group_error[group]);/*组误差设速*/
			const float cross = all ? config_.group_sync_kp * (group_error[group] - mean_error) : 0.0F;/*前后误差射速*/
			correction = config_.position_kp * (all ? mean_error : group_error[group]) +
				Limit(pair + cross, config_.sync_speed_limit);
		}
		float speed = Limit(reference_speed_[i] + correction, config_.speed_limit);
		if (at_limit(i, speed)) {speed = 0.0F;}
		const float drive = speed_pi_[i].Step(speed / scale_[i], velocity_[i] / scale_[i], dt);
		output.command[slots_[i]] = Limit(drive + axis.direction * axis.support_bias, axis.output_limit);
	}
}

void Gantry::Update(const RobotState& robot, GantryRequest request,
const GantrySupport& support, bool allow_motion, MotorOutput& output, bool startup_zero)
{
	output = {};
	output.command_count = robot.joint_count;
	if (!status_.configured) {return;}

	const float dt = last_step_ns_ != 0U ? Elapsed(robot.time_ns, last_step_ns_) : robot.dt_s;
	last_step_ns_ = robot.time_ns;
	const bool feedback_ok = ReadFeedback(robot) && std::isfinite(dt) && dt > 0.0F && dt <= 0.001F * static_cast<float>(config_.feedback_ms);

	if (!feedback_ok)
	{
		status_.zeroed = false;
		zero_raise_pending_ = false;
		if (status_.OwnsAxes()) 
		{
			if (status_.state != GantryState::Disarmed) 
			{
				status_.state = GantryState::Holding;
			}
			status_.fault = GantryFault::Feedback;
		}
	}

	if (!robot.robot_enabled && status_.OwnsAxes() && status_.state != GantryState::Disarmed) 
	{
		status_.state = GantryState::Disarmed;
		status_.phase = GantryPhase::None;
		for (Pid& pi : speed_pi_) {pi.Reset();}
	}

	// Only a lost receiver requests a new lift. Releasing the stop switch
	// alone must not restart a disarmed gantry.
	if (startup_zero && status_.state == GantryState::Disarmed &&
	    !robot.remote.valid && status_.zeroed && status_.fault == GantryFault::None) {
		zero_raise_pending_ = true;
		zero_stable_s_ = 0.0F;
		status_.request_result = "remote lost; waiting for reconnect";
	}

	if (startup_zero && !startup_zero_recorded_ && !status_.OwnsAxes()) {
		const bool stationary = feedback_ok && std::all_of(velocity_.begin(), velocity_.end(),
			[this](float v) { return std::fabs(v) <= config_.velocity_tolerance_mm_s; });
		zero_stable_s_ = stationary ? zero_stable_s_ + dt : 0.0F;
		if (zero_stable_s_ >= config_.settle_s) {
			zero_rad_ = shaft_position_;
			status_.position_mm.fill(0.0F);
			status_.zeroed = true;
			startup_zero_recorded_ = true;
			reference_ = status_.position_mm;
			for (Pid& pi : speed_pi_) {pi.Reset();}
			if (allow_motion && robot.robot_enabled) {
				status_.fault = GantryFault::None;
				status_.fault_sync_error_mm = 0.0F;
				BeginPhase(GantryPhase::ZeroRaise, robot.time_ns);
				status_.request_result = "startup zero recorded; auto raising";
			} else {
				zero_raise_pending_ = true;
				status_.request_result = "startup zero recorded; auto raise waiting for motion enable";
			}
		}
	}

	HandleRequest(robot, request, support, allow_motion && robot.robot_enabled, feedback_ok);

	const bool reconnect = status_.state == GantryState::Disarmed && startup_zero;
	const bool ready = zero_raise_pending_ && status_.zeroed && feedback_ok &&
		allow_motion && robot.robot_enabled && status_.fault == GantryFault::None &&
		std::all_of(velocity_.begin(), velocity_.end(),
			[this](float speed) { return std::fabs(speed) <= config_.velocity_tolerance_mm_s; });
	if (reconnect && zero_raise_pending_) {
		zero_stable_s_ = ready && robot.remote.valid && !robot.remote.stop
			? zero_stable_s_ + dt : 0.0F;
		if (zero_stable_s_ < config_.settle_s) return;

		// Never retract a raised stair support automatically on reconnect.
		const float max_height = config_.zero_raise_mm + config_.position_tolerance_mm;
		const bool elevated = std::any_of(status_.position_mm.begin(), status_.position_mm.end(),
			[max_height](float mm) { return mm > max_height; });
		if (elevated || !WithinLimits() ||
		    std::fabs(status_.position_mm[0] - status_.position_mm[1]) >= config_.sync_stop_mm ||
		    std::fabs(status_.position_mm[2] - status_.position_mm[3]) >= config_.sync_stop_mm) {
			zero_raise_pending_ = false;
			status_.request_result = "reconnect raise blocked: check height and alignment";
			return;
		}
	}
	if (ready && (status_.state == GantryState::Idle || reconnect)) {
		status_.fault_sync_error_mm = 0.0F;
		reference_ = status_.position_mm;
		for (Pid& pi : speed_pi_) {pi.Reset();}
		BeginPhase(GantryPhase::ZeroRaise, robot.time_ns);
		status_.request_result = reconnect ? "remote restored; auto raising" : "zero recorded; auto raising";
	}

	if (!status_.CanOutput())
    {
		return;
	}

	status_.sync_error_mm = SyncError();//前后左右误差同步计算
	if (status_.state == GantryState::Moving) {
		const bool retreat_permission_lost = status_.phase == GantryPhase::Retreat &&
			!Permit(robot, support, kGantryRetreatPermit);
		if (!allow_motion || retreat_permission_lost) {
			BeginStop(GantryFault::PermissionLost, robot.time_ns);
		} else if (!WithinLimits()) {
			BeginStop(GantryFault::Limit, robot.time_ns);
		} else if (status_.sync_error_mm >= config_.sync_stop_mm) {
			BeginStop(GantryFault::Synchronization, robot.time_ns);
		} else if (Elapsed(robot.time_ns, phase_started_ns_) >= config_.phase_timeout_s) {
			float position_error = 0.0F;
			float velocity = 0.0F;
			for (std::size_t i = 0; i < kGantryAxes; ++i) {
				position_error = std::max(position_error,
					std::fabs(target_[i] - status_.position_mm[i]));
				velocity = std::max(velocity, std::fabs(velocity_[i]));
			}
			status_.fault_position_error_mm = position_error;
			status_.fault_velocity_mm_s = velocity;
			BeginStop(GantryFault::Timeout, robot.time_ns);
		}
	} else if (status_.state == GantryState::Holding && status_.fault == GantryFault::None &&
		   std::fabs(status_.position_mm[2] - status_.position_mm[3]) >= config_.sync_stop_mm) {
		// Holding can still drive toward the final target after the trajectory ends.
		BeginStop(GantryFault::Synchronization, robot.time_ns);
	}
	if (status_.state == GantryState::Moving) {
		AdvanceTrajectory(dt);
		bool at_target = progress_mm_ >= distance_;
		// 下放后腿到位后底盘才可继续后退。
		const std::size_t arrival_axes = (status_.phase == GantryPhase::ZeroRaise ||
			status_.phase == GantryPhase::LatchRaise || status_.phase == GantryPhase::LatchReturn ||
			status_.phase == GantryPhase::LowerRear || status_.phase == GantryPhase::LowerAll)
			? kGantryAxes : kGantryGroupAxes;
		for (std::size_t i = 0; at_target && i < arrival_axes; ++i) {
			at_target = std::fabs(target_[i] - status_.position_mm[i]) <= config_.position_tolerance_mm;
		}
		if (at_target) {
			status_.state = GantryState::Holding;
		}
	} else if (status_.state == GantryState::Stopping) {
		AdvanceStop(dt);
		if (Elapsed(robot.time_ns, phase_started_ns_) >= config_.phase_timeout_s) {
			reference_speed_.fill(0.0F);
			status_.state = GantryState::Holding;
		}
	}
	WriteOutput(dt, output);
}

} // namespace hr
