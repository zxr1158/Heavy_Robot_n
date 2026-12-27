/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/control/robot_control.h"

#include <algorithm>
#include <cmath>

#include "heavy_robot/algorithm/mecanum.h"

namespace {

/* Stands in when the slave reports no yaw joint: invalid, so no torque. */
constexpr hr::JointState kNoMotor{};

} // namespace

namespace hr {

RobotControl::RobotControl(const RobotControlConfig& config,
			   const MotorRole* roles, std::size_t role_count)
{
	Configure(config, roles, role_count);
}

void RobotControl::Configure(const RobotControlConfig& config,
			     const MotorRole* roles, std::size_t role_count)
{
	config_ = config;
	const float rear_limit = std::min(config_.stair_rear_limit_a, config_.wheel_current_limit_a);
	for (auto& pid : stair_rear_pid_) {
		pid.Configure(config_.wheel_speed, rear_limit, config_.wheel_integral_limit_a);
	}
	task_.Configure(config_.remote);
	chassis_.Configure(config_.chassis);
	gimbal_.Configure(config_.gimbal);
	trigger_.Configure(config_.trigger);
	follow_.Configure(config_.follow);
	for (Pid& pid : wheel_pid_) 
	{
	pid.Configure(config_.wheel_speed, config_.wheel_current_limit_a,config_.wheel_integral_limit_a);
	}

	/*
	 * Resolve the board's slot table once. Wheels use chassis-wheel order,
	 * and each gantry group uses left-to-right role order.
	 */
	roles_ = {};
	role_count_ = std::min(role_count, roles_.size());
	wheel_slots_.fill(kNoSlot);
	wheel_count_ = 0U;
	gimbal_slot_ = kNoSlot;
	trigger_slot_ = kNoSlot;
	GantrySlots gantry_slots{};
	gantry_slots.fill(kNoSlot);
	std::array<std::size_t, 2> gantry_counts{};
	if (roles != nullptr) {
		for (std::size_t i = 0U; i < role_count_; ++i)
		{
			roles_[i] = roles[i];
			if (roles[i] == MotorRole::GimbalYaw &&
			    gimbal_slot_ == kNoSlot) {
				gimbal_slot_ = i;
			}
			if (roles[i] == MotorRole::Trigger &&
			    trigger_slot_ == kNoSlot) {
				trigger_slot_ = i;
			}
			if (roles[i] == MotorRole::ChassisWheel &&
			    wheel_count_ < wheel_slots_.size()) {
				wheel_slots_[wheel_count_++] = i;
			}
			if (IsGantryMotor(roles[i])) {
				const std::size_t group = roles[i] == MotorRole::LiftFront ? 0U : 1U;
				const std::size_t index = gantry_counts[group]++;
				if (index < kGantryGroupAxes) {
					gantry_slots[group * kGantryGroupAxes + index] = i;
				}
			}
		}
	}
	if (gantry_counts[0] != kGantryGroupAxes || gantry_counts[1] != kGantryGroupAxes) {
		gantry_slots.fill(kNoSlot);
	}
	latch_.Configure(config_.latch, roles_.data(), role_count_);
	slide_.Configure(config_.slide, roles_.data(), role_count_);
	gantry_ = Gantry(config_.gantry, gantry_slots);
	lift_slots_ = gantry_slots;
	search_ = {};
	next_stair_up_ = true;
	stair_active_ = false;
	switch_released_ = false;
	wheels_coasting_ = false;
	holding_since_ns_.reset();
	Reset();
}

void RobotControl::SetVisionYawTarget(float yaw_rad, bool valid)
{
	gimbal_.SetVisionTarget(yaw_rad, valid);
}

void RobotControl::SetVisionMode(std::uint8_t mode)
{
	requested_vision_mode_.store(mode <= 2U ? mode : 0U,
				     std::memory_order_relaxed);
	vision_mode_seq_.fetch_add(1U, std::memory_order_release);
}

std::int8_t RobotControl::VisionMode(float dt_s)
{
	const std::uint32_t seq =
		vision_mode_seq_.load(std::memory_order_acquire);
	if (seq != vision_mode_seq_seen_) {
		vision_mode_seq_seen_ = seq;
		vision_mode_age_s_ = 0.0F;
		vision_mode_active_ = requested_vision_mode_.load(
			std::memory_order_relaxed);
		vision_mode_fresh_ = true;
	} else {
		vision_mode_age_s_ += dt_s;
	}
	const float timeout = config_.gimbal.vision_timeout_s;
	if (!(timeout > 0.0F) || vision_mode_age_s_ > timeout) {
		vision_mode_active_ = 0U;
		vision_mode_fresh_ = false;
	}
	return vision_mode_fresh_
		? static_cast<std::int8_t>(vision_mode_active_) : -1;
}

void RobotControl::Reset()
{
	task_.Reset();
	ResetMotion();
}

void RobotControl::ResetMotion()
{
	chassis_.Reset();
	slide_.Reset();
	latch_.Reset();
	gimbal_.Stop();
	trigger_.Reset();
	for (Pid& pid : wheel_pid_) 
	{
		pid.Reset();
	}
	targets_ = TaskOutput{};
	wheels_ = WheelTarget{};
	gimbal_torque_ = 0.0F;
	trigger_active_ = false;
	vision_mode_seq_seen_ = vision_mode_seq_.load(std::memory_order_acquire);
	vision_mode_age_s_ = 0.0F;
	vision_mode_active_ = 0U;
	vision_mode_fresh_ = false;
	vision_mode_ = -1;
}

void RobotControl::BeginSearch(Search stage, const RobotState& state)
{
	search_ = {};
	search_.stage = stage;
	search_.start_ns = state.time_ns;
	const auto base = stage == Search::Rear ? 2U : 0U;
	for (unsigned i = 0; i < 2; ++i)
		search_.legs[i].last = state.joints[lift_slots_[base + i]].sample_count;
	stair_active_ = true;
	holding_since_ns_.reset();
	chassis_.Reset();
	for (auto& pid : wheel_pid_) pid.Reset();
}

GantryRequest RobotControl::SearchEdge(const RobotState& state)
{
	const auto& cfg = config_.descent;
	const bool rear = search_.stage == Search::Rear;
	const auto block = [&](const char* reason) {
		search_.stage = Search::Blocked;
		search_.reverse = false;
		stair_active_ = false;
		gantry_.SetDescentStatus(reason);
		return GantryRequest::None;
	};
	if (state.time_ns < search_.start_ns ||
	    state.time_ns - search_.start_ns >= cfg.search_timeout_ms * 1000000ULL)
		return block("search timeout");
	if (cfg.confirm_samples < 2 || !(cfg.reverse_m_s > 0.0F) ||
	    !(cfg.reverse_m_s <= config_.chassis.max_vx_m_s) || wheel_count_ != kChassisWheelCount)
		return block("invalid descent config");

	const auto fresh = [&](const JointState& j) {
		return j.valid && j.feedback_time_ns <= state.time_ns &&
			state.time_ns - j.feedback_time_ns <= config_.gantry.feedback_ms * 1000000ULL;
	};
	bool stopped = true;
	for (auto slot : wheel_slots_) {
		const auto& j = state.joints[slot];
		if (slot >= state.joint_count || !fresh(j) || !std::isfinite(j.vel_rad_s))
			return block("wheel feedback lost");
		stopped &= std::fabs(j.vel_rad_s) * config_.chassis.geometry.wheel_radius_m
			<= 0.01F * config_.chassis.gear_ratio;
	}

	if (search_.stage == Search::Unload) {
		// 前腿到位后的 3 秒保持期内先慢退，再等待四轮停稳。
		const auto elapsed = state.time_ns - search_.start_ns;
		search_.reverse = !search_.skip_reverse && elapsed < cfg.unload_reverse_ms * 1000000ULL;
		gantry_.SetDescentStatus(search_.reverse ? "unload front" : "wait for stop");
		if (search_.reverse || elapsed < 3000000000ULL || !stopped)
			return GantryRequest::None;
		search_ = {};
		gantry_.SetDescentStatus("lowering");
		return GantryRequest::LowerAll;
	}

	// 后组只判断 CubeMars-0 正向力矩，前组判断 L0 正向、L1 负向电流。
	std::array<bool, 2> unloaded{};
	std::array<bool, 2> confirmed{};
	bool updated = true;
	for (unsigned i = 0; i < 2; ++i) {
		const auto slot = lift_slots_[(rear ? 2 : 0) + i];
		const auto& j = state.joints[slot];
		if (slot >= state.joint_count || !fresh(j) || !std::isfinite(j.torque_nm))
			return block("leg feedback lost");
		updated &= j.feedback_time_ns > search_.start_ns;
		if (rear && i == 1) continue; // CubeMars-1 仅检查反馈有效性和新鲜度。
		auto& sample = search_.legs[i];
		const float threshold = rear ? cfg.rear_threshold_nm : cfg.front_threshold_a;
		if (!std::isfinite(threshold) || threshold < 0.0F) return block("invalid descent config");
		const bool free = i == 0 ? j.torque_nm > threshold : j.torque_nm < -threshold;
		unloaded[i] = free;
		if (j.sample_count != sample.last) {
			sample.last = j.sample_count;
			if (!free) sample.consecutive = 0;
			else if (sample.consecutive < cfg.confirm_samples) ++sample.consecutive;
		}
		confirmed[i] = free && sample.consecutive >= cfg.confirm_samples;
	}
	// 达到悬空判据就停车，连续确认并停稳后才允许放腿。
	const bool stop = unloaded[0] && (rear || unloaded[1]);
	const bool ready = confirmed[0] && (rear || confirmed[1]);
	search_.reverse = updated && !stop;
	gantry_.SetDescentStatus(rear ? (search_.reverse ? "align rear" : "check rear")
	                               : (search_.reverse ? "align front" : "check front"));
	if (!updated || !ready || !stopped) return GantryRequest::None;
	search_ = {};
	gantry_.SetDescentStatus("lowering");
	return rear ? GantryRequest::LowerRear : GantryRequest::LowerFront;
}

bool RobotControl::StepStairs(const RobotState& state, MotorOutput& out)
{
	const bool enabled = state.control_on && state.operational && state.link_up &&
		state.robot_enabled && state.remote.valid && !state.remote.stop;
	const bool pressed = enabled && state.remote.stairs_pressed;//按1，松0
	const bool edge = pressed && switch_released_;
	switch_released_ = enabled && !pressed;

	const auto& status = gantry_.Status();
	GantryRequest request = GantryRequest::None;
	if (enabled && status.zeroed && status.fault == GantryFault::None) {
		if (!stair_active_ && edge && status.state != GantryState::Moving)
		{
			if (next_stair_up_) {request = GantryRequest::RaiseAll;} 
			else if (status.state == GantryState::Holding && task_.armed()) 
			{
				if (status.phase == GantryPhase::LowerFront) 
				{
					// 卸载中断后重新触发只等待停车，不重复后退。
					stair_active_ = true;
					search_.stage = Search::Unload;
					search_.start_ns = state.time_ns;
					search_.reverse = false;
					search_.skip_reverse = true;
				} 
				else
			    {
					BeginSearch(status.phase == GantryPhase::LowerRear ? Search::Front : Search::Rear, state);
				} 
			}
		} 
		else if (stair_active_ && !next_stair_up_ && search_.stage == Search::Off &&
		status.state == GantryState::Holding && status.phase == GantryPhase::LowerRear) 
	    {
			BeginSearch(Search::Front, state);
		} 
		else if (stair_active_ && status.state == GantryState::Holding && holding_since_ns_.has_value() &&
			state.time_ns >= *holding_since_ns_ &&
			state.time_ns - *holding_since_ns_ >= 3000000000ULL) 
		{
			switch (status.phase) {
			case GantryPhase::RaiseAll:   request = GantryRequest::RaiseFront; break;
			case GantryPhase::RaiseFront: request = GantryRequest::RaiseRear; break;
			default: break;
			}
		}
		if (search_.stage != Search::Off && search_.stage != Search::Blocked)
			request = SearchEdge(state);
	}
	gantry_.Update(state, request, {}, enabled, out, true);
	out.block_manual = status.OwnsAxes();

	if (request != GantryRequest::None) 
	{
		stair_active_ = status.phase == RequestedPhase(request) &&
		(status.state == GantryState::Moving || status.state == GantryState::Holding);
		holding_since_ns_.reset();
	}
	if (request != GantryRequest::None && !next_stair_up_ && !stair_active_) {
		search_.stage = Search::Blocked;
		gantry_.SetDescentStatus("deployment rejected");
	}
	if (!enabled || status.fault != GantryFault::None) {
		if (search_.reverse) {
			chassis_.Reset();
			for (auto& pid : wheel_pid_) pid.Reset();
		}
		search_ = {};
		gantry_.SetDescentStatus("-");
		stair_active_ = false;
		holding_since_ns_.reset();
	}
	if (!stair_active_) {
		/*
		 * Latch adjustments must keep both lock drives running. Once the lift is
		 * holding, even with a latched fault, the lift keeps its own slot
		 * commands while the chassis and gimbal follow the remote again.
		 * Keeping the board here for OwnsAxes() && fault would disarm the
		 * remote task on every cycle and leave the chassis dead until the
		 * process is restarted.
		 */
		return status.state == GantryState::Stopping ||
			(status.state == GantryState::Moving && status.phase != GantryPhase::LatchRaise &&
			 status.phase != GantryPhase::LatchReturn);
	}
	if (search_.stage != Search::Off) return false;
	const bool descent = !next_stair_up_;
	if (status.state == GantryState::Holding) {
		if (status.phase == GantryPhase::RaiseRear || status.phase == GantryPhase::LowerAll) {
			gantry_.SetDescentStatus("-");
			next_stair_up_ = !next_stair_up_;
			stair_active_ = false;
			wheels_coasting_ = true;
			return !descent;
		}
		if (status.phase == GantryPhase::LowerFront) {
			search_ = {};
			search_.stage = Search::Unload;
			search_.start_ns = state.time_ns;
			SearchEdge(state); // 首周期检查轮速反馈并启动计时，此时不可能请求回收。
			return false;
		}
		if (!holding_since_ns_.has_value()) {
			holding_since_ns_ = state.time_ns;
		}
	} else {
		holding_since_ns_.reset();
	}
	const bool push_rear_wheels = (status.phase == GantryPhase::RaiseFront && status.state == GantryState::Moving) ||
		(status.phase == GantryPhase::RaiseAll && status.state == GantryState::Holding);
	if (push_rear_wheels) {
		for (std::size_t i = ChassisWheelRearLeft; i < wheel_count_; ++i) {
			const float amps = config_.stair_rear_current_a[i - ChassisWheelRearLeft];
			out.command[wheel_slots_[i]] = std::clamp(amps, -config_.wheel_current_limit_a, config_.wheel_current_limit_a);
		}
	}
	return !descent;
}

// 前腿收回后只驱动后轮。独立速度环保留跨周期积分，不受 ResetMotion 影响。
void RobotControl::DriveStairRear(const RobotState& state, MotorOutput& out)
{
	const auto& chassis = config_.chassis;
	bool ready = wheel_count_ == kChassisWheelCount && chassis.geometry.wheel_radius_m > 0.0F &&
		chassis.gear_ratio > 0.0F && chassis.max_motor_rpm > 0.0F &&
		config_.stair_rear_limit_a > 0.0F && config_.wheel_current_limit_a > 0.0F &&
		config_.stair_forward_m_s > 0.0F;
	for (std::size_t i = ChassisWheelRearLeft; ready && i < wheel_count_; ++i) {
		const auto slot = wheel_slots_[i];
		const auto& joint = state.joints[slot];
		ready = slot < state.joint_count && joint.valid && std::isfinite(joint.vel_rad_s) &&
			joint.feedback_time_ns <= state.time_ns &&
			state.time_ns - joint.feedback_time_ns <= config_.gantry.feedback_ms * 1000000ULL;
	}
	if (!ready) {
		for (auto& pid : stair_rear_pid_) pid.Reset();
		return;
	}
	const float rpm = std::min(chassis.max_motor_rpm, config_.stair_forward_m_s *
		chassis.gear_ratio * RpmPerRadPerSecond() / chassis.geometry.wheel_radius_m);
	for (std::size_t i = ChassisWheelRearLeft; i < wheel_count_; ++i) {
		const auto slot = wheel_slots_[i];
		const float target = (i == ChassisWheelRearLeft ? rpm : -rpm) * chassis.wheel_sign[i];
		wheels_.motor_rpm[i] = target;
		const float measured = state.joints[slot].vel_rad_s * RpmPerRadPerSecond();
		out.command[slot] = stair_rear_pid_[i - ChassisWheelRearLeft].Step(target, measured, state.dt_s);
	}
	wheels_.valid = true;
}

void RobotControl::Step(const RobotState& state, MotorOutput& out)
{
	trigger_active_ = false;
	vision_mode_ = -1;
	slide_.CaptureStartupZero(state);
	const bool stairs_own_output = StepStairs(state, out);
	const auto& stair = gantry_.Status();
	const bool rear_drive = stairs_own_output && stair_active_ && state.dt_s > 0.0F &&
		stair.phase == GantryPhase::RaiseFront && stair.state == GantryState::Holding;
	if (!rear_drive) {
		for (auto& pid : stair_rear_pid_) pid.Reset();
	}
	// Only the paired latch handshake may enable the two lock drives.
	for (std::size_t i = 0; i < role_count_; ++i)
		if (roles_[i] == MotorRole::Lock) out.inhibited.set(i);
	if (stairs_own_output && state.control_on && state.dt_s > 0.0F &&
	    !state.remote.stop && gantry_.Status().fault == GantryFault::None) {
		// Keep tracking remote arming while the gantry owns the motor commands.
		task_.Update(state, targets_);
		ResetMotion();
		if (rear_drive) DriveStairRear(state, out);
		return;
	}
	if (stairs_own_output || !state.control_on) {
		Reset();
		return;
	}

	// Gantry::Update initialized the output and may already be holding the lift slots.
	out.command_count = role_count_;
	gimbal_torque_ = 0.0F;
	if (!state.operational || !(state.dt_s > 0.0F)) 
	{
		Reset();
		return;
	}
	/*REMOTE数据拷贝*/
	task_.Update(state, targets_);
	if (!targets_.enable)
	{
		Reset();
		return;
	}
	/* Keep the received mode visible even when the remote inhibits feeding. */
	const std::int8_t vision_mode = VisionMode(state.dt_s);
	vision_mode_ = vision_mode;
    /*--拿到YAW角度的偏置--*/
	const JointState& yaw_motor =gimbal_slot_ != kNoSlot && state.joint_count > gimbal_slot_? state.joints[gimbal_slot_]: kNoMotor;
	float head_yaw = 0.0F;
	bool head_valid = true;
	if (gimbal_slot_ != kNoSlot && yaw_motor.sample_count != 0U)
    {
		head_yaw = yaw_motor.pos_rad;
		head_valid = yaw_motor.valid && std::isfinite(yaw_motor.pos_rad);
	}

	/*---底盘跟随---*/
	ChassisCommand chassis_cmd = targets_.chassis;
	const bool descending = (!next_stair_up_ && stair_active_) || search_.stage == Search::Blocked;
	if (descending) {
		// 使用车体坐标，屏蔽摇杆平移和云台跟随。停车时清除后退斜坡和积分。
		chassis_cmd = {};
		head_yaw = config_.chassis.yaw_zero_rad;
		head_valid = true;
		wheels_coasting_ = false;
		if (search_.reverse) {
			chassis_cmd.x = -config_.descent.reverse_m_s / config_.chassis.max_vx_m_s;
		} else {
			chassis_.Reset();
			for (auto& pid : wheel_pid_) pid.Reset();
		}
	} else if (chassis_cmd.z == 0.0F && config_.follow.enabled &&
		   state.head_control == HeadControl::Gimbal) {
		/*
		 * Only the IMU cascade holds the head in the world frame; in encoder
		 * mode the gimbal holds the joint angle itself, so rotating the chassis
		 * would never reduce the error. Stay off until every feedback is fresh.
		 */
		const bool follow_ok = config_.gimbal.mode == GimbalMode::Cascade &&
			yaw_motor.valid && state.imu.valid &&
			std::isfinite(yaw_motor.pos_rad);
		/* The head's absolute yaw rate: the gimbal rate loop's own target. */
		const float head_rate =
			targets_.gimbal.yaw * config_.gimbal.max_rate_rad_s;
		const float wz = follow_.Update(chassis_.Heading(yaw_motor.pos_rad),
						head_rate, follow_ok);
		// 实车跟随方向与底盘 z 指令相反，统一转换反馈和前馈的符号。
		chassis_cmd.z = config_.chassis.max_wz_rad_s > 0.0F
			? std::clamp(-wz / config_.chassis.max_wz_rad_s, -1.0F, 1.0F)
			: 0.0F;
	}

	/* ---轮速计算--- */
	chassis_.Update(chassis_cmd, head_yaw, head_valid, state.dt_s, wheels_);
	const float rpm_per_rad_s = RpmPerRadPerSecond();
    if (targets_.chassis.x != 0.0F || targets_.chassis.y != 0.0F || targets_.chassis.z != 0.0F || (state.head_control == HeadControl::Gimbal && targets_.gimbal.yaw != 0.0F)) {
		wheels_coasting_ = false;
	}
	/*每个轮子速度环PID计算*/
	for (std::size_t i = 0U; i < wheel_count_; ++i)
	{
		const std::size_t slot = wheel_slots_[i];/*CONFIG时已按表分配好槽位*/
		const JointState& joint = state.joints[slot];
		const float measured_rpm = joint.vel_rad_s * rpm_per_rad_s;

		if (wheels_coasting_ || !joint.valid || !std::isfinite(measured_rpm) || !wheels_.valid)
		{
			wheel_pid_[i].Reset();
			continue;
		}
		out.command[slot] = wheel_pid_[i].Step(wheels_.motor_rpm[i], measured_rpm, state.dt_s);
	}
	/*YAW电机的STEP*/
	if (state.head_control == HeadControl::Slide && !descending && !stair_active_) {
		const auto previous = latch_.Status().state;
		latch_.Update(state, out);
		const auto action = latch_.Status().state;
		if (action != previous && (action == LatchState::Closing || action == LatchState::Opening))
			gantry_.SetLatchRaised(action == LatchState::Closing, state.time_ns);
		slide_.Update(state, targets_.gimbal.slide_pitch, targets_.gimbal.yaw, out);
	} else {
		slide_.Reset();
		latch_.Reset();
	}
	if (state.head_control != HeadControl::Gimbal) {
		if (state.head_control == HeadControl::Slide && !descending && !stair_active_ &&
		    !state.remote.stop && PickupDriveReady(yaw_motor, state.time_ns)) {
			if (gimbal_.HoldPickup(yaw_motor, state.dt_s, gimbal_torque_))
				out.command[gimbal_slot_] = gimbal_torque_;
		} else {
			gimbal_.Stop();
		}
		trigger_.Reset();
		vision_mode_ = -1;
		out.enable = true;
		return;
	}
	if (gimbal_slot_ != kNoSlot)
    {
		if (gimbal_.Update(targets_.gimbal, yaw_motor, state.imu,state.dt_s, gimbal_torque_))
		{
			out.command[gimbal_slot_] = gimbal_torque_;
		}
	}
	/*拨弹盘电机的STEP*/
	if (trigger_slot_ != kNoSlot)
    {
		const JointState& feed =state.joint_count > trigger_slot_? state.joints[trigger_slot_]: kNoMotor;
		float trigger_torque = 0.0F;
		// A released switch must send Stop through the state machine, including mid-feed.
		const bool driven = targets_.trigger && vision_mode >= 0
			? trigger_.UpdateVision(static_cast<std::uint8_t>(vision_mode),
						feed, state.dt_s, state.time_ns, trigger_torque)
			: trigger_.Update(targets_.trigger, feed, state.dt_s,
					  state.time_ns, trigger_torque);
		if (driven)
	    {
			out.command[trigger_slot_] = trigger_torque;
			trigger_active_ = true;
		}
	}
	out.enable = true;
}

} // namespace hr
