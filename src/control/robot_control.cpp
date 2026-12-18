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
	gantry_ = Gantry(config_.gantry, gantry_slots);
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

bool RobotControl::StepStairs(const RobotState& state, MotorOutput& out)
{
	const bool enabled = state.control_on && state.operational && state.link_up &&
		state.robot_enabled && state.remote.valid && !state.remote.stop;
	const bool pressed = enabled && state.remote.stairs_pressed;
	const bool edge = pressed && switch_released_;
	switch_released_ = enabled && !pressed;

	const auto& status = gantry_.Status();
	GantryRequest request = GantryRequest::None;
	if (enabled && status.zeroed && status.fault == GantryFault::None) {
		if (!stair_active_ && edge) {
			request = next_stair_up_ ? GantryRequest::RaiseAll : GantryRequest::LowerRear;
		} else if (stair_active_ && status.state == GantryState::Holding && holding_since_ns_.has_value() &&
			state.time_ns >= *holding_since_ns_ &&
			state.time_ns - *holding_since_ns_ >= 3000000000ULL) {
			switch (status.phase) {
			case GantryPhase::RaiseAll:   request = GantryRequest::RaiseFront; break;
			case GantryPhase::RaiseFront: request = GantryRequest::RaiseRear; break;
			case GantryPhase::LowerRear:  request = GantryRequest::LowerFront; break;
			case GantryPhase::LowerFront: request = GantryRequest::LowerAll; break;
			default: break;
			}
		}
	}
	gantry_.Update(state, request, {}, enabled, out, true);
	out.block_manual = status.OwnsAxes();
	if (request != GantryRequest::None) {
		stair_active_ = status.phase == RequestedPhase(request) &&
			(status.state == GantryState::Moving || status.state == GantryState::Holding);
		holding_since_ns_.reset();
	}
	if (!enabled || status.fault != GantryFault::None) {
		stair_active_ = false;
		holding_since_ns_.reset();
	}
	if (!stair_active_) {
		/*
		 * Only a moving or stopping gantry owns the whole board. Once it is
		 * holding, even with a latched fault, the lift keeps its own slot
		 * commands while the chassis and gimbal follow the remote again.
		 * Keeping the board here for OwnsAxes() && fault would disarm the
		 * remote task on every cycle and leave the chassis dead until the
		 * process is restarted.
		 */
		return status.state == GantryState::Moving || status.state == GantryState::Stopping;
	}
	/*
	 * Going down, the lift lowers on its own but the chassis stays with the
	 * operator: the wheels have to find the step edge, so the remote must keep
	 * driving them while the gantry descends. Returning false lets Step() run
	 * its normal remote path, which fills the wheel, gimbal and trigger slots
	 * on top of the lift commands Gantry::Update already wrote into out.
	 */
	const bool descent = status.phase == GantryPhase::LowerRear ||
		status.phase == GantryPhase::LowerFront ||
		status.phase == GantryPhase::LowerAll;
	if (status.state == GantryState::Holding) {
		if (status.phase == GantryPhase::RaiseRear || status.phase == GantryPhase::LowerAll) {
			next_stair_up_ = !next_stair_up_;
			stair_active_ = false;
			wheels_coasting_ = true;
			return !descent;
		}
		if (!holding_since_ns_.has_value()) {
			holding_since_ns_ = state.time_ns;
		}
	} else {
		holding_since_ns_.reset();
	}
	const bool push_rear_wheels = status.phase == GantryPhase::RaiseFront ||
		(status.phase == GantryPhase::RaiseAll && status.state == GantryState::Holding);
	if (push_rear_wheels) {
		for (std::size_t i = ChassisWheelRearLeft; i < wheel_count_; ++i) {
			const float amps = config_.stair_rear_current_a[i - ChassisWheelRearLeft];
			out.command[wheel_slots_[i]] = std::clamp(amps, -config_.wheel_current_limit_a, config_.wheel_current_limit_a);
		}
	}
	return !descent;
}

void RobotControl::Step(const RobotState& state, MotorOutput& out)
{
	trigger_active_ = false;
	vision_mode_ = -1;
	const bool stairs_own_output = StepStairs(state, out);
	if (stairs_own_output && state.control_on && state.dt_s > 0.0F &&
	    !state.remote.stop && gantry_.Status().fault == GantryFault::None) {
		// Keep tracking remote arming while the gantry owns the motor commands.
		task_.Update(state, targets_);
		ResetMotion();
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
	/* Vision mode overrides the feed wheel while it is fresh. */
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
	if (config_.follow.enabled) {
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
    if (targets_.chassis.x != 0.0F || targets_.chassis.y != 0.0F || targets_.chassis.z != 0.0F || targets_.gimbal.yaw != 0.0F) {
		wheels_coasting_ = false;
	}
	/*每个轮子速度环PID计算*/
	for (std::size_t i = 0U; i < wheel_count_; ++i)
	{
		const std::size_t slot = wheel_slots_[i];/*CONFIG时已按表分配好槽位*/
		const JointState& joint = state.joints[slot];
		const float measured_rpm = joint.vel_rad_s * rpm_per_rad_s;

		if (wheels_coasting_ || !joint.valid || !wheels_.valid)
		{
			wheel_pid_[i].Reset();
			continue;
		}
		out.command[slot] = wheel_pid_[i].Step(wheels_.motor_rpm[i], measured_rpm, state.dt_s);
	}
	/*YAW电机的STEP*/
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
		const bool driven = vision_mode >= 0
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
