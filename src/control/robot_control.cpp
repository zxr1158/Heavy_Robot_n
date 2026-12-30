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
	latch_.Configure(config_.latch, roles_.data(), role_count_);
	slide_.Configure(config_.slide, roles_.data(), role_count_);
	gantry_ = Gantry(config_.gantry, gantry_slots);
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

void RobotControl::Step(const RobotState& state, MotorOutput& out)
{
	trigger_active_ = false;
	vision_mode_ = -1;
	slide_.CaptureStartupZero(state);
	const bool enabled = state.control_on && state.operational && state.link_up &&
		state.robot_enabled && state.remote.valid && !state.remote.stop;
	gantry_.Update(state, GantryRequest::None, {}, enabled, out, true);
	const auto& lift = gantry_.Status();
	const bool lift_owns_output = lift.state == GantryState::Stopping ||
		(lift.state == GantryState::Moving && lift.phase != GantryPhase::LatchRaise &&
		 lift.phase != GantryPhase::LatchReturn);
	// Only the paired latch handshake may enable the two lock drives.
	for (std::size_t i = 0; i < role_count_; ++i)
		if (roles_[i] == MotorRole::Lock) out.inhibited.set(i);
	if (lift_owns_output && state.control_on && state.dt_s > 0.0F &&
	    !state.remote.stop && gantry_.Status().fault == GantryFault::None) {
		// Keep tracking remote arming while the gantry owns the motor commands.
		task_.Update(state, targets_);
		ResetMotion();
		return;
	}
	if (lift_owns_output || !state.control_on) {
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
	if (chassis_cmd.z == 0.0F && config_.follow.enabled &&
		   state.head_control == HeadControl::Gimbal) {
		/*
		 * Only the IMU cascade holds the head in the world frame; in encoder
		 * mode the gimbal holds the joint angle itself, so rotating the chassis
		 * would never reduce the error. Stay off until every feedback is fresh.
		 */
		const bool follow_ok = config_.gimbal.mode == GimbalMode::Lqr &&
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
	/*每个轮子速度环PID计算*/
	for (std::size_t i = 0U; i < wheel_count_; ++i)
	{
		const std::size_t slot = wheel_slots_[i];/*CONFIG时已按表分配好槽位*/
		const JointState& joint = state.joints[slot];
		const float measured_rpm = joint.vel_rad_s * rpm_per_rad_s;

		if (!joint.valid || !std::isfinite(measured_rpm) || !wheels_.valid)
		{
			wheel_pid_[i].Reset();
			continue;
		}
		out.command[slot] = wheel_pid_[i].Step(wheels_.motor_rpm[i], measured_rpm, state.dt_s);
	}
	/*YAW电机的STEP*/
	if (state.head_control == HeadControl::Slide) {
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
		if (state.head_control == HeadControl::Slide &&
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
