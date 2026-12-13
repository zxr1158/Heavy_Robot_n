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
	Reset();
}

void RobotControl::Reset()
{
	task_.Reset();
	chassis_.Reset();
	gimbal_.Stop();
	for (Pid& pid : wheel_pid_) 
	{
		pid.Reset();
	}
	targets_ = TaskOutput{};
	wheels_ = WheelTarget{};
	gimbal_torque_ = 0.0F;
}

void RobotControl::Step(const RobotState& state, MotorOutput& out)
{
	/*--龙门架step--*/
	gantry_.Update(state, state.gantry_request, state.gantry_support,
		state.control_on, out);
	const auto& gantry = gantry_.Status();
	out.block_manual = gantry.OwnsAxes();
	if (gantry.state == GantryState::Moving || gantry.state == GantryState::Stopping ||
	    !state.control_on) {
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

	if (config_.follow.enabled) 
	{
		const bool follow_ok =config_.gimbal.mode == GimbalMode::Cascade &&yaw_motor.valid && state.imu.valid &&std::isfinite(yaw_motor.pos_rad);
		/* The head's absolute yaw rate: the gimbal rate loop's own target. */
		const float head_rate = targets_.gimbal.yaw * config_.gimbal.max_rate_rad_s;
		const float wz = follow_.Update(chassis_.Heading(yaw_motor.pos_rad),head_rate, follow_ok);
		chassis_cmd.z = config_.chassis.max_wz_rad_s > 0.0F? std::clamp(wz / config_.chassis.max_wz_rad_s,-1.0F, 1.0F): 0.0F;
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

		if (!joint.valid || !wheels_.valid) 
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
		if (trigger_.Update(targets_.trigger, feed, trigger_torque))
	    {
			out.command[trigger_slot_] = trigger_torque;
		}
	}
	out.enable = true;
}

} // namespace hr
