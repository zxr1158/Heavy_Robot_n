/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/control/launcher_control.h"

#include <algorithm>

namespace hr {

namespace {

/* Invalid feedback for a slot missing from the current sample. */
constexpr JointState kNoMotor{};

} // namespace

LauncherControl::LauncherControl(const LauncherControlConfig& config,
				 const MotorRole* roles, std::size_t role_count)
{
	Configure(config, roles, role_count);
}

void LauncherControl::Configure(const LauncherControlConfig& config,const MotorRole* roles, std::size_t role_count)
{
	pitch_.Configure(config.pitch);
	friction_.Configure(config.friction);

	role_count_ = std::min(role_count, kMaxJoints);
	pitch_slot_ = kNoSlot;
	friction_slots_.fill(kNoSlot);
	friction_count_ = 0U;
	if (roles != nullptr) 
	{
		for (std::size_t i = 0U; i < role_count_; ++i)
	    {
			if (roles[i] == MotorRole::Pitch && pitch_slot_ == kNoSlot) {pitch_slot_ = i;}
			if (roles[i] == MotorRole::FrictionWheel && friction_count_ < friction_slots_.size())
			{
				friction_slots_[friction_count_++] = i;
			}
		}
	}
	Reset();
}

void LauncherControl::Reset()
{
	pitch_.Stop();
	friction_.Stop();
}

void LauncherControl::SetVisionTarget(float pitch_rad, bool valid)
{
	pitch_.SetVisionTarget(pitch_rad, valid);
}

void LauncherControl::ClearVisionTarget()
{
	SetVisionTarget(0.0F, false);
}

void LauncherControl::Step(const RobotState& state, MotorOutput& out)
{
	out = MotorOutput{};
	out.command_count = role_count_;

	if (!state.control_on || !state.operational || !state.link_up || !state.robot_enabled ||
	    !state.remote.valid || !(state.dt_s > 0.0F)) {Reset();return;}

	if (state.head_control == HeadControl::Slide && !state.remote.stop) {
		friction_.Stop();
		if (pitch_slot_ < state.joint_count && PickupDriveReady(state.joints[pitch_slot_], state.time_ns))
			out.enable = pitch_.HoldPickup(state.joints[pitch_slot_], state.dt_s, out.command[pitch_slot_]);
		else
			pitch_.Stop();
		return;
	}
	if (state.head_control != HeadControl::Gimbal) {
		Reset();
		return;
	}
    /* --- 摩擦轮 ---*/
	bool friction_running = false;
	for (std::size_t i = 0U; i < friction_count_; ++i) {
		const std::size_t slot = friction_slots_[i];
		const JointState& motor =slot < state.joint_count ? state.joints[slot] : kNoMotor;
		if (friction_.Update(i, state.remote.stop_switch, motor,
				     state.dt_s,
				     out.command[slot]))
		{
			friction_running = true;
		}
		if (friction_.HasFilteredSpeed(i)) {
			out.filtered_vel_rad_s[slot] = friction_.FilteredSpeedRadPerSec(i);
			out.filtered_vel_valid.set(slot);
		}
	}
    /* --- --- ---*/

	/*--- 俯仰电机 (pitch)---*/
	bool pitch_running = false;

	if (state.remote.stop) {
		pitch_.Stop();
	} else if (pitch_slot_ != kNoSlot) {
		const JointState& motor = pitch_slot_ < state.joint_count? state.joints[pitch_slot_] : kNoMotor;
		pitch_running = pitch_.Update(state.remote.left_y, motor, state.dt_s,out.command[pitch_slot_]);
	}
	/*--- --- --- --- --- --*/

	out.enable = pitch_running || friction_running;
}

} // namespace hr
