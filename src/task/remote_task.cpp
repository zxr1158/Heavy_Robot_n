/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/task/remote_task.h"

#include <algorithm>
#include <cmath>

namespace hr {

namespace {

/* Same shape as robot_stick(): deadband first, then rescale the rest to 1. */
float ApplyDeadband(float value, float deadband)
{
	value = std::clamp(value, -1.0F, 1.0F);
	deadband = std::clamp(deadband, 0.0F, 0.99F);
	if (std::fabs(value) <= deadband) {
		return 0.0F;
	}
	const float shifted = value > 0.0F ? value - deadband : value + deadband;

	return std::clamp(shifted / (1.0F - deadband), -1.0F, 1.0F);
}

bool IsZero(const TaskOutput& out)
{
	return out.chassis.x == 0.0F && out.chassis.y == 0.0F &&
	       out.chassis.z == 0.0F && out.gimbal.yaw == 0.0F &&
	       out.gimbal.slide_pitch == 0.0F;
}

} // namespace

void RemoteTask::Configure(const RemoteTaskConfig& config)
{
	config_ = config;
	Reset();
}

void RemoteTask::Reset()
{
	armed_ = false;
}

void RemoteTask::Update(const RobotState& state, TaskOutput& out)
{
	out = TaskOutput{};
	if (!state.operational || !state.link_up || !state.robot_enabled ||
	    !state.remote.valid || state.remote.stop)
	{
		armed_ = false;
		return;
	}
	TaskOutput candidate{};
	/* Remote x strafes; remote y drives forward/backward; the side dial controls rotation. */
	candidate.chassis.x =ApplyDeadband(state.remote.chassis_y, config_.deadband);
	candidate.chassis.y =ApplyDeadband(state.remote.chassis_x, config_.deadband);
	candidate.chassis.z = state.remote.chassis_z; // Already deadbanded by RemoteDecoder.
	candidate.gimbal.yaw =ApplyDeadband(state.remote.gimbal_yaw, config_.deadband);
	if (state.head_control == HeadControl::Slide) {
		candidate.gimbal.slide_pitch = ApplyDeadband(state.remote.left_y, config_.deadband);
	}
	/* The feed wheel follows the switch; the Trigger module caps its speed. */
	candidate.trigger = state.head_control == HeadControl::Gimbal &&
			    state.remote.left_switch == config_.trigger_position;
	if (!armed_) {if (!IsZero(candidate)) {return;}
		armed_ = true;
	}
	candidate.enable = true;
	out = candidate;
}

} // namespace hr
