/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/module/friction.h"

#include <algorithm>
#include <cmath>

#include "heavy_robot/algorithm/mecanum.h"

namespace hr {

namespace {

constexpr float kTwoPi = 6.28318530717959F;
constexpr float kRadPerSecPerRpm = 1.0F / (60.0F / kTwoPi);

float MagnitudeOrZero(float value)
{
	return std::isfinite(value) ? std::fabs(value) : 0.0F;
}

} // namespace

void Friction::Configure(const FrictionConfig& config)
{
	config_ = config;
	config_.speed_rpm = MagnitudeOrZero(config.speed_rpm);
	config_.max_rpm = MagnitudeOrZero(config.max_rpm);
	if (config_.max_rpm > 0.0F) {config_.speed_rpm = std::min(config_.speed_rpm, config_.max_rpm);}
	for (float& direction : config_.direction) {direction = std::isfinite(direction) && direction < 0.0F ? -1.0F : 1.0F;}

	config_.current_limit_a = MagnitudeOrZero(config.current_limit_a);
	config_.integral_limit_a = MagnitudeOrZero(config.integral_limit_a);
	config_.speed_filter_hz = MagnitudeOrZero(config.speed_filter_hz);
	config_.feed_forward_current_a = MagnitudeOrZero(config.feed_forward_current_a);
	config_.brake_current_a = MagnitudeOrZero(config.brake_current_a);
	config_.brake_stop_rpm = MagnitudeOrZero(config.brake_stop_rpm);
	config_.torque_limit_nm = MagnitudeOrZero(config.torque_limit_nm);
	config_.torque_constant_nm_per_a = MagnitudeOrZero(config.torque_constant_nm_per_a);
	if (config_.torque_limit_nm > 0.0F && config_.torque_constant_nm_per_a > 0.0F) 
	{
		config_.current_limit_a = std::min(config_.current_limit_a,config_.torque_limit_nm / config_.torque_constant_nm_per_a);
	}

	for (Pid& pid : speed_pid_)
	{
		pid.Configure(config_.speed_gains, config_.current_limit_a,config_.integral_limit_a);
	}
	filtered_rpm_.fill(0.0F);
	filter_primed_.fill(false);
	filter_valid_.fill(false);
}

void Friction::Stop()
{
	for (Pid& pid : speed_pid_) {pid.Reset();}
	filtered_rpm_.fill(0.0F);
	filter_primed_.fill(false);
	filter_valid_.fill(false);
}

float Friction::FilteredSpeedRadPerSec(std::size_t wheel) const
{
	if (wheel >= filtered_rpm_.size() || !filter_valid_[wheel]) {return 0.0F;}
	return filtered_rpm_[wheel] * kRadPerSecPerRpm;
}

bool Friction::HasFilteredSpeed(std::size_t wheel) const
{
	return wheel < filter_valid_.size() && filter_valid_[wheel];
}

bool Friction::Update(std::size_t wheel, std::uint32_t switch_position,
		      const JointState& motor, bool trigger_active, float dt_s,
		      float& current_a)
{
	current_a = 0.0F;
	if (wheel >= speed_pid_.size()) {return false;}
	Pid& pid = speed_pid_[wheel];
	if (config_.speed_rpm <= 0.0F || !(dt_s > 0.0F) || !motor.valid ||
	    !std::isfinite(motor.vel_rad_s)) {
		pid.Reset();
		filtered_rpm_[wheel] = 0.0F;
		filter_primed_[wheel] = false;
		filter_valid_[wheel] = false;
		return false;
	}

	const float raw_rpm = motor.vel_rad_s * RpmPerRadPerSecond();
	float measured_rpm = raw_rpm;
	if (config_.speed_filter_hz > 0.0F)
	{
		if (!filter_primed_[wheel])
		{
			filtered_rpm_[wheel] = raw_rpm;
			filter_primed_[wheel] = true;
		}
		else
		{
			const float tau = 1.0F / (kTwoPi * config_.speed_filter_hz);
			const float alpha = dt_s / (tau + dt_s);
			filtered_rpm_[wheel] += alpha * (raw_rpm - filtered_rpm_[wheel]);
		}
		measured_rpm = filtered_rpm_[wheel];
	}
	else
	{
		filter_primed_[wheel] = false;
		filtered_rpm_[wheel] = raw_rpm;
	}
	filter_valid_[wheel] = true;

	if (switch_position == config_.switch_position) 
	{
		const float target_rpm =config_.direction[wheel] * config_.speed_rpm;
		const float pid_current = pid.Step(target_rpm, measured_rpm, dt_s);
		if (!std::isfinite(pid_current)) {pid.Reset();return false;}
		/* 拨盘推弹前馈，与 pitch 的重力补偿一样在 PID 外叠加 */
		const float feed_forward = trigger_active
			? config_.direction[wheel] * config_.feed_forward_current_a
			: 0.0F;
		float current = pid_current + feed_forward;
		if (config_.current_limit_a > 0.0F)
		{
			current = std::clamp(current, -config_.current_limit_a, config_.current_limit_a);
		}
		current_a = current;
		return true;
	}

	pid.Reset();
	if (config_.brake_current_a <= 0.0F ||std::fabs(measured_rpm) <= config_.brake_stop_rpm) 
	{
		return false;
	}//如果轮速大于死区给予刹车
	current_a = measured_rpm > 0.0F ? -config_.brake_current_a
					: config_.brake_current_a;
	return true;
}

} // namespace hr
