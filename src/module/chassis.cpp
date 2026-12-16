/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/module/chassis.h"

#include <algorithm>
#include <cmath>

namespace hr {

namespace 
{

float Slew(float current, float target, float max_step)
{
	return current + std::clamp(target - current, -max_step, max_step);
}

}

void Chassis::Configure(const ChassisConfig& config)
{
	config_ = config;

	if (config_.gear_ratio > 0.0F && config_.max_motor_rpm > 0.0F) 
	{
		config_.geometry.max_wheel_rad_s =config_.max_motor_rpm / config_.gear_ratio /RpmPerRadPerSecond();
	}
	Reset();
}

void Chassis::Reset()
{
	vx_ = 0.0F;
	vy_ = 0.0F;
	wz_ = 0.0F;
}

bool Chassis::Update(const ChassisCommand& command, float head_yaw_rad,bool head_valid, float dt_s, WheelTarget& out)
{
	out = WheelTarget{};
	if (!(dt_s > 0.0F) || !std::isfinite(command.x) ||!std::isfinite(command.y) || !std::isfinite(command.z))
	{
		return false;
	}

	float vx_target = 0.0F;
	float vy_target = 0.0F;

	if (head_valid)
	{
		const float heading = Heading(head_yaw_rad);
		const float c = std::cos(heading);
		const float s = std::sin(heading);
		const float vx_head = command.x * config_.max_vx_m_s;
		const float vy_head = command.y * config_.max_vy_m_s;//车体速度

		/*
		 * The wheel layout is rotated 90 degrees relative to the chassis
		 * convention: an x command (forward/backward) must reach the
		 * mecanum inverse as vy, and y (lateral) as vx. Swap the chassis
		 * components after the head-frame rotation so both translation
		 * and heading rotation keep working.
		 */
		vx_target = s * vx_head + c * vy_head;
		vy_target = c * vx_head - s * vy_head;
	}

	/* ---step--- */
	vx_ = Slew(vx_, vx_target, config_.accel_m_s2 * dt_s);
	vy_ = Slew(vy_, vy_target, config_.accel_m_s2 * dt_s);
	wz_ = Slew(wz_, command.z * config_.max_wz_rad_s,config_.angular_accel_rad_s2 * dt_s);


	std::array<float, kChassisWheelCount> wheel_rad_s{};
	
	/*麦轮逆解算*/
	const bool fits = MecanumInverse(config_.geometry, vx_, vy_, wz_,wheel_rad_s);
	const float rpm_per_rad_s = RpmPerRadPerSecond();

	for (std::size_t i = 0U; i < kChassisWheelCount; ++i) 
	{
		out.motor_rpm[i] = wheel_rad_s[i] * rpm_per_rad_s *config_.gear_ratio * config_.wheel_sign[i];
	}
	out.valid = true;
	return fits;
}

} // namespace hr
