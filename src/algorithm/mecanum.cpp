/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/algorithm/mecanum.h"

#include <cmath>

namespace hr {

namespace {

constexpr float kPi = 3.14159265358979F;
constexpr float kTwoPi = 2.0F * kPi;

} // namespace

float RpmPerRadPerSecond()
{
	return 60.0F / kTwoPi;
}

float WrapRad(float angle_rad)
{
	/* fmodf rather than a subtract loop: multi-turn angles can be large. */
	float wrapped = std::fmod(angle_rad + kPi, kTwoPi);

	if (wrapped < 0.0F) {
		wrapped += kTwoPi;
	}
	return wrapped - kPi;
}

bool MecanumInverse(const MecanumGeometry& geometry, float vx, float vy,float wz,std::array<float, kChassisWheelCount>& wheel_rad_s)
{
	for (float& wheel : wheel_rad_s) 
	{
		wheel = 0.0F;
	}
	if (!(geometry.wheel_radius_m > 0.0F) || !std::isfinite(vx) ||!std::isfinite(vy) || !std::isfinite(wz)) 
	{
		return false;
	}
    /*---车体-->轮速---*/
	const float arm = geometry.half_length_m + geometry.half_width_m;
	const float inv_r = 1.0F / geometry.wheel_radius_m;
	wheel_rad_s[ChassisWheelFrontLeft] = (vx - vy - arm * wz) * inv_r;
	// 本车平移轴已对调，旋转项按实际轮位分组，电机安装方向由 wheel_sign 处理。
	wheel_rad_s[ChassisWheelFrontRight] = (vx + vy - arm * wz) * inv_r;
	wheel_rad_s[ChassisWheelRearLeft] = (vx + vy + arm * wz) * inv_r;
	wheel_rad_s[ChassisWheelRearRight] = (vx - vy + arm * wz) * inv_r;
    /*----------------*/

	/*---限幅---*/
	float largest = 0.0F;
	for (const float wheel : wheel_rad_s) 
	{
		largest = std::fmax(largest, std::fabs(wheel));
	}
	if (!(geometry.max_wheel_rad_s > 0.0F) || largest <= geometry.max_wheel_rad_s)
    {
		return true;
	}
    /*---轮速过大 全轮缩放---*/
	const float scale = geometry.max_wheel_rad_s / largest;
	for (float& wheel : wheel_rad_s) 
	{
		wheel *= scale;
	}
	return false;
}
/*---轮速-->车速 反推---*/
void MecanumForward(const MecanumGeometry& geometry,
		    const std::array<float, kChassisWheelCount>& wheel_rad_s,
		    float& vx, float& vy, float& wz)
{
	const float fl = wheel_rad_s[ChassisWheelFrontLeft];
	const float fr = wheel_rad_s[ChassisWheelFrontRight];
	const float rl = wheel_rad_s[ChassisWheelRearLeft];
	const float rr = wheel_rad_s[ChassisWheelRearRight];
	const float r = geometry.wheel_radius_m;
	const float arm = geometry.half_length_m + geometry.half_width_m;

	vx = (fl + fr + rl + rr) * r * 0.25F;
	vy = (-fl + fr + rl - rr) * r * 0.25F;
	wz = arm > 0.0F ? (-fl - fr + rl + rr) * r * 0.25F / arm : 0.0F;
}

} 
//TODO:轮速与IMU的融合，构建一个更精确的车体速度估计器
