/*---CHASSIS类的主要作用是麦克纳姆的解算，不对电机负责---*/
#ifndef HEAVY_ROBOT_MODULE_CHASSIS_H_
#define HEAVY_ROBOT_MODULE_CHASSIS_H_

#include <array>
#include "heavy_robot/algorithm/mecanum.h"
#include "heavy_robot/model/robot_state.h"
#include "heavy_robot/model/yaw_calibration.h"

namespace hr {

struct ChassisConfig {
	MecanumGeometry geometry{};
    /*--减速比--*/
	float gear_ratio = 19.2F;
	/*--单轮最大输出--*/
	float max_motor_rpm = 3000.0F;
    /*--车体最大移动速度--*/
	float max_vx_m_s = 0.5F;
	float max_vy_m_s = 0.5F;
	/*
	 * In-place mecanum rotation scrubs the rollers, so a heavy chassis
	 * breaks traction long before the drive's speed limit. Keep the yaw
	 * rate and its ramp low enough that the wheels grip: 0.4 rad/s is about
	 * 0.16 m/s at the wheel (arm = half_length + half_width).
	 */
	float max_wz_rad_s = 0.4F;
	/*--加速度--*/
	float accel_m_s2 = 0.5F;
	/*--角加速度--*/
	float angular_accel_rad_s2 = 0.3F;

	float yaw_zero_rad = kForwardYawRad;
	/*
	 * Sign of the yaw joint angle in the chassis frame. Heading() must be
	 * positive when the head sits to the chassis' left (counter-clockwise
	 * seen from above), because MecanumInverse uses x forward / y left and
	 * the head-to-body rotation and heading follow are built on that frame.
	 * The DM4310 encoder and the head IMU are both counter-clockwise
	 * positive, so the default is +1. Check it on hardware: turn the head
	 * to the left; if the yaw feedback falls, set -1. A wrong sign makes
	 * HeadingFollow positive feedback, turning the chassis away from the
	 * head instead of toward it (it spins at power-on).
	 */
	float yaw_sign = 1.0F;
	/* --方向-- */
	std::array<float, kChassisWheelCount> wheel_sign{-1.0F, -1.0F, 1.0F, 1.0F};
};

class Chassis {
public:
	void Configure(const ChassisConfig& config);
	void Reset();
	bool Update(const ChassisCommand& command, float head_yaw_rad,bool head_valid, float dt_s, WheelTarget& out);
	float vx() const { return vx_; }
	float vy() const { return vy_; }
	float wz() const { return wz_; }

	/* --底盘跟随-- */
	float Heading(float head_yaw_rad) const
	{
		return WrapRad(config_.yaw_sign *
			       (head_yaw_rad - config_.yaw_zero_rad));
	}
	
private:
	ChassisConfig config_{};
	float vx_ = 0.0F;
	float vy_ = 0.0F;
	float wz_ = 0.0F;
};

}

#endif // HEAVY_ROBOT_MODULE_CHASSIS_H_
