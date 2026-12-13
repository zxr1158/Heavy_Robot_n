/*---CHASSIS类的主要作用是麦克纳姆的解算，不对电机负责---*/
#ifndef HEAVY_ROBOT_MODULE_CHASSIS_H_
#define HEAVY_ROBOT_MODULE_CHASSIS_H_

#include <array>
#include "heavy_robot/algorithm/mecanum.h"
#include "heavy_robot/model/robot_state.h"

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
	float max_wz_rad_s = 1.0F;
	/*--加速度--*/
	float accel_m_s2 = 1.0F;
	/*--角加速度--*/
	float angular_accel_rad_s2 = 2.0F;

	float yaw_zero_rad = 0.05F;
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
		return config_.yaw_sign * (head_yaw_rad - config_.yaw_zero_rad);
	}
	
private:
	ChassisConfig config_{};
	float vx_ = 0.0F;
	float vy_ = 0.0F;
	float wz_ = 0.0F;
};

}

#endif // HEAVY_ROBOT_MODULE_CHASSIS_H_
