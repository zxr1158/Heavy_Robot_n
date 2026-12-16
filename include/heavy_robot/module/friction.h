/* SPDX-License-Identifier: Apache-2.0 */

#ifndef HEAVY_ROBOT_MODULE_FRICTION_H_
#define HEAVY_ROBOT_MODULE_FRICTION_H_

#include <array>
#include <cstddef>
#include <cstdint>

#include "heavy_robot/algorithm/pid.h"
#include "heavy_robot/model/robot_state.h"

namespace hr {

constexpr std::size_t kFrictionWheelCount = 2U;

struct FrictionConfig {
	/* DR16 s1 (right switch) position that runs them: 1 = up. */
	std::uint32_t switch_position = 1U;
	/* 目标速度 */
	float speed_rpm = 5000.0F;
	/* Absolute speed cap; the setpoint is limited to this when > 0. */
	float max_rpm = 0.0F;
	/* 方向选择 */
	std::array<float, kFrictionWheelCount> direction{-1.0F, 1.0F};
	/* PID 参数设置*/
	PidGains speed_gains{0.10F, 0.001F, 0.0F};
	float current_limit_a = 15.0F;
	float integral_limit_a = 3.0F;
	/*
	 * 速度反馈一阶低通截止频率，Hz；0 关闭。
	 * 只滤反馈，不滤设定值和输出，避免发射瞬时扰动被抹平。
	 */
	float speed_filter_hz = 50.0F;
	/*
	 * 拨盘推弹时的电流前馈，单位 A；0 关闭。实际按该轮 direction 取符号。
	 */
	float feed_forward_current_a = 5.0F;
	/* 反向停止 */
	float brake_current_a = 1.0F;
	float brake_stop_rpm = 50.0F;
	/*
	 * Optional torque limit. C620 torque = current * Kt * gear ratio, so set
	 * torque_constant_nm_per_a to that product and the limit below is in N*m.
	 * The torque cap applies when both values are positive.
	 */
	float torque_limit_nm = 0.0F;
	float torque_constant_nm_per_a = 0.0F;
};

class Friction {
public:
	void Configure(const FrictionConfig& config);
	void Stop();
	bool Update(std::size_t wheel, std::uint32_t switch_position,
		    const JointState& motor, bool trigger_active, float dt_s,
		    float& current_a);
	/* 速度环实际使用的反馈（滤波后，rad/s）；无有效反馈时为 0。 */
	float FilteredSpeedRadPerSec(std::size_t wheel) const;
	bool HasFilteredSpeed(std::size_t wheel) const;

private:
	FrictionConfig config_{};
	std::array<Pid, kFrictionWheelCount> speed_pid_{};
	std::array<float, kFrictionWheelCount> filtered_rpm_{};
	std::array<bool, kFrictionWheelCount> filter_primed_{};
	std::array<bool, kFrictionWheelCount> filter_valid_{};
};

} // namespace hr

#endif // HEAVY_ROBOT_MODULE_FRICTION_H_
