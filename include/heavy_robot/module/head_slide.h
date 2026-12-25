/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#include "heavy_robot/algorithm/pid.h"
#include "heavy_robot/model/robot_state.h"

namespace hr {

/* Decide once per EtherCAT cycle, before either board consumes the sticks. */
class HeadSelector {
public:
	HeadControl Update(const RobotState& upper, const MotorRole* roles,
			   std::size_t count, bool can_ready, float deadband);

private:
	std::uint64_t observing_since_ = 0;
	bool observing_ = false;
	bool wheel_seen_ = false;
	bool pickup_active_ = false;
	HeadControl mode_ = HeadControl::Waiting;
};

enum class SlideInput { Unset, Yaw, Pitch };

struct SlideAxisConfig {
	std::array<int, 2> direction{0, 0}; // ±1 为正行程方向，0 禁用该侧；每轴至少启用一侧。
	SlideInput input = SlideInput::Unset;
	int stick_sign = 0; // +/-1 relative to the existing decoded Yaw or Pitch input.

	float speed_rad_s = 12.0F; // Motor shaft, before the gearbox

	float kp_a_per_rad_s = 0.08F;
	float ki_a_per_rad = 0.16F;
	
	float integral_limit_a = 0.30F;
	float current_limit_a = 1.0F;
	float accel_rad_s2 = 0.0F; // 0 表示不限制目标速度变化率
	// Motor-shaft units. Each pair must have equal travel per motor revolution.
	float tolerance_rad = 0.05F;
	float slow_rad = 6.00F;
	float stop_rad = 15.00F;

	float sync_kp = 12.0F;
	float trim_limit_rad_s = speed_rad_s < 20.0F ? speed_rad_s : 20.0F;
};

struct HeadSlideConfig {
	bool sync_enabled = true;
	std::array<SlideAxisConfig, 2> axes{{
		// 方向、摇杆输入、摇杆符号、满杆转速、Kp、Ki、积分限幅(A)、电流限幅(A)、加速度(rad/s²)、同步死区、减速阈值、停机阈值(rad)
		{{+1, -1}, SlideInput::Pitch,  1, 150.0F, 0.05F, 0.08F, 0.30F,  5.0F, 450.0F, 0.10F, 30.0F, 70.0F}, // Y: M10/M11 C610
		{{+1, -1}, SlideInput::Yaw,   -1, 135.0F, 0.10F, 0.16F, 0.50F, 10.0F, 450.0F, 0.05F, 6.0F, 15.0F}, // X: M12/M13 C620
	}};
};

struct HeadSlideStatus {
	bool configured = false;
	bool zeroed = false;
	bool armed = false;
	bool sync_fault = false;
	std::array<float, 2> error_rad{}; // Y then X, signed first minus second
};

class HeadSlide {
public:
	void Configure(const HeadSlideConfig& config, const MotorRole* roles, std::size_t count);
	// A mode switch must not turn an existing skew into the new zero.
	void Reset();
	void CaptureStartupZero(const RobotState& state);
	const HeadSlideStatus& Status() const { return status_; }
	void Update(const RobotState& state, float pitch, float yaw, MotorOutput& out);

private:
	HeadSlideConfig config_{};
	std::array<Pid, 4> speed_pi_{};
	std::array<float, 2> reference_speed_{};
	std::array<std::size_t, 4> slots_{};
	HeadSlideStatus status_{};
	std::array<float, 4> zero_rad_{};
	bool FeedbackReady(const RobotState& state, bool& stationary) const;
};

} // namespace hr
