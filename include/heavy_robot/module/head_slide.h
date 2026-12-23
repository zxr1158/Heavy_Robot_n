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
	std::array<int, 2> direction{0, 0}; // Motor signs for positive axis travel.
	SlideInput input = SlideInput::Unset;
	int stick_sign = 0; // +/-1 relative to the existing decoded Yaw or Pitch input.

	float speed_rad_s = 12.0F; // Motor shaft, before the gearbox

	float kp_a_per_rad_s = 0.08F;
	float ki_a_per_rad = 0.16F;
	
	float integral_limit_a = 0.30F;
	float current_limit_a = 1.0F;
	// Motor-shaft units. Each pair must have equal travel per motor revolution.
	float tolerance_rad = 0.05F;
	float slow_rad = 0.25F;
	float stop_rad = 0.50F;

	float sync_kp = 10.0F;
	float trim_limit_rad_s = 3.0F;
};

struct HeadSlideConfig {
	std::array<SlideAxisConfig, 2> axes{{
		{{0, 0}, SlideInput::Unset, 0}, // Y: slots 10, 11 (C610)
		{{0, 0}, SlideInput::Unset, 0}, // X: slots 12, 13 (C620)
	}};
};

struct HeadSlideStatus {
	bool configured = false;
	bool armed = false;
	bool sync_fault = false;
	std::array<float, 2> error_rad{}; // Y then X, signed first minus second
};

class HeadSlide {
public:
	void Configure(const HeadSlideConfig& config, const MotorRole* roles, std::size_t count);
	// A mode switch must not turn an existing skew into the new zero.
	void Reset();
	const HeadSlideStatus& Status() const { return status_; }
	void Update(const RobotState& state, float pitch, float yaw, MotorOutput& out);

private:
	HeadSlideConfig config_{};
	std::array<Pid, 4> speed_pi_{};
	std::array<float, 2> previous_stick_{};
	std::array<std::size_t, 4> slots_{};
	HeadSlideStatus status_{};
	std::array<float, 4> zero_rad_{};
	bool referenced_ = false;
};

} // namespace hr
