/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#include "heavy_robot/model/robot_state.h"

namespace hr {

// Raw multi-turn angles in rad. Window order determines the opening direction.
struct LatchMotorConfig {
	float min_rad = 0, max_rad = 0;
	float open_min = 0, open_max = 0;
	float closed_min = 0, closed_max = 0;
	float contact_nm = 0, limit_nm = 0;
};

struct LatchConfig {
	// Normal pickup uses the calibrated CAN3 ID 3 only. Paired contact mode
	// requires both legacy motor windows and single_m3 = false.
	bool single_m3 = true;
	float open_rad = -0.900F; // Strict upper threshold for M3.
	float closed_rad = 0.050F; // Strict lower threshold for M3.
	float min_travel_rad = -1.310F;
	float single_limit_nm = 2.0F;
	std::array<LatchMotorConfig, 2> motors{};
	unsigned confirm_ms = 1000; // HPM Latch: 100 consecutive 10 ms ticks
	unsigned timeout_ms = 4000;
	float open_hold_nm = 0.05F;
};

enum class LatchState { Unconfigured, Idle, Closing, Opening, Closed, Open, Fault };
enum class LatchFault { None, Feedback, Travel, Contact, Timeout };

const char* LatchStateName(LatchState state);
const char* LatchFaultName(LatchFault fault);

struct LatchStatus {
	LatchState state = LatchState::Unconfigured;
	LatchFault fault = LatchFault::None;
};

class HeadLatch {
public:
	void Configure(const LatchConfig& config, const MotorRole* roles, std::size_t count);
	void Reset();
	void Update(const RobotState& state, MotorOutput& out);
	const LatchStatus& Status() const { return status_; }

private:
	void UpdateM3(const RobotState& state, MotorOutput& out);
	struct Side {
		std::uint64_t contact_ns = 0;
		std::uint64_t step_ns = 0;
		float last_pos = 0;
		float torque = 0;
		bool done = false;
	};
	LatchConfig config_{};
	LatchStatus status_{};
	std::array<Side, 2> sides_{};
	std::array<std::size_t, 2> slots_{};
	std::uint64_t start_ns_ = 0;
	std::uint64_t hold_until_ns_ = 0;
	bool released_ = false;
	bool next_open_ = false;
};

} // namespace hr
