/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#include "heavy_robot/model/robot_state.h"

namespace hr {

// Torque direction follows the command sequence, independent of encoder angle.
struct LatchConfig {
	float limit_nm = 2.0F;       // Per motor.
	static constexpr unsigned peak_hold_ms = 2000;
	unsigned timeout_ms = 4000; // Watchdog for the entire action, including ramp.
};

enum class LatchState { Unconfigured, Idle, ReadyToClose, ReadyToOpen, Closing, Opening, Fault };
enum class LatchFault { None, Feedback, Timeout };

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
	LatchConfig config_{};
	LatchStatus status_{};
	std::array<std::size_t, 2> slots_{};
	std::uint64_t start_ns_ = 0;
	std::uint64_t hold_until_ns_ = 0;
	bool next_open_ = false;
};

} // namespace hr
