/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#include "heavy_robot/model/robot_state.h"

namespace hr {

// Opt-in bench test. Neutral -> S1 up -> stick. Only slide motors have a time limit.
class HeadJog {
public:
	void Update(const RobotState& state, unsigned slot, float limit, MotorOutput& out);
private:
	enum class Phase { Locked, Neutral, Ready, Moving, WaitCenter };
	Phase phase_ = Phase::Locked;
	bool dm_fault_ = false;
	std::uint64_t start_ns_ = 0;
	float start_rad_ = 0;
	float sign_ = 0;
};

} // namespace hr
