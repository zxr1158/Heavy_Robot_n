/* SPDX-License-Identifier: Apache-2.0 */

/*
 * Remote-control task, mirroring the decision logic of the slave's
 * src/robot_task.c.
 *
 * The slave already decodes DR16: it applies the channel map, the stick
 * signs, the deadband, the spin switch and the stop switch, then reports the
 * result in chassis_cmd / gimbal_cmd together with ECAT_TX_FLAG_ROBOT_ENABLED.
 * The master therefore only has to gate that data and mirror the arming
 * rule: stay stopped until one cycle arrives with a zero command.
 */

#ifndef HEAVY_ROBOT_TASK_REMOTE_TASK_H_
#define HEAVY_ROBOT_TASK_REMOTE_TASK_H_

#include <cstdint>

#include "heavy_robot/model/robot_state.h"

namespace hr {

struct RemoteTaskConfig {
	/* Applies to commands the slave reported; it already deadbands the sticks. */
	float deadband = 0.05F;
	/* DR16 left switch position that asks the feed wheel to run: 1 = up. */
	std::uint32_t trigger_position = 1U;
};

class RemoteTask {
public:
	void Configure(const RemoteTaskConfig& config);
	/* Disarms: the next zero command re-arms. */
	void Reset();

	void Update(const RobotState& state, TaskOutput& out);

	bool armed() const { return armed_; }

private:
	RemoteTaskConfig config_{};
	bool armed_ = false;
};

} // namespace hr

#endif // HEAVY_ROBOT_TASK_REMOTE_TASK_H_
