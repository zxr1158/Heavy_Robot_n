/* SPDX-License-Identifier: Apache-2.0 */

#ifndef HEAVY_ROBOT_STATUS_H_
#define HEAVY_ROBOT_STATUS_H_

#include <cstddef>
#include <ostream>

#include "heavy_robot/diagnostics/can_timing.h"
#include "heavy_robot/model/robot_state.h"
#include "heavy_robot/module/gantry.h"
#include "heavy_robot/runtime/snapshot.h"
#include "heavy_robot/ethercat/topology.h"

namespace hr::status {

/* One slot's display name from the topology row; null past the named slots. */
const char* MotorName(const SlaveInstance& instance, std::size_t index);

/* One board's status block, rendered entirely from the decoded snapshot. */
void PrintStatus(std::ostream& out, const SlaveInstance& instance,
		 const SlaveSnapshot& snapshot);

} // namespace hr::status

#endif // HEAVY_ROBOT_STATUS_H_
