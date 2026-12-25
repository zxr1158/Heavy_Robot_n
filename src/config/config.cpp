/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/config/config.h"

#include <cmath>
#include <sched.h>

namespace hr {

bool ValidOptions(const Options& options)
{
	const auto slot = options.head_test_slot;
	if (slot != 0 && (options.unsynced_slide ||
	    (slot != 2 && slot != 3 && slot != 11 && slot != 13))) {
		return false;
	}
	return slot < options.motor_count && options.motor_count <= wire::kMaxMotorSlots &&
	       options.cycle_us > 0 && options.print_ms > 0 &&
	       options.cpu >= -1 && options.cpu < CPU_SETSIZE &&
	       options.priority >= sched_get_priority_min(SCHED_FIFO) &&
	       options.priority <= sched_get_priority_max(SCHED_FIFO) &&
	       options.web_port <= 65535 && (!options.web_port || options.web_period_ms > 0) &&
	       std::isfinite(options.limits.torque_nm) && options.limits.torque_nm >= 0 &&
	       std::isfinite(options.limits.current_a) && options.limits.current_a >= 0;
}

} // namespace hr
