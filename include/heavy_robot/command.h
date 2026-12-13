/* SPDX-License-Identifier: Apache-2.0 */

/*
 * Console command parsing and status formatting. This layer knows about
 * boards only through command targets and decoded snapshots; it never
 * touches IgH or CAN bytes.
 *
 * The grammar follows the slave firmware's reference master
 * (Heavy_Robot-HPM5E31/master/master_command.c), with a slave index first
 * because this master drives more than one board.
 */

#ifndef HEAVY_ROBOT_COMMAND_H_
#define HEAVY_ROBOT_COMMAND_H_

#include <cstddef>
#include <ostream>
#include <string>

#include "heavy_robot/can_timing.h"
#include "heavy_robot/config.h"
#include "heavy_robot/model/robot_state.h"
#include "heavy_robot/module/gantry.h"
#include "heavy_robot/snapshot.h"
#include "heavy_robot/topology.h"

namespace hr {

enum class Action {
	None,
	Command,
	PrintOn,
	PrintOff,
	ControlOn,
	ControlOff,
	Gantry,
	GantryStatus,
	GantrySupport,
	Help,
	Quit,
	Error,
};

/*
 * One slave's writable manual command slots. `motors` is null when the board
 * has no motors. The unit is decided by MotorRole: torque (N*m) on MIT slots,
 * current (A) on C620 slots.
 */
struct CommandTarget {
	MotorCommand* motors = nullptr;
	std::size_t motor_count = 0U;
	const MotorRole* roles = nullptr;
	std::size_t role_count = 0U;
};

namespace command {

/*
 * Applies one console line to the manual command copies. A rejected line
 * changes nothing and `error` says why. With a single target the old
 * "<motor> <value>" form is accepted.
 */
Action ParseLine(const char* line, CommandTarget* targets,
		 std::size_t target_count, const Limits& limits,
		 std::string& error, GantryRequest& gantry_request,
		 unsigned int& gantry_support);

/* One slot's display name from the topology row; null past the named slots. */
const char* MotorName(const SlaveInstance& instance, std::size_t index);

void PrintHelp(std::ostream& out, std::size_t slave_count,
	       const Limits& limits);

/* One board's status block, rendered entirely from the decoded snapshot. */
void PrintStatus(std::ostream& out, const SlaveInstance& instance,
		 const SlaveSnapshot& snapshot, bool control_on);

} // namespace command

} // namespace hr

#endif // HEAVY_ROBOT_COMMAND_H_
