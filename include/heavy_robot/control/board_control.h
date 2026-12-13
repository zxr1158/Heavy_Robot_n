/* SPDX-License-Identifier: Apache-2.0 */

/*
 * One controller per board. The two boards do not drive the same mechanisms:
 * one runs the chassis, gimbal and the rest of the drive train, the other one
 * runs its own pitch and friction wheels. Sharing a single control class would
 * mean a class full of "if this board" branches, so each board type gets its
 * own implementation and the realtime worker only sees this interface.
 *
 * A controller owns no transport and no timing, and it is configured at
 * construction with only the parameters its own mechanisms need: the drive
 * board never sees the launcher's tuning, and the launcher never sees the
 * chassis/gimbal tuning. It is handed its board's decoded RobotState and
 * fills one command word per wire slot into MotorOutput; the slot's MotorRole
 * says what that word means.
 */

#ifndef HEAVY_ROBOT_CONTROL_BOARD_CONTROL_H_
#define HEAVY_ROBOT_CONTROL_BOARD_CONTROL_H_

#include <cstddef>

#include "heavy_robot/model/robot_state.h"

namespace hr {

class BoardControl {
public:
	virtual ~BoardControl() = default;

	/* Resets ordinary motion state when switching control modes. */
	virtual void Reset() = 0;

	/*
	 * Fills `out` for one cycle. When the board cannot run, `out.enable` is
	 * false and every command is zero, which the wire layer turns into a
	 * zero-filled motor block.
	 */
	virtual void Step(const RobotState& state, MotorOutput& out) = 0;

	/*
	 * Common diagnostics. Mechanism-specific values (wheel rpm, gimbal torque,
	 * ...) stay on the concrete controller: the caller already knows the board
	 * kind from its SlaveInstance, so it can downcast to read them.
	 */
	virtual bool Armed() const = 0;
};

} // namespace hr

#endif // HEAVY_ROBOT_CONTROL_BOARD_CONTROL_H_
