/* SPDX-License-Identifier: Apache-2.0 */

/*
 * The application-level tuning bundle: one sub-config per board type. A
 * controller only ever receives its own part, so the launcher never sees the
 * chassis/gimbal tuning and the drive board never sees the launcher's.
 */

#ifndef HEAVY_ROBOT_CONTROL_CONTROL_CONFIG_H_
#define HEAVY_ROBOT_CONTROL_CONTROL_CONFIG_H_

#include "heavy_robot/control/launcher_control.h"
#include "heavy_robot/control/robot_control.h"

namespace hr {

struct ControlConfig {
	RobotControlConfig robot{};
	LauncherControlConfig launcher{};
};

} // namespace hr

#endif // HEAVY_ROBOT_CONTROL_CONTROL_CONFIG_H_
