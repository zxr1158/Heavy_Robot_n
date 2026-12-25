/* SPDX-License-Identifier: Apache-2.0 */

/*
 * Field topology: one row per device, in wire order. `position` is used when
 * `alias` is 0. A row binds a board to its product profile, its display names,
 * its MotorRole table and its CAN layout (gateway/board_layout.h).
 */

#ifndef HEAVY_ROBOT_TOPOLOGY_H_
#define HEAVY_ROBOT_TOPOLOGY_H_

#include <array>
#include <cstddef>
#include <cstdint>

#include "heavy_robot/gateway/board_layout.h"
#include "heavy_robot/model/robot_state.h"
#include "heavy_robot/ethercat/profile.h"

namespace hr {

/* What a board is responsible for; selects its BoardControl implementation. */
enum class BoardKind {
	Robot,    /* chassis, gimbal, gantry, lifts, ... */
	Launcher, /* pitch and friction wheels */
};

/* Display names for each board's motor slots, in wire-slot order. */
inline constexpr const char* kBoard0MotorNames[] = {
	"DM4340-0", // Pitch motor
	"C620-M-0", "C620-M-1" // Friction wheels
};
inline constexpr const char* kBoard1MotorNames[] = {
	"DM4310-0", "DM4310-1",     // Gimbal yaw, trigger
	"DM3507-0", "DM3507-1",     // Locks
	"CubeMars-0", "CubeMars-1", // Rear lifts
	"C620-C-0", "C620-C-1", "C620-C-2", "C620-C-3", // Chassis
	"C610-Y-0", "C610-Y-1", "C620-X-0", "C620-X-1", // Head pickup slide
	"C620-L-0", "C620-L-1"      // Front lifts
};

/* What each slot drives, in the same order as the names above. */
inline constexpr MotorRole kBoard0MotorRoles[] = {
	MotorRole::Pitch,
	MotorRole::FrictionWheel, MotorRole::FrictionWheel,
};
/* YAW is the CAN2 DM4310 (0x02); the CubeMars pair drives the rear lifts. */
inline constexpr MotorRole kBoard1MotorRoles[] = {
	MotorRole::GimbalYaw, MotorRole::Trigger,
	MotorRole::Lock, MotorRole::Lock,
	MotorRole::LiftRear, MotorRole::LiftRear,
	MotorRole::ChassisWheel, MotorRole::ChassisWheel,
	MotorRole::ChassisWheel, MotorRole::ChassisWheel,
	MotorRole::Gantry, MotorRole::Gantry,
	MotorRole::Gantry, MotorRole::Gantry,
	MotorRole::LiftFront, MotorRole::LiftFront,
};

inline constexpr std::size_t kBoard0MotorNameCount =
	sizeof(kBoard0MotorNames) / sizeof(kBoard0MotorNames[0]);
inline constexpr std::size_t kBoard1MotorNameCount =
	sizeof(kBoard1MotorNames) / sizeof(kBoard1MotorNames[0]);
inline constexpr std::size_t kBoard0MotorRoleCount =
	sizeof(kBoard0MotorRoles) / sizeof(kBoard0MotorRoles[0]);
inline constexpr std::size_t kBoard1MotorRoleCount =
	sizeof(kBoard1MotorRoles) / sizeof(kBoard1MotorRoles[0]);

static_assert(kBoard0MotorNameCount == kBoard0MotorRoleCount,
	      "Board-0 names and roles disagree");
static_assert(kBoard1MotorNameCount == kBoard1MotorRoleCount,
	      "Board-1 names and roles disagree");
static_assert(kBoard1MotorNameCount == kLowerBindings.size(),
	      "Board-1 motor names do not match the CAN layout");
static_assert(kBoard0MotorNameCount == kUpperBindings.size(),
	      "Board-0 motor names do not match the CAN layout");

struct SlaveInstance {
	const char* name;
	std::uint16_t alias;
	std::uint16_t position;
	const ProductProfile* profile;
	std::uint32_t motor_count; /* board default; Options::motor_count may lower it */
	const char* const* motor_names; /* null when the board has no names */
	std::size_t motor_name_count;
	const MotorRole* motor_roles; /* slot roles, same order as the names */
	std::size_t motor_role_count;
	const MotorBinding* bindings; /* CAN layout, one row per motor slot */
	std::size_t binding_count;
	bool sensor_source; /* publishes REMOTE + IMU samples */
	BoardKind kind;
};

/*--Slave的描述--*/
inline const std::array<SlaveInstance, 2> kTopology{{
	{"HPM5E31-0", 0U, 0U, &kUpperProfile, kBoard0MotorNameCount,
	 kBoard0MotorNames, kBoard0MotorNameCount, kBoard0MotorRoles,
	 kBoard0MotorRoleCount, kUpperBindings.data(), kUpperBindings.size(),
	 true, BoardKind::Launcher},
	{"HPM5E31-1", 0U, 1U, &kLowerProfile, kBoard1MotorNameCount,
	 kBoard1MotorNames, kBoard1MotorNameCount, kBoard1MotorRoles,
	 kBoard1MotorRoleCount, kLowerBindings.data(), kLowerBindings.size(),
	 false, BoardKind::Robot},
}};

static_assert(kTopology.size() <= kMaxSlaves,"Too many slaves in the topology table");

} // namespace hr

#endif // HEAVY_ROBOT_TOPOLOGY_H_
