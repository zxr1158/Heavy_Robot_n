/* SPDX-License-Identifier: Apache-2.0 */

/*
 * Which motor sits on which CAN channel, and how its frames are encoded.
 *
 * This is robot wiring, not protocol: the lower board's 16 slots follow the
 * existing motor layout (trigger, gimbal, locks, lifts, chassis, gantry), and
 * the upper board's three slots are the launcher pitch and friction wheels.
 * Changing a drive means editing one row here.
 */

#ifndef HEAVY_ROBOT_GATEWAY_BOARD_LAYOUT_H_
#define HEAVY_ROBOT_GATEWAY_BOARD_LAYOUT_H_

#include <array>
#include <cstddef>

#include "heavy_robot/gateway/motor_bus.h"

namespace hr {

using gateway::MotorBinding;
using gateway::MotorProtocol;
using gateway::MotorRange;

inline constexpr MotorRange kDm4310Range{3.14F, 30.0F, 20.0F};
inline constexpr MotorRange kDm4340Range{3.14F, 30.0F, 28.0F};
inline constexpr MotorRange kDm3507Range{3.14F, 30.0F, 5.0F};
inline constexpr MotorRange kCubeMarsRange{12.5F, 50.0F, 65.0F};
/* DJI commands are currents. Example for a current-controlled slot:
 * {1U, MotorProtocol::C610, 1U, 5U, 0x205U, kC610Range},
 * IDs must be unique across C610 and C620 on the same CAN channel.
 */
inline constexpr MotorRange kC610Range{};
inline constexpr MotorRange kC620Range{};

/*
 * Upper board (launcher):
 *   slot 0      DM4340 pitch,         CAN3 control 0x02 / feedback 0x12
 *   slot 1..2   C620 friction wheels, CAN2 IDs 1 and 2 (0x201, 0x202)
 *   CAN1 carries the head handshake (0x000 / 0x001).
 */
inline constexpr std::array<MotorBinding, 3> kUpperBindings{{
	{0U, MotorProtocol::DmMit, 3U, 0x02U, 0x12U, kDm4340Range},
	{1U, MotorProtocol::C620, 2U, 1U, 0x201U, kC620Range},
	{2U, MotorProtocol::C620, 2U, 2U, 0x202U, kC620Range},
}};
inline constexpr unsigned kUpperFrictionMask = (1U << kUpperBindings[1].channel) |
					       (1U << kUpperBindings[2].channel);


/*
 * Lower board (drive train), 16 motors:
 *   slots 0..1    DM4310 gimbal yaw / trigger, CAN2 control 0x02/0x03
 *   slots 2..3    DM3507 locks, CAN3 control 0x02/0x03
 *   slots 4..5    CubeMars rear lifts, CAN0 and CAN1 control 0x01
 *   slots 6..9    C620 chassis wheels, CAN0 IDs 1..4
 *   slots 10..11  C610 Y slide, CAN1 IDs 3..4
 *   slots 12..13  C620 X slide, CAN3 IDs 1..2
 *   slots 14..15  C620 front lifts, CAN1 IDs 1..2
 */
inline constexpr std::array<MotorBinding, 16> kLowerBindings{{
	{0U, MotorProtocol::DmMit, 2U, 0x02U, 0x12U, kDm4310Range},
	{1U, MotorProtocol::DmMit, 2U, 0x03U, 0x13U, kDm4310Range},
	{2U, MotorProtocol::DmMit, 3U, 0x02U, 0x12U, kDm3507Range},
	{3U, MotorProtocol::DmMit, 3U, 0x03U, 0x13U, kDm3507Range},
	{4U, MotorProtocol::CubeMarsMit, 0U, 0x01U, 0x00U, kCubeMarsRange},
	{5U, MotorProtocol::CubeMarsMit, 1U, 0x01U, 0x00U, kCubeMarsRange},
	{6U, MotorProtocol::C620, 0U, 1U, 0x201U, kC620Range},
	{7U, MotorProtocol::C620, 0U, 2U, 0x202U, kC620Range},
	{8U, MotorProtocol::C620, 0U, 3U, 0x203U, kC620Range},
	{9U, MotorProtocol::C620, 0U, 4U, 0x204U, kC620Range},
	{10U, MotorProtocol::C610, 1U, 3U, 0x203U, kC610Range},
	{11U, MotorProtocol::C610, 1U, 4U, 0x204U, kC610Range},
	{12U, MotorProtocol::C620, 3U, 1U, 0x201U, kC620Range},
	{13U, MotorProtocol::C620, 3U, 2U, 0x202U, kC620Range},
	{14U, MotorProtocol::C620, 1U, 1U, 0x201U, kC620Range},
	{15U, MotorProtocol::C620, 1U, 2U, 0x202U, kC620Range},
}};

} // namespace hr

#endif // HEAVY_ROBOT_GATEWAY_BOARD_LAYOUT_H_
