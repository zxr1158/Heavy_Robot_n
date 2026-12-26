/* SPDX-License-Identifier: Apache-2.0 */

/*
 * Snapshots published by the cyclic thread and consumed by the print thread
 * and the telemetry server. Everything above the wire sees decoded state;
 * the raw Rx/Tx images are kept only for the hex dumps and diagnostics.
 */

#ifndef HEAVY_ROBOT_SNAPSHOT_H_
#define HEAVY_ROBOT_SNAPSHOT_H_

#include <array>
#include <cstdint>

#include "heavy_robot/can_timing.h"
#include "heavy_robot/gateway/gateway_link.h"
#include "heavy_robot/gateway/head_handshake.h"
#include "heavy_robot/model/robot_state.h"
#include "heavy_robot/module/gantry.h"
#include "heavy_robot/module/head_latch.h"
#include "heavy_robot/profile.h"
#include "heavy_robot/process_data.h"

namespace hr {

struct MasterLinkInfo {
	unsigned int link_up = 0U;
	unsigned int slaves = 0U;
	unsigned int al_state = 0U;
	unsigned int wc_state = 0U; /* 0 zero, 1 incomplete, 2 complete */
	unsigned int working_counter = 0U;
	unsigned long overruns = 0UL;
	unsigned long max_jitter_us = 0UL;
};

/*
 * What the master decided for one slave on the last cycle, and the gates it
 * went through. Without this, an all-zero motor command is indistinguishable
 * from a frame that never arrived.
 */
struct ControlDebug {
	bool enabled = false; /* control loop on */
	bool active = false;  /* MotorOutput::enable: the block is not zeroed */
	bool armed = false;
	bool operational = false;
	bool link_up = false;
	bool robot_enabled = false;
	bool remote_valid = false;
	/* DR16 left switch behind the trigger gate: 1 up, 2 down, 3 middle, 0 n/a. */
	std::uint32_t left_switch = 0U;
	std::array<float, kChassisWheelCount> wheel_rpm{};
	std::array<float, kChassisWheelCount> current_a{};
	float gimbal_torque_nm = 0.0F;
	/* Axis target and vision state; yaw on Robot, pitch on Launcher. */
	bool vision_active = false;
	bool trigger_timeout = false;
	bool trigger_fault = false;
	/* Fresh vision feed mode: -1 stale, 0 release, 1 hold, 2 fire. */
	std::int8_t vision_mode = -1;
	float target_rad = 0.0F;
	float vision_target_rad = 0.0F;
};

struct SlaveSnapshot {
	bool valid = false;
	std::uint32_t motor_count = 0U; /* active slots on this board */
	RobotState state{};
	MotorOutput output{}; /* requested commands before encoding */
	wire::Rx jog_pdo{}; /* last scheduled jog batch, including empty batches */
	gateway::GatewayLink::Status gateway{};
	gateway::HeadHandshakeStatus head_handshake{};
	MasterLinkInfo link{};
	std::array<CanTiming, wire::kMaxMotorSlots> timing{};
	ControlDebug control{};
	/* Raw process images, for HR_TX_HEX / HR_RX_HEX only. */
	alignas(8) std::array<std::uint8_t, kMaxPdoBytes> tx{};
	alignas(8) std::array<std::uint8_t, kMaxPdoBytes> rx{};
	std::uint32_t tx_bytes = 0U;
	std::uint32_t rx_bytes = 0U;
};

struct MasterSnapshot {
	LatchStatus latch{};
	GantryStatus gantry{};
	std::uint32_t slave_count = 0U;
	std::array<SlaveSnapshot, kMaxSlaves> slaves{};
};

using SnapshotFn = void (*)(void* context, MasterSnapshot& snapshot);

} // namespace hr

#endif // HEAVY_ROBOT_SNAPSHOT_H_
