/* SPDX-License-Identifier: Apache-2.0 */
#include "heavy_robot/gateway/head_handshake.h"
#include "heavy_robot/gateway/slave_channel.h"
#include "heavy_robot/sensors/dr16.h"
#include "heavy_robot/module/head_slide.h"
#include "heavy_robot/ethercat/topology.h"
#include <cstdio>
#include <cstring>

#define CHECK(test) do { if (!(test)) { std::fprintf(stderr, "line %d: %s\n", __LINE__, #test); return 1; } } while (false)

int main()
{
	using namespace hr;
	using namespace hr::gateway;
	using namespace hr::sensors;
	constexpr std::uint8_t marker[8] = {0xA5,0xA5,0xA5,0xA5,0xA5,0xA5,0xA5,0xA5};
	wire::Tx tx{};
	tx.seq = 44;
	tx.can_ready = (1U << 1) | (1U << 2) | (1U << 3);
	CHECK(kUpperFrictionMask == (1U << 2));
	auto& frame = tx.can[1][2];
	frame.dlc = 8;
	std::memcpy(frame.data, marker, 8);
	CHECK(!HeadHandshake::CountHeartbeats(tx));
	tx.can_count[1] = 3;
	CHECK(HeadHandshake::CountHeartbeats(tx));
	frame.id = 1;
	CHECK(!HeadHandshake::CountHeartbeats(tx));
	frame.id = 0;
	for (auto flag : {wire::kCanFrameIde, wire::kCanFrameRtr}) {
		frame.flags = flag;
		CHECK(!HeadHandshake::CountHeartbeats(tx));
	}
	frame.flags = 0;
	for (auto len : {7, 9}) {
		frame.dlc = len;
		CHECK(!HeadHandshake::CountHeartbeats(tx));
	}
	frame.dlc = 8;
	frame.data[7] = 0;
	CHECK(!HeadHandshake::CountHeartbeats(tx));
	frame.data[7] = 0xA5;
	tx.can[0][0] = frame;
	tx.can_count[0] = 1;
	tx.can_count[1] = 0;
	CHECK(!HeadHandshake::CountHeartbeats(tx));
	tx.can_count[1] = 3;

	tx.can[1][1] = frame;
	CHECK(HeadHandshake::CountHeartbeats(tx) == 2);
	tx.can[1][1] = {};
	const auto& board = kTopology[0];
	SlaveChannel channel;
	channel.Configure(board.bindings, board.binding_count, board.motor_count, board.sensor_source);
	HeadHandshake handshake;
	RobotState state{};
	state.time_ns = 1000000000ULL;
	CHECK(channel.Update(tx, state.time_ns, state));
	CHECK(!channel.Update(tx, state.time_ns, state));
	state.control_on = state.operational = state.robot_enabled = state.link_up = state.remote.valid = true;
	HeadSelector selector;
	auto select = [&]() {
		state.head_control = selector.Update(state, board.motor_roles, board.motor_role_count,
			(channel.status().can_ready & kUpperFrictionMask) == kUpperFrictionMask, 0.05F);
		return state.head_control;
	};
	CHECK(select() == HeadControl::Waiting);
	state.time_ns += 500000000;
	CHECK(select() == HeadControl::Slide);
	state.remote.stop_switch = kDr16SwMid;
	wire::Rx rx{};
	MotorOutput output{};
	auto step = [&](unsigned sw, bool confirm, bool enabled = true) {
		state.remote.left_switch = sw;
		channel.Frame(output, true, true, true, state.time_ns, rx);
		handshake.Update(state, enabled, confirm, rx);
		state.time_ns += 600000;
	};
	const std::uint8_t idle[3]{};
	auto motor_commands = [&]() {
		return rx.can_count[0] == 0 && rx.can_count[2] == 1 && rx.can_count[3] == 1 &&
			rx.can[3][0].id == 0x02 && rx.can[2][0].id == 0x200;
	};
	auto quiet = [&]() {
		return rx.can_count[1] == 0 && motor_commands() &&
			std::memcmp(rx.uart2, idle, 3) == 0;
	};
	auto uart_only = [&]() {
		return rx.can_count[1] == 0 && motor_commands() &&
			std::memcmp(rx.uart2, marker, 3) == 0;
	};
	auto reply = [&]() {
		const auto& f = rx.can[1][0];
		return !std::memcmp(rx.uart2, marker, 3) && rx.can_count[1] == 1 && motor_commands() &&
			f.id == 1 && !f.flags && f.dlc == 8 && std::memcmp(f.data, marker, 8) == 0;
	};
	step(kDr16SwMid, false);
	step(kDr16SwUp, false);
	CHECK(quiet());
	step(kDr16SwUp, HeadHandshake::CountHeartbeats(tx));
	CHECK(quiet());
	step(kDr16SwMid, false);
	CHECK(quiet() && handshake.status().confirmed);
	step(kDr16SwUp, false);
	CHECK(uart_only() && !handshake.status().can_active);
	CHECK(rx.ack_valid == 1 && rx.ack_seq == tx.seq && rx.seq == 5);
	CHECK(!std::memcmp(reinterpret_cast<const std::uint8_t*>(&rx) + 13, marker, 3));
	for (int cycle = 1; cycle <= 5000; ++cycle) {
		step(kDr16SwMid, false);
		const bool due = (cycle * 600 / 1000) != ((cycle - 1) * 600 / 1000);
		if (cycle * 600 < 2000000) {
			CHECK(!handshake.status().can_active && handshake.status().can_replies == 0);
			CHECK(uart_only());
		} else {
			CHECK(handshake.status().can_active && (due ? reply() : uart_only()));
		}
	}
	CHECK(handshake.status().uart_requests == 5001 && handshake.status().can_replies == 1001);
	CHECK(!handshake.status().heartbeat_online && handshake.status().active);
	CHECK(handshake.status().heartbeat_count == 1);
	// Feed both C620s on CAN2 and pitch on CAN3, then release the pickup switch.
	++tx.seq;
	tx.can_count[1] = 0;
	tx.can_count[2] = 2;
	tx.can_count[3] = 1;
	tx.can[2][0].id = 0x201;
	tx.can[2][1].id = 0x202;
	tx.can[2][0].dlc = tx.can[2][1].dlc = 8;
	tx.can[3][0].id = 0x12;
	tx.can[3][0].dlc = 8;
	tx.can[3][0].data[0] = 0x12;
	const auto remote = state.remote;
	CHECK(channel.Update(tx, state.time_ns, state));
	CHECK(state.joints[0].valid && state.joints[1].valid && state.joints[2].valid);
	state.remote = remote;
	state.remote.left_switch = kDr16SwUp;
	CHECK(select() == HeadControl::Waiting);
	state.time_ns += 10000000;
	step(kDr16SwUp, false);
	CHECK(reply());
	step(kDr16SwMid, false);
	CHECK(reply() && handshake.status().active);
	CHECK(select() == HeadControl::Gimbal);
	state.time_ns += 10000000;
	step(kDr16SwMid, false);
	CHECK(reply() && handshake.status().active);
	step(kDr16SwUp, true);
	CHECK(reply()); // Gimbal S2 must not restart the timer.
	// The heartbeat can also fall between regular motor command cycles.
	state.time_ns += 10000000;
	channel.Frame(output, true, true, false, state.time_ns, rx);
	handshake.Update(state, true, false, rx);
	CHECK(rx.can_count[1] == 1 && rx.can[1][0].id == 1 && rx.ack_seq == tx.seq);
	CHECK(!std::memcmp(rx.uart2, marker, 3));
	state.remote.stop = true;
	step(kDr16SwUp, true);
	CHECK(quiet() && !handshake.status().confirmed);
	state.remote.stop = false;
	step(kDr16SwMid, true);
	step(kDr16SwUp, true);
	CHECK(quiet() && !handshake.status().active);
	state.head_control = HeadControl::Slide;
	step(kDr16SwMid, true);
	step(kDr16SwUp, true, false);
	CHECK(quiet() && !handshake.status().active);
	step(kDr16SwMid, false);
	step(kDr16SwUp, false);
	CHECK(quiet());
	// No command until a new confirmation and a deliberate S2 edge.
	step(kDr16SwMid, true);
	step(kDr16SwUp, false);
	CHECK(uart_only() && !handshake.status().can_active);
	state.time_ns += 1000000000ULL;
	step(kDr16SwMid, false);
	CHECK(uart_only());
	state.remote.valid = false;
	state.time_ns += 10000000;
	step(kDr16SwMid, false);
	CHECK(quiet() && !handshake.status().active && !handshake.status().confirmed);
	// Reconfirm after interruption. The original deadline must no longer apply.
	state.remote.valid = true;
	step(kDr16SwMid, true);
	const auto restarted = state.time_ns;
	step(kDr16SwUp, false);
	CHECK(uart_only());
	state.time_ns = restarted + 1999999999ULL;
	step(kDr16SwMid, false);
	CHECK(uart_only());
	state.time_ns = restarted + 2000000000ULL;
	step(kDr16SwMid, false);
	CHECK(reply());
	// Observe a 100 Hz source with no remote. Repeated PDO cycles add no samples.
	HeadHandshake monitor;
	for (int n = 0; n <= 500; ++n) {
		state.time_ns += 1000000;
		monitor.Update(state, false, n % 10 == 0 ? 1 : 0, rx);
	}
	CHECK(monitor.status().heartbeat_online && monitor.status().heartbeat_hz == 100);
	CHECK(monitor.status().heartbeat_count == 51 && !monitor.status().confirmed);
	state.time_ns += 100000000;
	monitor.Update(state, false, 0, rx);
	CHECK(!monitor.status().heartbeat_online && monitor.status().heartbeat_hz == 0);
	CHECK(monitor.status().heartbeat_age_ms == 100);
	state.time_ns += 1000000;
	monitor.Update(state, false, 2, rx);
	CHECK(monitor.status().heartbeat_online && monitor.status().heartbeat_count == 53);
	return 0;
}
