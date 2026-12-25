/* SPDX-License-Identifier: Apache-2.0 */
#include "heavy_robot/control/robot_control.h"
#include "heavy_robot/topology.h"
#include "heavy_robot/module/head_jog.h"
#include "heavy_robot/sensors/dr16.h"
#include "heavy_robot/config.h"
#include "heavy_robot/gateway/slave_channel.h"
#include <cstdio>

#define CHECK(expr) do { if (!(expr)) { std::fprintf(stderr, "line %d: %s\n", __LINE__, #expr); return 1; } } while (false)

int main()
{
	using namespace hr;
	using namespace hr::sensors;
	// Check the actual -J M2 path through the lower board PDO, including off cycles.
	{
		char program[] = "heavy_robot", c[] = "-c", period[] = "600", j[] = "-J", m[] = "M2";
		char* argv[] = {program, c, period, j, m, nullptr};
		Options opts{};
		std::string error;
		CHECK(ParseOptions(5, argv, opts, error) == ParseResult::Ok);
		CHECK(opts.head_test_slot == 2 && opts.cycle_us == 600);
		const auto& board = kTopology[1];
		gateway::SlaveChannel channel;
		channel.Configure(board.bindings, board.binding_count, board.motor_count, board.sensor_source);
		RobotState s{};
		s.time_ns = 1000000;
		s.dt_s = opts.cycle_us * 1e-6F;
		wire::Tx tx{};
		tx.seq = 1;
		tx.can_count[3] = 1;
		gateway::EncodeRecord({0x12, 8, 0, {0x02, 0, 0, 0x7F, 0xF7, 0xFF}}, tx.can[3][0]);
		channel.Update(tx, s.time_ns, s);
		CHECK(s.joints[2].dm_header == 0x02 && s.joints[2].dm_torque_raw == 2047);
		s.operational = s.control_on = s.link_up = s.robot_enabled = s.remote.valid = true;
		s.remote.left_switch = kDr16SwMid;
		HeadJog jog;
		MotorOutput output{};
		auto frame = [&](unsigned sw, float y, bool send) {
			s.remote.stop_switch = sw;
			s.remote.left_y = y;
			jog.Update(s, opts.head_test_slot, opts.limits.torque_nm, output);
			wire::Rx rx{};
			channel.Frame(output, s.operational, true, send, s.time_ns, rx);
			s.time_ns += opts.cycle_us * 1000ULL;
			for (unsigned i = 0; i < rx.can_count[3]; ++i) {
				const auto& rec = rx.can[3][i];
				if (rec.id == 2 && rec.dlc == 8 && !rec.flags)
					return (rec.data[6] << 8) | rec.data[7];
			}
			return -1;
		};
		auto feedback = [&](unsigned header) {
			++tx.seq;
			tx.can[3][0].data[0] = header;
			channel.Update(tx, s.time_ns, s);
			s.remote.valid = true;
			s.remote.left_switch = kDr16SwMid;
		};
		CHECK(frame(kDr16SwMid, 0, false) == -1);
		CHECK(frame(kDr16SwMid, 0, true) == 0xFFFC);
		CHECK(!output.enable && output.dm_enable_request.count() == 1);
		CHECK(frame(kDr16SwMid, 0, true) == 0x07FF);
		CHECK(frame(kDr16SwUp, 0, true) == 0x07FF);
		CHECK(frame(kDr16SwUp, 1, true) == 0x07FF);
		s.time_ns += 50000000ULL;
		CHECK(frame(kDr16SwMid, 0, true) == 0x07FF); // stale
		feedback(0x02);
		CHECK(frame(kDr16SwMid, 0, true) == 0xFFFC);
		feedback(0x12);
		CHECK(frame(kDr16SwMid, 0, true) == 0x07FF);
		CHECK(frame(kDr16SwUp, 0, false) == -1);
		CHECK(frame(kDr16SwUp, 1, true) == 0x0B31);
		CHECK(frame(kDr16SwUp, 1, false) == -1);
		CHECK(frame(kDr16SwUp, 0, true) == 0x07FF);
		CHECK(frame(kDr16SwUp, -1, false) == -1);
		CHECK(frame(kDr16SwUp, -1, true) == 0x04CD);
		feedback(0x02);
		CHECK(frame(kDr16SwUp, -1, true) == 0x07FF && !output.enable);
		feedback(0x12);
		CHECK(frame(kDr16SwUp, -1, true) == 0x07FF);
		for (unsigned bad : {0x82U, 0x13U}) {
			s.time_ns += 50000000ULL;
			feedback(bad);
			CHECK(frame(kDr16SwMid, 0, true) == 0x07FF && output.dm_enable_request.none());
			feedback(0x02);
			CHECK(frame(kDr16SwMid, 0, true) == 0x07FF);
			s.remote.stop = true;
			CHECK(frame(kDr16SwDown, 0, true) == 0x07FF);
			s.remote.stop = false;
			CHECK(frame(kDr16SwMid, 0, true) == 0xFFFC);
		}
	}
	RobotControlConfig cfg{};
	RobotState state{};
	state.head_control = HeadControl::Slide;
	state.operational = state.link_up = state.robot_enabled = state.remote.valid = true;
	state.remote.left_switch = kDr16SwUp;
	state.joint_count = kBoard1MotorRoleCount;
	state.dt_s = 0.001F;
	state.time_ns = 1000000000;
	auto& a = state.joints[2];
	auto& b = state.joints[3];
	a.valid = b.valid = true;
	a.pos_total_rad = 2.2F;
	b.pos_total_rad = -2.2F;
	RobotControl drive(cfg, kBoard1MotorRoles, kBoard1MotorRoleCount);
	MotorOutput out{};
	auto step = [&](unsigned sw, unsigned cycles = 1) {
		state.remote.stop_switch = sw;
		for (unsigned i = 0; i < cycles; ++i) {
			state.time_ns += 1000000;
			a.feedback_time_ns = b.feedback_time_ns = state.time_ns;
			drive.Step(state, out);
		}
	};
	auto off = [&]() { return out.command[2] == 0 && out.command[3] == 0; };
	// Normal Slide mode, only CAN3 ID 3 connected.
	a.valid = false;
	b.dm_header = 0x03;
	b.pos_rad = -1.300F;
	state.remote.left_switch = kDr16SwMid;
	step(kDr16SwUp);
	CHECK(off() && out.dm_enable_request.none());
	step(kDr16SwMid);
	CHECK(off() && out.dm_enable_request.test(3) && out.inhibited[2]);
	b.dm_header = 0x13;
	step(kDr16SwUp);
	CHECK(off()); // no enabled feedback at centre yet
	step(kDr16SwMid);
	CHECK(off() && drive.GetLatchStatus().state == LatchState::Open);
	step(kDr16SwUp);
	CHECK(out.enable && out.command[3] > 0 && !out.inhibited[3] && out.inhibited[2]);
	CHECK(out.command[3] == 0.05F);
	b.pos_rad = 0.014F;
	step(kDr16SwMid, 9);
	CHECK(out.command[3] == 0.05F);
	step(kDr16SwMid);
	CHECK(out.command[3] == 0.10F);
	step(kDr16SwMid, 379);
	CHECK(out.command[3] < 2.0F && out.command[3] > 1.9F);
	step(kDr16SwMid);
	CHECK(out.command[3] == 2.0F);
	b.pos_rad = 0.051F;
	step(kDr16SwMid, 1999);
	CHECK(out.command[3] == 2.0F && drive.GetLatchStatus().state == LatchState::Closing);
	step(kDr16SwMid);
	CHECK(off() && drive.GetLatchStatus().state == LatchState::Closed);
	step(kDr16SwMid);
	step(kDr16SwUp);
	CHECK(out.command[3] == -0.05F && out.command[2] == 0);
	b.pos_rad = -0.901F;
	step(kDr16SwUp, 390);
	CHECK(out.command[3] == -2.0F);
	step(kDr16SwUp, 1999);
	CHECK(out.command[3] == -2.0F && drive.GetLatchStatus().state == LatchState::Opening);
	step(kDr16SwUp);
	CHECK(off() && drive.GetLatchStatus().state == LatchState::Open);
	step(kDr16SwMid);
	step(kDr16SwUp);
	b.valid = false;
	step(kDr16SwUp);
	CHECK(off() && drive.GetLatchStatus().fault == LatchFault::Feedback);
	b.valid = true;
	step(kDr16SwMid);
	step(kDr16SwUp);
	CHECK(off());
	drive.Reset();
	step(kDr16SwMid);
	step(kDr16SwUp);
	b.pos_rad = -1.32F;
	step(kDr16SwUp);
	CHECK(off() && drive.GetLatchStatus().fault == LatchFault::Travel);
	drive.Reset();
	b.pos_rad = 0.050F;
	step(kDr16SwMid);
	step(kDr16SwUp, 2390);
	CHECK(out.command[3] == 2.0F);
	step(kDr16SwUp);
	CHECK(off() && drive.GetLatchStatus().fault == LatchFault::Contact);
	// A lower -t limit starts the hold earlier. An emergency stop cancels it.
	cfg.latch.single_limit_nm = 0.20F;
	drive.Configure(cfg, kBoard1MotorRoles, kBoard1MotorRoleCount);
	b.pos_rad = 0.12F;
	step(kDr16SwMid);
	step(kDr16SwUp, 31);
	CHECK(out.command[3] == 0.20F && drive.GetLatchStatus().state == LatchState::Closing);
	state.remote.stop = true;
	state.robot_enabled = false;
	step(kDr16SwDown);
	CHECK(off());
	state.remote.stop = false;
	state.robot_enabled = true;
	step(kDr16SwMid);
	step(kDr16SwUp, 2030);
	CHECK(out.command[3] == 0.20F);
	step(kDr16SwUp);
	CHECK(off() && drive.GetLatchStatus().state == LatchState::Closed);
	step(kDr16SwMid);
	step(kDr16SwUp);
	CHECK(out.command[3] < 0 && drive.GetLatchStatus().state == LatchState::Opening);
	b.pos_rad = -0.900F; // Equality does not count as open.
	step(kDr16SwUp, 2030);
	CHECK(off() && drive.GetLatchStatus().fault == LatchFault::Contact);
	a.valid = true;
	cfg.latch.single_m3 = false;

	// Mirrored test fixtures only. No mechanical calibration is assumed on the robot.
	cfg.latch.motors[0] = {1.15F, 2.5F, 2.1F, 2.3F, 1.2F, 1.6F, 1, 1.2F};
	cfg.latch.motors[1] = {-2.5F, -1.15F, -2.3F, -2.1F, -1.6F, -1.2F, 1, 1.2F};
	cfg.latch.confirm_ms = 20;
	cfg.latch.timeout_ms = 120;
	drive.Configure(cfg, kBoard1MotorRoles, kBoard1MotorRoleCount);
	step(kDr16SwUp);
	CHECK(off());
	step(kDr16SwMid);
	step(kDr16SwUp, 10);
	CHECK(out.enable && out.command[2] == -0.5F && out.command[3] == 0.5F);
	CHECK(!drive.TriggerActive() && out.command[1] == 0);
	step(kDr16SwUp, 11);
	CHECK(out.command[2] == -1.2F && out.command[3] == 1.2F);
	a.pos_total_rad = 1.4F;
	b.pos_total_rad = -1.4F;
	a.torque_nm = -1;
	step(kDr16SwUp, 21);
	CHECK(out.command[2] == 0 && out.command[3] > 0);
	b.torque_nm = 1;
	step(kDr16SwUp, 30);
	CHECK(off() && drive.GetLatchStatus().state == LatchState::Closed);
	step(kDr16SwMid);
	step(kDr16SwUp);
	CHECK(out.command[2] > 0 && out.command[3] < 0);
	a.pos_total_rad = 2.2F;
	b.pos_total_rad = -2.2F;
	a.torque_nm = 1;
	b.torque_nm = -1;
	step(kDr16SwMid, 21);
	CHECK(drive.GetLatchStatus().state == LatchState::Open);
	CHECK(out.command[2] == 0.05F && out.command[3] == -0.05F);
	state.head_control = HeadControl::Waiting;
	step(kDr16SwUp);
	CHECK(off());
	state.head_control = HeadControl::Slide;
	auto start = [&]() {
		drive.Reset();
		step(kDr16SwMid);
		step(kDr16SwUp);
	};
	start();
	b.valid = false;
	step(kDr16SwUp);
	CHECK(off() && drive.GetLatchStatus().fault == LatchFault::Feedback);
	b.valid = true;
	start();
	b.pos_total_rad = -2.6F;
	step(kDr16SwUp);
	CHECK(off() && drive.GetLatchStatus().fault == LatchFault::Travel);
	b.pos_total_rad = -2.2F;
	start();
	step(kDr16SwMid, 120);
	CHECK(off() && drive.GetLatchStatus().fault == LatchFault::Timeout);
	start();
	a.torque_nm = -1;
	step(kDr16SwMid, 21);
	CHECK(off() && drive.GetLatchStatus().fault == LatchFault::Contact);
	start();
	state.remote.stop = true;
	state.robot_enabled = false;
	step(kDr16SwDown);
	CHECK(off());
	// Bench mode must work with the opposite motor disconnected.
	for (unsigned slot : {2U, 3U, 11U, 13U}) {
		HeadJog jog;
		const float cap = slot < 4 ? 2.00F : 0.30F;
		state.remote = {};
		state.remote.valid = state.robot_enabled = true;
		state.remote.left_switch = kDr16SwMid;
		auto& motor = state.joints[slot];
		motor = {};
		state.joints[slot ^ 1U].valid = false;
		auto pulse = [&](unsigned sw, float stick, float limit = 20.0F) {
			state.remote.stop_switch = sw;
			state.remote.left_y = stick;
			jog.Update(state, slot, limit, out);
			return out.command[slot];
		};
		auto arm = [&] {
			motor.feedback_time_ns = state.time_ns;
			pulse(kDr16SwMid, 0);
			pulse(kDr16SwUp, 0);
		};
		arm();
		CHECK(pulse(kDr16SwUp, 1) == 0); // NO RX
		motor.valid = true;
		if (slot < 4) {
			motor.dm_header = slot;
			CHECK(pulse(kDr16SwMid, 0) == 0 && out.dm_enable_request.test(slot));
			CHECK(pulse(kDr16SwUp, 0) == 0 && out.dm_enable_request.none());
			CHECK(pulse(kDr16SwUp, 1) == 0);
			motor.dm_header = 0x10 | slot;
		}
		CHECK(pulse(kDr16SwUp, 1) == 0);
		arm();
		CHECK(pulse(kDr16SwUp, 1) == cap && out.enable && out.block_manual);
		for (unsigned i = 0; i < state.joint_count; ++i)
			if (i != slot) CHECK(out.inhibited[i] && out.command[i] == 0);
		if (slot == 11 || slot == 13) {
			gateway::MotorBus bus;
			bus.Configure(kLowerBindings.data(), kLowerBindings.size(), kLowerBindings.size());
			gateway::CanBatch frames{};
			bus.Encode(out, true, true, true, state.time_ns, frames);
			unsigned groups = 0, locks = 0;
			for (unsigned ch : {1U, 3U}) {
				for (unsigned i = 0; i < frames.count[ch]; ++i) {
					const auto& frame = frames.frames[ch][i];
					if (ch == 3 && (frame.id == 2 || frame.id == 3)) {
						CHECK(frame.data[6] == 7 && frame.data[7] == 255);
						++locks;
					}
					if (frame.id != 0x200) continue;
					++groups;
					for (unsigned word = 0; word < 4; ++word) {
						const int raw = (frame.data[2 * word] << 8) | frame.data[2 * word + 1];
						const bool selected = slot == 11 ? ch == 1 && word == 3 : ch == 3 && word == 1;
						CHECK(selected ? raw > 0 : raw == 0);
					}
				}
			}
			CHECK(groups == 2 && locks == 2);
		}
		CHECK(pulse(kDr16SwUp, 0) == 0);
		if (slot < 4) {
			CHECK(pulse(kDr16SwUp, -1) == -cap);
			gateway::MotorBus bus;
			bus.Configure(kLowerBindings.data(), kLowerBindings.size(), kLowerBindings.size());
			gateway::CanBatch frames{};
			bus.Encode(out, true, false, true, state.time_ns, frames);
			unsigned locks = 0;
			for (unsigned i = 0; i < frames.count[3]; ++i) {
				const auto& f = frames.frames[3][i];
				if (f.id != 2 && f.id != 3) continue;
				const int torque = ((f.data[6] & 15) << 8) | f.data[7];
				CHECK(f.id == slot ? torque < 2047 : torque == 2047);
				++locks;
			}
			CHECK(locks == 2);
			CHECK(pulse(kDr16SwUp, 1) == 0 && pulse(kDr16SwUp, 1) == 0);
			CHECK(pulse(kDr16SwUp, 0) == 0 && pulse(kDr16SwUp, 1) == cap);
		} else {
			CHECK(pulse(kDr16SwUp, 1) == 0);
		}
		arm();
		CHECK(pulse(kDr16SwUp, -1) == -cap);
		state.time_ns += 11000000;
		CHECK(pulse(kDr16SwUp, -1) == 0);
		motor.feedback_time_ns = state.time_ns;
		CHECK(pulse(kDr16SwUp, -1) == 0);
		arm();
		CHECK(pulse(kDr16SwUp, 1) > 0);
		for (unsigned ms = 1; ms <= 1000; ++ms) {
			state.time_ns += 1000000;
			motor.feedback_time_ns = state.time_ns;
			const bool active = slot < 4 || ms < 200;
			CHECK(pulse(kDr16SwUp, 1) == (active ? cap : 0.0F));
		}
		CHECK(pulse(kDr16SwUp, 0) == 0);
		arm();
		CHECK(pulse(kDr16SwUp, 1) > 0);
		motor.pos_total_rad = 0.11F;
		CHECK(pulse(kDr16SwUp, 1) == (slot < 4 ? cap : 0.0F));
		CHECK(pulse(kDr16SwUp, 0) == 0);
		CHECK(pulse(kDr16SwUp, -1) == (slot < 4 ? -cap : 0.0F));
		arm();
		CHECK(pulse(kDr16SwUp, -1) == -cap);
		motor.vel_rad_s = -2.0F;
		CHECK(pulse(kDr16SwUp, -1) == (slot < 4 ? -cap : 0.0F));
		motor.vel_rad_s = 0;
		CHECK(pulse(kDr16SwUp, 0) == 0);
		arm();
		CHECK(pulse(kDr16SwUp, 1) > 0);
		CHECK(pulse(kDr16SwDown, 1) == 0);
		arm();
		CHECK(pulse(kDr16SwUp, 1, 0.20F) == 0.20F);
		arm();
		CHECK(pulse(kDr16SwUp, -1, 0.20F) == -0.20F);
	}
	return 0;
}
