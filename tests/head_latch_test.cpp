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
		tx.can_ready = 1U << 3;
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
		CHECK(frame(kDr16SwMid, 0, true) == 0x07FF);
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
			CHECK(frame(kDr16SwMid, 0, true) == 0x07FF);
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
	// Exercise the normal S1 path with four fresh lift encoders.
	{
		auto sim = state;
		sim.remote.left_switch = kDr16SwMid;
		sim.joints[2].dm_header = 0x12;
		sim.joints[3].dm_header = 0x13;
		RobotControl control(cfg, kBoard1MotorRoles, kBoard1MotorRoleCount);
		MotorOutput output{};
		const auto& lift = control.GetGantryStatus();
		const GantrySlots slots{{14, 15, 4, 5}};
		auto tick = [&](unsigned sw, unsigned cycles, float height) {
			sim.remote.stop_switch = sw;
			for (unsigned i = 0; i < slots.size(); ++i) {
				const auto& axis = cfg.gantry.axes[i];
				auto& joint = sim.joints[slots[i]];
				joint.valid = true;
				joint.pos_total_rad = height * 6.283185307F * axis.reduction /
					(axis.direction * axis.mm_per_turn);
			}
			for (unsigned i = 0; i < cycles; ++i) {
				sim.time_ns += 1000000;
				for (auto& joint : sim.joints) joint.feedback_time_ns = sim.time_ns;
				control.Step(sim, output);
			}
		};
		const float base = cfg.gantry.zero_raise_mm;
		tick(kDr16SwMid, 250, 0);
		tick(kDr16SwMid, 2000, base);
		CHECK(lift.state == GantryState::Holding && lift.phase == GantryPhase::ZeroRaise);
		tick(kDr16SwUp, 500, base);
		CHECK(lift.phase == GantryPhase::LatchRaise && lift.state == GantryState::Moving);
		CHECK(output.command[2] == 2.0F && output.command[3] == 2.0F);
		tick(kDr16SwMid, 2000, base + 10);
		CHECK(lift.state == GantryState::Holding && lift.fault == GantryFault::None);
		tick(kDr16SwUp, 500, base + 10);
		CHECK(lift.phase == GantryPhase::LatchReturn && lift.state == GantryState::Moving);
		CHECK(output.command[2] == -2.0F && output.command[3] == -2.0F);
		tick(kDr16SwMid, 2000, base);
		CHECK(lift.state == GantryState::Holding && lift.fault == GantryFault::None);
	}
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
	// Verify both MIT torque words in the same CAN3 batch.
	gateway::MotorBus latch_bus;
	latch_bus.Configure(kLowerBindings.data(), kLowerBindings.size(), kLowerBindings.size());
	auto lock_frames = [&](int m2, int m3) {
		gateway::CanBatch batch{};
		latch_bus.Encode(out, true, false, true, state.time_ns, batch);
		int codes[2] = {-1, -1};
		for (unsigned i = 0; i < batch.count[3]; ++i) {
			const auto& frame = batch.frames[3][i];
			if (frame.id == 2 || frame.id == 3)
				codes[frame.id - 2] = (frame.data[6] << 8) | frame.data[7];
		}
		return codes[0] == m2 && codes[1] == m3;
	};
	// Neither encoder position selects the direction. Deliberately
	// keep the multi-turn feedback outside the physical travel range.
	a.pos_total_rad = -4.9F;
	b.pos_total_rad = 5.0F;
	a.pos_rad = 1.40F;
	a.dm_header = 0x02;
	b.dm_header = 0x03;
	b.pos_rad = -1.300F;
	state.remote.left_switch = kDr16SwMid;
	step(kDr16SwUp);
	CHECK(off() && out.dm_enable_request.none());
	step(kDr16SwMid);
	CHECK(off() && out.dm_enable_request.test(3) && out.dm_enable_request.test(2));
	a.dm_header = 0x12;
	step(kDr16SwMid);
	CHECK(off() && out.dm_enable_request.test(3) && out.inhibited[2]);
	b.dm_header = 0x13;
	step(kDr16SwUp);
	CHECK(off()); // no enabled feedback at centre yet
	step(kDr16SwMid);
	CHECK(off() && drive.GetLatchStatus().state == LatchState::ReadyToClose);
	step(kDr16SwUp);
	CHECK(out.enable && out.command[3] > 0 && !out.inhibited[3] && !out.inhibited[2] && out.command[2] == 0.05F);
	CHECK(out.command[3] == 0.05F);
	b.pos_rad = 0.014F;
	step(kDr16SwMid, 9);
	CHECK(out.command[3] == 0.05F);
	step(kDr16SwMid);
	CHECK(out.command[3] == 0.10F && out.command[2] == 0.10F);
	step(kDr16SwMid, 379);
	CHECK(out.command[3] < 2.0F && out.command[3] > 1.9F);
	step(kDr16SwMid);
	CHECK(out.command[3] == 2.0F);
	CHECK(out.command[2] == 2.0F && lock_frames(0xB31, 0xB31));
	a.pos_rad = 2.80F;
	step(kDr16SwMid);
	CHECK(out.command[2] == 2.0F && !out.inhibited[2] && out.command[3] == 2.0F);
	CHECK(lock_frames(0xB31, 0xB31));
	a.pos_rad = 2.85F;
	b.pos_rad = 0.051F;
	step(kDr16SwMid, 1998);
	CHECK(lock_frames(0xB31, 0xB31));
	CHECK(out.command[3] == 2.0F && drive.GetLatchStatus().state == LatchState::Closing);
	step(kDr16SwMid);
	CHECK(off() && drive.GetLatchStatus().state == LatchState::Idle);
	CHECK(out.enable && lock_frames(0x7FF, 0x7FF) && drive.GetLatchStatus().fault == LatchFault::None);
	step(kDr16SwMid);
	CHECK(drive.GetLatchStatus().state == LatchState::ReadyToOpen);
	step(kDr16SwUp);
	CHECK(out.command[3] == -0.05F && out.command[2] == -0.05F);
	b.pos_rad = -0.901F;
	step(kDr16SwUp, 390);
	CHECK(out.command[3] == -2.0F && lock_frames(0x4CD, 0x4CD));
	a.pos_rad = 1.35F;
	b.pos_rad = -1.35F;
	step(kDr16SwUp, 1999);
	CHECK(lock_frames(0x4CD, 0x4CD));
	CHECK(out.command[3] == -2.0F && drive.GetLatchStatus().state == LatchState::Opening);
	step(kDr16SwUp);
	CHECK(off() && drive.GetLatchStatus().state == LatchState::Idle);
	step(kDr16SwMid);
	step(kDr16SwUp);
	b.valid = false;
	step(kDr16SwUp);
	CHECK(off() && drive.GetLatchStatus().fault == LatchFault::Feedback);
	CHECK(lock_frames(0x7FF, 0x7FF));
	b.valid = true;
	step(kDr16SwMid);
	step(kDr16SwUp);
	CHECK(off());
	drive.Reset();
	step(kDr16SwMid);
	step(kDr16SwUp);
	b.pos_rad = -1.32F;
	step(kDr16SwUp);
	CHECK(out.command[2] > 0 && out.command[2] == out.command[3]);
	drive.Reset();
	a.pos_rad = 2.80F;
	b.pos_rad = 0.050F;
	step(kDr16SwMid);
	step(kDr16SwUp, 2390);
	CHECK(out.command[3] == 2.0F);
	step(kDr16SwUp);
	CHECK(off() && drive.GetLatchStatus().state == LatchState::Idle);
	CHECK(drive.GetLatchStatus().fault == LatchFault::None);
	CHECK(lock_frames(0x7FF, 0x7FF));
	// The held switch cannot retrigger. The next deliberate edge opens
	// even when neither encoder confirms closure.
	a.pos_rad = 1.40F;
	b.pos_rad = -1.0F;
	step(kDr16SwUp, 500);
	CHECK(off() && drive.GetLatchStatus().state == LatchState::Idle);
	step(kDr16SwMid);
	step(kDr16SwUp);
	CHECK(out.command[2] == -0.05F && out.command[3] == -0.05F);
	a.pos_rad = 2.80F;
	// A lower -t limit starts the hold earlier. An emergency stop cancels it.
	cfg.latch.limit_nm = 0.20F;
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
	CHECK(off() && drive.GetLatchStatus().state == LatchState::Idle);
	step(kDr16SwMid);
	step(kDr16SwUp);
	CHECK(out.command[3] < 0 && drive.GetLatchStatus().state == LatchState::Opening);
	a.pos_rad = 1.40F;
	b.pos_rad = -0.900F;
	step(kDr16SwUp, 2030);
	CHECK(off() && drive.GetLatchStatus().state == LatchState::Idle);
	CHECK(drive.GetLatchStatus().fault == LatchFault::None);
	// The other side must never continue after a lock fault.
	auto start = [&]() {
		drive.Reset();
		a.pos_rad = 1.8F;
		b.pos_rad = -0.5F;
		step(kDr16SwMid);
		step(kDr16SwUp);
	};
	start();
	CHECK(out.command[2] == 0.05F && out.command[3] == 0.05F);
	CHECK(!drive.TriggerActive() && out.command[1] == 0);
	a.valid = false;
	step(kDr16SwUp);
	CHECK(off() && drive.GetLatchStatus().fault == LatchFault::Feedback);
	drive.Reset();
	step(kDr16SwMid);
	step(kDr16SwUp);
	CHECK(off()); // no one-sided start, even after feedback returns
	a.valid = true;
	step(kDr16SwUp);
	CHECK(off());
	for (unsigned bad : {0x02U, 0x13U, 0x82U}) {
		start();
		a.dm_header = bad;
		step(kDr16SwUp);
		CHECK(off() && drive.GetLatchStatus().fault == LatchFault::Feedback);
		a.dm_header = 0x12;
	}
	for (float angle : {1.399F, 2.801F}) {
		start();
		a.pos_rad = angle;
		step(kDr16SwMid);
		CHECK(out.command[2] > 0 && out.command[2] == out.command[3]);
	}
	start();
	b.pos_rad = 0.051F;
	step(kDr16SwMid, 2030);
	CHECK(off() && drive.GetLatchStatus().state == LatchState::Idle);
	CHECK(drive.GetLatchStatus().fault == LatchFault::None);
	start();
	a.pos_rad = 2.80F;
	step(kDr16SwMid);
	a.pos_rad = 2.75F;
	step(kDr16SwMid);
	CHECK(out.command[2] > 0 && out.command[2] == out.command[3]);
	state.head_control = HeadControl::Waiting;
	step(kDr16SwUp);
	CHECK(off());
	state.head_control = HeadControl::Slide;
	start();
	state.time_ns += 11000000;
	b.feedback_time_ns = state.time_ns;
	drive.Step(state, out);
	CHECK(off() && drive.GetLatchStatus().fault == LatchFault::Feedback);
	start();
	a.pos_rad = 2.79995F;
	b.pos_rad = 0.051F;
	step(kDr16SwUp, 2029);
	state.time_ns += 1000000;
	b.feedback_time_ns = state.time_ns;
	drive.Step(state, out);
	// No waiting for an extra feedback sample once peak hold expires.
	CHECK(off() && drive.GetLatchStatus().state == LatchState::Idle);
	step(kDr16SwUp);
	CHECK(off() && drive.GetLatchStatus().state == LatchState::Idle);
	start();
	step(kDr16SwMid);
	state.time_ns += 4000000000ULL;
	step(kDr16SwMid);
	CHECK(off() && drive.GetLatchStatus().fault == LatchFault::Timeout);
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
