/* SPDX-License-Identifier: Apache-2.0 */
#include "heavy_robot/control/robot_control.h"
#include "heavy_robot/topology.h"
#include "heavy_robot/sensors/dr16.h"
#include <cstdio>

#define CHECK(expr) do { if (!(expr)) { std::fprintf(stderr, "line %d: %s\n", __LINE__, #expr); return 1; } } while (false)

int main()
{
	using namespace hr;
	using namespace hr::sensors;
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
	step(kDr16SwMid);
	step(kDr16SwUp);
	CHECK(off() && drive.GetLatchStatus().state == LatchState::Unconfigured);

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
	return 0;
}
