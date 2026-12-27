/* SPDX-License-Identifier: Apache-2.0 */

#include <array>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>
#include <utility>

#include "heavy_robot/algorithm/mecanum.h"
#include "heavy_robot/command.h"
#include "heavy_robot/control/robot_control.h"
#include "heavy_robot/module/friction.h"
#include "heavy_robot/module/gantry.h"
#include "heavy_robot/module/pitch.h"
#include "heavy_robot/sensors/dr16.h"

namespace {

using namespace hr;

constexpr GantrySlots kSlots{{14, 15, 4, 5}};
constexpr std::array<int, 4> kDirections{{1, -1, 1, -1}};
constexpr float kDt = 0.01F;

void Check(bool condition, const char* message)
{
	if (!condition) {
		std::cerr << message << '\n';
		std::exit(EXIT_FAILURE);
	}
}

GantryConfig MakeConfig()
{
	GantryConfig config;
	config.enabled = true;
	for (std::size_t i = 0; i < kGantryAxes; ++i) {
		config.axes[i] = {kDirections[i], 1.0F, 6.283185307F,
				  -1.0F, 10.0F, 6.0F, 0.15F};
	}
	config.speed_gains.fill({1.0F, 1.0F});
	config.zero_raise_mm = 0.0F;
	config.targets_mm = {{{{4, 4}}, {{0, 0}}, {{0, 0}}, {{0, 3}},
			      {{2, 0}}, {{0, 0}}, {{0, 0}}}};
	config.position_kp = 3.0F;
	config.pair_sync_kp = 4.0F;
	config.group_sync_kp = 4.0F;
	config.sync_speed_limit = 2.0F;
	config.speed_limit = 4.0F;
	config.acceleration = 8.0F;
	config.stop_acceleration = 12.0F;
	config.sync_slow_mm = 0.4F;
	config.sync_stop_mm = 0.8F;
	config.position_tolerance_mm = 0.08F;
	config.velocity_tolerance_mm_s = 0.12F;
	config.settle_s = 0.05F;
	config.phase_timeout_s = 8.0F;
	config.feedback_ms = 50U;
	config.support_ms = 50U;
	return config;
}

struct Simulation {
	GantryConfig config;
	Gantry gantry;
	RobotState robot{};
	MotorOutput output{};
	GantrySupport support{};
	unsigned int mask = kGantrySupportMask;
	bool update_support = true;
	bool feedback = true;
	bool allow_motion = true;

	Simulation() : Simulation(MakeConfig()) {}

	explicit Simulation(GantryConfig simulation_config)
		: config(std::move(simulation_config)), gantry(config, kSlots)
	{
		robot.robot_enabled = true;
		robot.operational = true;
		robot.link_up = true;
		robot.joint_count = 16;
		robot.time_ns = 1000000000ULL;
		robot.dt_s = kDt;
	}

	void Step(GantryRequest request = GantryRequest::None, bool startup_zero = false)
	{
		robot.time_ns += 10000000ULL;
		if (update_support) {
			support = {mask, robot.time_ns};
		}
		for (std::size_t slot : kSlots) {
			JointState& joint = robot.joints[slot];
			joint.valid = feedback;
			if (feedback) {
				joint.feedback_time_ns = robot.time_ns;
			}
		}
		gantry.Update(robot, request, support, allow_motion, output, startup_zero);
	}

	void Simulate()
	{
		for (std::size_t i = 0; i < kGantryAxes; ++i) {
			auto& joint = robot.joints[kSlots[i]];
			const float bias = config.axes[i].support_bias * static_cast<float>(kDirections[i]);
			// Matched rear drives for the nominal trajectory; rear skew is injected separately.
			const float load = i == 0U ? 0.80F : 1.0F;
			joint.vel_rad_s += 0.30F * (load * (output.command[kSlots[i]] - bias) - joint.vel_rad_s);
			joint.pos_total_rad += kDt * joint.vel_rad_s;
		}
		Step();
	}

	template <typename Predicate>
	void SimulateUntil(Predicate done)
	{
		for (unsigned int i = 0; i < 1600; ++i) {
			if (done()) {
				return;
			}
			Simulate();
		}
		Check(false, "held axes did not reach the expected positions");
	}

	void WaitUntil(GantryState state, GantryPhase phase)
	{
		for (unsigned int i = 0; i < 1600; ++i) {
			const auto& status = gantry.Status();
			if (status.state == state && status.phase == phase) {
				return;
			}
			Simulate();
		}
		const auto& status = gantry.Status();
		std::cerr << "expected " << GantryStateName(state) << "/" << GantryPhaseName(phase)
			  << ", got " << GantryStateName(status.state) << "/" << GantryPhaseName(status.phase)
			  << " (" << GantryFaultName(status.fault) << ")\n";
		std::exit(EXIT_FAILURE);
	}

	void ZeroAndRaise()
	{
		Step(GantryRequest::Zero);
		WaitUntil(GantryState::Holding, GantryPhase::ZeroRaise);
		for (std::size_t i = 0; i < kGantryAxes; ++i) {
			Check(std::fabs(gantry.Status().position_mm[i] - config.zero_raise_mm) <=
				  config.position_tolerance_mm,
			      "zero confirmation must raise every axis to the zero target");
		}
	}
};

void CheckManualMotions()
{
	Simulation sim;
	sim.Step(GantryRequest::RaiseAll);
	Check(sim.gantry.Status().configured && !sim.gantry.Status().zeroed &&
	      !sim.output.enable, "uncalibrated start must produce no command");
	sim.mask = 0U;
	sim.Step(GantryRequest::Zero);
	Check(!sim.gantry.Status().zeroed, "zero still requires unloaded support");
	sim.mask = kGantryUnloaded;
	sim.Step(GantryRequest::Zero);
	Check(sim.gantry.Status().state == GantryState::Holding &&
	      sim.gantry.Status().phase == GantryPhase::ZeroRaise && sim.gantry.Status().zeroed,
	      "zero should record calibration and arm the automatic raise");
	sim.WaitUntil(GantryState::Holding, GantryPhase::ZeroRaise);
	for (float mm : sim.gantry.Status().position_mm) {
		Check(std::fabs(mm - sim.config.zero_raise_mm) <=
			      sim.config.position_tolerance_mm,
		      "automatic post-zero raise must reach the configured height");
	}

	sim.update_support = false;
	sim.support = {};
	sim.Step(GantryRequest::RaiseAll);
	sim.WaitUntil(GantryState::Moving, GantryPhase::RaiseAll);
	sim.Step(GantryRequest::LowerAll);
	Check(sim.gantry.Status().phase == GantryPhase::RaiseAll,
	      "a second command must not replace a moving phase");
	sim.WaitUntil(GantryState::Holding, GantryPhase::RaiseAll);
	sim.SimulateUntil([&] {
		const auto height = sim.gantry.Status().position_mm;
		return height[0] > 3.90F && height[2] > 3.90F;
	});
	const auto height = sim.gantry.Status().position_mm;
	Check(height[0] > 3.90F && height[2] > 3.90F && sim.output.enable,
	      "all axes must hold after raising");
	for (unsigned int i = 0; i < 100; ++i) {
		sim.Simulate();
	}
	Check(sim.gantry.Status().state == GantryState::Holding &&
	      sim.gantry.Status().phase == GantryPhase::RaiseAll,
	      "the gantry must hold until another motion request arrives");
	sim.Step(GantryRequest::RaiseFront);
	sim.WaitUntil(GantryState::Moving, GantryPhase::RaiseFront);
	sim.WaitUntil(GantryState::Holding, GantryPhase::RaiseFront);
	Check(sim.gantry.Status().position_mm[2] > 3.90F, "rear must hold until front finishes");
	sim.Step(GantryRequest::RaiseRear);
	sim.WaitUntil(GantryState::Holding, GantryPhase::RaiseRear);
	Check(sim.output.enable, "completed raise must hold until the next command");

	sim.Step(GantryRequest::LowerRear);
	sim.WaitUntil(GantryState::Holding, GantryPhase::LowerRear);
	sim.Step(GantryRequest::LowerFront);
	sim.WaitUntil(GantryState::Holding, GantryPhase::LowerFront);
	sim.Step(GantryRequest::LowerAll);
	sim.WaitUntil(GantryState::Holding, GantryPhase::LowerAll);
	sim.SimulateUntil([&] {
		const auto& status = sim.gantry.Status();
		for (std::size_t i = 0; i < kGantryAxes; ++i) {
			if (std::fabs(status.position_mm[i]) >= 0.09F ||
			    std::fabs(status.velocity_mm_s[i]) >=
				    sim.config.velocity_tolerance_mm_s) {
				return false;
			}
		}
		return true;
	});
	for (float mm : sim.gantry.Status().position_mm) {
		Check(std::fabs(mm) < 0.09F, "down must finish at the configured height");
	}
	sim.Step(GantryRequest::Release);
	Check(sim.output.enable, "release must keep authority until independently supported");
	sim.update_support = true;
	sim.mask = kGantryUnloaded;
	sim.Step(GantryRequest::Release);
	Check(!sim.output.enable && sim.gantry.Status().state == GantryState::Idle &&
	      sim.gantry.Status().zeroed && !sim.gantry.Status().OwnsAxes(),
	      "release should return control after support is confirmed");

	sim.Step(GantryRequest::LowerFront);
	sim.WaitUntil(GantryState::Holding, GantryPhase::LowerFront);
	sim.SimulateUntil([&] {
		const auto height = sim.gantry.Status().position_mm;
		return height[0] > 1.90F && std::fabs(height[2]) < 0.09F;
	});
	Check(sim.gantry.Status().position_mm[0] > 1.90F &&
	      std::fabs(sim.gantry.Status().position_mm[2]) < 0.09F,
	      "a single group can move from idle while the other group holds");
}

void CheckZeroAutoRaise()
{
	GantryConfig config = MakeConfig();
	config.zero_raise_mm = 7.0F;
	Simulation sim(std::move(config));
	sim.Step(GantryRequest::Zero);
	Check(sim.gantry.Status().zeroed &&
	      sim.gantry.Status().state == GantryState::Moving &&
	      sim.gantry.Status().phase == GantryPhase::ZeroRaise,
	      "zero confirmation must start raising toward the configured target");
	sim.WaitUntil(GantryState::Holding, GantryPhase::ZeroRaise);
	for (float mm : sim.gantry.Status().position_mm) {
		Check(std::fabs(mm - 7.0F) <= sim.config.position_tolerance_mm,
		      "post-zero automatic raise must reach 7 mm");
	}

	GantryConfig startup_config = MakeConfig();
	startup_config.zero_raise_mm = 7.0F;
	Simulation startup(std::move(startup_config));
	for (int i = 0; i < 10; ++i) {
		startup.Step(GantryRequest::None, true);
	}
	Check(startup.gantry.Status().zeroed &&
	      startup.gantry.Status().state == GantryState::Moving &&
	      startup.gantry.Status().phase == GantryPhase::ZeroRaise,
	      "startup zero confirmation must also start the automatic raise");
	startup.WaitUntil(GantryState::Holding, GantryPhase::ZeroRaise);
	for (float mm : startup.gantry.Status().position_mm) {
		Check(std::fabs(mm - 7.0F) <= startup.config.position_tolerance_mm,
		      "startup automatic raise must reach 7 mm");
	}

	GantryConfig delayed_config = MakeConfig();
	delayed_config.zero_raise_mm = 7.0F;
	Simulation delayed(std::move(delayed_config));
	delayed.allow_motion = false;
	delayed.Step(GantryRequest::Zero);
	Check(delayed.gantry.Status().zeroed && delayed.gantry.Status().state == GantryState::Idle,
	      "zero without motion enable must wait for the automatic raise");
	delayed.allow_motion = true;
	delayed.Step();
	Check(delayed.gantry.Status().state == GantryState::Moving &&
	      delayed.gantry.Status().phase == GantryPhase::ZeroRaise,
	      "waiting automatic raise must start when motion enable returns");
	delayed.WaitUntil(GantryState::Holding, GantryPhase::ZeroRaise);
	for (float mm : delayed.gantry.Status().position_mm) {
		Check(std::fabs(mm - 7.0F) <= delayed.config.position_tolerance_mm,
		      "delayed automatic raise must reach 7 mm");
	}

	GantryConfig delayed_startup_config = MakeConfig();
	delayed_startup_config.zero_raise_mm = 7.0F;
	Simulation delayed_startup(std::move(delayed_startup_config));
	delayed_startup.allow_motion = false;
	for (int i = 0; i < 10; ++i) {
		delayed_startup.Step(GantryRequest::None, true);
	}
	Check(delayed_startup.gantry.Status().zeroed &&
	      delayed_startup.gantry.Status().state == GantryState::Idle,
	      "startup zero without motion enable must wait for the automatic raise");
	delayed_startup.allow_motion = true;
	delayed_startup.Step();
	Check(delayed_startup.gantry.Status().state == GantryState::Moving &&
	      delayed_startup.gantry.Status().phase == GantryPhase::ZeroRaise,
	      "startup waiting automatic raise must start when motion enable returns");
	delayed_startup.WaitUntil(GantryState::Holding, GantryPhase::ZeroRaise);
	for (float mm : delayed_startup.gantry.Status().position_mm) {
		Check(std::fabs(mm - 7.0F) <= delayed_startup.config.position_tolerance_mm,
		      "delayed startup automatic raise must reach 7 mm");
	}
}

void CheckActiveAxisArrival()
{
	Simulation sim;
	sim.ZeroAndRaise();
	sim.Step(GantryRequest::LowerAll);
	sim.WaitUntil(GantryState::Holding, GantryPhase::LowerAll);
	sim.robot.joints[kSlots[0]].pos_total_rad = 0.2F;
	sim.robot.joints[kSlots[2]].pos_total_rad = 0.2F;
	sim.Step(GantryRequest::RaiseFront);
	Check(sim.gantry.Status().state == GantryState::Moving, "both front axes must arrive");
	sim.robot.joints[kSlots[0]].pos_total_rad = 0.0F;
	sim.robot.joints[kSlots[0]].vel_rad_s = 1.0F;
	sim.Step();
	Check(sim.gantry.Status().state == GantryState::Holding,
		"front arrival immediately completes despite front speed and rear position error");
	sim.Step(GantryRequest::LowerRear);
	Check(sim.gantry.Status().state == GantryState::Moving, "rear trajectory must run");
	// Follow the rear trajectory with the simulated plant.
	for (unsigned int i = 0; i < 500 && sim.gantry.Status().state == GantryState::Moving; ++i) {
		sim.Simulate();
	}
	Check(sim.gantry.Status().state == GantryState::Holding && sim.gantry.Status().fault == GantryFault::None,
		"rear phase completes after its trajectory with the front at target");
}

void CheckRearIndependentLoops()
{
	Simulation a;
	Simulation b;
	a.ZeroAndRaise();
	b.ZeroAndRaise();
	// With identical rear-left feedback, changing only the rear-right speed
	// must not alter the rear-left command: each rear axis owns its speed loop.
	for (auto* sim : {&a, &b}) {
		for (auto slot : kSlots) {
			sim->robot.joints[slot].vel_rad_s = 0.0F;
		}
		sim->robot.joints[kSlots[2]].vel_rad_s = 2.0F;
	}
	b.robot.joints[kSlots[3]].vel_rad_s = 1.0F;
	a.Step();
	b.Step();
	Check(a.output.command[kSlots[2]] == b.output.command[kSlots[2]] &&
	      a.output.command[kSlots[3]] != b.output.command[kSlots[3]],
	      "the two rear axes must use independent speed loops");

	Simulation balanced;
	Simulation split;
	for (auto* sim : {&balanced, &split}) {
		sim->ZeroAndRaise();
		sim->Step(GantryRequest::LowerRear);
	}
	// Opposite shaft directions map to the same mechanism direction.
	balanced.robot.joints[kSlots[2]].vel_rad_s = 1.0F;
	balanced.robot.joints[kSlots[3]].vel_rad_s = -1.0F;
	split.robot.joints[kSlots[2]].vel_rad_s = 1.0F;
	split.robot.joints[kSlots[3]].vel_rad_s = -1.0F;
	split.robot.joints[kSlots[2]].pos_total_rad = -0.2F;
	split.robot.joints[kSlots[3]].pos_total_rad = 0.2F;
	balanced.Step();
	split.Step();
	Check(split.gantry.Status().fault != GantryFault::Synchronization,
	      "matched rear motion must not trigger a synchronization fault");
	split.robot.joints[kSlots[3]].pos_total_rad = -0.6F;
	split.Step();
	Check(split.gantry.Status().fault == GantryFault::Synchronization &&
	      split.gantry.Status().state == GantryState::Stopping &&
	      split.gantry.Status().fault_sync_error_mm >= split.config.sync_stop_mm,
	      "rear travel disparity must stop the moving pair independently of mean speed");

	Simulation hold;
	hold.ZeroAndRaise();
	hold.Step(GantryRequest::LowerAll);
	hold.WaitUntil(GantryState::Holding, GantryPhase::LowerAll);
	hold.robot.joints[kSlots[2]].pos_total_rad = hold.config.sync_stop_mm;
	hold.Step();
	Check(hold.gantry.Status().fault == GantryFault::Synchronization && hold.output.enable,
	      "rear travel disparity while holding must latch a powered stop");

	for (std::size_t missing : {2U, 3U}) {
		Simulation stale;
		stale.ZeroAndRaise();
		stale.Step(GantryRequest::RaiseAll);
		stale.robot.joints[kSlots[missing]].feedback_time_ns -= 60000000ULL;
		stale.robot.time_ns += 10000000ULL;
		stale.gantry.Update(stale.robot, GantryRequest::None, stale.support, true, stale.output);
		Check(stale.gantry.Status().feedback_mask == (15U ^ (1U << missing)) &&
		      stale.gantry.Status().fault == GantryFault::Feedback && !stale.output.enable,
		      "either stale rear encoder must inhibit the lift and identify the missing axis");
	}
}

void CheckFaults()
{
	Simulation correction;
	correction.ZeroAndRaise();
	correction.Step(GantryRequest::RaiseAll);
	correction.robot.joints[kSlots[0]].pos_total_rad += 0.20F;
	correction.Step();
	Check(correction.output.command[kSlots[0]] < -correction.output.command[kSlots[1]],
	      "the leading axis must get a smaller mechanism-direction command");

	Simulation sim;
	sim.ZeroAndRaise();
	sim.Step(GantryRequest::RaiseAll);
	sim.robot.joints[kSlots[0]].pos_total_rad += 0.95F;
	sim.Step();
	Check(sim.gantry.Status().fault == GantryFault::Synchronization &&
	      sim.gantry.Status().state == GantryState::Holding &&
	      sim.gantry.Status().fault_sync_error_mm >= 0.95F,
	      "a large disparity must latch a sync fault");
	Check(sim.output.enable && sim.output.command[kSlots[0]] > 0.0F &&
	      sim.output.command[kSlots[1]] < 0.0F,
	      "a powered sync fault must hold the measured pose with signed output");
	sim.Step(GantryRequest::Retreat);
	Check(sim.gantry.Status().state == GantryState::Holding,
	      "retreat must not start at excessive skew");

	sim.feedback = false;
	sim.Step();
	Check(sim.gantry.Status().state == GantryState::Holding &&
	      sim.gantry.Status().fault == GantryFault::Feedback &&
	      sim.gantry.Status().OwnsAxes() && !sim.gantry.Status().CanOutput() &&
	      !sim.output.enable, "lost feedback must lock control without output");
	sim.feedback = true;
	sim.Step(GantryRequest::RaiseAll);
	Check(sim.gantry.Status().state == GantryState::Holding &&
	      sim.gantry.Status().fault == GantryFault::Feedback && !sim.output.enable,
	      "recovered feedback must not restart a lost-drive fault");
	sim.Step(GantryRequest::Release);
	Check(sim.gantry.Status().state == GantryState::Idle && !sim.gantry.Status().zeroed,
	      "loss of feedback must invalidate the previous zero");

	Simulation expired;
	expired.ZeroAndRaise();
	expired.Step(GantryRequest::RaiseAll);
	expired.WaitUntil(GantryState::Holding, GantryPhase::RaiseAll);
	expired.mask = 0U;
	expired.Step(GantryRequest::Retreat);
	Check(expired.gantry.Status().state == GantryState::Holding &&
	      expired.gantry.Status().phase == GantryPhase::RaiseAll,
	      "retreat must have a support permit before starting");
	expired.mask = kGantryRetreatPermit;
	expired.Step(GantryRequest::Retreat);
	expired.WaitUntil(GantryState::Moving, GantryPhase::Retreat);
	expired.update_support = false;
	for (int i = 0; i < 8; ++i) {
		expired.Simulate();
	}
	Check(expired.gantry.Status().fault == GantryFault::PermissionLost && expired.output.enable,
	      "stale retreat support must stop travel while feedback still permits holding");

	Simulation interrupted;
	interrupted.ZeroAndRaise();
	interrupted.Step(GantryRequest::RaiseAll);
	interrupted.Step(GantryRequest::Stop);
	Check(interrupted.gantry.Status().fault == GantryFault::Stopped, "stop must latch the action");
	interrupted.Step(GantryRequest::RaiseAll);
	Check(interrupted.gantry.Status().state == GantryState::Holding &&
	      interrupted.gantry.Status().fault == GantryFault::Stopped,
	      "a fault hold must reject a new climb");
	interrupted.Step(GantryRequest::Retreat);
	interrupted.WaitUntil(GantryState::Holding, GantryPhase::Retreat);
}

void CheckConsole()
{
	std::string error;
	for (const char* line : {"gantry raise_all", "gantry raise_front", "gantry raise_rear",
		"gantry lower_all", "gantry lower_front", "gantry lower_rear", "gantry zero",
		"gantry retreat", "gantry stop", "gantry release", "gantry support 128"}) {
		Check(command::ParseLine(line, nullptr, 0, Limits{}, error) == Action::Error,
			"console must reject gantry control");
	}
	MotorCommand lift{};
	const MotorRole role = MotorRole::LiftFront;
	CommandTarget target{&lift, 1U, &role, 1U};
	Check(command::ParseLine("t 0 1", &target, 1U, Limits{}, error) == Action::Error &&
		lift.torque_nm == 0.0F, "manual motor command must not drive a lift slot");
	const MotorRole slide_role = MotorRole::Gantry;
	CommandTarget slide_target{&lift, 1U, &slide_role, 1U};
	Check(command::ParseLine("t 0 1", &slide_target, 1U, Limits{}, error) == Action::Error &&
		lift.torque_nm == 0.0F, "manual motor command must not bypass slide synchronization");
	Check(command::ParseLine("gantry status", nullptr, 0, Limits{}, error) ==
		Action::GantryStatus, "console must retain gantry diagnostics");
}

void CheckRobotControlOwnership()
{
	RobotControlConfig config;
	config.gantry = MakeConfig();
	config.chassis.yaw_zero_rad = 0.0F; // Straight stick input drives all four wheels in this fixture.
	config.gantry.sync_stop_mm = 9.0F; // Feedback fixture steps directly to each target.
	RobotControl control(config, kBoard1MotorRoles, kBoard1MotorRoleCount);
	RobotState robot{};
	robot.operational = robot.link_up = robot.robot_enabled = robot.remote.valid = true;
	robot.joint_count = kBoard1MotorRoleCount;
	robot.dt_s = kDt;
	robot.time_ns = 1000000000ULL;
	MotorOutput output;
	const auto step = [&] {
		robot.time_ns += 10000000ULL;
		for (const auto slot : kSlots) {
			robot.joints[slot].valid = true;
			robot.joints[slot].feedback_time_ns = robot.time_ns;
		}
		for (unsigned i = 0; i < 4; ++i)
			robot.joints[control.WheelSlot(i)].feedback_time_ns = robot.time_ns;
		control.Step(robot, output);
	};
	robot.remote.stairs_pressed = true;
	robot.joints[kSlots[0]].vel_rad_s = 1.0F;
	for (int i = 0; i < 20; ++i) step();
	Check(!control.GetGantryStatus().zeroed, "motion must delay startup zero");
	robot.joints[kSlots[0]].vel_rad_s = 0.0F;
	for (int i = 0; i < 20; ++i) step();
	Check(control.GetGantryStatus().zeroed &&
	      control.GetGantryStatus().state == GantryState::Holding &&
	      control.GetGantryStatus().phase == GantryPhase::ZeroRaise,
	      "startup zero must enter the automatic raise phase");
	for (std::size_t i = 0; i < kGantryAxes; ++i) {
		robot.joints[kSlots[i]].pos_total_rad = kDirections[i] * config.gantry.zero_raise_mm;
	}
	for (int i = 0; i < 800 && control.GetGantryStatus().state == GantryState::Moving; ++i) step();
	Check(control.GetGantryStatus().state == GantryState::Holding &&
	      control.GetGantryStatus().phase == GantryPhase::ZeroRaise,
	      "the startup raise must finish at the zero-raise target");
	for (std::size_t i = 0; i < 4; ++i) robot.joints[control.WheelSlot(i)].valid = true;
	const auto& status = control.GetGantryStatus();
	const auto verify_search = [&](bool rear) {
		auto& first = robot.joints[kSlots[rear ? 2 : 0]];
		auto& second = robot.joints[kSlots[rear ? 3 : 1]];
		const auto previous = rear ? GantryPhase::RaiseRear : GantryPhase::LowerRear;
		const auto sample = [&](float a, float b) {
			first.torque_nm = a;
			second.torque_nm = b;
			++first.sample_count;
			++second.sample_count;
			step();
		};
		const auto check_wheels = [&](bool reverse) {
			const int signs[] = {1, -1, -1, 1};
			for (unsigned i = 0; i < 4; ++i) {
				const float rpm = control.Wheels().motor_rpm[i];
				Check(reverse ? rpm * signs[i] > 0 : rpm == 0, "body-frame descent wheel targets");
			}
		};
		Check(status.phase == previous, "must wait before deploying legs");
		if (rear) {
			sample(0, 1);
			check_wheels(true);
			for (unsigned i = 0; i < config.descent.confirm_samples; ++i) sample(0.50F, 0);
			check_wheels(true);
			Check(status.phase == previous, "threshold equality must keep searching");
			for (unsigned i = 0; i < config.descent.confirm_samples; ++i) sample(0.49F, -1);
			check_wheels(true);
			Check(status.phase == previous, "CubeMars-1 torque cannot release the rear legs");
		} else {
			for (unsigned i = 0; i < config.descent.confirm_samples; ++i) {
				sample(0.20F, -0.21F);
				check_wheels(true);
				sample(0.21F, -0.20F);
				check_wheels(true);
			}
			sample(0.21F, -0.21F);
			check_wheels(false);
			Check(status.phase == previous, "front pair needs consecutive samples beyond both thresholds");
		}
		sample(-1, 1);
		check_wheels(true);
		sample(0.51F, -1);
		for (int i = 0; i < 10; ++i) step();
		Check(status.phase == previous, "one repeated frame cannot confirm suspension");
		check_wheels(false);
		if (rear) {
			sample(0.50F, 1); // Reset CubeMars-0 confirmation at the threshold.
			check_wheels(true);
		} else {
			for (unsigned i = 0; i < config.descent.confirm_samples; ++i) sample(0.51F, 1);
			check_wheels(true);
			Check(status.phase == previous, "one free front leg cannot deploy the pair");
		}
		const float second_torque = rear ? 1.0F : -1.0F;
		for (unsigned i = 1; i < config.descent.confirm_samples; ++i) sample(0.51F, second_torque);
		check_wheels(false);
		Check(status.phase == previous, "opposite sign must restart confirmation");
		robot.joints[control.WheelSlot(0)].vel_rad_s = 30;
		sample(0.51F, second_torque);
		Check(status.phase == previous, "wait until wheels stop");
		robot.joints[control.WheelSlot(0)].vel_rad_s = 0;
		sample(0.51F, second_torque);
	};
	const auto run = [&](bool up, const std::array<GantryPhase, 3>& phases) {
		if (!up) {
			robot.remote.chassis_x = 0.5F;
		}
		robot.remote.stairs_pressed = false;
		step();
		robot.remote.stairs_pressed = true;
		step();
		if (!up) {
			for (unsigned i = 0; i < config.descent.search_timeout_ms / 10; ++i) step();
			Check(std::string(status.descent) == "search timeout", "rear search must time out");
			robot.remote.stairs_pressed = false;
			step();
			robot.remote.stairs_pressed = true;
			step();
			robot.joints[kSlots[3]].torque_nm = 1.0F;
			++robot.joints[kSlots[3]].sample_count;
			++robot.joints[kSlots[2]].sample_count;
			step();
			Check(control.Wheels().motor_rpm[0] > 0, "reverse on first fresh pair without waiting for CubeMars-1 torque");
			robot.joints[control.WheelSlot(1)].valid = false;
			step();
			robot.joints[control.WheelSlot(1)].valid = true;
			step();
			Check(std::string(status.descent) == "wheel feedback lost" &&
			      control.Wheels().motor_rpm[0] == 0 && status.phase == GantryPhase::RaiseRear,
			      "restoring wheel feedback must not resume reverse automatically");
			robot.remote.stairs_pressed = false;
			step();
			robot.remote.stairs_pressed = true;
			step();
			verify_search(true);
		}
		for (std::size_t n = 0; n < phases.size(); ++n) {
			const auto phase = phases[n];
			Check(status.phase == phase && status.state == GantryState::Moving, "phase order");
			if (up && n == 2) robot.remote.chassis_x = 0.5F;
			const auto pose = config.gantry.targets_mm[static_cast<std::size_t>(phase)];
			for (std::size_t i = 0; i < kSlots.size(); ++i) {
				const bool front = i < 2;
				if ((front && (phase == GantryPhase::RaiseRear || phase == GantryPhase::LowerRear)) ||
				    (!front && (phase == GantryPhase::RaiseFront || phase == GantryPhase::LowerFront))) continue;
				robot.joints[kSlots[i]].pos_total_rad = kDirections[i] * pose[i / 2];
			}
			/* C-0 through C-3; only the rear pair pushes during a climb. */
			const std::array<float, 4> push_current{
				0.0F, 0.0F, config.stair_rear_current_a[0],
				config.stair_rear_current_a[1]};
			for (int ticks = 0; ticks < 800 && status.state == GantryState::Moving; ++ticks) {
				for (std::size_t i = 0; i < 4; ++i) {
					if (!up) {
						Check(output.command[control.WheelSlot(i)] == 0.0F,
							"the chassis must stop during leg deployment");
					} else {
						const float amps = phase == GantryPhase::RaiseFront ? push_current[i] : 0.0F;
						Check(output.command[control.WheelSlot(i)] == amps, "stair wheel current");
					}
				}
				step();
			}
			Check(status.state == GantryState::Holding && status.fault == GantryFault::None, "phase completion");
			if (!up && n == 0) {
				step();
				verify_search(false);
			} else if (n < 2) {
				const auto holding_since = robot.time_ns;
				while (robot.time_ns - holding_since < 3000000000ULL) {
					Check(status.phase == phase && status.state == GantryState::Holding, "three second dwell");
					for (std::size_t i = 0; i < 4; ++i) {
						if (!up) {
							const int signs[] = {1, -1, -1, 1};
							const bool reverse = robot.time_ns - holding_since < 500000000ULL;
							const float rpm = control.Wheels().motor_rpm[i];
							Check(reverse ? rpm * signs[i] > 0 : rpm == 0,
								"reverse only for the first 500 ms after front deployment");
						} else if (phase == GantryPhase::RaiseFront) {
							const float sign = i < 2 ? 0.0F : (i == 2 ? 1.0F : -1.0F);
							const auto elapsed = robot.time_ns - holding_since;
							const float target = sign * 0.1F * config.chassis.gear_ratio *
								RpmPerRadPerSecond() / config.chassis.geometry.wheel_radius_m;
							Check(std::fabs(control.Wheels().motor_rpm[i] - (elapsed == 20000000ULL ? 0.0F : target)) < 0.01F,
							      "only rear wheels target 0.1 m/s");
							const float amps = output.command[control.WheelSlot(i)];
							if (elapsed == 10000000ULL)
								Check(std::fabs(amps) < 0.01F, "no push at target speed");
							else if (elapsed == 20000000ULL)
								Check(amps == 0.0F, "lost rear feedback stops both wheels");
							else
								Check(amps == sign * 5.0F, "rear drive limited to 5 A from rest");
							auto& wheel = robot.joints[control.WheelSlot(i)];
							wheel.vel_rad_s = elapsed == 0 ? target / RpmPerRadPerSecond() : 0.0F;
							wheel.valid = !(elapsed == 10000000ULL && i == 3);
						} else {
							Check(output.command[control.WheelSlot(i)] == push_current[i],
								"dwell wheel current");
						}
					}
					if (!up && robot.time_ns - holding_since >= 2990000000ULL)
						robot.joints[control.WheelSlot(0)].vel_rad_s = 30;
					step();
				}
				if (!up) {
					Check(status.phase == GantryPhase::LowerFront && status.state == GantryState::Holding,
					      "moving wheel must delay retraction after unloading");
					robot.joints[control.WheelSlot(0)].vel_rad_s = 0;
					step();
				}
				Check(status.phase == phases[n + 1] && status.state == GantryState::Moving,
					"advance after the dwell and wheel stop");
			}
		}
		for (std::size_t i = 0; i < 4; ++i) {
			if (up) {
				Check(output.command[control.WheelSlot(i)] == 0 && output.command[kSlots[i]] != 0,
					"completion must release wheels while holding lifts");
			} else {
				Check(output.command[control.WheelSlot(i)] != 0.0F && output.command[kSlots[i]] != 0,
					"descent completion must leave the chassis with the remote");
			}
		}
		step();
		Check(status.state == GantryState::Holding, "held switch must not start another run");
		for (std::size_t i = 0; i < 4; ++i) {
			Check(output.command[control.WheelSlot(i)] != 0.0F, "held stick must regain wheel control next cycle");
		}
		robot.remote.chassis_x = 0.0F;
	};
	run(true, {GantryPhase::RaiseAll, GantryPhase::RaiseFront, GantryPhase::RaiseRear});
	run(false, {GantryPhase::LowerRear, GantryPhase::LowerFront, GantryPhase::LowerAll});
	robot.remote.stairs_pressed = false;
	step();
	robot.remote.stairs_pressed = true;
	step();
	for (int i = 0; i < 450; ++i) step();
	Check(status.phase == GantryPhase::RaiseAll && status.state == GantryState::Moving,
		"stalled axes must not complete on the trajectory clock");
	robot.robot_enabled = false;
	step();
	Check(status.state == GantryState::Disarmed && !output.enable,
		"remote disable must immediately cut stair outputs");
	for (float command : output.command) Check(command == 0.0F, "disabled outputs must be zero");
	robot.robot_enabled = true;
	step();
	Check(status.state == GantryState::Disarmed, "reconnect with held switch must not restart");
}

void CheckChassisAfterGantryFault()
{
	RobotControlConfig config;
	config.gantry = MakeConfig();
	config.chassis.yaw_zero_rad = 0.0F;
	config.gantry.sync_stop_mm = 9.0F;
	RobotControl control(config, kBoard1MotorRoles, kBoard1MotorRoleCount);
	RobotState robot{};
	robot.operational = robot.link_up = robot.robot_enabled = robot.remote.valid = true;
	robot.joint_count = kBoard1MotorRoleCount;
	robot.dt_s = kDt;
	robot.time_ns = 1000000000ULL;
	for (std::size_t i = 0; i < kChassisWheelCount; ++i) {
		robot.joints[control.WheelSlot(i)].valid = true;
	}
	MotorOutput output;
	bool rear_feedback = true;
	const auto step = [&] {
		robot.time_ns += 10000000ULL;
		for (std::size_t slot : kSlots) {
			robot.joints[slot].valid = true;
			if (rear_feedback || (slot != kSlots[2] && slot != kSlots[3])) {
				robot.joints[slot].feedback_time_ns = robot.time_ns;
			}
		}
		for (std::size_t i = 0; i < kChassisWheelCount; ++i) {
			robot.joints[control.WheelSlot(i)].feedback_time_ns = robot.time_ns;
		}
		control.Step(robot, output);
	};
	for (int i = 0; i < 20; ++i) step();
	Check(control.GetGantryStatus().zeroed, "the fixture must record the startup zero");
	for (std::size_t i = 0; i < kGantryAxes; ++i) {
		robot.joints[kSlots[i]].pos_total_rad = kDirections[i] * config.gantry.zero_raise_mm;
	}
	for (int i = 0; i < 800 && control.GetGantryStatus().state == GantryState::Moving; ++i) step();
	Check(control.GetGantryStatus().state == GantryState::Holding &&
	      control.GetGantryStatus().phase == GantryPhase::ZeroRaise,
	      "the startup raise must finish before the stair sequence");
	for (auto phase : {GantryPhase::RaiseAll, GantryPhase::RaiseFront, GantryPhase::RaiseRear}) {
		robot.remote.stairs_pressed = false;
		step();
		robot.remote.stairs_pressed = true;
		step();
		const auto pose = config.gantry.targets_mm[static_cast<std::size_t>(phase)];
		for (std::size_t i = 0; i < kSlots.size(); ++i) {
			const bool front = i < 2;
			if ((front && (phase == GantryPhase::RaiseRear || phase == GantryPhase::LowerRear)) ||
			    (!front && (phase == GantryPhase::RaiseFront || phase == GantryPhase::LowerFront))) continue;
			robot.joints[kSlots[i]].pos_total_rad = kDirections[i] * pose[i / 2];
		}
		for (int ticks = 0; ticks < 800 && control.GetGantryStatus().state == GantryState::Moving; ++ticks) {
			step();
		}
		const auto holding_since = robot.time_ns;
		while (robot.time_ns - holding_since < 3000000000ULL) step();
	}
	step();
	Check(control.GetGantryStatus().state == GantryState::Holding &&
	      control.GetGantryStatus().fault == GantryFault::None, "the run must complete cleanly");
	robot.remote.stairs_pressed = false;
	step();

	/* One stale rear-lift frame latches the fault and invalidates the zero. */
	rear_feedback = false;
	for (int i = 0; i < 10; ++i) step();
	rear_feedback = true;
	for (int i = 0; i < 5; ++i) step();
	Check(control.GetGantryStatus().fault == GantryFault::Feedback,
	      "stale lift feedback must latch the fault");

	/* The lift keeps a fault, but the chassis must follow the remote again. */
	robot.remote.chassis_x = 0.5F;
	step();
	bool driven = false;
	for (std::size_t i = 0; i < kChassisWheelCount; ++i) {
		driven = driven || output.command[control.WheelSlot(i)] != 0.0F;
	}
	Check(driven && output.enable, "the remote must regain the chassis after a gantry fault");
	robot.remote.chassis_x = 0.0F;
}

void CheckHeadFrameChassis()
{
	/*
	 * The yaw joint counts up when the head turns left (counter-clockwise),
	 * the same direction the head IMU reports, so Heading() is positive with
	 * the head on the left. At +90 degrees of joint angle the head points
	 * left: a forward stick must drive body +y (left), and a left stick must
	 * drive body -x (backward).
	 */
	ChassisConfig config;
	config.yaw_zero_rad = 0.0F;
	const auto wheels = [&config](float x, float y, float head_yaw) {
		Chassis chassis{};
		chassis.Configure(config);
		ChassisCommand command{};
		command.x = x;
		command.y = y;
		WheelTarget out{};
		chassis.Update(command, head_yaw, true, kDt, out);
		return out;
	};
	const float quarter_turn = 1.57079632679F;
	const auto same_wheels = [&](float head_x, float head_y,
				     float body_x, float body_y) {
		const WheelTarget turned = wheels(head_x, head_y, quarter_turn);
		const WheelTarget straight = wheels(body_x, body_y, 0.0F);
		for (std::size_t i = 0; i < kChassisWheelCount; ++i) {
			Check(std::fabs(turned.motor_rpm[i] - straight.motor_rpm[i]) < 0.01F,
			      "head-frame sticks must rotate into the chassis frame");
		}
	};
	same_wheels(1.0F, 0.0F, 0.0F, 1.0F);  /* forward stick -> body left */
	same_wheels(0.0F, 1.0F, -1.0F, 0.0F); /* left stick -> body backward */
}

void CheckChassisRotation()
{
	ChassisConfig config;
	for (float direction : {-1.0F, 1.0F}) {
		Chassis chassis;
		chassis.Configure(config);
		ChassisCommand cmd{};
		cmd.z = direction;
		WheelTarget wheels{};
		chassis.Update(cmd, config.yaw_zero_rad, true, kDt, wheels);
		// With the installed motor signs, pure yaw needs equal signed motor rpm.
		for (float rpm : wheels.motor_rpm) {
			Check(rpm * direction > 0.0F && rpm == wheels.motor_rpm[0],
			      "pure yaw must drive all four motors at the same signed rpm");
		}

		std::array<float, kChassisWheelCount> rates{};
		MecanumInverse(config.geometry, 0.12F, -0.08F, direction * 0.2F, rates);
		float vx, vy, wz;
		MecanumForward(config.geometry, rates, vx, vy, wz);
		Check(std::fabs(vx - 0.12F) < 1e-5F && std::fabs(vy + 0.08F) < 1e-5F &&
		      std::fabs(wz - direction * 0.2F) < 1e-5F,
		      "mixed chassis motion must round-trip through wheel speeds");
	}
}

void CheckYawFeedbackSigns()
{
	/*
	 * Both loops must pull in the same direction: positive heading (head to
	 * the chassis' left) asks for positive, counter-clockwise chassis yaw;
	 * and a head spinning counter-clockwise faster than its target gets
	 * negative torque to slow it. A flipped sign is positive feedback.
	 */
	HeadingFollow follow;
	HeadingFollowConfig follow_config;
	follow_config.enabled = true;
	follow.Configure(follow_config);
	Check(follow.Update(0.2F, 0.0F, true) > 0.0F,
	      "heading follow must command counter-clockwise chassis yaw for positive heading");

	Gimbal gimbal;
	GimbalConfig gimbal_config;
	gimbal_config.mode = GimbalMode::Cascade; /* test the IMU cascade signs */
	gimbal.Configure(gimbal_config);
	JointState motor{};
	motor.valid = true;
	ImuState imu{};
	imu.valid = true;
	imu.yaw_rad = 0.0F;
	imu.yaw_rate_rad_s = 0.0F;
	float torque = 0.0F;
	Check(gimbal.Update({}, motor, imu, kDt, torque) && torque == 0.0F,
	      "gimbal cascade must first hold the current heading");
	imu.yaw_rate_rad_s = 2.0F; /* counter-clockwise head rate from the gyro */
	Check(gimbal.Update({}, motor, imu, kDt, torque) && torque < 0.0F,
	      "gimbal cascade must brake counter-clockwise head rotation");
}

void CheckVisionTargets()
{
	/*
	 * Vision publishes relative increments applied to the current measured
	 * angle: every new sample sets target = current + delta without
	 * accumulating onto previous targets, the extra derivative fields are
	 * ignored, and a timeout hands the axis back to the stick.
	 */
	Gimbal gimbal;
	GimbalConfig gimbal_config;
	gimbal_config.mode = GimbalMode::Cascade;
	gimbal_config.vision_timeout_s = 0.5F;
	gimbal_config.max_lead_rad = 2.0F;
	gimbal.Configure(gimbal_config);
	JointState motor{};
	motor.valid = true;
	ImuState imu{};
	imu.valid = true;
	float torque = 0.0F;
	Check(gimbal.Update({}, motor, imu, kDt, torque),
	      "gimbal cascade must run for the vision test");

	gimbal.SetVisionTarget(0.2F, true);
	Check(gimbal.Update({}, motor, imu, kDt, torque) &&
	      gimbal.VisionActive() &&
	      std::fabs(gimbal.TargetRad() - 0.2F) < 1e-4F,
	      "relative yaw increment from 0 must set target to 0.2");
	Check(gimbal.Update({}, motor, imu, kDt, torque) &&
	      std::fabs(gimbal.TargetRad() - 0.2F) < 1e-4F,
	      "a consumed vision target must persist");

	/* The latest increment replaces earlier ones instead of accumulating. */
	gimbal.SetVisionTarget(0.05F, true);
	Check(gimbal.Update({}, motor, imu, kDt, torque) &&
	      std::fabs(gimbal.TargetRad() - 0.05F) < 1e-4F,
	      "latest yaw increment must replace the previous target");
	gimbal.SetVisionTarget(0.03F, true);
	gimbal.SetVisionTarget(0.02F, true);
	imu.yaw_rad = 0.1F;
	Check(gimbal.Update({}, motor, imu, kDt, torque) &&
	      std::fabs(gimbal.TargetRad() - 0.12F) < 1e-4F,
	      "increments published between cycles must apply to current yaw without accumulating");

	for (int i = 0; i < 60; ++i) {
		gimbal.Update({}, motor, imu, kDt, torque);
	}
	Check(!gimbal.VisionActive(),
	      "vision takeover must expire after the timeout");
	const float held = gimbal.TargetRad();
	Check(gimbal.Update({0.5F}, motor, imu, kDt, torque) &&
	      gimbal.TargetRad() > held,
	      "stick must take over after the vision timeout");

	imu.yaw_rad = 0.4F;
	gimbal.SetVisionTarget(-0.3F, true);
	Check(gimbal.Update({}, motor, imu, kDt, torque) &&
	      std::fabs(gimbal.TargetRad() - 0.1F) < 1e-4F,
	      "relative yaw increment must apply to the current heading");
	gimbal.SetVisionTarget(0.0F, false);
	gimbal.Update({}, motor, imu, kDt, torque);
	Check(!gimbal.VisionActive(),
	      "valid=false must clear vision takeover");

	Pitch pitch;
	PitchConfig pitch_config;
	pitch_config.vision_timeout_s = 0.5F;
	pitch.Configure(pitch_config);
	JointState pitch_motor{};
	pitch_motor.valid = true;
	pitch_motor.pos_total_rad = pitch_config.offset_rad + 0.1F; /* mech angle 0.1 */
	float pitch_torque = 0.0F;
	Check(pitch.Update(0.0F, pitch_motor, kDt, pitch_torque) &&
	      pitch.Armed(),
	      "pitch must arm at the current mechanism angle");
	pitch.SetVisionTarget(0.1F, true);
	pitch.SetVisionTarget(0.05F, true);
	Check(pitch.Update(0.0F, pitch_motor, kDt, pitch_torque) &&
	      pitch.VisionActive() &&
	      std::fabs(pitch.TargetRad() - 0.15F) < 1e-4F,
	      "latest pitch increment must apply to current mechanism angle");
	pitch.SetVisionTarget(1.0F, true);
	pitch.Update(0.0F, pitch_motor, kDt, pitch_torque);
	Check(std::fabs(pitch.TargetRad() - pitch_config.max_rad) < 1e-5F,
	      "pitch target must clamp to the mechanism limit");
}

void CheckFrictionSpeedOnly()
{
	FrictionConfig config;
	Friction friction;
	friction.Configure(config);
	JointState motor{};
	motor.valid = true;
	for (std::size_t i = 0; i < kFrictionWheelCount; ++i) {
		float current = 0.0F;
		motor.vel_rad_s = config.direction[i] * config.speed_rpm / RpmPerRadPerSecond();
		Check(friction.Update(i, config.switch_position, motor, kDt, current) &&
		      std::fabs(current) < 1e-4F, "no extra current at target on fresh PID");
		Check(friction.Update(i, 0U, motor, kDt, current) &&
		      current == -config.direction[i] * config.brake_current_a,
		      "switch off must retain friction braking");
	}
}

void CheckVisionFeedMode()
{
	RobotControlConfig config;
	config.gantry.enabled = false;
	config.gimbal.mode = GimbalMode::Off;
	config.gimbal.vision_timeout_s = 0.5F;
	config.trigger.fill_torque_nm = 2.0F;
	config.trigger.pre_feed_torque_nm = 3.0F;
	config.trigger.hold_torque_nm = 1.0F;
	config.trigger.torque_nm = 10.0F;
	RobotControl control(config, kBoard1MotorRoles, kBoard1MotorRoleCount);
	RobotState robot{};
	robot.operational = robot.link_up = robot.robot_enabled = true;
	robot.remote.valid = true;
	robot.joint_count = kBoard1MotorRoleCount;
	robot.dt_s = kDt;
	robot.time_ns = 1000000000ULL;
	JointState& feed = robot.joints[1]; /* MotorRole::Trigger slot */
	feed.valid = true;
	feed.vel_rad_s = 0.0F;
	MotorOutput output;
	const auto step = [&] {
		robot.time_ns += 10000000ULL;
		feed.feedback_time_ns = robot.time_ns;
		control.Step(robot, output);
	};
	/* Arm the remote with one zero cycle. */
	step();
	robot.remote.left_switch = sensors::kDr16SwUp;
	step();
	Check(output.command[1] != 0.0F && control.TriggerActive(),
	      "remote switch must run the feed wheel");

	const float expected_period =
		kDt + config.trigger.hold_duration_s +
		config.trigger.feed_interval_s + config.trigger.fill_detect_s;
	for (auto sw : {sensors::kDr16SwMid, sensors::kDr16SwDown}) {
		robot.remote.left_switch = sw;
		for (auto mode : {1U, 2U}) {
			control.SetVisionMode(mode);
			step();
			Check(output.command[1] == 0 && !control.TriggerActive() &&
			      control.VisionModeValue() == static_cast<std::int8_t>(mode),
			      "remote switch must inhibit vision preparation and feed");
		}
	}
	robot.remote.left_switch = sensors::kDr16SwUp;
	control.SetVisionMode(1U);
	step();
	Check(std::fabs(output.command[1] - config.trigger.fill_torque_nm) < 1e-5F &&
	      control.TriggerActive(),
	      "vision mode 1 must start in fill detection");
	for (int i = 0; i < 400; ++i) {
		control.SetVisionMode(1U);
		step();
		Check(output.command[1] == config.trigger.fill_torque_nm && control.TriggerActive(),
		      "vision mode 1 must stay ready without starting pre-feed");
	}

	control.SetVisionMode(2U);
	step();
	Check(output.command[1] == config.trigger.pre_feed_torque_nm,
	      "switching from ready to mode 2 must start pre-feed without refilling");
	step();
	Check(output.command[1] == config.trigger.torque_nm,
	      "mode 2 must enter feed after pre-feed");

	feed.pos_total_rad += config.trigger.step_rad;
	bool back_to_hold = false;
	bool retriggered = false;
	int period_steps = 0;
	for (int i = 0; i < 400; ++i) {
		control.SetVisionMode(2U);
		step();
		++period_steps;
		if (std::fabs(output.command[1] - config.trigger.hold_torque_nm) < 1e-5F) {
			back_to_hold = true;
		}
		if (back_to_hold &&
		    std::fabs(output.command[1] - config.trigger.torque_nm) < 1e-5F) {
			retriggered = true;
			break;
		}
	}
	Check(back_to_hold && retriggered &&
	      std::fabs(static_cast<float>(period_steps) * kDt - expected_period) <= 0.05F,
	      "vision mode 2 must keep firing at the configured period");

	robot.remote.left_switch = sensors::kDr16SwMid;
	step();
	Check(output.command[1] == 0 && !control.TriggerActive(),
	      "releasing the switch during vision feed must cut torque immediately");
	robot.remote.left_switch = sensors::kDr16SwUp;
	control.SetVisionMode(2U);
	step();
	Check(output.command[1] == config.trigger.fill_torque_nm && control.TriggerActive(),
	      "reopening the switch must restart fill detection");

	/* 0→2 同样走启动分支：先填满检测，填满后立即开火。 */
	control.SetVisionMode(0U);
	step();
	control.SetVisionMode(2U);
	step();
	Check(std::fabs(output.command[1] - config.trigger.fill_torque_nm) < 1e-5F &&
	      control.TriggerActive(),
	      "vision mode 2 must start in fill detection");
	bool fired = false;
	int second_first = 1;
	for (int i = 0; i < 400; ++i) {
		control.SetVisionMode(2U);
		step();
		++second_first;
		if (std::fabs(output.command[1] - config.trigger.torque_nm) < 1e-5F) {
			fired = true;
			break;
		}
	}
	Check(fired &&
	      std::fabs(static_cast<float>(second_first) * kDt -
			config.trigger.fill_detect_s) <= 0.05F,
	      "vision mode 2 must fire immediately after fill detection");

	/* Fresh mode 0 cuts torque even while the remote switch is pressed. */
	robot.remote.left_switch = sensors::kDr16SwUp;
	control.SetVisionMode(0U);
	step();
	Check(output.command[1] == 0.0F && !control.TriggerActive(),
	      "vision mode 0 must cut feed torque");

	/* Once vision stops updating, the remote switch takes over again. */
	control.SetVisionMode(1U);
	step();
	for (int i = 0; i < 55; ++i) {
		step();
	}
	Check(std::fabs(output.command[1] - config.trigger.fill_torque_nm) < 1e-5F &&
	      control.TriggerActive(),
	      "remote switch must take over after vision mode expires");
	robot.remote.left_switch = sensors::kDr16SwMid;
	step();
	Check(output.command[1] == 0 && !control.TriggerActive(),
	      "remote release must also stop manual feed after vision timeout");
}

void CheckFeedDeadline()
{
	for (bool vision : {false, true}) {
		TriggerConfig config;
		config.fill_detect_s = 0.0F;
		config.feed_timeout_s = 0.03F;
		config.hold_duration_s = 0.1F;
		config.feed_interval_s = 0.0F;
		config.feed_max_speed_rad_s = config.max_speed_rad_s + 4.0F;
		Trigger trigger;
		trigger.Configure(config);
		JointState motor{};
		motor.valid = true;
		float torque = 0.0F;
		std::uint64_t now = 1000000000ULL;
		const auto step = [&] {
			return vision
				? trigger.UpdateVision(2U, motor, kDt, now, torque)
				: trigger.Update(true, motor, kDt, now, torque);
		};
		for (int i = 0; i < 30; ++i) {
			now += 10000000ULL;
			if (step() && torque == config.torque_nm) break;
		}
		Check(torque == config.torque_nm, "must enter feed");
		const auto start = now;
		/* 位置环使用独立速度上限，速度反馈产生阻尼。 */
		motor.vel_rad_s = config.max_speed_rad_s + 1.0F;
		now = start + 5000000ULL;
		Check(step() && torque > 0.0F && torque < config.torque_nm,
		      "feed must use feed_max_speed_rad_s instead of max_speed_rad_s");
		motor.vel_rad_s = config.feed_max_speed_rad_s + 1.0F;
		now = start + 10000000ULL;
		Check(!step() && torque == 0.0F,
		      "overspeed must cut feed above feed_max_speed_rad_s");
		// 即使一直超速，截止时间也不能推迟，恢复反馈不允许自动重试。
		now = start + 30000000ULL;
		Check(!step() && torque == 0.0F && trigger.TimedOut() && !trigger.Faulted(),
		      "debug timeout must cut torque separately from fault");
		motor.vel_rad_s = 0.0F;
		now += 1000000000ULL;
		Check(!step() && torque == 0.0F, "timeout must latch until release");
		if (vision) trigger.UpdateVision(0U, motor, kDt, now, torque);
		else trigger.Update(false, motor, kDt, now, torque);
		Check(!trigger.TimedOut(), "release must clear timeout");
		Check(step() && torque == config.torque_nm, "must restart after release");
		now += 30000000ULL;
		motor.valid = false;
		Check(!step() && torque == 0.0F && trigger.Faulted() && !trigger.TimedOut(),
		      "lost feedback at deadline must still fault");
		motor.valid = true;
		Check(!step() && torque == 0.0F, "must not resume interrupted position loop");
		config.debug_timeout = false;
		trigger.Configure(config);
		Check(step() && torque == config.pre_feed_torque_nm,
		      "reset must start with pre-feed kick");
		now += 10000000ULL;
		Check(step(), "must enter feed after pre-feed kick");
		now += 30000000ULL;
		Check(!step() && trigger.Faulted() && !trigger.TimedOut(),
		      "normal timeout must still fault");
	}
}

void CheckTriggerFillDetect()
{
	TriggerConfig config;
	config.fill_torque_nm = 2.0F;
	config.hold_torque_nm = 1.0F;
	config.feed_timeout_s = 0.5F;
	config.feed_max_speed_rad_s = config.max_speed_rad_s + 4.0F;
	Trigger trigger;
	trigger.Configure(config);
	JointState motor{};
	motor.valid = true;
	motor.vel_rad_s = 1.0F; /* still moving: not full yet */
	const float dt = 0.01F;
	float torque = 0.0F;
	std::uint64_t now_ns = 0U;
	const auto step = [&] {
		now_ns += 10000000ULL;
		return trigger.Update(true, motor, dt, now_ns, torque);
	};
	Check(step() &&
	      std::fabs(torque - config.fill_torque_nm) < 1e-5F,
	      "fill detection must push at fill_torque while the wheel moves");
	motor.vel_rad_s = config.max_speed_rad_s + 1.0F;
	Check(!step() && torque == 0.0F,
	      "trigger must cut torque above the speed cap");

	motor.vel_rad_s = 0.0F;
	for (int i = 0; i < 12; ++i) step();
	motor.vel_rad_s = 1.0F;
	Check(step() && torque == config.fill_torque_nm, "motion must restart fill detection");
	motor.pos_total_rad = 3.0F; // 预填充期间的位移不计入进给。
	motor.vel_rad_s = 0.05F; /* near stationary */
	const int fill_steps =
		static_cast<int>(config.fill_detect_s / dt + 0.5F);
	for (int i = 0; i < fill_steps - 1; ++i) {
		Check(step() &&
		      std::fabs(torque - config.fill_torque_nm) < 1e-5F,
		      "fill detection must stay at fill_torque before fill_detect_s");
	}
	int detect_steps = fill_steps - 1;
	bool fired = false;
	for (int i = 0; i < 5; ++i) {
		step();
		++detect_steps;
		if (std::fabs(torque - config.torque_nm) < 1e-5F) {
			fired = true;
			break;
		}
	}
	Check(fired && std::fabs(static_cast<float>(detect_steps) * dt -
				 config.fill_detect_s) <= 0.02F,
	      "low speed for fill_detect_s must fire immediately at high torque");

	const float target = 3.0F + 6.28F / 6.0F;
	motor.pos_total_rad = target - 0.1F;
	motor.pos_rad = motor.pos_total_rad - 6.28F;
	motor.vel_rad_s = 0.0F;
	Check(step() && std::fabs(torque - config.position_kp * 0.1F) < 1e-4F,
	      "position loop must use the fixed multi-turn target across wrap");
	motor.pos_total_rad = target;
	motor.vel_rad_s = 1.0F;
	Check(step() && torque < 0.0F, "moving through target must brake before hold");
	motor.pos_total_rad += 0.1F;
	motor.vel_rad_s = 0.0F;
	Check(step() && torque < 0.0F, "overshoot must reverse correction");
	motor.pos_total_rad = target;
	Check(step() && torque == config.hold_torque_nm,
	      "settled position must enter hold");

	/* 保持阶段同样做速度纠察。 */
	motor.vel_rad_s = config.max_speed_rad_s + 2.0F;
	Check(!step() && torque == 0.0F,
	      "hold phase must cut torque above the speed cap");
	motor.vel_rad_s = 0.05F;

	int tail_steps = 0;
	bool restarted = false;
	for (; tail_steps < 600; ++tail_steps) {
		Check(step(),
		      "hold and feed interval must stay driven");
		if (std::fabs(torque - config.fill_torque_nm) < 1e-5F) {
			++tail_steps;
			restarted = true;
			break;
		}
		Check(std::fabs(torque - config.hold_torque_nm) < 1e-5F,
		      "hold and feed interval must keep hold_torque (no unloading)");
	}
	Check(restarted &&
	      std::fabs(static_cast<float>(tail_steps) * dt -
			(config.hold_duration_s + config.feed_interval_s)) <= 0.04F,
	      "hold and 2 s feed interval must keep hold_torque then restart detection");
	motor.pos_total_rad += 0.4F;
	motor.vel_rad_s = 0.0F;
	for (int i = 0; i < fill_steps + 1; ++i) step();
	Check(torque == config.torque_nm, "new fill must start a fresh stroke");
	motor.pos_total_rad += 6.28F / 6.0F;
	Check(step() && torque == config.hold_torque_nm, "new stroke must use new fill origin");
}

void CheckChassisFollow()
{
	/*
	 * Chassis follow must only run with the IMU cascade holding the head:
	 * in encoder mode the gimbal holds the joint angle itself, so chasing it
	 * with the wheels would spin forever.
	 */
	const auto run = [](GimbalMode mode, bool follow_enabled, float yaw_rad,
			    MotorOutput& output) {
		RobotControlConfig config;
		config.gantry.enabled = false;
		config.chassis.yaw_zero_rad = 0.0F;
		config.gimbal.mode = mode;
		config.follow.enabled = follow_enabled;
		RobotControl control(config, kBoard1MotorRoles, kBoard1MotorRoleCount);
		RobotState robot{};
		robot.operational = robot.link_up = robot.robot_enabled = true;
		robot.remote.valid = true;
		robot.joint_count = kBoard1MotorRoleCount;
		robot.dt_s = kDt;
		robot.time_ns = 1000000000ULL;
		robot.imu.valid = true;
		robot.imu.yaw_rad = 0.0F;
		JointState& yaw = robot.joints[0];
		yaw.valid = true;
		yaw.pos_rad = yaw_rad;
		yaw.pos_total_rad = yaw_rad;
		yaw.feedback_time_ns = robot.time_ns;
		for (std::size_t i = 0; i < kChassisWheelCount; ++i) {
			robot.joints[control.WheelSlot(i)].valid = true;
			robot.joints[control.WheelSlot(i)].feedback_time_ns = robot.time_ns;
		}
		control.Step(robot, output);
	};
	const auto wheels_driven = [](const MotorOutput& output) {
		std::array<bool, 4> seen{};
		for (const auto slot : {6U, 7U, 8U, 9U}) {
			seen[slot - 6U] = output.command[slot] != 0.0F;
		}
		return seen[0] || seen[1] || seen[2] || seen[3];
	};

	MotorOutput positive;
	run(GimbalMode::Cascade, true, 0.2F, positive);
	Check(wheels_driven(positive),
	      "chassis follow must rotate the wheels toward a positive yaw offset");

	MotorOutput negative;
	run(GimbalMode::Cascade, true, -0.2F, negative);
	for (const auto slot : {6U, 7U, 8U, 9U}) {
		Check(positive.command[slot] < 0.0F && negative.command[slot] > 0.0F,
		      "follow must map positive yaw error to negative motor commands and vice versa");
	}

	MotorOutput encoder;
	run(GimbalMode::Encoder, true, 0.2F, encoder);
	Check(!wheels_driven(encoder),
	      "chassis follow must stay off outside the IMU cascade");

	MotorOutput disabled;
	run(GimbalMode::Cascade, false, 0.2F, disabled);
	Check(!wheels_driven(disabled),
	      "chassis follow must stay off when disabled in config");
}

void CheckReconnectRaise()
{
	GantryConfig config = MakeConfig();
	config.zero_raise_mm = 3.0F;
	Simulation sim(config);
	auto step = [&] { sim.Step(GantryRequest::None, true); };
	const auto& status = sim.gantry.Status();
	sim.robot.remote.valid = true;
	for (int i = 0; i < 10; ++i) step();
	sim.WaitUntil(GantryState::Holding, GantryPhase::ZeroRaise);
	auto disconnect = [&](float height) {
		sim.robot.remote.valid = sim.robot.robot_enabled = false;
		step();
		Check(status.state == GantryState::Disarmed && !sim.output.enable, "disconnect cuts lift");
		for (std::size_t i = 0; i < kGantryAxes; ++i) {
			auto& joint = sim.robot.joints[kSlots[i]];
			joint.pos_total_rad = height * kDirections[i];
			joint.vel_rad_s = 0;
		}
		step();
		sim.robot.remote.valid = sim.robot.robot_enabled = true;
	};
	for (float height : {0.0F, 1.0F}) {
		disconnect(height);
		sim.robot.remote.stop = true;
		sim.robot.robot_enabled = false;
		for (int i = 0; i < 10; ++i) step();
		Check(!sim.output.enable, "stop must block reconnect lift");
		sim.robot.remote.stop = false;
		sim.robot.robot_enabled = true;
		sim.robot.joints[kSlots[0]].vel_rad_s = 1;
		for (int i = 0; i < 10; ++i) step();
		Check(!sim.output.enable, "wait for falling axes to settle");
		sim.robot.joints[kSlots[0]].vel_rad_s = 0;
		step();
		Check(!sim.output.enable, "require sustained stationary feedback");
		for (int i = 0; i < 10; ++i) step();
		Check(status.state == GantryState::Moving && status.phase == GantryPhase::ZeroRaise,
		      "reconnect must start a fresh lift");
		sim.WaitUntil(GantryState::Holding, GantryPhase::ZeroRaise);
		for (std::size_t i = 0; i < kGantryAxes; ++i)
			Check(std::fabs(sim.robot.joints[kSlots[i]].pos_total_rad * kDirections[i] -
			      config.zero_raise_mm) <= config.position_tolerance_mm, "retain original zero");
	}
	disconnect(6.0F);
	for (int i = 0; i < 10; ++i) step();
	Check(!sim.output.enable, "never retract elevated supports on reconnect");
	disconnect(0.0F);
	sim.feedback = false;
	step();
	sim.feedback = true;
	for (int i = 0; i < 10; ++i) step();
	Check(!sim.output.enable && status.fault == GantryFault::Feedback, "retain feedback fault");
}

void CheckRemoteDisable()
{
	for (const bool wait_for_hold : {false, true}) {
		Simulation sim;
		sim.ZeroAndRaise();
		sim.Step(GantryRequest::RaiseAll);
		if (wait_for_hold) {
			sim.WaitUntil(GantryState::Holding, GantryPhase::RaiseAll);
		}
		sim.robot.robot_enabled = false;
		sim.Step(GantryRequest::RaiseFront);
		Check(sim.gantry.Status().state == GantryState::Disarmed && !sim.output.enable &&
		      !sim.gantry.Status().CanOutput(), "remote loss must cut output in the same update");
		for (auto slot : kSlots) {
			Check(sim.output.command[slot] == 0.0F, "all four lift commands must be zero");
			sim.robot.joints[slot].vel_rad_s = 0.0F;
		}
		sim.robot.robot_enabled = true;
		sim.Step();
		Check(!sim.output.enable, "reenabling the remote must not replay the old target");
		sim.Step(GantryRequest::LowerAll);
		const auto expected = wait_for_hold ? GantryState::Moving : GantryState::Holding;
		Check(sim.gantry.Status().state == expected && sim.output.enable,
		      "a fresh motion request can start from the measured position");
	}
}

void CheckInhibitedCanOutput()
{
	gateway::MotorBus bus;
	bus.Configure(kLowerBindings.data(), kLowerBindings.size(), kBoard1MotorRoleCount);
	MotorOutput output;
	output.enable = true;
	output.command_count = kBoard1MotorRoleCount;
	output.command.fill(1.0F);
	for (std::size_t i = 0; i < kBoard1MotorRoleCount; ++i) {
		output.inhibited.set(i, IsGantryMotor(kBoard1MotorRoles[i]));
	}
	Check(output.inhibited.count() == kSlots.size(), "the interlock must cover exactly four lift axes");
	for (auto slot : kSlots) {
		Check(output.inhibited[slot], "each front and rear lift must be inhibited");
	}
	gateway::CanBatch batch;
	bus.Encode(output, true, true, true, 1000000000ULL, batch);
	unsigned int neutral_frames = 0;
	for (unsigned int channel = 0; channel < wire::kCanChannels; ++channel) {
		for (unsigned int i = 0; i < batch.count[channel]; ++i) {
			const auto& frame = batch.frames[channel][i];
			if ((channel == kLowerBindings[4].channel && frame.id == kLowerBindings[4].control_id) ||
			    (channel == kLowerBindings[5].channel && frame.id == kLowerBindings[5].control_id)) {
				Check(frame.data[6] == 0x07 && frame.data[7] == 0xff,
				      "an inhibited CubeMars with stale feedback must receive neutral torque");
				++neutral_frames;
			} else if (channel == 3 && frame.id == 0x200) {
				for (const auto byte : frame.data) {
					Check(byte == 0, "inhibited C620 slots must receive zero current");
				}
				++neutral_frames;
			}
		}
	}
	Check(neutral_frames == 3, "both rear lift frames and the front lift group must be sent");
}

void CheckCubeMarsEnableOnce()
{
	gateway::MotorBus bus;
	bus.Configure(kLowerBindings.data(), kLowerBindings.size(),
		      kBoard1MotorRoleCount);

	/* One fresh rear-left feedback frame so the drive is not in recovery. */
	wire::Tx tx{};
	constexpr auto rear = kLowerBindings[4];
	tx.can_count[rear.channel] = 1U;
	tx.can[rear.channel][0].id = rear.feedback_id;
	tx.can[rear.channel][0].dlc = 6U;
	RobotState state{};
	bus.Update(tx, true, 1000000000ULL, state);
	Check(state.joints[4].valid, "CubeMars feedback must mark the rear lift valid");

	MotorOutput output;
	output.enable = true;
	output.command_count = kBoard1MotorRoleCount;
	output.command[4] = 1.0F;

	gateway::CanBatch batch;
	const auto cube_frame = [&batch, &rear]() -> const gateway::CanFrame* {
		for (unsigned int i = 0; i < batch.count[rear.channel]; ++i) {
			if (batch.frames[rear.channel][i].id == rear.control_id) {
				return &batch.frames[rear.channel][i];
			}
		}
		return nullptr;
	};

	bus.Encode(output, true, true, true, 1000000000ULL, batch);
	const gateway::CanFrame* frame = cube_frame();
	Check(frame != nullptr && frame->data[7] == 0xFCU,
	      "the first CubeMars frame must be the enable frame");

	bus.Encode(output, true, true, true, 1000000000ULL, batch);
	frame = cube_frame();
	Check(frame != nullptr && frame->data[7] != 0xFCU,
	      "the next CubeMars frame must be the control frame");

	bus.Encode(output, true, true, true, 1000000000ULL, batch);
	frame = cube_frame();
	Check(frame != nullptr && frame->data[7] != 0xFCU,
	      "one enable frame is enough; later frames are control frames");
}

void CheckRoleBinding()
{
	RobotControlConfig config;
	config.gantry = MakeConfig();
	std::array<MotorRole, 10> roles{};
	roles[1] = MotorRole::LiftRear;
	roles[3] = MotorRole::LiftRear;
	roles[6] = MotorRole::LiftFront;
	roles[8] = MotorRole::LiftFront;

	RobotControl control(config, roles.data(), roles.size());
	Check(control.GetGantryStatus().configured, "two slots per group must configure the gantry");
	RobotState robot{};
	robot.joint_count = roles.size();
	robot.operational = true;
	robot.link_up = true;
	robot.robot_enabled = true;
	robot.dt_s = kDt;
	robot.time_ns = 1000000000ULL;
	MotorOutput output;
	robot.remote.valid = true;
	const auto step = [&] {
		robot.time_ns += 10000000ULL;
		for (std::size_t slot : GantrySlots{{6, 8, 1, 3}}) {
			robot.joints[slot].valid = true;
			robot.joints[slot].feedback_time_ns = robot.time_ns;
		}
		control.Step(robot, output);
	};
	for (int i = 0; i < 10; ++i) step();
	const GantrySlots ordered_slots{{6, 8, 1, 3}};
	for (std::size_t i = 0; i < kGantryAxes; ++i) {
		robot.joints[ordered_slots[i]].pos_total_rad =
			kDirections[i] * config.gantry.zero_raise_mm;
	}
	for (int i = 0; i < 800 && control.GetGantryStatus().state == GantryState::Moving; ++i) step();
	Check(control.GetGantryStatus().state == GantryState::Holding &&
	      control.GetGantryStatus().phase == GantryPhase::ZeroRaise,
	      "the role fixture must finish the startup raise");
	robot.remote.stairs_pressed = true;
	step();
	Check(output.command[6] > 0.0F && output.command[8] < 0.0F &&
	      output.command[1] > 0.0F && output.command[3] < 0.0F,
	      "gantry must use the role table slots in front/rear order");

	roles[8] = MotorRole::Gantry;
	control.Configure(config, roles.data(), roles.size());
	Check(!control.GetGantryStatus().configured, "an incomplete role group must prevent motion");

	config.gantry.axes[0].direction = 0;
	control.Configure(config, kBoard1MotorRoles, kBoard1MotorRoleCount);
	Check(!control.GetGantryStatus().configured, "an uncalibrated direction must prevent motion");

	config.gantry = MakeConfig();
	config.gantry.targets_mm[static_cast<std::size_t>(GantryPhase::RaiseAll)][0] =
		GantryConfig::kUnsetTarget;
	control.Configure(config, kBoard1MotorRoles, kBoard1MotorRoleCount);
	Check(!control.GetGantryStatus().configured, "an unset target must prevent motion");
}

} // namespace

int main()
{
	CheckManualMotions();
	CheckZeroAutoRaise();
	CheckReconnectRaise();
	CheckActiveAxisArrival();
	CheckRearIndependentLoops();
	CheckFaults();
	CheckConsole();
	CheckRobotControlOwnership();
	CheckChassisAfterGantryFault();
	CheckHeadFrameChassis();
	CheckChassisRotation();
	CheckYawFeedbackSigns();
	CheckVisionTargets();
	CheckFrictionSpeedOnly();
	CheckVisionFeedMode();
	CheckTriggerFillDetect();
	CheckFeedDeadline();
	CheckChassisFollow();
	CheckRemoteDisable();
	CheckInhibitedCanOutput();
	CheckCubeMarsEnableOnce();
	CheckRoleBinding();
}
