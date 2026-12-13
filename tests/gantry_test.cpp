/* SPDX-License-Identifier: Apache-2.0 */

#include <array>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>
#include <utility>

#include "heavy_robot/command.h"
#include "heavy_robot/control/robot_control.h"
#include "heavy_robot/module/gantry.h"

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
	GantryConfig config = MakeConfig();
	Gantry gantry{config, kSlots};
	RobotState robot{};
	MotorOutput output{};
	GantrySupport support{};
	unsigned int mask = kGantrySupportMask;
	bool update_support = true;
	bool feedback = true;
	bool allow_motion = true;

	Simulation()
	{
		robot.robot_enabled = true;
		robot.operational = true;
		robot.link_up = true;
		robot.joint_count = 16;
		robot.time_ns = 1000000000ULL;
		robot.dt_s = kDt;
	}

	void Step(GantryRequest request = GantryRequest::None)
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
		gantry.Update(robot, request, support, allow_motion, output);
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

	/*
	 * Holding ends the planned trajectory, not necessarily the axis motion:
	 * the position loop keeps pulling the axes to the target. Wait for the
	 * plant to actually get there before checking positions.
	 */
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
	Check(sim.gantry.Status().state == GantryState::Idle && sim.gantry.Status().zeroed,
	      "zero should record calibration while remaining idle");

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

void CheckRearSharedLoop()
{
	Simulation balanced;
	Simulation split;
	for (auto* sim : {&balanced, &split}) {
		sim->Step(GantryRequest::Zero);
		sim->Step(GantryRequest::LowerRear);
	}
	// Opposite shaft directions map to the same mechanism direction.
	balanced.robot.joints[kSlots[2]].vel_rad_s = 1.0F;
	balanced.robot.joints[kSlots[3]].vel_rad_s = -1.0F;
	split.robot.joints[kSlots[2]].vel_rad_s = 2.0F;
	split.robot.joints[kSlots[3]].pos_total_rad = -0.2F;
	split.robot.joints[kSlots[2]].pos_total_rad = -0.2F;
	balanced.Step();
	split.Step();
	Check(split.output.command[kSlots[2]] == -split.output.command[kSlots[3]] &&
	      split.output.command[kSlots[2]] == balanced.output.command[kSlots[2]] &&
	      split.output.command[kSlots[2]] < 0.0F,
	      "the rear motors must share one correction from the mean mechanism speed");
	split.robot.joints[kSlots[3]].pos_total_rad = -0.6F;
	split.Step();
	Check(split.gantry.Status().fault == GantryFault::Synchronization &&
	      split.gantry.Status().state == GantryState::Stopping &&
	      split.gantry.Status().fault_sync_error_mm >= split.config.sync_stop_mm,
	      "rear travel disparity must stop the moving pair independently of mean speed");

	Simulation hold;
	hold.Step(GantryRequest::Zero);
	hold.Step(GantryRequest::LowerAll);
	hold.WaitUntil(GantryState::Holding, GantryPhase::LowerAll);
	hold.robot.joints[kSlots[2]].pos_total_rad = hold.config.sync_stop_mm;
	hold.Step();
	Check(hold.gantry.Status().fault == GantryFault::Synchronization && hold.output.enable,
	      "rear travel disparity while holding must latch a powered stop");

	for (std::size_t missing : {2U, 3U}) {
		Simulation stale;
		stale.Step(GantryRequest::Zero);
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
	correction.Step(GantryRequest::Zero);
	correction.Step(GantryRequest::RaiseAll);
	correction.robot.joints[kSlots[0]].pos_total_rad += 0.20F;
	correction.Step();
	Check(correction.output.command[kSlots[0]] < -correction.output.command[kSlots[1]],
	      "the leading axis must get a smaller mechanism-direction command");

	Simulation sim;
	sim.Step(GantryRequest::Zero);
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
	expired.Step(GantryRequest::Zero);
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
	interrupted.Step(GantryRequest::Zero);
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
	GantryRequest request = GantryRequest::None;
	unsigned int mask = 0;
	const std::pair<const char*, GantryRequest> motions[] = {
		{"gantry raise_all", GantryRequest::RaiseAll},
		{"gantry raise_front", GantryRequest::RaiseFront},
		{"gantry raise_rear", GantryRequest::RaiseRear},
		{"gantry lower_all", GantryRequest::LowerAll},
		{"gantry lower_front", GantryRequest::LowerFront},
		{"gantry lower_rear", GantryRequest::LowerRear},
	};
	for (const auto& motion : motions) {
		Check(command::ParseLine(motion.first, nullptr, 0, Limits{}, error, request, mask) ==
		      Action::Gantry && request == motion.second, "bash command must select one motion");
	}
	Check(command::ParseLine("gantry up", nullptr, 0, Limits{}, error, request, mask) == Action::Error &&
	      command::ParseLine("gantry down", nullptr, 0, Limits{}, error, request, mask) == Action::Error,
	      "legacy full-cycle commands must be rejected");
	Check(command::ParseLine("gantry support 256\n", nullptr, 0, Limits{}, error, request, mask) ==
	      Action::Error, "the support mask is bounded");
}

void CheckRobotControlOwnership()
{
	RobotControlConfig config;
	config.gantry = MakeConfig();
	RobotControl control(config, kBoard1MotorRoles, kBoard1MotorRoleCount);
	BoardControl& board = control;
	RobotState robot{};
	robot.operational = true;
	robot.link_up = true;
	robot.robot_enabled = true;
	robot.remote.valid = true;
	robot.remote.left_switch = 1U;
	robot.joint_count = kBoard1MotorRoleCount;
	robot.dt_s = kDt;
	robot.time_ns = 1000000000ULL;
	robot.joints[1].valid = true;
	MotorOutput output;
	const auto step = [&](GantryRequest request) {
		robot.time_ns += 10000000ULL;
		for (const auto slot : kSlots) {
			robot.joints[slot].valid = true;
			robot.joints[slot].feedback_time_ns = robot.time_ns;
		}
		robot.gantry_request = request;
		robot.gantry_support = {kGantrySupportMask, robot.time_ns};
		board.Step(robot, output);
	};
	step(GantryRequest::None);
	Check(output.command[1] > 0.0F, "normal control must run before gantry takeover");
	step(GantryRequest::Zero);
	step(GantryRequest::LowerAll); // This target is already at the calibrated zero.
	for (int i = 0; i < 10; ++i) {
		step(GantryRequest::None);
	}
	const auto wheel = control.WheelSlot(0);
	robot.joints[wheel].valid = true;
	// Board 1 yaw feedback with the head aligned to the chassis.
	robot.joints[0].valid = true;
	robot.joints[0].sample_count = 1U;
	robot.joints[0].pos_rad = config.chassis.yaw_zero_rad;
	robot.remote.chassis_x = 0.5F;
	step(GantryRequest::None);
	Check(control.GetGantryStatus().state == GantryState::Holding && output.enable &&
	      output.block_manual && output.command[wheel] != 0.0F,
	      "the chassis must respond during position hold");
	for (std::size_t i = 0; i < kSlots.size(); ++i) {
		Check(output.command[kSlots[i]] == kDirections[i] * config.gantry.axes[i].support_bias,
		      "chassis commands must preserve each lift holding output");
	}
	step(GantryRequest::RaiseAll);
	Check(control.GetGantryStatus().OwnsAxes() && output.block_manual &&
	      output.command[1] == 0.0F && output.command[wheel] == 0.0F &&
	      output.command[kSlots[0]] > 0.0F, "RobotControl must select the gantry output");

	control.Reset();
	robot.joints[kSlots[0]].vel_rad_s = 0.3F;
	step(GantryRequest::Stop);
	Check(control.GetGantryStatus().state == GantryState::Stopping &&
	      output.command[wheel] == 0.0F, "deceleration must still interlock the chassis");
	robot.robot_enabled = false;
	step(GantryRequest::None);
	Check(control.GetGantryStatus().state == GantryState::Disarmed && !output.enable,
	      "remote stop must cut power during deceleration");
	for (auto slot : kSlots) {
		Check(output.command[slot] == 0.0F, "remote stop must remove PI and bias on every lift");
	}
	robot.joints[kSlots[0]].vel_rad_s = 0.0F;
	step(GantryRequest::Release);
	Check(!control.GetGantryStatus().OwnsAxes() && !output.block_manual && !output.enable,
	      "release must relinquish the gantry and respect normal motion gates");
}

void CheckRemoteDisable()
{
	for (const bool wait_for_hold : {false, true}) {
		Simulation sim;
		sim.Step(GantryRequest::Zero);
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
		Check(sim.gantry.Status().state == GantryState::Moving && sim.output.enable,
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
	const auto step = [&](GantryRequest request) {
		robot.time_ns += 10000000ULL;
		for (std::size_t slot : GantrySlots{{6, 8, 1, 3}}) {
			robot.joints[slot].valid = true;
			robot.joints[slot].feedback_time_ns = robot.time_ns;
		}
		robot.gantry_request = request;
		robot.gantry_support = {kGantrySupportMask, robot.time_ns};
		control.Step(robot, output);
	};
	step(GantryRequest::Zero);
	step(GantryRequest::RaiseAll);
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
	CheckRearSharedLoop();
	CheckFaults();
	CheckConsole();
	CheckRobotControlOwnership();
	CheckRemoteDisable();
	CheckInhibitedCanOutput();
	CheckCubeMarsEnableOnce();
	CheckRoleBinding();
}
