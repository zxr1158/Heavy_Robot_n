/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/control/control_config.h"
#include "heavy_robot/ethercat/topology.h"
#include "heavy_robot/gateway/slave_channel.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

#define CHECK(expr) do { if (!(expr)) { std::fprintf(stderr, "failed line %d: %s\n", __LINE__, #expr); return 1; } } while (false)

int main()
{
	using namespace hr;
	// Both normal control and pickup must respect the absolute cap and lower user limits.
	CHECK(PitchConfig{}.max_torque_nm == 5.0F);
	for (float requested : {3.0F, 5.0F, 10.0F}) {
		for (bool pickup : {false, true}) {
			PitchConfig config{};
			config.max_torque_nm = requested;
			Pitch pitch;
			pitch.Configure(config);
			JointState motor{};
			motor.valid = true;
			motor.pos_total_rad = config.offset_rad;
			float torque = 0;
			const float limit = std::min(requested, 5.0F);
			for (float direction : {1.0F, -1.0F}) {
				motor.vel_rad_s = -direction * 4.0F;
				for (int i = 0; i < 150; ++i) {
					CHECK(pickup ? pitch.HoldPickup(motor, 0.001F, torque)
					             : pitch.Update(0, motor, 0.001F, torque));
					CHECK(std::fabs(torque) <= limit);
				}
				CHECK(torque == direction * limit);
			}
		}
	}
	const RobotControlConfig defaults{};
	CHECK(std::fabs(defaults.chassis.yaw_zero_rad - defaults.gimbal.pickup_encoder_rad - std::acos(-1.0F)) < 1e-6F);
	HeadSelector selector;
	RobotState upper{};
	upper.operational = upper.link_up = upper.remote.valid = upper.robot_enabled = true;
	upper.dt_s = 0.001F;
	upper.joint_count = kBoard0MotorRoleCount;
	upper.time_ns = 1000000;
	const auto select_mode = [&](bool ready = true) {
		return selector.Update(upper, kBoard0MotorRoles, kBoard0MotorRoleCount, ready, 0.05F);
	};
	CHECK(select_mode(false) == HeadControl::Waiting);
	CHECK(select_mode() == HeadControl::Waiting);
	upper.time_ns += 500000000;
	upper.remote.left_y = 0.5F;
	CHECK(select_mode() == HeadControl::Waiting);
	upper.remote.left_y = 0;
	upper.head_control = select_mode();
	CHECK(upper.head_control == HeadControl::Slide);

	// Velocity mode sends no homing current, even after a full second at rest.
	{
		const auto& board = kTopology[1];
		RobotControl drive({}, board.motor_roles, board.motor_role_count);
		gateway::SlaveChannel channel;
		channel.Configure(board.bindings, board.binding_count, board.motor_count, board.sensor_source);
		RobotState s = upper;
		s.dt_s = 0.0006F;
		s.joint_count = board.motor_count;
		for (unsigned slot = 10; slot <= 13; ++slot) {
			s.joints[slot].valid = true;
			s.joints[slot].feedback_time_ns = s.time_ns;
		}
		MotorOutput output{};
		for (unsigned n = 0; n < 2000; ++n) {
			s.time_ns += 600000;
			for (unsigned slot = 10; slot <= 13; ++slot)
				s.joints[slot].feedback_time_ns = s.time_ns;
			drive.Step(s, output);
			for (unsigned slot = 10; slot <= 13; ++slot) CHECK(output.command[slot] == 0);
		}
		CHECK(drive.GetSlideStatus().armed && output.enable);
		wire::Rx rx{};
		channel.Frame(output, true, true, true, s.time_ns, rx);
		auto current_word = [&](unsigned bus, unsigned offset) {
			for (unsigned n = 0; n < rx.can_count[bus]; ++n) {
				const auto& f = rx.can[bus][n];
				if (f.id == 0x200 && f.dlc == 8)
					return int(std::int16_t((f.data[offset] << 8) | f.data[offset + 1]));
			}
			return -1;
		};
		CHECK(current_word(1, 4) == 0 && current_word(1, 6) == 0);
		CHECK(current_word(3, 0) == 0 && current_word(3, 2) == 0);
	}

	// Slide pose uses fixed encoder targets, independent of sticks.
	{
		RobotControlConfig cfg{};
		LauncherControlConfig top{};
		RobotControl drive(cfg, kBoard1MotorRoles, kBoard1MotorRoleCount);
		LauncherControl arm(top, kBoard0MotorRoles, kBoard0MotorRoleCount);
		RobotState lo = upper, hi = upper;
		lo.joint_count = kBoard1MotorRoleCount;
		auto& yaw = lo.joints[0];
		auto& pitch = hi.joints[0];
		yaw.valid = pitch.valid = true;
		yaw.dm_header = pitch.dm_header = 0x12;
		yaw.pos_rad = yaw.pos_total_rad = cfg.chassis.yaw_zero_rad;
		pitch.pos_total_rad = top.pitch.offset_rad + 0.12F;
		MotorOutput a{}, b{};
		auto tick = [&](bool fresh = true) {
			lo.time_ns += 1000000;
			hi.time_ns = lo.time_ns;
			if (fresh) yaw.feedback_time_ns = pitch.feedback_time_ns = lo.time_ns;
			drive.Step(lo, a);
			arm.Step(hi, b);
		};
		tick();
		CHECK(std::fabs(a.command[0]) > 0 && b.enable);
		CHECK(arm.PitchTargetRad() < 0.12F && arm.PitchTargetRad() > 0.119F);
		lo.remote.gimbal_yaw = hi.remote.left_y = 1;
		for (int i = 0; i < 3400; ++i) {
			yaw.pos_total_rad = drive.GimbalTargetRad();
			yaw.pos_rad = std::remainder(yaw.pos_total_rad, 2 * kDm4310Range.p_max);
			pitch.pos_total_rad = arm.PitchTargetRad() + top.pitch.offset_rad;
			tick();
			CHECK(a.command[1] == 0 && b.command[1] == 0 && b.command[2] == 0);
		}
		CHECK(std::fabs(yaw.pos_rad - kPickupYawRad) < 1e-4F);
		CHECK(std::fabs(arm.PitchTargetRad() + top.pitch.offset_rad + 0.280F) < 1e-5F);
		yaw.pos_total_rad += 0.05F;
		pitch.pos_total_rad += 0.05F;
		// Pitch must ramp down from gravity compensation before reversing.
		const float before = b.command[0];
		tick();
		CHECK(a.command[0] < 0 && b.command[0] < before);
		CHECK(before - b.command[0] <= top.pitch.max_torque_rate_nm_s * hi.dt_s + 1e-5F);
		for (int i = 0; i < 25; ++i) tick();
		CHECK(a.command[0] < 0 && b.command[0] < 0);
		for (int i = 0; i < 11; ++i) tick(false);
		CHECK(a.command[0] == 0 && b.command[0] == 0);
		yaw.dm_header = pitch.dm_header = 0x02;
		tick();
		CHECK(a.command[0] == 0 && b.command[0] == 0);
		yaw.dm_header = pitch.dm_header = 0x12;
		lo.head_control = hi.head_control = HeadControl::Waiting;
		tick();
		CHECK(a.command[0] == 0 && !b.enable);
		lo.head_control = hi.head_control = HeadControl::Slide;
		// Cross the encoder wrap via the shorter path and land on the same raw angle.
		yaw.pos_rad = yaw.pos_total_rad = 3.0F;
		for (int i = 0; i < 2400; ++i) {
			tick();
			yaw.pos_total_rad = drive.GimbalTargetRad();
			yaw.pos_rad = std::remainder(yaw.pos_total_rad, 2 * kDm4310Range.p_max);
		}
		CHECK(yaw.pos_total_rad > 3.0F && std::fabs(yaw.pos_rad - kPickupYawRad) < 1e-4F);
		lo.robot_enabled = hi.robot_enabled = false;
		tick();
		CHECK(a.command[0] == 0 && !b.enable);
	}

	// Capture independent encoder offsets before receiving the first remote sample.
	{
		RobotControl drive({}, kBoard1MotorRoles, kBoard1MotorRoleCount);
		RobotState s = upper;
		s.joint_count = kBoard1MotorRoleCount;
		s.robot_enabled = s.remote.valid = false;
		s.head_control = HeadControl::Waiting;
		MotorOutput cmd{};
		for (unsigned i = 10; i <= 13; ++i) {
			s.joints[i].pos_total_rad = 1.2F * (i - 9);
			s.joints[i].valid = i != 13;
			s.joints[i].feedback_time_ns = s.time_ns;
		}
		drive.Step(s, cmd);
		CHECK(!drive.GetSlideStatus().zeroed);
		s.joints[13].valid = true;
		s.joints[10].vel_rad_s = 1;
		drive.Step(s, cmd);
		CHECK(!drive.GetSlideStatus().zeroed);
		s.joints[10].vel_rad_s = 0;
		drive.Step(s, cmd);
		CHECK(drive.GetSlideStatus().zeroed && !drive.GetSlideStatus().armed);
		for (int i = 10; i <= 13; ++i) CHECK(cmd.command[i] == 0);
		drive.Reset();
		s.joints[10].pos_total_rad += 0.3F;
		s.joints[11].pos_total_rad -= 0.2F;
		s.robot_enabled = s.remote.valid = true;
		s.head_control = HeadControl::Slide;
		drive.Step(s, cmd);
		CHECK(drive.GetSlideStatus().armed);
		CHECK(std::fabs(drive.GetSlideStatus().error_rad[0] - 0.1F) < 1e-5F);
		CHECK(drive.GetSlideStatus().error_rad[1] == 0);
	}

	// unsynced_slide retains skew telemetry but applies neither trim nor slowdown nor skew stop.
	{
		HeadSlideConfig cfg{};
		cfg.sync_enabled = false;
		HeadSlide pair;
		pair.Configure(cfg, kBoard1MotorRoles, kBoard1MotorRoleCount);
		RobotState s = upper;
		s.joint_count = kBoard1MotorRoleCount;
		MotorOutput cmd{};
		for (unsigned i = 10; i <= 13; ++i) {
			s.joints[i].valid = true;
			s.joints[i].feedback_time_ns = s.time_ns;
		}
		pair.Update(s, 0, 0, cmd);
		s.joints[11].pos_total_rad = -70.10F;
		s.joints[12].pos_total_rad = 0.6F;
		for (int n = 1; n <= 420; ++n) {
			const float elapsed = n * s.dt_s;
			s.joints[10].vel_rad_s = std::min(210.0F, 540.0F * elapsed);
			s.joints[11].vel_rad_s = -s.joints[10].vel_rad_s;
			s.joints[13].vel_rad_s = std::min(135.0F, 450.0F * elapsed);
			s.joints[12].vel_rad_s = -s.joints[13].vel_rad_s;
			pair.Update(s, 1, 1, cmd);
			for (int i = 10; i <= 13; ++i) CHECK(std::fabs(cmd.command[i]) < 0.001F);
		}
		CHECK(pair.Status().armed && !pair.Status().sync_fault);
		CHECK(pair.Status().error_rad[0] == -70.10F && pair.Status().error_rad[1] == 0.6F);
		for (int i = 10; i <= 13; ++i) s.joints[i].vel_rad_s = 0;
		pair.Update(s, 1, 1, cmd);
		CHECK(cmd.command[10] == 5 && cmd.command[11] == -5);
		CHECK(cmd.command[12] == -10 && cmd.command[13] == 10);
		s.joints[11].valid = false;
		pair.Update(s, 1, 1, cmd);
		CHECK(!pair.Status().armed);
		for (int i = 10; i <= 13; ++i) CHECK(cmd.command[i] == 0);
	}

	// Aligned Y travel at 90 rad/s with alternating 1 ms sample delays.
	{
		HeadSlide pair;
		pair.Configure({}, kBoard1MotorRoles, kBoard1MotorRoleCount);
		RobotState s = upper;
		s.joint_count = kBoard1MotorRoleCount;
		MotorOutput cmd{};
		auto tick = [&](float speed, float skew, unsigned delayed) {
			s.time_ns += 1000000;
			for (unsigned i = 10; i <= 13; ++i) {
				auto& j = s.joints[i];
				j.valid = true;
				j.feedback_time_ns = s.time_ns - (i == delayed ? 1000000 : 0);
				if (i < 12) {
					j.vel_rad_s = i == 10 ? speed : -speed;
					j.pos_total_rad = (i == 10 ? skew : 0) -
						(i == delayed ? j.vel_rad_s * 0.001F : 0);
				}
			}
			pair.Update(s, speed / 210.0F, 0, cmd);
		};
		tick(0, 0, 0);
		for (int n = 1; n <= 250; ++n) {
			tick(std::min(90.0F, n * 0.54F), 0, n % 2 ? 10 : 11);
			CHECK(std::fabs(cmd.command[10]) < 0.001F && std::fabs(cmd.command[11]) < 0.001F);
		}
		tick(90, 0.10F, 0);
		CHECK(std::fabs(cmd.command[10]) < 0.001F && std::fabs(cmd.command[11]) < 0.001F);
		tick(90, 0.2F, 10);
		const float correction = 1.2F * (0.05F + 0.08F * s.dt_s);
		CHECK(std::fabs(cmd.command[10] + correction) < 0.001F);
		CHECK(std::fabs(cmd.command[11] + correction) < 0.001F);
		tick(90, 69.95F, 11);
		CHECK(pair.Status().sync_fault && cmd.command[10] == 0 && cmd.command[11] == 0);
	}

	// At the slowdown threshold, the trailing side is capped at half speed.
	for (unsigned axis : {0U, 1U}) {
		HeadSlideConfig cfg{};
		auto& a = cfg.axes[axis];
		a.accel_rad_s2 = 0;
		HeadSlide pair;
		pair.Configure(cfg, kBoard1MotorRoles, kBoard1MotorRoleCount);
		RobotState s = upper;
		s.joint_count = kBoard1MotorRoleCount;
		for (auto& j : s.joints) { j.valid = true; j.feedback_time_ns = s.time_ns; }
		MotorOutput cmd{};
		const unsigned first = 10 + 2 * axis;
		const float slow = axis == 0 ? 30.0F : 6.0F;
		pair.Update(s, 0, 0, cmd);
		for (bool at_limit : {false, true}) {
			s.joints[first].pos_total_rad = at_limit ? slow : slow - 0.01F;
			s.joints[first + 1].vel_rad_s = -a.speed_rad_s * (at_limit ? 0.5F : 1.0F);
			pair.Update(s, 1, -1, cmd);
			CHECK(pair.Status().armed && std::fabs(cmd.command[first + 1]) < 1e-5F);
		}
	}

	// Installed mirror pairs share the stick and stop together on feedback loss.
	for (unsigned missing : {10U, 11U, 12U, 13U}) {
		RobotControl paired({}, kBoard1MotorRoles, kBoard1MotorRoleCount);
		RobotState bench = upper;
		bench.joint_count = kBoard1MotorRoleCount;
		MotorOutput cmd{};
		auto tick = [&](float stick, bool lost = false) {
			bench.time_ns += 1000000;
			bench.remote.left_y = bench.remote.gimbal_yaw = stick;
			for (unsigned slot = 10; slot <= 13; ++slot) {
				auto& motor = bench.joints[slot];
				motor.valid = !lost || slot != missing;
				motor.feedback_time_ns = bench.time_ns;
			}
			paired.Step(bench, cmd);
		};
		tick(0);
		CHECK(paired.GetSlideStatus().armed);
		tick(1);
		CHECK(cmd.command[10] > 0 && cmd.command[10] == -cmd.command[11]);
		CHECK(cmd.command[12] < 0 && cmd.command[12] == -cmd.command[13]);
		tick(1, true);
		for (unsigned i = 10; i <= 13; ++i) CHECK(cmd.command[i] == 0);
		tick(1);
		CHECK(!paired.GetSlideStatus().armed);
		tick(0);
		CHECK(paired.GetSlideStatus().armed);
		const float stop = missing < 12 ? 70.0F : 15.0F;
		bench.joints[missing].pos_total_rad = stop - 0.01F;
		tick(-1);
		CHECK(paired.GetSlideStatus().armed && !paired.GetSlideStatus().sync_fault);
		bench.joints[missing].pos_total_rad = stop;
		tick(-1);
		CHECK(paired.GetSlideStatus().sync_fault);
		for (unsigned i = 10; i <= 13; ++i) CHECK(cmd.command[i] == 0);
	}

	// Explicit single-side configuration needs no feedback from the idle side.
	{
		RobotControlConfig single_config{};
		for (auto& axis : single_config.slide.axes) axis.direction = {0, -1};
		RobotControl single(single_config, kBoard1MotorRoles, kBoard1MotorRoleCount);
		RobotState bench = upper;
		bench.joint_count = kBoard1MotorRoleCount;
		MotorOutput cmd{};
		auto tick = [&](float pitch, float yaw) {
			bench.time_ns += 1000000;
			bench.remote.left_y = pitch;
			bench.remote.gimbal_yaw = yaw;
			for (unsigned slot : {11U, 13U}) {
				auto& j = bench.joints[slot];
				j.valid = true;
				j.feedback_time_ns = bench.time_ns;
			}
			single.Step(bench, cmd);
		};
		tick(0, 0);
		CHECK(single.GetSlideStatus().configured && single.GetSlideStatus().armed);
		bench.joints[10].vel_rad_s = 100;
		bench.joints[12].vel_rad_s = -100;
		bench.joints[11].pos_total_rad = 3;
		bench.joints[13].pos_total_rad = -4;
		tick(1, 0);
		CHECK(cmd.command[11] < 0 && cmd.command[13] == 0);
		tick(0, -1);
		CHECK(cmd.command[11] == 0 && cmd.command[13] < 0);
		tick(0, 0);
		tick(-1, 1);
		const float y_delta = 540 * bench.dt_s;
		const float x_delta = 450 * bench.dt_s;
		CHECK(std::fabs(cmd.command[11] - y_delta * (0.05F + 0.08F * bench.dt_s)) < 1e-5F);
		CHECK(std::fabs(cmd.command[13] - x_delta * (0.10F + 0.16F * bench.dt_s)) < 1e-5F);
		// Simulate perfect tracking to verify the speed ramp without current saturation.
		tick(0, 0);
		constexpr int reverse_after = 420; // Both axes reach full speed before reversal.
		for (int i = 1; i <= 3 * reverse_after; ++i) {
			const auto expected = [&](float max_speed, float delta) {
				return i <= reverse_after ? std::min(max_speed, i * delta)
					: std::max(-max_speed, max_speed - (i - reverse_after) * delta);
			};
			bench.joints[11].vel_rad_s = expected(210.0F, y_delta);
			bench.joints[13].vel_rad_s = expected(135.0F, x_delta);
			tick(i <= reverse_after ? -1 : 1, i <= reverse_after ? 1 : -1);
			CHECK(std::fabs(cmd.command[11]) < 0.001F && std::fabs(cmd.command[13]) < 0.001F);
		}
		tick(0, 0);
		CHECK(cmd.command[11] == 0 && cmd.command[13] == 0);
		for (float sign : {1.0F, -1.0F}) {
			bench.joints[11].vel_rad_s = -150 * sign;
			bench.joints[13].vel_rad_s = -150 * sign;
			tick(-sign, sign);
			CHECK(cmd.command[11] == 5 * sign && cmd.command[13] == 10 * sign);
			CHECK(cmd.command[10] == 0 && cmd.command[12] == 0);
		}
		tick(0, 0);
		CHECK(cmd.command[11] == 0 && cmd.command[13] == 0);
		bench.joints[11].vel_rad_s = bench.joints[13].vel_rad_s = 0;
		tick(-1, 1);
		for (unsigned slot : {0U, 1U, 2U, 3U, 10U, 12U}) CHECK(cmd.command[slot] == 0);
		bench.joints[11].valid = false;
		single.Step(bench, cmd);
		CHECK(!single.GetSlideStatus().armed && cmd.command[11] == 0 && cmd.command[13] == 0);
		tick(1, 1);
		CHECK(!single.GetSlideStatus().armed);
		tick(0, 0);
		CHECK(single.GetSlideStatus().armed);
		bench.remote.stop = true;
		tick(1, 1);
		CHECK(cmd.command[11] == 0 && cmd.command[13] == 0);
	}

	RobotControlConfig config{};
	config.slide.axes[0] = {{1, -1}, SlideInput::Pitch, 1};
	config.slide.axes[1] = {{1, -1}, SlideInput::Yaw, 1};
	RobotControl drive(config, kBoard1MotorRoles, kBoard1MotorRoleCount);
	LauncherControl launcher({}, kBoard0MotorRoles, kBoard0MotorRoleCount);
	RobotState lower = upper;
	lower.joint_count = kBoard1MotorRoleCount;
	for (auto& j : lower.joints) j.valid = true;
	MotorOutput out{};
	auto step = [&]() {
		lower.time_ns += 1000000;
		for (auto& j : lower.joints) j.feedback_time_ns = lower.time_ns;
		drive.Step(lower, out);
	};
	auto stopped = [&]() {
		for (int i = 10; i <= 13; ++i) if (out.command[i] != 0) return false;
		return true;
	};
	step();
	lower.remote.gimbal_yaw = 1;
	step();
	CHECK(out.enable && out.command[12] > 0 && out.command[13] == -out.command[12]);
	CHECK(out.command[10] == 0 && out.command[11] == 0 && out.command[0] == 0);
	lower.remote.gimbal_yaw = 0;
	lower.remote.left_y = -1;
	step();
	CHECK(out.command[10] < 0 && out.command[11] == -out.command[10]);
	CHECK(out.command[12] == 0 && out.command[13] == 0);
	upper.remote = lower.remote;
	upper.joints[0].valid = true;
	launcher.Step(upper, out);
	CHECK(!out.enable && out.command[0] == 0);
	lower.joints[13].valid = false;
	step();
	CHECK(stopped());
	lower.joints[13].valid = true;
	step();
	CHECK(stopped());
	lower.remote.left_y = 0;
	step();
	lower.remote.left_y = 1;
	step();
	CHECK(out.command[10] > 0);
	lower.joints[10].vel_rad_s = -100;
	step();
	CHECK(out.command[10] == 1.0F);
	lower.joints[10].vel_rad_s = 0;
	lower.remote.stop = true;
	lower.robot_enabled = false;
	step();
	CHECK(stopped());
	lower.remote.stop = false;
	lower.robot_enabled = true;
	lower.remote.left_y = 0;
	step();
	lower.remote.left_y = 1;
	step();
	CHECK(out.command[10] > 0);
	// Independent encoder offsets and different mounting directions per pair.
	HeadSlide slide;
	auto settings = HeadSlideConfig{};
	settings.axes[0].direction = {0, 0};
	slide.Configure(settings, kBoard1MotorRoles, kBoard1MotorRoleCount);
	CHECK(!slide.Status().configured);
	settings.axes = {};

	slide.Configure(settings, kBoard1MotorRoles, kBoard1MotorRoleCount);
	CHECK(!slide.Status().configured);
	settings.axes[0].direction = {1, -1};
	settings.axes[1].direction = {-1, -1};
	slide.Configure(settings, kBoard1MotorRoles, kBoard1MotorRoleCount);
	CHECK(!slide.Status().configured);
	settings.axes[0].input = SlideInput::Pitch;
	settings.axes[1].input = SlideInput::Yaw;
	slide.Configure(settings, kBoard1MotorRoles, kBoard1MotorRoleCount);
	CHECK(!slide.Status().configured);
	for (auto& axis : settings.axes) axis.stick_sign = 1;
	slide.Configure(settings, kBoard1MotorRoles, kBoard1MotorRoleCount);
	CHECK(slide.Status().configured);
	lower.joints[10].pos_total_rad = 3;
	lower.joints[11].pos_total_rad = 5;
	auto run = [&](float y, float x) { slide.Update(lower, y, x, out); };
	run(0, 0);
	CHECK(slide.Status().armed);
	lower.joints[10].pos_total_rad = 4.02F;
	lower.joints[11].pos_total_rad = 4;
	run(0.5F, 0);
	CHECK(out.command[10] == -out.command[11] && out.command[10] > 0);
	const float normal = out.command[10];
	lower.joints[10].pos_total_rad = 4.15F;
	run(0.5F, 0);
	CHECK(out.command[10] < normal && -out.command[11] > normal);
	// At 0.15 rad skew, each side trims (0.15 - 0.05) * 12 = 1.2 rad/s.
	CHECK(std::fabs((-out.command[11] - out.command[10]) - 2.4F * (0.08F + 0.16F * lower.dt_s)) < 1e-5F);
	run(-0.5F, 0);
	CHECK(-out.command[10] > normal && out.command[11] < normal);
	run(0, 0);
	CHECK(stopped());
	// Use 100 rad/s to distinguish the 20 rad/s trim from the axis speed limit.
	settings.axes[0].speed_rad_s = 100;
	settings.axes[0].trim_limit_rad_s = HeadSlideConfig{}.axes[0].trim_limit_rad_s;
	settings.axes[0].kp_a_per_rad_s = 0.005F;
	slide.Configure(settings, kBoard1MotorRoles, kBoard1MotorRoleCount);
	lower.joints[10].pos_total_rad = 0;
	run(0, 0);
	const float gain = 0.005F + 0.16F * lower.dt_s;
	lower.joints[10].pos_total_rad = 5.99F;
	run(0.5F, 0);
	CHECK(std::fabs(out.command[10] - 30 * gain) < 1e-5F);
	CHECK(std::fabs(out.command[11] + 70 * gain) < 1e-5F);
	run(0, 0);
	lower.joints[10].pos_total_rad = 6.00F;
	run(1, 1);
	CHECK(std::fabs(out.command[10] - 30 * gain) < 1e-5F);
	CHECK(std::fabs(out.command[11] + 50 * gain) < 1e-5F);
	CHECK(out.command[12] == out.command[13] && out.command[12] < -normal);
	lower.time_ns += 11000000;
	run(1, 1);
	CHECK(stopped() && !slide.Status().armed);
	for (auto& j : lower.joints) j.feedback_time_ns = lower.time_ns;
	run(0, 0);
	CHECK(slide.Status().error_rad[0] == 6.00F);
	lower.joints[12].pos_total_rad = -15.0F;
	run(1, 0);
	CHECK(stopped() && slide.Status().sync_fault);
	slide.Reset();
	lower.joints[12].pos_total_rad = 0;
	run(0, 0);
	run(1, 1);
	CHECK(stopped() && slide.Status().sync_fault);
	settings.axes[0].input = SlideInput::Yaw;
	slide.Configure(settings, kBoard1MotorRoles, kBoard1MotorRoleCount);
	CHECK(!slide.Status().configured);
	settings.axes[1].input = SlideInput::Pitch;
	settings.axes[0].stick_sign = -1;
	slide.Configure(settings, kBoard1MotorRoles, kBoard1MotorRoleCount);
	run(0, 0);
	run(0, 1);
	CHECK(out.command[10] < 0 && out.command[11] > 0 && out.command[12] == 0);
	run(1, 0);
	CHECK(out.command[10] == 0 && out.command[12] < 0 && out.command[13] < 0);

	// Only motor 10 has a speed error. The other three track their targets.
	settings = config.slide;
	settings.axes[0].ki_a_per_rad = 1.0F;
	settings.axes[0].integral_limit_a = 0.1F;
	slide.Configure(settings, kBoard1MotorRoles, kBoard1MotorRoleCount);
	run(0, 0);
	lower.joints[11].vel_rad_s = -6;
	lower.joints[12].vel_rad_s = 6;
	lower.joints[13].vel_rad_s = -6;
	run(0.5F, 0.5F);
	const auto near = [](float a, float b) { return std::fabs(a - b) < 1e-5F; };
	CHECK(near(out.command[10], 0.486F));
	CHECK(out.command[11] == 0 && out.command[12] == 0 && out.command[13] == 0);
	for (int tick = 0; tick < 50; ++tick) run(0.5F, 0);
	CHECK(near(out.command[10], 0.58F));
	lower.joints[10].vel_rad_s = 6;
	run(0.5F, 0);
	CHECK(near(out.command[10], 0.1F));
	lower.joints[10].vel_rad_s = -6;
	run(-0.5F, 0);
	CHECK(out.command[10] == 0);
	run(0, 0);
	CHECK(stopped());
	lower.joints[10].vel_rad_s = -100;
	for (int tick = 0; tick < 50; ++tick) run(0.5F, 0);
	CHECK(out.command[10] == 1.0F);
	lower.joints[10].vel_rad_s = 6;
	run(0.5F, 0);
	CHECK(out.command[10] == 0);
	lower.joints[10].vel_rad_s = 0;
	run(0.5F, 0);
	run(0, 0);
	run(0.5F, 0);
	CHECK(near(out.command[10], 0.486F));
	lower.dt_s = 0;
	run(0.5F, 0);
	CHECK(stopped() && !slide.Status().armed);
	lower.dt_s = 0.001F;
	for (auto& joint : lower.joints) joint.vel_rad_s = 0;
	run(0, 0);
	run(0.5F, 0);
	CHECK(near(out.command[10], 0.486F));
	settings.axes[1].integral_limit_a = 0;
	slide.Configure(settings, kBoard1MotorRoles, kBoard1MotorRoleCount);
	CHECK(!slide.Status().configured);
	settings = config.slide;
	settings.axes[1].slow_rad = settings.axes[1].stop_rad;
	slide.Configure(settings, kBoard1MotorRoles, kBoard1MotorRoleCount);
	CHECK(!slide.Status().configured);

	upper.joints[1].sample_count = 1;
	lower.head_control = select_mode();
	CHECK(lower.head_control == HeadControl::Waiting);
	step();
	CHECK(stopped());
	upper.remote.left_y = 0;
	upper.remote.stop_switch = 1;
	upper.remote.left_switch = 3;
	CHECK(select_mode() == HeadControl::Waiting);
	upper.remote.stop_switch = 3;
	upper.remote.left_switch = 1;
	CHECK(select_mode() == HeadControl::Waiting);
	upper.remote.left_switch = 3;
	CHECK(select_mode() == HeadControl::Gimbal);
	upper.time_ns += 1000000000;
	CHECK(select_mode() == HeadControl::Gimbal);
	return 0;
}
