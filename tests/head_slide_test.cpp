/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/control/control_config.h"
#include "heavy_robot/topology.h"

#include <cmath>
#include <cstdio>

#define CHECK(expr) do { if (!(expr)) { std::fprintf(stderr, "failed line %d: %s\n", __LINE__, #expr); return 1; } } while (false)

int main()
{
	using namespace hr;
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
	run(-0.5F, 0);
	CHECK(-out.command[10] > normal && out.command[11] < normal);
	run(0, 0);
	CHECK(stopped());
	lower.joints[10].pos_total_rad = 4.25F;
	run(1, 1);
	CHECK(out.command[10] > 0 && out.command[10] < normal && -out.command[11] <= normal);
	CHECK(out.command[12] == out.command[13] && out.command[12] < -normal);
	lower.time_ns += 11000000;
	run(1, 1);
	CHECK(stopped() && !slide.Status().armed);
	for (auto& j : lower.joints) j.feedback_time_ns = lower.time_ns;
	run(0, 0);
	CHECK(slide.Status().error_rad[0] == 0.25F);
	lower.joints[12].pos_total_rad = -0.5F;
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
	CHECK(select_mode() == HeadControl::Gimbal);
	upper.time_ns += 1000000000;
	CHECK(select_mode() == HeadControl::Gimbal);
	return 0;
}
