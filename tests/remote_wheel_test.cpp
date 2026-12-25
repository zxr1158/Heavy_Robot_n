/* SPDX-License-Identifier: Apache-2.0 */
#include <cstdlib>
#include <iostream>

#include "heavy_robot/control/robot_control.h"
#include "heavy_robot/sensors/remote.h"
#include "heavy_robot/ethercat/topology.h"

using namespace hr;

static void Check(bool ok, const char* message)
{
	if (!ok) {
		std::cerr << message << '\n';
		std::exit(EXIT_FAILURE);
	}
}

int main()
{
	sensors::RemoteDecoder decoder;
	wire::RemoteSample sample{};
	sample.valid = 1;
	sample.length = sensors::kDr16FrameBytes;
	RobotState robot{};
	robot.time_ns = 1000000000ULL;
	auto read = [&](unsigned wheel, unsigned stop = sensors::kDr16SwMid) {
		std::uint64_t bits = (std::uint64_t{stop} << 46) | (3ULL << 44);
		for (unsigned i = 0; i < 4; ++i) bits |= 1024ULL << (11 * i);
		for (unsigned i = 0; i < 6; ++i) sample.data[i] = bits >> (8 * i);
		sample.data[16] = wheel & 255;
		sample.data[17] = wheel >> 8;
		++sample.seq;
		robot.time_ns += 14000000ULL;
		Check(decoder.Update(sample, robot.time_ns, robot.remote), "decode frame");
		return robot.remote.chassis_z;
	};
	Check(read(1684) == 0, "require neutral at startup");
	Check(read(1030) == 0 && read(364) == -1, "deadband and negative limit");
	Check(read(0) == 0 && read(364) == 0, "reserved bytes disarm dial");
	Check(read(1024) == 0 && read(1684) == 1, "positive limit");
	Check(read(1684, sensors::kDr16SwDown) == 0 && read(1684) == 0, "stop disarms dial");
	read(1024);
	robot.time_ns += 1000000000ULL;
	decoder.Update(sample, robot.time_ns, robot.remote);
	Check(!robot.remote.valid && read(1684) == 0, "timeout requires neutral");

	RobotControlConfig config;
	config.gantry.enabled = false;
	config.chassis.yaw_zero_rad = 0;
	config.gimbal.mode = GimbalMode::Cascade;
	config.follow.enabled = true;
	RobotControl control(config, kBoard1MotorRoles, kBoard1MotorRoleCount);
	robot.operational = robot.link_up = robot.robot_enabled = robot.imu.valid = true;
	robot.joint_count = kBoard1MotorRoleCount;
	robot.dt_s = 0.01F;
	auto step = [&](unsigned wheel, float yaw) {
		read(wheel);
		robot.joints[0].pos_rad = robot.joints[0].pos_total_rad = yaw;
		for (auto& joint : robot.joints) {
			joint.valid = true;
			joint.feedback_time_ns = robot.time_ns;
		}
		MotorOutput output{};
		control.Step(robot, output);
		return output.command[control.WheelSlot(0)];
	};
	Check(step(1024, 0) == 0, "neutral startup");
	const float manual = step(1684, 0);
	Check(manual != 0, "dial drives chassis");
	const float yaw = manual > 0 ? 0.2F : -0.2F;
	Check(step(1684, yaw) * manual > 0, "dial overrides opposing follow");
	for (int i = 0; i < 10; ++i) step(1024, yaw);
	Check(step(1024, yaw) * manual < 0, "neutral restores follow");
}
