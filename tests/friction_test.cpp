/* SPDX-License-Identifier: Apache-2.0 */

#include <cmath>
#include <cstdio>
#include <cstdlib>

#include "heavy_robot/algorithm/mecanum.h"
#include "heavy_robot/module/friction.h"

using namespace hr;

static void Check(bool ok, const char* message)
{
	if (!ok) {
		std::fprintf(stderr, "%s\n", message);
		std::exit(1);
	}
}

int main()
{
	FrictionConfig config;
	config.speed_filter_hz = 0.0F;
	Friction friction;
	friction.Configure(config);
	JointState motor{};
	motor.valid = true;
	float current = 0.0F;
	auto step = [&](std::size_t wheel, float rpm) {
		motor.vel_rad_s = config.direction[wheel] * rpm / RpmPerRadPerSecond();
		Check(friction.Update(wheel, config.switch_position, motor, 0.001F, current),
		      "expected valid drive");
		return config.direction[wheel] * current;
	};

	for (std::size_t i = 0; i < kFrictionWheelCount; ++i) {
		Check(step(i, 0) == config.current_limit_a, "direct PID from rest");
		Check(friction.Update(i, 0U, motor, 0.001F, current) == false && current == 0,
		      "switch off at rest");
		Check(std::fabs(step(i, 4900) - 5.0F) < 0.001F, "restart targets 5000 rpm immediately");
		Check(friction.Update(i, 0U, motor, 0.001F, current) &&
		      current == -config.direction[i] * config.brake_current_a, "switch off must brake");
		motor.valid = false;
		Check(!friction.Update(i, config.switch_position, motor, 0.001F, current) && current == 0,
		      "invalid feedback must stop drive");
		motor.valid = true;
		Check(step(i, 5100) < 0, "overspeed must immediately decelerate");
	}
	config.current_limit_a = 2.0F;
	friction.Configure(config);
	Check(step(0, 0) == 2.0F, "respect configured current limit");
}
