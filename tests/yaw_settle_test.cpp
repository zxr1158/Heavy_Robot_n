// SPDX-License-Identifier: Apache-2.0
#include "heavy_robot/module/gimbal.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>

// Single rigid axis with a stationary base. The stick returns to neutral
// after a short pulse. Synthetic IMU lag excludes mechanical compliance.
static bool settles(float limit, int delay, int pulse, float damping)
{
	constexpr float dt = 0.0006F;
	hr::GimbalConfig config;
	config.max_torque_nm = limit;
	hr::Gimbal axis;
	axis.Configure(config);
	hr::JointState motor{};
	motor.valid = true;
	std::array<hr::ImuState, 32> history{};
	float position = 0, speed = 0, sent = 0, peak = 0, tail = 0;
	for (int i = 0; i < 7000; ++i) {
		auto& sample = history[i % 32];
		sample.valid = true;
		sample.yaw_rad = position;
		sample.yaw_rate_rad_s = speed;
		hr::GimbalCommand command{};
		if (i > 32 && i < 32 + pulse) command.yaw = 1;
		float torque = 0;
		if (!axis.Update(command, motor, history[(i + 32 - delay) % 32], dt, torque)) {
			if (i >= delay) return false;
			continue;
		}
		if (!std::isfinite(torque) || std::fabs(torque) > limit) return false;
		if (i % 2 == 0) sent = torque;
		speed += dt * (sent - damping * speed) / 0.0725F;
		position += dt * speed;
		peak = std::max(peak, std::fabs(position));
		if (i >= 5300) tail = std::max(tail, std::fabs(speed));
	}
	std::printf("limit %.1f delay %d pulse %d b %.2f peak %.4f tail speed %.5f\n",
	            limit, delay, pulse, damping, peak, tail);
	return peak > 0.01F && tail < 0.01F;
}

int main()
{
	bool ok = true;
	for (int delay : {0, 5, 15})
		for (int pulse : {70, 140, 280, 500})
			for (float damping : {0.0F, 0.15F})
				if (!settles(hr::GimbalConfig{}.max_torque_nm, delay, pulse, damping)) ok = false;
	return ok ? 0 : 1;
}
