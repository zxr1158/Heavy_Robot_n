// SPDX-License-Identifier: Apache-2.0
#include "heavy_robot/module/pitch.h"

#include <algorithm>
#include <cmath>
#include <cstdio>

static bool checkStop(float direction, float inertia, int lag)
{
	constexpr float dt = 0.0006F;
	hr::PitchConfig cfg;
	hr::Pitch axis;
	axis.Configure(cfg);
	const float end = direction < 0 ? cfg.min_rad : cfg.max_rad;
	hr::JointState history[8]{};
	float x = 0, speed = 0, sent = 0, overshoot = 0;
	for (int i = 0; i < 4000; ++i) {
		auto& current = history[i % 8];
		current.valid = true;
		current.pos_total_rad = x + cfg.offset_rad;
		current.vel_rad_s = speed;
		if (i < lag) continue;
		float torque = 0;
		const float stick = i < 800 || i >= 3600 ? 0 : direction;
		const float previous = axis.TargetRad();
		if (!axis.Update(stick, history[(i + 8 - lag) % 8], dt, torque)) return false;
		if (!std::isfinite(torque) || std::fabs(torque) > 5) return false;
		if (i >= 800 && direction * (axis.TargetRad() - previous) < 0) return false;
		if (i >= 2300 && axis.TargetRad() != end) return false;
		if (i % 2 == 0) sent = torque;
		// Rigid axis, approximate friction, fixed gravity, no physical stops.
		speed += dt * (sent - 1.96F * std::cos(x) - 0.28F * speed -
		               0.6F * std::tanh(speed / 0.04F)) / inertia;
		x += dt * speed;
		overshoot = std::max(overshoot, direction * (x - end));
		if (i >= 3000 && std::fabs(speed) > 0.01F) return false;
	}
	std::printf("end %.2f J %.3f lag %d overshoot %.6f\n", end, inertia, lag, overshoot);
	return overshoot < 0.01F && std::fabs(x - end) < 0.01F;
}

int main()
{
	for (float direction : {-1.0F, 1.0F})
		for (float inertia : {0.040F, 0.054F})
			for (int lag : {0, 5})
				if (!checkStop(direction, inertia, lag)) return 1;
	return 0;
}
