// SPDX-License-Identifier: Apache-2.0
// Offline only. The controller runs at 600 us and torque is held for two ticks.
#include "heavy_robot/module/gimbal.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>
#include <utility>

namespace {
constexpr float dt = 0.0006F;
struct Trial {
	float settle_ms = 0;
	float travel_rad = 0;
	float tail_speed = 0;
};

Trial run(float limit, float slew, int lag, int pulse, float inertia, float damping,
          float friction, bool reverse, float hz = 0)
{
	hr::GimbalConfig config;
	config.max_torque_nm = limit;
	config.max_torque_rate_nm_s = slew;
	hr::Gimbal axis;
	axis.Configure(config);
	hr::JointState motor{};
	motor.valid = true;
	std::array<hr::ImuState, 32> history{};
	for (auto& sample : history) sample.valid = true;
	float position = 0, speed = 0, sent = 0, at_release = 0;
	// Optional two-inertia stress case: IMU on the load, 25% motor-side inertia.
	// 8% modal damping and the modal frequencies are hypothetical.
	const float jm = .25F * inertia, jl = inertia - jm;
	const float reduced = jm * jl / inertia, omega = 6.2831853F * hz;
	const float k = reduced * omega * omega, c = 2 * .08F * reduced * omega;
	float motor_angle = 0, motor_speed = 0;
	const int release = 32 + (reverse ? 2 : 1) * pulse;
	Trial trial;
	for (int i = 0; i < release + 6000; ++i) {
		auto& sample = history[i % 32];
		sample.yaw_rad = position;
		sample.yaw_rate_rad_s = speed;
		hr::GimbalCommand cmd{};
		if (i >= 32 && i < release) cmd.yaw = i < 32 + pulse ? 1 : -1;
		if (i == release) at_release = position;
		float torque = 0;
		if (!axis.Update(cmd, motor, history[(i + 32 - lag) % 32], dt, torque) ||
		    !std::isfinite(torque) || std::fabs(torque) > limit) std::abort();
		if (i % 2 == 0) sent = torque;
		const float drag = damping * speed + friction * std::tanh(speed / 0.06F);
		if (hz > 0) {
			const float coupling = k * (motor_angle - position) + c * (motor_speed - speed);
			motor_speed += dt * (sent - coupling) / jm;
			motor_angle += dt * motor_speed;
			speed += dt * (coupling - drag) / jl;
		} else {
			speed += dt * (sent - drag) / inertia;
		}
		position += dt * speed;
		if (i < release) continue;
		// Distance after release, not tracking error: the lead clamp can move the target.
		trial.travel_rad = std::max(trial.travel_rad, std::fabs(position - at_release));
		if (std::fabs(speed) >= 0.05F) trial.settle_ms = (i - release + 1) * dt * 1000;
		if (i >= release + 5000) trial.tail_speed = std::max(trial.tail_speed, std::fabs(speed));
	}
	return trial;
}

void report(float limit, float slew, float hz = 0)
{
	std::vector<float> times, travels;
	float worst = 0;
	int failures = 0;
	for (const float inertia : {0.06525F, 0.0725F, 0.07975F})
		for (const int lag : {0, 5, 15, 25})
			for (const int pulse : {70, 140, 280, 500})
				for (const bool reverse : {false, true})
					for (const auto drag : {std::pair{0.F,0.F}, std::pair{0.15F,0.F},
					                        std::pair{0.13F,0.20F}}) {
						const auto result = run(limit, slew, lag, pulse, inertia, drag.first, drag.second, reverse, hz);
						worst = std::max(worst, result.tail_speed);
						if (result.tail_speed >= 0.01F) ++failures;
						times.push_back(result.settle_ms);
						travels.push_back(result.travel_rad);
					}
	auto p95 = [](std::vector<float>& values) {
		std::sort(values.begin(), values.end());
		return values[static_cast<std::size_t>(std::ceil(values.size() * .95)) - 1];
	};
	std::printf("%.0f,%.1f,%.0f,%zu,%d,%.4f,%.1f,%.2f,%.3f\n", hz, limit, slew, times.size(),
	            failures, worst, p95(times), p95(travels) * 57.29578, 0.0012 * slew);
}
} // namespace

int main()
{
	std::puts("mode_Hz,limit_Nm,slew_Nm_s,trials,failed,tail_max_rad_s,settle_p95_ms,travel_p95_deg,max_step_Nm");
	report(1.5F, 30);
	for (float slew : {15, 20, 30, 40, 50, 60, 70, 80, 90, 100, 120, 150, 180, 200, 250, 300, 400, 500})
		report(4, slew);
	for (float hz : {10, 20, 40})
		for (float slew : {70, 80, 100, 120, 150, 200, 300})
			report(4, slew, hz);
}
