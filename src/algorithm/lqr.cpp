/* SPDX-License-Identifier: Apache-2.0 */
#include "heavy_robot/algorithm/lqr.h"

#include <algorithm>
#include <cmath>

namespace hr {

void AxisLqr::Configure(const LqrConfig& m, float rate, float limit, float slew)
{
	*this = {};
	const auto positive = [](float x) { return std::isfinite(x) && x > 0; };
	if (!positive(m.inertia_kg_m2) || !std::isfinite(m.damping_nm_s_rad) ||
	    m.damping_nm_s_rad < 0 || !positive(m.q_angle) ||
	    !std::isfinite(m.q_rate) || m.q_rate < 0 || !positive(m.r_torque) ||
	    !positive(rate) || !positive(limit) || !positive(slew)) return;

	// Stabilizing continuous Riccati solution for Q = diag(q_angle, q_rate).
	// Rationalize sqrt(b*b + c) - b to avoid cancellation at large b.
	const double b = m.damping_nm_s_rad;
	const double r = m.r_torque;
	const double k = std::sqrt(m.q_angle / r);
	const double c = 2.0 * m.inertia_kg_m2 * k + m.q_rate / r;
	angle_gain_ = static_cast<float>(k);
	rate_gain_ = static_cast<float>(c / (std::sqrt(b * b + c) + b));
	if (!positive(angle_gain_) || !positive(rate_gain_)) return;
	max_rate_ = rate;
	limit_nm_ = limit;
	slew_nm_s_ = slew;
}

bool AxisLqr::Step(float error, float desired, float measured, float friction,
                   float friction_rate, float bias, float dt, float& output)
{
	output = 0.0F;
	if (!(limit_nm_ > 0) || !(dt > 0 && dt <= 0.01F) ||
	    !std::isfinite(error) || !std::isfinite(desired) || !std::isfinite(measured) ||
	    !std::isfinite(bias) || !std::isfinite(friction) || !std::isfinite(friction_rate)) {
		Reset();
		return false;
	}
	// Before rate saturation: K_theta * error + K_omega * (desired - measured).
	const float reference = std::clamp(desired + angle_gain_ * error / rate_gain_,
	                                   -max_rate_, max_rate_);
	const float ff = friction_rate > 0 ? friction * std::tanh(reference / friction_rate) : 0;
	const float raw = rate_gain_ * (reference - measured) + ff + bias;
	if (!std::isfinite(raw)) {
		Reset();
		return false;
	}
	const float step = slew_nm_s_ * dt;
	const float bounded = std::clamp(raw, -limit_nm_, limit_nm_);
	last_nm_ = std::clamp(bounded, last_nm_ - step, last_nm_ + step);
	output = last_nm_;
	return true;
}

} // namespace hr
