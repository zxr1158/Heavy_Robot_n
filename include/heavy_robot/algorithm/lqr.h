/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

namespace hr {

// Single rotary axis: J * acceleration + b * velocity = torque.
struct LqrConfig {
	float inertia_kg_m2;
	float damping_nm_s_rad;
	float q_angle;
	float q_rate;
	float r_torque;
};

class AxisLqr {
public:
	void Configure(const LqrConfig& model, float max_rate_rad_s,
	               float max_torque_nm, float max_torque_rate_nm_s);
	void Reset() { last_nm_ = 0.0F; }
	bool Step(float error_rad, float desired_rate, float measured_rate,
	          float friction_nm, float friction_rate, float bias_nm,
	          float dt_s, float& torque_nm);

private:
	float angle_gain_ = 0.0F;
	float rate_gain_ = 0.0F;
	float max_rate_ = 0.0F;
	float limit_nm_ = 0.0F;
	float slew_nm_s_ = 0.0F;
	float last_nm_ = 0.0F;
};

} // namespace hr
