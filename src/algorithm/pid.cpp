/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/algorithm/pid.h"

#include <algorithm>

namespace hr {

namespace {

float Clamp(float value, float limit)
{
	if (!(limit > 0.0F)) {
		return value;
	}
	return std::clamp(value, -limit, limit);
}

} // namespace

void Pid::Configure(const PidGains& gains, float output_limit,
		    float integral_limit)
{
	gains_ = gains;
	output_limit_ = output_limit;
	integral_limit_ = integral_limit;
	Reset();
}

void Pid::SetGains(const PidGains& gains)
{
	gains_ = gains;
}

void Pid::Reset()
{
	previous_error_ = 0.0F;
	integral_ = 0.0F;
	output_ = 0.0F;
	primed_ = false;
}

float Pid::Step(float setpoint, float measurement, float dt_s)
{
	if (!(dt_s > 0.0F)) {
		return output_;
	}

	const float error = setpoint - measurement;
	const float previous_integral = integral_;
	const float next_integral =
		Clamp(previous_integral + gains_.ki * error * dt_s,
		      integral_limit_);
	const float integral_delta = next_integral - previous_integral;
	const float p_term = gains_.kp * error;
	/* The first sample has no history, so it contributes no derivative. */
	const float d_term = primed_ ? gains_.kd * (error - previous_error_) / dt_s
				     : 0.0F;

	previous_error_ = error;
	primed_ = true;

	float output = p_term + next_integral + d_term;
	const bool limited = output_limit_ > 0.0F;

	/* Reject only the integral steps that deepen the saturation. */
	if (limited && ((output > output_limit_ && integral_delta > 0.0F) ||
			(output < -output_limit_ && integral_delta < 0.0F))) {
		output -= integral_delta;
	} else {
		integral_ = next_integral;
	}
	output_ = limited ? std::clamp(output, -output_limit_, output_limit_)
			  : output;
	return output_;
}

float Pid::Output() const
{
	return output_;
}

} // namespace hr
