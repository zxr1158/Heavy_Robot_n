/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/module/heading_follow.h"

#include <algorithm>
#include <cmath>

namespace hr {

void HeadingFollow::Configure(const HeadingFollowConfig& config)
{
	config_ = config;
}

float HeadingFollow::Update(float heading_rad, float feedforward_rad_s,
			    bool valid) const
{
	if (!config_.enabled || !valid || !std::isfinite(heading_rad) ||
	    !std::isfinite(feedforward_rad_s)) {
		return 0.0F;
	}

	float error = heading_rad;

	if (std::fabs(error) < config_.deadband_rad) {
		error = 0.0F;
	}
	const float command = config_.feedforward_gain * feedforward_rad_s +
			      config_.kp * error;

	return std::clamp(command, -config_.max_yaw_rate_rad_s,
			  config_.max_yaw_rate_rad_s);
}

} // namespace hr
