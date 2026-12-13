/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/module/trigger.h"

#include <cmath>

namespace hr {

void Trigger::Configure(const TriggerConfig& config)
{
	config_ = config;
}

bool Trigger::Update(bool enabled, const JointState& motor,
		     float& torque_nm) const
{
	torque_nm = 0.0F;
	/*
	 * A stale encoder means the speed is unknown, and a feed wheel with no
	 * speed limit is worse than one that does not turn: both cases give zero.
	 */
	if (!enabled || !motor.valid) {
		return false;
	}
	/*
	 * Written as !(<=) so a NaN speed also cuts the torque instead of
	 * slipping through the comparison.
	 */
	if (!(std::fabs(motor.vel_rad_s) <= config_.max_speed_rad_s)) {
		return false;
	}
	torque_nm = config_.torque_nm;
	return true;
}

} // namespace hr
