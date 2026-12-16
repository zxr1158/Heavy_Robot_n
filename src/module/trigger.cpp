/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/module/trigger.h"

#include <cmath>

namespace hr {

void Trigger::Configure(const TriggerConfig& config)
{
	config_ = config;
	Reset();
}

void Trigger::Reset()
{
	elapsed_s_ = 0.0F;
}

bool Trigger::Update(bool enabled, const JointState& motor, float dt_s,
		     float& torque_nm)
{
	torque_nm = 0.0F;
	/*
	 * A stale encoder means the speed is unknown, and a feed wheel with no
	 * speed limit is worse than one that does not turn: both cases give zero.
	 */
	if (!enabled || !motor.valid) {
		if (!enabled) {elapsed_s_ = 0.0F;}
		return false;
	}
	const float feed_s = config_.feed_duration_s > 0.0F ? config_.feed_duration_s : 0.0F;
	const float hold_s = config_.hold_duration_s > 0.0F ? config_.hold_duration_s : 0.0F;
	const float cycle_s = feed_s + hold_s;
	if (cycle_s > 0.0F && dt_s > 0.0F && std::isfinite(dt_s)) {
		elapsed_s_ = std::fmod(elapsed_s_ + dt_s, cycle_s);
	}
	/*
	 * Written as !(<=) so a NaN speed also cuts the torque instead of
	 * slipping through the comparison.
	 */
	if (!(std::fabs(motor.vel_rad_s) <= config_.max_speed_rad_s)) {
		return false;
	}
	torque_nm = elapsed_s_ < feed_s ? config_.torque_nm : config_.hold_torque_nm;
	return true;
}

} // namespace hr
