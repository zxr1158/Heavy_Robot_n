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
	phase_ = Phase::FillDetect;
	fill_time_s_ = 0.0F;
	phase_time_s_ = 0.0F;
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
		if (!enabled) {Reset();}
		return false;
	}
	if (!(dt_s > 0.0F) || !std::isfinite(dt_s) ||
	    !std::isfinite(motor.vel_rad_s)) {
		return false;
	}
	/*
	 * Written as !(<=) so a NaN speed also cuts the torque instead of
	 * slipping through the comparison.
	 */
	if (!(std::fabs(motor.vel_rad_s) <= config_.max_speed_rad_s)) {
		return false;
	}
	if (phase_ == Phase::FillDetect) {
		const bool low_speed =
			std::fabs(motor.vel_rad_s) <= config_.fill_speed_rad_s;
		if (low_speed) {
			fill_time_s_ += dt_s;
		} else {
			fill_time_s_ = 0.0F;
		}
		const bool filled = config_.fill_detect_s <= 0.0F ||
			(low_speed && fill_time_s_ >= config_.fill_detect_s);
		if (!filled) {
			torque_nm = config_.fill_torque_nm;
			return true;
		}
		/* 填满后立刻发射。 */
		phase_ = Phase::Feed;
		phase_time_s_ = 0.0F;
		torque_nm = config_.torque_nm;
		return true;
	}

	if (phase_ == Phase::Feed) {
		phase_time_s_ += dt_s;
		if (config_.feed_duration_s > 0.0F &&
		    phase_time_s_ < config_.feed_duration_s) {
			torque_nm = config_.torque_nm;
			return true;
		}
		phase_ = Phase::Hold;
		phase_time_s_ = 0.0F;
		torque_nm = config_.hold_torque_nm;
		return true;
	}

	if (phase_ == Phase::Hold) {
		phase_time_s_ += dt_s;
		if (config_.hold_duration_s > 0.0F &&
		    phase_time_s_ < config_.hold_duration_s) {
			torque_nm = config_.hold_torque_nm;
			return true;
		}
		phase_ = Phase::Interval;
		phase_time_s_ = 0.0F;
		torque_nm = config_.hold_torque_nm;
		return true;
	}

	/* Phase::Interval: keep holding torque for the feed interval, then restart. */
	phase_time_s_ += dt_s;
	if (config_.feed_interval_s > 0.0F &&
	    phase_time_s_ < config_.feed_interval_s) {
		torque_nm = config_.hold_torque_nm;
		return true;
	}
	phase_ = Phase::FillDetect;
	fill_time_s_ = 0.0F;
	phase_time_s_ = 0.0F;
	torque_nm = config_.fill_torque_nm;
	return true;
}

} // namespace hr
