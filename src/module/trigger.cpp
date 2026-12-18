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
	ResetVision();
}

void Trigger::ResetVision()
{
	vision_phase_ = VisionPhase::Idle;
	vision_fill_time_s_ = 0.0F;
	vision_phase_time_s_ = 0.0F;
}

bool Trigger::Update(bool enabled, const JointState& motor, float dt_s,
		     std::uint64_t now_ns, float& torque_nm)
{
	/* 遥控分支接管时清掉视觉单发状态，避免视觉恢复后误判上升沿。 */
	ResetVision();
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
	/* 先检查 Feed 截止时间，超速期间也允许进入 Hold。 */
	const bool feed_ended = phase_ == Phase::Feed &&
		!((now_ns - feed_start_ns_) * 1e-9 < config_.feed_duration_s);
	if (feed_ended) {
		phase_ = Phase::Hold;
		phase_time_s_ = 0.0F;
	}
	const float speed_limit = phase_ == Phase::Feed
		? config_.feed_max_speed_rad_s : config_.max_speed_rad_s;
	if (!(std::fabs(motor.vel_rad_s) <= speed_limit)) {
		return false;
	}
	if (feed_ended || phase_ == Phase::Feed) {
		torque_nm = feed_ended ? config_.hold_torque_nm : config_.torque_nm;
		return true;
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
		feed_start_ns_ = now_ns;
		phase_time_s_ = 0.0F;
		torque_nm = config_.torque_nm;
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

bool Trigger::UpdateVision(std::uint8_t mode, const JointState& motor,
			   float dt_s, std::uint64_t now_ns, float& torque_nm)
{
	torque_nm = 0.0F;
	if (mode == 0U) {
		Reset();
		return false;
	}
	if (!motor.valid) {
		return false;
	}
	if (!(dt_s > 0.0F) || !std::isfinite(dt_s) ||
	    !std::isfinite(motor.vel_rad_s)) {
		return false;
	}
	if (mode != 1U && mode != 2U) {
		Reset();
		return false;
	}
	const bool feed_ended = vision_phase_ == VisionPhase::Feed &&
		!((now_ns - vision_feed_start_ns_) * 1e-9 < config_.feed_duration_s);
	if (feed_ended) {
		vision_phase_ = VisionPhase::Hold;
		vision_phase_time_s_ = 0.0F;
	}
	/* 所有阶段（含发射阶段）都执行速度上限保护，Feed 使用专用阈值。 */
	const float speed_limit = vision_phase_ == VisionPhase::Feed
		? config_.feed_max_speed_rad_s : config_.max_speed_rad_s;
	if (!(std::fabs(motor.vel_rad_s) <= speed_limit)) {
		return false;
	}
	if (feed_ended || vision_phase_ == VisionPhase::Feed) {
		torque_nm = feed_ended ? config_.hold_torque_nm : config_.torque_nm;
		return true;
	}
	if (vision_phase_ == VisionPhase::Idle) {
		/*
		 * mode 1/2 都走与 Update 相同的启动分支：从填满检测开始，
		 * 填满后立即发射，之后按配置周期循环。
		 */
		vision_phase_ = VisionPhase::FillDetect;
		vision_fill_time_s_ = 0.0F;
		vision_phase_time_s_ = 0.0F;
	}
	if (vision_phase_ == VisionPhase::FillDetect) {
		const bool low_speed =
			std::fabs(motor.vel_rad_s) <= config_.fill_speed_rad_s;
		if (low_speed) {
			vision_fill_time_s_ += dt_s;
		} else {
			vision_fill_time_s_ = 0.0F;
		}
		const bool filled = config_.fill_detect_s <= 0.0F ||
			(low_speed && vision_fill_time_s_ >= config_.fill_detect_s);
		if (!filled) {
			torque_nm = config_.fill_torque_nm;
			return true;
		}
		/* 填满后立刻发射。 */
		vision_phase_ = VisionPhase::Feed;
		vision_feed_start_ns_ = now_ns;
		vision_phase_time_s_ = 0.0F;
		torque_nm = config_.torque_nm;
		return true;
	}
	if (vision_phase_ == VisionPhase::Hold) {
		vision_phase_time_s_ += dt_s;
		if (config_.hold_duration_s > 0.0F &&
		    vision_phase_time_s_ < config_.hold_duration_s) {
			torque_nm = config_.hold_torque_nm;
			return true;
		}
		vision_phase_ = VisionPhase::Interval;
		vision_phase_time_s_ = 0.0F;
		torque_nm = config_.hold_torque_nm;
		return true;
	}
	/* VisionPhase::Interval: mode 1/2 持续保持时按周期自动开始下一轮。 */
	vision_phase_time_s_ += dt_s;
	if (config_.feed_interval_s > 0.0F &&
	    vision_phase_time_s_ < config_.feed_interval_s) {
		torque_nm = config_.hold_torque_nm;
		return true;
	}
	vision_phase_ = VisionPhase::FillDetect;
	vision_fill_time_s_ = 0.0F;
	vision_phase_time_s_ = 0.0F;
	torque_nm = config_.fill_torque_nm;
	return true;
}

} // namespace hr
