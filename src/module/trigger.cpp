/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/module/trigger.h"

#include <cmath>

namespace hr {

namespace {

float Clamp(const float value, const float limit)
{
	if (!(limit > 0.0F)) {
		return value;
	}
	if (value > limit) {
		return limit;
	}
	if (value < -limit) {
		return -limit;
	}
	return value;
}

} // namespace

void Trigger::Configure(const TriggerConfig& config)
{
	config_ = config;
	const float torque_limit = std::fabs(config_.torque_nm);
	fire_rate_pid_.Configure(config_.fire_rate_gains, torque_limit,
				 torque_limit);
	Reset();
}

void Trigger::Reset()
{
	phase_ = Phase::FillDetect;
	fill_time_s_ = 0.0F;
	phase_time_s_ = 0.0F;
	fire_target_rad_ = 0.0F;
	fire_time_s_ = 0.0F;
	fire_rate_pid_.Reset();
	ResetVision();
}

void Trigger::ResetVision()
{
	vision_phase_ = VisionPhase::Idle;
	vision_fill_time_s_ = 0.0F;
	vision_phase_time_s_ = 0.0F;
}

void Trigger::BeginFire(const JointState& motor)
{
	fire_target_rad_ = motor.pos_total_rad + config_.fire_angle_rad;
	fire_time_s_ = 0.0F;
	fire_rate_pid_.Reset();
}

bool Trigger::StepFire(const JointState& motor, float dt_s, float& torque_nm)
{
	torque_nm = 0.0F;
	fire_time_s_ += dt_s;
	const float error = fire_target_rad_ - motor.pos_total_rad;
	const bool reached =
		std::fabs(error) <= std::fabs(config_.fire_tolerance_rad);
	/* 角度误差 -> 速度目标；速度目标不超过电机侧速度上限。 */
	const float rate_target = Clamp(
		config_.fire_angle_kp * error, config_.max_speed_rad_s);
	float torque = fire_rate_pid_.Step(rate_target, motor.vel_rad_s, dt_s);
	/*
	 * 弹链会推着拨盘往后走，负向力矩只保留少量用于轻微制动：
	 * 输出限幅在 fire_min_torque_nm ~ torque_nm。
	 */
	const float max_torque = std::fabs(config_.torque_nm);
	float min_torque = config_.fire_min_torque_nm;
	if (min_torque > max_torque) {
		min_torque = max_torque;
	}
	if (torque < min_torque) {
		/* 低于下限时清零积分，避免负向积分饱和拖慢下一次正向响应。 */
		fire_rate_pid_.Reset();
		torque = min_torque;
	}
	torque = Clamp(torque, max_torque);
	torque_nm = torque;
	if (reached) {
		return true;
	}
	return config_.fire_timeout_s > 0.0F &&
	       fire_time_s_ >= config_.fire_timeout_s;
}

bool Trigger::Update(bool enabled, const JointState& motor, float dt_s,
		     float& torque_nm)
{
	/* 遥控分支接管时清掉视觉状态，避免视觉恢复后沿用旧阶段。 */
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
	    !std::isfinite(motor.vel_rad_s) ||
	    !std::isfinite(motor.pos_total_rad)) {
		return false;
	}
	/*
	 * 高扭矩发射阶段是受保护的发弹时间，不做速度纠察；其余阶段超速即
	 * 切断扭矩。Written as !(<=) so a NaN speed also cuts the torque instead
	 * of slipping through the comparison.
	 */
	if (phase_ != Phase::Feed &&
	    !(std::fabs(motor.vel_rad_s) <= config_.max_speed_rad_s)) {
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
		/* 填满后以当前位置为起点做位置闭环发射。 */
		phase_ = Phase::Feed;
		phase_time_s_ = 0.0F;
		BeginFire(motor);
		if (StepFire(motor, dt_s, torque_nm)) {
			phase_ = Phase::Hold;
			phase_time_s_ = 0.0F;
			fire_rate_pid_.Reset();
			torque_nm = config_.hold_torque_nm;
		}
		return true;
	}

	if (phase_ == Phase::Feed) {
		if (StepFire(motor, dt_s, torque_nm)) {
			phase_ = Phase::Hold;
			phase_time_s_ = 0.0F;
			fire_rate_pid_.Reset();
			torque_nm = config_.hold_torque_nm;
		}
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
			   float dt_s, float& torque_nm)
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
	    !std::isfinite(motor.vel_rad_s) ||
	    !std::isfinite(motor.pos_total_rad)) {
		return false;
	}
	if (mode != 1U && mode != 2U) {
		Reset();
		return false;
	}
	const bool fire_requested = mode == 2U;
	/* 高扭矩发射阶段之外仍执行速度上限保护。 */
	const bool over_speed =
		!(std::fabs(motor.vel_rad_s) <= config_.max_speed_rad_s);
	if (vision_phase_ == VisionPhase::Idle) {
		/*
		 * 1/2 共用等待周期：从 Idle 进入 Hold → Interval → FillDetect，
		 * 周期结束时再根据当前 mode 决定是否执行位置闭环发射。
		 */
		vision_phase_ = VisionPhase::Hold;
		vision_phase_time_s_ = 0.0F;
	}
	if (vision_phase_ == VisionPhase::FillDetect) {
		if (over_speed) {
			return false;
		}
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
			/* mode 1 保持 hold_torque，mode 2 用 fill_torque 填满弹链。 */
			torque_nm = fire_requested ? config_.fill_torque_nm
						   : config_.hold_torque_nm;
			return true;
		}
		if (fire_requested) {
			/* 周期结束且当前为 mode 2：以当前位置为起点做位置闭环发射。 */
			vision_phase_ = VisionPhase::Feed;
			vision_phase_time_s_ = 0.0F;
			BeginFire(motor);
			if (StepFire(motor, dt_s, torque_nm)) {
				vision_phase_ = VisionPhase::Hold;
				vision_phase_time_s_ = 0.0F;
				fire_rate_pid_.Reset();
				torque_nm = config_.hold_torque_nm;
			}
			return true;
		}
		/* 周期结束但当前为 mode 1：不执行开火，进入下一轮等待周期。 */
		vision_phase_ = VisionPhase::Hold;
		vision_phase_time_s_ = 0.0F;
		vision_fill_time_s_ = 0.0F;
		torque_nm = config_.hold_torque_nm;
		return true;
	}
	if (vision_phase_ == VisionPhase::Feed) {
		/* 已开始的发射继续完成，不因中途切到 mode 1 中断。 */
		if (StepFire(motor, dt_s, torque_nm)) {
			vision_phase_ = VisionPhase::Hold;
			vision_phase_time_s_ = 0.0F;
			fire_rate_pid_.Reset();
			torque_nm = config_.hold_torque_nm;
		}
		return true;
	}
	if (over_speed) {
		return false;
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
	/* VisionPhase::Interval: 等待周期继续推进，与当前是 1 还是 2 无关。 */
	vision_phase_time_s_ += dt_s;
	if (config_.feed_interval_s > 0.0F &&
	    vision_phase_time_s_ < config_.feed_interval_s) {
		torque_nm = config_.hold_torque_nm;
		return true;
	}
	vision_phase_ = VisionPhase::FillDetect;
	vision_fill_time_s_ = 0.0F;
	vision_phase_time_s_ = 0.0F;
	torque_nm = fire_requested ? config_.fill_torque_nm
				   : config_.hold_torque_nm;
	return true;
}

} // namespace hr
