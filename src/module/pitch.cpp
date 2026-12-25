/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/module/pitch.h"

#include <algorithm>
#include <cmath>

namespace hr {

namespace {

float FiniteOr(float value, float fallback)
{
	return std::isfinite(value) ? value : fallback;
}

/* +1 / -1 only: the sign is multiplied into both feedback and torque. */
float UnitSign(float value)
{
	return value < 0.0F ? -1.0F : 1.0F;
}

} // namespace

void Pitch::Configure(const PitchConfig& config)
{
	config_ = config;
	/* Calibration must not turn into NaN in the realtime loop. */
	config_.stick_rate_rad_s = FiniteOr(std::fabs(config_.stick_rate_rad_s), 0.0F);
	config_.stick_sign = UnitSign(FiniteOr(config_.stick_sign, 1.0F));
	config_.offset_rad = FiniteOr(config_.offset_rad, 0.0F);
	config_.min_rad = FiniteOr(config_.min_rad, 0.0F);
	config_.max_rad = FiniteOr(config_.max_rad, 0.0F);
	if (config_.min_rad > config_.max_rad) {std::swap(config_.min_rad, config_.max_rad);}
	config_.torque_sign = UnitSign(FiniteOr(config_.torque_sign, 1.0F));
	config_.angle_kp = FiniteOr(std::fabs(config_.angle_kp), 0.0F);
	config_.max_rate_rad_s = FiniteOr(std::fabs(config_.max_rate_rad_s), 0.0F);
	config_.max_torque_nm = FiniteOr(std::fabs(config_.max_torque_nm), 0.0F);
	config_.rate_integral_nm =FiniteOr(std::fabs(config_.rate_integral_nm), 0.0F);
	config_.gravity_torque_nm = FiniteOr(config_.gravity_torque_nm, 0.0F);
	config_.gravity_level_rad =FiniteOr(config_.gravity_level_rad, 0.0F);
	config_.friction_torque_nm = FiniteOr(std::fabs(config_.friction_torque_nm), 0.0F);
	config_.friction_rate_rad_s = FiniteOr(std::fabs(config_.friction_rate_rad_s), 0.0F);
	config_.vision_timeout_s =FiniteOr(std::fabs(config_.vision_timeout_s), 0.0F);

	rate_pid_.Configure(config_.rate_gains, config_.max_torque_nm,config_.rate_integral_nm);
	Stop();
}

float Pitch::FrictionFeedforward(float rate_target) const
{
	if (!(config_.friction_torque_nm > 0.0F) ||
	    !(config_.friction_rate_rad_s > 0.0F) ||
	    !std::isfinite(rate_target) || rate_target == 0.0F) {
		return 0.0F;
	}
	return config_.friction_torque_nm *
	       std::tanh(rate_target / config_.friction_rate_rad_s);
}

void Pitch::Stop()
{
	rate_pid_.Reset();
	target_rad_ = 0.0F;
	holding_pickup_ = false;
	armed_ = false;
	/* Drop samples queued while stopped; only new samples may act. */
	vision_seq_seen_ = vision_seq_.load(std::memory_order_acquire);
	vision_target_rad_.store(0.0F, std::memory_order_relaxed);
	vision_age_s_ = 0.0F;
	vision_active_ = false;
	vision_was_active_ = false;
	vision_last_target_rad_ = 0.0F;
}

void Pitch::SetVisionTarget(float pitch_target_rad, bool valid)
{
	if (!std::isfinite(pitch_target_rad) || !valid)
	{
		vision_target_rad_.store(0.0F, std::memory_order_relaxed);
		vision_valid_.store(false, std::memory_order_relaxed);
		vision_seq_.fetch_add(1U, std::memory_order_release);
		return;
	}
	/* Publish the new target before updating the freshness counter. */
	vision_target_rad_.store(pitch_target_rad, std::memory_order_relaxed);
	vision_valid_.store(true, std::memory_order_relaxed);
	vision_seq_.fetch_add(1U, std::memory_order_release);
}

bool Pitch::VisionActive(float dt_s, bool& new_sample, float& target_rad)
{
	const std::uint32_t seq = vision_seq_.load(std::memory_order_acquire);

	new_sample = false;
	target_rad = 0.0F;
	if (seq != vision_seq_seen_) {
		vision_seq_seen_ = seq;
		vision_age_s_ = 0.0F;
		new_sample = true;
		target_rad = vision_target_rad_.load(std::memory_order_relaxed);
	} else {
		vision_age_s_ += dt_s;
	}
	return config_.vision_timeout_s > 0.0F &&
	       vision_valid_.load(std::memory_order_relaxed) &&
	       vision_age_s_ <= config_.vision_timeout_s;
}

float Pitch::ClampAngle(float mech_rad) const
{
	return std::clamp(mech_rad, config_.min_rad, config_.max_rad);
}

bool Pitch:: Update(float stick, const JointState& motor, float dt_s,float& torque_nm)
{
	if (holding_pickup_) Stop();
	torque_nm = 0.0F;
	if (!(dt_s > 0.0F) || !motor.valid || !std::isfinite(motor.pos_total_rad) ||
	    !std::isfinite(motor.vel_rad_s)) {Stop();return false;}

	/* ---编码输出 遥杆行程确认--- */
	const float mech_rad = motor.pos_total_rad - config_.offset_rad;
	stick = std::clamp(FiniteOr(stick, 0.0F), -1.0F, 1.0F);

	if (!std::isfinite(mech_rad)) {Stop();return false;}

    /*首次进入进行初始化*/
	if (!armed_)
	{
		rate_pid_.Reset();
		if (stick != 0.0F) {return false;}
		target_rad_ = ClampAngle(mech_rad);
		armed_ = true;
	}

	/* ---视觉端目标抓取--- */
	bool new_sample = false;
	float vision_target = 0.0F;
	const bool vision_active =
		VisionActive(dt_s, new_sample, vision_target);
	if (new_sample) {
		vision_last_target_rad_ = vision_target;
	}
	if (!vision_active && vision_was_active_) {
		/* Hand the stick a clean start from the current arm angle. */
		target_rad_ = ClampAngle(mech_rad);
	}

	float target;
	if (vision_active)
	{
		if (new_sample) {
			target_rad_ = ClampAngle(mech_rad + vision_target);
		}
		target = target_rad_;
	}
	else
	{
		const float delta = config_.stick_sign * stick *config_.stick_rate_rad_s * dt_s;
		target = ClampAngle(target_rad_ + delta);
	}
	vision_was_active_ = vision_active;
	vision_active_ = vision_active;

	if (!std::isfinite(target))
	{
		Stop();
		return false;
	}
	target_rad_ = target;

	const float stick_rate = vision_active ? 0.0F :
		config_.torque_sign * config_.stick_sign * stick * config_.stick_rate_rad_s;
	return PositionTorque(mech_rad, stick_rate, motor, dt_s, torque_nm);
}

bool Pitch::HoldPickup(const JointState& motor, float dt_s, float& torque_nm)
{
	torque_nm = 0;
	const float mech_rad = motor.pos_total_rad - config_.offset_rad;
	if (!motor.valid || !(dt_s > 0 && dt_s <= 0.01F) ||
	    !std::isfinite(config_.pickup_encoder_rad) || !std::isfinite(mech_rad) || !std::isfinite(motor.vel_rad_s)) {
		Stop();
		return false;
	}
	if (!holding_pickup_) {
		Stop();
		holding_pickup_ = true;
		armed_ = true;
		target_rad_ = ClampAngle(mech_rad);
	}
	const float step = 0.4F * dt_s;
	const float goal = ClampAngle(config_.pickup_encoder_rad - config_.offset_rad);
	target_rad_ = ClampAngle(target_rad_ + std::clamp(goal - target_rad_, -step, step));
	return PositionTorque(mech_rad, 0, motor, dt_s, torque_nm);
}

bool Pitch::PositionTorque(float mech_rad, float stick_rate, const JointState& motor,
                           float dt_s, float& torque_nm)
{
	const float sign = config_.torque_sign;
	const float error = sign * (target_rad_ - mech_rad);
	const float rate_target = std::clamp(config_.angle_kp * error + stick_rate,-config_.max_rate_rad_s, config_.max_rate_rad_s);
	const float pid_torque =rate_pid_.Step(rate_target, sign * motor.vel_rad_s, dt_s);
	/*重力补偿*/
	const float gravity =config_.gravity_torque_nm * std::cos(mech_rad - config_.gravity_level_rad);
	float torque = pid_torque + FrictionFeedforward(rate_target) + gravity;

	if (config_.max_torque_nm > 0.0F)
	{
		torque = std::clamp(torque, -config_.max_torque_nm,config_.max_torque_nm);
	}
	if (!std::isfinite(torque)) {Stop();return false;}

	torque_nm = torque;
	return true;
}

} // namespace hr
