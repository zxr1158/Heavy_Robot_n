/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/module/pitch.h"
#include "heavy_robot/gateway/board_layout.h"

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
	config_.stick_accel_rad_s2 = FiniteOr(std::fabs(config_.stick_accel_rad_s2), 0.0F);
	config_.stick_sign = UnitSign(FiniteOr(config_.stick_sign, 1.0F));
	config_.offset_rad = FiniteOr(config_.offset_rad, 0.0F);
	config_.min_rad = FiniteOr(config_.min_rad, 0.0F);
	config_.max_rad = FiniteOr(config_.max_rad, 0.0F);
	if (config_.min_rad > config_.max_rad) {std::swap(config_.min_rad, config_.max_rad);}
	if (std::fabs(config_.torque_sign) != 1.0F || !std::isfinite(config_.max_torque_nm))
		config_.max_torque_nm = 0.0F;
	config_.max_torque_nm = std::min({config_.max_torque_nm, PitchConfig::kTorqueLimitNm, kDm4340Range.t_max});
	config_.gravity_torque_nm = FiniteOr(config_.gravity_torque_nm, 0.0F);
	config_.gravity_level_rad =FiniteOr(config_.gravity_level_rad, 0.0F);
	config_.friction_torque_nm = FiniteOr(std::fabs(config_.friction_torque_nm), 0.0F);
	config_.friction_rate_rad_s = FiniteOr(std::fabs(config_.friction_rate_rad_s), 0.0F);
	config_.vision_timeout_s =FiniteOr(std::fabs(config_.vision_timeout_s), 0.0F);

	lqr_.Configure(config_.lqr, config_.max_rate_rad_s,
	               config_.max_torque_nm, config_.max_torque_rate_nm_s);
	Stop();
}

void Pitch::Stop()
{
	lqr_.Reset();
	target_rad_ = 0.0F;
	manual_rate_ = 0.0F;
	holding_pickup_ = false;
	armed_ = false;
	/* Drop samples queued while stopped; only new samples may act. */
	vision_seq_seen_ = vision_seq_.load(std::memory_order_acquire);
	vision_target_rad_.store(0.0F, std::memory_order_relaxed);
	vision_age_s_ = 0.0F;
	vision_active_ = false;
	vision_was_active_ = false;
	vision_last_target_rad_ = 0.0F;
	manual_rate_ = 0.0F;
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

bool Pitch::Update(float stick, const JointState& motor, float dt_s,float& torque_nm)
{
	if (holding_pickup_) Stop();
	torque_nm = 0.0F;
	if (!(dt_s > 0 && dt_s <= 0.01F) || !motor.valid || !std::isfinite(motor.pos_total_rad) ||
	    !std::isfinite(motor.vel_rad_s) || !std::isfinite(stick)) {Stop();return false;}

	/* ---编码输出 遥杆行程确认--- */
	const float mech_rad = motor.pos_total_rad - config_.offset_rad;
	stick = std::clamp(stick, -1.0F, 1.0F);

	if (!std::isfinite(mech_rad)) {Stop();return false;}

    /*首次进入进行初始化*/
	if (!armed_)
	{
		lqr_.Reset();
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

	float target = target_rad_;
	if (vision_active) {
		manual_rate_ = 0;
		if (new_sample) target = ClampAngle(mech_rad + vision_target);
	} else {
		const float request = config_.stick_sign * stick * config_.stick_rate_rad_s;
		// Do not coast on release or continue in the old direction on reversal.
		if (request * manual_rate_ <= 0) manual_rate_ = 0;
		const float accel = config_.stick_accel_rad_s2;
		const float remaining = request < 0 ? target_rad_ - config_.min_rad
		                                    : config_.max_rad - target_rad_;
		// Reserve one cycle of travel before the braking ramp (v² / 2a).
		const float dv = accel * dt_s;
		const float stop_rate = std::sqrt(dv * dv + 2 * accel * std::max(0.0F, remaining)) - dv;
		const float speed = std::min({std::fabs(request), std::fabs(manual_rate_) + dv,
		                              std::max(0.0F, stop_rate)});
		manual_rate_ = std::copysign(speed, request);
		target = ClampAngle(target_rad_ + manual_rate_ * dt_s);
		// Snap the final sub-encoder increment so a held stick gives zero feedforward.
		if (speed > 0 && remaining < 1e-6F)
			target = request < 0 ? config_.min_rad : config_.max_rad;
	}
	vision_was_active_ = vision_active;
	vision_active_ = vision_active;

	if (!std::isfinite(target))
	{
		Stop();
		return false;
	}
	target_rad_ = target;

	if (target_rad_ == config_.min_rad || target_rad_ == config_.max_rad) manual_rate_ = 0;
	return PositionTorque(mech_rad, manual_rate_, motor, dt_s, torque_nm);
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
	const float gravity = config_.gravity_torque_nm * std::cos(mech_rad - config_.gravity_level_rad);
	if (!lqr_.Step(error, sign * stick_rate, sign * motor.vel_rad_s,
	               config_.friction_torque_nm, config_.friction_rate_rad_s,
	               gravity, dt_s, torque_nm)) {
		Stop();
		return false;
	}
	return true;
}

} // namespace hr
