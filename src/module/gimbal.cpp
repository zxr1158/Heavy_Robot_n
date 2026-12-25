/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/module/gimbal.h"

#include <algorithm>
#include <cmath>

#include "heavy_robot/algorithm/mecanum.h"
#include "heavy_robot/gateway/board_layout.h"

namespace hr {

namespace {

float FiniteOr(float value, float fallback)
{
	return std::isfinite(value) ? value : fallback;
}

} // namespace

void Gimbal::Configure(const GimbalConfig& config)
{
	config_ = config;
	config_.vision_timeout_s =
		FiniteOr(std::fabs(config_.vision_timeout_s), 0.0F);
	config_.friction_torque_nm =
		FiniteOr(std::fabs(config_.friction_torque_nm), 0.0F);
	config_.friction_rate_rad_s =
		FiniteOr(std::fabs(config_.friction_rate_rad_s), 0.0F);
	rate_pid_.Configure(config_.rate_gains, config_.max_torque_nm,config_.rate_integral_nm);
	Stop();
}

float Gimbal::FrictionFeedforward(float rate_target) const
{
	if (!(config_.friction_torque_nm > 0.0F) ||
	    !(config_.friction_rate_rad_s > 0.0F) ||
	    !std::isfinite(rate_target) || rate_target == 0.0F) {
		return 0.0F;
	}
	return config_.friction_torque_nm *
	       std::tanh(rate_target / config_.friction_rate_rad_s);
}

void Gimbal::Stop()
{
	holding_rear_ = false;
	running_ = false;
	open_loop_torque_nm_ = 0.0F;
	rate_pid_.Reset();
	/* Drop samples queued while stopped; only new samples may act. */
	vision_seq_seen_ = vision_seq_.load(std::memory_order_acquire);
	vision_target_rad_.store(0.0F, std::memory_order_relaxed);
	vision_age_s_ = 0.0F;
	vision_active_ = false;
	vision_was_active_ = false;
	vision_active_target_rad_ = 0.0F;
	vision_last_target_rad_ = 0.0F;
}

void Gimbal::SetVisionTarget(float yaw_target_rad, bool valid)
{
	if (!std::isfinite(yaw_target_rad) || !valid) {
		vision_target_rad_.store(0.0F, std::memory_order_relaxed);
		vision_valid_.store(false, std::memory_order_relaxed);
		vision_seq_.fetch_add(1U, std::memory_order_release);
		return;
	}
	/* Publish the new target before updating the freshness counter. */
	vision_target_rad_.store(yaw_target_rad, std::memory_order_relaxed);
	vision_valid_.store(true, std::memory_order_relaxed);
	vision_seq_.fetch_add(1U, std::memory_order_release);
}

bool Gimbal::VisionActive(float dt_s, bool& new_sample, float& target_rad)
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

bool Gimbal::Update(const GimbalCommand& command, const JointState& motor,const ImuState& imu, float dt_s, float& torque_nm)
{
	torque_nm = 0.0F;
	if (holding_rear_) Stop();
	if (config_.mode == GimbalMode::Off || !(dt_s > 0.0F) ||!std::isfinite(command.yaw)) 
	{
		Stop();
		return false;
	}
	if (config_.mode == GimbalMode::OpenLoop) {
		return UpdateOpenLoop(command, dt_s, torque_nm);
	}
	if (config_.mode == GimbalMode::Encoder) {
		return UpdateEncoder(command, motor, dt_s, torque_nm);
	}
	if (!imu.valid) {
		Stop();
		return false;
	}
	return UpdateCascade(command, imu, dt_s, torque_nm);
}

bool Gimbal::UpdateEncoder(const GimbalCommand& command,const JointState& motor, float dt_s, float& torque_nm)
{
	if (!motor.valid || !std::isfinite(motor.pos_total_rad) ||!std::isfinite(motor.vel_rad_s))
    {
		Stop();
		return false;
	}
	/* Multi-turn angle: the single-turn pos_rad wraps at +-p_max. */
	const float position = motor.pos_total_rad;
	bool new_sample = false;
	float vision_target = 0.0F;
	const bool vision = VisionActive(dt_s, new_sample, vision_target);
	if (new_sample) {
		vision_active_target_rad_ = position + vision_target;
		vision_last_target_rad_ = vision_target;
	}
	if (!vision && vision_was_active_) {
		/* Hand the stick a clean start from the current head angle. */
		target_rad_ = position;
	}

	if (!running_) {
		/* Hold wherever the head points now, so arming does not swing it. */
		target_rad_ = position;
		rate_pid_.Reset();
		running_ = true;
	}

	if (vision) {
		target_rad_ = vision_active_target_rad_;
	}
	vision_was_active_ = vision;
	vision_active_ = vision;

	const float stick_rate = vision
		? 0.0F
		: command.yaw * config_.max_rate_rad_s;
	const float requested = vision
		? vision_active_target_rad_
		: target_rad_ + stick_rate * dt_s;
	float error = requested - position;

	/* The target never leads the head far, so a blocked head cannot wind up. */
	error = std::clamp(error, -config_.max_lead_rad, config_.max_lead_rad);
	if (vision) {
		target_rad_ = vision_active_target_rad_;
	} else {
		target_rad_ = position + error;
	}
	return EncoderTorque(error, stick_rate, motor, dt_s, torque_nm);
}

bool Gimbal::HoldPickup(const JointState& motor, float dt_s, float& torque_nm)
{
	torque_nm = 0;
	if (config_.mode == GimbalMode::Off || !motor.valid || !(dt_s > 0 && dt_s <= 0.01F) ||
	    !std::isfinite(config_.pickup_encoder_rad) || !std::isfinite(motor.pos_rad) ||
	    !std::isfinite(motor.pos_total_rad) || !std::isfinite(motor.vel_rad_s)) {
		Stop();
		return false;
	}
	if (!holding_rear_) {
		Stop();
		holding_rear_ = true;
		target_rad_ = motor.pos_total_rad;
		// Pick one branch at entry so noise at the front cannot reverse the turn.
		rear_goal_rad_ = target_rad_ + std::remainder(config_.pickup_encoder_rad - motor.pos_rad,
		                                            2.0F * kDm4310Range.p_max);
	}
	const float step = 1.0F * dt_s; // 1 rad/s reference slew
	target_rad_ += std::clamp(rear_goal_rad_ - target_rad_, -step, step);
	const float lead = std::min(0.10F, std::fabs(config_.max_lead_rad));
	const float error = std::clamp(target_rad_ - motor.pos_total_rad, -lead, lead);
	target_rad_ = motor.pos_total_rad + error;
	return EncoderTorque(error, 0, motor, dt_s, torque_nm);
}

bool Gimbal::EncoderTorque(float error, float stick_rate, const JointState& motor,
                           float dt_s, float& torque_nm)
{
	const float rate_target =std::clamp(config_.angle_kp * error + stick_rate,
		-config_.max_head_rate_rad_s,config_.max_head_rate_rad_s);
	float raw_torque =
		rate_pid_.Step(rate_target, motor.vel_rad_s, dt_s) +
		FrictionFeedforward(rate_target);
	if (config_.max_torque_nm > 0.0F) {
		raw_torque = std::clamp(raw_torque, -config_.max_torque_nm,
					config_.max_torque_nm);
	}
	const float torque = config_.torque_sign * raw_torque;

	if (!std::isfinite(torque)) 
	{
		Stop();
		return false;
	}
	torque_nm = torque;
	return true;
}

bool Gimbal::UpdateOpenLoop(const GimbalCommand& command, float dt_s, float& torque_nm)
{
	/*
	 * No IMU, so no rate loop and no heading hold: the stick is the torque.
	 * The slew keeps a flick from stepping the motor straight to the limit.
	 */
	const float stick = std::clamp(command.yaw, -1.0F, 1.0F);
	const float target = config_.torque_sign * stick * config_.max_torque_nm;
	float torque = target;

	if (config_.max_torque_rate_nm_s > 0.0F) 
	{
		const float step = config_.max_torque_rate_nm_s * dt_s;

		torque = std::clamp(target, open_loop_torque_nm_ - step,open_loop_torque_nm_ + step);
	}
	open_loop_torque_nm_ = torque;
	torque_nm = torque;
	return true;
}

bool Gimbal::UpdateCascade(const GimbalCommand& command, const ImuState& imu,
			   float dt_s, float& torque_nm)
{
	const float yaw = imu.yaw_rad;
	/*
	 * The rate loop takes the gyro rate. Differentiating the ESKF yaw per
	 * control cycle sees repeated samples as zero rate and fresh samples as
	 * a jump (the IMU updates near 1 kHz, the loop at 1.25 kHz, and the
	 * gateway timestamp is quantised to 1 ms), which shows up as torque
	 * ripple at the sample rate.
	 */
	const float measured_rate = std::isfinite(imu.yaw_rate_rad_s)
		? imu.yaw_rate_rad_s
		: 0.0F;

	bool new_sample = false;
	float vision_target = 0.0F;
	const bool vision = VisionActive(dt_s, new_sample, vision_target);
	if (new_sample) {
		vision_active_target_rad_ = WrapRad(yaw + vision_target);
		vision_last_target_rad_ = vision_target;
	}
	if (!vision && vision_was_active_) {
		/* Hand the stick a clean start from the current head angle. */
		target_rad_ = yaw;
	}

	if (!running_) {
		/* Hold wherever the head points now, so arming does not swing it. */
		target_rad_ = yaw;
		rate_pid_.Reset();
		running_ = true;
	}

	if (vision) {
		target_rad_ = vision_active_target_rad_;
	}
	vision_was_active_ = vision;
	vision_active_ = vision;

	const float stick_rate = vision? 0.0F:
	command.yaw * config_.max_rate_rad_s;

	const float requested = vision?
	vision_active_target_rad_: target_rad_ + stick_rate * dt_s;
	float error = WrapRad(requested - yaw);

	/* The target never leads the head far, so a blocked head cannot wind up. */
	error = std::clamp(error, -config_.max_lead_rad, config_.max_lead_rad);
	if (vision) {
		target_rad_ = vision_active_target_rad_;
	} else {
		target_rad_ = WrapRad(yaw + error);
	}

	/* Feed the stick rate forward so turning does not wait for an error. */
	const float rate_target =std::clamp(config_.angle_kp * error + stick_rate,
    -config_.max_head_rate_rad_s,config_.max_head_rate_rad_s);

	float raw_torque =
		rate_pid_.Step(rate_target, measured_rate, dt_s) +
		FrictionFeedforward(rate_target);
	if (config_.max_torque_nm > 0.0F) {
		raw_torque = std::clamp(raw_torque, -config_.max_torque_nm,
					config_.max_torque_nm);
	}
	const float torque = config_.torque_sign * raw_torque;

	if (!std::isfinite(torque)) 
	{
		Stop();
		return false;
	}
	torque_nm = torque;
	return true;
}

} // namespace hr
