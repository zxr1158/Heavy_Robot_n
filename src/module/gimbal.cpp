/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/module/gimbal.h"

#include <algorithm>
#include <cmath>

#include "heavy_robot/algorithm/mecanum.h"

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
	rate_pid_.Configure(config_.rate_gains, config_.max_torque_nm,config_.rate_integral_nm);
	Stop();
}

void Gimbal::Stop()
{
	running_ = false;
	have_yaw_ = false;
	open_loop_torque_nm_ = 0.0F;
	rate_pid_.Reset();
	vision_seq_seen_ = 0U;
	vision_age_s_ = 0.0F;
}

void Gimbal::SetVisionTarget(float yaw_rad, bool valid)
{
	if (!std::isfinite(yaw_rad)) {
		valid = false;
		yaw_rad = 0.0F;
	}
	/* Publish the new sample before updating the freshness counter. */
	vision_target_rad_.store(yaw_rad, std::memory_order_relaxed);
	vision_valid_.store(valid, std::memory_order_relaxed);
	vision_seq_.fetch_add(1U, std::memory_order_release);
}

bool Gimbal::VisionActive(float dt_s)
{
	const std::uint32_t seq = vision_seq_.load(std::memory_order_acquire);

	if (seq != vision_seq_seen_) {
		vision_seq_seen_ = seq;
		vision_age_s_ = 0.0F;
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
	const bool vision = VisionActive(dt_s);

	if (!running_) {
		/* Hold wherever the head points now, so arming does not swing it. */
		target_rad_ = position;
		rate_pid_.Reset();
		running_ = true;
	}

	const float stick_rate = vision
		? 0.0F
		: command.yaw * config_.max_rate_rad_s;
	const float requested = vision
		? vision_target_rad_.load(std::memory_order_relaxed)
		: target_rad_ + stick_rate * dt_s;
	float error = requested - position;

	/* The target never leads the head far, so a blocked head cannot wind up. */
	error = std::clamp(error, -config_.max_lead_rad, config_.max_lead_rad);
	target_rad_ = position + error;
	const float rate_target =std::clamp(config_.angle_kp * error + stick_rate,
		-config_.max_head_rate_rad_s,config_.max_head_rate_rad_s);
	const float torque =config_.torque_sign *rate_pid_.Step(rate_target, motor.vel_rad_s, dt_s);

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
	float measured_rate = 0.0F;

	if (have_yaw_) {
		/* Wrapped delta, so crossing +-pi does not spike the derivative. */
		measured_rate = WrapRad(yaw - previous_yaw_rad_) / dt_s;
	}
	previous_yaw_rad_ = yaw;
	have_yaw_ = true;

	const bool vision = VisionActive(dt_s);

	if (!running_) {
		/* Hold wherever the head points now, so arming does not swing it. */
		target_rad_ = yaw;
		rate_pid_.Reset();
		running_ = true;
	}

	const float stick_rate = vision
		? 0.0F
		: command.yaw * config_.max_rate_rad_s;
	const float requested = vision
		? vision_target_rad_.load(std::memory_order_relaxed)
		: target_rad_ + stick_rate * dt_s;
	float error = WrapRad(requested - yaw);

	/* The target never leads the head far, so a blocked head cannot wind up. */
	error = std::clamp(error, -config_.max_lead_rad, config_.max_lead_rad);
	target_rad_ = WrapRad(yaw + error);

	/* Feed the stick rate forward so turning does not wait for an error. */
	const float rate_target =std::clamp(config_.angle_kp * error + stick_rate,
		-config_.max_head_rate_rad_s,config_.max_head_rate_rad_s);
	/*
	 * The head IMU yaw and the DM4310's positive torque/position are both
	 * counter-clockwise positive, so the rate loop's torque goes straight to
	 * the motor. If the motor is mounted reversed ("positive torque turns the
	 * head clockwise"), set GimbalConfig::torque_sign to -1: otherwise this
	 * loop is positive feedback and the head runs away at power-on.
	 */
	const float torque = config_.torque_sign *
			     rate_pid_.Step(rate_target, measured_rate, dt_s);

	if (!std::isfinite(torque)) 
	{
		Stop();
		return false;
	}
	torque_nm = torque;
	return true;
}

} // namespace hr
