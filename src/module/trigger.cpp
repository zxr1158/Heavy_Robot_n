/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/module/trigger.h"

#include <algorithm>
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
	target_rad_ = 0.0F;
	phase_start_ns_ = 0U;
}

bool Trigger::Update(bool enabled, const JointState& motor, float dt_s,
		     std::uint64_t now_ns, float& torque_nm)
{
	return Step(Source::Remote, enabled ? Command::Fire : Command::Stop,
		    motor, dt_s, now_ns, torque_nm);
}

bool Trigger::UpdateVision(std::uint8_t mode, const JointState& motor,
			   float dt_s, std::uint64_t now_ns, float& torque_nm)
{
	const auto request = mode == 2U ? Command::Fire :
			     mode == 1U ? Command::Prepare : Command::Stop;
	return Step(Source::Vision, request, motor, dt_s, now_ns, torque_nm);
}

bool Trigger::Step(Source source, Command request, const JointState& motor,
		   float dt_s, std::uint64_t now_ns, float& torque_nm)
{
	/*输入检查*/
	torque_nm = 0.0F;
	if (request == Command::Stop) {Reset();return false;}
	if (phase_ == Phase::Fault || phase_ == Phase::TimedOut) return false;
	if (source != source_) {Reset();source_ = source;}
    /*-------*/

    /*开火检查*/
	const double elapsed = (now_ns - phase_start_ns_) * 1e-9;
	const bool valid = motor.valid && std::isfinite(motor.pos_total_rad) &&
	std::isfinite(motor.vel_rad_s) && std::isfinite(dt_s) && dt_s > 0.0F;
	if (phase_ == Phase::Feed) 
	{
		if (!valid) {phase_ = Phase::Fault;return false;}
		if (elapsed >= config_.feed_timeout_s) 
		{
			phase_ = config_.debug_timeout ? Phase::Hold : Phase::Fault;
		    phase_start_ns_ = now_ns;
		    torque_nm = config_.hold_torque_nm;
			return true;
		}
	}
	/*----*/
	/*-速度纠察-*/
	const float speed = std::fabs(motor.vel_rad_s);
	const float limit = phase_ == Phase::Feed
	? config_.feed_max_speed_rad_s : config_.max_speed_rad_s;

	if (!valid || !(speed <= limit)) {fill_time_s_ = 0.0F;return false;}
	/*-预开火-*/
	if (phase_ == Phase::PreFeed) {
		if (elapsed < config_.pre_feed_s)
	    {
			torque_nm = config_.pre_feed_torque_nm;
			return true;
		}
		phase_ = Phase::Feed;
		phase_start_ns_ = now_ns;
	}
	/*-Hold-*/
	if (phase_ == Phase::Hold)
	{
		if (elapsed < config_.hold_duration_s + config_.feed_interval_s) 
		{   
			torque_nm = config_.hold_torque_nm;
			return true;
		}
		Reset();//进入FillDetect
	}
    /*------*/

	/*-预填充检查-*/
	if (phase_ == Phase::FillDetect) {
		const bool still = speed <= config_.fill_speed_rad_s;
		fill_time_s_ = still ? fill_time_s_ + dt_s : 0.0F;
		if (!still || fill_time_s_ < config_.fill_detect_s) 
		{
			torque_nm = config_.fill_torque_nm;
			return true;
		}
		// 只锁存一次，跨越编码器单圈边界时仍沿累计角正向前进。
		target_rad_ = motor.pos_total_rad + config_.step_rad;
		phase_ = Phase::Ready;
	}
	/*----------*/


	/*-command分支-*/
	if (phase_ == Phase::Ready) {
		if (request == Command::Prepare) {
			torque_nm = config_.fill_torque_nm;
			return true;
		}
		phase_start_ns_ = now_ns;
		phase_ = Phase::PreFeed;
		torque_nm = config_.pre_feed_torque_nm;
		return true;
	}
    /*------------*/
    /*-到位检查；位置环PD输出-*/
	const float error = target_rad_ - motor.pos_total_rad;
	if (std::fabs(error) <= config_.position_tolerance_rad &&
	    speed <= config_.settle_speed_rad_s) {
		phase_ = Phase::Hold;
		phase_start_ns_ = now_ns;
		torque_nm = config_.hold_torque_nm;
		return true;
	}
	const float command = config_.position_kp * error - config_.velocity_kd * motor.vel_rad_s;
	
	if (!std::isfinite(command) || !(config_.torque_nm > 0.0F) 
	||!(config_.feed_timeout_s > 0.0F) || !std::isfinite(config_.feed_timeout_s)) 
	{phase_ = Phase::Fault;return false;}
	torque_nm = std::clamp(command, -config_.torque_nm, config_.torque_nm);
	return true;
	/*------------*/
}

} // namespace hr
