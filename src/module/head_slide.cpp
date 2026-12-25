/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/module/head_slide.h"
#include "heavy_robot/sensors/dr16.h"

#include <algorithm>
#include <cmath>

namespace hr {

HeadControl HeadSelector::Update(const RobotState& upper, const MotorRole* roles,
				 std::size_t count, bool can_ready, float deadband)
{
	std::size_t wheels = 0;
	for (std::size_t i = 0; roles && i < count && i < upper.joint_count; ++i) {
		if (roles[i] != MotorRole::FrictionWheel) continue;
		++wheels;
		const auto& wheel = upper.joints[i];
		wheel_seen_ |= wheel.valid || wheel.sample_count != 0;
	}
	// A lost wheel or a truncated slot table is not evidence of a missing head.
	if (!upper.operational || !upper.link_up || !can_ready || wheels != 2) {
		observing_ = false;
		mode_ = HeadControl::Waiting;
		return mode_;
	}
	if (!observing_) {
		observing_since_ = upper.time_ns;
		observing_ = true;
	}
	constexpr std::uint64_t detect_ns = 500000000ULL;
	const auto requested = wheel_seen_ ? HeadControl::Gimbal :
		(upper.time_ns - observing_since_ >= detect_ns ?
		 HeadControl::Slide : HeadControl::Waiting);
	if (requested != mode_) {
		mode_ = HeadControl::Waiting;
		// Do not carry held pickup switches over into firing controls.
		if (requested == HeadControl::Gimbal && pickup_active_ &&
		    (upper.remote.stop_switch != sensors::kDr16SwMid ||
		     upper.remote.left_switch != sensors::kDr16SwMid)) return mode_;
		if (upper.remote.valid && std::fabs(upper.remote.gimbal_yaw) <= deadband &&
		    std::fabs(upper.remote.left_y) <= deadband) {
			mode_ = requested;
			if (mode_ != HeadControl::Waiting) pickup_active_ = mode_ == HeadControl::Slide;
		}
	}
	return mode_;
}

void HeadSlide::Reset()
{
	status_.armed = false;
	reference_speed_ = {};
	for (auto& pi : speed_pi_) pi.Reset();
}

void HeadSlide::Configure(const HeadSlideConfig& config, const MotorRole* roles, std::size_t count)
{
	Reset();
	status_ = {};
	zero_rad_ = {};
	config_ = config;
	std::size_t n = 0;
	for (std::size_t i = 0; roles && i < count && i < kMaxJoints; ++i) {
		if (roles[i] != MotorRole::Gantry) continue;
		if (n < slots_.size()) slots_[n] = i;
		++n;
	}
	if (n != slots_.size() || config_.axes[0].input == config_.axes[1].input) return;
	const auto positive = [](float v) { return std::isfinite(v) && v > 0; };
	for (const auto& a : config_.axes) {
		if ((a.input != SlideInput::Yaw && a.input != SlideInput::Pitch) ||
		    (a.stick_sign != 1 && a.stick_sign != -1)) return;
		if (!std::isfinite(a.accel_rad_s2) || a.accel_rad_s2 < 0 || !positive(a.speed_rad_s) || !positive(a.kp_a_per_rad_s) ||
		    !positive(a.ki_a_per_rad) || !positive(a.integral_limit_a) ||
		    !positive(a.current_limit_a) || !positive(a.sync_kp) ||
		    !positive(a.trim_limit_rad_s) || a.trim_limit_rad_s > a.speed_rad_s ||
		    !(0 <= a.tolerance_rad && a.tolerance_rad < a.slow_rad &&
		      a.slow_rad < a.stop_rad && std::isfinite(a.stop_rad))) return;
		if (!a.direction[0] && !a.direction[1]) return;
		for (int sign : a.direction) {
			if (sign < -1 || sign > 1) return;
		}
	}
	for (std::size_t k = 0; k < speed_pi_.size(); ++k) {
		const auto& a = config_.axes[k / 2];
		speed_pi_[k].Configure({a.kp_a_per_rad_s, a.ki_a_per_rad, 0.0F},
			a.current_limit_a, std::min(a.integral_limit_a, a.current_limit_a));
	}
	status_.configured = true;
}

bool HeadSlide::FeedbackReady(const RobotState& state, bool& stationary) const
{
	stationary = true;
	if (!status_.configured || !state.operational || !state.link_up) return false;
	for (std::size_t k = 0; k < slots_.size(); ++k) {
		if (!config_.axes[k / 2].direction[k % 2]) continue;
		const auto slot = slots_[k];
		if (slot >= state.joint_count) return false;
		const auto& motor = state.joints[slot];
		if (!motor.valid || motor.feedback_time_ns > state.time_ns ||
		    state.time_ns - motor.feedback_time_ns > 10000000ULL ||
		    !std::isfinite(motor.pos_total_rad) || !std::isfinite(motor.vel_rad_s)) return false;
		stationary &= std::fabs(motor.vel_rad_s) <= 0.5F;
	}
	return true;
}

void HeadSlide::CaptureStartupZero(const RobotState& state)
{
	// Capture one common sample even while the remote is off. Never rebase on rearm.
	bool stationary;
	if (status_.zeroed || !FeedbackReady(state, stationary) || !stationary) return;
	for (std::size_t i = 0; i < slots_.size(); ++i) {
		if (config_.axes[i / 2].direction[i % 2])
			zero_rad_[i] = state.joints[slots_[i]].pos_total_rad;
	}
	status_.zeroed = true;
}

void HeadSlide::Update(const RobotState& state, float pitch, float yaw, MotorOutput& out)
{
	if (!status_.configured) return;
	for (auto slot : slots_) out.command[slot] = 0.0F;
	CaptureStartupZero(state);
	bool stationary;
	const bool ready = status_.zeroed && FeedbackReady(state, stationary) &&
		state.robot_enabled && state.remote.valid && !state.remote.stop &&
		state.control_on && state.head_control == HeadControl::Slide &&
		state.dt_s > 0.0F && state.dt_s <= 0.010F &&
		std::isfinite(pitch) && std::isfinite(yaw);
	if (!ready || status_.sync_fault) {
		Reset();
		return;
	}
	const bool neutral = pitch == 0 && yaw == 0;

	// Check both pairs before writing any current, including the idle pair.
	for (std::size_t i = 0; i < config_.axes.size(); ++i) {
		const auto& a = config_.axes[i];
		// 单侧运行不做双电机同步，已启用电机掉线仍会停机。
		if (!a.direction[0] || !a.direction[1]) continue;
		const auto travel = [&](std::size_t side) {
			const auto k = 2 * i + side;
			return a.direction[side] * (state.joints[slots_[k]].pos_total_rad - zero_rad_[k]);
		};
		const float error = travel(0) - travel(1);
		status_.error_rad[i] = error;
		if (!std::isfinite(error) || (config_.sync_enabled && std::fabs(error) >= a.stop_rad)) {
			status_.sync_fault = true;
			Reset();
			return;
		}
	}
	if (!status_.armed) {
		status_.armed = neutral && stationary;
		return;
	}

	for (std::size_t i = 0; i < config_.axes.size(); ++i) {
		const auto& a = config_.axes[i];
		const float stick = a.stick_sign * (a.input == SlideInput::Pitch ? pitch : yaw);
		auto& base = reference_speed_[i];
		// Keep real errors visible while bypassing both slowdown and trim in unsynced_slide.
		const float error = config_.sync_enabled ? status_.error_rad[i] : 0.0F;
		const float limit = a.speed_rad_s * (std::fabs(error) >= a.slow_rad ? 0.5F : 1.0F);
		const float requested = std::clamp(stick, -1.0F, 1.0F) * limit;
		const float previous = base;
		// 回中立即卸力。非零换向按斜坡过零，过零时清除旧方向积分。
		if (stick == 0 || a.accel_rad_s2 == 0) {
			base = requested;
		} else {
			const float step = a.accel_rad_s2 * state.dt_s;
			base = std::clamp(base + std::clamp(requested - base, -step, step), -limit, limit);
		}
		if (base == 0 || base * previous < 0) {
			speed_pi_[2 * i].Reset();
			speed_pi_[2 * i + 1].Reset();
		}
		if (stick == 0) continue;
		// Trim in the common axis frame. Neither motor may reverse to catch up.
		float trim_error = error;
		// Y feedback may arrive in separate CAN batches. Align only the trim
		// estimate to the newer sample. Slowdown and stop use measured travel.
		if (i == 0 && config_.sync_enabled && a.direction[0] && a.direction[1]) {
			const auto& left = state.joints[slots_[0]];
			const auto& right = state.joints[slots_[1]];
			const auto latest = std::max(left.feedback_time_ns, right.feedback_time_ns);
			const auto advance = [&](const JointState& motor, int direction) {
				const float lag = std::min(0.003F, (latest - motor.feedback_time_ns) * 1e-9F);
				return direction * std::clamp(motor.vel_rad_s, -a.speed_rad_s, a.speed_rad_s) * lag;
			};
			trim_error += advance(left, a.direction[0]) - advance(right, a.direction[1]);
		}
		const float excess = trim_error - std::clamp(trim_error, -a.tolerance_rad, a.tolerance_rad);
		const float bound = std::min(a.trim_limit_rad_s, std::fabs(base));
		const float trim = std::clamp(a.sync_kp * excess, -bound, bound);
		for (std::size_t side = 0; side < 2; ++side) {
			if (!a.direction[side]) continue;
			const auto slot = slots_[2 * i + side];
			const float speed = std::clamp(base + (side == 0 ? -trim : trim), -limit, limit);
			const float target = a.direction[side] * speed;
			auto& pi = speed_pi_[2 * i + side];
			// A leading motor can be commanded to stop by the sync correction.
			if (speed == 0.0F) pi.Reset();
			out.command[slot] = pi.Step(target, state.joints[slot].vel_rad_s, state.dt_s);
		}
	}
}

} // namespace hr
