/* SPDX-License-Identifier: Apache-2.0 */
#include "heavy_robot/module/head_latch.h"
#include "heavy_robot/sensors/dr16.h"

#include <algorithm>
#include <cmath>

namespace hr {

const char* LatchStateName(LatchState state)
{
	switch (state) {
	case LatchState::Unconfigured: return "unconfigured";
	case LatchState::Idle: return "idle";
	case LatchState::Closing: return "closing";
	case LatchState::Opening: return "opening";
	case LatchState::ReadyToClose: return "ready_to_close";
	case LatchState::ReadyToOpen: return "ready_to_open";
	case LatchState::Fault: return "fault";
	}
	return "unknown";
}

const char* LatchFaultName(LatchFault fault)
{
	switch (fault) {
	case LatchFault::None: return "none";
	case LatchFault::Feedback: return "feedback";
	case LatchFault::Timeout: return "timeout";
	}
	return "unknown";
}

void HeadLatch::Configure(const LatchConfig& config, const MotorRole* roles, std::size_t count)
{
	*this = HeadLatch{};
	std::size_t n = 0;
	for (std::size_t i = 0; roles && i < count && i < kMaxJoints; ++i) {
		if (roles[i] != MotorRole::Lock) continue;
		if (n == slots_.size()) return;
		slots_[n++] = i;
	}
	if (n != 2 || !config.timeout_ms ||
	    !(config.limit_nm > 0 && config.limit_nm <= 2.0F)) return;
	config_ = config;
	status_.state = LatchState::Idle;
}

void HeadLatch::Reset()
{
	next_open_ = false;
	hold_until_ns_ = 0;
	if (status_.state != LatchState::Unconfigured) status_ = {LatchState::Idle};
}

void HeadLatch::Update(const RobotState& state, MotorOutput& out)
{
	if (status_.state == LatchState::Unconfigured) return;
	for (auto slot : slots_) {
		out.command[slot] = 0;
		out.inhibited.set(slot);
		out.dm_enable_request.reset(slot);
	}
	const auto sw = state.remote.stop_switch;
	if (state.head_control != HeadControl::Slide || !state.control_on || !state.robot_enabled ||
	    !state.operational || !state.link_up || !state.remote.valid || state.remote.stop ||
	    (sw != sensors::kDr16SwMid && sw != sensors::kDr16SwUp)) {
		Reset();
		return;
	}
	const auto now = state.time_ns;
	const bool mid = state.remote.stop_switch == sensors::kDr16SwMid;
	const bool centred = mid && state.remote.left_switch == sensors::kDr16SwMid &&
		std::fabs(state.remote.left_y) <= 0.05F && std::fabs(state.remote.gimbal_yaw) <= 0.05F;
	const bool moving = status_.state == LatchState::Opening || status_.state == LatchState::Closing;
	const auto fail = [&](LatchFault fault) {
		status_ = {LatchState::Fault, fault};
	};
	if (status_.state == LatchState::Fault) return;
	// Validate both sides before publishing even an enable request.
	std::array<bool, 2> request{};
	bool ready = true;
	for (std::size_t i = 0; i < slots_.size(); ++i) {
		if (slots_[i] >= state.joint_count) return fail(LatchFault::Feedback);
		const auto& j = state.joints[slots_[i]];
		if (!j.valid || j.feedback_time_ns > now || now - j.feedback_time_ns > 10000000ULL ||
		    !std::isfinite(j.pos_rad) || !std::isfinite(j.vel_rad_s) || !std::isfinite(j.torque_nm)) {
			if (moving) return fail(LatchFault::Feedback);
			ready = false;
			request[i] = !j.valid && !j.sample_count;
			continue;
		}
		const unsigned id = 2U + i; // CAN3 ID 2 and ID 3, in lock role order.
		if (j.dm_header != (0x10U | id)) {
			if (moving || j.dm_header != id) return fail(LatchFault::Feedback);
			ready = false;
			request[i] = true;
		}
	}
	if (!ready) {
		Reset();
		if (centred) {
			for (std::size_t i = 0; i < slots_.size(); ++i) {
				if (!request[i]) continue;
				out.inhibited.reset(slots_[i]);
				out.dm_enable_request.set(slots_[i]);
			}
		}
		return;
	}

	if (!moving) {
		if (mid) {
			status_.state = centred ? (next_open_ ? LatchState::ReadyToOpen : LatchState::ReadyToClose)
			                        : LatchState::Idle;
			return;
		}
		if (status_.state == LatchState::ReadyToClose) status_.state = LatchState::Closing;
		else if (status_.state == LatchState::ReadyToOpen) status_.state = LatchState::Opening;
		else return;
		start_ns_ = now;
		hold_until_ns_ = 0;
	}
	if (now < start_ns_ || now - start_ns_ >= config_.timeout_ms * 1000000ULL)
		return fail(LatchFault::Timeout);

	const bool opening = status_.state == LatchState::Opening;
	if (hold_until_ns_ && now >= hold_until_ns_) {
		// The neutral MIT frames remain active. No disable or fault on normal expiry.
		status_.state = LatchState::Idle;
		next_open_ = !opening;
		return;
	}

	// Use wall-clock steps to avoid drift at a 600 us control period.
	const auto steps = 1 + (now - start_ns_) / 10000000ULL;
	const float effort = std::min(config_.limit_nm, 0.05F * static_cast<float>(steps));
	if (!hold_until_ns_ && effort >= config_.limit_nm)
		hold_until_ns_ = now + LatchConfig::peak_hold_ms * 1000000ULL;
	// Both locks follow the same torque profile, regardless of encoder angle.
	const float command = opening ? -effort : effort;
	for (auto slot : slots_) {
		out.inhibited.reset(slot);
		out.command[slot] = command;
	}
}

} // namespace hr
