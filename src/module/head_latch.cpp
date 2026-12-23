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
	case LatchState::Closed: return "closed";
	case LatchState::Open: return "open";
	case LatchState::Fault: return "fault";
	}
	return "unknown";
}

const char* LatchFaultName(LatchFault fault)
{
	switch (fault) {
	case LatchFault::None: return "none";
	case LatchFault::Feedback: return "feedback";
	case LatchFault::Travel: return "travel";
	case LatchFault::Contact: return "contact";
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
	if (n != 2 || !config.confirm_ms || config.timeout_ms <= config.confirm_ms) return;
	for (const auto& m : config.motors) {
		if (!(std::isfinite(m.min_rad) && std::isfinite(m.max_rad) &&
		      m.min_rad <= m.open_min && m.open_min < m.open_max && m.open_max <= m.max_rad &&
		      m.min_rad <= m.closed_min && m.closed_min < m.closed_max && m.closed_max <= m.max_rad &&
		      (m.open_max < m.closed_min || m.closed_max < m.open_min) &&
		      0 <= config.open_hold_nm && config.open_hold_nm < m.contact_nm &&
		      m.contact_nm < m.limit_nm && m.limit_nm <= 5.0F)) return;
	}
	config_ = config;
	status_.state = LatchState::Idle;
}

void HeadLatch::Reset()
{
	released_ = false;
	sides_ = {};
	if (status_.state != LatchState::Unconfigured) status_ = {LatchState::Idle};
}

void HeadLatch::Update(const RobotState& state, MotorOutput& out)
{
	if (status_.state == LatchState::Unconfigured) return;
	for (auto slot : slots_) out.command[slot] = 0;
	const auto sw = state.remote.stop_switch;
	if (state.head_control != HeadControl::Slide || !state.control_on || !state.robot_enabled ||
	    !state.operational || !state.link_up || !state.remote.valid || state.remote.stop ||
	    (sw != sensors::kDr16SwMid && sw != sensors::kDr16SwUp)) {
		Reset();
		return;
	}
	if (status_.state == LatchState::Fault) return;
	const auto fail = [&](LatchFault fault) { status_ = {LatchState::Fault, fault}; };
	const auto now = state.time_ns;
	const bool edge = released_ && sw == sensors::kDr16SwUp;
	released_ = sw == sensors::kDr16SwMid;
	const bool moving = status_.state == LatchState::Opening || status_.state == LatchState::Closing;
	if (edge && !moving) {
		status_.state = next_open_ ? LatchState::Opening : LatchState::Closing;
		start_ns_ = now;
		sides_ = {};
	}
	if (status_.state == LatchState::Idle) return;
	const bool opening = status_.state == LatchState::Opening || status_.state == LatchState::Open;
	if (moving && (now < start_ns_ || now - start_ns_ >= config_.timeout_ms * 1000000ULL))
		return fail(LatchFault::Timeout);

	// Publish only after both sides pass. A fault on either side releases both.
	std::array<float, 2> commands{};
	for (std::size_t i = 0; i < 2; ++i) {
		const auto& m = config_.motors[i];
		const auto& j = state.joints[slots_[i]];
		auto& side = sides_[i];
		const float pos = j.pos_total_rad;
		if (slots_[i] >= state.joint_count || !j.valid || j.feedback_time_ns > now ||
		    now - j.feedback_time_ns > 10000000ULL || !std::isfinite(pos) ||
		    !std::isfinite(j.torque_nm)) return fail(LatchFault::Feedback);
		if (pos < m.min_rad || pos > m.max_rad) return fail(LatchFault::Travel);
		const float sign = (m.open_min > m.closed_max) == opening ? 1.0F : -1.0F;
		const bool in_window = opening ? pos >= m.open_min && pos <= m.open_max :
		                                  pos >= m.closed_min && pos <= m.closed_max;
		if (!side.done) {
			if (sign * j.torque_nm >= m.contact_nm) {
				if (!side.contact_ns) side.contact_ns = j.feedback_time_ns;
				if (j.feedback_time_ns >= side.contact_ns + config_.confirm_ms * 1000000ULL) {
					if (!in_window) return fail(LatchFault::Contact);
					side.done = true;
				}
			} else {
				side.contact_ns = 0;
			}
			// HPM's 0.5 Nm steps are spaced by 10 ms, not by EtherCAT cycles.
			if (!side.step_ns || now - side.step_ns >= 10000000ULL) {
				if (!side.contact_ns && (!side.step_ns || sign * (pos - side.last_pos) < 0.1F))
					side.torque = std::min(m.limit_nm, side.torque + 0.5F);
				side.last_pos = pos;
				side.step_ns = now;
			}
		}
		if (side.done && !in_window) return fail(LatchFault::Travel);
		commands[i] = sign * (side.done ? (opening ? config_.open_hold_nm : 0.0F) : side.torque);
	}
	if (sides_[0].done && sides_[1].done) {
		status_.state = opening ? LatchState::Open : LatchState::Closed;
		next_open_ = !opening;
	}
	for (std::size_t i = 0; i < 2; ++i) out.command[slots_[i]] = commands[i];
}

} // namespace hr
