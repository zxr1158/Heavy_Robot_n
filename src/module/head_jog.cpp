/* SPDX-License-Identifier: Apache-2.0 */
#include "heavy_robot/module/head_jog.h"
#include "heavy_robot/sensors/dr16.h"

#include <algorithm>
#include <cmath>

namespace hr {

void HeadJog::Update(const RobotState& s, unsigned slot, float limit, MotorOutput& out)
{
	out = {};
	out.block_manual = true;
	out.inhibited.set();
	out.command_count = s.joint_count;
	const auto& r = s.remote;
	const auto lock = [&] { phase_ = Phase::Locked; };
	const bool slide = slot == 11 || slot == 13;
	if ((!slide && slot != 2 && slot != 3) || slot >= s.joint_count) return lock();
	const auto& j = s.joints[slot];
	const bool fresh = j.valid && j.feedback_time_ns <= s.time_ns &&
	                   s.time_ns - j.feedback_time_ns <= 10000000ULL;
	const unsigned status = j.dm_header >> 4;
	if (!slide && fresh) {
		if ((j.dm_header & 15U) != slot || status > 1U) dm_fault_ = true;
		else if (r.valid && r.stop_switch == sensors::kDr16SwDown) dm_fault_ = false;
	}
	if ((!slide && dm_fault_) || !s.operational ||
	    !s.control_on || !s.link_up || !s.robot_enabled || !r.valid || r.stop ||
	    r.left_switch != sensors::kDr16SwMid || !std::isfinite(r.left_y) ||
	    !(limit > 0) || !(s.dt_s > 0 && s.dt_s <= 0.01F)) return lock();

	const bool neutral = std::fabs(r.left_y) <= 0.05F;
	const bool centred = r.stop_switch == sensors::kDr16SwMid && neutral;
	if (slide && centred) out.inhibited.reset(slot);
	if (!slide && centred && !j.valid && !j.sample_count) {
		// Bootstrap drives which only reply after the first enable request.
		out.inhibited.reset(slot);
		out.dm_enable_request.set(slot);
	}
	if (!fresh || !std::isfinite(j.pos_total_rad) ||
	    !std::isfinite(j.vel_rad_s) || !std::isfinite(j.torque_nm) ||
	    (slide && std::fabs(j.vel_rad_s) >= 1.0F)) return lock();
	if (!slide && status != 1U) {
		if (centred) {
			out.inhibited.reset(slot);
			out.dm_enable_request.set(slot);
		}
		return lock();
	}
	if (r.stop_switch == sensors::kDr16SwMid) {
		phase_ = neutral ? Phase::Neutral : Phase::Locked;
		return;
	}
	if (r.stop_switch != sensors::kDr16SwUp || phase_ == Phase::Locked) return lock();
	if (phase_ == Phase::Neutral) {
		phase_ = neutral ? Phase::Ready : Phase::Locked;
		return;
	}
	if (phase_ == Phase::WaitCenter) {
		if (neutral) phase_ = Phase::Ready;
		return;
	}
	if (phase_ == Phase::Ready) {
		if (neutral) return;
		start_ns_ = s.time_ns;
		if (slide) start_rad_ = j.pos_total_rad;
		sign_ = std::copysign(1.0F, r.left_y);
		phase_ = Phase::Moving;
	}
	if (s.time_ns < start_ns_) return lock();
	if (slide && (s.time_ns - start_ns_ >= 200000000ULL ||
	              std::fabs(j.pos_total_rad - start_rad_) >= 0.10F)) return lock();
	// A skipped centre sample must not cause an immediate reversal.
	if (neutral || sign_ * r.left_y <= 0) {
		if (slide) return lock();
		phase_ = neutral ? Phase::Ready : Phase::WaitCenter;
		return;
	}
	out.inhibited.reset(slot);
	out.enable = true;
	out.command[slot] = std::clamp(r.left_y, -1.0F, 1.0F) * std::min(limit, slide ? 0.30F : 2.00F);
}

} // namespace hr
