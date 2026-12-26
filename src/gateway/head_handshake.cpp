/* SPDX-License-Identifier: Apache-2.0 */
#include "heavy_robot/gateway/head_handshake.h"
#include "heavy_robot/sensors/dr16.h"

#include <algorithm>
#include <iterator>

namespace hr::gateway {
namespace {
constexpr std::size_t kCan1 = 1;
constexpr std::uint8_t kMarker = 0xA5;
constexpr std::uint64_t kCanDelayNs = 20000000000ULL;
constexpr std::uint64_t kPeriodNs = 10000000ULL;
}

unsigned HeadHandshake::CountHeartbeats(const wire::Tx& tx)
{
	unsigned matches = 0;
	const auto count = std::min<std::size_t>(tx.can_count[kCan1], wire::kCanSlots);
	for (std::size_t n = 0; n < count; ++n) {
		const auto& f = tx.can[kCan1][n];
		if (f.id == 0 && f.flags == 0 && f.dlc == 8 &&
		    std::all_of(std::begin(f.data), std::end(f.data),
				[](std::uint8_t byte) { return byte == kMarker; }))
			++matches;
	}
	return matches;
}

void HeadHandshake::TrackHeartbeats(std::uint64_t now, unsigned count)
{
	// Measure only new Tx frames, even when the remote is off. A stale
	// heartbeat is a diagnostic and must not drop the power keepalive.
	constexpr std::uint64_t timeout = 100000000ULL;
	if (status_.heartbeat_count && now - last_ns_ >= timeout) {
		status_.heartbeat_online = false;
		status_.heartbeat_hz = 0;
	}
	if (count) {
		status_.heartbeat_count += count;
		if (!status_.heartbeat_online) {
			window_ns_ = now;
			window_count_ = status_.heartbeat_count;
		}
		status_.heartbeat_online = true;
		last_ns_ = now;
		const auto elapsed = now - window_ns_;
		if (elapsed >= 500000000ULL) {
			status_.heartbeat_hz = (status_.heartbeat_count - window_count_) * 1e9 / elapsed;
			window_count_ = status_.heartbeat_count;
			window_ns_ = now;
		}
	}
	if (status_.heartbeat_count) status_.heartbeat_age_ms = (now - last_ns_) * 1e-6F;
}

void HeadHandshake::Update(const RobotState& state, bool enabled, unsigned heartbeats, wire::Rx& rx)
{
	TrackHeartbeats(state.time_ns, heartbeats);
	const auto& remote = state.remote;
	if (!enabled || !state.control_on || !state.operational || !state.link_up ||
	    !state.robot_enabled || !remote.valid || remote.stop) {
		status_.confirmed = status_.active = status_.can_active = switch_mid_ = false;
		return;
	}

	// Only Slide can start the supply. Keep the 10 ms heartbeat independent
	// of S2 and mode once latched, including Waiting -> Gimbal handover.
	const bool slide = state.head_control == HeadControl::Slide;
	if (!status_.active) {
		if (state.head_control == HeadControl::Gimbal) status_.confirmed = false;
		else if (heartbeats) status_.confirmed = true;
		if (slide && status_.confirmed && switch_mid_ && remote.left_switch == sensors::kDr16SwUp) {
			status_.active = true;
			next_ns_ = state.time_ns + kCanDelayNs;
		}
	}
	switch_mid_ = slide && status_.confirmed && remote.left_switch == sensors::kDr16SwMid;
	if (!status_.active) return;

	std::fill_n(rx.uart2, 3, kMarker);
	++status_.uart_requests;
	if (state.time_ns < next_ns_) return;
	// Advance absolute deadlines to avoid accumulating cycle rounding error.
	next_ns_ += ((state.time_ns - next_ns_) / kPeriodNs + 1) * kPeriodNs;
	auto& count = rx.can_count[kCan1];
	if (count >= wire::kCanSlots) return;
	CanFrame reply{};
	reply.id = 0x001;
	reply.dlc = 8;
	std::fill_n(reply.data, 8, kMarker);
	EncodeRecord(reply, rx.can[kCan1][count++]);
	++status_.can_replies;
	status_.can_active = true;
}

} // namespace hr::gateway
