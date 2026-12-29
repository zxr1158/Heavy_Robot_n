/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

#include "heavy_robot/gateway/frame.h"
#include "heavy_robot/model/robot_state.h"

namespace hr::gateway {

struct HeadHandshakeStatus {
	bool heartbeat_online = false;
	float heartbeat_hz = 0;
	float heartbeat_age_ms = -1;
	std::uint64_t heartbeat_count = 0;
	bool confirmed = false;
	bool active = false;
	bool can_active = false;
	std::uint32_t can_replies = 0;
	std::uint32_t uart_requests = 0;
};

class HeadHandshake {
public:
	// Only call on a new upper-board Tx snapshot.
	static unsigned CountHeartbeats(const wire::Tx& tx);
	// Append to the upper-board image after the regular motor batch and ACK.
	void Update(const RobotState& state, bool enabled, unsigned heartbeats, wire::Rx& rx);
	const HeadHandshakeStatus& status() const { return status_; }

private:
	HeadHandshakeStatus status_{};
	void TrackHeartbeats(std::uint64_t now, unsigned count);
	std::uint64_t last_ns_ = 0;
	std::uint64_t window_ns_ = 0;
	std::uint64_t window_count_ = 0;
	bool switch_mid_ = false;
	std::uint64_t next_ns_ = 0;
};

} // namespace hr::gateway
