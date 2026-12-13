/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/gateway/gateway_link.h"

#include <cstring>

namespace hr::gateway {

namespace {

constexpr std::uint64_t kSnapshotTimeoutNs =
	static_cast<std::uint64_t>(wire::kSnapshotTimeoutMs) * 1000000ULL;

} // namespace

void GatewayLink::Reset()
{
	status_ = Status{};
	last_seq_ = 0U;
	command_seq_ = 0U;
	last_change_ns_ = 0U;
	seen_ = false;
}

bool GatewayLink::Observe(const wire::Tx& tx, std::uint64_t now_ns)
{
	const bool changed = !seen_ || tx.seq != last_seq_;

	if (changed) {
		seen_ = true;
		last_seq_ = tx.seq;
		last_change_ns_ = now_ns;
		++status_.snapshots;
	}
	status_.seq = tx.seq;
	status_.time_ms = tx.time_ms;
	status_.command_seq = tx.command_seq;
	status_.can_ready = tx.can_ready;
	status_.command_valid = tx.command_valid != 0U;
	status_.snapshot_seen = seen_;
	for (std::size_t c = 0U; c < wire::kCanChannels; ++c) {
		status_.can_count[c] = tx.can_count[c];
		status_.rx_dropped[c] = tx.rx_dropped[c];
		status_.tx_dropped[c] = tx.tx_dropped[c];
	}
	status_.age_ns = seen_ ? now_ns - last_change_ns_ : 0U;
	status_.fresh = seen_ && status_.age_ns < kSnapshotTimeoutNs;
	return changed;
}

void GatewayLink::Fill(wire::Rx& rx, const CanBatch& batch,
		       bool send_commands)
{
	std::memset(&rx, 0, sizeof(rx));
	/* The firmware ignores a repeated command sequence. */
	rx.seq = ++command_seq_;
	if (seen_) {
		rx.ack_seq = last_seq_;
		rx.ack_valid = 1U;
	}
	if (!send_commands) {
		return;
	}
	for (std::uint8_t channel = 0U; channel < wire::kCanChannels;
	     ++channel) {
		const std::uint8_t count =
			batch.count[channel] > wire::kCanSlots
				? static_cast<std::uint8_t>(wire::kCanSlots)
				: batch.count[channel];

		rx.can_count[channel] = count;
		for (std::uint8_t slot = 0U; slot < count; ++slot) {
			EncodeRecord(batch.frames[channel][slot],
				     rx.can[channel][slot]);
		}
	}
}

} // namespace hr::gateway
