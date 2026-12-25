/* SPDX-License-Identifier: Apache-2.0 */

/*
 * Per-slave gateway handshake, independent of what the CAN frames mean.
 *
 * The gateway publishes a Tx snapshot and then waits: it builds the next one
 * only after the master acknowledges the current snapshot sequence. The
 * master therefore has to
 *   - read a snapshot exactly once (decode when the sequence changes),
 *   - acknowledge that sequence in the next RxPDO, and
 *   - advance the Rx command sequence every cycle so the firmware accepts
 *     the batch (a repeated sequence is ignored).
 */

#ifndef HEAVY_ROBOT_GATEWAY_GATEWAY_LINK_H_
#define HEAVY_ROBOT_GATEWAY_GATEWAY_LINK_H_

#include <cstdint>

#include "heavy_robot/gateway/frame.h"
#include "heavy_robot/ethercat/process_data.h"

namespace hr::gateway {

class GatewayLink {
public:
	struct Status {
		std::uint32_t seq = 0U;         /* Tx snapshot sequence */
		std::uint32_t time_ms = 0U;     /* gateway uptime */
		std::uint32_t command_seq = 0U; /* last Rx sequence it accepted */
		std::uint8_t can_count[wire::kCanChannels] = {};
		std::uint32_t rx_dropped[wire::kCanChannels] = {};
		std::uint32_t tx_dropped[wire::kCanChannels] = {};
		std::uint8_t can_ready = 0U;
		bool command_valid = false;
		bool snapshot_seen = false;
		bool fresh = false; /* a new snapshot within the timeout */
		std::uint64_t age_ns = 0U;
		std::uint32_t snapshots = 0U;
	};

	void Reset();

	/* Returns true when this is a new snapshot sequence. */
	bool Observe(const wire::Tx& tx, std::uint64_t now_ns);

	/*
	 * Fills one Rx image: a fresh command sequence, the ack for the last
	 * snapshot read, and the batch when send_commands is set. Every call
	 * advances `seq`, even when the batch is empty.
	 */
	void Fill(wire::Rx& rx, const CanBatch& batch, bool send_commands);

	const Status& status() const { return status_; }
	std::uint32_t last_snapshot_seq() const { return last_seq_; }

private:
	Status status_{};
	std::uint32_t last_seq_ = 0U;
	std::uint32_t command_seq_ = 0U;
	std::uint64_t last_change_ns_ = 0U;
	bool seen_ = false;
};

} // namespace hr::gateway

#endif // HEAVY_ROBOT_GATEWAY_GATEWAY_LINK_H_
