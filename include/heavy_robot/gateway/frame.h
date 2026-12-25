/* SPDX-License-Identifier: Apache-2.0 */

/*
 * One classic CAN frame as it travels through the gateway's 16-byte record.
 * This is the only conversion between the PDO record and a decoded frame.
 */

#ifndef HEAVY_ROBOT_GATEWAY_FRAME_H_
#define HEAVY_ROBOT_GATEWAY_FRAME_H_

#include <cstdint>

#include "heavy_robot/ethercat/process_data.h"

namespace hr::gateway {

struct CanFrame {
	std::uint32_t id = 0U;
	std::uint8_t dlc = 0U;
	std::uint8_t flags = 0U;
	std::uint8_t data[8] = {};

	bool extended() const { return (flags & wire::kCanFrameIde) != 0U; }
	bool rtr() const { return (flags & wire::kCanFrameRtr) != 0U; }
};

CanFrame DecodeRecord(const wire::CanRecord& record);
void EncodeRecord(const CanFrame& frame, wire::CanRecord& record);

/* A batch is one RxPDO's worth of frames, indexed by channel and slot. */
struct CanBatch {
	CanFrame frames[wire::kCanChannels][wire::kCanSlots]{};
	std::uint8_t count[wire::kCanChannels] = {};

	void Clear();
	/* Returns false when the channel already holds its four frames. */
	bool Add(std::uint8_t channel, const CanFrame& frame);
};

} // namespace hr::gateway

#endif // HEAVY_ROBOT_GATEWAY_FRAME_H_
