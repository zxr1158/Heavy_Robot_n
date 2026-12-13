/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/gateway/frame.h"

#include <algorithm>
#include <cstring>

namespace hr::gateway {

CanFrame DecodeRecord(const wire::CanRecord& record)
{
	CanFrame frame;

	frame.id = record.id;
	frame.dlc = static_cast<std::uint8_t>(std::min<unsigned>(record.dlc, 8U));
	frame.flags = record.flags;
	if (!frame.rtr()) {
		std::memcpy(frame.data, record.data, frame.dlc);
	}
	return frame;
}

void EncodeRecord(const CanFrame& frame, wire::CanRecord& record)
{
	record.id = frame.id;
	record.dlc = static_cast<std::uint8_t>(std::min<unsigned>(frame.dlc, 8U));
	record.flags = static_cast<std::uint8_t>(
		frame.flags & (wire::kCanFrameIde | wire::kCanFrameRtr));
	record.reserved[0] = 0U;
	record.reserved[1] = 0U;
	std::memset(record.data, 0, sizeof(record.data));
	if (!frame.rtr()) {
		std::memcpy(record.data, frame.data, record.dlc);
	}
}

void CanBatch::Clear()
{
	for (std::uint8_t channel = 0U; channel < wire::kCanChannels; ++channel) {
		count[channel] = 0U;
	}
}

bool CanBatch::Add(std::uint8_t channel, const CanFrame& frame)
{
	if (channel >= wire::kCanChannels ||
	    count[channel] >= wire::kCanSlots) {
		return false;
	}
	frames[channel][count[channel]] = frame;
	++count[channel];
	return true;
}

} // namespace hr::gateway
