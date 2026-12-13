/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/sensors/dr16.h"

#include <cstring>

namespace hr::sensors {

namespace {

std::uint16_t LittleEndian16(const std::uint8_t* bytes)
{
	return static_cast<std::uint16_t>(
		static_cast<std::uint16_t>(bytes[0]) |
		(static_cast<std::uint16_t>(bytes[1]) << 8U));
}

bool ValidSwitch(std::uint8_t value)
{
	return value == kDr16SwUp || value == kDr16SwDown ||
	       value == kDr16SwMid;
}

} // namespace

bool DecodeDr16(const std::uint8_t* data, std::size_t length,
		Dr16Frame& frame)
{
	if (data == nullptr || length < kDr16FrameBytes) {
		return false;
	}

	/* Bytes 0..5 as one little-endian 48-bit word. */
	std::uint64_t bits = 0U;

	for (int i = 5; i >= 0; --i) {
		bits = (bits << 8U) | data[i];
	}

	Dr16Frame decoded{};

	for (std::size_t i = 0U; i < decoded.channel.size(); ++i) {
		decoded.channel[i] = static_cast<std::uint16_t>(
			(bits >> (11U * i)) & 0x7FFU);
		if (decoded.channel[i] < kDr16ChannelMin ||
		    decoded.channel[i] > kDr16ChannelMax) {
			return false;
		}
	}
	decoded.s1 = static_cast<std::uint8_t>((bits >> 46U) & 0x3U);
	decoded.s2 = static_cast<std::uint8_t>((bits >> 44U) & 0x3U);
	if (!ValidSwitch(decoded.s1) || !ValidSwitch(decoded.s2)) {
		return false;
	}

	decoded.mouse_x = static_cast<std::int16_t>(
		LittleEndian16(data + 6U));
	decoded.mouse_y = static_cast<std::int16_t>(
		LittleEndian16(data + 8U));
	decoded.mouse_z = static_cast<std::int16_t>(
		LittleEndian16(data + 10U));
	decoded.mouse_left = data[12] != 0U;
	decoded.mouse_right = data[13] != 0U;
	decoded.keys = LittleEndian16(data + 14U);
	decoded.wheel = LittleEndian16(data + 16U);

	frame = decoded;
	return true;
}

} // namespace hr::sensors
