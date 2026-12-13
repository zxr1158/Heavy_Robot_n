/* SPDX-License-Identifier: Apache-2.0 */

/*
 * DR16 receiver frame, as forwarded by the gateway.
 *
 * The receiver sends 18 bytes every ~14 ms with no header or checksum. The
 * gateway only segments the UART stream, so the master owns the bit layout
 * and the range check (copied from firmware Device/DR16/decode_dr16.c).
 *
 *   bytes 0..5    ch0..ch3, 11 bits each; s2 in bits 44..45, s1 in 46..47
 *   bytes 6..11   mouse x, y, z (int16 little-endian)
 *   bytes 12..13  mouse left, right
 *   bytes 14..15  keyboard bitmap
 *   bytes 16..17  reserved / wheel
 */

#ifndef HEAVY_ROBOT_SENSORS_DR16_H_
#define HEAVY_ROBOT_SENSORS_DR16_H_

#include <array>
#include <cstddef>
#include <cstdint>

namespace hr::sensors {

constexpr std::size_t kDr16FrameBytes = 18U;
constexpr std::uint16_t kDr16ChannelMin = 364U;
constexpr std::uint16_t kDr16ChannelCenter = 1024U;
constexpr std::uint16_t kDr16ChannelMax = 1684U;

/* dr16_msg.sw[] values; 0 means "not decoded". */
constexpr std::uint8_t kDr16SwUp = 1U;
constexpr std::uint8_t kDr16SwDown = 2U;
constexpr std::uint8_t kDr16SwMid = 3U;

struct Dr16Frame {
	std::array<std::uint16_t, 4U> channel{}; /* 364..1684, centre 1024 */
	std::uint8_t s1 = 0U; /* right switch, kDr16Sw* */
	std::uint8_t s2 = 0U; /* left switch, kDr16Sw* */
	std::int16_t mouse_x = 0;
	std::int16_t mouse_y = 0;
	std::int16_t mouse_z = 0;
	bool mouse_left = false;
	bool mouse_right = false;
	std::uint16_t keys = 0U;
	std::uint16_t wheel = 0U;
};

/*
 * Decodes one complete 18-byte frame. Returns false when the length is wrong,
 * a channel is outside 364..1684, or a switch is not 1, 2 or 3.
 */
bool DecodeDr16(const std::uint8_t* data, std::size_t length,
		Dr16Frame& frame);

} // namespace hr::sensors

#endif // HEAVY_ROBOT_SENSORS_DR16_H_
