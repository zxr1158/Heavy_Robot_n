/* SPDX-License-Identifier: Apache-2.0 */

/*
 * Product identity and PDO mapping for one gateway board type. The transport
 * layer only needs this: how many bytes go each way and under which object
 * indices the slave publishes them. The byte meaning is in process_data.h,
 * gateway/ and sensors/.
 */

#ifndef HEAVY_ROBOT_PROFILE_H_
#define HEAVY_ROBOT_PROFILE_H_

#include <cstddef>
#include <cstdint>

#include "heavy_robot/ethercat/process_data.h"

namespace hr {

constexpr std::size_t kMaxSlaves = 8U;
/* Largest of the two sync-manager lengths; buffers hold either direction. */
constexpr std::size_t kMaxPdoBytes = wire::kRxPdoBytes > wire::kTxPdoBytes
					     ? wire::kRxPdoBytes
					     : wire::kTxPdoBytes;
/* The PDO mapping objects use 64-bit entries on both boards. */
constexpr std::size_t kPdoEntryBits = 64U;
constexpr std::size_t kMaxPdoEntries = kMaxPdoBytes / (kPdoEntryBits / 8U);

struct ProductProfile {
	const char* name;
	std::uint32_t vendor_id;
	std::uint32_t product_code;
	std::uint32_t rx_bytes; /* process image actually used */
	std::uint32_t tx_bytes;
	std::uint16_t rx_pdo_index;
	std::uint16_t tx_pdo_index;
	std::uint16_t rx_object_index;
	std::uint16_t tx_object_index;
	std::uint8_t rx_sync_index;
	std::uint8_t tx_sync_index;
};

/* Upper board: launcher pitch and friction wheels, REMOTE + IMU source. */
extern const ProductProfile kUpperProfile;
/* Lower board: 16 drive motors, no sensors of its own. */
extern const ProductProfile kLowerProfile;

} // namespace hr

#endif // HEAVY_ROBOT_PROFILE_H_
