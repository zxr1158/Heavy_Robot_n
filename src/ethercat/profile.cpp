/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/ethercat/profile.h"

namespace hr {

/*
 * The gateway firmware keeps upper and lower to the same PDO contract: SM2/RxPDO
 * 0x1600 (object 0x7000) carries 272 bytes, SM3/TxPDO 0x1A00 (object 0x6000)
 * carries 384 bytes. Only the Product Code distinguishes the two boards, so
 * the topology can address each one by identity.
 */
const ProductProfile kUpperProfile{
	"HPM5E31-UPPER",
	0x00000000U, /* experimental identity, see HPM5E31_GATEWAY_PDO.md */
	0x44555031U, /* "DUP1" upper */
	static_cast<std::uint32_t>(wire::kRxPdoBytes),
	static_cast<std::uint32_t>(wire::kTxPdoBytes),
	0x1600U,
	0x1A00U,
	0x7000U,
	0x6000U, 
	2U,
	3U,
};

const ProductProfile kLowerProfile{
	"HPM5E31-LOWER",
	0x00000000U,
	0x444C5031U, /* "DLP1" lower */
	static_cast<std::uint32_t>(wire::kRxPdoBytes),
	static_cast<std::uint32_t>(wire::kTxPdoBytes),
	0x1600U,
	0x1A00U,
	0x7000U,
	0x6000U,
	2U,
	3U,
};

} // namespace hr
