/* SPDX-License-Identifier: Apache-2.0 */

/*
 * Raw process-image contract with the dust-adapter gateway firmware
 * (dust-adapter/apps/ethercat_slave/src/gateway/gateway_protocol.h).
 *
 * The gateway forwards CAN frames verbatim; it does not know which motor
 * protocol is on the bus. Everything below is byte-level layout only. The
 * meaning of a frame (DM MIT, CubeMars MIT, C620, DR16, IMU) lives in
 * gateway/ and sensors/.
 *
 * Both directions are 64-bit PDO entries in the slave, so every block starts
 * on an 8-byte boundary. All integer fields are little-endian; embedded CAN
 * payloads and sensor samples keep their wire/device byte order.
 */

#ifndef HEAVY_ROBOT_PROCESS_DATA_H_
#define HEAVY_ROBOT_PROCESS_DATA_H_

#include <cstddef>
#include <cstdint>

namespace hr::wire {

/* PDO lengths, one per direction. */
constexpr std::size_t kRxPdoBytes = 272U;
constexpr std::size_t kTxPdoBytes = 384U;

/* 4 CAN buses x 4 frame slots per batch. */
constexpr std::size_t kCanChannels = 4U;
constexpr std::size_t kCanSlots = 4U;
constexpr std::size_t kCanFrameBytes = 16U;

/* Lower board exposes 16 wired motor slots; slots 16 and 17 are reserved. */
constexpr std::size_t kMaxMotorSlots = 18U;

/* Firmware drops queued commands older than this. */
constexpr unsigned int kCanCommandTimeoutMs = 20U;

/* A Tx snapshot older than this is treated as stalled by the master. */
constexpr unsigned int kSnapshotTimeoutMs = 100U;
/* Feedback older than this marks the joint invalid. */
constexpr unsigned int kFeedbackTimeoutMs = 100U;
/* REMOTE and IMU staleness at the master, in addition to the gateway's flags. */
constexpr unsigned int kRemoteTimeoutMs = 100U;
constexpr unsigned int kImuTimeoutMs = 50U;

constexpr std::size_t kRemoteFrameBytes = 18U;
constexpr std::size_t kImuSampleBytes = 14U;

/* Frame flags in CanRecord::flags. */
inline constexpr std::uint8_t kCanFrameIde = 1U << 0U;
inline constexpr std::uint8_t kCanFrameRtr = 1U << 1U;

/* One CAN frame slot, as the gateway lays it out. */
struct alignas(4) CanRecord {
	std::uint32_t id;   /* standard 11-bit or extended 29-bit */
	std::uint8_t dlc;   /* 0..8 */
	std::uint8_t flags; /* kCanFrameIde | kCanFrameRtr */
	std::uint8_t reserved[2];
	std::uint8_t data[8];
};

/* Master -> gateway. */
struct alignas(8) Rx {
	std::uint32_t seq;          /* 0: new batch sequence, must advance */
	std::uint32_t ack_seq;      /* 4: last Tx snapshot read */
	std::uint8_t can_count[4];  /* 8: frames in each channel, 0..4 */
	std::uint8_t ack_valid;     /* 12: 0 or 1 */
	std::uint8_t uart2[3];      /* 13..15: upper board UART2, zero when idle */
	CanRecord can[4][4];        /* 16: [channel][slot] */
};

/* Sensor sample block inside Tx: sequence, timestamp, validity, raw bytes. */
struct alignas(4) RemoteSample {
	std::uint32_t seq;          /* 0 */
	std::uint32_t timestamp_ms; /* 4: gateway uptime */
	std::uint8_t valid;         /* 8 */
	std::uint8_t length;        /* 9: 18 for a DR16 frame */
	std::uint8_t data[18];      /* 10 */
	std::uint8_t reserved[4];   /* 28 */
};

struct alignas(4) ImuSample {
	std::uint32_t seq;          /* 0 */
	std::uint32_t timestamp_ms; /* 4: gateway uptime */
	std::uint8_t valid;         /* 8 */
	std::uint8_t length;        /* 9: 14 for accel/gyro/temp */
	std::uint8_t data[14];      /* 10: accel XYZ, gyro XYZ, temp, BE int16 */
	std::uint8_t reserved[8];   /* 24 */
};

/* Gateway -> master. */
struct alignas(8) Tx {
	std::uint32_t seq;            /* 0: snapshot sequence */
	std::uint32_t time_ms;        /* 4: gateway uptime */
	std::uint32_t command_seq;    /* 8: latest accepted Rx sequence */
	std::uint8_t can_count[4];    /* 12: feedback frames in each channel */
	std::uint32_t rx_dropped[4];  /* 16: CAN receive drops per channel */
	std::uint32_t tx_dropped[4];  /* 32: CAN transmit drops per channel */
	std::uint8_t can_ready;       /* 48: bit 0..3 = CAN0..3 initialized */
	std::uint8_t command_valid;   /* 49: command_seq is meaningful */
	std::uint8_t reserved0[6];    /* 50 */
	CanRecord can[4][4];          /* 56: [channel][slot] */
	std::uint8_t reserved1[8];    /* 312 */
	RemoteSample remote;          /* 320 */
	ImuSample imu;                /* 352 */
};

static_assert(sizeof(CanRecord) == kCanFrameBytes,
	      "CAN frame slot layout changed");
static_assert(sizeof(Rx) == kRxPdoBytes, "Rx PDO layout changed");
static_assert(sizeof(Tx) == kTxPdoBytes, "Tx PDO layout changed");

static_assert(offsetof(Rx, ack_seq) == 4U, "Rx ack_seq offset changed");
static_assert(offsetof(Rx, can_count) == 8U, "Rx can_count offset changed");
static_assert(offsetof(Rx, ack_valid) == 12U, "Rx ack_valid offset changed");
static_assert(offsetof(Rx, uart2) == 13U, "Rx UART2 offset changed");
static_assert(offsetof(Rx, can) == 16U, "Rx CAN block offset changed");

static_assert(offsetof(Tx, command_seq) == 8U, "Tx command_seq offset changed");
static_assert(offsetof(Tx, can_count) == 12U, "Tx can_count offset changed");
static_assert(offsetof(Tx, rx_dropped) == 16U, "Tx rx_dropped offset changed");
static_assert(offsetof(Tx, tx_dropped) == 32U, "Tx tx_dropped offset changed");
static_assert(offsetof(Tx, can_ready) == 48U, "Tx can_ready offset changed");
static_assert(offsetof(Tx, command_valid) == 49U,
	      "Tx command_valid offset changed");
static_assert(offsetof(Tx, can) == 56U, "Tx CAN block offset changed");
static_assert(offsetof(Tx, remote) == 320U, "Tx remote offset changed");
static_assert(offsetof(Tx, imu) == 352U, "Tx imu offset changed");

} // namespace hr::wire

#endif // HEAVY_ROBOT_PROCESS_DATA_H_
