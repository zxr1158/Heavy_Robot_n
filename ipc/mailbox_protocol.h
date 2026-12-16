#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>

/*
 * Shared-memory contract between Heavy_Robot (owner) and the vision process
 * (peer): Linux, same host, native byte order (x86-64 little endian), C++17.
 *
 * The same POSIX object name is opened independently by both processes. The
 * owner creates it; the peer opens it and fails with ENOENT until the owner
 * has run. Each direction lives in its own seqlock slot:
 *
 *   robot_to_vision : written by the robot every control cycle
 *   vision_to_robot : written by the vision process whenever a target changes
 *
 * A seqlock sequence counter is even while the payload is stable and odd while
 * a writer is copying. Readers never take a lock; on a torn copy they retry a
 * bounded number of times and return no sample for that cycle. Timestamps use
 * Linux CLOCK_MONOTONIC nanoseconds on the shared host.
 *
 * Angles are radians. The yaw target is in the frame of the active gimbal
 * mode: the yaw motor's multi-turn angle (JointState::pos_total_rad) in
 * Encoder mode, or IMU yaw (-pi..pi) in Cascade mode. The pitch target is the
 * mechanism angle (pitch encoder minus PitchConfig::offset_rad), clamped to
 * [min_rad, max_rad] by the robot. The IMU quaternion is body-to-world
 * (w, x, y, z).
 */
namespace ipc::protocol {
inline constexpr char shm_name[] = "/heavy_robot_vision";
inline constexpr std::uint32_t version = 0x48520001; /* "HR", layout 1 */

struct MotorState {
	float pos_rad = 0.0F;       /* single-turn angle, wrapped by the drive */
	float pos_total_rad = 0.0F; /* accumulated multi-turn angle */
	float vel_rad_s = 0.0F;
	float torque_nm = 0.0F;
	std::uint32_t valid = 0U;  /* 1 when fresh feedback has been decoded */
	std::uint32_t reserved = 0U;
};

struct Quaternion {
	float w = 1.0F;
	float x = 0.0F;
	float y = 0.0F;
	float z = 0.0F;
	std::uint32_t valid = 0U;
	std::uint32_t reserved = 0U;
};

/* Robot -> vision, published once per control cycle. */
struct RobotToVision {
	std::int64_t timestamp_ns = 0; /* CLOCK_MONOTONIC at publication */
	MotorState yaw{};
	MotorState pitch{};
	Quaternion imu_quat{};
};

/* Vision -> robot, published when the target changes. */
struct VisionCommand {
	std::int64_t timestamp_ns = 0; /* sender CLOCK_MONOTONIC, optional */
	float yaw_rad = 0.0F;
	float pitch_rad = 0.0F;
	std::uint32_t yaw_valid = 0U;
	std::uint32_t pitch_valid = 0U;
};

/*
 * Seqlock slot. seq == 0 means never written; otherwise it is even when stable
 * and odd while data is being replaced.
 */
template <typename T>
struct alignas(8) Slot {
	std::uint32_t seq;
	std::uint32_t reserved;
	T data;
};

using RobotSlot = Slot<RobotToVision>;
using CommandSlot = Slot<VisionCommand>;

struct Region {
	std::uint32_t version;
	std::uint32_t reserved; /* write zero, ignore on read */
	RobotSlot robot_to_vision;
	CommandSlot vision_to_robot;
};

static_assert(std::is_standard_layout_v<MotorState> &&
              std::is_trivially_copyable_v<MotorState>);
static_assert(std::is_standard_layout_v<Quaternion> &&
              std::is_trivially_copyable_v<Quaternion>);
static_assert(std::is_standard_layout_v<RobotToVision> &&
              std::is_trivially_copyable_v<RobotToVision>);
static_assert(std::is_standard_layout_v<VisionCommand> &&
              std::is_trivially_copyable_v<VisionCommand>);
static_assert(std::is_standard_layout_v<RobotSlot> &&
              std::is_trivially_copyable_v<RobotSlot>);
static_assert(std::is_standard_layout_v<CommandSlot> &&
              std::is_trivially_copyable_v<CommandSlot>);
static_assert(std::is_standard_layout_v<Region> &&
              std::is_trivially_copyable_v<Region>);

static_assert(offsetof(MotorState, valid) == 16 && sizeof(MotorState) == 24);
static_assert(offsetof(Quaternion, valid) == 16 && sizeof(Quaternion) == 24);
static_assert(offsetof(RobotToVision, timestamp_ns) == 0 &&
              offsetof(RobotToVision, yaw) == 8 &&
              offsetof(RobotToVision, pitch) == 32 &&
              offsetof(RobotToVision, imu_quat) == 56 &&
              sizeof(RobotToVision) == 80);
static_assert(offsetof(VisionCommand, timestamp_ns) == 0 &&
              offsetof(VisionCommand, yaw_rad) == 8 &&
              offsetof(VisionCommand, pitch_rad) == 12 &&
              offsetof(VisionCommand, yaw_valid) == 16 &&
              offsetof(VisionCommand, pitch_valid) == 20 &&
              sizeof(VisionCommand) == 24);
static_assert(offsetof(RobotSlot, data) == 8 && sizeof(RobotSlot) == 88);
static_assert(offsetof(CommandSlot, data) == 8 && sizeof(CommandSlot) == 32);
static_assert(offsetof(Region, version) == 0 &&
              offsetof(Region, reserved) == 4 &&
              offsetof(Region, robot_to_vision) == 8 &&
              offsetof(Region, vision_to_robot) == 96 &&
              sizeof(Region) == 128);
}  // namespace ipc::protocol
