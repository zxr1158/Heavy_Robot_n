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
 *   vision_to_robot : written by the vision process for every new correction
 *
 * A seqlock sequence counter is even while the payload is stable and odd while
 * a writer is copying. Readers never take a lock; on a torn copy they retry a
 * bounded number of times and return no sample for that cycle. Timestamps use
 * Linux CLOCK_MONOTONIC nanoseconds on the shared host.
 *
 * Angles are radians. VisionCommand carries relative yaw/pitch increments
 * applied to the current measured angle (current + delta) on each new sequence
 * rather than accumulating onto previous targets; the velocity and acceleration
 * fields are ignored by the robot for now. Yaw uses the active gimbal mode
 * feedback (motor multi-turn angle in Encoder mode, or IMU yaw in Cascade
 * mode). Pitch is applied to the current mechanism angle (pitch encoder minus
 * PitchConfig::offset_rad) and clamped to [min_rad, max_rad] by the robot. mode
 * selects the vision takeover: 0 releases the gimbal and trigger, 1 controls
 * the gimbal without feeding, 2 controls the gimbal and enables the feed wheel.
 * The IMU quaternion is body-to-world (w, x, y, z).
 */
namespace ipc::protocol {
inline constexpr char shm_name[] = "/heavy_robot_vision";
inline constexpr std::uint32_t version = 0x48520003; /* "HR", layout 3 */

/*
 * Robot -> vision, published once per control cycle. Layout is fixed by the
 * vision process. bullet_speed, bullet_count and enemy_color are kept as
 * reserved placeholders (published as 0 / unknown) because the robot has no
 * data source for them yet.
 */
struct RobotToVision {
	float q[4] = {1.0F, 0.0F, 0.0F, 0.0F}; /* body-to-world quaternion, wxyz */
	float yaw_vel = 0.0F;                   /* rad/s */
	float pitch_vel = 0.0F;                 /* rad/s */
	float bullet_speed = 0.0F;              /* reserved: last actual speed, m/s */
	std::uint16_t bullet_count = 0U;        /* reserved: allowed 17 mm shots */
	std::uint8_t enemy_color = 0U;          /* reserved: 0 unknown, 1 red, 2 blue */
	std::uint8_t reserved = 0U;             /* pad, write zero */
};

/* Vision -> robot, relative gimbal increments (applied to current angle) per published sequence. */
struct VisionCommand {
	std::uint8_t mode = 0U;     /* 0: release, 1: gimbal, 2: gimbal + feed */
	std::uint8_t reserved[3] = {0U, 0U, 0U};
	float yaw = 0.0F;           /* relative yaw increment (rad) */
	float yaw_vel = 0.0F;       /* ignored for now (rad/s) */
	float yaw_acc = 0.0F;       /* ignored for now (rad/s^2) */
	float pitch = 0.0F;         /* relative pitch increment (rad) */
	float pitch_vel = 0.0F;     /* ignored for now (rad/s) */
	float pitch_acc = 0.0F;     /* ignored for now (rad/s^2) */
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

static_assert(offsetof(RobotToVision, q) == 0 &&
              offsetof(RobotToVision, yaw_vel) == 16 &&
              offsetof(RobotToVision, pitch_vel) == 20 &&
              offsetof(RobotToVision, bullet_speed) == 24 &&
              offsetof(RobotToVision, bullet_count) == 28 &&
              offsetof(RobotToVision, enemy_color) == 30 &&
              offsetof(RobotToVision, reserved) == 31 &&
              sizeof(RobotToVision) == 32);
static_assert(offsetof(VisionCommand, mode) == 0 &&
              offsetof(VisionCommand, yaw) == 4 &&
              offsetof(VisionCommand, yaw_vel) == 8 &&
              offsetof(VisionCommand, yaw_acc) == 12 &&
              offsetof(VisionCommand, pitch) == 16 &&
              offsetof(VisionCommand, pitch_vel) == 20 &&
              offsetof(VisionCommand, pitch_acc) == 24 &&
              sizeof(VisionCommand) == 28);
static_assert(offsetof(RobotSlot, data) == 8 && sizeof(RobotSlot) == 40);
static_assert(offsetof(CommandSlot, data) == 8 && sizeof(CommandSlot) == 40);
static_assert(offsetof(Region, version) == 0 &&
              offsetof(Region, reserved) == 4 &&
              offsetof(Region, robot_to_vision) == 8 &&
              offsetof(Region, vision_to_robot) == 48 &&
              sizeof(Region) == 88);
}  // namespace ipc::protocol
