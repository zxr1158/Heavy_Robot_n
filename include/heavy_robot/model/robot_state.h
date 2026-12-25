/* SPDX-License-Identifier: Apache-2.0 */

/*
 * Bus-independent data model. Everything above the wire layer speaks these
 * types: the task layer reads RobotState and writes TaskOutput, the modules
 * turn that into wheel targets or torque, and the wire adapter is the only
 * code that knows the byte layout.
 *
 * All containers have a compile-time bound, so the realtime thread can build
 * them on its stack without allocating.
 */

#ifndef HEAVY_ROBOT_MODEL_ROBOT_STATE_H_
#define HEAVY_ROBOT_MODEL_ROBOT_STATE_H_

#include <array>
#include <bitset>
#include <cstddef>
#include <cstdint>

#include "heavy_robot/process_data.h"

namespace hr {

/*
 * Joints are indexed by wire slot, so every slave can report as many motors as
 * its frame carries. Memory is per slave, not per robot.
 */
constexpr std::size_t kMaxJoints = wire::kMaxMotorSlots;
/* Sentinel for "this board has no slot for that role". */
constexpr std::size_t kNoSlot = kMaxJoints;

/*
 * What a motor slot is wired to. The role decides which task/module owns the
 * slot, and whether the wire word is a torque (MIT) or a current (C610/C620); the
 * position of a slot says nothing on its own.
 */
enum class MotorRole : std::uint8_t {
	Unused = 0,
	GimbalYaw,     /* gimbal yaw, MIT torque */
	ChassisWheel,  /* mecanum wheel, C620 current */
	Gantry,        /* Head pickup slide, ordered Y pair then X pair */
	LiftRear,      /* rear lift, MIT torque */
	LiftFront,     /* front lift, C620 current */
	Lock,          /* lock, MIT torque */
	Trigger,       /* trigger wheel, MIT torque */
	Pitch,         /* launcher pitch, MIT torque */
	FrictionWheel, /* friction wheel, C620 current */
};

constexpr bool IsGantryMotor(MotorRole role)
{
	return role == MotorRole::LiftFront || role == MotorRole::LiftRear;
}

/* true when the slot's command word is an armature current, not a torque. */
constexpr bool RoleUsesCurrent(MotorRole role)
{
	switch (role) {
	case MotorRole::ChassisWheel:
	case MotorRole::Gantry:
	case MotorRole::LiftFront:
	case MotorRole::FrictionWheel:
		return true;
	default:
		return false;
	}
}

/* Wheels in mecanum order: front-left, front-right, rear-left, rear-right. */
constexpr std::size_t kChassisWheelCount = 4U;
enum ChassisWheel : std::size_t {
	ChassisWheelFrontRight = 0U,
	ChassisWheelFrontLeft = 1U,
	ChassisWheelRearLeft = 2U,
	ChassisWheelRearRight = 3U,
};

/* One joint as decoded from the drive's CAN feedback. */
struct JointState {
	float pos_rad = 0.0F;      /* single-turn angle, wrapped by the drive */
	float pos_total_rad = 0.0F; /* accumulated multi-turn angle */
	float vel_rad_s = 0.0F;
	/* MIT torque in N*m; C610/C620 slots carry the torque current in A. */
	float torque_nm = 0.0F;
	std::uint32_t sample_count = 0U; /* accepted feedback frames */
	std::uint64_t feedback_time_ns = 0U; /* monotonic time of last decoded CAN frame */
	bool valid = false; /* fresh feedback within the timeout */
	std::uint8_t dm_header = 0U; /* status in high nibble, ID in low */
	std::uint16_t dm_torque_raw = 0U;
};

// Both pickup pose drives use DM ID 2 on their respective boards.
inline bool PickupDriveReady(const JointState& joint, std::uint64_t now_ns)
{
	return joint.valid && joint.dm_header == 0x12U && joint.feedback_time_ns <= now_ns &&
	       now_ns - joint.feedback_time_ns <= 10000000ULL;
}

/* Remote control as reported by the board that owns the receiver. */
struct RemoteState {
	float gimbal_yaw = 0.0F;
	/* DR16 left stick, vertical: launcher pitch target rate. */
	float left_y = 0.0F;
	float chassis_x = 0.0F;
	float chassis_y = 0.0F;
	float chassis_z = 0.0F;
	std::uint16_t wheel_raw = 0U;
	std::uint16_t left_y_raw = 0U; /* DR16 ch3, 0 when unavailable */
	/* DR16 left switch (sw[1], the firmware's spin/left switch): 1 up,
	 * 2 down, 3 middle, 0 unavailable. */
	std::uint32_t left_switch = 0U;
	/* DR16 right switch (sw[0], the firmware's stop switch). */
	std::uint32_t stop_switch = 0U;
	bool stairs_pressed = false;
	bool stop = false; /* stop switch in its engaged position */
	bool valid = false;
};

struct ImuState {
	float roll_rad = 0.0F;
	float pitch_rad = 0.0F;
	float yaw_rad = 0.0F;
	/*
	 * Bias-corrected yaw rate around the world vertical, rad/s. Taken from
	 * the gyro (projected through the current roll/pitch), not from
	 * differentiating yaw: the IMU updates slower than the control cycle and
	 * its gateway timestamp is only millisecond-quantised, so a yaw
	 * difference is mostly hold-and-jump noise.
	 */
	float yaw_rate_rad_s = 0.0F;
	float pitch_rate_rad_s = 0.0F;
	/* Body-to-world quaternion (w, x, y, z). */
	float quat_w = 1.0F;
	float quat_x = 0.0F;
	float quat_y = 0.0F;
	float quat_z = 0.0F;
	bool valid = false;
};

enum class GantryRequest {
	None, Zero, RaiseAll, RaiseFront, RaiseRear, LowerRear, LowerFront, LowerAll, Stop, Retreat, Release
};

struct GantrySupport {
	unsigned int mask = 0U;
	std::uint64_t received_ns = 0U; // CLOCK_MONOTONIC
};

enum class HeadControl { Waiting, Gimbal, Slide };

/* Everything the task layer may look at during one cycle. */
struct RobotState {
	std::array<JointState, kMaxJoints> joints{};
	std::size_t joint_count = 0U;
	RemoteState remote{};
	ImuState imu{};
	bool link_up = false;
	bool operational = false;
	bool robot_enabled = false; /* ECAT_TX_FLAG_ROBOT_ENABLED */
	float dt_s = 0.0F;
	std::uint64_t time_ns = 0U;
	HeadControl head_control = HeadControl::Gimbal;
	bool control_on = true; /* master automatic control selected */
};

/* Same fields as the slave's struct chassis_command: each axis is -1..1. */
struct ChassisCommand {
	float x = 0.0F; /* forward */
	float y = 0.0F; /* left */
	float z = 0.0F; /* counterclockwise */
};

/* Same fields as the slave's struct gimbal_command. */
struct GimbalCommand {
	float yaw = 0.0F;
	float slide_pitch = 0.0F;
};

/* Task layer output: what the robot should do this cycle. */
struct TaskOutput {
	ChassisCommand chassis{};
	GimbalCommand gimbal{};
	/* Feed wheel decision, from the DR16 left switch. */
	bool trigger = false;
	bool enable = false;
};

/* Chassis module output: motor-shaft speed targets, in rpm. */
struct WheelTarget {
	std::array<float, kChassisWheelCount> motor_rpm{};
	bool valid = false;
};

/*
 * Control layer output: one command word per wire slot, in slot order. The
 * unit of each word follows the slot's MotorRole, so a board can mix MIT and
 * C620 motors in any order.
 */
struct MotorOutput {
	std::array<float, kMaxJoints> command{};
	std::size_t command_count = 0U; /* slots the controller may drive */
	bool enable = false;
	bool block_manual = false; /* keep this board's output under automatic control */
	std::bitset<kMaxJoints> inhibited{}; /* send neutral commands, including for drives without feedback */
	std::bitset<kMaxJoints> dm_enable_request{}; /* explicit enable while centred in bench mode */
	/* 控制器内部经滤波后实际用于闭环的速度反馈，rad/s；仅部分角色填充。 */
	std::array<float, kMaxJoints> filtered_vel_rad_s{};
	std::bitset<kMaxJoints> filtered_vel_valid{};
};

/*
 * One manual console command word per slot. It is not part of the PDO any
 * more: the gateway takes CAN frames, so the wire layer translates this word
 * into the slot's protocol frame. The unit follows the slot's MotorRole.
 */
struct MotorCommand {
	float torque_nm = 0.0F;
};

} // namespace hr

#endif // HEAVY_ROBOT_MODEL_ROBOT_STATE_H_
