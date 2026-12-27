/* SPDX-License-Identifier: Apache-2.0 */

/*
 * The drive board's chassis, gimbal yaw, feed wheel and gantry control.
 *
 *   RobotState -> RemoteTask            (task/)
 *              -> Chassis module        (module/)  -> wheel rpm targets
 *                 (rotates the head-frame sticks by the yaw joint's angle)
 *              -> wheel speed PID                  -> current, A
 *              -> Gimbal module         (module/)  -> torque, N*m
 *              -> Trigger module        (module/)  -> torque while the task
 *                                                     says feed, cut above
 *                                                     the motor speed limit
 *              -> MotorOutput (one word per wire slot)
 *   Gantry commands -> Gantry module -> lift slots in the same MotorOutput
 *
 * The chain is dispatched through the board's MotorRole table, so the motors
 * may sit wherever its frame wants: the gimbal yaw is whatever slot is
 * Role::GimbalYaw, and the wheel PIDs follow the Role::ChassisWheel slots in
 * order. Slots with no module yet stay zero.
 *
 * It owns no transport and no timing. The pieces are injected through
 * RobotControlConfig so the behaviour can change without touching the wire
 * layer, and each module can be swapped without touching the others.
 */

#ifndef HEAVY_ROBOT_CONTROL_ROBOT_CONTROL_H_
#define HEAVY_ROBOT_CONTROL_ROBOT_CONTROL_H_

#include <array>
#include <atomic>
#include <cstdint>
#include <optional>

#include "heavy_robot/algorithm/pid.h"
#include "heavy_robot/control/board_control.h"
#include "heavy_robot/module/chassis.h"
#include "heavy_robot/module/gantry.h"
#include "heavy_robot/module/gimbal.h"
#include "heavy_robot/module/heading_follow.h"
#include "heavy_robot/module/trigger.h"
#include "heavy_robot/module/head_slide.h"
#include "heavy_robot/module/head_latch.h"
#include "heavy_robot/task/remote_task.h"

namespace hr {

struct DescentConfig {
	float reverse_m_s = 0.05F;
	unsigned unload_reverse_ms = 500; // 前腿放下后，在保持期内慢退卸载
	float rear_threshold_nm = 0.50F; // CubeMars-0 正向力矩
	float front_threshold_a = 0.20F;
	unsigned confirm_samples = 5;
	unsigned search_timeout_ms = 15000;
};

struct RobotControlConfig {
	DescentConfig descent{};
	RemoteTaskConfig remote{};
	ChassisConfig chassis{};
	GimbalConfig gimbal{};
	TriggerConfig trigger{};
	/* Chassis follows the head: needs gimbal.mode == Cascade (IMU). */
	HeadingFollowConfig follow{};
	PidGains wheel_speed{0.01F, 0.02F, 0.0F};
	std::array<float, 2> stair_rear_current_a{3.0F, -3.0F}; // signed motor currents: C-2, C-3
	float stair_forward_m_s = 0.1F; // RaiseFront 保持阶段
	float stair_rear_limit_a = 5.0F;
	float wheel_current_limit_a = 20.0F;
	float wheel_integral_limit_a = 10.0F;
	GantryConfig gantry{};
	HeadSlideConfig slide{};
	LatchConfig latch{};
};

class RobotControl final : public BoardControl {
public:
	RobotControl(const RobotControlConfig& config = RobotControlConfig{},const MotorRole* roles = nullptr,std::size_t role_count = 0U);
	void Configure(const RobotControlConfig& config, const MotorRole* roles,std::size_t role_count);
	// Reset normal motion controllers while preserving any gantry load hold.
	void Reset() override;
	void Step(const RobotState& state, MotorOutput& out) override;

	bool Armed() const override { return task_.armed(); }
	const LatchStatus& GetLatchStatus() const { return latch_.Status(); }
	const HeadSlideStatus& GetSlideStatus() const { return slide_.Status(); }
	const GantryStatus& GetGantryStatus() const { return gantry_.Status(); }

	/* Drive-board diagnostics; not part of the shared BoardControl face. */
	const WheelTarget& Wheels() const { return wheels_; }
	/* Slot driven by chassis wheel `index`, or kNoSlot on this board. */
	std::size_t WheelSlot(std::size_t index) const
	{
		return index < wheel_count_ ? wheel_slots_[index] : kNoSlot;
	}
	float GimbalTorque() const { return gimbal_torque_; }
	bool TriggerTimedOut() const { return trigger_.TimedOut(); }
	bool TriggerFaulted() const { return trigger_.Faulted(); }
	bool TriggerActive() const { return trigger_active_; }
	float GimbalTargetRad() const { return gimbal_.TargetRad(); }
	/* Last fresh vision mode (0..2) applied this cycle, or -1 when stale. */
	std::int8_t VisionModeValue() const { return vision_mode_; }
	bool GimbalVisionActive() const { return gimbal_.VisionActive(); }
	float GimbalVisionTargetRad() const { return gimbal_.LastVisionTargetRad(); }

	/* Relative vision yaw increment; see Gimbal::SetVisionTarget. */
	void SetVisionYawTarget(float yaw_rad, bool valid = true);
	/*
	 * Vision mode from the shared-memory command: 0 cuts feed torque (泄力),
	 * both 1 and 2 command firing using the same startup branch as the remote
	 * Update (fill detection then immediate fire), and later shots repeat at
	 * the configured period while firing is active. Expires with the gimbal
	 * vision timeout, after which the remote handle takes over the feed wheel
	 * again. Safe to call from another thread.
	 */
	void SetVisionMode(std::uint8_t mode);

private:
	void ResetMotion();
	void DriveStairRear(const RobotState& state, MotorOutput& out);
	std::array<Pid, 2> stair_rear_pid_{};
	enum class Search { Off, Rear, Front, Unload, Blocked };
	struct LegSample {
		std::uint32_t last = 0;
		unsigned consecutive = 0;
	};
	struct EdgeSearch {
		Search stage = Search::Off;
		std::uint64_t start_ns = 0;
		std::array<LegSample, 2> legs{};
		bool reverse = false;
		bool skip_reverse = false;
	};
	GantrySlots lift_slots_{};
	EdgeSearch search_{};
	void BeginSearch(Search stage, const RobotState& state);
	GantryRequest SearchEdge(const RobotState& state);
	bool StepStairs(const RobotState& state, MotorOutput& out);
	/* Fresh vision mode 0..2, or -1 when vision has no fresh command. */
	std::int8_t VisionMode(float dt_s);
	bool next_stair_up_ = true;
	bool stair_active_ = false;
	bool switch_released_ = false;
	bool wheels_coasting_ = false;
	std::optional<std::uint64_t> holding_since_ns_;
	RobotControlConfig config_{};
	RemoteTask task_{};
	Chassis chassis_{};
	Gimbal gimbal_{};
	Trigger trigger_{};
	Gantry gantry_{};
	HeadSlide slide_{};
	HeadLatch latch_{};
	HeadingFollow follow_{};
	std::array<Pid, kChassisWheelCount> wheel_pid_{};
	TaskOutput targets_{};
	WheelTarget wheels_{};
	/* Slot roles and the slots they resolved to. */
	std::array<MotorRole, wire::kMaxMotorSlots> roles_{};
	std::size_t role_count_ = 0U;
	std::array<std::size_t, kChassisWheelCount> wheel_slots_{};
	std::size_t wheel_count_ = 0U;
	std::size_t gimbal_slot_ = kNoSlot;
	std::size_t trigger_slot_ = kNoSlot;
	float gimbal_torque_ = 0.0F;
	bool trigger_active_ = false;
	/* Vision mode hand-off, written by another thread, read in Step. */
	std::atomic<std::uint8_t> requested_vision_mode_{0U};
	std::atomic<std::uint32_t> vision_mode_seq_{0U};
	std::uint32_t vision_mode_seq_seen_ = 0U;
	float vision_mode_age_s_ = 0.0F;
	std::uint8_t vision_mode_active_ = 0U;
	bool vision_mode_fresh_ = false;
	std::int8_t vision_mode_ = -1;
};

} // namespace hr

#endif // HEAVY_ROBOT_CONTROL_ROBOT_CONTROL_H_
