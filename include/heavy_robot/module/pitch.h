/* SPDX-License-Identifier: Apache-2.0 */

#ifndef HEAVY_ROBOT_MODULE_PITCH_H_
#define HEAVY_ROBOT_MODULE_PITCH_H_

#include <atomic>
#include <cstdint>

#include "heavy_robot/algorithm/lqr.h"
#include "heavy_robot/model/robot_state.h"

namespace hr {

/* Targets and travel limits use the mechanism angle (encoder - offset_rad). */
struct PitchConfig {
	static constexpr float kTorqueLimitNm = 5.0F;
	/* 摇杆满量程时的目标角速度 */
	float stick_rate_rad_s = 1.5F;
	float stick_accel_rad_s2 = 6.0F; // Manual reference ramp and stopping distance
	/* 摇杆方向 */
	float stick_sign = 1.0F;
	/* 力矩方向 */
	float torque_sign = 1.0F;
	/*
	 * 角度偏置。位置解码修正为 ±p_max 后重新换算：
	 * 水平位读数 -0.17 rad，原始读数行程 -0.65 .. +0.12 rad，
	 * 即机械行程 -0.48 .. +0.29 rad（约 44°）。
	 */
  float offset_rad = -0.17F;
  float min_rad = -0.40F;   /* 实测 -0.48，留 0.03 rad 余量 */
  float max_rad = 0.26F;    /* 实测 +0.29，留 0.03 rad 余量 */

	// J, b, Q_angle, Q_rate, R. Gravity is compensated separately.
	// Provisional mid-travel J from pitch_01.csv and pitch_02.csv (0.03970 and 0.05385 kg·m²).
	LqrConfig lqr{0.047F, 0.0F, 22500.0F, 91.0F, 1.0F};
	float max_rate_rad_s = 6.0F;
	float max_torque_nm = kTorqueLimitNm;
	float max_torque_rate_nm_s = 100.0F; // Includes gravity and friction
	/* 静摩擦前馈（基于 rate_target 的平滑 tanh 补偿，0 关闭）。 */
	float friction_torque_nm = 0.22F;
	float friction_rate_rad_s = 0.10F;

	/*
	 * Gravity feedforward: signed torque needed to hold the arm at
	 * gravity_level_rad. The torque follows cos(mech - level), so the
	 * peak is at the horizontal and it falls to zero when the arm is vertical.
	 * 0 disables the feedforward.
	 */
	float gravity_torque_nm = 1.96F; // Effective estimate includes possible torque bias.
	float gravity_level_rad = 0.0F;

	/*
	 * Vision corrections are honoured while refreshed at least this often.
	 * After the timeout the stick takes over again. 0 disables vision input.
	 */
	float vision_timeout_s = 1.0F;
	float pickup_encoder_rad = -0.280F; // Slide mode, raw encoder angle
};

class Pitch {
public:
	void Configure(const PitchConfig& config);
	void Stop();
	bool HoldPickup(const JointState& motor, float dt_s, float& torque_nm);
	bool Armed() const { return armed_; }

	/*
	 * Relative pitch increment in the mechanism frame (encoder minus
	 * offset_rad); the control loop adds it to the measured angle on each new
	 * sample and clamps the result to [min_rad, max_rad]. May be called from
	 * another thread. valid=false (or a non-finite value) clears the vision
	 * takeover.
	 */
	void SetVisionTarget(float pitch_target_rad, bool valid = true);

	/* Last target and whether vision currently owns the pitch axis. */
	float TargetRad() const { return target_rad_; }
	bool VisionActive() const { return vision_active_; }
	float LastVisionTargetRad() const { return vision_last_target_rad_; }

	/* Returns false with zero torque until armed or on invalid feedback. */
	bool Update(float stick, const JointState& motor, float dt_s,
		    float& torque_nm);

private:
	bool holding_pickup_ = false;
	bool PositionTorque(float mech_rad, float stick_rate, const JointState& motor,
	                    float dt_s, float& torque_nm);
	float ClampAngle(float mech_rad) const;
	bool VisionActive(float dt_s, bool& new_sample, float& target_rad);

	PitchConfig config_{};
	AxisLqr lqr_{};
	float target_rad_ = 0.0F;
	float manual_rate_ = 0.0F;
	bool armed_ = false;

	/* Vision input, written by another thread, read by the control loop. */
	std::atomic<float> vision_target_rad_{0.0F};
	std::atomic<std::uint32_t> vision_seq_{0U};
	std::atomic<bool> vision_valid_{false};
	std::uint32_t vision_seq_seen_ = 0U;
	float vision_age_s_ = 0.0F;
	bool vision_active_ = false;
	bool vision_was_active_ = false;
	float vision_last_target_rad_ = 0.0F;
};

} // namespace hr

#endif // HEAVY_ROBOT_MODULE_PITCH_H_
