/* SPDX-License-Identifier: Apache-2.0 */

// Yaw LQR uses head IMU in normal operation and motor feedback for pickup.

#ifndef HEAVY_ROBOT_MODULE_GIMBAL_H_
#define HEAVY_ROBOT_MODULE_GIMBAL_H_

#include <atomic>
#include <cstdint>

#include "heavy_robot/algorithm/lqr.h"
#include "heavy_robot/model/robot_state.h"
#include "heavy_robot/model/yaw_calibration.h"

namespace hr {

enum class GimbalMode {
	/* No torque. Mirrors the slave's GIMBAL_ENABLE 0. */
	Off,
	/*
	 * Torque straight from the yaw stick, no feedback at all. Not the
	 * firmware's behaviour: nothing holds the head against a push.
	 */
	OpenLoop,
	Encoder, // Multi-turn motor angle and motor speed
	Lqr,     // IMU heading and gyro yaw rate
	Cascade = Lqr, // Legacy name for the IMU feedback mode
};

struct GimbalConfig {
	GimbalMode mode = GimbalMode::Lqr; /* 模式 */
	float max_rate_rad_s = 6.0F;      /* 遥感满程速度 */
	float max_head_rate_rad_s = 8.0F; /* 角速度目标限制 */

	float torque_sign = 1.0F;         /* 方向*/
	// J, b, Q_angle, Q_rate, R. J estimated from yaw_01.csv (kg·m²).
	LqrConfig lqr{0.0725F, 0.0F, 576.0F, 1.6F, 1.0F};
	float max_torque_nm = 4.0F;
	/* 静摩擦前馈（基于 rate_target 的平滑 tanh 补偿，0 关闭）。 */
	float friction_torque_nm = 0.20F;
	float friction_rate_rad_s = 0.06F;
	float max_lead_rad = 0.5F;        /* 满误差 */
	/* 总力矩变化率上限，N·m/s */
	float max_torque_rate_nm_s = 100.0F; // 4 N·m to zero in 40 ms, pending hardware verification

	/*
	 * Vision corrections are honoured while refreshed at least this often.
	 * After the timeout the stick takes over again. 0 disables vision input.
	 */
	float vision_timeout_s = 1.0F;
	float pickup_encoder_rad = kPickupYawRad; // Slide mode, raw encoder angle
};

class Gimbal {
public:
	void Configure(const GimbalConfig& config);
	void Stop();
	bool HoldPickup(const JointState& motor, float dt_s, float& torque_nm);
	bool Update(const GimbalCommand& command, const JointState& motor,
		    const ImuState& imu, float dt_s, float& torque_nm);

	/*
	 * Relative yaw increment in radians, in the frame the active mode holds:
	 * Encoder mode uses the yaw motor's multi-turn angle (JointState::
	 * pos_total_rad), Lqr mode uses the IMU yaw (-pi..pi). Call it
	 * whenever a new vision sample arrives; the control loop applies it to
	 * the measured angle at that moment (current + delta) instead of
	 * accumulating previous targets. Stop refreshing to let the stick take
	 * over after vision_timeout_s. valid=false (or a non-finite value)
	 * clears the vision takeover.
	 */
	void SetVisionTarget(float yaw_target_rad, bool valid = true);

	/* Last control target and whether vision currently owns the yaw axis. */
	float TargetRad() const { return target_rad_; }
	bool VisionActive() const { return vision_active_; }
	float LastVisionTargetRad() const { return vision_last_target_rad_; }

private:
	bool VisionActive(float dt_s, bool& new_sample, float& target_rad);

	bool UpdateOpenLoop(const GimbalCommand& command, float dt_s,
			    float& torque_nm);
	bool UpdateEncoder(const GimbalCommand& command, const JointState& motor,
			   float dt_s, float& torque_nm);
	bool UpdateImu(const GimbalCommand& command, const ImuState& imu,
			   float dt_s, float& torque_nm);

	GimbalConfig config_{};
	AxisLqr lqr_{};
	float target_rad_ = 0.0F;
	float open_loop_torque_nm_ = 0.0F;
	bool running_ = false;
	bool holding_rear_ = false;
	float rear_goal_rad_ = 0;
	bool YawTorque(float error, float stick_rate, float measured_rate,
	                   float dt_s, float& torque_nm);

	/* Vision input, written by another thread, read by the control loop. */
	std::atomic<float> vision_target_rad_{0.0F};
	std::atomic<std::uint32_t> vision_seq_{0U};
	std::atomic<bool> vision_valid_{false};
	std::uint32_t vision_seq_seen_ = 0U;
	float vision_age_s_ = 0.0F;
	bool vision_active_ = false;
	bool vision_was_active_ = false;
	float vision_active_target_rad_ = 0.0F;
	float vision_last_target_rad_ = 0.0F;
};

} // namespace hr

#endif // HEAVY_ROBOT_MODULE_GIMBAL_H_
