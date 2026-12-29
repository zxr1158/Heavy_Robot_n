/* SPDX-License-Identifier: Apache-2.0 */

/*
 * Gimbal module, ported from the slave's APP/gimbal_module.c: a yaw stick
 * rate integrates a heading target, an angle loop turns the heading error
 * into a head-rate target, and a rate loop turns that into motor torque.
 *
 * The head currently has no IMU, so the IMU cascade cannot run. Encoder runs
 * the same cascade on the DM's own multi-turn encoder, which the PDO already
 * carries (pos_total_rad is the accumulated angle, not a wrapped one). Cascade
 * is the firmware's version on the head IMU; OpenLoop is a torque check only.
 */

#ifndef HEAVY_ROBOT_MODULE_GIMBAL_H_
#define HEAVY_ROBOT_MODULE_GIMBAL_H_

#include <atomic>
#include <cstdint>

#include "heavy_robot/algorithm/pid.h"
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
	/*
	 * The firmware cascade run on the motor's own encoder instead of the
	 * head IMU. Same loops, same gains, same clamping.
	 */
	Encoder,
	/* The firmware cascade on the head IMU. */
	Cascade,
};

struct GimbalConfig {
	GimbalMode mode = GimbalMode::Cascade; /* 模式 */
	float max_rate_rad_s = 6.0F;      /* 遥感满程速度 */
	float max_head_rate_rad_s = 8.0F; /* 角速度目标限制 */

	float torque_sign = 1.0F;         /* 方向*/
	float angle_kp = 12.0F;           /* 角度增益 */
	PidGains rate_gains{2.0F, 1.0F, 0.0F}; /*速度环PID增益*/
	
	float max_torque_nm = 4.0F; /*最大扭矩 */
	float rate_integral_nm = 1.5F;/*速度环积分限幅 */
	/* 静摩擦前馈（基于 rate_target 的平滑 tanh 补偿，0 关闭）。 */
	float friction_torque_nm = 0.20F;
	float friction_rate_rad_s = 0.06F;
	float max_lead_rad = 0.5F;        /* 满误差 */
	/* 开环力矩最大增速 */
	float max_torque_rate_nm_s = 30.0F;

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
	 * pos_total_rad), Cascade mode uses the IMU yaw (-pi..pi). Call it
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
	float FrictionFeedforward(float rate_target) const;
	bool VisionActive(float dt_s, bool& new_sample, float& target_rad);

	bool UpdateOpenLoop(const GimbalCommand& command, float dt_s,
			    float& torque_nm);
	bool UpdateEncoder(const GimbalCommand& command, const JointState& motor,
			   float dt_s, float& torque_nm);
	bool UpdateCascade(const GimbalCommand& command, const ImuState& imu,
			   float dt_s, float& torque_nm);

	GimbalConfig config_{};
	Pid rate_pid_{};
	float target_rad_ = 0.0F;
	float open_loop_torque_nm_ = 0.0F;
	bool running_ = false;
	bool holding_rear_ = false;
	float rear_goal_rad_ = 0;
	bool EncoderTorque(float error, float stick_rate, const JointState& motor,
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
