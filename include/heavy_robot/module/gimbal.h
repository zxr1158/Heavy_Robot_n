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

#include "heavy_robot/algorithm/pid.h"
#include "heavy_robot/model/robot_state.h"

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
	GimbalMode mode = GimbalMode::Encoder;
	float max_rate_rad_s = 6.0F;      /* 遥感满程速度 */
	float max_head_rate_rad_s = 8.0F; /* 角速度目标限制 */

	float torque_sign = 1.0F;         /* 方向*/
	float angle_kp = 5.0F;            /* 角度增益 */
	PidGains rate_gains{1.0F, 0.05F, 0.0F}; /*速度环PID增益*/
	
	float max_torque_nm = 3.0F; /*最大扭矩 */
	float rate_integral_nm = 0.2F;/*速度环积分限幅 */
	float max_lead_rad = 0.5F;        /* 满误差 */
	/* 开环力矩最大增速 */
	float max_torque_rate_nm_s = 30.0F;
};

class Gimbal {
public:
	void Configure(const GimbalConfig& config);
	void Stop();
	bool Update(const GimbalCommand& command, const JointState& motor,
		    const ImuState& imu, float dt_s, float& torque_nm);

private:
	bool UpdateOpenLoop(const GimbalCommand& command, float dt_s,
			    float& torque_nm);
	bool UpdateEncoder(const GimbalCommand& command, const JointState& motor,
			   float dt_s, float& torque_nm);
	bool UpdateCascade(const GimbalCommand& command, const ImuState& imu,
			   float dt_s, float& torque_nm);

	GimbalConfig config_{};
	Pid rate_pid_{};
	float target_rad_ = 0.0F;
	float previous_yaw_rad_ = 0.0F;
	float open_loop_torque_nm_ = 0.0F;
	bool running_ = false;
	bool have_yaw_ = false;
};

} // namespace hr

#endif // HEAVY_ROBOT_MODULE_GIMBAL_H_
