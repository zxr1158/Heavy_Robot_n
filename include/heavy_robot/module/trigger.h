#ifndef HEAVY_ROBOT_MODULE_TRIGGER_H_
#define HEAVY_ROBOT_MODULE_TRIGGER_H_

#include <cstdint>

#include "heavy_robot/algorithm/pid.h"
#include "heavy_robot/model/robot_state.h"

namespace hr {

struct TriggerConfig {
	/* 填满检测阶段的推力，N*m。 */
	float fill_torque_nm = 2.0F;
	/* 填满判定：速度低于该阈值（电机侧 rad/s）视为接近静止。 */
	float fill_speed_rad_s = 0.1F;
	/* 速度持续接近静止达到该时间（s）即判定填满，立刻发射。 */
	float fill_detect_s = 0.4F;
	/* 发射位置闭环的力矩上限，N*m；闭环输出范围为 fire_min_torque_nm ~ torque_nm。 */
	float torque_nm = 10.0F;
	/* 发射位置闭环的负向力矩下限，N*m（默认允许 -1 N*m 轻微制动）。 */
	float fire_min_torque_nm = -5.0F;
	/* 低扭矩保持阶段的力矩，N*m（随后输出 hold_duration_s）。 */
	float hold_torque_nm = 1.5F;
	/* 发射：填满后位置闭环相对填满位置转过的角度（rad，电机侧）。 */
	float fire_angle_rad = 1.00F;
	/* 位置环角度误差到速度目标的增益（rad/s per rad）；速度目标限幅到 max_speed_rad_s。 */
	float fire_angle_kp = 12.0F;
	/* 位置环速度环 PID，输出 N*m，最终限幅到 fire_min_torque_nm ~ torque_nm。 */
	PidGains fire_rate_gains{5.0F, 1.0F, 0.0F};
	/* 发射位置到位容差（rad）。 */
	float fire_tolerance_rad = 0.10F;
	/* 发射位置闭环超时保护（s）；<=0 关闭。到位或超时后进入保持阶段。 */
	float fire_timeout_s = 1.0F;
	/* 一个周期内低扭矩持续时间，s。 */
	float hold_duration_s = 1.0F;
	/* 发弹间隔：保持结束后继续输出 hold_torque_nm 该时间（s），再开始下一轮填满检测。 */
	float feed_interval_s = 1.0F;
	/*
	 * Motor-side speed above which the torque is cut. The drive reports
	 * vel_rad_s at the motor shaft, so cap it in those units, from the speed
	 * the mechanism should run at (not the gearbox output speed).
	 * 仅作用于高扭矩发射阶段（Feed）以外的阶段；发射阶段不检查速度。
	 */
	float max_speed_rad_s = 3.0F;
};

class Trigger {
public:
	void Configure(const TriggerConfig& config);
	/* 清除周期计时；拨杆松开或控制重置后重新从填满检测开始。 */
	void Reset();

	/*
	 * `enabled` is the task-level feed decision, `motor` the feed motor's
	 * feedback, `dt_s` the control period. While enabled the module runs a
	 * repeating cycle:
	 *   1. 填满检测：输出 fill_torque_nm 推力，直到速度持续低于
	 *      fill_speed_rad_s 达到 fill_detect_s；
	 *   2. 发射：以填满时的位置为基准做位置闭环，转动 fire_angle_rad；
	 *      到位（fire_tolerance_rad）或超时（fire_timeout_s）后进入保持；
	 *   3. 保持：输出 hold_torque_nm，持续 hold_duration_s；
	 *   4. 发弹间隔：继续输出 hold_torque_nm，持续 feed_interval_s，随后回到 1。
	 * Writes the torque into `torque_nm` and returns true when the motor may
	 * be driven; false means the caller must command zero (not enabled, no
	 * fresh feedback, or over the speed cap outside the Feed phase).
	 */
	bool Update(bool enabled, const JointState& motor, float dt_s,
		    float& torque_nm);

	/*
	 * 视觉控制分支，mode 来自共享内存命令：
	 *   0：泄力，输出零扭矩并复位整个周期。
	 *   1：力矩保持；与 2 共用同一个等待周期（Hold → Interval →
	 *      FillDetect），周期结束时若为 1 则跳过发射，重新开始下一轮等待。
	 *   2：开火；与 1 共用等待周期，周期结束（填满检测通过）时若为 2 则
	 *      执行位置闭环发射（fire_angle_rad），完成后进入下一轮等待。
	 *      已开始的发射即使中途切回 1 也会完成。
	 * 返回 false 表示调用方应输出零扭矩。
	 */
	bool UpdateVision(std::uint8_t mode, const JointState& motor,
			  float dt_s, float& torque_nm);

private:
	enum class Phase : std::uint8_t { FillDetect, Feed, Hold, Interval };
	enum class VisionPhase : std::uint8_t {
		Idle, FillDetect, Feed, Hold, Interval
	};

	void ResetVision();
	/* Start/step the position loop; returns true when the fire move is done. */
	void BeginFire(const JointState& motor);
	bool StepFire(const JointState& motor, float dt_s, float& torque_nm);

	TriggerConfig config_{};
	Pid fire_rate_pid_{};
	float fire_target_rad_ = 0.0F;
	float fire_time_s_ = 0.0F;
	Phase phase_ = Phase::FillDetect;
	float fill_time_s_ = 0.0F;
	float phase_time_s_ = 0.0F;
	VisionPhase vision_phase_ = VisionPhase::Idle;
	float vision_fill_time_s_ = 0.0F;
	float vision_phase_time_s_ = 0.0F;
};

} // namespace hr

#endif // HEAVY_ROBOT_MODULE_TRIGGER_H_
