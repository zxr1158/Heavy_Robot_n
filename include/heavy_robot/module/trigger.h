#ifndef HEAVY_ROBOT_MODULE_TRIGGER_H_
#define HEAVY_ROBOT_MODULE_TRIGGER_H_

#include <cstdint>

#include "heavy_robot/model/robot_state.h"

namespace hr {

struct TriggerConfig {
	/* 填满检测阶段的推力，N*m。 */
	float fill_torque_nm = 1.00F;
	/* 填满判定：速度低于该阈值（电机侧 rad/s）视为接近静止。 */
	float fill_speed_rad_s = 0.05F;
	/* 速度持续接近静止达到该时间（s）即判定填满，立刻发射。 */
	float fill_detect_s = 0.2F;
	/* 高扭矩阶段的力矩，N*m（填满检测通过后输出 feed_duration_s）。 */
	float torque_nm = 9.0F;
	/* 低扭矩保持阶段的力矩，N*m（随后输出 hold_duration_s）。 */
	float hold_torque_nm = 0.60F;
	/* Feed 按单调时钟计时（秒），超速切断输出期间不暂停。 */
	float feed_duration_s = 0.01;
	/* 一个周期内低扭矩持续时间，s。 */
	float hold_duration_s = 1.0F;
	/* 发弹间隔：保持结束后继续输出 hold_torque_nm 该时间（s），再开始下一轮填满检测。 */
	float feed_interval_s = 2.0F;
	/*
	 * Motor-side speed above which the torque is cut. The drive reports
	 * vel_rad_s at the motor shaft, so cap it in those units, from the speed
	 * the mechanism should run at (not the gearbox output speed).
	 * 用于高扭矩发射阶段（Feed）以外的所有阶段；超速即切断扭矩。
	 */
	float max_speed_rad_s = 7.0F;
	/*
	 * 高扭矩发射阶段（Feed）专用的超速阈值，电机侧 rad/s；
	 * 超速即切断扭矩。其余阶段使用 max_speed_rad_s。
	 */
	float feed_max_speed_rad_s = 15.0F;
};

class Trigger {
public:
	void Configure(const TriggerConfig& config);
	/* 清除周期计时；拨杆松开或控制重置后重新从填满检测开始。 */
	void Reset();

	/*
	 * `enabled` is the task-level feed decision, `motor` the feed motor's
	 * feedback, `dt_s` the control period, `now_ns` the monotonic cycle time.
	 * While enabled the module runs a
	 * repeating cycle:
	 *   1. 填满检测：输出 fill_torque_nm 推力，直到速度持续低于
	 *      fill_speed_rad_s 达到 fill_detect_s；
	 *   2. 发射：立刻输出 torque_nm，持续 feed_duration_s；
	 *   3. 保持：输出 hold_torque_nm，持续 hold_duration_s；
	 *   4. 发弹间隔：继续输出 hold_torque_nm，持续 feed_interval_s，随后回到 1。
	 * Writes the torque into `torque_nm` and returns true when the motor may
	 * be driven; false means the caller must command zero (not enabled, no
	 * fresh feedback, or over the speed cap).
	 */
	bool Update(bool enabled, const JointState& motor, float dt_s,
		    std::uint64_t now_ns, float& torque_nm);

	/*
	 * 视觉控制分支，mode 来自共享内存命令：
	 *   0：泄力，输出零扭矩并复位。
	 *   1/2：都视为开火指令，走与 Update 相同的启动分支：从填满检测开始，
	 *        填满后立刻发射，之后按同一周期循环发弹。
	 * 返回 false 表示调用方应输出零扭矩。
	 */
	bool UpdateVision(std::uint8_t mode, const JointState& motor,
			  float dt_s, std::uint64_t now_ns, float& torque_nm);

private:
	enum class Phase : std::uint8_t { FillDetect, Feed, Hold, Interval };
	enum class VisionPhase : std::uint8_t {
		Idle, FillDetect, Feed, Hold, Interval
	};

	void ResetVision();

	TriggerConfig config_{};
	Phase phase_ = Phase::FillDetect;
	float fill_time_s_ = 0.0F;
	float phase_time_s_ = 0.0F;
	std::uint64_t feed_start_ns_ = 0U;
	VisionPhase vision_phase_ = VisionPhase::Idle;
	float vision_fill_time_s_ = 0.0F;
	float vision_phase_time_s_ = 0.0F;
	std::uint64_t vision_feed_start_ns_ = 0U;
};

} // namespace hr

#endif // HEAVY_ROBOT_MODULE_TRIGGER_H_
