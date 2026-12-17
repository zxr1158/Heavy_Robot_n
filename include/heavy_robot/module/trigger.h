#ifndef HEAVY_ROBOT_MODULE_TRIGGER_H_
#define HEAVY_ROBOT_MODULE_TRIGGER_H_

#include <cstdint>

#include "heavy_robot/model/robot_state.h"

namespace hr {

struct TriggerConfig {
	/* 填满检测阶段的推力，N*m。 */
	float fill_torque_nm = 1.5F;
	/* 填满判定：速度低于该阈值（电机侧 rad/s）视为接近静止。 */
	float fill_speed_rad_s = 0.1F;
	/* 速度持续接近静止达到该时间（s）即判定填满，立刻发射。 */
	float fill_detect_s = 0.1F;
	/* 高扭矩阶段的力矩，N*m（填满检测通过后输出 feed_duration_s）。 */
	float torque_nm = 6.0F;
	/* 低扭矩保持阶段的力矩，N*m（随后输出 hold_duration_s）。 */
	float hold_torque_nm = 1.5F;
	/* 一个周期内高扭矩持续时间，s。 */
	float feed_duration_s = 0.05F;
	/* 一个周期内低扭矩持续时间，s。 */
	float hold_duration_s = 1.0F;
	/* 发弹间隔：保持结束后继续输出 hold_torque_nm 该时间（s），再开始下一轮填满检测。 */
	float feed_interval_s = 1.0F;
	/*
	 * Motor-side speed above which the torque is cut. The drive reports
	 * vel_rad_s at the motor shaft, so cap it in those units, from the speed
	 * the mechanism should run at (not the gearbox output speed).
	 */
	float max_speed_rad_s = 5.0F;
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
	 *   2. 发射：立刻输出 torque_nm，持续 feed_duration_s；
	 *   3. 保持：输出 hold_torque_nm，持续 hold_duration_s；
	 *   4. 发弹间隔：继续输出 hold_torque_nm，持续 feed_interval_s，随后回到 1。
	 * Writes the torque into `torque_nm` and returns true when the motor may
	 * be driven; false means the caller must command zero (not enabled, no
	 * fresh feedback, or over the speed cap).
	 */
	bool Update(bool enabled, const JointState& motor, float dt_s,
		    float& torque_nm);

private:
	enum class Phase : std::uint8_t { FillDetect, Feed, Hold, Interval };

	TriggerConfig config_{};
	Phase phase_ = Phase::FillDetect;
	float fill_time_s_ = 0.0F;
	float phase_time_s_ = 0.0F;
};

} // namespace hr

#endif // HEAVY_ROBOT_MODULE_TRIGGER_H_
