

#ifndef HEAVY_ROBOT_MODULE_TRIGGER_H_
#define HEAVY_ROBOT_MODULE_TRIGGER_H_

#include <cstdint>

#include "heavy_robot/model/robot_state.h"

namespace hr {

struct TriggerConfig {
	/* 高扭矩阶段的力矩，N*m（每个周期先输出 feed_duration_s）。 */
	float torque_nm = 9.0F;
	/* 低扭矩保持阶段的力矩，N*m（随后输出 hold_duration_s）。 */
	float hold_torque_nm = 1.0F;
	/* 一个周期内高扭矩持续时间，s。 */
	float feed_duration_s = 0.1F;
	/* 一个周期内低扭矩持续时间，s。 */
	float hold_duration_s = 3.0F;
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
	/* 清除周期计时；拨杆松开或控制重置后重新从高扭矩阶段开始。 */
	void Reset();

	/*
	 * `enabled` is the task-level feed decision, `motor` the feed motor's
	 * feedback, `dt_s` the control period. While enabled the torque follows a
	 * repeating cycle: torque_nm for feed_duration_s, then hold_torque_nm for
	 * hold_duration_s. Writes the torque into `torque_nm` and returns true
	 * when the motor may be driven; false means the caller must command zero
	 * (not enabled, no fresh feedback, or over the speed cap).
	 */
	bool Update(bool enabled, const JointState& motor, float dt_s,
		    float& torque_nm);

private:
	TriggerConfig config_{};
	float elapsed_s_ = 0.0F;
};

} // namespace hr

#endif // HEAVY_ROBOT_MODULE_TRIGGER_H_
