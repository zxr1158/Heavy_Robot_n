

#ifndef HEAVY_ROBOT_MODULE_TRIGGER_H_
#define HEAVY_ROBOT_MODULE_TRIGGER_H_

#include "heavy_robot/model/robot_state.h"

namespace hr {

struct TriggerConfig {
	/* Torque the feed motor outputs while enabled; 0 leaves it inert. */
	float torque_nm = 5.0F;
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

	/*
	 * `enabled` is the task-level feed decision, `motor` the feed motor's
	 * feedback. Writes the torque into `torque_nm` and returns true when the
	 * motor may be driven; false means the caller must command zero (not
	 * enabled, no fresh feedback, or over the speed cap).
	 */
	bool Update(bool enabled, const JointState& motor, float& torque_nm) const;

private:
	TriggerConfig config_{};
};

} // namespace hr

#endif // HEAVY_ROBOT_MODULE_TRIGGER_H_
