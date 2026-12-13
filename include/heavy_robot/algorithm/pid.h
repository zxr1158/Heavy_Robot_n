/* SPDX-License-Identifier: Apache-2.0 */

/*
 * Position-form PID, ported from the slave's Algorithm/PID/PID.c so the
 * master's wheel speed loops behave like the ones the firmware would run in
 * local mode. Deterministic, allocation free, safe on the realtime thread.
 *
 * The integral term is stored in output units and clamped, and a saturated
 * output rejects only the integral steps that would deepen the saturation, so
 * the loop can leave saturation as soon as the error reverses.
 */

#ifndef HEAVY_ROBOT_ALGORITHM_PID_H_
#define HEAVY_ROBOT_ALGORITHM_PID_H_

namespace hr {

struct PidGains {
	float kp = 0.0F;
	float ki = 0.0F;
	float kd = 0.0F;
};

class Pid {
public:
	/*
	 * output_limit clamps the result, integral_limit clamps the I term.
	 * A limit of 0 disables the corresponding clamp.
	 */
	void Configure(const PidGains& gains, float output_limit,
		       float integral_limit);
	void SetGains(const PidGains& gains);
	void Reset();

	/*
	 * One step. dt_s <= 0 returns the previous output and leaves the state
	 * untouched, as the firmware does when the millisecond clock stalls.
	 */
	float Step(float setpoint, float measurement, float dt_s);

	float Output() const;

private:
	PidGains gains_{};
	float output_limit_ = 0.0F;
	float integral_limit_ = 0.0F;
	float previous_error_ = 0.0F;
	float integral_ = 0.0F;
	float output_ = 0.0F;
	bool primed_ = false;
};

} // namespace hr

#endif // HEAVY_ROBOT_ALGORITHM_PID_H_
