/* SPDX-License-Identifier: Apache-2.0 */

/*
 * Chassis heading follow (底盘跟随): turns the chassis so the yaw joint's angle
 * goes back to zero, keeping the chassis frame aligned with the head frame.
 *
 *   J      = head yaw in the chassis frame (0 = head points along chassis +x)
 *   wz_cmd = H_dot + kp * J
 *
 * H_dot is the head's absolute yaw rate (the gimbal stick's feed-forward), so
 * the chassis turns with the head instead of lagging behind it. With the head
 * held in the world frame, J_dot = H_dot - wz_cmd = -kp * J, a first-order
 * convergence: no derivative term is needed, and adding one would feed the
 * chassis' own yaw rate back positively.
 *
 * REQUIRES the gimbal to hold the head's absolute heading (GimbalMode::Cascade,
 * IMU). In Encoder mode the gimbal holds J itself: rotating the chassis does not
 * change J, the error never shrinks, and the chassis would spin forever.
 */

#ifndef HEAVY_ROBOT_MODULE_HEADING_FOLLOW_H_
#define HEAVY_ROBOT_MODULE_HEADING_FOLLOW_H_

#include "heavy_robot/model/robot_state.h"

namespace hr {

struct HeadingFollowConfig {
	/* Off keeps chassis_cmd.z at the task layer output. */
	bool enabled = false;
	/*
	 * rad/s per rad of joint offset. The chassis yaw loop also contains the
	 * wheel speed loop, the angular acceleration slew in Chassis and the
	 * control period delay; above ~2.5 rad/s the closed loop is underdamped
	 * and the chassis swings past the head before settling.
	 */
	float kp = 1.0F;
	/* Fraction of the head's yaw rate fed forward; 1 = exact. */
	float feedforward_gain = 0.5F;
	/* Offsets below this are noise: no correction, but feed-forward stays. */
	float deadband_rad = 0.02F;
	/* Output cap; keep it <= ChassisConfig::max_wz_rad_s. */
	float max_yaw_rate_rad_s = 1.0F;
};

class HeadingFollow {
public:
	void Configure(const HeadingFollowConfig& config);

	/*
	 * `heading_rad` is the yaw joint angle in the chassis frame (see
	 * Chassis::Heading), `feedforward_rad_s` the head's absolute yaw rate.
	 * `valid` is false when the joint or the IMU feedback is missing: the
	 * command is then zero, never a stale heading.
	 */
	float Update(float heading_rad, float feedforward_rad_s,
		     bool valid) const;

private:
	HeadingFollowConfig config_{};
};

} // namespace hr

#endif // HEAVY_ROBOT_MODULE_HEADING_FOLLOW_H_
