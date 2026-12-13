/* SPDX-License-Identifier: Apache-2.0 */

/*
 * Mecanum kinematics, ported from the slave's
 * Algorithm/Chassis/chassis_mecanum.c so the master and the firmware agree
 * on wheel directions. Pure functions: no state, no I/O, no allocation.
 */

#ifndef HEAVY_ROBOT_ALGORITHM_MECANUM_H_
#define HEAVY_ROBOT_ALGORITHM_MECANUM_H_

#include <array>

#include "heavy_robot/model/robot_state.h"

namespace hr {

struct MecanumGeometry {
	float wheel_radius_m = 0.025F;
	float half_length_m = 0.2F;
	float half_width_m = 0.2F;
	/* Output-shaft speed the inverse clamps to; 0 disables the clamp. */
	float max_wheel_rad_s = 0.0F;
};

/* Converts motor-shaft rpm to output-shaft rad/s and back. */
float RpmPerRadPerSecond();

/* Wraps an angle into [-pi, pi). */
float WrapRad(float angle_rad);

/*
 * Body velocity (vx, vy m/s; wz rad/s) to wheel angular speed at the output
 * shaft. Returns true when the request fits, false when it had to be scaled
 * down; the caller can then report saturation.
 */
bool MecanumInverse(const MecanumGeometry& geometry, float vx, float vy,
		    float wz,
		    std::array<float, kChassisWheelCount>& wheel_rad_s);

/* Wheel angular speed at the output shaft back to body velocity. */
void MecanumForward(const MecanumGeometry& geometry,
		    const std::array<float, kChassisWheelCount>& wheel_rad_s,
		    float& vx, float& vy, float& wz);

} // namespace hr

#endif // HEAVY_ROBOT_ALGORITHM_MECANUM_H_
