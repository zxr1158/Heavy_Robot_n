/* SPDX-License-Identifier: Apache-2.0 */

/*
 * Quaternion error-state Kalman filter for attitude.
 *
 * Port of the firmware's Algorithm/Attitude/attitude_eskf.c. Nominal state is
 * the body-to-world quaternion plus a gyro bias; the error state is
 * [attitude error, bias error] with a 6x6 covariance. The gyro is integrated
 * in the prediction step and the accelerometer supplies the gravity
 * direction as measurement. Yaw has no magnetometer reference and drifts.
 *
 * Unlike the firmware version, the sample time is passed in explicitly, so
 * the filter does not depend on a kernel tick.
 */

#ifndef HEAVY_ROBOT_ESTIMATION_ATTITUDE_H_
#define HEAVY_ROBOT_ESTIMATION_ATTITUDE_H_

#include <cstdint>

namespace hr::estimation {

class AttitudeFilter {
public:
	AttitudeFilter() { Reset(); }

	/* Drops the attitude, the bias and the covariance. */
	void Reset();

	/*
	 * Freezes the filter's own bias state when the caller already removes
	 * the gyro bias (see sensors/imu.h). Call after Reset(), before the
	 * first Update(); matches attitude_eskf_use_external_bias() in the
	 * firmware.
	 */
	void UseExternalBias();

	/*
	 * accel in m/s^2, gyro in rad/s, now in monotonic nanoseconds.
	 * Returns false only while waiting for the first non-zero gravity
	 * sample (the filter is then still uninitialized).
	 */
	bool Update(float ax, float ay, float az, float gx, float gy,
		    float gz, std::uint64_t now_ns);

	bool initialized() const { return initialized_; }

	/* ZYX Euler angles in radians. */
	float Roll() const;
	float Pitch() const;
	float Yaw() const;

	/* Body-to-world quaternion, (w, x, y, z). */
	void Quaternion(float out[4]) const;

private:
	static constexpr int kStates = 6;

	static void QuatMulSmall(float q[4], float hx, float hy, float hz);
	void Predict(float wx, float wy, float wz, float dt);
	void Correct(const float meas[3], float r_measure);

	float q_[4]{1.0F, 0.0F, 0.0F, 0.0F};
	float bias_[3]{};
	double p_[kStates][kStates]{};
	float q_angle_ = 1e-8F;
	float q_bias_ = 5e-11F;
	float r_measure_ = 0.03F;
	std::uint64_t prev_ns_ = 0U;
	bool initialized_ = false;
	bool external_bias_ = false;
};

} // namespace hr::estimation

#endif // HEAVY_ROBOT_ESTIMATION_ATTITUDE_H_
