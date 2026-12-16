/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/estimation/attitude.h"

#include <algorithm>
#include <cmath>

namespace hr::estimation {

namespace {

constexpr float kGravity = 9.80665F;

/* Tuned for a 1 kHz update; only the ratios matter. */
constexpr float kP0Angle = 1e-2F;
constexpr float kP0Bias = 1e-3F;
constexpr float kPDiagMin = 1e-14F;

/* Accelerometer norm deadband and gate, in g. */
constexpr float kNormDeadbandG = 0.1F;
constexpr float kNormGateG = 0.3F;
constexpr float kNormRGain = 1000.0F;

constexpr float kDtFallbackS = 0.001F;
constexpr float kDtMaxS = 0.1F;

} // namespace

void AttitudeFilter::Reset()
{
	q_[0] = 1.0F;
	q_[1] = 0.0F;
	q_[2] = 0.0F;
	q_[3] = 0.0F;
	bias_[0] = 0.0F;
	bias_[1] = 0.0F;
	bias_[2] = 0.0F;
	for (int r = 0; r < kStates; ++r) {
		for (int c = 0; c < kStates; ++c) {
			p_[r][c] = 0.0;
		}
	}
	for (int i = 0; i < 3; ++i) {
		p_[i][i] = static_cast<double>(kP0Angle);
		p_[3 + i][3 + i] = static_cast<double>(kP0Bias);
	}
	prev_ns_ = 0U;
	initialized_ = false;
	external_bias_ = false;
}

void AttitudeFilter::UseExternalBias()
{
	external_bias_ = true;
	for (int i = 0; i < 3; ++i) {
		bias_[i] = 0.0F;
		for (int j = 0; j < kStates; ++j) {
			p_[3 + i][j] = 0.0;
			p_[j][3 + i] = 0.0;
		}
	}
}

/* q = q * (1, hx, hy, hz), then normalize. */
void AttitudeFilter::QuatMulSmall(float q[4], float hx, float hy, float hz)
{
	const float w = q[0];
	const float x = q[1];
	const float y = q[2];
	const float z = q[3];

	q[0] = w - x * hx - y * hy - z * hz;
	q[1] = x + w * hx + y * hz - z * hy;
	q[2] = y + w * hy + z * hx - x * hz;
	q[3] = z + w * hz + x * hy - y * hx;

	const float inv =
		1.0F / std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] +
				 q[3] * q[3]);
	for (int i = 0; i < 4; ++i) {q[i] *= inv;}
}

/* F = [I - [phi]x, -I*dt; 0, I], P = F*P*F' + Q. */
void AttitudeFilter::Predict(float wx, float wy, float wz, float dt)
{
	const float fx = wx * dt;
	const float fy = wy * dt;
	const float fz = wz * dt;
	const double f[3][3] = 
	{
		{1.0, static_cast<double>(fz), -static_cast<double>(fy)},
		{-static_cast<double>(fz), 1.0, static_cast<double>(fx)},
		{static_cast<double>(fy), -static_cast<double>(fx), 1.0},
	};
	const double ddt = static_cast<double>(dt);
	double a[kStates][kStates]; /* F*P */

	QuatMulSmall(q_, 0.5F * fx, 0.5F * fy, 0.5F * fz);

	for (int c = 0; c < kStates; ++c) 
	{
	for (int r = 0; r < 3; ++r)
	 {
			a[r][c] = f[r][0] * p_[0][c] + f[r][1] * p_[1][c] +
		    f[r][2] * p_[2][c] - ddt * p_[3 + r][c];
			a[3 + r][c] = p_[3 + r][c];
	 }
	}
	for (int r = 0; r < kStates; ++r)
    {
		for (int c = 0; c < 3; ++c)
	    {
			p_[r][c] = a[r][0] * f[c][0] + a[r][1] * f[c][1] +
		    a[r][2] * f[c][2] -ddt * a[r][3 + c];
			p_[r][3 + c] = a[r][3 + c];
		}
	}
	for (int i = 0; i < 3; ++i) {
		p_[i][i] += static_cast<double>(q_angle_);
		if (!external_bias_) {
			p_[3 + i][3 + i] += static_cast<double>(q_bias_);
		}
	}
	/* Keep the covariance symmetric against rounding. */
	for (int r = 0; r < kStates; ++r) {
		for (int c = r + 1; c < kStates; ++c) {
			const double mean = 0.5 * (p_[r][c] + p_[c][r]);

			p_[r][c] = mean;
			p_[c][r] = mean;
		}
	}
}

/* h = R' * e3; residual = h_meas - h ~= [h]x * dtheta; update each axis. */
void AttitudeFilter::Correct(const float meas[3], float r_measure)
{
	const float* q = q_;
	const float h[3] = {
		2.0F * (q[1] * q[3] - q[0] * q[2]),
		2.0F * (q[2] * q[3] + q[0] * q[1]),
		1.0F - 2.0F * (q[1] * q[1] + q[2] * q[2]),
	};
	const double rows[3][3] = {
		{0.0, -static_cast<double>(h[2]), static_cast<double>(h[1])},
		{static_cast<double>(h[2]), 0.0, -static_cast<double>(h[0])},
		{-static_cast<double>(h[1]), static_cast<double>(h[0]), 0.0},
	};
	double dx[kStates] = {};

	for (int m = 0; m < 3; ++m) {
		const double* hr = rows[m];
		double ph[kStates]; /* P*H' */
		double innovation =
			static_cast<double>(meas[m] - h[m]);

		for (int i = 0; i < kStates; ++i) {
			ph[i] = p_[i][0] * hr[0] + p_[i][1] * hr[1] +
				p_[i][2] * hr[2];
		}
		innovation -= hr[0] * dx[0] + hr[1] * dx[1] +
			      hr[2] * dx[2];

		const double s = hr[0] * ph[0] + hr[1] * ph[1] +
				 hr[2] * ph[2] +
				 static_cast<double>(r_measure);

		for (int i = 0; i < kStates; ++i) {
			const double k = ph[i] / s;

			dx[i] += k * innovation;
			for (int j = 0; j < kStates; ++j) {
				p_[i][j] -= k * ph[j];
			}
		}
	}
	const int uncertain_states = external_bias_ ? 3 : kStates;

	for (int i = 0; i < uncertain_states; ++i) {
		if (p_[i][i] < kPDiagMin) {
			p_[i][i] = kPDiagMin;
		}
	}
	/*
	 * Gravity cannot observe rotation about its own axis, nor a bias
	 * along it. Remove that part of the correction so accelerometer
	 * noise does not leak into yaw (and along-gravity bias).
	 */
	for (int block = 0; block < kStates; block += 3) {
		const double along =
			dx[block] * static_cast<double>(h[0]) +
			dx[block + 1] * static_cast<double>(h[1]) +
			dx[block + 2] * static_cast<double>(h[2]);

		for (int i = 0; i < 3; ++i) {
			dx[block + i] -=
				along * static_cast<double>(h[i]);
		}
	}
	/* Inject the error into the nominal state; the reset Jacobian ~= I. */
	QuatMulSmall(q_, static_cast<float>(0.5 * dx[0]),
		     static_cast<float>(0.5 * dx[1]),
		     static_cast<float>(0.5 * dx[2]));
	if (!external_bias_) {
		for (int i = 0; i < 3; ++i) {
			bias_[i] += static_cast<float>(dx[3 + i]);
		}
	}
}

bool AttitudeFilter::Update(float ax, float ay, float az, float gx,float gy, float gz, std::uint64_t now_ns)
{
	const float norm = std::sqrt(ax * ax + ay * ay + az * az);

	if (!initialized_) {
		if (norm <= 0.0F) 
		{
			return false;
		}
		/* Initial roll/pitch from gravity, yaw zero. */
		const float roll = std::atan2(ay, az);
		const float pitch = std::atan2(-ax, std::sqrt(ay * ay + az * az));
		const float cr = std::cos(0.5F * roll);
		const float sr = std::sin(0.5F * roll);
		const float cp = std::cos(0.5F * pitch);
		const float sp = std::sin(0.5F * pitch);

		q_[0] = cr * cp;
		q_[1] = sr * cp;
		q_[2] = cr * sp;
		q_[3] = -sr * sp;
		initialized_ = true;
		prev_ns_ = now_ns;
		return true;
	}

	float dt = kDtFallbackS;
	if (prev_ns_ != 0U && now_ns > prev_ns_) 
	{
		const float measured = static_cast<float>(static_cast<double>(now_ns - prev_ns_) * 1e-9);
		if (measured > 0.0F && measured <= kDtMaxS) 
		{
			dt = measured;
		}
	}
	prev_ns_ = now_ns;

	Predict(gx - bias_[0], gy - bias_[1], gz - bias_[2], dt);

	const float norm_error = std::fabs(norm / kGravity - 1.0F);

	if (norm_error <= kNormGateG) {
		const float excess = norm_error > kNormDeadbandG
					     ? norm_error - kNormDeadbandG
					     : 0.0F;
		const float inv = 1.0F / norm;
		const float meas[3] = {ax * inv, ay * inv, az * inv};

		Correct(meas, r_measure_ *(1.0F + kNormRGain * excess * excess));
	}
	return true;
}

float AttitudeFilter::Roll() const
{
	const float* q = q_;

	return std::atan2(
		2.0F * (q[0] * q[1] + q[2] * q[3]),
		1.0F - 2.0F * (q[1] * q[1] + q[2] * q[2]));
}

float AttitudeFilter::Pitch() const
{
	const float* q = q_;
	const float s = 2.0F * (q[0] * q[2] - q[3] * q[1]);

	return std::asin(std::clamp(s, -1.0F, 1.0F));
}

float AttitudeFilter::Yaw() const
{
	const float* q = q_;

	return std::atan2(
		2.0F * (q[0] * q[3] + q[1] * q[2]),
		1.0F - 2.0F * (q[2] * q[2] + q[3] * q[3]));
}

void AttitudeFilter::Quaternion(float out[4]) const
{
	for (int i = 0; i < 4; ++i) {
		out[i] = q_[i];
	}
}

} // namespace hr::estimation
