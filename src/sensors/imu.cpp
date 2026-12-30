/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/sensors/imu.h"

#include <algorithm>
#include <cmath>

namespace hr::sensors {

namespace {

constexpr float kGravity = 9.80665F;
constexpr float kDegToRad = 0.017453292519943295F;
constexpr std::uint64_t kImuTimeoutNs =
	static_cast<std::uint64_t>(wire::kImuTimeoutMs) * 1000000ULL;

/*
 * Same constants as src/imu_task.c. The settle time counts from gateway
 * power-up (the sample timestamp), not from the first master cycle, so a
 * master restart does not repeat the wait.
 */
constexpr std::uint32_t kCalSettleMs = 3000U;
constexpr unsigned int kCalSamples = 1000U;
constexpr float kCalMaxSpreadDps = 4.0F;
constexpr float kStillLpAlpha = 0.02F;
constexpr float kStillMaxRateDps = 0.5F;
constexpr float kStillMaxInstantRateDps = 2.0F;
constexpr float kStillMaxAccelG = 0.05F;
constexpr float kStillMaxNormErrorG = 0.15F;
constexpr unsigned int kStillHoldSamples = 500U;
constexpr float kBiasTrackAlpha = 0.001F;

std::int16_t BigEndian16(const std::uint8_t* bytes)
{
	return static_cast<std::int16_t>(
		static_cast<std::uint16_t>(
			(static_cast<std::uint16_t>(bytes[0]) << 8U) |
			static_cast<std::uint16_t>(bytes[1])));
}

} // namespace

bool DecodeImu(const std::uint8_t* data, std::size_t length,ImuSample& sample)
{
	if (data == nullptr || length < wire::kImuSampleBytes) {
		return false;
	}
	ImuSample decoded{};

	for (int axis = 0; axis < 3; ++axis) {
		decoded.accel_g[axis] =static_cast<float>(BigEndian16(data + axis * 2)) /kImuAccelLsbPerG; //加速度
		decoded.gyro_dps[axis] =static_cast<float>(BigEndian16(data + 6 + axis * 2)) /kImuGyroLsbPerDps; //角速度
	}
	decoded.temperature_c =static_cast<float>(BigEndian16(data + 12)) / kImuTempLsbPerC +kImuTempOffsetC;
	sample = decoded;
	return true;
}

ImuDecoder::ImuDecoder()
{
	Reset();
}

void ImuDecoder::Reset()
{
	filter_.Reset();
	filter_.UseExternalBias();
	ResetBias();
	decoded_ = ImuState{};
	last_ns_ = 0U;
	last_seq_ = 0U;
	have_ = false;
	seq_seen_ = false;
}

void ImuDecoder::ResetBias()
{
	bias_ = BiasTracker{};
}

void ImuDecoder::UpdateBias(const ImuSample& raw,
			    std::uint32_t timestamp_ms)
{
	/* The sensor is already settled by the time the gateway boots this long. */
	if (timestamp_ms < kCalSettleMs) {
		return;
	}
	for (int axis = 0; axis < 3; ++axis) {
		const float value = raw.gyro_dps[axis];

		bias_.sum[axis] += value;
		bias_.low[axis] =
			bias_.good == 0U
				? value
				: std::min(bias_.low[axis], value);
		bias_.high[axis] =
			bias_.good == 0U
				? value
				: std::max(bias_.high[axis], value);
	}
	++bias_.good;
	if (bias_.good < kCalSamples) {
		return;
	}

	bool still = true;

	for (int axis = 0; axis < 3; ++axis) {
		if (bias_.high[axis] - bias_.low[axis] >
		    kCalMaxSpreadDps) {
			still = false;
		}
	}
	if (still) {
		for (int axis = 0; axis < 3; ++axis) {
			bias_.bias_dps[axis] =
				bias_.sum[axis] /
				static_cast<float>(kCalSamples);
		}
	}
	/* On motion the bias stays zero; tracking recovers it later. */
	bias_.done = true;
}

void ImuDecoder::TrackBias(const ImuSample& raw)
{
	bool still = true;
	float norm_sq = 0.0F;

	for (int axis = 0; axis < 3; ++axis) {
		const float error = raw.gyro_dps[axis] - bias_.bias_dps[axis];

		norm_sq += raw.accel_g[axis] * raw.accel_g[axis];
		bias_.still_rate_lp[axis] +=
			kStillLpAlpha *
			(error - bias_.still_rate_lp[axis]);
		bias_.still_accel_lp[axis] +=
			kStillLpAlpha *
			(raw.accel_g[axis] - bias_.still_accel_lp[axis]);
		still = still && std::isfinite(error) &&
			std::fabs(error) < kStillMaxInstantRateDps &&
			std::fabs(bias_.still_rate_lp[axis]) <
				kStillMaxRateDps &&
			std::fabs(raw.accel_g[axis] -
				  bias_.still_accel_lp[axis]) <
				kStillMaxAccelG;
	}
	still = still &&
		std::fabs(std::sqrt(norm_sq) - 1.0F) <
			kStillMaxNormErrorG;
	if (!still) {
		bias_.still_count = 0U;
		return;
	}
	if (bias_.still_count < kStillHoldSamples) {
		++bias_.still_count;
		return;
	}
	for (int axis = 0; axis < 3; ++axis) {
		bias_.bias_dps[axis] +=
			kBiasTrackAlpha *
			(raw.gyro_dps[axis] - bias_.bias_dps[axis]);
	}
}

bool ImuDecoder::Update(const wire::ImuSample& sample,
			std::uint64_t now_ns, ImuState& state)
{
	const bool new_sample =sample.valid != 0U && sample.length >= wire::kImuSampleBytes 
	&&(!seq_seen_ || sample.seq != last_seq_);
	bool integrated = false;

	if (new_sample) {
		last_seq_ = sample.seq;
		seq_seen_ = true;
		ImuSample raw;

		if (DecodeImu(sample.data, sample.length, raw)) {
			if (!bias_.done) 
			{
				UpdateBias(raw, sample.timestamp_ms);
				have_ = false;
			} 
			else 
			{
				TrackBias(raw);//运行时的漂移纠正
				const std::uint64_t sample_ns =static_cast<std::uint64_t>(sample.timestamp_ms) *1000000ULL;
				const float gyro[3] = 
				{
					(raw.gyro_dps[0] -bias_.bias_dps[0]) *kDegToRad,
					(raw.gyro_dps[1] -bias_.bias_dps[1]) *kDegToRad,
					(raw.gyro_dps[2] -bias_.bias_dps[2]) *kDegToRad,
				};

				integrated = filter_.Update(raw.accel_g[0] * kGravity,raw.accel_g[1] * kGravity,raw.accel_g[2] * kGravity, 
					gyro[0],gyro[1], gyro[2], sample_ns);
					
				decoded_.roll_rad = filter_.Roll();
				decoded_.pitch_rad = filter_.Pitch();
				decoded_.yaw_rad = filter_.Yaw();
				/*
				 * ZYX Euler yaw rate from the body gyro:
				 *   yaw_dot = (sin(roll) * wy + cos(roll) * wz) / cos(pitch)
				 * Clamp cos(pitch) so a near-vertical attitude cannot
				 * amplify noise into the rate loop.
				 */
				const float cos_pitch =
					std::max(std::cos(decoded_.pitch_rad), 0.2F);
				decoded_.yaw_rate_rad_s =
					(std::sin(decoded_.roll_rad) * gyro[1] +
					 std::cos(decoded_.roll_rad) * gyro[2]) /
					cos_pitch;
				/*
				 * ZYX Euler pitch rate from the body gyro:
				 *   pitch_dot = cos(roll) * wy - sin(roll) * wz
				 */
				decoded_.pitch_rate_rad_s =
					std::cos(decoded_.roll_rad) * gyro[1] -
					std::sin(decoded_.roll_rad) * gyro[2];
				float quat[4]{};
				filter_.Quaternion(quat);
				decoded_.quat_w = quat[0];
				decoded_.quat_x = quat[1];
				decoded_.quat_y = quat[2];
				decoded_.quat_z = quat[3];
				decoded_.valid = true;
				last_ns_ = now_ns;
				have_ = true;
			}
		} else {
			have_ = false;
		}
	} else if (sample.valid == 0U ||
		   sample.length < wire::kImuSampleBytes) {
		have_ = false;
	}

	if (have_ && now_ns - last_ns_ < kImuTimeoutNs) {
		state = decoded_;
		state.sample_age_ms = static_cast<float>(now_ns - last_ns_) * 1e-6F;
	} else {
		state = ImuState{};
	}
	return integrated;
}

} // namespace hr::sensors
