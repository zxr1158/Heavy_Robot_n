// SPDX-License-Identifier: Apache-2.0
#include "heavy_robot/sensors/imu.h"

#include <cmath>
#include <cstdio>

int main()
{
	hr::sensors::ImuDecoder decoder;
	hr::wire::ImuSample sample{};
	hr::ImuState state{};
	sample.valid = 1;
	sample.length = sizeof(sample.data);
	// Measured +1 g on Z with the gateway's range register 0x41 set to 0x02.
	sample.data[4] = 0x08;
	for (unsigned i = 0; i < 11000; ++i) {
		sample.seq = i;
		sample.timestamp_ms = 3000 + i;
		// After startup calibration, introduce a small constant X gyro offset.
		sample.data[7] = i < 1000 ? 0 : 4;
		decoder.Update(sample, sample.timestamp_ms * 1000000ULL, state);
	}
	std::printf("valid=%d roll=%.6f rad\n", state.valid, state.roll_rad);
	if (!state.valid || std::fabs(state.roll_rad) >= 0.001F) {
		return 1;
	}

	/*
	 * Bias calibration while still, then a constant 1 rad/s gyro-z rotation:
	 * the decoder must report the rate from the gyro even though yaw only
	 * advances when a new sample arrives.
	 */
	hr::sensors::ImuDecoder rate_decoder;
	hr::wire::ImuSample rate_sample{};
	hr::ImuState rate_state{};
	rate_sample.valid = 1;
	rate_sample.length = sizeof(rate_sample.data);
	rate_sample.data[4] = 0x08; /* +1 g on Z */
	/* 940 / 16.4 dps = 57.317 dps = 1.0004 rad/s; 940 = 0x03AC big endian. */
	rate_sample.data[10] = 0x03;
	rate_sample.data[11] = 0xAC;
	for (unsigned i = 0; i < 1101; ++i) {
		rate_sample.seq = i;
		rate_sample.timestamp_ms = 3000 + i;
		if (i < 1000) {
			rate_sample.data[10] = 0;
			rate_sample.data[11] = 0;
		} else {
			rate_sample.data[10] = 0x03;
			rate_sample.data[11] = 0xAC;
		}
		rate_decoder.Update(rate_sample, rate_sample.timestamp_ms * 1000000ULL,
				    rate_state);
	}
	std::printf("valid=%d yaw=%.6f rad rate=%.6f rad/s\n", rate_state.valid,
		    rate_state.yaw_rad, rate_state.yaw_rate_rad_s);
	if (!rate_state.valid || std::fabs(rate_state.yaw_rate_rad_s - 1.0F) > 0.01F ||
	    std::fabs(rate_state.yaw_rad - 0.1F) > 0.005F) {
		return 1;
	}

	const auto last_ns = rate_sample.timestamp_ms * 1000000ULL;
	rate_decoder.Update(rate_sample, last_ns + 5000000ULL, rate_state);
	if (!rate_state.valid || std::fabs(rate_state.sample_age_ms - 5.0F) > 0.001F) return 1;
	rate_decoder.Update(rate_sample, last_ns + 50000000ULL, rate_state);
	if (rate_state.valid) return 1;

	hr::sensors::ImuDecoder pitch_decoder;
	hr::wire::ImuSample pitch_sample{};
	hr::ImuState pitch_state{};
	pitch_sample.valid = 1;
	pitch_sample.length = sizeof(pitch_sample.data);
	pitch_sample.data[4] = 0x08; /* +1 g on Z */
	for (unsigned i = 0; i < 1101; ++i) {
		pitch_sample.seq = i;
		pitch_sample.timestamp_ms = 3000 + i;
		if (i < 1000) {
			pitch_sample.data[8] = 0;
			pitch_sample.data[9] = 0;
		} else {
			pitch_sample.data[8] = 0x03;
			pitch_sample.data[9] = 0xAC;
		}
		pitch_decoder.Update(
			pitch_sample, pitch_sample.timestamp_ms * 1000000ULL,
			pitch_state);
	}
	std::printf("valid=%d pitch=%.6f rad pitch_rate=%.6f rad/s\n",
		    pitch_state.valid, pitch_state.pitch_rad,
		    pitch_state.pitch_rate_rad_s);
	/* Fixed [0, 0, +1g] accel pulls pitch back toward horizontal via ESKF. */
	if (!pitch_state.valid ||
	    std::fabs(pitch_state.pitch_rate_rad_s - 1.0F) > 0.01F ||
	    !(pitch_state.pitch_rad > 0.04F)) {
		return 1;
	}
	return 0;
}
