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
	return state.valid && std::fabs(state.roll_rad) < 0.001F ? 0 : 1;
}
