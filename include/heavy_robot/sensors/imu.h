/* SPDX-License-Identifier: Apache-2.0 */

/*
 * IMU sample, as forwarded by the gateway.
 *
 * 14 raw bytes, big-endian int16 in the order the sensor burst returns them:
 *
 *   data[0..5]    accelerometer X, Y, Z   (2048 LSB/g)
 *   data[6..11]   gyroscope X, Y, Z       (16.4 LSB/(deg/s))
 *   data[12..13]  temperature             (512 LSB/degC, offset 23 degC)
 *
 * The gateway does no scaling and no attitude math; ImuDecoder applies the
 * scale factors and feeds the quaternion ESKF.
 */

#ifndef HEAVY_ROBOT_SENSORS_IMU_H_
#define HEAVY_ROBOT_SENSORS_IMU_H_

#include <cstddef>
#include <cstdint>

#include "heavy_robot/estimation/attitude.h"
#include "heavy_robot/model/robot_state.h"
#include "heavy_robot/ethercat/process_data.h"

namespace hr::sensors {

// Gateway ACC_RANGE 0x02, measured in Heavy_Robot-HPM5E31/Device/IMU/icm42688.c.
constexpr float kImuAccelLsbPerG = 2048.0F;
constexpr float kImuGyroLsbPerDps = 16.4F;
constexpr float kImuTempLsbPerC = 512.0F;
constexpr float kImuTempOffsetC = 23.0F;

struct ImuSample 
{
	float accel_g[3]{};
	float gyro_dps[3]{};
	float temperature_c = 0.0F;
};

/* Decodes one 14-byte register sample; false when the length is wrong. */
bool DecodeImu(const std::uint8_t* data, std::size_t length,
	       ImuSample& sample);

class ImuDecoder {
public:
	ImuDecoder();

	void Reset();

	/*
	 * Called once per master cycle with the newest sample. New sample
	 * sequences are integrated by the ESKF; repeated ones are ignored.
	 * Returns true when a new sample was integrated.
	 */
	bool Update(const wire::ImuSample& sample, std::uint64_t now_ns,
		    ImuState& state);

private:
	/*
	 * Mirrors src/imu_task.c: average a resting gyro after power-up, then
	 * follow it slowly while the board is still. The ESKF runs with
	 * external bias, so this is the only bias source.
	 */
	struct BiasTracker {
		bool done = false; /* calibration attempt finished */
		float sum[3]{};
		float low[3]{};
		float high[3]{};
		unsigned int good = 0U;
		float bias_dps[3]{};
		float still_rate_lp[3]{};
		float still_accel_lp[3]{};
		unsigned int still_count = 0U;
	};

	void ResetBias();
	void UpdateBias(const ImuSample& raw, std::uint32_t timestamp_ms);
	void TrackBias(const ImuSample& raw);

	estimation::AttitudeFilter filter_{};
	ImuState decoded_{};
	BiasTracker bias_{};
	std::uint64_t last_ns_ = 0U;
	std::uint32_t last_seq_ = 0U;
	bool have_ = false;
	bool seq_seen_ = false;
};

} // namespace hr::sensors

#endif // HEAVY_ROBOT_SENSORS_IMU_H_
