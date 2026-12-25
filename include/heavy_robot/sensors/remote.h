/* SPDX-License-Identifier: Apache-2.0 */

/*
 * DR16 -> RemoteState mapping.
 *
 * The gateway forwards raw receiver bytes only, so the mapping that used to
 * live in the slave firmware (src/robot_task.c) is applied here: channel
 * order, signs, deadband, the stairs switch and the stop switch.
 */

#ifndef HEAVY_ROBOT_SENSORS_REMOTE_H_
#define HEAVY_ROBOT_SENSORS_REMOTE_H_

#include <cstdint>

#include "heavy_robot/model/robot_state.h"
#include "heavy_robot/ethercat/process_data.h"
#include "heavy_robot/sensors/dr16.h"

namespace hr::sensors {

struct RemoteMapping {
	/* Ch0 is remote x (strafe); ch1 is remote y (forward/backward). */
	float chassis_x_sign = -1.0F;
	float chassis_y_sign = 1.0F;
	float chassis_z_sign = 1.0F;
	float gimbal_yaw_sign = -1.0F;
	float left_y_sign = 1.0F; /* left stick vertical, launcher pitch */
	float span = 660.0F;
	float deadband = 0.05F;
	std::uint8_t stairs_switch = kDr16SwDown; /* s2, the left switch */
	std::uint8_t stop_switch = kDr16SwDown; /* s1, the right switch */
};

class RemoteDecoder {
public:
	explicit RemoteDecoder(const RemoteMapping& mapping = RemoteMapping{});

	void Reset();

	/*
	 * Called once per master cycle with the newest sample in the snapshot.
	 * A new sample sequence is decoded and timestamped; a repeated one is
	 * ignored. Returns true when this call decoded a new frame. `state` is
	 * zeroed whenever no frame is fresh.
	 */
	bool Update(const wire::RemoteSample& sample, std::uint64_t now_ns,
		    RemoteState& state);

private:
	RemoteState Map(const Dr16Frame& frame) const;

	RemoteMapping mapping_{};
	RemoteState decoded_{};
	std::uint64_t last_ns_ = 0U;
	std::uint32_t last_seq_ = 0U;
	bool wheel_armed_ = false;
	bool have_ = false;
	bool seq_seen_ = false;
};

} // namespace hr::sensors

#endif // HEAVY_ROBOT_SENSORS_REMOTE_H_
