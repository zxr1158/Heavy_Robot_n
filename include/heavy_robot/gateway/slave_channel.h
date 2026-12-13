/* SPDX-License-Identifier: Apache-2.0 */

/*
 * Everything the master needs to talk to one gateway board:
 *
 *   GatewayLink  snapshot sequence, ack and command sequence
 *   MotorBus     raw CAN frame <-> JointState / MotorOutput
 *   RemoteDecoder, ImuDecoder   the upper board's sensor samples
 *
 * The cyclic worker treats a board as this one object; the byte layout stays
 * inside gateway/ and sensors/.
 */

#ifndef HEAVY_ROBOT_GATEWAY_SLAVE_CHANNEL_H_
#define HEAVY_ROBOT_GATEWAY_SLAVE_CHANNEL_H_

#include <cstddef>
#include <cstdint>

#include "heavy_robot/gateway/gateway_link.h"
#include "heavy_robot/gateway/motor_bus.h"
#include "heavy_robot/model/robot_state.h"
#include "heavy_robot/sensors/imu.h"
#include "heavy_robot/sensors/remote.h"

namespace hr::gateway {

class SlaveChannel {
public:

	void Configure(const MotorBinding* bindings, std::size_t count,
		       std::size_t slot_limit, bool sensor_source);
	void Reset();
	bool Update(const wire::Tx& tx, std::uint64_t now_ns,RobotState& state);
	void Frame(const MotorOutput& output, bool operational,bool allow_enable,
		 bool send_commands, std::uint64_t now_ns,wire::Rx& rx);
	const GatewayLink::Status& status() const { return link_.status(); }
	std::size_t slot_limit() const { return bus_.slot_limit(); }

private:
	GatewayLink link_{};
	MotorBus bus_{};
	sensors::RemoteDecoder remote_{};
	sensors::ImuDecoder imu_{};
	bool sensor_source_ = false;
};
}
#endif 
