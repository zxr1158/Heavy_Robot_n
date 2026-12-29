/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/gateway/slave_channel.h"

namespace hr::gateway {

void SlaveChannel::Configure(const MotorBinding* bindings,
			     std::size_t count, std::size_t slot_limit,
			     bool sensor_source)
{
	Reset();
	bus_.Configure(bindings, count, slot_limit);
	sensor_source_ = sensor_source;
	if (sensor_source_) {
		remote_.Reset();
		imu_.Reset();
	}
}

void SlaveChannel::Reset()
{
	link_.Reset();
	bus_.Reset();
	remote_.Reset();
	imu_.Reset();
}

bool SlaveChannel::Update(const wire::Tx& tx, std::uint64_t now_ns,
			  RobotState& state)
{
	const bool changed = link_.Observe(tx, now_ns);

	bus_.Update(tx, changed, now_ns, state);
	if (sensor_source_) {
		remote_.Update(tx.remote, now_ns, state.remote);
		imu_.Update(tx.imu, now_ns, state.imu);
	} else {
		state.remote = RemoteState{};
		state.imu = ImuState{};
	}
	return changed;
}

void SlaveChannel::Frame(const MotorOutput& output, bool operational,
			 bool allow_enable, bool send_commands,
			 std::uint64_t now_ns, wire::Rx& rx)
{
	CanBatch batch;

	bus_.Encode(output, operational, allow_enable, send_commands, now_ns,
		    batch, status().fresh ? status().can_ready : 0U);
	link_.Fill(rx, batch, send_commands);
}

} // namespace hr::gateway
