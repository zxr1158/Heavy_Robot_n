/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/sensors/remote.h"

#include <algorithm>
#include <cmath>

namespace hr::sensors {

namespace {

constexpr std::uint64_t kRemoteTimeoutNs =
	static_cast<std::uint64_t>(wire::kRemoteTimeoutMs) * 1000000ULL;

/* Same shape as robot_stick(): deadband first, then rescale the rest. */
float Stick(std::uint16_t raw, const RemoteMapping& mapping)
{
	float value = (static_cast<float>(raw) -
		       static_cast<float>(kDr16ChannelCenter)) /
		      mapping.span;

	if (std::fabs(value) <= mapping.deadband) {
		return 0.0F;
	}
	value = (value > 0.0F ? value - mapping.deadband
			      : value + mapping.deadband) /
		(1.0F - mapping.deadband);
	return std::clamp(value, -1.0F, 1.0F);
}

} // namespace

RemoteDecoder::RemoteDecoder(const RemoteMapping& mapping)
	: mapping_(mapping)
{
	Reset();
}

void RemoteDecoder::Reset()
{
	decoded_ = RemoteState{};
	last_ns_ = 0U;
	last_seq_ = 0U;
	have_ = false;
	seq_seen_ = false;
}

RemoteState RemoteDecoder::Map(const Dr16Frame& frame) const
{
	RemoteState state{};

	state.chassis_x = Stick(frame.channel[0], mapping_) *
			  mapping_.chassis_x_sign;
	state.chassis_y = Stick(frame.channel[1], mapping_) *
			  mapping_.chassis_y_sign;
	state.gimbal_yaw = Stick(frame.channel[2], mapping_) *
			   mapping_.gimbal_yaw_sign;
	state.left_y = Stick(frame.channel[3], mapping_) *
		       mapping_.left_y_sign;
	state.left_y_raw = frame.channel[3];
	state.chassis_z =
		frame.s2 == mapping_.spin_switch ? mapping_.spin_z : 0.0F;
	state.left_switch = frame.s2;
	state.stop_switch = frame.s1;
	state.stop = frame.s1 == mapping_.stop_switch;
	state.valid = true;
	return state;
}

bool RemoteDecoder::Update(const wire::RemoteSample& sample,
			   std::uint64_t now_ns, RemoteState& state)
{
	const bool new_sample =
		sample.valid != 0U && sample.length >= kDr16FrameBytes &&
		(!seq_seen_ || sample.seq != last_seq_);
	bool decoded_now = false;

	if (new_sample) {
		last_seq_ = sample.seq;
		seq_seen_ = true;
		Dr16Frame frame;

		if (DecodeDr16(sample.data, kDr16FrameBytes, frame)) {
			decoded_ = Map(frame);
			last_ns_ = now_ns;
			have_ = true;
			decoded_now = true;
		} else {
			have_ = false;
		}
	} else if (sample.valid == 0U ||
		   sample.length < kDr16FrameBytes) {
		/* The gateway already declared the sample stale. */
		have_ = false;
	}

	if (have_ && now_ns - last_ns_ < kRemoteTimeoutNs) {
		state = decoded_;
	} else {
		state = RemoteState{};
	}
	return decoded_now;
}

} // namespace hr::sensors
