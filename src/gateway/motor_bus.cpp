/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/gateway/motor_bus.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace hr::gateway {

namespace {

constexpr float kTwoPi = 6.28318530717958647692F;
constexpr float kDmPosCode = 65535.0F;
constexpr float kDmVelCodeHalf = 2047.0F;
constexpr float kDmTorCodeHalf = 2047.0F;
constexpr float kCubeMarsPosCode = 65535.0F;
constexpr float kCubeMarsCode = 4095.0F;
constexpr float kC620PosCode = 8192.0F;
constexpr float kC620CurrentCode = 16384.0F;
constexpr float kC620CurrentLimitA = 20.0F;
constexpr std::uint16_t kC620BroadcastId = 0x200U;

constexpr std::uint64_t kFeedbackTimeoutNs =
	static_cast<std::uint64_t>(wire::kFeedbackTimeoutMs) * 1000000ULL;

float Clamp(float value, float low, float high)
{
	return std::min(high, std::max(low, value));
}

float SlotValue(const MotorOutput& output, std::size_t slot)
{
	if (!output.enable || slot >= output.command_count ||
	    slot >= output.command.size() || output.inhibited[slot]) {
		return 0.0F;
	}
	const float value = output.command[slot];

	return std::isfinite(value) ? value : 0.0F;
}

/* MIT torque code, 12 bits centred on 2047. */
std::uint16_t EncodeTorqueCode(float value, float t_max)
{
	if (!(t_max > 0.0F)) {
		return 2047U;
	}
	const float limited = Clamp(value, -t_max, t_max);
	const int scaled =
		static_cast<int>(limited * (kDmTorCodeHalf / t_max));
	const int centred = std::clamp(scaled, -2047, 2047) + 2047;

	return static_cast<std::uint16_t>(centred);
}

/* CubeMars maps the full signed range onto 0..4095. */
std::uint16_t EncodeCubeMarsCode(float value, float limit)
{
	if (!(limit > 0.0F)) {
		return 0U;
	}
	const float limited = Clamp(value, -limit, limit);

	return static_cast<std::uint16_t>(
		(limited + limit) * (kCubeMarsCode / (2.0F * limit)));
}

CanFrame MakeEnableFrame(std::uint16_t id)
{
	CanFrame frame;

	frame.id = id;
	frame.dlc = 8U;
	std::memset(frame.data, 0xFF, 8U);
	frame.data[7] = 0xFCU;
	return frame;
}

} // namespace

void MotorBus::Configure(const MotorBinding* bindings, std::size_t count,
			 std::size_t slot_limit)
{
	Reset();
	binding_count_ = std::min(count, bindings_.size());
	slot_limit_ = std::min(slot_limit, wire::kMaxMotorSlots);
	for (std::size_t i = 0U; i < binding_count_; ++i) {
		bindings_[i] = bindings[i];
		if (bindings[i].slot < slots_.size()) {
			slots_[bindings[i].slot].protocol =
				bindings[i].protocol;
		}
	}
}

void MotorBus::Reset()
{
	slots_ = {};
	bindings_ = {};
	binding_count_ = 0U;
}

void MotorBus::DecodeFrame(std::uint8_t channel, const CanFrame& frame,
			   std::uint64_t now_ns)
{
	/* Feedback is always a standard data frame. */
	if (frame.extended() || frame.rtr()) {
		return;
	}
	for (std::size_t i = 0U; i < binding_count_; ++i) {
		const MotorBinding& binding = bindings_[i];

		if (frame.id != binding.feedback_id ||
		    channel != binding.channel ||
		    binding.slot >= slots_.size() ||
		    binding.slot >= slot_limit_) {
			continue;
		}
		SlotState& slot = slots_[binding.slot];

		switch (binding.protocol) {
		case MotorProtocol::DmMit:
			if (frame.dlc < 8U) {
				return;
			}
			DecodeDm(binding, frame, slot);
			break;
		case MotorProtocol::CubeMarsMit:
			if (frame.dlc < 6U) {
				return;
			}
			DecodeCubeMars(binding, frame, slot);
			break;
		case MotorProtocol::C620:
			if (frame.dlc < 8U) {
				return;
			}
			DecodeC620(binding, frame, slot);
			break;
		case MotorProtocol::None:
		default:
			return;
		}
		slot.seen = true;
		slot.last_ns = now_ns;
		++slot.samples;
		return; /* one frame belongs to one motor */
	}
}

void MotorBus::DecodeDm(const MotorBinding& binding, const CanFrame& frame,
			SlotState& slot)
{
	if (frame.dlc < 8U) {
		return;
	}
	const std::uint8_t* d = frame.data;
	const MotorRange& range = binding.range;

	/* D[1:2] position, D[3:4] velocity, D[4:5] torque, all big-endian. */
	const std::uint16_t pos_raw =
		static_cast<std::uint16_t>((d[1] << 8) | d[2]);
	const std::int16_t vel_raw = static_cast<std::int16_t>(
		(d[3] << 4) | (d[4] >> 4));
	const std::int16_t tor_raw = static_cast<std::int16_t>(
		((d[4] & 0x0FU) << 8) | d[5]);

	/*
	 * DM maps the signed range -p_max..+p_max onto the 16-bit code, so raw 0
	 * is -p_max and raw 65535 is +p_max. A code wrap therefore changes the
	 * angle by 2*p_max, and the turn counter accumulates that same span.
	 */
	const float pos = static_cast<float>(pos_raw) *
				  (2.0F * range.p_max / kDmPosCode) -
			  range.p_max;
	const float vel = static_cast<float>(vel_raw - 2047) *
			  (range.v_max / kDmVelCodeHalf);
	const float torque = static_cast<float>(tor_raw - 2047) *
			     (range.t_max / kDmTorCodeHalf);

	if (slot.seen) {
		const float delta = pos - slot.pos_prev;

		if (delta > range.p_max) {
			--slot.turns;
		} else if (delta < -range.p_max) {
			++slot.turns;
		}
	} else {
		slot.turns = 0;
	}
	slot.pos_prev = pos;
	slot.pos_rad = pos;
	slot.pos_total =
		pos + static_cast<float>(slot.turns) * 2.0F * range.p_max;
	slot.vel_rad_s = vel;
	slot.torque = torque;
}

void MotorBus::DecodeCubeMars(const MotorBinding& binding,
			      const CanFrame& frame, SlotState& slot)
{
	if (frame.dlc < 6U) {
		return;
	}
	const std::uint8_t* d = frame.data;
	const MotorRange& range = binding.range;

	const std::uint16_t pos_raw =
		static_cast<std::uint16_t>((d[1] << 8) | d[2]);
	const std::uint16_t vel_raw = static_cast<std::uint16_t>(
		(d[3] << 4) | (d[4] >> 4));
	const std::uint16_t tor_raw = static_cast<std::uint16_t>(
		((d[4] & 0x0FU) << 8) | d[5]);

	const float pos = static_cast<float>(pos_raw) *
				  (2.0F * range.p_max / kCubeMarsPosCode) -
			  range.p_max;
	const float vel = static_cast<float>(vel_raw) *
				  (2.0F * range.v_max / kCubeMarsCode) -
			  range.v_max;
	const float torque = static_cast<float>(tor_raw) *
				     (2.0F * range.t_max / kCubeMarsCode) -
			     range.t_max;

	if (slot.seen) {
		const float delta = pos - slot.pos_prev;

		if (delta > range.p_max) {
			--slot.turns;
		} else if (delta < -range.p_max) {
			++slot.turns;
		}
	} else {
		slot.turns = 0;
	}
	slot.pos_prev = pos;
	slot.pos_rad = pos;
	slot.pos_total =
		pos + static_cast<float>(slot.turns) * 2.0F * range.p_max;
	slot.vel_rad_s = vel;
	slot.torque = torque;
}

void MotorBus::DecodeC620(const MotorBinding& binding, const CanFrame& frame,
			  SlotState& slot)
{
	(void)binding;
	if (frame.dlc < 8U) {
		return;
	}
	const std::uint8_t* d = frame.data;
	const std::uint16_t pos_raw =
		static_cast<std::uint16_t>((d[0] << 8) | d[1]);
	const std::int16_t rpm_raw = static_cast<std::int16_t>(
		(d[2] << 8) | d[3]);
	const std::int16_t current_raw = static_cast<std::int16_t>(
		(d[4] << 8) | d[5]);

	const float pos = static_cast<float>(pos_raw) *
			  (kTwoPi / kC620PosCode);

	if (slot.seen) {
		float delta = pos - slot.pos_prev;

		if (delta > kTwoPi * 0.5F) {
			delta -= kTwoPi;
		} else if (delta < -kTwoPi * 0.5F) {
			delta += kTwoPi;
		}
		slot.pos_total += delta;
	} else {
		slot.pos_total = pos;
	}
	slot.pos_prev = pos;
	slot.pos_rad = pos;
	slot.vel_rad_s = static_cast<float>(rpm_raw) * (kTwoPi / 60.0F);
	/* C620 has no torque feedback: this word is the torque current. */
	slot.torque = static_cast<float>(current_raw) *
		      (kC620CurrentLimitA / kC620CurrentCode);
}

void MotorBus::Update(const wire::Tx& tx, bool new_snapshot,
		      std::uint64_t now_ns, RobotState& state)
{
	if (new_snapshot) {
		for (std::size_t channel = 0U; channel < wire::kCanChannels;++channel) {
			const std::size_t count = std::min<std::size_t>(tx.can_count[channel], wire::kCanSlots);

			for (std::size_t slot = 0U; slot < count; ++slot) {
				DecodeFrame(static_cast<std::uint8_t>(channel),
				DecodeRecord(tx.can[channel][slot]),
					now_ns);
			}
		}
	}

	state.joint_count = slot_limit_;
	for (std::size_t slot = 0U; slot < slot_limit_; ++slot) {
		const SlotState& stored = slots_[slot];
		JointState& joint = state.joints[slot];

		joint.pos_rad = stored.pos_rad;
		joint.pos_total_rad = stored.pos_total;
		joint.vel_rad_s = stored.vel_rad_s;
		joint.torque_nm = stored.torque;
		joint.sample_count = stored.samples;
		joint.feedback_time_ns = stored.last_ns;
		joint.valid = stored.seen &&
			      now_ns - stored.last_ns < kFeedbackTimeoutNs;
	}
}

void MotorBus::Encode(const MotorOutput& output, bool operational,
		      bool allow_enable, bool send_commands,
		      std::uint64_t now_ns, CanBatch& batch)
{
	batch.Clear();
	if (!operational || !send_commands) {
		return;
	}

	std::array<std::array<std::uint8_t, 8>, wire::kCanChannels> c620{};
	std::array<bool, wire::kCanChannels> c620_used{};

	for (std::size_t i = 0U; i < binding_count_; ++i) {
		const MotorBinding& binding = bindings_[i];

		if (binding.slot >= wire::kMaxMotorSlots ||
		    binding.channel >= wire::kCanChannels) {
			continue;
		}
		SlotState& slot = slots_[binding.slot];
		const bool fresh =
			slot.seen &&
			now_ns - slot.last_ns < kFeedbackTimeoutNs;
		const float value = SlotValue(output, binding.slot);

		switch (binding.protocol) {
		case MotorProtocol::DmMit: {
			if (!fresh && allow_enable && !output.inhibited[binding.slot]) {
				batch.Add(binding.channel,
					  MakeEnableFrame(binding.control_id));
				break;
			}
			CanFrame frame;

			frame.id = binding.control_id;
			frame.dlc = 8U;
			const std::uint16_t code =
				EncodeTorqueCode(value, binding.range.t_max);

			frame.data[6] =
				static_cast<std::uint8_t>((code >> 8) & 0x0FU);
			frame.data[7] =
				static_cast<std::uint8_t>(code & 0xFFU);
			batch.Add(binding.channel, frame);
			break;
		}
		case MotorProtocol::CubeMarsMit: {
			/*
			 * One enable frame is enough: send it the first time the drive
			 * answers and again only after feedback was lost, so a silent
			 * motor can re-enter motor mode. Control frames carry the
			 * torque in between.
			 */
			bool send_enable = false;
			if (allow_enable && !output.inhibited[binding.slot]) {
				if (!fresh) {
					send_enable = true;
					slot.enable_sent = false;
				} else if (!slot.enable_sent) {
					send_enable = true;
					slot.enable_sent = true;
				}
			}
			if (send_enable) {
				batch.Add(binding.channel,
					  MakeEnableFrame(binding.control_id));
				break;
			}
			CanFrame frame;

			frame.id = binding.control_id;
			frame.dlc = 8U;
			/* Neutral position/speed/gains; torque only. */
			const std::uint16_t pos = 32767U;
			const std::uint16_t vel = 2047U;
			const std::uint16_t kp = 0U;
			const std::uint16_t kd = 0U;
			const std::uint16_t tor = EncodeCubeMarsCode(
				value, binding.range.t_max);

			frame.data[0] = static_cast<std::uint8_t>(pos >> 8);
			frame.data[1] = static_cast<std::uint8_t>(pos & 0xFFU);
			frame.data[2] = static_cast<std::uint8_t>(vel >> 4);
			frame.data[3] = static_cast<std::uint8_t>(
				((vel & 0x0FU) << 4) | (kp >> 8));
			frame.data[4] = static_cast<std::uint8_t>(kp & 0xFFU);
			frame.data[5] = static_cast<std::uint8_t>(kd >> 4);
			frame.data[6] = static_cast<std::uint8_t>(
				((kd & 0x0FU) << 4) | (tor >> 8));
			frame.data[7] = static_cast<std::uint8_t>(tor & 0xFFU);
			batch.Add(binding.channel, frame);
			break;
		}
		case MotorProtocol::C620: {
			if (binding.control_id < 1U ||
			    binding.control_id > 4U) {
				break;
			}
			const float limited =
				Clamp(value, -kC620CurrentLimitA,
				      kC620CurrentLimitA);
			const std::int16_t current = static_cast<std::int16_t>(
				limited *
				(kC620CurrentCode / kC620CurrentLimitA));
			const std::size_t index =
				static_cast<std::size_t>(binding.control_id - 1U);

			c620[binding.channel][index * 2U] =
				static_cast<std::uint8_t>(
					static_cast<std::uint16_t>(current) >>
					8);
			c620[binding.channel][index * 2U + 1U] =
				static_cast<std::uint8_t>(
					static_cast<std::uint16_t>(current) &
					0xFFU);
			c620_used[binding.channel] = true;
			break;
		}
		case MotorProtocol::None:
		default:
			break;
		}
	}

	/* One 0x200 broadcast per channel; unbound IDs stay at zero. */
	for (std::uint8_t channel = 0U; channel < wire::kCanChannels;
	     ++channel) {
		if (!c620_used[channel]) {
			continue;
		}
		CanFrame frame;

		frame.id = kC620BroadcastId;
		frame.dlc = 8U;
		std::memcpy(frame.data, c620[channel].data(), 8U);
		batch.Add(channel, frame);
	}
}

} // namespace hr::gateway
