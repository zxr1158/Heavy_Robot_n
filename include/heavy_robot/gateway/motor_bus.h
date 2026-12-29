/* SPDX-License-Identifier: Apache-2.0 */

/*
 * CAN motor protocols. The gateway only moves frames, so this is where a
 * frame becomes JointState (feedback) or a MotorOutput word becomes a frame
 * (command). Supported protocols:
 *
 *   DmMit        DM4310 / DM3507, MIT torque frame, enable frame ..FC
 *   CubeMarsMit  CubeMars MIT mode, control ID 0x01, feedback ID 0x00
 *   C620 / C610  DJI current frames 0x200 and 0x1FF, feedback 0x201..0x208
 *
 * Multi-turn unwrapping lives here too, because it depends on the drive's
 * reported range and on seeing every feedback frame, in order.
 */

#ifndef HEAVY_ROBOT_GATEWAY_MOTOR_BUS_H_
#define HEAVY_ROBOT_GATEWAY_MOTOR_BUS_H_

#include <array>
#include <cstddef>
#include <cstdint>

#include "heavy_robot/gateway/frame.h"
#include "heavy_robot/model/robot_state.h"
#include "heavy_robot/ethercat/process_data.h"

namespace hr::gateway {

enum class MotorProtocol : std::uint8_t {
	None = 0,
	DmMit,
	CubeMarsMit,
	C620,
	C610,
};

/* Drive range as configured in the motor, not the mechanics. */
struct MotorRange {
	float p_max = 0.0F; /* rad; the code spans -p_max..+p_max (one turn = 2*p_max) */
	float v_max = 0.0F; /* rad/s */
	float t_max = 0.0F; /* N*m */
};

/*
 * One motor slot's wiring. `control_id` is the DM control ID, the CubeMars
 * control ID (0x01), or the C620/C610 motor ID (1..8). `feedback_id` is the ID the
 * drive answers on. `slot` is the RobotState / MotorRole slot.
 */
struct MotorBinding {
	std::uint8_t slot;
	MotorProtocol protocol;
	std::uint8_t channel; /* CAN0..3 */
	std::uint16_t control_id;
	std::uint16_t feedback_id;
	MotorRange range;
};

class MotorBus {
public:
	void Configure(const MotorBinding* bindings, std::size_t count,
		       std::size_t slot_limit);
	void Reset();

	/*
	 * Decodes every feedback frame in a newly received snapshot. When
	 * `new_snapshot` is false the stored values are only republished. Always
	 * rewrites state.joints for the configured slots and updates validity.
	 */
	void Update(const wire::Tx& tx, bool new_snapshot, std::uint64_t now_ns,
		    RobotState& state);

	/*
	 * Builds one command batch. `operational` false clears the batch, because
	 * the gateway is not running. `allow_enable` false suppresses the enable
	 * frames (used while stopping, when only zero commands are wanted).
	 * `send_commands` false still returns an empty batch; the gateway link
	 * uses that to keep the handshake alive without loading the bus.
	 */
	void Encode(const MotorOutput& output, bool operational,
		    bool allow_enable, bool send_commands, std::uint64_t now_ns,
		    CanBatch& batch, std::uint8_t dm_ready_mask = 0x0FU);

	std::size_t slot_limit() const { return slot_limit_; }

private:
	struct SlotState {
		MotorProtocol protocol = MotorProtocol::None;
		bool seen = false;
		std::uint32_t samples = 0U;
		std::uint64_t last_ns = 0U;
		float pos_prev = 0.0F;
		float pos_total = 0.0F;
		float pos_rad = 0.0F;
		float vel_rad_s = 0.0F;
		float torque = 0.0F;
		std::int32_t turns = 0;
		std::uint8_t dm_header = 0U; /* status in high nibble, ID in low */
		std::uint16_t dm_torque_raw = 0U;
		/* DM startup is complete once enabled or queued. CubeMars may rearm. */
		bool enable_sent = false;
	};

	/*
	 * Channel matters: the same feedback ID (0x201, 0x12, 0x00) is used on
	 * several buses, so a frame may only reach the binding on its own bus.
	 */
	void DecodeFrame(std::uint8_t channel, const CanFrame& frame,
			 std::uint64_t now_ns);
	void DecodeDm(const MotorBinding& binding, const CanFrame& frame,
		      SlotState& slot);
	void DecodeCubeMars(const MotorBinding& binding, const CanFrame& frame,
			    SlotState& slot);
	void DecodeDjiCurrent(const MotorBinding& binding, const CanFrame& frame,
			SlotState& slot);

	std::array<SlotState, wire::kMaxMotorSlots> slots_{};
	std::array<MotorBinding, wire::kMaxMotorSlots> bindings_{};
	std::size_t binding_count_ = 0U;
	std::size_t slot_limit_ = 0U;
};

} // namespace hr::gateway

#endif // HEAVY_ROBOT_GATEWAY_MOTOR_BUS_H_
