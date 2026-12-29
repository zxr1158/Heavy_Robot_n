/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/gateway/board_layout.h"

#include <cmath>
#include <cstdio>
#include <cstring>

#define CHECK(expr) do { if (!(expr)) { std::fprintf(stderr, "line %d: %s\n", __LINE__, #expr); return 1; } } while (false)

int main()
{
	using namespace hr;
	using namespace hr::gateway;
	constexpr MotorBinding bindings[] = {
		{0U, MotorProtocol::C610, 1U, 1U, 0x201U, kC610Range},
		{1U, MotorProtocol::C620, 1U, 2U, 0x202U, kC620Range},
		{2U, MotorProtocol::C610, 1U, 5U, 0x205U, kC610Range},
		{3U, MotorProtocol::C610, 1U, 8U, 0x208U, kC610Range},
	};
	MotorBus bus;
	bus.Configure(bindings, 4U, 4U);
	MotorOutput out{};
	out.enable = true;
	out.command_count = 4U;
	out.command = {12.0F, 10.0F, -12.0F, -1.25F};
	CanBatch batch{};
	bus.Encode(out, true, true, true, 1U, batch);
	CHECK(batch.count[1] == 2U);
	const auto& low = batch.frames[1][0];
	const auto& high = batch.frames[1][1];
	CHECK(low.id == 0x200U && low.dlc == 8U && low.flags == 0U);
	CHECK(high.id == 0x1FFU && high.dlc == 8U && high.flags == 0U);
	const std::uint8_t first[8] = {0x27, 0x10, 0x20, 0x00};
	const std::uint8_t second[8] = {0xD8, 0xF0, 0, 0, 0, 0, 0xFB, 0x1E};
	CHECK(std::memcmp(low.data, first, 8U) == 0);
	CHECK(std::memcmp(high.data, second, 8U) == 0);
	out.inhibited.set(2);
	bus.Encode(out, true, true, true, 2U, batch);
	CHECK(high.data[0] == 0 && high.data[1] == 0 && high.data[6] == 0xFB);
	out.enable = false;
	bus.Encode(out, true, false, true, 3U, batch);
	const std::uint8_t zero[8]{};
	CHECK(batch.count[1] == 2U && std::memcmp(low.data, zero, 8U) == 0);
	CHECK(std::memcmp(high.data, zero, 8U) == 0);

	wire::Tx tx{};
	RobotState state{};
	tx.can_count[1] = 2U;
	CanFrame feedback{0x208U, 8U, 0U, {0x1F, 0xFF, 0xFF, 0xC4, 0xF6, 0x3C, 1, 2}};
	EncodeRecord(feedback, tx.can[1][0]);
	EncodeRecord({0x202U, 8U, 0U, {0, 0, 0, 0, 0x20, 0}}, tx.can[1][1]);
	bus.Update(tx, true, 10U, state);
	const auto& joint = state.joints[3];
	constexpr float tau = 6.283185307F;
	CHECK(joint.valid && joint.sample_count == 1U);
	CHECK(std::fabs(joint.vel_rad_s + tau) < 1e-5F);
	CHECK(std::fabs(joint.pos_rad - tau * 8191 / 8192) < 1e-5F);
	CHECK(joint.torque_nm == -2.5F && state.joints[1].torque_nm == 10.0F);

	feedback.data[0] = feedback.data[1] = 0U;
	EncodeRecord(feedback, tx.can[1][0]);
	bus.Update(tx, true, 20U, state);
	CHECK(std::fabs(joint.pos_total_rad - tau) < 1e-5F);
	tx.can[1][0].dlc = 7U;
	bus.Update(tx, true, 30U, state);
	CHECK(joint.sample_count == 2U && joint.feedback_time_ns == 20U);
	// Exercise the actual slide and front-lift bindings, including shared CAN1.
	bus.Configure(kLowerBindings.data(), kLowerBindings.size(), kLowerBindings.size());
	constexpr unsigned channels[] = {1, 1, 3, 3, 1, 1};
	constexpr unsigned ids[] = {3, 4, 1, 2, 1, 2};
	for (unsigned i = 0; i < 6; ++i) {
		const auto slot = 10 + i;
		const auto ch = channels[i];
		tx = {};
		tx.can_count[ch] = 1;
		CanFrame frame{};
		frame.id = 0x200 + ids[i];
		frame.dlc = 8;
		EncodeRecord(frame, tx.can[ch][0]);
		bus.Update(tx, true, 100 + i, state);
		CHECK(state.joints[slot].valid && state.joints[slot].sample_count == 1);
		CHECK(state.joints[slot].feedback_time_ns == 100 + i);
	}

	out = {};
	out.enable = true;
	out.command_count = kLowerBindings.size();
	for (unsigned i = 10; i < 16; ++i) out.command[i] = i % 2 ? -5.0F : 5.0F;
	bus.Encode(out, true, true, true, 110, batch);
	const std::uint8_t can1[] = {0x10, 0, 0xF0, 0, 0x13, 0x88, 0xEC, 0x78};
	const std::uint8_t can3[] = {0x10, 0, 0xF0, 0, 0, 0, 0, 0};
	for (unsigned ch : {1U, 3U}) {
		unsigned found = 0;
		for (unsigned i = 0; i < batch.count[ch]; ++i) {
			const auto& frame = batch.frames[ch][i];
			if (frame.id != 0x200) continue;
			++found;
			CHECK(std::memcmp(frame.data, ch == 1 ? can1 : can3, 8) == 0);
		}
		CHECK(found == 1);
	}
	// DM startup: online but disabled, silent, already enabled, and faulted.
	bus.Configure(kLowerBindings.data(), 4U, 4U);
	tx = {};
	tx.can_count[2] = 1;
	tx.can_count[3] = 2;
	EncodeRecord({0x12, 8, 0, {0x02}}, tx.can[2][0]);
	EncodeRecord({0x12, 8, 0, {0x12}}, tx.can[3][0]);
	EncodeRecord({0x13, 8, 0, {0x83}}, tx.can[3][1]);
	bus.Update(tx, true, 1U, state);
	out = {};
	const std::uint8_t enable[] = {255, 255, 255, 255, 255, 255, 255, 252};
	auto enabled = [&](unsigned ch, unsigned index) {
		return index < batch.count[ch] &&
		       std::memcmp(batch.frames[ch][index].data, enable, 8) == 0;
	};
	bus.Encode(out, false, true, true, 2, batch);
	CHECK(batch.count[2] == 0);
	bus.Encode(out, true, false, true, 3, batch);
	CHECK(!enabled(2, 0));
	out.inhibited.set(1);
	bus.Encode(out, true, true, true, 4, batch, 1U << 3);
	CHECK(!enabled(2, 0) && !enabled(3, 0) && !enabled(3, 1));
	bus.Encode(out, true, true, true, 5, batch);
	CHECK(enabled(2, 0) && !enabled(2, 1));
	out.inhibited.reset();
	tx.can[3][0].data[0] = 0x02;
	tx.can[3][1].data[0] = 0x03;
	bus.Update(tx, true, 6, state);
	bus.Encode(out, true, true, true, 6, batch);
	CHECK(!enabled(2, 0) && enabled(2, 1));
	CHECK(!enabled(3, 0) && enabled(3, 1));
	bus.Encode(out, false, true, true, 7, batch);
	bus.Encode(out, true, true, true, 200000000U, batch);
	for (unsigned ch : {2U, 3U})
		CHECK(batch.count[ch] == 2 && !enabled(ch, 0) && !enabled(ch, 1));
	bus.Configure(kLowerBindings.data(), 4U, 4U);
	bus.Encode(out, true, true, true, 200000001U, batch);
	CHECK(enabled(2, 0) && enabled(2, 1));
	return 0;
}
