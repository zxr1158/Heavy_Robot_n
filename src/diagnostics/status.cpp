/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/diagnostics/status.h"

#include <algorithm>
#include <cstdio>

namespace {

const char* AlStateName(unsigned int state)
{
	switch (state) {
	case 1U:
		return "INIT";
	case 2U:
		return "PREOP";
	case 4U:
		return "SAFEOP";
	case 8U:
		return "OP";
	default:
		return "?";
	}
}

const char* WcStateName(unsigned int state)
{
	static const char* const names[] = {"ZERO", "INCOMPLETE", "COMPLETE"};

	return state < 3U ? names[state] : "?";
}

} // namespace

namespace hr::status {

const char* MotorName(const SlaveInstance& instance, std::size_t index)
{
	return index < instance.motor_name_count ? instance.motor_names[index]
						 : nullptr;
}

void PrintStatus(std::ostream& out, const SlaveInstance& instance,
		 const SlaveSnapshot& snapshot)
{
	const RobotState& state = snapshot.state;
	const gateway::GatewayLink::Status& gw = snapshot.gateway;
	char line[320];

	std::snprintf(
		line, sizeof(line),
		"[%s link=%u slaves=%u al=%s wc=%s(%u) overruns=%lu "
		"jitter_max=%luus] snap=%u gw_t=%ums cmd_seq=%u cmd_valid=%u "
		"fresh=%u\n",
		instance.name, snapshot.link.link_up, snapshot.link.slaves,
		AlStateName(snapshot.link.al_state),
		WcStateName(snapshot.link.wc_state),
		snapshot.link.working_counter, snapshot.link.overruns,
		snapshot.link.max_jitter_us, gw.seq, gw.time_ms,
		gw.command_seq, gw.command_valid ? 1U : 0U, gw.fresh ? 1U : 0U);
	out << line;

	std::snprintf(
		line, sizeof(line),
		"  gw: can=[%u %u %u %u] ready=0x%02x "
		"rx_drop=[%u %u %u %u] tx_drop=[%u %u %u %u] age=%.1fms\n",
		static_cast<unsigned int>(gw.can_count[0]),
		static_cast<unsigned int>(gw.can_count[1]),
		static_cast<unsigned int>(gw.can_count[2]),
		static_cast<unsigned int>(gw.can_count[3]),
		static_cast<unsigned int>(gw.can_ready), gw.rx_dropped[0],
		gw.rx_dropped[1], gw.rx_dropped[2], gw.rx_dropped[3],
		gw.tx_dropped[0], gw.tx_dropped[1], gw.tx_dropped[2],
		gw.tx_dropped[3],
		static_cast<double>(gw.age_ns) * 1e-6);
	out << line;

	const std::size_t count =
		std::min<std::size_t>(snapshot.motor_count, kMaxJoints);

	for (std::size_t i = 0U; i < count; ++i) {
		const JointState& joint = state.joints[i];
		const char* name = MotorName(instance, i);
		const bool current_slot =
			instance.motor_roles != nullptr &&
			i < instance.motor_role_count &&
			RoleUsesCurrent(instance.motor_roles[i]);

		std::snprintf(
			line, sizeof(line),
			"  M%zu %-9s pos=%+.3f vel=%+.3f %s=%+.3f "
			"total=%+.3f n=%u%s\n",
			i, name != nullptr ? name : "-", joint.pos_rad,
			joint.vel_rad_s, current_slot ? "cur_A" : "tor_Nm",
			joint.torque_nm, joint.pos_total_rad,
			static_cast<unsigned int>(joint.sample_count),
			joint.valid ? "" : " STALE");
		out << line;

		if (i >= snapshot.timing.size()) {
			continue;
		}
		const CanTiming& timing = snapshot.timing[i];

		if (!timing.seen) {
			out << "    can: waiting for feedback\n";
			continue;
		}
		std::snprintf(
			line, sizeof(line),
			"    can: n=%llu last=%lluus mean=%lluus step=%lluus "
			"min=%lluus max=%lluus multi=%llu idle_max=%llu\n",
			static_cast<unsigned long long>(timing.updates),
			static_cast<unsigned long long>(timing.last_interval_ns /
							1000ULL),
			static_cast<unsigned long long>(timing.MeanNs() /
							1000ULL),
			static_cast<unsigned long long>(timing.StepNs() /
							1000ULL),
			static_cast<unsigned long long>(timing.min_ns / 1000ULL),
			static_cast<unsigned long long>(timing.max_ns / 1000ULL),
			static_cast<unsigned long long>(timing.multi_updates),
			static_cast<unsigned long long>(
				timing.max_idle_cycles));
		out << line;
	}

	std::snprintf(
		line, sizeof(line),
		"  remote: gimbal=%+.3f left_y=%+.3f chassis=[%+.3f %+.3f %+.3f] "
		"ch3_raw=%u sw_l=%u sw_r=%u stop=%u valid=%u\n",
		state.remote.gimbal_yaw, state.remote.left_y,
		state.remote.chassis_x, state.remote.chassis_y,
		state.remote.chassis_z,
		static_cast<unsigned int>(state.remote.left_y_raw),
		state.remote.left_switch, state.remote.stop_switch,
		state.remote.stop ? 1U : 0U, state.remote.valid ? 1U : 0U);
	out << line;

	std::snprintf(line, sizeof(line),
		      "  imu: roll=%+.4f pitch=%+.4f yaw=%+.4f valid=%u\n",
		      state.imu.roll_rad, state.imu.pitch_rad,
		      state.imu.yaw_rad, state.imu.valid ? 1U : 0U);
	out << line;
	out.flush();
}

} // namespace hr::status
