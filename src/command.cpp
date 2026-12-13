/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/command.h"

#include <algorithm>
#include <cerrno>
#include <climits>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <iomanip>
#include <sstream>
#include <vector>

namespace {

using hr::Action;
using hr::CommandTarget;
using hr::Limits;
using hr::MotorCommand;
using hr::RoleUsesCurrent;

constexpr std::size_t kMaxWords = 8U;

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

std::vector<std::string> SplitWords(const char* line)
{
	std::vector<std::string> words;
	std::istringstream stream(line);
	std::string word;

	while (stream >> word && words.size() < kMaxWords) {
		words.push_back(word);
	}
	return words;
}

bool ParseUInt(const std::string& text, unsigned int& value)
{
	char* end = nullptr;
	unsigned long parsed;

	errno = 0;
	parsed = std::strtoul(text.c_str(), &end, 10);
	if (errno != 0 || end == text.c_str() || *end != '\0' ||
	    parsed > UINT_MAX) {
		return false;
	}
	value = static_cast<unsigned int>(parsed);
	return true;
}

bool ParseFloat(const std::string& text, float& value)
{
	char* end = nullptr;
	float parsed;

	errno = 0;
	parsed = std::strtof(text.c_str(), &end);
	if (errno != 0 || end == text.c_str() || *end != '\0') {
		return false;
	}
	value = parsed;
	return true;
}

Action Reject(std::string& error, const char* reason)
{
	error = reason;
	return Action::Error;
}

/*
 * The slot's role decides the unit: C620 slots take A, MIT slots take N*m.
 * One float either way; an unknown slot is treated as a torque.
 */
bool SlotUsesCurrent(const CommandTarget& target, std::size_t motor)
{
	return target.roles != nullptr && motor < target.role_count &&
	       RoleUsesCurrent(target.roles[motor]);
}

float LimitFor(const CommandTarget& target, std::size_t motor,
	       const Limits& limits)
{
	return SlotUsesCurrent(target, motor) ? limits.current_a
					      : limits.torque_nm;
}

Action CheckAndStore(const MotorCommand& command, unsigned int slave,
		     unsigned int motor, CommandTarget* targets,
		     std::size_t target_count, const Limits& limits,
		     std::string& error)
{
	if (slave >= target_count) {
		return Reject(error, "slave index out of range");
	}
	CommandTarget& target = targets[slave];
	if (target.motors == nullptr) {
		return Reject(error, "this slave has no motor block");
	}
	if (motor >= target.motor_count) {
		return Reject(error, "motor index out of range");
	}
	if (!std::isfinite(command.torque_nm)) {
		return Reject(error, "command must be finite");
	}
	if (std::fabs(command.torque_nm) > LimitFor(target, motor, limits)) {
		return Reject(error, SlotUsesCurrent(target, motor)
					     ? "current above the limit (-A)"
					     : "torque above the limit (-t)");
	}
	timespec now{};
	if (clock_gettime(CLOCK_MONOTONIC, &now) != 0) {
		return Reject(error, "failed to timestamp motor command");
	}
	target.motors[motor] = command;
	target.motors[motor].issued_ns = static_cast<std::uint64_t>(now.tv_sec) * 1000000000ULL + now.tv_nsec;
	return Action::Command;
}

Action ParseTorque(const std::vector<std::string>& words,
		   CommandTarget* targets, std::size_t target_count,
		   const Limits& limits, std::string& error)
{
	const char* usage = "usage: t <slave> <motor> <value>";
	MotorCommand command{};
	unsigned int slave = 0U;
	unsigned int motor = 0U;

	if (words.size() == 4U) {
		if (!ParseUInt(words[1], slave) ||
		    !ParseUInt(words[2], motor) ||
		    !ParseFloat(words[3], command.torque_nm)) {
			return Reject(error, usage);
		}
	} else if (words.size() == 3U && target_count == 1U) {
		if (!ParseUInt(words[1], motor) ||
		    !ParseFloat(words[2], command.torque_nm)) {
			return Reject(error, usage);
		}
	} else {
		return Reject(error, usage);
	}
	return CheckAndStore(command, slave, motor, targets, target_count,
			     limits, error);
}

Action ParseZero(const std::vector<std::string>& words,
		 CommandTarget* targets, std::size_t target_count,
		 std::string& error)
{
	if (words.size() == 1U) {
		for (std::size_t i = 0U; i < target_count; ++i) {
			if (targets[i].motors != nullptr) {
				std::fill_n(targets[i].motors,
					    targets[i].motor_count,
					    MotorCommand{});
			}
		}
		return Action::Command;
	}
	if (words.size() == 2U) {
		unsigned int slave = 0U;

		if (!ParseUInt(words[1], slave) || slave >= target_count) {
			return Reject(error, "usage: z [<slave>]");
		}
		if (targets[slave].motors == nullptr) {
			return Reject(error, "this slave has no motor block");
		}
		std::fill_n(targets[slave].motors,
			    targets[slave].motor_count, MotorCommand{});
		return Action::Command;
	}
	return Reject(error, "usage: z [<slave>]");
}

} // namespace

namespace hr::command {

Action ParseLine(const char* line, CommandTarget* targets,
		 std::size_t target_count, const Limits& limits,
		 std::string& error, GantryRequest& gantry_request,
		 unsigned int& gantry_support)
{
	error.clear();
	const std::vector<std::string> words = SplitWords(line);

	if (words.empty()) {
		return Action::None;
	}
	if (words[0] == "t") {
		return ParseTorque(words, targets, target_count, limits, error);
	}
	if (words[0] == "z") {
		return ParseZero(words, targets, target_count, error);
	}
	if (words[0] == "p") {
		if (words.size() == 2U && words[1] == "on") {
			return Action::PrintOn;
		}
		if (words.size() == 2U && words[1] == "off") {
			return Action::PrintOff;
		}
		return Reject(error, "usage: p on|off");
	}
	if (words[0] == "ctl") {
		if (words.size() == 2U && words[1] == "on") {
			return Action::ControlOn;
		}
		if (words.size() == 2U && words[1] == "off") {
			return Action::ControlOff;
		}
		return Reject(error, "usage: ctl on|off");
	}
	if (words[0] == "gantry") {
		if (words.size() == 3U && words[1] == "support" &&
		    words[2].front() != '-' && ParseUInt(words[2], gantry_support) &&
		    gantry_support <= kGantrySupportMask) {
			return Action::GantrySupport;
		}
		if (words.size() == 2U) {
			if (words[1] == "status") {
				return Action::GantryStatus;
			}
			const std::pair<const char*, GantryRequest> commands[] = {
				{"zero", GantryRequest::Zero}, {"stop", GantryRequest::Stop},
				{"raise_all", GantryRequest::RaiseAll}, {"raise_front", GantryRequest::RaiseFront},
				{"raise_rear", GantryRequest::RaiseRear}, {"lower_rear", GantryRequest::LowerRear},
				{"lower_front", GantryRequest::LowerFront}, {"lower_all", GantryRequest::LowerAll},
				{"retreat", GantryRequest::Retreat}, {"release", GantryRequest::Release},
			};
			for (const auto& command : commands) {
				if (words[1] == command.first) {
					gantry_request = command.second;
					return Action::Gantry;
				}
			}
		}
		return Reject(error, "usage: gantry raise_all|raise_front|raise_rear|lower_rear|lower_front|lower_all|"
				     "zero|stop|retreat|release|status|support <mask>");
	}
	if (words[0] == "h") {
		return words.size() == 1U
			       ? Action::Help
			       : Reject(error, "usage: h");
	}
	if (words[0] == "q") {
		return words.size() == 1U
			       ? Action::Quit
			       : Reject(error, "usage: q");
	}
	return Reject(error, "unknown command, h for help");
}

const char* MotorName(const SlaveInstance& instance, std::size_t index)
{
	return index < instance.motor_name_count ? instance.motor_names[index]
						 : nullptr;
}

void PrintHelp(std::ostream& out, std::size_t slave_count,
	       const Limits& limits)
{
	out << "Commands (slave 0.."
	    << (slave_count == 0U ? 0U : slave_count - 1U) << "):\n"
	    << "  t <slave> <motor> <value>              MIT torque N*m / C620 current A\n"
	    << "                                         |MIT| <= " << std::fixed
	    << std::setprecision(3) << limits.torque_nm << " N*m, |C620| <= "
	    << limits.current_a << " A (ignored while ctl is on)\n"
	    << "  z [<slave>]                            zero every motor, or one slave\n"
	    << "  ctl on|off                             run the control loop (on at startup)\n"
	    << "  gantry raise_all|raise_front|raise_rear  raise all, front or rear\n"
	    << "  gantry lower_all|lower_front|lower_rear  lower all, front or rear\n"
	    << "  gantry zero|stop|retreat|release|status\n"
	    << "  gantry support <mask>                  publish live support permissions\n"
	    << "  p on|off                               motor status printing\n"
	    << "  h                                      this help\n"
	    << "  q                                      zero, then quit\n";
	if (slave_count == 1U) {
		out << "Single slave: \"t <motor> <value>\" also works.\n";
	}
	out.flush();
}

void PrintStatus(std::ostream& out, const SlaveInstance& instance,
		 const SlaveSnapshot& snapshot, bool control_on)
{
	const RobotState& state = snapshot.state;
	const gateway::GatewayLink::Status& gw = snapshot.gateway;
	char line[320];

	std::snprintf(
		line, sizeof(line),
		"[%s link=%u slaves=%u al=%s wc=%s(%u) overruns=%lu "
		"jitter_max=%luus] snap=%u gw_t=%ums cmd_seq=%u cmd_valid=%u "
		"fresh=%u ctl=%u\n",
		instance.name, snapshot.link.link_up, snapshot.link.slaves,
		AlStateName(snapshot.link.al_state),
		WcStateName(snapshot.link.wc_state),
		snapshot.link.working_counter, snapshot.link.overruns,
		snapshot.link.max_jitter_us, gw.seq, gw.time_ms,
		gw.command_seq, gw.command_valid ? 1U : 0U, gw.fresh ? 1U : 0U,
		control_on ? 1U : 0U);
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

} // namespace hr::command
