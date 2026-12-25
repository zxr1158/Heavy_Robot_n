/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/config.h"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <unistd.h>

#include "heavy_robot/process_data.h"

namespace hr {

ParseResult ParseOptions(int argc, char** argv, Options& options,
			 std::string& error)
{
	int option;

	while ((option = getopt(argc, argv, "UJ:c:n:P:L:t:A:d:a:p:w:W:s:h")) != -1) {
		switch (option) {
		case 'U': options.unsynced_slide = true; break;
		case 'J':
			if (options.head_test_slot) { error = "select only one -J motor"; return ParseResult::Error; }
			if (std::strcmp(optarg, "M2") == 0) options.head_test_slot = 2;
			else if (std::strcmp(optarg, "M3") == 0) options.head_test_slot = 3;
			else if (std::strcmp(optarg, "M11") == 0) options.head_test_slot = 11;
			else if (std::strcmp(optarg, "M13") == 0) options.head_test_slot = 13;
			else { error = "use -J M2, M3, M11 or M13"; return ParseResult::Error; }
			break;
		case 'c':
			options.cycle_us =
				static_cast<unsigned int>(std::strtoul(optarg,
								       nullptr, 0));
			break;
		case 'n':
			options.motor_count =
				static_cast<unsigned int>(std::strtoul(optarg,
								       nullptr, 0));
			break;
		case 'P':
			options.print_ms =
				static_cast<unsigned int>(std::strtoul(optarg,
								       nullptr, 0));
			break;
		case 'L':
			options.status_log_path = optarg;
			break;
		case 't':
			options.limits.torque_nm = std::strtof(optarg, nullptr);
			options.torque_limit_set = true;
			break;
		case 'A':
			options.limits.current_a = std::strtof(optarg, nullptr);
			options.current_limit_set = true;
			break;
		case 'd':
			options.display_slaves =
				static_cast<unsigned int>(std::strtoul(optarg,
								       nullptr, 0));
			break;
		case 'a':
			options.cpu = std::atoi(optarg);
			break;
		case 'p':
			options.priority = std::atoi(optarg);
			break;
		case 'w':
			options.web_port =
				static_cast<unsigned int>(std::strtoul(optarg,
								       nullptr, 0));
			break;
		case 'W':
			options.web_period_ms =
				static_cast<unsigned int>(std::strtoul(optarg,
								       nullptr, 0));
			break;
		case 's':
			options.capture_s =
				static_cast<unsigned int>(std::strtoul(optarg,
								       nullptr, 0));
			break;
		case 'h':
			return ParseResult::Help;
		default:
			error = "invalid option";
			return ParseResult::Error;
		}
	}

	if (options.unsynced_slide && options.head_test_slot) {
		error = "-U cannot be used with -J";
		return ParseResult::Error;
	}
	if (options.head_test_slot >= options.motor_count || options.cycle_us == 0U || options.print_ms == 0U ||
	    options.motor_count == 0U ||
	    options.motor_count > wire::kMaxMotorSlots ||
	    options.web_port > 65535U ||
	    (options.web_port != 0U && options.web_period_ms == 0U) ||
	    !(options.limits.torque_nm >= 0.0F) ||
	    !(options.limits.current_a >= 0.0F)) {
		error = "invalid option value";
		return ParseResult::Error;
	}
	return ParseResult::Ok;
}

void PrintUsage(const char* program, const Options& options)
{
	std::fprintf(
		stderr,
		"Usage: %s [-c cycle_us] [-n motors] [-P print_ms] [-t torque_limit_nm]\n"
		"          [-A current_limit_a] [-d display_slaves] [-a cpu]\n"
		"          [-p priority] [-w telemetry_port] [-W telemetry_ms]\n"
		"          [-s capture_seconds] [-L status_log] [-U | -J M2|M3|M11|M13] [-h]\n"
		"  -U  test slide without pair correction, skew slowdown or skew stop\n"
		"  -J  isolated single head motor jog, all other motor commands zero\n"
		"  -c  PDO cycle, default %u us\n"
		"  -n  active motors per slave, default %u, at most %zu\n"
		"  -P  status print period, default %u ms\n"
		"  -L  append periodic status and CAN reports to this file\n"
		"  -t  largest accepted MIT torque command, default %.1f N*m\n"
		"  -A  largest accepted C620 current command, default %.1f A\n"
		"  -d  slaves shown in the status output, default 0 (all)\n"
		"  -a  CPU for the cyclic thread, default none\n"
		"  -p  SCHED_FIFO priority of the cyclic thread, default %d\n"
		"  -w  HTTP telemetry port on 127.0.0.1, default %u (0 disables)\n"
		"  -W  telemetry update period, default %u ms\n"
		"  -s  CAN interval capture window, default %u s (0 disables)\n"
		"  -h  this help\n",
		program, options.cycle_us, options.motor_count,
		wire::kMaxMotorSlots, options.print_ms,
		static_cast<double>(options.limits.torque_nm),
		static_cast<double>(options.limits.current_a), options.priority,
		options.web_port, options.web_period_ms, options.capture_s);
}

} // namespace hr
