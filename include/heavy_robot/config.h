/* SPDX-License-Identifier: Apache-2.0 */

#ifndef HEAVY_ROBOT_CONFIG_H_
#define HEAVY_ROBOT_CONFIG_H_

#include <cstdint>
#include <string>

#include "heavy_robot/process_data.h"

namespace hr {

/*
 * Console limits. The wire carries one float per motor, so the bound depends
 * on the slot: MIT slots are torque in N*m, C620 slots are current in A.
 */
struct Limits {
	float torque_nm = 20.0F; /* CubeMars rear lifts cap here without -t */
	float current_a = 20.0F; /* C620_CURRENT_LIMIT_A in the firmware */
};

struct Options {
	bool unsynced_slide = false;
	unsigned head_test_slot = 0; // -J M2, M3, M11 or M13, zero selects normal operation
	unsigned int cycle_us = 800U;
	/* 0..kMaxMotorSlots; each board caps it at its own wired count. */
	unsigned int motor_count = static_cast<unsigned int>(wire::kMaxMotorSlots);
	unsigned int print_ms = 500U;
	std::string status_log_path; /* empty uses the console */
	int cpu = -1;
	int priority = 80;
	unsigned int web_port = 8080U;
	unsigned int web_period_ms = 10U;
	unsigned int capture_s = 120U;
	/*
	 * How many configured slaves the status printer and the telemetry page
	 * show. 0 shows every slave. The bus itself stays untouched: a hidden
	 * slave is still configured and still has to reach OP.
	 */
	unsigned int display_slaves = 0U;
	Limits limits{};
	/*
	 * True only when -t / -A were given on the command line. Without them the
	 * controllers keep their own configured caps instead of inheriting the
	 * manual-command defaults above.
	 */
	bool torque_limit_set = false;
	bool current_limit_set = false;
};

enum class ParseResult {
	Ok,
	Help,
	Error,
};

ParseResult ParseOptions(int argc, char** argv, Options& options,
			 std::string& error);
void PrintUsage(const char* program, const Options& options);

} // namespace hr

#endif // HEAVY_ROBOT_CONFIG_H_
