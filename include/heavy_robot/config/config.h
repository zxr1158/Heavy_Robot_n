/* SPDX-License-Identifier: Apache-2.0 */

#ifndef HEAVY_ROBOT_CONFIG_H_
#define HEAVY_ROBOT_CONFIG_H_

#include <cstdint>
#include <string>

#include "heavy_robot/ethercat/process_data.h"

namespace hr {

/*
 * Output limits. The wire carries one float per motor, so the bound depends
 * on the slot: MIT slots are torque in N*m, C620 slots are current in A.
 */
struct Limits {
	float torque_nm = 20.0F; /* CubeMars rear lifts cap here */
	float current_a = 20.0F; /* C620_CURRENT_LIMIT_A in the firmware */
};

struct Options {
	bool unsynced_slide = false;
	unsigned head_test_slot = 0; // 2, 3, 11 or 13, zero selects normal operation
	unsigned int cycle_us = 600U;
	/* 1..kMaxMotorSlots; each board caps it at its own wired count. */
	unsigned int motor_count = static_cast<unsigned int>(wire::kMaxMotorSlots);
	bool print_enabled = true;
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
	// Enable each override to apply its limit to the other controllers too.
	bool torque_limit_set = false;
	bool current_limit_set = false;
};

bool ValidOptions(const Options& options);

} // namespace hr

#endif // HEAVY_ROBOT_CONFIG_H_
