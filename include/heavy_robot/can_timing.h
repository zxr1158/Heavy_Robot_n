/* SPDX-License-Identifier: Apache-2.0 */

/*
 * One motor's CAN update timing, measured at master cycle boundaries.
 *
 * The slave bumps ecat_motor_state.rx_count when a CAN response has been
 * received and its state written into the ESC. The master can only see that
 * change when it polls, so every interval is quantized to the PDO cycle and
 * carries the cyclic thread's wake-up jitter.
 */

#ifndef HEAVY_ROBOT_CAN_TIMING_H_
#define HEAVY_ROBOT_CAN_TIMING_H_

#include <cstdint>

namespace hr {

struct CanTiming {
	std::uint32_t last_count = 0U;
	std::uint64_t last_ns = 0U;
	std::uint64_t last_interval_ns = 0U;
	std::uint64_t sum_ns = 0U;
	std::uint64_t sum_advanced = 0U;
	std::uint64_t min_ns = 0U;
	std::uint64_t max_ns = 0U;
	std::uint64_t updates = 0U;
	std::uint64_t multi_updates = 0U;
	std::uint64_t idle_cycles = 0U;
	std::uint64_t max_idle_cycles = 0U;
	bool seen = false;

	void Sample(std::uint32_t rx_count, std::uint64_t now_ns)
	{
		if (!seen) {
			seen = true;
			last_count = rx_count;
			last_ns = now_ns;
			return;
		}
		if (rx_count == last_count) {
			++idle_cycles;
			if (idle_cycles > max_idle_cycles) {
				max_idle_cycles = idle_cycles;
			}
			return;
		}
		if (static_cast<std::int32_t>(rx_count - last_count) < 0) {
			/* Slave rebooted and its counter restarted; drop the interval. */
			last_count = rx_count;
			last_ns = now_ns;
			idle_cycles = 0U;
			return;
		}

		const std::uint32_t advanced = rx_count - last_count;
		const std::uint64_t interval_ns = now_ns - last_ns;

		last_count = rx_count;
		last_ns = now_ns;
		last_interval_ns = interval_ns;
		++updates;
		if (advanced > 1U) {
			++multi_updates;
		}
		sum_ns += interval_ns;
		sum_advanced += advanced;
		if (updates == 1U || interval_ns < min_ns) {
			min_ns = interval_ns;
		}
		if (interval_ns > max_ns) {
			max_ns = interval_ns;
		}
		idle_cycles = 0U;
	}

	std::uint64_t MeanNs() const
	{
		return updates == 0U ? 0U : sum_ns / updates;
	}

	/*
	 * Average time per rx_count step across all observed intervals. Unlike
	 * the mean interval, this stays meaningful when several CAN responses
	 * arrive between two polls.
	 */
	std::uint64_t StepNs() const
	{
		return sum_advanced == 0U ? 0U : sum_ns / sum_advanced;
	}
};

} // namespace hr

#endif // HEAVY_ROBOT_CAN_TIMING_H_
