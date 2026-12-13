/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/print_worker.h"

#include <algorithm>
#include <array>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <mutex>
#include <ostream>

#include "heavy_robot/can_capture.h"
#include "heavy_robot/command.h"
#include "heavy_robot/ethercat_master.h"
#include "heavy_robot/shared_state.h"

namespace {

/*
 * Transitional diagnostic: dumps the raw TX process image so the master's
 * decoded values can be compared against the gateway's bytes.
 * Enabled with HR_TX_HEX=1.
 */
void PrintTxHex(std::ostream& out, const char* name, unsigned int rx_offset,
		unsigned int tx_offset, const std::uint8_t* tx,
		std::size_t bytes)
{
	char line[128];

	std::snprintf(line, sizeof(line),
		      "  [%s] rx_off=%u tx_off=%u bytes=%zu\n", name,
		      rx_offset, tx_offset, bytes);
	out << line;

	for (std::size_t off = 0U; off < bytes; off += 32U) {
		const std::size_t n = std::min<std::size_t>(32U, bytes - off);
		std::size_t used = static_cast<std::size_t>(std::snprintf(
			line, sizeof(line), "  tx+%03zu:", off));

		for (std::size_t i = 0U; i + 4U <= n; i += 4U) {
			std::uint32_t word = 0U;

			std::memcpy(&word, tx + off + i, sizeof(word));
			if (used + 10U >= sizeof(line)) {
				break;
			}
			used += static_cast<std::size_t>(std::snprintf(
				line + used, sizeof(line) - used, " %08x", word));
		}
		out << line << '\n';
	}
}

/*
 * Dumps the RX image the master wrote, so a zero command can be traced to a
 * decision rather than a lost frame. Enabled with HR_RX_HEX=1.
 */
void PrintRxHex(std::ostream& out, const char* name, unsigned int rx_offset,
		const std::uint8_t* rx, std::size_t bytes)
{
	char line[128];

	std::snprintf(line, sizeof(line), "  [%s] rx_off=%u bytes=%zu\n", name,
		      rx_offset, bytes);
	out << line;

	for (std::size_t off = 0U; off < bytes; off += 32U) {
		const std::size_t n = std::min<std::size_t>(32U, bytes - off);
		std::size_t used = static_cast<std::size_t>(
			std::snprintf(line, sizeof(line), "  rx+%03zu:", off));

		for (std::size_t i = 0U; i + 4U <= n; i += 4U) {
			std::uint32_t word = 0U;

			std::memcpy(&word, rx + off + i, sizeof(word));
			if (used + 10U >= sizeof(line)) {
				break;
			}
			used += static_cast<std::size_t>(std::snprintf(
				line + used, sizeof(line) - used, " %08x", word));
		}
		out << line << '\n';
	}
}

/* The gates that decide whether the motor command is zero or not. */
void PrintControl(std::ostream& out, const hr::ControlDebug& debug)
{
	char line[320];

	std::snprintf(
		line, sizeof(line),
		"  ctl: active=%u armed=%u op=%u link=%u robot=%u remote=%u sw=%u\n",
		debug.active ? 1U : 0U, debug.armed ? 1U : 0U,
		debug.operational ? 1U : 0U, debug.link_up ? 1U : 0U,
		debug.robot_enabled ? 1U : 0U, debug.remote_valid ? 1U : 0U,
		debug.left_switch);
	out << line;

	std::snprintf(
		line, sizeof(line),
		"  ctl: rpm=[%.0f %.0f %.0f %.0f] cmd_A=[%.2f %.2f %.2f %.2f] "
		"gimbal=%.3f\n",
		static_cast<double>(debug.wheel_rpm[0]),
		static_cast<double>(debug.wheel_rpm[1]),
		static_cast<double>(debug.wheel_rpm[2]),
		static_cast<double>(debug.wheel_rpm[3]),
		static_cast<double>(debug.current_a[0]),
		static_cast<double>(debug.current_a[1]),
		static_cast<double>(debug.current_a[2]),
		static_cast<double>(debug.current_a[3]),
		static_cast<double>(debug.gimbal_torque_nm));
	out << line;
}

} // namespace

namespace hr {

PrintWorker::PrintWorker(EcatMaster& master, SharedState& shared,
			 CaptureManager& captures, const Options& options,
			 std::atomic<bool>& stop_requested,
			 std::atomic<bool>& print_enabled,
			 const std::atomic<bool>& control_enabled, std::ostream& output)
	: master_(master),
	  shared_(shared),
	  captures_(captures),
	  options_(options),
	  stop_requested_(stop_requested),
	  print_enabled_(print_enabled),
  control_enabled_(control_enabled),
  output_(output)
{
}

PrintWorker::~PrintWorker()
{
	Join();
}

bool PrintWorker::Start()
{
	const int ret = pthread_create(&thread_, nullptr,
				       &PrintWorker::ThreadMain, this);

	if (ret != 0) {
		std::fprintf(stderr, "Cannot start the print thread: %s\n",
			     std::strerror(ret));
		return false;
	}
	started_ = true;
	return true;
}

void PrintWorker::Join()
{
	if (!started_) {
		return;
	}
	pthread_join(thread_, nullptr);
	started_ = false;
}

void* PrintWorker::ThreadMain(void* context)
{
	static_cast<PrintWorker*>(context)->Run();
	return nullptr;
}

void PrintWorker::Run()
{
	const struct timespec period {
		static_cast<time_t>(options_.print_ms / 1000U),
		static_cast<long>(options_.print_ms % 1000U) * 1000000L
	};
	const bool dump_hex = std::getenv("HR_TX_HEX") != nullptr;
	const bool dump_rx_hex = std::getenv("HR_RX_HEX") != nullptr;

	while (!stop_requested_.load(std::memory_order_relaxed)) {
		nanosleep(&period, nullptr);
		captures_.ReportPending(output_, master_, options_);
		if (!print_enabled_.load(std::memory_order_relaxed)) {
			continue;
		}

		std::array<SlaveSnapshot, kMaxSlaves> snapshots;
		std::size_t count;
		{
			std::lock_guard<std::mutex> lock(shared_.mutex);
			count = master_.slave_count();
			std::copy_n(shared_.snapshots.begin(), count,
				    snapshots.begin());
		}
		/* -d hides the rest from the display only; the bus is unchanged. */
		if (options_.display_slaves != 0U &&
		    options_.display_slaves < count) {
			count = options_.display_slaves;
		}

		const bool control_on =
			control_enabled_.load(std::memory_order_relaxed);

		for (std::size_t s = 0U; s < count; ++s) {
			command::PrintStatus(output_, master_.instance(s),
					     snapshots[s], control_on);
			if (snapshots[s].control.enabled) {
				PrintControl(output_, snapshots[s].control);
			}
			if (dump_rx_hex) {
				PrintRxHex(output_,
					   master_.instance(s).name,
					   master_.runtime(s).rx_offset,
					   snapshots[s].rx.data(),
					   snapshots[s].rx_bytes);
			}
			if (dump_hex) {
				PrintTxHex(output_, master_.instance(s).name,
					   master_.runtime(s).rx_offset,
					   master_.runtime(s).tx_offset,
					   snapshots[s].tx.data(),
					   snapshots[s].tx_bytes);
			}
		}
		output_.flush();
	}
}

} // namespace hr
