/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/diagnostics/can_capture.h"

#include <algorithm>
#include <cstdio>
#include <ctime>
#include <new>
#include <string>

#include "heavy_robot/diagnostics/status.h"
#include "heavy_robot/ethercat/ethercat_master.h"

namespace {

constexpr unsigned int kStartSample = 5U;
constexpr std::size_t kMaxSamples = 4000000U;
constexpr std::uint64_t kProgressNs = 30000000000ULL;

std::uint64_t MonotonicNs()
{
	struct timespec now {};

	clock_gettime(CLOCK_MONOTONIC, &now);
	return static_cast<std::uint64_t>(now.tv_sec) * 1000000000ULL +
	       static_cast<std::uint64_t>(now.tv_nsec);
}

/* Nearest-rank quantile; the array must be sorted. */
std::uint64_t Quantile(const std::vector<std::uint64_t>& sorted,
		       std::size_t count, std::uint64_t numerator,
		       std::uint64_t denominator)
{
	std::size_t rank = static_cast<std::size_t>(
		(static_cast<std::uint64_t>(count) * numerator +
		 denominator - 1U) /
		denominator);

	if (rank == 0U) {
		rank = 1U;
	}
	if (rank > count) {
		rank = count;
	}
	return sorted[rank - 1U];
}

std::string Label(const hr::EcatMaster& master, std::size_t slave,
		  std::size_t motor)
{
	const char* name =
		hr::status::MotorName(master.instance(slave), motor);
	std::string label = "[";
	label += master.instance(slave).name;
	label += " M";
	label += std::to_string(motor);
	label += " ";
	label += name != nullptr ? name : "-";
	label += "]";
	return label;
}

} // namespace

namespace hr {

void IntervalCapture::Allocate(std::size_t capacity)
{
	samples_.assign(capacity, 0U);
	capacity_ = capacity;
}

void IntervalCapture::Record(std::uint64_t interval_ns,
			     std::uint64_t now_ns, std::uint64_t window_ns)
{
	if (samples_.empty() ||
	    finished_.load(std::memory_order_relaxed)) {
		return;
	}
	if (!collecting_) {
		if (skipped_ + 1U < kStartSample) {
			++skipped_;
			return;
		}
		collecting_ = true;
		start_ns_ = now_ns;
		started_.store(true, std::memory_order_release);
	}
	if (now_ns - start_ns_ >= window_ns) {
		collecting_ = false;
		finished_.store(true, std::memory_order_release);
		return;
	}
	if (count_.load(std::memory_order_relaxed) < capacity_) {
		const std::size_t index =
			count_.load(std::memory_order_relaxed);
		samples_[index] = interval_ns;
		count_.store(index + 1U, std::memory_order_release);
	} else {
		truncated_ = true;
		collecting_ = false;
		finished_.store(true, std::memory_order_release);
	}
}

void IntervalCapture::Report(std::ostream& out, const std::string& label,
			     const std::string& state)
{
	reported_ = true;
	const std::size_t count = count_.load(std::memory_order_acquire);

	if (count == 0U) {
		out << label << " can last: " << state << ", no samples"
		    << (truncated_ ? " (truncated)" : "") << '\n';
		out.flush();
		return;
	}
	std::sort(samples_.begin(),
		  samples_.begin() + static_cast<std::ptrdiff_t>(count));
	out << label << " can last " << state << " samples=" << count
	    << " P50="
	    << Quantile(samples_, count, 50U, 100U) / 1000ULL
	    << "us P90="
	    << Quantile(samples_, count, 90U, 100U) / 1000ULL
	    << "us P99="
	    << Quantile(samples_, count, 99U, 100U) / 1000ULL
	    << "us P99.9="
	    << Quantile(samples_, count, 999U, 1000U) / 1000ULL
	    << "us max=" << samples_[count - 1U] / 1000ULL << "us"
	    << (truncated_ ? " (truncated)" : "") << '\n';
	out.flush();
}

void CaptureManager::Init(const EcatMaster& master, const Options& options)
{
	enabled_ = options.capture_s != 0U;
	if (!enabled_) {
		return;
	}
	const std::size_t capacity =
		static_cast<std::size_t>(options.capture_s) * 1000000U /
			options.cycle_us +
		16U;

	if (capacity > kMaxSamples) {
		std::fprintf(stderr,
			     "WARNING: CAN interval capture disabled: %zu samples per motor\n",
			     capacity);
		enabled_ = false;
		return;
	}
	try {
		for (std::size_t s = 0U; s < master.slave_count(); ++s) {
			for (std::size_t m = 0U;
			     m < master.runtime(s).motor_count; ++m) {
				captures_[s][m].Allocate(capacity);
			}
		}
	} catch (const std::bad_alloc&) {
		std::fprintf(stderr,
			     "WARNING: CAN interval capture disabled: out of memory\n");
		enabled_ = false;
	}
}

void CaptureManager::Record(std::size_t slave, std::size_t motor,
			    std::uint64_t interval_ns,
			    std::uint64_t now_ns,
			    const Options& options)
{
	if (!enabled_ || slave >= kMaxSlaves ||
	    motor >= wire::kMaxMotorSlots) {
		return;
	}
	const std::uint64_t window_ns =
		static_cast<std::uint64_t>(options.capture_s) * 1000000000ULL;

	captures_[slave][motor].Record(interval_ns, now_ns, window_ns);
}

void CaptureManager::ReportPending(std::ostream& out,
				   const EcatMaster& master,
				   const Options& options)
{
	if (!enabled_) {
		return;
	}
	const std::uint64_t now_ns = MonotonicNs();

	for (std::size_t s = 0U; s < master.slave_count(); ++s) {
		for (std::size_t m = 0U; m < master.runtime(s).motor_count;
		     ++m) {
			IntervalCapture& capture = captures_[s][m];

			if (capture.reported()) {
				continue;
			}
			if (capture.finished()) {
				const std::string state =
					"window=" +
					std::to_string(options.capture_s) + "s";
				capture.Report(out, Label(master, s, m),
					       state);
				continue;
			}
			if (capture.started() &&
			    now_ns - last_progress_ns_ >= kProgressNs) {
				last_progress_ns_ = now_ns;
				out << Label(master, s, m)
				    << " can last: collecting samples="
				    << capture.count() << '\n';
				out.flush();
			}
		}
	}
}

void CaptureManager::ReportFinal(std::ostream& out,
				 const EcatMaster& master,
				 const Options& options)
{
	if (!enabled_) {
		return;
	}
	const std::uint64_t now_ns = MonotonicNs();

	for (std::size_t s = 0U; s < master.slave_count(); ++s) {
		for (std::size_t m = 0U; m < master.runtime(s).motor_count;
		     ++m) {
			IntervalCapture& capture = captures_[s][m];

			if (capture.reported()) {
				continue;
			}
			std::string state;
			if (!capture.started()) {
				state =
					"capture never started (no rx_count changes)";
			} else if (capture.finished()) {
				state = "window=" +
					std::to_string(options.capture_s) + "s";
			} else {
				state = "window=stopped after " +
					std::to_string(
						(now_ns - capture.start_ns()) /
						1000000000ULL) +
					"s (partial)";
			}
			capture.Report(out, Label(master, s, m), state);
		}
	}
}

} // namespace hr
