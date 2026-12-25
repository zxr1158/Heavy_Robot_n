/* SPDX-License-Identifier: Apache-2.0 */

/*
 * One-shot distribution of the per-motor CAN interval. The first five
 * observed intervals are discarded while the slave settles; the rest of the
 * capture window is stored, then sorted and reported by the print thread.
 */

#ifndef HEAVY_ROBOT_CAN_CAPTURE_H_
#define HEAVY_ROBOT_CAN_CAPTURE_H_

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <ostream>
#include <string>
#include <vector>

#include "heavy_robot/config/config.h"
#include "heavy_robot/ethercat/profile.h"

namespace hr {

class EcatMaster;

class IntervalCapture {
public:
	void Allocate(std::size_t capacity);
	void Record(std::uint64_t interval_ns, std::uint64_t now_ns,
		    std::uint64_t window_ns);

	bool started() const
	{
		return started_.load(std::memory_order_acquire);
	}
	bool finished() const
	{
		return finished_.load(std::memory_order_acquire);
	}
	bool reported() const { return reported_; }
	void mark_reported() { reported_ = true; }
	std::size_t count() const
	{
		return count_.load(std::memory_order_acquire);
	}
	std::uint64_t start_ns() const { return start_ns_; }

	/* Sorts and prints; the cyclic thread must not be appending. */
	void Report(std::ostream& out, const std::string& label,
		    const std::string& state);

private:
	std::vector<std::uint64_t> samples_;
	std::size_t capacity_ = 0U;
	std::atomic<std::size_t> count_{0U};
	std::uint64_t start_ns_ = 0U;
	unsigned int skipped_ = 0U;
	bool collecting_ = false;
	bool truncated_ = false;
	bool reported_ = false;
	std::atomic<bool> started_{false};
	std::atomic<bool> finished_{false};
};

class CaptureManager {
public:
	void Init(const EcatMaster& master, const Options& options);
	void Record(std::size_t slave, std::size_t motor,
		    std::uint64_t interval_ns, std::uint64_t now_ns,
		    const Options& options);
	void ReportPending(std::ostream& out, const EcatMaster& master,
			   const Options& options);
	void ReportFinal(std::ostream& out, const EcatMaster& master,
			 const Options& options);

private:
	std::array<std::array<IntervalCapture, wire::kMaxMotorSlots>,
		   kMaxSlaves>
		captures_{};
	bool enabled_ = false;
	std::uint64_t last_progress_ns_ = 0U;
};

} // namespace hr

#endif // HEAVY_ROBOT_CAN_CAPTURE_H_
