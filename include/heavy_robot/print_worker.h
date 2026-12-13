/* SPDX-License-Identifier: Apache-2.0 */

#ifndef HEAVY_ROBOT_PRINT_WORKER_H_
#define HEAVY_ROBOT_PRINT_WORKER_H_

#include <atomic>
#include <iosfwd>
#include <pthread.h>

#include "heavy_robot/config.h"

namespace hr {

class EcatMaster;
class SharedState;
class CaptureManager;

/*
 * The status thread: prints one block per slave and reports the CAN capture.
 * Sorting a long capture stays here, never on the realtime thread.
 */
class PrintWorker {
public:
	PrintWorker(EcatMaster& master, SharedState& shared,
		    CaptureManager& captures, const Options& options,
		    std::atomic<bool>& stop_requested,
		    std::atomic<bool>& print_enabled,
		    const std::atomic<bool>& control_enabled, std::ostream& output);
	~PrintWorker();

	PrintWorker(const PrintWorker&) = delete;
	PrintWorker& operator=(const PrintWorker&) = delete;

	bool Start();
	void Join();

private:
	static void* ThreadMain(void* context);
	void Run();

	EcatMaster& master_;
	SharedState& shared_;
	CaptureManager& captures_;
	const Options& options_;
	std::atomic<bool>& stop_requested_;
	std::atomic<bool>& print_enabled_;
	const std::atomic<bool>& control_enabled_;
	std::ostream& output_;

	pthread_t thread_{};
	bool started_ = false;
};

} // namespace hr

#endif // HEAVY_ROBOT_PRINT_WORKER_H_
