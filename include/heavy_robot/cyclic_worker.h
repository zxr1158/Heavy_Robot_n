/* SPDX-License-Identifier: Apache-2.0 */

#ifndef HEAVY_ROBOT_CYCLIC_WORKER_H_
#define HEAVY_ROBOT_CYCLIC_WORKER_H_

#include <array>
#include <atomic>
#include <memory>
#include <pthread.h>

#include "heavy_robot/config.h"
#include "heavy_robot/control/board_control.h"
#include "heavy_robot/control/control_config.h"
#include "heavy_robot/profile.h"

namespace ipc {
class Mailbox;
}

namespace hr {

class EcatMaster;
class SharedState;
class CaptureManager;
class LauncherControl;
class RobotControl;

/*
 * The realtime thread: exchanges PDOs, samples CAN counters, runs the control
 * loop when enabled and publishes snapshots. It never blocks on the shared
 * mutex (try_lock only) and never allocates or prints.
 */
class CyclicWorker {
public:
	CyclicWorker(EcatMaster& master, SharedState& shared,
		     CaptureManager& captures, const Options& options,
		     std::atomic<bool>& stop_requested,
		     const ControlConfig& control_config,
		     std::atomic<bool>& control_enabled);
	~CyclicWorker();

	CyclicWorker(const CyclicWorker&) = delete;
	CyclicWorker& operator=(const CyclicWorker&) = delete;

	bool Start();
	void Join();

	/*
	 * While enabled the control loop owns the motor commands and the console
	 * cannot override them. Disabled by default.
	 */
	void SetControlEnabled(bool enabled);
	bool ControlEnabled() const;

	/*
	 * The launcher/robot board's controller, or nullptr when that board is
	 * not configured. Valid after Start(). This is the hand-off for a vision
	 * or debug thread: SetVisionTarget() is safe to call from a non-realtime
	 * thread while this one runs the control loop.
	 */
	LauncherControl* Launcher() const;
	RobotControl* Robot() const;

	/*
	 * Optional vision shared memory (owned by Application, must outlive the
	 * cyclic thread). Call before Start(). The loop publishes yaw/pitch motor
	 * state and the IMU quaternion every cycle and feeds received incremental
	 * corrections to the controllers; lock-free, so it is safe in the realtime
	 * loop.
	 */
	void SetVisionMailbox(ipc::Mailbox* mailbox);

private:
	static void* ThreadMain(void* context);
	void Run();

	EcatMaster& master_;
	SharedState& shared_;
	CaptureManager& captures_;
	const Options& options_;
	std::atomic<bool>& stop_requested_;
	/*
	 * One controller per slave, built in Start() from the board's kind: each
	 * board drives different mechanisms, and each controller owns its own
	 * arm latch, ramps and integrators.
	 */
	std::array<std::unique_ptr<BoardControl>, kMaxSlaves> controls_;
	/* Kept so Start() can bind each loop to its board's MotorRole table. */
	ControlConfig control_config_{};
	/* Owned by the application so the status printer can show it too. */
	std::atomic<bool>& control_enabled_;
	ipc::Mailbox* vision_ = nullptr;

	pthread_t thread_{};
	bool started_ = false;
	bool realtime_ = false;
};

} // namespace hr

#endif // HEAVY_ROBOT_CYCLIC_WORKER_H_
