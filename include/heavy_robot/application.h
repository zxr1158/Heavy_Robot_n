/* SPDX-License-Identifier: Apache-2.0 */

/*
 * Application orchestrator: owns the master, the shared state, the three
 * workers and the console. This is the only place that knows about every
 * module; the modules themselves only face their own interfaces.
 */

#ifndef HEAVY_ROBOT_APPLICATION_H_
#define HEAVY_ROBOT_APPLICATION_H_

#include <atomic>
#include <fstream>
#include <memory>

#include "heavy_robot/can_capture.h"
#include "heavy_robot/config.h"
#include "heavy_robot/cyclic_worker.h"
#include "heavy_robot/ethercat_master.h"
#include "heavy_robot/print_worker.h"
#include "heavy_robot/shared_state.h"
#include "heavy_robot/telemetry.h"

namespace ipc {
class Mailbox;
}

namespace hr {

class Application {
public:
	explicit Application(const Options& options);
	~Application();

	Application(const Application&) = delete;
	Application& operator=(const Application&) = delete;

	int Run();

private:
	static void HandleSignal(int signal_number);
	static void SnapshotCallback(void* context, MasterSnapshot& snapshot);
	static void VisionYawCallback(void* context, float yaw_rad, bool valid);
	static void VisionPitchCallback(void* context, float pitch_rad,
					bool valid);

	void SeedZeroCommands();
	void ConsoleLoop();

	/*
	 * Waits until every configured slave reports OP. Returns false on
	 * timeout or when a stop signal arrives. This is the startup gate:
	 * without real slaves the application refuses to run.
	 */
	bool WaitForOperational(unsigned int timeout_ms);

	Options options_;
	EcatMaster master_;
	SharedState shared_;
	CaptureManager captures_;

	std::atomic<bool> stop_requested_{false};
	std::atomic<bool> print_enabled_{true};
	/*
	 * On from startup: the loop still needs the slave to report ROBOT_ENABLED
	 * and one zero command before it moves anything. Read by the printer,
	 * written by the console through CyclicWorker.
	 */
	std::atomic<bool> control_enabled_{true};

	CyclicWorker cyclic_;
	std::ofstream status_log_;
	std::ostream& status_output_;
	PrintWorker printer_;
	TelemetryServer telemetry_;
	/* Shared memory with the vision process; null when setup failed. */
	std::unique_ptr<ipc::Mailbox> vision_mailbox_;

	static std::atomic<bool>* stop_signal_target_;
};

} // namespace hr

#endif // HEAVY_ROBOT_APPLICATION_H_
