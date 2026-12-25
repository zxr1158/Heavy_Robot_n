/* SPDX-License-Identifier: Apache-2.0 */

/*
 * Read-only HTTP/SSE telemetry. Binds to 127.0.0.1 so process data never
 * leaves the machine. JSON is decoded through the product profiles.
 */

#ifndef HEAVY_ROBOT_TELEMETRY_H_
#define HEAVY_ROBOT_TELEMETRY_H_

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>

#include "heavy_robot/runtime/snapshot.h"
#include "heavy_robot/ethercat/topology.h"

namespace hr {

class TelemetryServer {
public:
	struct Config {
		std::uint16_t port = 0U;
		unsigned int period_ms = 0U; /* SSE update period */
		unsigned int cycle_us = 0U;  /* reported to the page */
		const SlaveInstance* instances = nullptr;
		std::size_t slave_count = 0U;
		SnapshotFn snapshot = nullptr;
		/*
		 * Optional relative vision increment sinks for POST /api/vision.
		 * valid=false clears the takeover (vision hands the axis back to the
		 * stick). When a requested axis has no sink the route reports 503.
		 */
		void (*vision_yaw)(void* context, float yaw_rad, bool valid) =
			nullptr;
		void (*vision_pitch)(void* context, float pitch_rad, bool valid) =
			nullptr;
		void* context = nullptr;
	};

	TelemetryServer() = default;
	~TelemetryServer();

	TelemetryServer(const TelemetryServer&) = delete;
	TelemetryServer& operator=(const TelemetryServer&) = delete;

	/*
	 * GET /            dashboard
	 * GET /api/state   one JSON snapshot
	 * GET /api/events  server-sent events, one JSON snapshot per period
	 * POST /api/vision?yaw=<rad>&pitch=<rad>
	 *                  send relative yaw/pitch increments (either or both)
	 * POST /api/vision?clear=1
	 *                  clear vision takeover on both axes
	 */
	bool Start(const Config& config, std::string& error);
	void Stop();

private:
	struct Client {
		TelemetryServer* server = nullptr;
		int fd = -1;
	};

	static void* AcceptMain(void* context);
	static void* ClientMain(void* context);
	static std::string_view DashboardHtml();

	void AcceptLoop();
	void HandleClient(int fd);
	void ServeEvents(int fd);
	void ReleaseClient();

	std::string BuildJson(const MasterSnapshot& snapshot) const;
	void AppendBlocks(std::string& out, const SlaveInstance& instance,
			  const SlaveSnapshot& snapshot) const;

	Config config_{};
	int listen_fd_ = -1;
	std::atomic<bool> stop_{false};
	std::thread accept_thread_;

	std::mutex clients_mutex_;
	std::condition_variable clients_gone_;
	unsigned int clients_ = 0U;
};

} // namespace hr

#endif // HEAVY_ROBOT_TELEMETRY_H_
