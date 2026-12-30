/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/diagnostics/telemetry.h"

#include <algorithm>
#include <arpa/inet.h>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <new>
#include <poll.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <thread>
#include <unistd.h>

#include "heavy_robot/ethercat/profile.h"

namespace {

constexpr unsigned int kMaxClients = 8U;
constexpr std::size_t kRequestBytes = 4096U;
constexpr double kRadToDeg = 57.29577951308232;

const char* AlStateName(unsigned int state)
{
	switch (state) {
	case 1U:
		return "INIT";
	case 2U:
		return "PREOP";
	case 4U:
		return "SAFEOP";
	case 8U:
		return "OP";
	default:
		return "?";
	}
}

const char* WcStateName(unsigned int state)
{
	static const char* const names[] = {"ZERO", "INCOMPLETE", "COMPLETE"};

	return state < 3U ? names[state] : "?";
}

double FiniteOrZero(float value)
{
	return std::isfinite(value) ? static_cast<double>(value) : 0.0;
}

void AppendFmt(std::string& out, const char* format, ...)
{
	char buffer[1024];
	va_list arguments;

	va_start(arguments, format);
	const int written = std::vsnprintf(buffer, sizeof(buffer), format,
					   arguments);
	va_end(arguments);
	if (written > 0) {
		const std::size_t length = std::min<std::size_t>(
			static_cast<std::size_t>(written),
			sizeof(buffer) - 1U);
		out.append(buffer, length);
	}
}

void AppendGantry(std::string& out, const hr::GantryStatus& g)
{
	AppendFmt(out, ",{\"kind\":\"gantry\",\"state\":\"%s\",\"phase\":\"%s\",\"fault\":\"%s\","
		  "\"configured\":%u,\"zeroed\":%u,\"owns_axes\":%u,\"output_allowed\":%u,"
		  "\"sync_mm\":%.6g,\"fault_sync_mm\":%.6g,\"fault_pos_err_mm\":%.6g,"
		  "\"fault_vel_mm_s\":%.6g,\"feedback_mask\":%u,\"result\":\"%s\"",
		  GantryStateName(g.state), GantryPhaseName(g.phase), GantryFaultName(g.fault),
		  unsigned(g.configured), unsigned(g.zeroed), unsigned(g.OwnsAxes()), unsigned(g.CanOutput()),
		  FiniteOrZero(g.sync_error_mm), FiniteOrZero(g.fault_sync_error_mm),
		  FiniteOrZero(g.fault_position_error_mm), FiniteOrZero(g.fault_velocity_mm_s),
		  g.feedback_mask, g.request_result);
	const auto append_axes = [&](const char* name, const auto& values) {
		AppendFmt(out, ",\"%s\":[", name);
		for (std::size_t i = 0; i < values.size(); ++i) {
			AppendFmt(out, "%s%.6g", i ? "," : "", FiniteOrZero(values[i]));
		}
		out += "]";
	};
	append_axes("position_mm", g.position_mm);
	append_axes("velocity_mm_s", g.velocity_mm_s);
	out += "}";
}

int SendAll(int fd, const char* data, std::size_t length)
{
	while (length > 0U) {
		const ssize_t sent = send(fd, data, length, MSG_NOSIGNAL);

		if (sent < 0) {
			if (errno == EINTR) {
				continue;
			}
			return -1;
		}
		if (sent == 0) {
			return -1;
		}
		data += sent;
		length -= static_cast<std::size_t>(sent);
	}
	return 0;
}

void SendResponse(int fd, const char* status, const char* content_type,
		  const char* body, std::size_t length)
{
	char header[256];
	const int written = std::snprintf(
		header, sizeof(header),
		"HTTP/1.1 %s\r\n"
		"Content-Type: %s\r\n"
		"Content-Length: %zu\r\n"
		"Cache-Control: no-store\r\n"
		"Connection: close\r\n\r\n",
		status, content_type, length);

	if (written > 0 &&
	    SendAll(fd, header, static_cast<std::size_t>(written)) == 0) {
		SendAll(fd, body, length);
	}
}

void SendText(int fd, const char* status, const char* text)
{
	SendResponse(fd, status, "text/plain; charset=utf-8", text,
		     std::strlen(text));
}

int ReadRequest(int fd, char* buffer, std::size_t size)
{
	std::size_t used = 0U;

	while (used + 1U < size) {
		const ssize_t received = recv(fd, buffer + used,
					      size - 1U - used, 0);

		if (received < 0) {
			if (errno == EINTR) {
				continue;
			}
			return -1;
		}
		if (received == 0) {
			return -1;
		}
		used += static_cast<std::size_t>(received);
		buffer[used] = '\0';
		if (std::strstr(buffer, "\r\n\r\n") != nullptr ||
		    std::strstr(buffer, "\n\n") != nullptr) {
			return 0;
		}
	}
	return -1;
}

/* True when `query` contains key, either bare or with a value. */
bool QueryHasKey(const char* query, const char* key)
{
	if (query == nullptr) {
		return false;
	}
	const std::size_t length = std::strlen(key);

	for (const char* token = query; token != nullptr;) {
		if (std::strncmp(token, key, length) == 0 &&
		    (token[length] == '\0' || token[length] == '=' ||
		     token[length] == '&')) {
			return true;
		}
		token = std::strchr(token, '&');
		if (token != nullptr) {
			++token;
		}
	}
	return false;
}

bool QueryFloat(const char* query, const char* key, float& value)
{
	if (query == nullptr) {
		return false;
	}
	const std::size_t length = std::strlen(key);

	for (const char* token = query; token != nullptr;) {
		if (std::strncmp(token, key, length) == 0 &&
		    token[length] == '=') {
			const char* text = token + length + 1U;
			char* end = nullptr;
			const float parsed = std::strtof(text, &end);
			if (end == text ||
			    (*end != '\0' && *end != '&') ||
			    !std::isfinite(parsed)) {
				return false;
			}
			value = parsed;
			return true;
		}
		token = std::strchr(token, '&');
		if (token != nullptr) {
			++token;
		}
	}
	return false;
}

} // namespace

namespace hr {

TelemetryServer::~TelemetryServer()
{
	Stop();
}

bool TelemetryServer::Start(const Config& config, std::string& error)
{
	if (config.snapshot == nullptr || config.instances == nullptr ||
	    config.port == 0U || config.period_ms == 0U ||
	    config.slave_count == 0U || config.slave_count > kMaxSlaves) {
		error = "invalid telemetry configuration";
		return false;
	}
	config_ = config;
	stop_.store(false);
	clients_ = 0U;

	listen_fd_ = socket(AF_INET, SOCK_STREAM, 0);
	if (listen_fd_ < 0) {
		error = std::string("socket: ") + std::strerror(errno);
		return false;
	}
	const int one = 1;
	setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

	struct sockaddr_in address {};
	address.sin_family = AF_INET;
	address.sin_port = htons(config.port);
	address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);

	if (bind(listen_fd_, reinterpret_cast<struct sockaddr*>(&address),
		 sizeof(address)) != 0) {
		error = "cannot bind 127.0.0.1:" + std::to_string(config.port) +
			": " + std::strerror(errno);
		close(listen_fd_);
		listen_fd_ = -1;
		return false;
	}
	if (listen(listen_fd_, 8) != 0) {
		error = "cannot listen on 127.0.0.1:" +
			std::to_string(config.port) + ": " +
			std::strerror(errno);
		close(listen_fd_);
		listen_fd_ = -1;
		return false;
	}

	try {
		accept_thread_ =
			std::thread(&TelemetryServer::AcceptMain, this);
	} catch (const std::exception& exception) {
		error = std::string("cannot start telemetry thread: ") +
			exception.what();
		close(listen_fd_);
		listen_fd_ = -1;
		return false;
	}
	return true;
}

void TelemetryServer::Stop()
{
	if (listen_fd_ < 0) {
		return;
	}
	stop_.store(true);
	if (accept_thread_.joinable()) {
		accept_thread_.join();
	}
	{
		std::unique_lock<std::mutex> lock(clients_mutex_);
		clients_gone_.wait(lock, [this] { return clients_ == 0U; });
	}
	close(listen_fd_);
	listen_fd_ = -1;
}

void* TelemetryServer::AcceptMain(void* context)
{
	static_cast<TelemetryServer*>(context)->AcceptLoop();
	return nullptr;
}

void TelemetryServer::AcceptLoop()
{
	struct pollfd poll_fd {
		listen_fd_, POLLIN, 0
	};

	while (!stop_.load(std::memory_order_relaxed)) {
		const int ready = poll(&poll_fd, 1, 200);

		if (ready < 0) {
			if (errno == EINTR) {
				continue;
			}
			break;
		}
		if (ready == 0) {
			continue;
		}
		const int fd = accept(listen_fd_, nullptr, nullptr);
		if (fd < 0) {
			continue;
		}

		bool full;
		{
			std::lock_guard<std::mutex> lock(clients_mutex_);
			full = clients_ >= kMaxClients;
			if (!full) {
				++clients_;
			}
		}
		if (full) {
			close(fd);
			continue;
		}

		Client* client = new (std::nothrow) Client{this, fd};
		bool started = false;

		if (client != nullptr) {
			try {
				std::thread(&TelemetryServer::ClientMain, client)
					.detach();
				started = true;
			} catch (const std::exception&) {
				delete client;
			}
		}
		if (!started) {
			close(fd);
			ReleaseClient();
		}
	}
}

void* TelemetryServer::ClientMain(void* context)
{
	Client* client = static_cast<Client*>(context);
	TelemetryServer* server = client->server;
	const int fd = client->fd;

	delete client;

	struct timeval timeout {
		1, 0
	};
	setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
	setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout));

	server->HandleClient(fd);
	close(fd);
	server->ReleaseClient();
	return nullptr;
}

void TelemetryServer::ReleaseClient()
{
	std::lock_guard<std::mutex> lock(clients_mutex_);

	if (--clients_ == 0U) {
		clients_gone_.notify_all();
	}
}

void TelemetryServer::HandleClient(int fd)
{
	char request[kRequestBytes];
	char method[8];
	char target[512];
	const int one = 1;

	setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
	if (ReadRequest(fd, request, sizeof(request)) != 0) {
		return;
	}
	if (std::sscanf(request, "%7s %511s", method, target) != 2) {
		SendText(fd, "400 Bad Request", "bad request\n");
		return;
	}
	char* query = std::strchr(target, '?');
	const char* params = nullptr;
	if (query != nullptr) {
		*query = '\0';
		params = query + 1;
	}

	if (std::strcmp(method, "POST") == 0) {
		if (std::strcmp(target, "/api/vision") == 0) {
			if (config_.vision_yaw == nullptr &&
			    config_.vision_pitch == nullptr) {
				SendText(fd, "503 Service Unavailable",
					 "vision target unavailable\n");
			} else if (QueryHasKey(params, "clear")) {
				if (config_.vision_yaw != nullptr) {
					config_.vision_yaw(config_.context, 0.0F,
							   false);
				}
				if (config_.vision_pitch != nullptr) {
					config_.vision_pitch(config_.context, 0.0F,
							     false);
				}
				SendText(fd, "200 OK", "cleared\n");
			} else {
				const bool has_yaw = QueryHasKey(params, "yaw");
				const bool has_pitch = QueryHasKey(params, "pitch");
				float yaw = 0.0F;
				float pitch = 0.0F;
				if ((!has_yaw && !has_pitch) ||
				    (has_yaw && !QueryFloat(params, "yaw", yaw)) ||
				    (has_pitch &&
				     !QueryFloat(params, "pitch", pitch))) {
					SendText(fd, "400 Bad Request",
						 "expected yaw=<float>, pitch=<float>, or clear=1\n");
				} else if ((has_yaw &&
					    config_.vision_yaw == nullptr) ||
					   (has_pitch &&
					    config_.vision_pitch == nullptr)) {
					SendText(fd, "503 Service Unavailable",
						 "vision target unavailable\n");
				} else {
					if (has_yaw) {
						config_.vision_yaw(config_.context,
								   yaw, true);
					}
					if (has_pitch) {
						config_.vision_pitch(config_.context,
								     pitch,
								     true);
					}
					SendText(fd, "200 OK", "ok\n");
				}
			}
		} else {
			SendText(fd, "404 Not Found", "not found\n");
		}
		return;
	}
	if (std::strcmp(method, "GET") != 0) {
		SendText(fd, "405 Method Not Allowed",
			 "only GET and POST are supported\n");
		return;
	}

	if (std::strcmp(target, "/") == 0 ||
	    std::strcmp(target, "/index.html") == 0) {
		const std::string_view page = DashboardHtml();
		SendResponse(fd, "200 OK", "text/html; charset=utf-8", page.data(), page.size());
	} else if (std::strcmp(target, "/api/state") == 0) {
		MasterSnapshot snapshot;

		config_.snapshot(config_.context, snapshot);
		const std::string json = BuildJson(snapshot);
		SendResponse(fd, "200 OK", "application/json", json.data(),
			     json.size());
	} else if (std::strcmp(target, "/api/events") == 0) {
		ServeEvents(fd);
	} else {
		SendText(fd, "404 Not Found", "not found\n");
	}
}

void TelemetryServer::ServeEvents(int fd)
{
	static const char header[] =
		"HTTP/1.1 200 OK\r\n"
		"Content-Type: text/event-stream\r\n"
		"Cache-Control: no-store\r\n"
		"Connection: keep-alive\r\n"
		"X-Accel-Buffering: no\r\n\r\n";

	if (SendAll(fd, header, sizeof(header) - 1U) != 0) {
		return;
	}
	using Clock = std::chrono::steady_clock;
	const auto period = std::chrono::milliseconds(config_.period_ms);
	auto next = Clock::now();
	while (!stop_.load(std::memory_order_relaxed)) {
		MasterSnapshot snapshot;
		config_.snapshot(config_.context, snapshot);
		std::string event = "data: ";
		event += BuildJson(snapshot);
		event += "\n\n";
		if (SendAll(fd, event.data(), event.size()) != 0) {
			break;
		}
		// Skip missed updates if a slow client blocks the send.
		next += period;
		const auto now = Clock::now();
		if (next <= now) {
			next += ((now - next) / period + 1) * period;
		}
		std::this_thread::sleep_until(next);
	}
}

std::string TelemetryServer::BuildJson(
	const MasterSnapshot& snapshot) const
{
	std::string out;
	out.reserve(256U + config_.slave_count * 2048U);

	AppendFmt(out, "{\"cycle_us\":%u,\"slave_count\":%zu,\"slaves\":[",
		  config_.cycle_us, config_.slave_count);

	for (std::size_t s = 0U; s < config_.slave_count; ++s) {
		const SlaveInstance& instance = config_.instances[s];
		const SlaveSnapshot& state = snapshot.slaves[s];

		if (s != 0U) {
			out += ',';
		}
		out += "{\"name\":\"";
		out += instance.name;
		AppendFmt(out,
			  "\",\"motor_count\":%u,\"valid\":%u,\"link\":",
			  state.motor_count, state.valid ? 1U : 0U);
		AppendFmt(
			out,
			"{\"up\":%u,\"slaves\":%u,\"al_code\":%u,\"al\":\"%s\","
			"\"wc_code\":%u,\"wc\":\"%s\",\"counter\":%u,"
			"\"overruns\":%lu,\"jitter_us\":%lu}",
			state.link.link_up, state.link.slaves,
			state.link.al_state, AlStateName(state.link.al_state),
			state.link.wc_state, WcStateName(state.link.wc_state),
			state.link.working_counter, state.link.overruns,
			state.link.max_jitter_us);
		out += ",\"blocks\":[";
		AppendBlocks(out, instance, state);
		if (instance.kind == BoardKind::Launcher) {
			const auto& h = state.head_handshake;
			AppendFmt(out, ",{\"kind\":\"head_handshake\",\"confirmed\":%u,\"active\":%u,"
				  "\"can_active\":%u,\"uart_requests\":%u,\"can_replies\":%u,\"heartbeat_online\":%u,"
				  "\"heartbeat_hz\":%.2f,\"heartbeat_age_ms\":%.2f,\"heartbeat_count\":%llu}",
				  h.confirmed ? 1U : 0U, h.active ? 1U : 0U, h.can_active ? 1U : 0U,
				  h.uart_requests, h.can_replies,
				  h.heartbeat_online ? 1U : 0U, h.heartbeat_hz, h.heartbeat_age_ms,
				  static_cast<unsigned long long>(h.heartbeat_count));
		}
		if (instance.kind == BoardKind::Robot) {
			AppendGantry(out, snapshot.gantry);
			const auto mode = state.state.head_control;
			AppendFmt(out, ",{\"kind\":\"latch\",\"mode\":\"%s\",\"state\":\"%s\",\"fault\":\"%s\"}",
				  mode == HeadControl::Slide ? "Slide" :
				  mode == HeadControl::Gimbal ? "Gimbal" : "Waiting",
				  LatchStateName(snapshot.latch.state), LatchFaultName(snapshot.latch.fault));
		}
		out += "]";
		/*
		 * The gates behind the motor block. "cmd" tells what the master
		 * wrote; these tell why it wrote zero.
		 */
		AppendFmt(
			out,
			",\"control\":{\"enabled\":%u,\"active\":%u,"
			"\"armed\":%u,\"operational\":%u,\"link_up\":%u,"
			"\"robot_enabled\":%u,\"remote_valid\":%u,"
			"\"left_switch\":%u,\"gimbal_torque\":%.6g,"
			"\"vision_active\":%u,\"vision_mode\":%d,\"target_rad\":%.6g,"
			"\"vision_target_rad\":%.6g,"
			"\"trigger_timeout\":%u,\"trigger_fault\":%u,"
			"\"wheel_rpm\":[%.6g,%.6g,%.6g,%.6g],"
			"\"wheel_current\":[%.6g,%.6g,%.6g,%.6g]}",
			state.control.enabled ? 1U : 0U,
			state.control.active ? 1U : 0U,
			state.control.armed ? 1U : 0U,
			state.control.operational ? 1U : 0U,
			state.control.link_up ? 1U : 0U,
			state.control.robot_enabled ? 1U : 0U,
			state.control.remote_valid ? 1U : 0U,
			state.control.left_switch,
			FiniteOrZero(state.control.gimbal_torque_nm),
			state.control.vision_active ? 1U : 0U,
			static_cast<int>(state.control.vision_mode),
			FiniteOrZero(state.control.target_rad),
			FiniteOrZero(state.control.vision_target_rad),
			state.control.trigger_timeout ? 1U : 0U,
			state.control.trigger_fault ? 1U : 0U,
			FiniteOrZero(state.control.wheel_rpm[0]),
			FiniteOrZero(state.control.wheel_rpm[1]),
			FiniteOrZero(state.control.wheel_rpm[2]),
			FiniteOrZero(state.control.wheel_rpm[3]),
			FiniteOrZero(state.control.current_a[0]),
			FiniteOrZero(state.control.current_a[1]),
			FiniteOrZero(state.control.current_a[2]),
			FiniteOrZero(state.control.current_a[3]));
		out += "}";
	}
	out += "]}";
	return out;
}

void TelemetryServer::AppendBlocks(std::string& out,
				   const SlaveInstance& instance,
				   const SlaveSnapshot& snapshot) const
{
	const RobotState& state = snapshot.state;
	const gateway::GatewayLink::Status& gw = snapshot.gateway;
	bool first = true;
	const char* prefix = "";

	/* Header: snapshot identity and the gates the page renders as pills. */
	AppendFmt(out,
		  "%s{\"kind\":\"header\",\"seq\":%u,\"rx_seq\":%u,"
		  "\"time_ms\":%u,\"flags\":0,\"cmd_valid\":%u,"
		  "\"robot_enabled\":%u,\"imu_valid\":%u,\"fresh\":%u,"
		  "\"can_ready\":%u,\"age_ms\":%.3f}",
		  prefix, gw.seq, gw.command_seq, gw.time_ms,
		  gw.fresh && gw.command_valid ? 1U : 0U,
		  state.robot_enabled ? 1U : 0U, state.imu.valid ? 1U : 0U,
		  gw.fresh ? 1U : 0U, static_cast<unsigned int>(gw.can_ready),
		  static_cast<double>(gw.age_ns) * 1e-6);
	first = false;

	/* Motors: decoded feedback next to the requested command. */
	const std::size_t count = std::min<std::size_t>(
		snapshot.motor_count,
		std::min<std::size_t>(state.joint_count, kMaxJoints));

	AppendFmt(out, "%s{\"kind\":\"motors\",\"count\":%zu,\"items\":[",
		  first ? "" : ",", count);
	first = false;
	for (std::size_t i = 0U; i < count; ++i) {
		const JointState& joint = state.joints[i];
		const CanTiming& timing = snapshot.timing[i];
		const char* name = i < instance.motor_name_count ? instance.motor_names[i] : nullptr;
		const bool current_slot =
			instance.motor_roles != nullptr &&
			i < instance.motor_role_count &&
			RoleUsesCurrent(instance.motor_roles[i]);
		const float commanded =
			i < snapshot.output.command.size()
				? FiniteOrZero(snapshot.output.command[i])
				: 0.0F;
		char fallback[32];

		if (name == nullptr) {
			std::snprintf(fallback, sizeof(fallback), "M%zu", i);
			name = fallback;
		}
		AppendFmt(
			out,
			"%s{\"i\":%zu,\"name\":\"%s\","
			"\"unit\":\"%s\","
			"\"pos\":%.6g,\"vel\":%.6g,"
			"\"cmd\":%.6g,\"tor\":%.6g,"
			"\"total\":%.6g,"
			"\"rx\":%u,\"valid\":%u",
			i == 0U ? "" : ",", i, name,
			current_slot ? "A" : "N*m",
			FiniteOrZero(joint.pos_rad),
			FiniteOrZero(joint.vel_rad_s), commanded,
			FiniteOrZero(joint.torque_nm),
			FiniteOrZero(joint.pos_total_rad),
			static_cast<unsigned int>(joint.sample_count),
			joint.valid ? 1U : 0U);
		if (i < instance.binding_count && instance.bindings[i].slot == i &&
		    instance.bindings[i].protocol == gateway::MotorProtocol::DmMit) {
			const auto& binding = instance.bindings[i];
			const auto ch = binding.channel;
			if (joint.sample_count)
				AppendFmt(out, ",\"dm_header\":%u,\"dm_raw\":%u",
					  static_cast<unsigned>(joint.dm_header),
					  static_cast<unsigned>(joint.dm_torque_raw));
			const auto& pdo = snapshot.jog_pdo;
			if (pdo.seq && ch < wire::kCanChannels) {
				AppendFmt(out, ",\"pdo_seq\":%u,\"drops\":%u", pdo.seq, gw.tx_dropped[ch]);
				for (unsigned n = 0; n < pdo.can_count[ch] && n < wire::kCanSlots; ++n) {
					const auto& rec = pdo.can[ch][n];
					if (rec.id != binding.control_id || rec.flags || rec.dlc != 8) continue;
					AppendFmt(out, ",\"pdo_tail\":%u", (rec.data[6] << 8U) | unsigned(rec.data[7]));
					break;
				}
			}
		}
		const bool friction_slot =
			instance.motor_roles != nullptr &&
			i < instance.motor_role_count &&
			instance.motor_roles[i] == MotorRole::FrictionWheel;
		if (friction_slot) {
			if (i < snapshot.output.filtered_vel_valid.size() &&
			    snapshot.output.filtered_vel_valid.test(i) &&
			    i < snapshot.output.filtered_vel_rad_s.size()) {
				AppendFmt(out, ",\"filtered_vel\":%.6g",
					  FiniteOrZero(snapshot.output.filtered_vel_rad_s[i]));
			} else {
				out += ",\"filtered_vel\":null";
			}
		}
		AppendFmt(
			out,
			",\"can\":{\"n\":%llu,\"dt_us\":%llu,"
			"\"avg_us\":%llu,\"step_us\":%llu,"
			"\"min_us\":%llu,\"max_us\":%llu,"
			"\"multi\":%llu,\"idle_max\":%llu}}",
			static_cast<unsigned long long>(timing.updates),
			static_cast<unsigned long long>(
				timing.last_interval_ns / 1000ULL),
			static_cast<unsigned long long>(timing.MeanNs() /
							1000ULL),
			static_cast<unsigned long long>(timing.StepNs() /
							1000ULL),
			static_cast<unsigned long long>(timing.min_ns / 1000ULL),
			static_cast<unsigned long long>(timing.max_ns / 1000ULL),
			static_cast<unsigned long long>(timing.multi_updates),
			static_cast<unsigned long long>(
				timing.max_idle_cycles));
	}
	out += "]}";

	/* Remote sticks and switches, decoded from the DR16 frame. */
	AppendFmt(out, ",{\"kind\":\"gimbal\",\"yaw\":%.6g}",
		  FiniteOrZero(state.remote.gimbal_yaw));
	AppendFmt(out,
		  ",{\"kind\":\"chassis\",\"x\":%.6g,\"y\":%.6g,"
		  "\"z\":%.6g}",
		  FiniteOrZero(state.remote.chassis_x),
		  FiniteOrZero(state.remote.chassis_y),
		  FiniteOrZero(state.remote.chassis_z));
	if (state.remote.valid) {
		AppendFmt(out,
			  ",{\"kind\":\"remote_stick\",\"wheel_raw\":%u,\"left_y_raw\":%u,"
			  "\"left_y\":%.6g}",
			  static_cast<unsigned int>(state.remote.wheel_raw),
			  static_cast<unsigned int>(state.remote.left_y_raw),
			  FiniteOrZero(state.remote.left_y));
	} else {
		out += ",{\"kind\":\"remote_stick\",\"wheel_raw\":null,\"left_y_raw\":null,"
		       "\"left_y\":null}";
	}
	AppendFmt(out,
		  ",{\"kind\":\"remote_switch\",\"left\":%u,"
		  "\"right\":%u,\"stop\":%u,\"valid\":%u}",
		  state.remote.left_switch, state.remote.stop_switch,
		  state.remote.stop ? 1U : 0U,
		  state.remote.valid ? 1U : 0U);

	/*
	 * Attitude, computed by the master's ESKF from the raw IMU sample.
	 * Two decimals on the wire, in both radians and degrees; the page uses
	 * the degree fields so its display is not quantised by the radian
	 * rounding.
	 */
	const double roll = FiniteOrZero(state.imu.roll_rad);
	const double pitch = FiniteOrZero(state.imu.pitch_rad);
	const double yaw = FiniteOrZero(state.imu.yaw_rad);
	const double yaw_rate = FiniteOrZero(state.imu.yaw_rate_rad_s);
	AppendFmt(out,
		  ",{\"kind\":\"imu\",\"roll\":%.2f,"
		  "\"pitch\":%.2f,\"yaw\":%.2f,"
		  "\"roll_deg\":%.2f,\"pitch_deg\":%.2f,"
		  "\"yaw_deg\":%.2f,\"yaw_rate\":%.6g,\"sample_age_ms\":%.3f}",
		  roll, pitch, yaw, roll * kRadToDeg, pitch * kRadToDeg,
		  yaw * kRadToDeg, yaw_rate, FiniteOrZero(state.imu.sample_age_ms));
}

} // namespace hr
