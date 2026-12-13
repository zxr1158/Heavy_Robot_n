/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/application.h"

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <ctime>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>
#include <unistd.h>

#include <sys/mman.h>

#include "heavy_robot/command.h"
#include "heavy_robot/topology.h"

namespace {

constexpr unsigned int kAlStateOp = 8U;
constexpr unsigned int kStartupTimeoutMs = 5000U;
constexpr unsigned int kStartupPollMs = 20U;

/*
 * The chassis, gimbal and launcher use tuned limits unless overridden.
 * The gantry is also capped by the default command limits.
 */
hr::ControlConfig MakeControlConfig(const hr::Options& options)
{
	hr::ControlConfig config{};
	const float front_limit = std::min(options.limits.current_a, 20.0F);
	const float rear_limit = std::min(options.limits.torque_nm, hr::kCubeMarsRange.t_max);
	for (std::size_t i = 0; i < hr::kGantryAxes; ++i) {
		auto& axis = config.robot.gantry.axes[i];
		const float limit = i < hr::kGantryGroupAxes ? front_limit : rear_limit;
		axis.output_limit = std::min(axis.output_limit, limit);
	}

	if (options.current_limit_set && options.limits.current_a > 0.0F) {
		config.robot.wheel_current_limit_a = options.limits.current_a;
		/* C620 friction wheels take a current word as well. */
		config.launcher.friction.current_limit_a = options.limits.current_a;
	}
	if (options.torque_limit_set && options.limits.torque_nm > 0.0F) {
		config.robot.gimbal.max_torque_nm = options.limits.torque_nm;
		/* The launcher pitch is an MIT torque slot as well. */
		config.launcher.pitch.max_torque_nm = options.limits.torque_nm;
	}
	return config;
}

} // namespace

namespace hr {

std::atomic<bool>* Application::stop_signal_target_ = nullptr;

Application::Application(const Options& options)
	: options_(options),
	  master_(options_, kTopology.data(), kTopology.size()),
	  cyclic_(master_, shared_, captures_, options_, stop_requested_,
		  MakeControlConfig(options), control_enabled_),
	  status_output_(options_.status_log_path.empty() ? std::cout : status_log_),
	  printer_(master_, shared_, captures_, options_, stop_requested_,
		   print_enabled_, control_enabled_, status_output_)
{
}

Application::~Application()
{
	stop_requested_.store(true);
	telemetry_.Stop();
	printer_.Join();
	cyclic_.Join();
}

int Application::Run()
{
	std::setvbuf(stdout, nullptr, _IOLBF, 0);

	if (!options_.status_log_path.empty()) {
		status_log_.open(options_.status_log_path, std::ios::app);
		if (!status_log_) {
			std::cerr << "ERROR: cannot open status log " << options_.status_log_path << '\n';
			return EXIT_FAILURE;
		}
	}

	if (!master_.InitRuntime()) 
	{
		return EXIT_FAILURE;
	}
	captures_.Init(master_, options_);

	stop_signal_target_ = &stop_requested_;
	struct sigaction action {};
	action.sa_handler = &Application::HandleSignal;
	sigemptyset(&action.sa_mask);
	/* No SA_RESTART: the signal has to wake the blocked console read. */
	sigaction(SIGINT, &action, nullptr);
	sigaction(SIGTERM, &action, nullptr);

	if (mlockall(MCL_CURRENT | MCL_FUTURE) != 0) 
	{
		std::fprintf(stderr,"WARNING: mlockall failed; page faults may add jitter\n");
	}
	if (!master_.Configure()) {
		return EXIT_FAILURE;
	}

	/* Commands are optional: zero MIT commands flow from the first cycle. */
	SeedZeroCommands();
	std::cout << "Configured slaves: " << master_.slave_count()
		  << ", responding on bus: " << master_.RespondingSlaves()
		  << " (control loop on; \"ctl off\" hands the motors to the "
		     "console)\n";
	if (options_.capture_s != 0U) {
		std::cout << "CAN interval capture: start at interval 5, window "
			  << options_.capture_s << " s\n";
	}
	command::PrintHelp(std::cout, master_.slave_count(),
			   options_.limits);

	if (!cyclic_.Start()) {return EXIT_FAILURE;}
	if (!printer_.Start()) 
	{
		stop_requested_.store(true);
		cyclic_.Join();
		return EXIT_FAILURE;
	}

	std::cout << "Waiting for slaves to reach OP (timeout "<< kStartupTimeoutMs << " ms)...\n";
	if (!WaitForOperational(kStartupTimeoutMs))
	 {
		if (!stop_requested_.load())
	    {
			std::cerr<< "ERROR: no operational slave; refusing to run\n";
		}
		stop_requested_.store(true);
		printer_.Join();
		cyclic_.Join();
		return EXIT_FAILURE;
	}

	if (options_.web_port != 0U) {
		TelemetryServer::Config config {};

		config.port = static_cast<std::uint16_t>(options_.web_port);
		config.period_ms = options_.web_period_ms;
		config.cycle_us = options_.cycle_us;
		config.instances = kTopology.data();
		config.slave_count = master_.slave_count();
		if (options_.display_slaves != 0U &&
		    options_.display_slaves < config.slave_count) {
			config.slave_count = options_.display_slaves;
		}
		config.snapshot = &Application::SnapshotCallback;
		config.context = this;
		std::string error;
		if (!telemetry_.Start(config, error)) 
		{std::fprintf(stderr,"WARNING: telemetry disabled: %s\n", error.c_str());}
		else 
		{std::cout << "Telemetry: http://127.0.0.1:"<< options_.web_port << "/\n";}
	}

	ConsoleLoop();  
	stop_requested_.store(true);
	telemetry_.Stop();
	printer_.Join();
	cyclic_.Join();
	captures_.ReportFinal(status_output_, master_, options_);
	std::cout << "Stopped\n";
	return EXIT_SUCCESS;
}

void Application::HandleSignal(int signal_number)
{
	(void)signal_number;
	if (stop_signal_target_ != nullptr) {
		stop_signal_target_->store(true);
	}
}

void Application::SnapshotCallback(void* context,
				   MasterSnapshot& snapshot)
{
	auto* application = static_cast<Application*>(context);
	std::lock_guard<std::mutex> lock(application->shared_.mutex);

	snapshot.slave_count =
		static_cast<std::uint32_t>(application->master_.slave_count());
	for (std::size_t s = 0U; s < application->master_.slave_count();
	     ++s) {
		snapshot.slaves[s] = application->shared_.snapshots[s];
	}
}

void Application::SeedZeroCommands()
{
	/* Also called from the console while the realtime thread reads them. */
	std::lock_guard<std::mutex> lock(shared_.mutex);

	for (std::array<MotorCommand, wire::kMaxMotorSlots>& slave :
	     shared_.manual) {
		slave.fill(MotorCommand{});
	}
}

bool Application::WaitForOperational(unsigned int timeout_ms)
{
	const auto deadline = std::chrono::steady_clock::now() +
			      std::chrono::milliseconds(timeout_ms);

	while (!stop_requested_.load()) {
		bool ready = true;
		{
			std::lock_guard<std::mutex> lock(shared_.mutex);

			for (std::size_t s = 0U;
			     s < master_.slave_count(); ++s) {
				const SlaveSnapshot& snapshot =
					shared_.snapshots[s];

				if (!snapshot.valid ||
				    snapshot.link.link_up == 0U ||
				    snapshot.link.al_state != kAlStateOp) {
					ready = false;
					break;
				}
			}
		}
		if (ready) {
			std::cout << "All slaves operational\n";
			return true;
		}
		if (std::chrono::steady_clock::now() >= deadline) {
			break;
		}
		std::this_thread::sleep_for(
			std::chrono::milliseconds(kStartupPollMs));
	}

	if (!stop_requested_.load()) {
		std::lock_guard<std::mutex> lock(shared_.mutex);

		std::cerr << "ERROR: slaves did not reach OP within "
			  << timeout_ms << " ms\n";
		for (std::size_t s = 0U; s < master_.slave_count(); ++s) {
			const SlaveSnapshot& snapshot = shared_.snapshots[s];

			std::cerr << "  " << master_.instance(s).name
				  << ": valid=" << (snapshot.valid ? 1 : 0)
				  << " link_up=" << snapshot.link.link_up
				  << " slaves=" << snapshot.link.slaves
				  << " al_state=" << snapshot.link.al_state
				  << '\n';
		}
		std::cerr << "Check power, cabling, alias/position and the "
			     "slave firmware.\n";
	}
	return false;
}

void Application::ConsoleLoop()
{
	char line[160];
	std::array<std::array<MotorCommand, wire::kMaxMotorSlots>,
		   kMaxSlaves>
		manual_copy{};
	std::array<CommandTarget, kMaxSlaves> targets{};

	while (!stop_requested_.load()) {
		if (std::fgets(line, sizeof(line), stdin) == nullptr) {
			if (stop_requested_.load() || !std::feof(stdin)) {
				break;
			}
			/* Stdin closed, as under a service: keep running. */
			while (!stop_requested_.load()) {
				sleep(1U);
			}
			break;
		}

		{
			std::lock_guard<std::mutex> lock(shared_.mutex);

			manual_copy = shared_.manual;
		}

		for (std::size_t s = 0U; s < master_.slave_count(); ++s) {
			targets[s].motors = manual_copy[s].data();
			targets[s].motor_count = std::min<std::size_t>(
				master_.runtime(s).motor_count,
				wire::kMaxMotorSlots);
			targets[s].roles =
				master_.runtime(s).instance->motor_roles;
			targets[s].role_count =
				master_.runtime(s).instance->motor_role_count;
		}

		std::string error;
		GantryRequest gantry_request = GantryRequest::None;
		unsigned int gantry_support = 0U;
		const Action action = command::ParseLine(
			line, targets.data(), master_.slave_count(),
			options_.limits, error, gantry_request, gantry_support);

		switch (action) {
		case Action::Command:
			{
				std::lock_guard<std::mutex> lock(shared_.mutex);

				shared_.manual = manual_copy;
			}
			break;
		case Action::PrintOn:
			print_enabled_.store(true);
			break;
		case Action::PrintOff:
			print_enabled_.store(false);
			break;
		case Action::ControlOn:
			cyclic_.SetControlEnabled(true);
			std::cout << "Control loop on; it now owns the motor "
				     "commands\n";
			std::cout.flush();
			break;
		case Action::ControlOff:
			{
				std::lock_guard<std::mutex> lock(shared_.mutex);
				if (shared_.gantry_request != GantryRequest::None || shared_.gantry_status.OwnsAxes()) {
					std::cout << "ERROR: release the gantry before ctl off\n";
					break;
				}
				shared_.manual = {};
				cyclic_.SetControlEnabled(false);
			}
			std::cout << "Control loop off; motor commands are zero\n";
			break;
		case Action::Gantry:
			{
				std::string invalid;
				const char* result = "Gantry request queued; use gantry status for the result";
				{
					std::lock_guard<std::mutex> lock(shared_.mutex);
					if (!cyclic_.ControlEnabled()) {
						result = "ERROR: gantry requires ctl on";
					} else if (!shared_.gantry_status.configured) {
						invalid = "ERROR: gantry is disabled or config is invalid: ";
						invalid += shared_.gantry_status.request_result;
						result = invalid.c_str();
					} else if (shared_.gantry_request != GantryRequest::None &&
						   gantry_request != GantryRequest::Stop) {
						result = "ERROR: a gantry request is pending";
					} else {
						shared_.gantry_request = gantry_request;
					}
				}
				std::cout << result << '\n';
			}
			break;
		case Action::GantryStatus:
			{
				GantryStatus status;
				bool pending;
				{
					std::lock_guard<std::mutex> lock(shared_.mutex);
					status = shared_.gantry_status;
					pending = shared_.gantry_request != GantryRequest::None;
				}
				std::cout << "gantry state=" << GantryStateName(status.state)
					  << " configured=" << status.configured
					  << " zeroed=" << status.zeroed
					  << " owns_axes=" << status.OwnsAxes()
					  << " output_allowed=" << status.CanOutput()
					  << " phase=" << GantryPhaseName(status.phase)
					  << " fault=" << GantryFaultName(status.fault)
					  << " sync_mm=" << status.sync_error_mm
					  << " fault_sync_mm=" << status.fault_sync_error_mm
					  << " fault_pos_err_mm=" << status.fault_position_error_mm
					  << " fault_vel_mm_s=" << status.fault_velocity_mm_s
					  << " position_mm=" << status.position_mm[0] << ','
					  << status.position_mm[1] << ',' << status.position_mm[2]
					  << ',' << status.position_mm[3]
					  << " velocity_mm_s=" << status.velocity_mm_s[0] << ','
					  << status.velocity_mm_s[1] << ',' << status.velocity_mm_s[2]
					  << ',' << status.velocity_mm_s[3]
					  << " feedback_mask=" << status.feedback_mask
					  << " result=" << (pending ? "pending" : status.request_result) << '\n';
			}
			break;
		case Action::GantrySupport:
			{
				timespec now{};
				if (clock_gettime(CLOCK_MONOTONIC, &now) != 0) {
					std::cout << "ERROR: failed to timestamp gantry support\n";
					break;
				}
				std::lock_guard<std::mutex> lock(shared_.mutex);
				shared_.gantry_support = {gantry_support,
					static_cast<std::uint64_t>(now.tv_sec) * 1000000000ULL +
					static_cast<std::uint64_t>(now.tv_nsec)};
			}
			break;
		case Action::Help:
			command::PrintHelp(std::cout, master_.slave_count(),
					   options_.limits);
			break;
		case Action::Quit:
			{
				std::lock_guard<std::mutex> lock(shared_.mutex);
				if (shared_.gantry_request != GantryRequest::None || shared_.gantry_status.OwnsAxes()) {
					std::cout << "ERROR: release the gantry before quitting\n";
					break;
				}
			}
			stop_requested_.store(true);
			break;
		case Action::Error:
			std::cout << "ERROR: " << error << '\n';
			std::cout.flush();
			break;
		case Action::None:
		default:
			break;
		}
	}
}

} // namespace hr
