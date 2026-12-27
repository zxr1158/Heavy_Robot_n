/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/cyclic_worker.h"

#include <algorithm>
#include <array>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>

#include <ecrt.h>
#include <pthread.h>
#include <sched.h>

#include "heavy_robot/can_capture.h"
#include "heavy_robot/module/head_jog.h"
#include "heavy_robot/control/launcher_control.h"
#include "heavy_robot/control/robot_control.h"
#include "heavy_robot/ethercat_master.h"
#include "heavy_robot/gateway/board_layout.h"
#include "heavy_robot/gateway/slave_channel.h"
#include "heavy_robot/gateway/head_handshake.h"
#include "heavy_robot/model/robot_state.h"
#include "heavy_robot/shared_state.h"
#include "mailbox.h"

namespace {

constexpr unsigned int kAlStateOp = 8U;
constexpr unsigned int kStateCheckCycles = 100U;
constexpr unsigned int kShutdownZeroCycles = 100U;
/*
 * A CAN3 cycle carries four command frames plus four feedback frames; at
 * 800 us that is more than a 1 Mbit/s bus can hold. Commands are therefore
 * sent every other cycle. The gateway still gets a fresh Rx sequence and an
 * ack every cycle, so the snapshot handshake is unchanged.
 */
constexpr unsigned int kCommandDivider = 2U;

void TimespecAddNs(struct timespec* time, std::uint64_t ns)
{
	const std::uint64_t total =
		static_cast<std::uint64_t>(time->tv_nsec) + ns;

	time->tv_sec += static_cast<time_t>(total / 1000000000ULL);
	time->tv_nsec = static_cast<long>(total % 1000000000ULL);
}

std::int64_t TimespecDiffNs(const struct timespec& later,
			    const struct timespec& earlier)
{
	return static_cast<std::int64_t>(later.tv_sec - earlier.tv_sec) *
			1000000000LL +
	       (later.tv_nsec - earlier.tv_nsec);
}

} // namespace

namespace hr {

CyclicWorker::CyclicWorker(EcatMaster& master, SharedState& shared,
			   CaptureManager& captures, const Options& options,
			   std::atomic<bool>& stop_requested,
			   const ControlConfig& control_config,
			   std::atomic<bool>& control_enabled)
	: master_(master),
	  shared_(shared),
	  captures_(captures),
	  options_(options),
	  stop_requested_(stop_requested),
	  control_config_(control_config),
  control_enabled_(control_enabled)
{
	/*
	 * The controllers are built in Start(): InitRuntime() runs first and only
	 * then does the master know how many slaves it configured.
	 */
}

void CyclicWorker::SetControlEnabled(bool enabled)
{
	/* The reset happens in the realtime thread, on the next edge. */
	control_enabled_.store(enabled, std::memory_order_relaxed);
}

bool CyclicWorker::ControlEnabled() const
{
	return control_enabled_.load(std::memory_order_relaxed);
}

LauncherControl* CyclicWorker::Launcher() const
{
	for (std::size_t s = 0U;
	     s < master_.slave_count() && s < controls_.size(); ++s) {
		if (master_.instance(s).kind == BoardKind::Launcher &&
		    controls_[s] != nullptr) {
			/* Start() built this slot as LauncherControl for that kind. */
			return static_cast<LauncherControl*>(controls_[s].get());
		}
	}
	return nullptr;
}

RobotControl* CyclicWorker::Robot() const
{
	for (std::size_t s = 0U;
	     s < master_.slave_count() && s < controls_.size(); ++s) {
		if (master_.instance(s).kind == BoardKind::Robot &&
		    controls_[s] != nullptr) {
			/* Start() built this slot as RobotControl for that kind. */
			return static_cast<RobotControl*>(controls_[s].get());
		}
	}
	return nullptr;
}

void CyclicWorker::SetVisionMailbox(ipc::Mailbox* mailbox)
{
	vision_ = mailbox;
}

CyclicWorker::~CyclicWorker()
{
	Join();
}

bool CyclicWorker::Start()
{
	pthread_attr_t attr;
	struct sched_param param {};
	int ret;

	/*
	 * Build each slave's controller before the thread starts. The board kind
	 * picks the class: board 0 and board 1 carry different mechanisms, so the
	 * same slot index means different things on each.
	 */
	for (std::size_t s = 0U;s < master_.slave_count() && s < controls_.size(); ++s)
	{
		const SlaveInstance& instance = master_.instance(s);

		switch (instance.kind) 
		{
		case BoardKind::Launcher:
			controls_[s] = std::make_unique<LauncherControl>(control_config_.launcher, instance.motor_roles,instance.motor_role_count);
			break;
		case BoardKind::Robot:
		default:
			controls_[s] = std::make_unique<RobotControl>(control_config_.robot, instance.motor_roles,instance.motor_role_count);
			break;
		}
		/*
		 * A control module that owns a slot above the decoded range sees an
		 * invalid joint and writes zero, which looks like "the motor does not
		 * drive". Say so at startup instead of failing silently.
		 */
		const std::uint32_t decoded = master_.runtime(s).motor_count;

		if (decoded < instance.motor_role_count) 
		{
			std::fprintf(stderr,"WARNING: %s decodes %u of %zu motor slots (-n %u); "
				"control for hidden slots stays zero\n",
				instance.name != nullptr ? instance.name : "?",
				decoded, instance.motor_role_count, decoded);
		}
	}

	pthread_attr_init(&attr);
	pthread_attr_setinheritsched(&attr, PTHREAD_EXPLICIT_SCHED);
	pthread_attr_setschedpolicy(&attr, SCHED_FIFO);
	param.sched_priority = options_.priority;
	pthread_attr_setschedparam(&attr, &param);
	if (options_.cpu >= 0) 
	{
		cpu_set_t cpus;
		CPU_ZERO(&cpus);
		CPU_SET(options_.cpu, &cpus);
		pthread_attr_setaffinity_np(&attr, sizeof(cpus), &cpus);
	}

	ret = pthread_create(&thread_, &attr, &CyclicWorker::ThreadMain,this);
	pthread_attr_destroy(&attr);
	realtime_ = ret == 0;
	if (ret == EPERM) {
		std::fprintf(stderr,
			     "WARNING: no real-time priority (run as root); timing will jitter\n");
		ret = pthread_create(&thread_, nullptr,
				     &CyclicWorker::ThreadMain, this);
	}
	if (ret != 0) {
		std::fprintf(stderr, "Cannot start the cyclic thread: %s\n",
			     std::strerror(ret));
		return false;
	}
	started_ = true;
	return true;
}

void CyclicWorker::Join()
{
	if (!started_) {
		return;
	}
	pthread_join(thread_, nullptr);
	started_ = false;
}

void* CyclicWorker::ThreadMain(void* context)
{
	static_cast<CyclicWorker*>(context)->Run();
	return nullptr;
}

void CyclicWorker::Run()
{
	const std::uint64_t cycle_ns =static_cast<std::uint64_t>(options_.cycle_us) * 1000ULL;
	alignas(8) std::array<std::array<std::uint8_t, kMaxPdoBytes>,kMaxSlaves> rx_local{};
	alignas(8) std::array<std::array<std::uint8_t, kMaxPdoBytes>,kMaxSlaves> tx_local{};
	std::array<std::array<CanTiming, wire::kMaxMotorSlots>, kMaxSlaves> timing_local{};
	std::array<RobotState, kMaxSlaves> robot_states{};
	std::array<MotorOutput, kMaxSlaves> motor_outputs{};
	std::array<std::array<MotorCommand, wire::kMaxMotorSlots>,kMaxSlaves> manual{};
	std::array<gateway::SlaveChannel, kMaxSlaves> channels{};
	std::size_t drive_board = master_.slave_count();
	std::size_t yaw_board = master_.slave_count();
	std::size_t yaw_slot = kMaxJoints;
	std::size_t pitch_board = master_.slave_count();
	std::size_t pitch_slot = kMaxJoints;
	HeadSelector head_selector;
	gateway::HeadHandshake head_handshake;
	HeadJog head_jog;
	wire::Rx jog_pdo{};
	std::uint32_t vision_sequence = 0U;
	bool control_was_on = false;
	bool remote_was_enabled = false;
	ec_domain_state_t domain_state{};
	ec_master_state_t master_state{};
	struct timespec wakeup {};
	unsigned int check_count = 0U;
	unsigned int shutdown_cycles = 0U;
	unsigned int cycle_index = 0U;
	unsigned long overruns = 0UL;
	unsigned long max_jitter_us = 0UL;

	for (std::size_t s = 0U; s < master_.slave_count() && s < kMaxSlaves; ++s) 
	{
		const SlaveInstance& instance = master_.instance(s);
		if (instance.kind == BoardKind::Robot) {
			drive_board = s;
		}

		channels[s].Configure(instance.bindings, instance.binding_count,
				      master_.runtime(s).motor_count,
				      instance.sensor_source);
		for (std::size_t m = 0U;
		     m < instance.motor_role_count && m < kMaxJoints; ++m) {
			if (instance.motor_roles[m] == MotorRole::GimbalYaw &&
			    yaw_board == master_.slave_count()) {
				yaw_board = s;
				yaw_slot = m;
			}
			if (instance.motor_roles[m] == MotorRole::Pitch &&
			    pitch_board == master_.slave_count()) {
				pitch_board = s;
				pitch_slot = m;
			}
		}
	}

	clock_gettime(CLOCK_MONOTONIC, &wakeup);
	while (shutdown_cycles < kShutdownZeroCycles) {
		TimespecAddNs(&wakeup, cycle_ns);
		clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &wakeup,nullptr);

		struct timespec now {};
		clock_gettime(CLOCK_MONOTONIC, &now);
		const std::uint64_t now_ns =static_cast<std::uint64_t>(now.tv_sec) * 1000000000ULL +
		static_cast<std::uint64_t>(now.tv_nsec);

		const std::int64_t late_ns = TimespecDiffNs(now, wakeup);

		if (late_ns > 0 &&static_cast<unsigned long>(late_ns / 1000) >max_jitter_us)
		{
			max_jitter_us =static_cast<unsigned long>(late_ns / 1000);
		}
		if (late_ns > static_cast<std::int64_t>(cycle_ns))
	    {
			++overruns;
			wakeup = now;
		}

		ecrt_master_receive(master_.master());
		ecrt_domain_process(master_.domain());
		ecrt_domain_state(master_.domain(), &domain_state);

		unsigned head_heartbeats = 0;
		/* Read each board's Tx snapshot and decode it. */
		for (std::size_t s = 0U; s < master_.slave_count(); ++s) 
		{
			EcatMaster::SlaveRuntime& runtime = master_.runtime(s);
			wire::Tx tx{};
			std::memcpy(&tx,master_.domain_data() + runtime.tx_offset,sizeof(tx));
			std::memcpy(tx_local[s].data(), &tx, sizeof(tx));

			RobotState& state = robot_states[s];

			const bool changed = channels[s].Update(tx, now_ns, state);
			if (changed && s == pitch_board)
				head_heartbeats = gateway::HeadHandshake::CountHeartbeats(tx);

			for (std::size_t m = 0U; m < runtime.motor_count; ++m)
		    {
				CanTiming& timing = timing_local[s][m];
				const std::uint64_t before = timing.updates;
				timing.Sample(state.joints[m].sample_count,now_ns);
				if (timing.updates != before)
			    {
					captures_.Record(s, m, timing.last_interval_ns,now_ns, options_);
				}
			}
		}

		if (++check_count >= kStateCheckCycles) 
		{
			check_count = 0U;
			ecrt_master_state(master_.master(), &master_state);
			for (std::size_t s = 0U; s < master_.slave_count();++s) 
			{
				ecrt_slave_config_state(master_.runtime(s).config,&master_.runtime(s).state);
			}
		}

		MasterLinkInfo base_link{};
		base_link.link_up = master_state.link_up;
		base_link.slaves = master_state.slaves_responding;
		base_link.wc_state = domain_state.wc_state;
		base_link.working_counter = domain_state.working_counter;
		base_link.overruns = overruns;
		base_link.max_jitter_us = max_jitter_us;
		const bool stopping = stop_requested_.load(std::memory_order_relaxed);

		/* Finish the per-board state before any consumer sees it. */
		for (std::size_t s = 0U; s < master_.slave_count(); ++s) 
		{
			EcatMaster::SlaveRuntime& runtime = master_.runtime(s);
			RobotState& state = robot_states[s];

			state.link_up = master_state.link_up != 0U;
			state.operational = runtime.state.al_state == kAlStateOp;
			state.dt_s = static_cast<float>(cycle_ns) * 1e-9F;
			state.time_ns = now_ns;
		}

		/*状态数据共享区*/
		std::size_t sensor = master_.slave_count();
		for (std::size_t s = 0U; s < master_.slave_count(); ++s) 
		{
			if (master_.instance(s).sensor_source &&
			    robot_states[s].operational &&
			    robot_states[s].link_up) 
			{
				sensor = s;
				break;
			}
		}
		for (std::size_t s = 0U; s < master_.slave_count(); ++s) {
			RobotState& state = robot_states[s];
			if (sensor < master_.slave_count()) {
				const RobotState& src = robot_states[sensor];
				state.remote = src.remote;
				state.imu = src.imu;
				state.robot_enabled = src.remote.valid && !src.remote.stop;
			} else {
				state.remote = RemoteState{};
				state.imu = ImuState{};
				state.robot_enabled = false;
			}
		}
		/*--------------*/

		HeadControl head_control = HeadControl::Waiting;
		if (pitch_board < master_.slave_count()) {
			const auto& upper = master_.instance(pitch_board);
			const auto& link = channels[pitch_board].status();
			// Check the friction wheel channels defined in kUpperBindings.
			head_control = head_selector.Update(robot_states[pitch_board],
				upper.motor_roles, upper.motor_role_count,
				link.fresh && (link.can_ready & kUpperFrictionMask) == kUpperFrictionMask,
				control_config_.robot.remote.deadband);
		}

		/* Pick up the console's manual commands for this cycle. */
		bool control_on = control_was_on;
		if (shared_.mutex.try_lock()) 
		{
			manual = shared_.manual;
			control_on = control_enabled_.load(std::memory_order_relaxed);
			shared_.mutex.unlock();
		}

		if (control_on != control_was_on) 
		{
			for (std::unique_ptr<BoardControl>& control : controls_) 
			{
				if (control != nullptr) {control->Reset();}
			}
			control_was_on = control_on;
		}

		/*
		 * Feed a new vision sample to the controllers before they step. Each
		 * published sample carries relative yaw/pitch increments and the mode
		 * for the feed wheel. A stalled vision process lets the modules' own
		 * timeout hand control back to the stick.
		 */
		if (vision_ != nullptr) {
			ipc::protocol::VisionCommand command{};
			std::uint32_t sequence = 0U;
			if (vision_->ReadCommand(command, sequence) &&
			    sequence != vision_sequence) {
				vision_sequence = sequence;
				const bool gimbal_control = command.mode != 0U;
				for (std::size_t s = 0U;s < master_.slave_count() && s < kMaxSlaves; ++s) {
					if (controls_[s] == nullptr) {continue;}
					if (master_.instance(s).kind == BoardKind::Launcher) {
						static_cast<LauncherControl*>(controls_[s].get())
							->SetVisionTarget(command.pitch,
									  gimbal_control);
					} else {
						auto* robot =
							static_cast<RobotControl*>(controls_[s].get());
						robot->SetVisionYawTarget(command.yaw,
									  gimbal_control);
						robot->SetVisionMode(command.mode);
					}
				}
			}
		}

		for (std::size_t s = 0U; s < master_.slave_count(); ++s) {
			RobotState& state = robot_states[s];
			MotorOutput& output = motor_outputs[s];
			state.control_on = control_on;
			state.head_control = head_control;

			if (options_.head_test_slot) {
				output = {};
				output.inhibited.set();
				output.block_manual = true;
				if (!stopping && s == drive_board) {
					const unsigned slot = options_.head_test_slot;
					const float limit = slot == 11 || slot == 13
						? options_.limits.current_a : options_.limits.torque_nm;
					head_jog.Update(state, slot, limit, output);
				}
				continue;
			}
			if (stopping || controls_[s] == nullptr) {
				output = MotorOutput{};
				continue;
			}
			controls_[s]->Step(state, output);
		}

		/* Publish IMU attitude and gimbal velocities for the vision process. */
		if (vision_ != nullptr) {
			ipc::protocol::RobotToVision out{};
			const auto joint_vel =
				[&](std::size_t board, std::size_t slot) -> float {
					if (board >= master_.slave_count() ||
					    slot >= kMaxJoints) {
						return 0.0F;
					}
					const RobotState& state = robot_states[board];
					if (slot >= state.joint_count) {return 0.0F;}
					const JointState& joint = state.joints[slot];
					return joint.valid ? joint.vel_rad_s : 0.0F;
				};
			out.yaw_vel = joint_vel(yaw_board, yaw_slot);
			out.pitch_vel = joint_vel(pitch_board, pitch_slot);
			if (drive_board < master_.slave_count()) {
				const ImuState& imu = robot_states[drive_board].imu;
				out.q[0] = imu.quat_w;
				out.q[1] = imu.quat_x;
				out.q[2] = imu.quat_y;
				out.q[3] = imu.quat_z;
				if (imu.valid && std::isfinite(imu.yaw_rate_rad_s)) {
					out.yaw_vel = imu.yaw_rate_rad_s;
				}
				if (imu.valid && std::isfinite(imu.pitch_rate_rad_s)) {
					out.pitch_vel = imu.pitch_rate_rad_s;
				}
			}
			/* bullet_speed / bullet_count / enemy_color stay 0 until a
			 * data source is wired up. */
			vision_->PublishState(out);
		}

		/*
		 * Encode the commands and write the Rx image. Off-cycles still
		 * advance the command sequence and acknowledge the snapshot, so
		 * the gateway keeps producing snapshots.
		 */
		const bool send_commands =stopping || cycle_index % kCommandDivider == 0U;
		const bool remote_enabled = drive_board < master_.slave_count() && robot_states[drive_board].robot_enabled;
		const bool remote_disabled_now = remote_was_enabled && !remote_enabled;
		remote_was_enabled = remote_enabled;

		++cycle_index;
		for (std::size_t s = 0U; s < master_.slave_count(); ++s) 
		{
			EcatMaster::SlaveRuntime& runtime = master_.runtime(s);
			MotorOutput& output = motor_outputs[s];
			const bool use_manual = !control_on && !stopping && !output.block_manual;
			if (use_manual) {
				output = MotorOutput{};
				output.command_count = runtime.motor_count;
				output.enable = true;
				for (std::size_t m = 0U; m < runtime.motor_count; ++m) {
					output.command[m] = manual[s][m].torque_nm;
				}
			}

			const auto& instance = master_.instance(s);
			if (s == drive_board) {
				// The CAN encoder also visits bindings outside a reduced active slot count.
				const auto count = std::min(output.command.size(), instance.motor_role_count);
				for (std::size_t m = 0; m < count; ++m) {
					if (!IsGantryMotor(instance.motor_roles[m]) &&
					    instance.motor_roles[m] != MotorRole::Gantry) {
						continue;
					}
					if (!remote_enabled || use_manual) {
						output.command[m] = 0.0F;
						output.inhibited.set(m);
					}
				}
			}
			wire::Rx rx{};

			channels[s].Frame(output,robot_states[s].operational,
					  !stopping, send_commands || (s == drive_board && remote_disabled_now), now_ns,rx);
			if (s == pitch_board) {
				const auto& link = channels[s].status();
				// The head handshake stays on CAN1.
				const bool enabled = !stopping && !options_.head_test_slot &&
					link.fresh && (link.can_ready & (1U << 1U));
				head_handshake.Update(robot_states[s], enabled, head_heartbeats, rx);
			}
			if (options_.head_test_slot && s == drive_board && (send_commands || remote_disabled_now))
				jog_pdo = rx;
			std::memcpy(rx_local[s].data(), &rx, sizeof(rx));
			std::memcpy(master_.domain_data() + runtime.rx_offset,&rx, sizeof(rx));
		}

		/* Publish the decoded state, the decision and the raw images. */
		if (shared_.mutex.try_lock()) 
		{
			for (std::size_t s = 0U; s < master_.slave_count();
			     ++s) {
				EcatMaster::SlaveRuntime& runtime =
					master_.runtime(s);
				SlaveSnapshot& snapshot =
					shared_.snapshots[s];

				snapshot.valid = true;
				snapshot.motor_count = runtime.motor_count;
				snapshot.state = robot_states[s];
				snapshot.output = motor_outputs[s];
				if (options_.head_test_slot && s == drive_board)
					snapshot.jog_pdo = jog_pdo;
				snapshot.gateway = channels[s].status();
				if (s == pitch_board) snapshot.head_handshake = head_handshake.status();
				snapshot.link = base_link;
				snapshot.link.al_state =
					runtime.state.al_state;
				std::memcpy(snapshot.tx.data(),
					    tx_local[s].data(),
					    sizeof(wire::Tx));
				snapshot.tx_bytes =
					static_cast<std::uint32_t>(sizeof(wire::Tx));
				std::memcpy(snapshot.rx.data(),
					    rx_local[s].data(),
					    sizeof(wire::Rx));
				snapshot.rx_bytes =
					static_cast<std::uint32_t>(sizeof(wire::Rx));
				std::memcpy(snapshot.timing.data(),
					    timing_local[s].data(),
					    sizeof(snapshot.timing));

				ControlDebug& debug = snapshot.control;
				const BoardControl* control = controls_[s].get();
				const auto* robot = s == drive_board ?
					static_cast<const RobotControl*>(control) : nullptr;
				const auto* launcher =
					master_.instance(s).kind == BoardKind::Launcher
						? static_cast<const LauncherControl*>(control)
						: nullptr;
				if (robot != nullptr) {
					shared_.gantry_status = robot->GetGantryStatus();
					shared_.slide_status = robot->GetSlideStatus();
					shared_.latch_status = robot->GetLatchStatus();
				}

				if (!control_on) {
					debug = ControlDebug{};
					continue;
				}
				const MotorOutput& output =
					motor_outputs[s];
				const RobotState& state = robot_states[s];
				debug = ControlDebug{};
				debug.enabled = true;
				debug.active = output.enable;
				debug.armed =
					control != nullptr && control->Armed();
				debug.operational = state.operational;
				debug.link_up = state.link_up;
				debug.robot_enabled = state.robot_enabled;
				debug.remote_valid = state.remote.valid;
				debug.left_switch = state.remote.left_switch;
				if (robot != nullptr) {
					debug.gimbal_torque_nm = robot->GimbalTorque();
					debug.trigger_timeout = robot->TriggerTimedOut();
					debug.trigger_fault = robot->TriggerFaulted();
					debug.target_rad = robot->GimbalTargetRad();
					debug.vision_active =
						robot->GimbalVisionActive();
					debug.vision_mode =
						robot->VisionModeValue();
					debug.vision_target_rad =
						robot->GimbalVisionTargetRad();
				} else if (launcher != nullptr) {
					debug.target_rad =
						launcher->PitchTargetRad();
					debug.vision_active =
						launcher->PitchVisionActive();
					debug.vision_target_rad =
						launcher->PitchVisionTargetRad();
				}
				for (std::size_t i = 0U;
				     i < kChassisWheelCount; ++i) {
					const std::size_t slot =
						robot != nullptr
							? robot->WheelSlot(i)
							: kNoSlot;
					const bool present =
						slot < kMaxJoints &&
						robot != nullptr;

					debug.wheel_rpm[i] =
						present ? robot->Wheels()
								  .motor_rpm[i]
							: 0.0F;
					debug.current_a[i] =
						present ? output.command[slot]
							: 0.0F;
				}
			}
			shared_.mutex.unlock();
		}

		if (stopping)
	    {
			++shutdown_cycles;
		}

		ecrt_domain_queue(master_.domain());
		ecrt_master_send(master_.master());
	}
}

} // namespace hr
