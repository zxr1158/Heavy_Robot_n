/* SPDX-License-Identifier: Apache-2.0 */

#ifndef HEAVY_ROBOT_MODULE_GANTRY_H_
#define HEAVY_ROBOT_MODULE_GANTRY_H_

#include <array>
#include <limits>

#include "heavy_robot/algorithm/pid.h"
#include "heavy_robot/model/robot_state.h"

namespace hr {

constexpr std::size_t kGantryGroupAxes = 2U;
constexpr std::size_t kGantryAxes = 2U * kGantryGroupAxes;
constexpr std::size_t kGantryPhases = 7U;
constexpr unsigned int kGantryRetreatPermit = 1U << 6U;
constexpr unsigned int kGantryUnloaded = 1U << kGantryPhases;
constexpr unsigned int kGantrySupportMask = (kGantryUnloaded << 1) - 1U;

enum class GantryPhase : std::size_t {
	RaiseAll, RaiseFront, RaiseRear, LowerRear, LowerFront, LowerAll, Retreat,
	ZeroRaise, LatchRaise, LatchReturn, None
};

enum class GantryState {
	Idle, Moving, Stopping, Holding, Disarmed
};

enum class GantryFault {
	None, Stopped, PermissionLost, Synchronization, Timeout, Feedback, Limit
};

using GantrySlots = std::array<std::size_t, kGantryAxes>;

struct GantryAxisConfig {
	int direction = 0;
	float reduction = 0.0F;        // feedback-shaft turns per mechanism turn
	float mm_per_turn = 0.0F;      // mechanism travel per output turn
	float min_mm = 0.0F;
	float max_mm = 0.0F;
	float output_limit = 0.0F;     // A for front, N*m for rear
	float support_bias = 0.0F;     // in mechanism-positive direction
};

struct GantrySpeedGains 
{
	float kp;
	float ki;
};

struct GantryConfig {
	static constexpr float kUnsetTarget = std::numeric_limits<float>::quiet_NaN();

	bool enabled = true;
	// 实车标定参数，按轴填写（前左/前右/后左/后右）。
	// 字段顺序：direction, reduction, mm_per_turn, min_mm, max_mm,
	//           output_limit, support_bias
	std::array<GantryAxisConfig, kGantryAxes> axes{{
		/*左前 --- 3508*/
		{-1, 19.0F, 125.7F, -10.0F, 240.0F, 15.0F, 2.0F},
		/*右前 --- 3508*/
		{+1, 19.0F, 125.7F, -10.0F, 240.0F, 15.0F, 2.0F},
		/*右后 --- cubemars*/
		{-1, 1.0F, 188.0F , -10.0F, 240.0F, 40.0F, 4.0F},
		/*左后 --- cubemars*/
		{+1, 1.0F, 188.0F , -10.0F, 240.0F, 40.0F, 4.0F},
	}}; // front L/R, rear L/R
	// 四轴各有独立速度环，顺序与 axes 相同（前左、前右、右后、左后）。
	// 速度误差按电机轴 rad/s 计算。
	std::array<GantrySpeedGains, kGantryAxes> speed_gains{{
		{0.05F, 0.5F}, {0.05F, 0.5F}, {1.0F, 10.0F}, {1.0F, 10.0F}
	}};//PI增益
	std::array<std::array<float, 2>, kGantryPhases> targets_mm
	{{ // front, rear
		{{208.0F, 205.0F}}, // RaiseAll
		{{0.0F, 0.0F}},    // RaiseFront，前组收回零位，后组保持
		{{0.0F, 4.0F}},   // RaiseRear，后组收至 4 mm，前组保持
		{{0.0F, 208.0F}},   // LowerRear，后组回到最低点
		{{208.0F, 0.0F}},   // LowerFront，前组回到最低点
		{{20.0F, 20.0F}},   // LowerAll，四轴回到最低点
		{{0.0F, 0.0F}},   // Retreat，暂定回最低点，待现场确认
	}};
	// 确认零点后四轴自动抬升到的目标高度，mm（0 表示留在零点）。
	float zero_raise_mm = 30.0F;
	float latch_raise_mm = 10.0F;
	float position_kp = 10.0F;          // 1 mm 误差 -> 2 mm/s
	float pair_sync_kp = 10.0F;
	float group_sync_kp = 30.0F;
	float sync_speed_limit = 40.0F;     // <= speed_limit

	float speed_limit = 200.0F;
	float acceleration = 40.0F;
	float stop_acceleration = 30.0F;

	float sync_slow_mm = 15.0F;         // > position_tolerance_mm
	float sync_stop_mm = 30.0F;         // > sync_slow_mm

	float position_tolerance_mm = 1.5F; // 到位容差；必须 < sync_slow_mm
	float velocity_tolerance_mm_s = 10.0F; // 后组 12bit 速度 LSB≈0.47 mm/s，实测跳动到 ~4.4
	float settle_s = 0.2F;             // < phase_timeout_s
	float phase_timeout_s = 40.0F;
	
	unsigned int feedback_ms = 50U;    // (0, 100]
	unsigned int support_ms = 3000U;   // 人工确认支撑后留足操作时间
};

struct GantryStatus 
{
	GantryState state = GantryState::Idle;/*状态*/
	GantryPhase phase = GantryPhase::None;/*命令*/
	GantryFault fault = GantryFault::None;/*错误码*/

	bool configured = false;/*config正确标识*/
	bool zeroed = false;/*零点确认*/
	
	const char* descent = "-";
	const char* request_result = "";

	float sync_error_mm = 0.0F;/*同步误差*/

	float fault_sync_error_mm = 0.0F;
	float fault_position_error_mm = 0.0F;
	float fault_velocity_mm_s = 0.0F;
	std::array<float, kGantryAxes> position_mm{};
	std::array<float, kGantryAxes> velocity_mm_s{};
	unsigned int feedback_mask = 0U;
	bool OwnsAxes() const
	{return state != GantryState::Idle;}
	bool CanOutput() const
	{return OwnsAxes() && state != GantryState::Disarmed && fault != GantryFault::Feedback;}
};

GantryPhase RequestedPhase(GantryRequest request);
const char* GantryPhaseName(GantryPhase phase);
const char* GantryStateName(GantryState state);
const char* GantryFaultName(GantryFault fault);

class Gantry {
public:
	Gantry() = default;
	Gantry(const GantryConfig& config, const GantrySlots& slots);

	void Update(const RobotState& robot, GantryRequest request,const GantrySupport& support, bool allow_motion, MotorOutput& output, bool startup_zero = false);
	void SetLatchRaised(bool raised, std::uint64_t now_ns);
	void SetDescentStatus(const char* label) { status_.descent = label; }
	const GantryStatus& Status() const { return status_; }

private:
	using AxisValues = std::array<float, kGantryAxes>;

	bool ReadFeedback(const RobotState& robot);
	bool Permit(const RobotState& robot, const GantrySupport& support,unsigned int bit) const;
	void HandleRequest(const RobotState& robot, GantryRequest request,const GantrySupport& support, bool allow_motion, bool feedback_ok);
	void BeginPhase(GantryPhase phase, std::uint64_t now_ns);
	void BeginTrajectory(GantryPhase phase, std::uint64_t now_ns);
	void BeginStop(GantryFault fault, std::uint64_t now_ns);
	void AdvanceTrajectory(float dt);
	void AdvanceStop(float dt);
	void WriteOutput(float dt, MotorOutput& output);
	float SyncError() const;
	bool WithinLimits() const;

	GantryConfig config_;
	GantrySlots slots_{{kNoSlot, kNoSlot, kNoSlot, kNoSlot}};
	GantryStatus status_{};
	std::array<Pid, kGantryAxes> speed_pi_{};
	AxisValues scale_{}; // signed mm per feedback-shaft radian
	AxisValues shaft_position_{};
	AxisValues zero_rad_{};
	AxisValues velocity_{};
	AxisValues latch_base_{};
	AxisValues target_{};
	AxisValues reference_{};
	AxisValues reference_speed_{};
	AxisValues phase_start_{};
	float distance_ = 0.0F;
	float progress_mm_ = 0.0F;
	float progress_speed_ = 0.0F;
	float zero_stable_s_ = 0.0F;
	bool startup_zero_recorded_ = false;
	bool zero_raise_pending_ = false;
	std::uint64_t phase_started_ns_ = 0U;
	std::uint64_t last_step_ns_ = 0U;
};

} // namespace hr

#endif // HEAVY_ROBOT_MODULE_GANTRY_H_
