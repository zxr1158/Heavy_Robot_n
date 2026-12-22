#ifndef HEAVY_ROBOT_MODULE_TRIGGER_H_
#define HEAVY_ROBOT_MODULE_TRIGGER_H_

#include <cstdint>

#include "heavy_robot/model/robot_state.h"

namespace hr {

struct TriggerConfig {
	/* 填满检测阶段的推力，N*m。 */
	float fill_torque_nm = 1.00F;
	/* 填满判定：速度低于该阈值（电机侧 rad/s）视为接近静止。 */
	float fill_speed_rad_s = 0.05F;
	/* 速度持续接近静止达到该时间（s）即判定填满，锁存位置。 */
	float fill_detect_s = 0.3F;
	/* 从每次填满时的累计反馈角起算，假设电机反馈角与拨盘角 1:1。 */
	float step_rad = 6.28F / 6.0F;
	/* 预填充确认后先输出该力矩持续 pre_feed_s，再进入位置闭环 Feed。 */
	float pre_feed_torque_nm = 2.0F;
	float pre_feed_s = 0.01F;
	float position_kp = 12.0F;       // N*m/rad
	float velocity_kd = 0.6F;        // N*m/(rad/s)
	float torque_nm = 10.0F;          // 位置环输出限幅
	float position_tolerance_rad = 0.05F;
	float settle_speed_rad_s = 0.2F;
	float feed_timeout_s = 1.0F;     // 超时后卸力，解除指令才能再次启动
	bool debug_timeout = true;      // 调试时超时单独标记，仍卸力等待撤销
	float hold_torque_nm = 0.80F;
	/* 一个周期内低扭矩持续时间，s。 */
	float hold_duration_s = 0.5F;
	/* 发弹间隔：保持结束后继续输出 hold_torque_nm 该时间（s），再开始下一轮填满检测。 */
	float feed_interval_s = 0.5F;
	/*
	 * Motor-side speed above which the torque is cut. The drive reports
	 * vel_rad_s at the motor shaft, so cap it in those units, from the speed
	 * the mechanism should run at (not the gearbox output speed).
	 * 用于位置闭环阶段（Feed）以外的所有阶段；超速即切断扭矩。
	 */
	float max_speed_rad_s = 7.0F;
	/*
	 * 位置闭环阶段（Feed）专用的超速阈值，电机侧 rad/s；
	 * 超速即切断扭矩。其余阶段使用 max_speed_rad_s。
	 */
	float feed_max_speed_rad_s = 15.0F;
};

class Trigger {
public:
	void Configure(const TriggerConfig& config);
	/* 清除周期计时；拨杆松开或控制重置后重新从填满检测开始。 */
	void Reset();
	bool TimedOut() const { return phase_ == Phase::TimedOut; }
	bool Faulted() const { return phase_ == Phase::Fault; }

	/* 每轮先低速填满检测，再闭环前进一格，到位后保持并等待间隔。
	 * 超时或闭环反馈丢失时锁定零力矩，直至撤销指令或 Reset。 */
	bool Update(bool enabled, const JointState& motor, float dt_s,
		    std::uint64_t now_ns, float& torque_nm);

	/* 视觉模式 1 填满后待命，2 允许启动发射，0 撤销。 */
	bool UpdateVision(std::uint8_t mode, const JointState& motor,
			  float dt_s, std::uint64_t now_ns, float& torque_nm);

private:
	enum class Phase : std::uint8_t { FillDetect, Ready, PreFeed, Feed, Hold, TimedOut, Fault };
	enum class Source : std::uint8_t { Remote, Vision };
	enum class Command : std::uint8_t { Stop, Prepare, Fire };
	bool Step(Source source, Command request, const JointState& motor,
		  float dt_s, std::uint64_t now_ns, float& torque_nm);

	TriggerConfig config_{};
	Phase phase_ = Phase::FillDetect;
	Source source_ = Source::Remote;
	float fill_time_s_ = 0.0F;
	float target_rad_ = 0.0F;
	std::uint64_t phase_start_ns_ = 0U;
};

} // namespace hr

#endif // HEAVY_ROBOT_MODULE_TRIGGER_H_
