/* SPDX-License-Identifier: Apache-2.0 */

/* Routes board feedback and output slots to the Pitch and Friction modules. */

#ifndef HEAVY_ROBOT_CONTROL_LAUNCHER_CONTROL_H_
#define HEAVY_ROBOT_CONTROL_LAUNCHER_CONTROL_H_

#include <array>
#include <cstddef>

#include "heavy_robot/control/board_control.h"
#include "heavy_robot/module/friction.h"
#include "heavy_robot/module/pitch.h"

namespace hr {

struct LauncherControlConfig {
	PitchConfig pitch{};
	FrictionConfig friction{};
};

class LauncherControl final : public BoardControl {
public:
	LauncherControl(const LauncherControlConfig& config =
				LauncherControlConfig{},
			const MotorRole* roles = nullptr,
			std::size_t role_count = 0U);

	void Configure(const LauncherControlConfig& config,
		       const MotorRole* roles, std::size_t role_count);
	void Reset() override;
	void Step(const RobotState& state, MotorOutput& out) override;

	/*
	 * Relative vision pitch increment: the module adds `pitch_rad` to the
	 * current mechanism angle on each new sample and clamps the result to
	 * [pitch.min_rad, pitch.max_rad]. Call it whenever a new vision sample
	 * arrives, from any thread. Call with valid=false (or stop refreshing) to
	 * hand the pitch back to the left stick. Non-finite values are ignored as
	 * if valid were false.
	 */
	void SetVisionTarget(float pitch_rad, bool valid = true);
	void ClearVisionTarget();

	bool Armed() const override { return pitch_.Armed(); }
	float PitchTargetRad() const { return pitch_.TargetRad(); }
	bool PitchVisionActive() const { return pitch_.VisionActive(); }
	float PitchVisionTargetRad() const { return pitch_.LastVisionTargetRad(); }

private:
	std::size_t role_count_ = 0U;
	std::size_t pitch_slot_ = kNoSlot;
	Pitch pitch_{};

	std::array<std::size_t, kFrictionWheelCount> friction_slots_{};
	std::size_t friction_count_ = 0U;
	Friction friction_{};
};

} // namespace hr

#endif // HEAVY_ROBOT_CONTROL_LAUNCHER_CONTROL_H_
