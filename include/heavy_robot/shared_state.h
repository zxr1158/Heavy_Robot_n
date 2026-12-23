/* SPDX-License-Identifier: Apache-2.0 */

/*
 * State shared between threads. The cyclic thread uses try_lock so a slow
 * consumer can delay only its own snapshot; command writes are committed
 * under the same mutex.
 *
 * Manual console commands are kept as one word per motor slot. They are not
 * a process image any more: the wire layer turns each word into the slot's
 * protocol frame when the control loop is off.
 */

#ifndef HEAVY_ROBOT_SHARED_STATE_H_
#define HEAVY_ROBOT_SHARED_STATE_H_

#include <array>
#include <cstdint>
#include <mutex>

#include "heavy_robot/model/robot_state.h"
#include "heavy_robot/module/gantry.h"
#include "heavy_robot/profile.h"
#include "heavy_robot/snapshot.h"
#include "heavy_robot/module/head_slide.h"
#include "heavy_robot/module/head_latch.h"

namespace hr {

struct SharedState {
	std::mutex mutex;
	std::array<std::array<MotorCommand, wire::kMaxMotorSlots>, kMaxSlaves>
		manual{};
	std::array<SlaveSnapshot, kMaxSlaves> snapshots{};
	GantryStatus gantry_status{};
	HeadSlideStatus slide_status{};
	LatchStatus latch_status{};
};

} // namespace hr

#endif // HEAVY_ROBOT_SHARED_STATE_H_
