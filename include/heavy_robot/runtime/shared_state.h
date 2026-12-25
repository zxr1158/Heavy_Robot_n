/* SPDX-License-Identifier: Apache-2.0 */

/*
 * State shared between threads. The cyclic thread uses try_lock so a slow
 * consumer can delay only its own snapshot.
 */

#ifndef HEAVY_ROBOT_SHARED_STATE_H_
#define HEAVY_ROBOT_SHARED_STATE_H_

#include <array>
#include <cstdint>
#include <mutex>

#include "heavy_robot/model/robot_state.h"
#include "heavy_robot/module/gantry.h"
#include "heavy_robot/ethercat/profile.h"
#include "heavy_robot/runtime/snapshot.h"
#include "heavy_robot/module/head_latch.h"

namespace hr {

struct SharedState {
	std::mutex mutex;
	std::array<SlaveSnapshot, kMaxSlaves> snapshots{};
	GantryStatus gantry_status{};
	LatchStatus latch_status{};
};

} // namespace hr

#endif // HEAVY_ROBOT_SHARED_STATE_H_
