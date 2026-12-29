/* SPDX-License-Identifier: Apache-2.0 */
#pragma once

namespace hr {

// 装头时云台朝向车尾，底盘正前方与该编码器读数相差半圈。
inline constexpr float kPickupYawRad = -1.060F;
inline constexpr float kForwardYawRad = kPickupYawRad + 3.141592653589793F;

} // namespace hr
