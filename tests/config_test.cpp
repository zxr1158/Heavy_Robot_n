/* SPDX-License-Identifier: Apache-2.0 */

#include "heavy_robot/config/config.h"

#include <limits>

int main()
{
	hr::Options options{};
	if (!ValidOptions(options) || options.cycle_us != 600U) return 1;
	options.cycle_us = 0;
	if (ValidOptions(options)) return 2;
	options = {};
	options.head_test_slot = 1;
	if (ValidOptions(options)) return 3;
	options.head_test_slot = 2;
	options.unsynced_slide = true;
	if (ValidOptions(options)) return 4;
	options = {};
	options.limits.current_a = std::numeric_limits<float>::infinity();
	if (ValidOptions(options)) return 5;
	return 0;
}
