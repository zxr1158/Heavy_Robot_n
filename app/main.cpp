/* SPDX-License-Identifier: Apache-2.0 */

#include <cstdio>
#include <cstdlib>

#include "heavy_robot/runtime/application.h"
#include "heavy_robot/config/config.h"

int main(int argc, char**)
{
	if (argc != 1) {
		std::fprintf(stderr, "No arguments supported. Edit Options in config.h and rebuild.\n");
		return EXIT_FAILURE;
	}
	const hr::Options options{};
	if (!hr::ValidOptions(options)) {
		std::fprintf(stderr, "Invalid defaults in config.h\n");
		return EXIT_FAILURE;
	}
	hr::Application application(options);

	return application.Run();
}
