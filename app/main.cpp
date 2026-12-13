/* SPDX-License-Identifier: Apache-2.0 */

#include <cstdio>
#include <cstdlib>
#include <string>

#include "heavy_robot/application.h"
#include "heavy_robot/config.h"

int main(int argc, char** argv)
{
	hr::Options options;
	std::string error;

	switch (hr::ParseOptions(argc, argv, options, error)) {
	case hr::ParseResult::Help:
		hr::PrintUsage(argv[0], options);
		return EXIT_SUCCESS;
	case hr::ParseResult::Error:
		std::fprintf(stderr, "ERROR: %s\n", error.c_str());
		hr::PrintUsage(argv[0], options);
		return EXIT_FAILURE;
	case hr::ParseResult::Ok:
		break;
	}

	hr::Application application(options);

	return application.Run();
}
