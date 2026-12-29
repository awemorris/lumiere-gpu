/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * The cube demo: a cube with the digits 1 to 6 on its faces turns on a
 * display, drawn with Vulkan and shown through VK_KHR_display.
 */

#include "cube.h"

#include <string.h>

/*
 * Runs the demo.
 */
int
main(
	int argc,
	char **argv)
{
	static const float background[3] = { 0.07f, 0.10f, 0.17f };
	struct demo_options options;
	struct demo_app app;
	struct cube cube;
	VkResult error;
	int status;

	/* Reads the command line. */
	status = demo_options_parse(argc, argv, 0, &options);
	if (status != 0) {
		demo_usage(stderr, "cube", 0);
		return 1;
	}
	if (options.help != 0) {
		demo_usage(stdout, "cube", 0);
		return 0;
	}
	if (options.list != 0)
		return demo_list("cube");

	/* Opens the device and the render target, then makes the cube. */
	memset(&cube, 0, sizeof(cube));
	error = demo_app_open(&app, "cube", &options, 0, background);
	if (error == VK_SUCCESS)
		error = cube_create(&cube, &app);

	/* Draws until the frame limit or a signal. */
	if (error == VK_SUCCESS)
		error = demo_app_run(&app, cube_record, &cube);

	/* Reports a failure, then releases everything. */
	status = 0;
	if (error != VK_SUCCESS) {
		demo_app_report(&app, error);
		status = 1;
	}
	cube_destroy(&cube);
	demo_app_close(&app);

	/* Succeeded or failed, as reported. */
	return status;
}
