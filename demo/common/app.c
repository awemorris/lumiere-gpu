/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * The shared part of the demos: command line, device and render target, and
 * the frame loop with one frame in flight.
 */

#include "app.h"

#include <errno.h>
#include <math.h>
#include <signal.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

/* The size of offscreen images when --size is not given. */
#define APP_OFFSCREEN_WIDTH	640U
#define APP_OFFSCREEN_HEIGHT	480U

/* How many replaced swapchains in a row are tolerated. */
#define APP_RECREATE_LIMIT	16U

/* Set by SIGINT or SIGTERM to end the frame loop, so the display is given back. */
static volatile sig_atomic_t app_stop;

static int app_option_value(const char *argument, const char *name, const char **value);
static int app_option_number(const char *text, uint32_t *number);
static int app_option_size(const char *text, uint32_t *width, uint32_t *height);
static VkResult app_instance(const char *name, int display, VkInstance *instance);
static VkResult app_select(struct demo_app *app);
static int app_queue_family(struct demo_app *app, VkPhysicalDevice physical, uint32_t *family);
static VkResult app_device(struct demo_app *app);
static VkResult app_formats(struct demo_app *app, int srgb);
static VkResult app_pass(struct demo_app *app);
static VkResult app_depth(struct demo_app *app);
static VkResult app_offscreen(struct demo_app *app);
static VkResult app_targets(struct demo_app *app);
static void app_targets_free(struct demo_app *app);
static VkResult app_view(struct demo_app *app, VkImage image, VkFormat format, VkImageAspectFlags aspect, VkImageView *view);
static VkResult app_commands(struct demo_app *app);
static VkResult app_recreate(struct demo_app *app);
static VkResult app_frame(struct demo_app *app, demo_record_fn record, void *context, double seconds);
static VkResult app_save(struct demo_app *app, const char *path);
static double app_seconds(const struct timespec *from, const struct timespec *to);
static void app_signal(int number);
static float app_linear(float channel);

/*
 * Reads the command line into options.
 *
 * model_options nonzero accepts --model and --clip.  Returns 0, or -1 after
 * printing what was wrong.
 */
int
demo_options_parse(
	int argc,
	char **argv,
	int model_options,
	struct demo_options *options)
{
	const char *value;
	char *end;
	int index;
	int match;
	int status;

	/* Starts from the defaults. */
	memset(options, 0, sizeof(*options));

	/* Takes each argument in turn. */
	for (index = 1; index < argc; index++) {
		match = strcmp(argv[index], "--offscreen");
		if (match == 0) {
			options->offscreen = 1;
			continue;
		}
		match = strcmp(argv[index], "--list");
		if (match == 0) {
			options->list = 1;
			continue;
		}
		match = strcmp(argv[index], "--help");
		if (match == 0) {
			options->help = 1;
			continue;
		}

		/* The number of frames. */
		if (app_option_value(argv[index], "--frames=", &value) != 0) {
			status = app_option_number(value, &options->frames);
			if (status != 0)
				break;
			continue;
		}

		/* The mode or image size. */
		if (app_option_value(argv[index], "--size=", &value) != 0) {
			status = app_option_size(value, &options->width, &options->height);
			if (status != 0)
				break;
			continue;
		}

		/* The physical device. */
		if (app_option_value(argv[index], "--gpu=", &value) != 0) {
			status = app_option_number(value, &options->gpu);
			if (status != 0)
				break;
			options->gpu_set = 1;
			continue;
		}

		/* The file the last frame goes to. */
		if (app_option_value(argv[index], "--save=", &value) != 0) {
			options->save = value;
			continue;
		}

		/* The fixed time of every frame. */
		if (app_option_value(argv[index], "--time=", &value) != 0) {
			errno = 0;
			options->time = strtod(value, &end);
			if (*value == '\0' || *end != '\0' || errno != 0 || !(options->time >= 0.0))
				break;
			options->time_set = 1;
			continue;
		}

		/* The model and clip, for the demos that have them. */
		if (model_options != 0 && app_option_value(argv[index], "--model=", &value) != 0) {
			options->model = value;
			continue;
		}
		if (model_options != 0 && app_option_value(argv[index], "--clip=", &value) != 0) {
			options->clip = value;
			continue;
		}

		break;
	}

	/* An argument that did not parse ends the loop early. */
	if (index < argc) {
		fprintf(stderr, "invalid argument: %s\n", argv[index]);
		return -1;
	}

	/* A saved file and a fixed time only make sense without a display. */
	if (!options->offscreen && (options->save != NULL || options->time_set != 0)) {
		fprintf(stderr, "--save and --time need --offscreen\n");
		return -1;
	}

	/* Succeeded: the options are read. */
	return 0;
}

/*
 * Prints how to call a demo.
 */
void
demo_usage(
	FILE *file,
	const char *name,
	int model_options)
{
	/* The options every demo takes. */
	fprintf(file, "usage: %s [options]\n", name);
	fprintf(file, "  (none)            full screen on the first display of the GPU; Ctrl+C ends\n");
	fprintf(file, "  --frames=N        end after N frames (0: no limit, the default)\n");
	fprintf(file, "  --size=WxH        display mode, or image size offscreen (default 640x480 offscreen)\n");
	fprintf(file, "  --gpu=N           use physical device N\n");
	fprintf(file, "  --offscreen       draw into an image, without a display\n");
	fprintf(file, "  --save=FILE       write the last offscreen frame as a PPM file\n");
	fprintf(file, "  --time=SECONDS    draw every offscreen frame at this time\n");
	fprintf(file, "  --list            list the GPUs, displays and modes\n");
	fprintf(file, "  --help            this text\n");

	/* The options of the model demo. */
	if (model_options != 0) {
		fprintf(file, "  --model=DIR       directory of the model\n");
		fprintf(file, "  --clip=NAME       repeat one animation clip\n");
	}

	/* Succeeded: the usage is printed. */
	return;
}

/*
 * Lists the physical devices with their displays and modes.
 *
 * Returns the exit status.
 */
int
demo_list(
	const char *name)
{
	VkInstance instance;
	VkPhysicalDevice *devices;
	VkPhysicalDeviceProperties properties;
	uint32_t count;
	uint32_t index;
	VkResult error;

	/* The instance with the display extensions. */
	error = app_instance(name, 1, &instance);
	if (error != VK_SUCCESS) {
		fprintf(stderr, "%s: cannot create a Vulkan instance with VK_KHR_display: %s\n", name, demo_result_name(error));
		return 1;
	}

	/* Sizes the device list. */
	count = 0U;
	devices = NULL;
	error = vkEnumeratePhysicalDevices(instance, &count, NULL);
	if (error == VK_SUCCESS && count != 0U) {
		devices = calloc(count, sizeof(*devices));
		if (devices == NULL)
			error = VK_ERROR_OUT_OF_HOST_MEMORY;
		else
			error = vkEnumeratePhysicalDevices(instance, &count, devices);
	}

	/* Prints each device and what it can show on. */
	for (index = 0U; error == VK_SUCCESS && index < count; index++) {
		vkGetPhysicalDeviceProperties(devices[index], &properties);
		printf("gpu %u: %s\n", index, properties.deviceName);
		error = demo_display_list(devices[index]);
	}
	free(devices);
	vkDestroyInstance(instance, NULL);

	/* Reports a failed listing. */
	if (error != VK_SUCCESS) {
		fprintf(stderr, "%s: cannot list the displays: %s\n", name, demo_result_name(error));
		return 1;
	}

	/* A Vulkan with no device has nothing to show. */
	if (count == 0U) {
		fprintf(stderr, "%s: no Vulkan physical device\n", name);
		return 1;
	}

	/* Succeeded: everything was listed. */
	return 0;
}

/*
 * Creates the device, the render target and the render pass.
 *
 * srgb asks for an sRGB target, so that shader output is encoded on write.
 * clear is the background as screen bytes (0 to 1).  On failure the caller
 * calls demo_app_report and demo_app_close.
 */
VkResult
demo_app_open(
	struct demo_app *app,
	const char *name,
	const struct demo_options *options,
	int srgb,
	const float clear[3])
{
	VkResult error;

	/* Starts with nothing owned. */
	memset(app, 0, sizeof(*app));
	app->name = name;
	app->options = options;
	memcpy(app->clear, clear, sizeof(app->clear));

	/* The instance, with the display extensions unless offscreen. */
	app->operation = "create the Vulkan instance";
	error = app_instance(name, !options->offscreen, &app->instance);
	if (error != VK_SUCCESS)
		return error;

	/* The physical device, its display surface and its queue family. */
	error = app_select(app);
	if (error != VK_SUCCESS)
		return error;

	/* The logical device and its queue. */
	error = app_device(app);
	if (error != VK_SUCCESS)
		return error;

	/* The swapchain, or the size and format of the offscreen image. */
	error = app_formats(app, srgb);
	if (error != VK_SUCCESS)
		return error;

	/* The render pass with one color and one depth attachment. */
	error = app_pass(app);
	if (error != VK_SUCCESS)
		return error;

	/* The command buffer and the synchronization objects. */
	error = app_commands(app);
	if (error != VK_SUCCESS)
		return error;

	/* The offscreen image, the depth image and a framebuffer per image. */
	if (options->offscreen) {
		error = app_offscreen(app);
		if (error != VK_SUCCESS)
			return error;
	}
	error = app_depth(app);
	if (error != VK_SUCCESS)
		return error;
	error = app_targets(app);
	if (error != VK_SUCCESS)
		return error;

	/* Succeeded: the demo can create its resources. */
	return VK_SUCCESS;
}

/*
 * Draws frames until the frame limit or a signal, then saves the last one
 * when --save asked for it.
 */
VkResult
demo_app_run(
	struct demo_app *app,
	demo_record_fn record,
	void *context)
{
	const struct demo_options *options;
	struct sigaction action;
	struct timespec start;
	struct timespec second;
	struct timespec now;
	uint32_t frames;
	uint32_t second_frames;
	uint32_t stale;
	double elapsed;
	double seconds;
	VkResult error;

	/* A signal ends the loop between frames, so everything is released. */
	app_stop = 0;
	memset(&action, 0, sizeof(action));
	action.sa_handler = app_signal;
	sigemptyset(&action.sa_mask);
	sigaction(SIGINT, &action, NULL);
	sigaction(SIGTERM, &action, NULL);

	/* The clock the animation follows. */
	options = app->options;
	clock_gettime(CLOCK_MONOTONIC, &start);
	second = start;
	frames = 0U;
	second_frames = 0U;
	stale = 0U;

	/* Draws one frame at a time. */
	while (app_stop == 0 && (options->frames == 0U || frames < options->frames)) {
		/* The time of this frame, fixed by --time when given. */
		clock_gettime(CLOCK_MONOTONIC, &now);
		seconds = app_seconds(&start, &now);
		if (options->time_set != 0)
			seconds = options->time;

		/* Draws it; a swapchain the display no longer accepts is replaced. */
		error = app_frame(app, record, context, seconds);
		if (error == VK_ERROR_OUT_OF_DATE_KHR) {
			stale++;
			if (stale > APP_RECREATE_LIMIT)
				return error;
			error = app_recreate(app);
			if (error != VK_SUCCESS)
				return error;
			continue;
		}
		if (error != VK_SUCCESS && error != VK_SUBOPTIMAL_KHR)
			return error;
		stale = 0U;
		frames++;
		second_frames++;

		/* A presented but mismatched swapchain is replaced before the next frame. */
		if (error == VK_SUBOPTIMAL_KHR) {
			error = app_recreate(app);
			if (error != VK_SUCCESS)
				return error;
		}

		/* Reports the frame rate once a second while showing. */
		clock_gettime(CLOCK_MONOTONIC, &now);
		elapsed = app_seconds(&second, &now);
		if (!options->offscreen && elapsed >= 1.0) {
			printf("%s: %ux%u %.1f fps\n", app->name, app->extent.width, app->extent.height, (double)second_frames / elapsed);
			fflush(stdout);
			second = now;
			second_frames = 0U;
		}
	}

	/* Every frame has finished before anything is read or released. */
	app->operation = "wait for the device";
	error = vkDeviceWaitIdle(app->device);
	if (error != VK_SUCCESS)
		return error;

	/* The last frame goes to the file asked for. */
	if (options->save != NULL && frames != 0U) {
		error = app_save(app, options->save);
		if (error != VK_SUCCESS)
			return error;
	}

	/* Succeeded: the run ended normally. */
	return VK_SUCCESS;
}

/*
 * Releases every object of the app, giving the display back.
 *
 * The demo releases its own objects first, after vkDeviceWaitIdle.
 */
void
demo_app_close(
	struct demo_app *app)
{
	/* The device's objects, when a device was made. */
	if (app->device != VK_NULL_HANDLE) {
		vkDeviceWaitIdle(app->device);
		app_targets_free(app);
		if (app->depth_view != VK_NULL_HANDLE)
			vkDestroyImageView(app->device, app->depth_view, NULL);
		if (app->depth != VK_NULL_HANDLE)
			vkDestroyImage(app->device, app->depth, NULL);
		if (app->depth_memory != VK_NULL_HANDLE)
			vkFreeMemory(app->device, app->depth_memory, NULL);
		if (app->offscreen != VK_NULL_HANDLE)
			vkDestroyImage(app->device, app->offscreen, NULL);
		if (app->offscreen_memory != VK_NULL_HANDLE)
			vkFreeMemory(app->device, app->offscreen_memory, NULL);
		if (app->pass != VK_NULL_HANDLE)
			vkDestroyRenderPass(app->device, app->pass, NULL);
		if (app->acquired != VK_NULL_HANDLE)
			vkDestroySemaphore(app->device, app->acquired, NULL);
		if (app->fence != VK_NULL_HANDLE)
			vkDestroyFence(app->device, app->fence, NULL);
		if (app->pool != VK_NULL_HANDLE)
			vkDestroyCommandPool(app->device, app->pool, NULL);
	}

	/* The display goes with its swapchain before the device. */
	if (app->instance != VK_NULL_HANDLE)
		demo_display_close(app->instance, app->device, &app->display);
	if (app->device != VK_NULL_HANDLE)
		vkDestroyDevice(app->device, NULL);
	if (app->instance != VK_NULL_HANDLE)
		vkDestroyInstance(app->instance, NULL);
	memset(app, 0, sizeof(*app));

	/* Succeeded: nothing is left. */
	return;
}

/*
 * Prints why the app failed.
 */
void
demo_app_report(
	const struct demo_app *app,
	VkResult error)
{
	/* The step that failed and what Vulkan said. */
	fprintf(stderr, "%s: cannot %s: %s\n", app->name, app->operation, demo_result_name(error));

	/* A display run says what it needs to find a display. */
	if (!app->options->offscreen && app->display.swapchain == VK_NULL_HANDLE) {
		if (app->instance == VK_NULL_HANDLE && error == VK_ERROR_EXTENSION_NOT_PRESENT) {
			fprintf(stderr,
				"%s: this Vulkan driver does not offer VK_KHR_display, so it cannot drive a display; "
				"use --offscreen --save=FILE\n",
				app->name);
		} else {
			fprintf(stderr,
				"%s: no display could be used: check that one is connected (--list shows displays and modes); "
				"a desktop (compositor) that holds the display keeps it from other programs, "
				"so run from a text console, or use --offscreen --save=FILE\n",
				app->name);
		}
	}

	/* Succeeded: the failure is reported. */
	return;
}

/*
 * Returns the name of a Vulkan result.
 */
const char *
demo_result_name(
	VkResult error)
{
	/* The results the demos can meet. */
	switch (error) {
	case VK_SUCCESS:
		return "VK_SUCCESS";
	case VK_NOT_READY:
		return "VK_NOT_READY";
	case VK_TIMEOUT:
		return "VK_TIMEOUT";
	case VK_INCOMPLETE:
		return "VK_INCOMPLETE";
	case VK_ERROR_OUT_OF_HOST_MEMORY:
		return "VK_ERROR_OUT_OF_HOST_MEMORY";
	case VK_ERROR_OUT_OF_DEVICE_MEMORY:
		return "VK_ERROR_OUT_OF_DEVICE_MEMORY";
	case VK_ERROR_INITIALIZATION_FAILED:
		return "VK_ERROR_INITIALIZATION_FAILED";
	case VK_ERROR_DEVICE_LOST:
		return "VK_ERROR_DEVICE_LOST";
	case VK_ERROR_MEMORY_MAP_FAILED:
		return "VK_ERROR_MEMORY_MAP_FAILED";
	case VK_ERROR_LAYER_NOT_PRESENT:
		return "VK_ERROR_LAYER_NOT_PRESENT";
	case VK_ERROR_EXTENSION_NOT_PRESENT:
		return "VK_ERROR_EXTENSION_NOT_PRESENT";
	case VK_ERROR_FEATURE_NOT_PRESENT:
		return "VK_ERROR_FEATURE_NOT_PRESENT";
	case VK_ERROR_INCOMPATIBLE_DRIVER:
		return "VK_ERROR_INCOMPATIBLE_DRIVER";
	case VK_ERROR_TOO_MANY_OBJECTS:
		return "VK_ERROR_TOO_MANY_OBJECTS";
	case VK_ERROR_FORMAT_NOT_SUPPORTED:
		return "VK_ERROR_FORMAT_NOT_SUPPORTED";
	case VK_ERROR_SURFACE_LOST_KHR:
		return "VK_ERROR_SURFACE_LOST_KHR";
	case VK_ERROR_NATIVE_WINDOW_IN_USE_KHR:
		return "VK_ERROR_NATIVE_WINDOW_IN_USE_KHR";
	case VK_SUBOPTIMAL_KHR:
		return "VK_SUBOPTIMAL_KHR";
	case VK_ERROR_OUT_OF_DATE_KHR:
		return "VK_ERROR_OUT_OF_DATE_KHR";
	default:
		break;
	}

	/* Anything else. */
	return "unknown VkResult";
}

/*
 * Allocates memory of the first type that the requirements allow and that has
 * the flags.
 */
VkResult
demo_memory_allocate(
	struct demo_app *app,
	const VkMemoryRequirements *requirements,
	VkMemoryPropertyFlags flags,
	VkDeviceMemory *memory)
{
	VkMemoryAllocateInfo allocate;
	uint32_t index;
	VkResult error;

	/* Finds a fitting memory type. */
	for (index = 0U; index < app->memory.memoryTypeCount; index++) {
		if ((requirements->memoryTypeBits & (1U << index)) == 0U)
			continue;
		if ((app->memory.memoryTypes[index].propertyFlags & flags) == flags)
			break;
	}

	/* The device has none. */
	app->operation = "find a memory type";
	if (index == app->memory.memoryTypeCount)
		return VK_ERROR_FEATURE_NOT_PRESENT;

	/* Allocates from it. */
	memset(&allocate, 0, sizeof(allocate));
	allocate.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
	allocate.allocationSize = requirements->size;
	allocate.memoryTypeIndex = index;
	app->operation = "allocate memory";
	error = vkAllocateMemory(app->device, &allocate, NULL, memory);
	if (error != VK_SUCCESS)
		return error;

	/* Succeeded: the caller owns the memory. */
	return VK_SUCCESS;
}

/*
 * Creates a buffer in host-visible, coherent memory and copies data into it
 * when data is not NULL.
 */
VkResult
demo_buffer_create(
	struct demo_app *app,
	VkDeviceSize size,
	VkBufferUsageFlags usage,
	const void *data,
	VkBuffer *buffer,
	VkDeviceMemory *memory)
{
	VkBufferCreateInfo create;
	VkMemoryRequirements requirements;
	void *mapping;
	VkResult error;

	/* The buffer object. */
	memset(&create, 0, sizeof(create));
	create.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
	create.size = size;
	create.usage = usage;
	create.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
	app->operation = "create a buffer";
	error = vkCreateBuffer(app->device, &create, NULL, buffer);
	if (error != VK_SUCCESS)
		return error;

	/* Its memory. */
	vkGetBufferMemoryRequirements(app->device, *buffer, &requirements);
	error = demo_memory_allocate(app, &requirements, VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, memory);
	if (error != VK_SUCCESS)
		return error;
	app->operation = "bind buffer memory";
	error = vkBindBufferMemory(app->device, *buffer, *memory, 0U);
	if (error != VK_SUCCESS)
		return error;

	/* The first contents; coherent memory needs no flush. */
	if (data != NULL) {
		app->operation = "map a buffer";
		error = vkMapMemory(app->device, *memory, 0U, size, 0U, &mapping);
		if (error != VK_SUCCESS)
			return error;
		memcpy(mapping, data, (size_t)size);
		vkUnmapMemory(app->device, *memory);
	}

	/* Succeeded: the buffer is bound and filled. */
	return VK_SUCCESS;
}

/*
 * Creates a device-local, optimally tiled 2D image (or image array).
 */
VkResult
demo_image_create(
	struct demo_app *app,
	VkFormat format,
	uint32_t width,
	uint32_t height,
	uint32_t layers,
	uint32_t levels,
	VkImageUsageFlags usage,
	VkImage *image,
	VkDeviceMemory *memory)
{
	VkImageCreateInfo create;
	VkMemoryRequirements requirements;
	VkResult error;

	/* The image object. */
	memset(&create, 0, sizeof(create));
	create.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
	create.imageType = VK_IMAGE_TYPE_2D;
	create.format = format;
	create.extent.width = width;
	create.extent.height = height;
	create.extent.depth = 1U;
	create.mipLevels = levels;
	create.arrayLayers = layers;
	create.samples = VK_SAMPLE_COUNT_1_BIT;
	create.tiling = VK_IMAGE_TILING_OPTIMAL;
	create.usage = usage;
	create.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
	create.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
	app->operation = "create an image";
	error = vkCreateImage(app->device, &create, NULL, image);
	if (error != VK_SUCCESS)
		return error;

	/* Its memory. */
	vkGetImageMemoryRequirements(app->device, *image, &requirements);
	error = demo_memory_allocate(app, &requirements, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, memory);
	if (error != VK_SUCCESS)
		return error;
	app->operation = "bind image memory";
	error = vkBindImageMemory(app->device, *image, *memory, 0U);
	if (error != VK_SUCCESS)
		return error;

	/* Succeeded: the image is bound. */
	return VK_SUCCESS;
}

/*
 * Creates a shader module from SPIR-V words.
 */
VkResult
demo_shader_module(
	struct demo_app *app,
	const uint32_t *words,
	size_t size,
	VkShaderModule *module)
{
	VkShaderModuleCreateInfo create;
	VkResult error;

	/* Hands the words to the driver. */
	memset(&create, 0, sizeof(create));
	create.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
	create.codeSize = size;
	create.pCode = words;
	app->operation = "create a shader module";
	error = vkCreateShaderModule(app->device, &create, NULL, module);
	if (error != VK_SUCCESS)
		return error;

	/* Succeeded: the module can be used in a pipeline. */
	return VK_SUCCESS;
}

/*
 * Starts recording the app's command buffer for a one-time submission.
 */
VkResult
demo_commands_begin(
	struct demo_app *app)
{
	VkCommandBufferBeginInfo begin;
	VkResult error;

	/* The previous submission has been waited for, so the buffer is free. */
	app->operation = "reset the command buffer";
	error = vkResetCommandBuffer(app->command, 0U);
	if (error != VK_SUCCESS)
		return error;

	/* Each recording is submitted once. */
	memset(&begin, 0, sizeof(begin));
	begin.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
	begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
	app->operation = "begin the command buffer";
	error = vkBeginCommandBuffer(app->command, &begin);
	if (error != VK_SUCCESS)
		return error;

	/* Succeeded: commands can be recorded. */
	return VK_SUCCESS;
}

/*
 * Ends the command buffer, submits it and waits until the GPU has finished.
 */
VkResult
demo_commands_run(
	struct demo_app *app)
{
	VkSubmitInfo submit;
	VkResult error;

	/* Closes the recording. */
	app->operation = "end the command buffer";
	error = vkEndCommandBuffer(app->command);
	if (error != VK_SUCCESS)
		return error;

	/* The fence reports this submission. */
	app->operation = "reset the fence";
	error = vkResetFences(app->device, 1U, &app->fence);
	if (error != VK_SUCCESS)
		return error;

	/* Submits and waits. */
	memset(&submit, 0, sizeof(submit));
	submit.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
	submit.commandBufferCount = 1U;
	submit.pCommandBuffers = &app->command;
	app->operation = "submit commands";
	error = vkQueueSubmit(app->queue, 1U, &submit, app->fence);
	if (error != VK_SUCCESS)
		return error;
	app->operation = "wait for the GPU";
	error = vkWaitForFences(app->device, 1U, &app->fence, VK_TRUE, DEMO_GPU_TIMEOUT);
	if (error != VK_SUCCESS)
		return error;

	/* Succeeded: the commands have run. */
	return VK_SUCCESS;
}

/* Reports nonzero when argument starts with name, and points value past it. */
static int
app_option_value(
	const char *argument,
	const char *name,
	const char **value)
{
	size_t length;
	int match;

	/* Compares the option name including its equals sign. */
	length = strlen(name);
	match = strncmp(argument, name, length);
	if (match != 0)
		return 0;

	/* The value follows. */
	*value = argument + length;
	return 1;
}

/* Reads an unsigned decimal number; returns -1 for anything else. */
static int
app_option_number(
	const char *text,
	uint32_t *number)
{
	unsigned long parsed;
	char *end;

	/* Refuses an empty value and a sign. */
	if (*text < '0' || *text > '9')
		return -1;

	/* Reads the digits. */
	errno = 0;
	parsed = strtoul(text, &end, 10);
	if (*end != '\0' || errno != 0 || parsed > 0xFFFFFFFFUL)
		return -1;
	*number = (uint32_t)parsed;

	/* Succeeded: the number is read. */
	return 0;
}

/* Reads a size of the form WxH; returns -1 for anything else. */
static int
app_option_size(
	const char *text,
	uint32_t *width,
	uint32_t *height)
{
	unsigned first;
	unsigned second;
	char extra;
	int fields;

	/* Two numbers joined by an x, and nothing after. */
	fields = sscanf(text, "%ux%u%c", &first, &second, &extra);
	if (fields != 2)
		return -1;

	/* A size that cannot be drawn is refused. */
	if (first == 0U || second == 0U || first > 16384U || second > 16384U)
		return -1;
	*width = first;
	*height = second;

	/* Succeeded: the size is read. */
	return 0;
}

/* Creates a Vulkan 1.0 instance, with the display extensions when display is nonzero. */
static VkResult
app_instance(
	const char *name,
	int display,
	VkInstance *instance)
{
	static const char *const extensions[2] = {
		VK_KHR_SURFACE_EXTENSION_NAME,
		VK_KHR_DISPLAY_EXTENSION_NAME
	};
	VkApplicationInfo application;
	VkInstanceCreateInfo create;
	VkResult error;

	/* Describes the program. */
	memset(&application, 0, sizeof(application));
	application.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO;
	application.pApplicationName = name;
	application.apiVersion = VK_API_VERSION_1_0;

	/* Offscreen runs need no extension at all. */
	memset(&create, 0, sizeof(create));
	create.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
	create.pApplicationInfo = &application;
	if (display != 0) {
		create.enabledExtensionCount = 2U;
		create.ppEnabledExtensionNames = extensions;
	}
	error = vkCreateInstance(&create, NULL, instance);
	if (error != VK_SUCCESS)
		return error;

	/* Succeeded: the caller owns the instance. */
	return VK_SUCCESS;
}

/*
 * Picks the physical device: the one --gpu names, else the first that has a
 * usable display (the first at all offscreen) and a graphics queue.
 */
static VkResult
app_select(
	struct demo_app *app)
{
	VkPhysicalDevice *devices;
	uint32_t count;
	uint32_t index;
	uint32_t family;
	int usable;
	VkResult error;
	VkResult reason;

	/* Lists the physical devices. */
	app->operation = "list the physical devices";
	count = 0U;
	error = vkEnumeratePhysicalDevices(app->instance, &count, NULL);
	if (error != VK_SUCCESS)
		return error;
	if (count == 0U)
		return VK_ERROR_INITIALIZATION_FAILED;
	devices = calloc(count, sizeof(*devices));
	if (devices == NULL)
		return VK_ERROR_OUT_OF_HOST_MEMORY;
	error = vkEnumeratePhysicalDevices(app->instance, &count, devices);
	if (error != VK_SUCCESS) {
		free(devices);
		return error;
	}

	/* The message names what was missing when no device serves. */
	app->operation = "find a GPU with a graphics queue";
	if (!app->options->offscreen)
		app->operation = "find a GPU with a usable display";
	if (app->options->gpu_set != 0 && app->options->gpu >= count) {
		app->operation = "find the GPU that --gpu names";
		free(devices);
		return VK_ERROR_INITIALIZATION_FAILED;
	}

	/* Takes the first device that serves. */
	reason = VK_ERROR_INITIALIZATION_FAILED;
	for (index = 0U; index < count; index++) {
		if (app->options->gpu_set != 0 && index != app->options->gpu)
			continue;

		/* A display run needs a surface on one of the device's displays. */
		if (!app->options->offscreen) {
			error = demo_display_open(app->instance, devices[index], app->options->width, app->options->height, &app->display);
			if (error != VK_SUCCESS) {
				reason = error;
				continue;
			}
		}

		/* The device needs a graphics queue that can reach that surface. */
		usable = app_queue_family(app, devices[index], &family);
		if (usable != 0) {
			app->physical = devices[index];
			app->family = family;
			break;
		}
		if (!app->options->offscreen)
			demo_display_close(app->instance, VK_NULL_HANDLE, &app->display);
	}
	free(devices);

	/* None served. */
	if (app->physical == VK_NULL_HANDLE)
		return reason;

	/* The limits and memory types guide every later allocation. */
	vkGetPhysicalDeviceMemoryProperties(app->physical, &app->memory);
	vkGetPhysicalDeviceProperties(app->physical, &app->properties);

	/* Succeeded: the device is chosen. */
	return VK_SUCCESS;
}

/* Finds a graphics queue family that can present, or any graphics one offscreen; returns nonzero when found. */
static int
app_queue_family(
	struct demo_app *app,
	VkPhysicalDevice physical,
	uint32_t *family)
{
	VkQueueFamilyProperties *families;
	uint32_t count;
	uint32_t index;
	VkBool32 supported;
	VkResult error;
	int found;

	/* Lists the queue families. */
	count = 0U;
	vkGetPhysicalDeviceQueueFamilyProperties(physical, &count, NULL);
	families = calloc(count + 1U, sizeof(*families));
	if (families == NULL)
		return 0;
	vkGetPhysicalDeviceQueueFamilyProperties(physical, &count, families);

	/* Looks for graphics with presentation. */
	found = 0;
	for (index = 0U; index < count; index++) {
		if ((families[index].queueFlags & VK_QUEUE_GRAPHICS_BIT) == 0U || families[index].queueCount == 0U)
			continue;
		supported = VK_TRUE;
		if (!app->options->offscreen) {
			supported = VK_FALSE;
			error = vkGetPhysicalDeviceSurfaceSupportKHR(physical, index, app->display.surface, &supported);
			if (error != VK_SUCCESS)
				continue;
		}
		if (supported == VK_FALSE)
			continue;
		*family = index;
		found = 1;
		break;
	}
	free(families);

	/* Reports whether a family serves. */
	return found;
}

/* Creates the logical device with one queue. */
static VkResult
app_device(
	struct demo_app *app)
{
	static const char *const extension = VK_KHR_SWAPCHAIN_EXTENSION_NAME;
	VkDeviceQueueCreateInfo queue;
	VkDeviceCreateInfo create;
	float priority;
	VkResult error;

	/* One queue of the chosen family. */
	priority = 1.0f;
	memset(&queue, 0, sizeof(queue));
	queue.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
	queue.queueFamilyIndex = app->family;
	queue.queueCount = 1U;
	queue.pQueuePriorities = &priority;

	/* The swapchain extension only when showing; no optional feature. */
	memset(&create, 0, sizeof(create));
	create.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
	create.queueCreateInfoCount = 1U;
	create.pQueueCreateInfos = &queue;
	if (!app->options->offscreen) {
		create.enabledExtensionCount = 1U;
		create.ppEnabledExtensionNames = &extension;
	}
	app->operation = "create the device";
	error = vkCreateDevice(app->physical, &create, NULL, &app->device);
	if (error != VK_SUCCESS)
		return error;
	vkGetDeviceQueue(app->device, app->family, 0U, &app->queue);

	/* Succeeded: the device and queue are ready. */
	return VK_SUCCESS;
}

/* Creates the swapchain (or sets the offscreen size and format) and picks the depth format. */
static VkResult
app_formats(
	struct demo_app *app,
	int srgb)
{
	static const VkFormat depth_formats[4] = {
		VK_FORMAT_D32_SFLOAT,
		VK_FORMAT_D24_UNORM_S8_UINT,
		VK_FORMAT_D32_SFLOAT_S8_UINT,
		VK_FORMAT_D16_UNORM
	};
	VkFormatProperties properties;
	uint32_t index;
	VkResult error;

	/* The color target. */
	if (app->options->offscreen) {
		app->extent.width = APP_OFFSCREEN_WIDTH;
		app->extent.height = APP_OFFSCREEN_HEIGHT;
		if (app->options->width != 0U) {
			app->extent.width = app->options->width;
			app->extent.height = app->options->height;
		}
		app->color_format = VK_FORMAT_R8G8B8A8_UNORM;
		if (srgb != 0)
			app->color_format = VK_FORMAT_R8G8B8A8_SRGB;
	} else {
		app->operation = "take the display";
		error = demo_display_create_swapchain(app->physical, app->device, app->family, &app->display, srgb);
		if (error != VK_SUCCESS)
			return error;
		app->extent.width = app->display.width;
		app->extent.height = app->display.height;
		app->color_format = app->display.format;
	}

	/* The first depth format usable as an attachment. */
	app->depth_format = VK_FORMAT_UNDEFINED;
	for (index = 0U; index < sizeof(depth_formats) / sizeof(depth_formats[0]); index++) {
		vkGetPhysicalDeviceFormatProperties(app->physical, depth_formats[index], &properties);
		if ((properties.optimalTilingFeatures & VK_FORMAT_FEATURE_DEPTH_STENCIL_ATTACHMENT_BIT) != 0U) {
			app->depth_format = depth_formats[index];
			break;
		}
	}
	app->operation = "find a depth format";
	if (app->depth_format == VK_FORMAT_UNDEFINED)
		return VK_ERROR_FORMAT_NOT_SUPPORTED;

	/* Succeeded: the formats are known. */
	return VK_SUCCESS;
}

/* Creates the render pass that clears and draws one color and depth image. */
static VkResult
app_pass(
	struct demo_app *app)
{
	VkAttachmentDescription attachments[2];
	VkAttachmentReference color;
	VkAttachmentReference depth;
	VkSubpassDescription subpass;
	VkSubpassDependency dependencies[2];
	VkRenderPassCreateInfo create;
	VkResult error;

	/* The color image ends ready to present, or ready to be copied from. */
	memset(attachments, 0, sizeof(attachments));
	attachments[0].format = app->color_format;
	attachments[0].samples = VK_SAMPLE_COUNT_1_BIT;
	attachments[0].loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
	attachments[0].storeOp = VK_ATTACHMENT_STORE_OP_STORE;
	attachments[0].stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
	attachments[0].stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
	attachments[0].initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
	attachments[0].finalLayout = VK_IMAGE_LAYOUT_PRESENT_SRC_KHR;
	if (app->options->offscreen)
		attachments[0].finalLayout = VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL;

	/* The depth values are only needed during the frame. */
	attachments[1].format = app->depth_format;
	attachments[1].samples = VK_SAMPLE_COUNT_1_BIT;
	attachments[1].loadOp = VK_ATTACHMENT_LOAD_OP_CLEAR;
	attachments[1].storeOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
	attachments[1].stencilLoadOp = VK_ATTACHMENT_LOAD_OP_DONT_CARE;
	attachments[1].stencilStoreOp = VK_ATTACHMENT_STORE_OP_DONT_CARE;
	attachments[1].initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
	attachments[1].finalLayout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL;

	/* One subpass draws both. */
	memset(&color, 0, sizeof(color));
	color.attachment = 0U;
	color.layout = VK_IMAGE_LAYOUT_COLOR_ATTACHMENT_OPTIMAL;
	memset(&depth, 0, sizeof(depth));
	depth.attachment = 1U;
	depth.layout = VK_IMAGE_LAYOUT_DEPTH_STENCIL_ATTACHMENT_OPTIMAL;
	memset(&subpass, 0, sizeof(subpass));
	subpass.pipelineBindPoint = VK_PIPELINE_BIND_POINT_GRAPHICS;
	subpass.colorAttachmentCount = 1U;
	subpass.pColorAttachments = &color;
	subpass.pDepthStencilAttachment = &depth;

	/* The frame starts after the image is acquired and ends before a copy. */
	memset(dependencies, 0, sizeof(dependencies));
	dependencies[0].srcSubpass = VK_SUBPASS_EXTERNAL;
	dependencies[0].dstSubpass = 0U;
	dependencies[0].srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_LATE_FRAGMENT_TESTS_BIT;
	dependencies[0].dstStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT | VK_PIPELINE_STAGE_EARLY_FRAGMENT_TESTS_BIT;
	dependencies[0].srcAccessMask = VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
	dependencies[0].dstAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT | VK_ACCESS_DEPTH_STENCIL_ATTACHMENT_WRITE_BIT;
	dependencies[1].srcSubpass = 0U;
	dependencies[1].dstSubpass = VK_SUBPASS_EXTERNAL;
	dependencies[1].srcStageMask = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
	dependencies[1].dstStageMask = VK_PIPELINE_STAGE_TRANSFER_BIT;
	dependencies[1].srcAccessMask = VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT;
	dependencies[1].dstAccessMask = VK_ACCESS_TRANSFER_READ_BIT;

	/* Creates the pass. */
	memset(&create, 0, sizeof(create));
	create.sType = VK_STRUCTURE_TYPE_RENDER_PASS_CREATE_INFO;
	create.attachmentCount = 2U;
	create.pAttachments = attachments;
	create.subpassCount = 1U;
	create.pSubpasses = &subpass;
	create.dependencyCount = 2U;
	create.pDependencies = dependencies;
	app->operation = "create the render pass";
	error = vkCreateRenderPass(app->device, &create, NULL, &app->pass);
	if (error != VK_SUCCESS)
		return error;

	/* Succeeded: the pass is ready. */
	return VK_SUCCESS;
}

/* Creates the depth image at the target's size. */
static VkResult
app_depth(
	struct demo_app *app)
{
	VkImageAspectFlags aspect;
	VkResult error;

	/* The image and its memory. */
	error = demo_image_create(app, app->depth_format, app->extent.width, app->extent.height, 1U, 1U,
				  VK_IMAGE_USAGE_DEPTH_STENCIL_ATTACHMENT_BIT, &app->depth, &app->depth_memory);
	if (error != VK_SUCCESS)
		return error;

	/* The view covers stencil too when the format has it. */
	aspect = VK_IMAGE_ASPECT_DEPTH_BIT;
	if (app->depth_format == VK_FORMAT_D24_UNORM_S8_UINT || app->depth_format == VK_FORMAT_D32_SFLOAT_S8_UINT)
		aspect |= VK_IMAGE_ASPECT_STENCIL_BIT;
	error = app_view(app, app->depth, app->depth_format, aspect, &app->depth_view);
	if (error != VK_SUCCESS)
		return error;

	/* Succeeded: the depth attachment is ready. */
	return VK_SUCCESS;
}

/* Creates the image an offscreen run draws into. */
static VkResult
app_offscreen(
	struct demo_app *app)
{
	VkResult error;

	/* The image is drawn into and copied out of. */
	error = demo_image_create(app, app->color_format, app->extent.width, app->extent.height, 1U, 1U,
				  VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT,
				  &app->offscreen, &app->offscreen_memory);
	if (error != VK_SUCCESS)
		return error;

	/* Succeeded: the image stands in for the swapchain. */
	return VK_SUCCESS;
}

/* Creates a view, a framebuffer and a semaphore for each image. */
static VkResult
app_targets(
	struct demo_app *app)
{
	VkImageView attachments[2];
	VkFramebufferCreateInfo framebuffer;
	VkSemaphoreCreateInfo semaphore;
	VkImage image;
	uint32_t count;
	uint32_t index;
	VkResult error;

	/* One target per swapchain image, or one offscreen. */
	count = 1U;
	if (!app->options->offscreen)
		count = app->display.image_count;
	app->targets = calloc(count, sizeof(*app->targets));
	if (app->targets == NULL) {
		app->operation = "allocate the targets";
		return VK_ERROR_OUT_OF_HOST_MEMORY;
	}
	app->target_count = count;

	/* Fills each target. */
	for (index = 0U; index < count; index++) {
		image = app->offscreen;
		if (!app->options->offscreen)
			image = app->display.images[index];
		error = app_view(app, image, app->color_format, VK_IMAGE_ASPECT_COLOR_BIT, &app->targets[index].view);
		if (error != VK_SUCCESS)
			return error;

		/* The framebuffer joins the color image and the depth image. */
		attachments[0] = app->targets[index].view;
		attachments[1] = app->depth_view;
		memset(&framebuffer, 0, sizeof(framebuffer));
		framebuffer.sType = VK_STRUCTURE_TYPE_FRAMEBUFFER_CREATE_INFO;
		framebuffer.renderPass = app->pass;
		framebuffer.attachmentCount = 2U;
		framebuffer.pAttachments = attachments;
		framebuffer.width = app->extent.width;
		framebuffer.height = app->extent.height;
		framebuffer.layers = 1U;
		app->operation = "create a framebuffer";
		error = vkCreateFramebuffer(app->device, &framebuffer, NULL, &app->targets[index].framebuffer);
		if (error != VK_SUCCESS)
			return error;

		/* The semaphore presentation waits for. */
		memset(&semaphore, 0, sizeof(semaphore));
		semaphore.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;
		app->operation = "create a semaphore";
		error = vkCreateSemaphore(app->device, &semaphore, NULL, &app->targets[index].rendered);
		if (error != VK_SUCCESS)
			return error;
	}

	/* Succeeded: every image can be drawn into. */
	return VK_SUCCESS;
}

/* Releases the targets. */
static void
app_targets_free(
	struct demo_app *app)
{
	uint32_t index;

	/* Framebuffers before the views they use. */
	for (index = 0U; index < app->target_count; index++) {
		if (app->targets[index].rendered != VK_NULL_HANDLE)
			vkDestroySemaphore(app->device, app->targets[index].rendered, NULL);
		if (app->targets[index].framebuffer != VK_NULL_HANDLE)
			vkDestroyFramebuffer(app->device, app->targets[index].framebuffer, NULL);
		if (app->targets[index].view != VK_NULL_HANDLE)
			vkDestroyImageView(app->device, app->targets[index].view, NULL);
	}
	free(app->targets);
	app->targets = NULL;
	app->target_count = 0U;

	/* Succeeded: no target remains. */
	return;
}

/* Creates a 2D view of a whole image. */
static VkResult
app_view(
	struct demo_app *app,
	VkImage image,
	VkFormat format,
	VkImageAspectFlags aspect,
	VkImageView *view)
{
	VkImageViewCreateInfo create;
	VkResult error;

	/* One level, one layer. */
	memset(&create, 0, sizeof(create));
	create.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
	create.image = image;
	create.viewType = VK_IMAGE_VIEW_TYPE_2D;
	create.format = format;
	create.subresourceRange.aspectMask = aspect;
	create.subresourceRange.levelCount = 1U;
	create.subresourceRange.layerCount = 1U;
	app->operation = "create an image view";
	error = vkCreateImageView(app->device, &create, NULL, view);
	if (error != VK_SUCCESS)
		return error;

	/* Succeeded: the caller owns the view. */
	return VK_SUCCESS;
}

/* Creates the command pool, the command buffer, the fence and the acquire semaphore. */
static VkResult
app_commands(
	struct demo_app *app)
{
	VkCommandPoolCreateInfo pool;
	VkCommandBufferAllocateInfo allocate;
	VkFenceCreateInfo fence;
	VkSemaphoreCreateInfo semaphore;
	VkResult error;

	/* A pool whose one buffer is recorded anew each frame. */
	memset(&pool, 0, sizeof(pool));
	pool.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
	pool.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
	pool.queueFamilyIndex = app->family;
	app->operation = "create the command pool";
	error = vkCreateCommandPool(app->device, &pool, NULL, &app->pool);
	if (error != VK_SUCCESS)
		return error;

	/* The buffer. */
	memset(&allocate, 0, sizeof(allocate));
	allocate.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
	allocate.commandPool = app->pool;
	allocate.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
	allocate.commandBufferCount = 1U;
	app->operation = "allocate the command buffer";
	error = vkAllocateCommandBuffers(app->device, &allocate, &app->command);
	if (error != VK_SUCCESS)
		return error;

	/* The fence of the one frame in flight. */
	memset(&fence, 0, sizeof(fence));
	fence.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;
	app->operation = "create the fence";
	error = vkCreateFence(app->device, &fence, NULL, &app->fence);
	if (error != VK_SUCCESS)
		return error;

	/* Signaled when the display releases the acquired image. */
	memset(&semaphore, 0, sizeof(semaphore));
	semaphore.sType = VK_STRUCTURE_TYPE_SEMAPHORE_CREATE_INFO;
	app->operation = "create a semaphore";
	error = vkCreateSemaphore(app->device, &semaphore, NULL, &app->acquired);
	if (error != VK_SUCCESS)
		return error;

	/* Succeeded: frames can be recorded. */
	return VK_SUCCESS;
}

/* Replaces the swapchain and its targets. */
static VkResult
app_recreate(
	struct demo_app *app)
{
	int srgb;
	VkResult error;

	/* Nothing may use the old images. */
	app->operation = "wait for the device";
	error = vkDeviceWaitIdle(app->device);
	if (error != VK_SUCCESS)
		return error;
	app_targets_free(app);
	demo_display_destroy_swapchain(app->device, &app->display);

	/* The same encoding as before, so the render pass still fits. */
	srgb = 0;
	if (app->color_format == VK_FORMAT_B8G8R8A8_SRGB || app->color_format == VK_FORMAT_R8G8B8A8_SRGB)
		srgb = 1;
	app->operation = "replace the swapchain";
	error = demo_display_create_swapchain(app->physical, app->device, app->family, &app->display, srgb);
	if (error != VK_SUCCESS)
		return error;
	if (app->display.format != app->color_format)
		return VK_ERROR_FORMAT_NOT_SUPPORTED;
	error = app_targets(app);
	if (error != VK_SUCCESS)
		return error;

	/* Succeeded: the next frame draws into the new images. */
	return VK_SUCCESS;
}

/* Records, submits and presents one frame, then waits for it. */
static VkResult
app_frame(
	struct demo_app *app,
	demo_record_fn record,
	void *context,
	double seconds)
{
	VkClearValue clear[2];
	VkRenderPassBeginInfo pass;
	VkViewport viewport;
	VkRect2D scissor;
	VkSubmitInfo submit;
	VkPresentInfoKHR present;
	VkPipelineStageFlags stage;
	uint32_t image;
	uint32_t channel;
	VkResult acquired;
	VkResult presented;
	VkResult error;
	int encoded;

	/* The next image the display has released. */
	image = 0U;
	acquired = VK_SUCCESS;
	if (!app->options->offscreen) {
		app->operation = "acquire a swapchain image";
		acquired = vkAcquireNextImageKHR(app->device, app->display.swapchain, DEMO_GPU_TIMEOUT, app->acquired, VK_NULL_HANDLE, &image);
		if (acquired != VK_SUCCESS && acquired != VK_SUBOPTIMAL_KHR)
			return acquired;
	}

	/* Records the frame. */
	error = demo_commands_begin(app);
	if (error != VK_SUCCESS)
		return error;

	/* An sRGB target encodes the clear color, so it is given in linear light. */
	encoded = 0;
	if (app->color_format == VK_FORMAT_B8G8R8A8_SRGB || app->color_format == VK_FORMAT_R8G8B8A8_SRGB)
		encoded = 1;
	memset(clear, 0, sizeof(clear));
	for (channel = 0U; channel < 3U; channel++) {
		clear[0].color.float32[channel] = app->clear[channel];
		if (encoded != 0)
			clear[0].color.float32[channel] = app_linear(app->clear[channel]);
	}
	clear[0].color.float32[3] = 1.0f;
	clear[1].depthStencil.depth = 1.0f;

	/* Begins the pass on the image. */
	memset(&pass, 0, sizeof(pass));
	pass.sType = VK_STRUCTURE_TYPE_RENDER_PASS_BEGIN_INFO;
	pass.renderPass = app->pass;
	pass.framebuffer = app->targets[image].framebuffer;
	pass.renderArea.extent = app->extent;
	pass.clearValueCount = 2U;
	pass.pClearValues = clear;
	vkCmdBeginRenderPass(app->command, &pass, VK_SUBPASS_CONTENTS_INLINE);

	/* The demo's pipelines take the viewport and scissor from here. */
	memset(&viewport, 0, sizeof(viewport));
	viewport.width = (float)app->extent.width;
	viewport.height = (float)app->extent.height;
	viewport.maxDepth = 1.0f;
	vkCmdSetViewport(app->command, 0U, 1U, &viewport);
	memset(&scissor, 0, sizeof(scissor));
	scissor.extent = app->extent;
	vkCmdSetScissor(app->command, 0U, 1U, &scissor);

	/* The demo's draws. */
	record(context, app->command, seconds);
	vkCmdEndRenderPass(app->command);
	app->operation = "end the command buffer";
	error = vkEndCommandBuffer(app->command);
	if (error != VK_SUCCESS)
		return error;

	/* Submits after the image is released, signaling what presentation waits for. */
	app->operation = "reset the fence";
	error = vkResetFences(app->device, 1U, &app->fence);
	if (error != VK_SUCCESS)
		return error;
	stage = VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT;
	memset(&submit, 0, sizeof(submit));
	submit.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
	submit.commandBufferCount = 1U;
	submit.pCommandBuffers = &app->command;
	if (!app->options->offscreen) {
		submit.waitSemaphoreCount = 1U;
		submit.pWaitSemaphores = &app->acquired;
		submit.pWaitDstStageMask = &stage;
		submit.signalSemaphoreCount = 1U;
		submit.pSignalSemaphores = &app->targets[image].rendered;
	}
	app->operation = "submit the frame";
	error = vkQueueSubmit(app->queue, 1U, &submit, app->fence);
	if (error != VK_SUCCESS)
		return error;

	/* Hands the image to the display. */
	presented = VK_SUCCESS;
	if (!app->options->offscreen) {
		memset(&present, 0, sizeof(present));
		present.sType = VK_STRUCTURE_TYPE_PRESENT_INFO_KHR;
		present.waitSemaphoreCount = 1U;
		present.pWaitSemaphores = &app->targets[image].rendered;
		present.swapchainCount = 1U;
		present.pSwapchains = &app->display.swapchain;
		present.pImageIndices = &image;
		presented = vkQueuePresentKHR(app->queue, &present);
	}

	/* The command buffer and the demo's per-frame data are free again after this. */
	app->operation = "wait for the GPU";
	error = vkWaitForFences(app->device, 1U, &app->fence, VK_TRUE, DEMO_GPU_TIMEOUT);
	if (error != VK_SUCCESS)
		return error;

	/* Reports the presentation's result after the frame has finished. */
	app->operation = "present the frame";
	if (presented != VK_SUCCESS)
		return presented;
	if (acquired != VK_SUCCESS)
		return acquired;

	/* Succeeded: the frame is drawn and shown. */
	return VK_SUCCESS;
}

/* Copies the offscreen image to the host and writes it as a binary PPM. */
static VkResult
app_save(
	struct demo_app *app,
	const char *path)
{
	VkBuffer buffer;
	VkDeviceMemory memory;
	VkBufferImageCopy copy;
	VkMemoryBarrier barrier;
	const uint8_t *pixel;
	void *mapping;
	FILE *file;
	uint32_t count;
	uint32_t index;
	size_t written;
	int closed;
	VkResult error;

	/* A host-visible buffer of the image's size. */
	buffer = VK_NULL_HANDLE;
	memory = VK_NULL_HANDLE;
	count = app->extent.width * app->extent.height;
	error = demo_buffer_create(app, (VkDeviceSize)count * 4U, VK_BUFFER_USAGE_TRANSFER_DST_BIT, NULL, &buffer, &memory);
	if (error != VK_SUCCESS)
		goto out;

	/* Copies the image, which the render pass left ready for it. */
	error = demo_commands_begin(app);
	if (error != VK_SUCCESS)
		goto out;
	memset(&copy, 0, sizeof(copy));
	copy.imageSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
	copy.imageSubresource.layerCount = 1U;
	copy.imageExtent.width = app->extent.width;
	copy.imageExtent.height = app->extent.height;
	copy.imageExtent.depth = 1U;
	vkCmdCopyImageToBuffer(app->command, app->offscreen, VK_IMAGE_LAYOUT_TRANSFER_SRC_OPTIMAL, buffer, 1U, &copy);
	memset(&barrier, 0, sizeof(barrier));
	barrier.sType = VK_STRUCTURE_TYPE_MEMORY_BARRIER;
	barrier.srcAccessMask = VK_ACCESS_TRANSFER_WRITE_BIT;
	barrier.dstAccessMask = VK_ACCESS_HOST_READ_BIT;
	vkCmdPipelineBarrier(app->command, VK_PIPELINE_STAGE_TRANSFER_BIT, VK_PIPELINE_STAGE_HOST_BIT, 0U, 1U, &barrier, 0U, NULL, 0U, NULL);
	error = demo_commands_run(app);
	if (error != VK_SUCCESS)
		goto out;
	app->operation = "map the saved frame";
	error = vkMapMemory(app->device, memory, 0U, (VkDeviceSize)count * 4U, 0U, &mapping);
	if (error != VK_SUCCESS)
		goto out;

	/* Writes the pixels as RGB, dropping alpha. */
	app->operation = "write the PPM file";
	error = VK_ERROR_INITIALIZATION_FAILED;
	file = fopen(path, "wb");
	if (file == NULL)
		goto out;
	fprintf(file, "P6\n%u %u\n255\n", app->extent.width, app->extent.height);
	pixel = mapping;
	written = 0U;
	for (index = 0U; index < count; index++) {
		written += fwrite(pixel, 3U, 1U, file);
		pixel += 4;
	}
	closed = fclose(file);
	if (written == count && closed == 0)
		error = VK_SUCCESS;

out:
	/* Releases the copy buffer on every path. */
	if (buffer != VK_NULL_HANDLE)
		vkDestroyBuffer(app->device, buffer, NULL);
	if (memory != VK_NULL_HANDLE)
		vkFreeMemory(app->device, memory, NULL);
	if (error != VK_SUCCESS)
		return error;

	/* Succeeded: the file is written. */
	return VK_SUCCESS;
}

/* Reports the seconds between two monotonic times. */
static double
app_seconds(
	const struct timespec *from,
	const struct timespec *to)
{
	/* The difference of the two times. */
	return (double)(to->tv_sec - from->tv_sec) + (double)(to->tv_nsec - from->tv_nsec) / 1e9;
}

/* Asks the frame loop to end. */
static void
app_signal(
	int number)
{
	/* The loop reads the flag between frames. */
	(void)number;
	app_stop = 1;

	/* Succeeded: the flag is set. */
	return;
}

/* Converts one sRGB channel in [0, 1] to linear light. */
static float
app_linear(
	float channel)
{
	/* The inverse sRGB transfer function. */
	if (channel <= 0.04045f)
		return channel / 12.92f;

	/* The curved part. */
	return powf((channel + 0.055f) / 1.055f, 2.4f);
}
