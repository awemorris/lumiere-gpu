/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * The model demo: an animated model, shown with each of its clips in turn
 * while it slowly turns, drawn with Vulkan and shown through VK_KHR_display.
 *
 * The pose is a function of the time alone: the clips play one after another,
 * each for at least three seconds, and each new clip fades in from the end of
 * the one before it over 0.2 seconds.
 */

#include "aurora.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

/* The model used without --model. */
#ifndef AURORA_MODEL_DIR
#define AURORA_MODEL_DIR	"model"
#endif

/* The turn about the vertical axis, in degrees per second. */
#define MAIN_SPIN_RATE		36.0

/* The shortest time a clip is shown, and the fade into the next one, in seconds. */
#define MAIN_CLIP_SECONDS	3.0
#define MAIN_FADE_SECONDS	0.2

/* The time step before a switch at which the fading clip is sampled. */
#define MAIN_FADE_FROM_STEP	(1.0 / 60.0)

/* Everything a frame needs. */
struct main_scene {
	struct demo_app app;
	struct aurora_model model;
	struct aurora_rig rig;
	struct aurora_renderer renderer;
	struct aurora_camera camera;

	/* Nonzero when the model has a rig to animate. */
	int animated;

	/* The one clip repeated (--clip), or -1 to show them all in turn. */
	int clip;

	/* The sampled poses of a version 2 rig. */
	struct aurora_rig_transform *pose;
	struct aurora_rig_transform *from;
};

static int main_load(struct main_scene *scene, const struct demo_options *options);
static int main_has_rig(const char *directory);
static void main_record(void *context, VkCommandBuffer command, double seconds);
static void main_animate(struct main_scene *scene, double seconds);
static double main_dwell(const struct aurora_rig *rig, uint32_t clip);
static void main_pose(struct main_scene *scene, uint32_t clip, double clip_time);
static void main_fade(struct main_scene *scene, uint32_t clip, double clip_time);
static double main_wrap(double seconds, double period);

/*
 * Runs the demo.
 */
int
main(
	int argc,
	char **argv)
{
	static const float background[3] = { 0.2f, 0.2f, 0.2f };
	static struct main_scene scene;
	struct demo_options options;
	VkResult error;
	int status;

	/* Reads the command line. */
	status = demo_options_parse(argc, argv, 1, &options);
	if (status != 0) {
		demo_usage(stderr, "aurora", 1);
		return 1;
	}
	if (options.help != 0) {
		demo_usage(stdout, "aurora", 1);
		return 0;
	}
	if (options.list != 0)
		return demo_list("aurora");

	/* Reads the model before touching the GPU, so a bad one fails at once. */
	status = main_load(&scene, &options);
	if (status != 0) {
		aurora_rig_free(&scene.rig);
		aurora_model_free(&scene.model);
		return 1;
	}

	/* An sRGB target keeps texture filtering in linear light. */
	error = demo_app_open(&scene.app, "aurora", &options, 1, background);
	if (error == VK_SUCCESS)
		error = aurora_renderer_create(&scene.renderer, &scene.app, &scene.model, scene.animated != 0 ? &scene.rig : NULL);

	/* Frames the model, then draws until the frame limit or a signal. */
	if (error == VK_SUCCESS) {
		aurora_camera_fit(&scene.camera, scene.model.minimum, scene.model.maximum, (float)scene.app.extent.width / (float)scene.app.extent.height);
		error = demo_app_run(&scene.app, main_record, &scene);
	}

	/* Reports a failure, then releases everything. */
	status = 0;
	if (error != VK_SUCCESS) {
		demo_app_report(&scene.app, error);
		status = 1;
	}
	aurora_renderer_destroy(&scene.renderer);
	demo_app_close(&scene.app);
	free(scene.pose);
	free(scene.from);
	aurora_rig_free(&scene.rig);
	aurora_model_free(&scene.model);

	/* Succeeded or failed, as reported. */
	return status;
}

/* Reads the model and, when it has one, its rig and the clip --clip names; returns -1 after reporting. */
static int
main_load(
	struct main_scene *scene,
	const struct demo_options *options)
{
	const char *directory;
	uint32_t clip;
	uint32_t index;
	int status;

	/* The directory given, or the model the demo ships with. */
	directory = AURORA_MODEL_DIR;
	if (options->model != NULL)
		directory = options->model;
	status = aurora_model_load(&scene->model, directory);
	if (status != 0) {
		fprintf(stderr, "aurora: cannot read the model: %s\n", scene->model.error);
		return -1;
	}

	/* A model without rig.txt is shown still. */
	scene->clip = -1;
	scene->animated = main_has_rig(directory);
	if (scene->animated == 0) {
		if (options->clip == NULL)
			return 0;
		fprintf(stderr, "aurora: the model has no animation clips\n");
		return -1;
	}
	status = aurora_rig_load(&scene->rig, directory, scene->model.vertex_count);
	if (status != 0) {
		fprintf(stderr, "aurora: cannot read the rig: %s\n", scene->rig.error);
		return -1;
	}

	/* The pose buffers of a version 2 rig. */
	scene->pose = calloc(scene->rig.bone_count, sizeof(*scene->pose));
	scene->from = calloc(scene->rig.bone_count, sizeof(*scene->from));
	if (scene->pose == NULL || scene->from == NULL) {
		fprintf(stderr, "aurora: out of memory\n");
		return -1;
	}

	/* The one clip asked for. */
	if (options->clip == NULL)
		return 0;
	status = aurora_rig_find_clip(&scene->rig, options->clip, &clip);
	if (status != 0) {
		fprintf(stderr, "aurora: no clip '%s'; the model has:", options->clip);
		for (index = 0U; index < scene->rig.clip_count; index++)
			fprintf(stderr, " %s", scene->rig.clips[index].name);
		fprintf(stderr, "\n");
		return -1;
	}
	scene->clip = (int)clip;

	/* Succeeded: the model is ready. */
	return 0;
}

/* Reports nonzero when the directory has a rig.txt. */
static int
main_has_rig(
	const char *directory)
{
	char path[AURORA_PATH_MAX];
	FILE *file;
	int length;

	/* The rig sits beside model.txt. */
	length = snprintf(path, sizeof(path), "%s/rig.txt", directory);
	if (length < 0 || (size_t)length >= sizeof(path))
		return 0;
	file = fopen(path, "r");
	if (file == NULL)
		return 0;
	fclose(file);

	/* The file is there. */
	return 1;
}

/* Poses and turns the model for the time, then records its draws. */
static void
main_record(
	void *context,
	VkCommandBuffer command,
	double seconds)
{
	struct main_scene *scene;
	float clip[16];
	float aspect;
	float yaw;

	/* The pose goes straight into the bones; the previous frame has finished. */
	scene = context;
	main_animate(scene, seconds);

	/* The model turns by the time. */
	yaw = (float)fmod(seconds * MAIN_SPIN_RATE, 360.0);
	aspect = (float)scene->app.extent.width / (float)scene->app.extent.height;
	aurora_camera_clip(&scene->camera, yaw, aspect, clip);
	aurora_renderer_draw(&scene->renderer, command, clip);

	/* Succeeded: the frame is recorded. */
	return;
}

/* Writes the bone matrices of the time into the renderer. */
static void
main_animate(
	struct main_scene *scene,
	double seconds)
{
	const struct aurora_rig *rig;
	double cycle;
	double local;
	double dwell;
	uint32_t clip;
	uint32_t count;

	/* A still model keeps its identity bones. */
	if (scene->animated == 0)
		return;
	rig = &scene->rig;
	count = rig->clip_count;
	if (count == 0U)
		return;

	/* The one clip repeats. */
	if (scene->clip >= 0) {
		main_pose(scene, (uint32_t)scene->clip, main_wrap(seconds, rig->clips[scene->clip].period));
		return;
	}

	/* The length of the whole tour. */
	cycle = 0.0;
	for (clip = 0U; clip < count; clip++)
		cycle += main_dwell(rig, clip);

	/* The clip the time falls into, and the time within it. */
	local = fmod(seconds, cycle);
	for (clip = 0U; clip + 1U < count; clip++) {
		dwell = main_dwell(rig, clip);
		if (local < dwell)
			break;
		local -= dwell;
	}

	/* The first clip of the very first round has nothing to fade from. */
	if (count > 1U && local < MAIN_FADE_SECONDS && seconds >= main_dwell(rig, 0U)) {
		main_fade(scene, clip, local);
		return;
	}
	main_pose(scene, clip, main_wrap(local, rig->clips[clip].period));

	/* Succeeded: the bones hold the pose. */
	return;
}

/* How long the tour shows a clip: whole periods, at least MAIN_CLIP_SECONDS. */
static double
main_dwell(
	const struct aurora_rig *rig,
	uint32_t clip)
{
	double period;

	/* A clip with no length is shown for the minimum time. */
	period = (double)rig->clips[clip].period;
	if (!(period > 0.0))
		return MAIN_CLIP_SECONDS;

	/* Enough whole periods; a very short one counts as a tenth of a second. */
	return period * ceil(MAIN_CLIP_SECONDS / fmax(period, 0.1));
}

/* Writes the pose of one clip at a time within it. */
static void
main_pose(
	struct main_scene *scene,
	uint32_t clip,
	double clip_time)
{
	const struct aurora_rig *rig;

	/* A version 2 rig samples transforms and skins them; version 1 holds matrices. */
	rig = &scene->rig;
	if (rig->version == 2U) {
		aurora_rig_sample_pose(rig, clip, clip_time, scene->pose);
		aurora_rig_skin_pose(rig, scene->pose, scene->renderer.bones);
	} else {
		aurora_rig_sample(rig, clip, clip_time, scene->renderer.bones);
	}

	/* Succeeded: the bones hold the pose. */
	return;
}

/* Writes a clip's pose faded in from the end of the clip before it (version 2 rigs). */
static void
main_fade(
	struct main_scene *scene,
	uint32_t clip,
	double clip_time)
{
	const struct aurora_rig *rig;
	uint32_t previous;
	double period;
	float amount;
	float fraction;

	/* A version 1 rig switches without a fade. */
	rig = &scene->rig;
	period = (double)rig->clips[clip].period;
	if (rig->version != 2U) {
		main_pose(scene, clip, main_wrap(clip_time, period));
		return;
	}

	/* The clip before, as it was just before the switch. */
	previous = (clip + rig->clip_count - 1U) % rig->clip_count;
	aurora_rig_sample_pose(rig, previous,
			       main_wrap(main_dwell(rig, previous) - MAIN_FADE_FROM_STEP, rig->clips[previous].period),
			       scene->from);

	/* Blends from it into the new clip along a smooth curve. */
	aurora_rig_sample_pose(rig, clip, main_wrap(clip_time, period), scene->pose);
	fraction = (float)(clip_time / MAIN_FADE_SECONDS);
	amount = fraction * fraction * (3.0f - 2.0f * fraction);
	aurora_rig_blend_pose(rig, scene->from, amount, scene->pose);
	aurora_rig_skin_pose(rig, scene->pose, scene->renderer.bones);

	/* Succeeded: the bones hold the blended pose. */
	return;
}

/* The time within a period. */
static double
main_wrap(
	double seconds,
	double period)
{
	/* A clip with no length stays at its start. */
	if (!(period > 0.0))
		return 0.0;

	/* The remainder. */
	return fmod(seconds, period);
}
