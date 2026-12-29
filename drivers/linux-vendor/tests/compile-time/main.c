/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Standalone user-space benchmark and reproducibility harness for the mirrored
 * SPIR-V parser, IR optimizer, and GSI1 shader compiler.
 */

#define _POSIX_C_SOURCE 200809L

#include <errno.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "drivers/gpu/ghci/compiler/gsi1-compile.h"

/* SPIR-V binary magic and OpEntryPoint opcode constants. */
#define CT_SPIRV_MAGIC		0x07230203U
#define CT_SPIRV_HEADER_WORDS	5U
#define CT_SPIRV_OP_ENTRY_POINT	15U

extern void ikvf_ct_reset_heap(void);
extern size_t ikvf_ct_heap_peak(void);

static int read_spirv_file(const char *path, uint32_t **words_out, size_t *word_count_out);
static int detect_stage(const uint32_t *words, size_t word_count, enum drv_gpu_shader_stage *stage_out);
static const char *stage_name(enum drv_gpu_shader_stage stage);
static uint64_t fnv1a_words(const uint32_t *words, uint32_t count);
static int write_dump_file(const char *dump_dir, unsigned int index, const char *src_path, const uint32_t *words, uint32_t word_count);
static uint64_t elapsed_ns(const struct timespec *start, const struct timespec *end);

/*
 * Compiles each input SPIR-V file to GSI1 code and prints one line per file
 * with stage, input/output sizes, CLOCK_MONOTONIC nanoseconds, peak heap, and
 * output digest.
 */
int
main(
	int argc,
	char **argv)
{
	struct ghci_gsi1_options options;
	struct ghci_gsi1_diagnostic diagnostic;
	struct ghci_gsi1_program *program;
	struct timespec t0;
	struct timespec t1;
	const char *dump_dir;
	uint32_t *words;
	size_t word_count;
	size_t peak;
	enum drv_gpu_shader_stage stage;
	uint64_t ns;
	uint64_t digest;
	unsigned int file_index;
	int argi;
	int failures;
	int error;

	/* Parses optional --dump-dir DIR before positional .spv arguments. */
	dump_dir = NULL;
	argi = 1;
	if (argi + 1 < argc && strcmp(argv[argi], "--dump-dir") == 0) {
		dump_dir = argv[argi + 1];
		argi += 2;
	}

	/* Requires at least one SPIR-V input path. */
	if (argi >= argc) {
		fprintf(stderr, "usage: compile-time [--dump-dir DIR] file.spv...\n");
		return 1;
	}

	/* Configures standard GSI1 compilation options matching vk-pipeline.c. */
	memset(&options, 0, sizeof(options));
	options.registers = 63U;
	options.samples = 1U;
	options.primitive = GHCI_GSI1_PRIMITIVE_TRIANGLE;
	options.robust_buffer_access = 1U;
	options.checked_uniforms = 1U;

	/* Compiles each SPIR-V module independently and reports measurements. */
	failures = 0;
	file_index = 0U;
	for (; argi < argc; argi++) {
		words = NULL;
		word_count = 0U;
		error = read_spirv_file(argv[argi], &words, &word_count);
		if (error != 0) {
			fprintf(stderr, "FAIL %s read_error=%d\n", argv[argi], error);
			failures++;
			continue;
		}

		/* Detects shader stage from SPIR-V OpEntryPoint execution model. */
		error = detect_stage(words, word_count, &stage);
		if (error != 0) {
			fprintf(stderr, "FAIL %s invalid_spirv_entry\n", argv[argi]);
			free(words);
			failures++;
			continue;
		}

		/* Resets heap watermark and times parse + optimize + GSI1 compile. */
		ikvf_ct_reset_heap();
		memset(&diagnostic, 0, sizeof(diagnostic));
		program = NULL;
		clock_gettime(CLOCK_MONOTONIC, &t0);
		error = ghci_gsi1_compile(words, word_count, stage, &options, &program, &diagnostic);
		clock_gettime(CLOCK_MONOTONIC, &t1);
		peak = ikvf_ct_heap_peak();
		free(words);

		/* Reports failure details if compilation was refused. */
		if (error != 0 || program == NULL) {
			fprintf(stderr,
				"FAIL %s stage=%s error=%d reason=%s\n",
				argv[argi],
				stage_name(stage),
				error,
				diagnostic.reason != NULL ? diagnostic.reason : "unknown");
			if (program != NULL)
				ghci_gsi1_program_free(program);
			failures++;
			continue;
		}

		/* Computes timing, output byte size, and deterministic digest. */
		ns = elapsed_ns(&t0, &t1);
		digest = fnv1a_words(program->words, program->word_count);

		/* Writes raw GSI1 words to dump_dir when requested. */
		if (dump_dir != NULL) {
			error = write_dump_file(dump_dir,
						file_index,
						argv[argi],
						program->words,
						program->word_count);
			if (error != 0) {
				fprintf(stderr, "FAIL %s dump_error=%d\n", argv[argi], error);
				ghci_gsi1_program_free(program);
				failures++;
				continue;
			}
		}

		printf("PASS %s stage=%s in_bytes=%zu out_bytes=%u ns=%llu heap_peak=%zu fnv64=%016llx\n",
		       argv[argi],
		       stage_name(stage),
		       word_count * sizeof(uint32_t),
		       (unsigned)(program->word_count * sizeof(uint32_t)),
		       (unsigned long long)ns,
		       peak,
		       (unsigned long long)digest);

		ghci_gsi1_program_free(program);
		file_index++;
	}

	/* Reports non-zero exit if any shader failed to compile. */
	if (failures != 0)
		return 1;

	/* Succeeded: all input shaders compiled cleanly. */
	return 0;
}

/* Reads an entire SPIR-V binary file into a newly allocated word array. */
static int
read_spirv_file(
	const char *path,
	uint32_t **words_out,
	size_t *word_count_out)
{
	FILE *fp;
	long file_size;
	size_t bytes;
	size_t got;
	uint32_t *words;

	/* Opens the binary SPIR-V input file. */
	fp = fopen(path, "rb");
	if (fp == NULL)
		return errno != 0 ? errno : EIO;

	/* Determines total file size and checks word alignment. */
	if (fseek(fp, 0L, SEEK_END) != 0) {
		fclose(fp);
		return EIO;
	}
	file_size = ftell(fp);
	if (file_size <= 0L || fseek(fp, 0L, SEEK_SET) != 0) {
		fclose(fp);
		return EINVAL;
	}
	bytes = (size_t)file_size;
	if ((bytes % sizeof(uint32_t)) != 0U || bytes < CT_SPIRV_HEADER_WORDS * sizeof(uint32_t)) {
		fclose(fp);
		return EINVAL;
	}

	/* Reads the SPIR-V words into heap memory. */
	words = malloc(bytes);
	if (words == NULL) {
		fclose(fp);
		return ENOMEM;
	}
	got = fread(words, 1U, bytes, fp);
	fclose(fp);
	if (got != bytes || words[0] != CT_SPIRV_MAGIC) {
		free(words);
		return EINVAL;
	}

	/* Succeeded: caller owns the word buffer. */
	*words_out = words;
	*word_count_out = bytes / sizeof(uint32_t);
	return 0;
}

/* Scans SPIR-V instructions for OpEntryPoint to select the pipeline stage. */
static int
detect_stage(
	const uint32_t *words,
	size_t word_count,
	enum drv_gpu_shader_stage *stage_out)
{
	size_t offset;
	uint32_t insn_words;
	uint32_t opcode;
	uint32_t model;

	/* Walks instructions following the 5-word SPIR-V header. */
	offset = CT_SPIRV_HEADER_WORDS;
	while (offset < word_count) {
		insn_words = words[offset] >> 16;
		opcode = words[offset] & 0xFFFFU;
		if (insn_words == 0U || offset + insn_words > word_count)
			return EINVAL;
		if (opcode == CT_SPIRV_OP_ENTRY_POINT && insn_words >= 3U) {
			model = words[offset + 1U];
			switch (model) {
			case 0U:
				*stage_out = DRV_GPU_STAGE_VERTEX;
				return 0;
			case 3U:
				*stage_out = DRV_GPU_STAGE_GEOMETRY;
				return 0;
			case 4U:
				*stage_out = DRV_GPU_STAGE_FRAGMENT;
				return 0;
			case 5U:
				*stage_out = DRV_GPU_STAGE_COMPUTE;
				return 0;
			default:
				return ENOTSUP;
			}
		}
		offset += insn_words;
	}

	/* No OpEntryPoint found in module. */
	return EINVAL;
}

/* Returns a human-readable label for a shader stage enum value. */
static const char *
stage_name(
	enum drv_gpu_shader_stage stage)
{
	/* Maps stage enum value to short lowercase label. */
	switch (stage) {
	case DRV_GPU_STAGE_VERTEX:
		return "vert";
	case DRV_GPU_STAGE_GEOMETRY:
		return "geom";
	case DRV_GPU_STAGE_FRAGMENT:
		return "frag";
	case DRV_GPU_STAGE_COMPUTE:
		return "comp";
	default:
		return "unknown";
	}
}

/* Computes a 64-bit FNV-1a digest over compiled GSI1 instruction words. */
static uint64_t
fnv1a_words(
	const uint32_t *words,
	uint32_t count)
{
	uint64_t hash;
	uint32_t index;
	uint32_t word;
	unsigned int byte;

	/* Hashes each little-endian byte of the compiled instruction stream. */
	hash = 14695981039346656037ULL;
	for (index = 0U; index < count; index++) {
		word = words[index];
		for (byte = 0U; byte < 4U; byte++) {
			hash ^= (uint64_t)((word >> (byte * 8U)) & 0xFFU);
			hash *= 1099511628211ULL;
		}
	}

	/* Reports deterministic digest. */
	return hash;
}

/* Writes compiled GSI1 binary words to dump_dir for bytewise reproducibility checks. */
static int
write_dump_file(
	const char *dump_dir,
	unsigned int index,
	const char *src_path,
	const uint32_t *words,
	uint32_t word_count)
{
	char out_path[1024];
	const char *base;
	const char *slash;
	FILE *fp;
	size_t bytes;
	size_t wrote;

	/* Uses basename of src_path prefixed by index to avoid collisions. */
	base = src_path;
	slash = strrchr(src_path, '/');
	if (slash != NULL)
		base = slash + 1;
	snprintf(out_path, sizeof(out_path), "%s/%03u_%s.gsi1", dump_dir, index, base);

	/* Writes raw GSI1 bytes to the target file. */
	fp = fopen(out_path, "wb");
	if (fp == NULL)
		return errno != 0 ? errno : EIO;
	bytes = (size_t)word_count * sizeof(uint32_t);
	wrote = fwrite(words, 1U, bytes, fp);
	if (fclose(fp) != 0 || wrote != bytes)
		return EIO;

	/* Succeeded: GSI1 output persisted. */
	return 0;
}

/* Computes elapsed nanoseconds between two CLOCK_MONOTONIC timestamps. */
static uint64_t
elapsed_ns(
	const struct timespec *start,
	const struct timespec *end)
{
	int64_t sec;
	int64_t nsec;

	/* Subtracts second and nanosecond components cleanly. */
	sec = (int64_t)end->tv_sec - (int64_t)start->tv_sec;
	nsec = (int64_t)end->tv_nsec - (int64_t)start->tv_nsec;
	if (sec < 0)
		return 0ULL;

	/* Returns total elapsed nanoseconds. */
	return (uint64_t)sec * 1000000000ULL + (uint64_t)nsec;
}
