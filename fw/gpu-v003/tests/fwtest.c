/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * fwtest.c: the CP firmware's host tests (fw/cp/tests/run.sh).  Each case
 * stages commands as the driver does, runs the frame through the
 * firmware built for the host, and checks the result records, the µops,
 * the STATE they leave and the memory the blits wrote.  Prints "PASS
 * fwtest.<case>" per case and "PASS fwtest" at the end; with -t FILE it
 * also writes the scene of the cases to FILE (fwhost.c).
 */

#include "fwhost.h"

#include <stdio.h>
#include <string.h>

#include "../fw.h"
#include "../hw.h"
#include "../ghci_v003.h"
#include "ghci_cmd.h"
#include "ghci_frame.h"
#include "ghci_packets.h"
#include "ghci_regs.h"
#include "atg1_regs.h"

/* The session the cases use, its device and its memory object. */
#define TAG 5u
#define DEVICE 0x10ull
#define MEMORY 0x100ull
#define MEMORY_BASE 0x01000000u
#define MEMORY_BYTES 0x00800000u

/* Where the diagnostics write and sum (away from the Verilator harness's ring and fence). */
#define DIAG_ADDRESS 0x00300000u

/* The protection table of the protected cases: a byte per granule of the 32 MiB memory. */
#define TABLE_BASE 0x00200000u
#define TABLE_GRANULES (HOST_MEM_BYTES >> 12)

/* sTypes the staged structures carry (the firmware does not look at most). */
#define ST_BUFFER 12u
#define ST_IMAGE 14u
#define ST_IMAGE_VIEW 15u
#define ST_SAMPLER 31u
#define ST_POOL 39u
#define ST_ALLOCATE 40u
#define ST_BEGIN 42u
#define ST_SUBMIT 4u

static int test_case(const char *name, int failures_before);
static void open_session(void);
static void open_protected(uint32_t slots);
static void start_firmware(void);
static uint32_t table_count(uint32_t slot);
static void stage_session_memory(uint32_t index, uint64_t id, uint32_t base, uint32_t bytes, uint32_t flags);
static void ring_grant(uint32_t tag, uint32_t access, uint32_t address, uint32_t bytes);
static void ring_revoke(uint32_t tag, uint32_t address, uint32_t bytes);
static void test_protection(void);
static void stage_memory(uint32_t index);
static void stage_buffer(uint32_t index, uint64_t id, uint64_t size, uint32_t usage);
static void stage_bind_buffer(uint32_t index, uint64_t buffer, uint64_t offset);
static void stage_pool_and_buffer(uint32_t index, uint64_t pool, uint64_t cmdbuf);
static void stage_begin(uint32_t index, uint64_t cmdbuf);
static void stage_end(uint32_t index, uint64_t cmdbuf);
static void stage_submit(uint32_t index, uint64_t cmdbuf);
static void test_sessions(void);
static void test_diag(void);
static void reply_clear(void);
static uint32_t reply_word(uint32_t index);
static int reply_zero_from(uint32_t first);
static void test_buffers(void);
static void test_images(void);
static void test_draw(void);
static void test_compute(int protect);
static void test_transfer(void);
static void test_mmu(void);
static void test_bind_epoch(void);
static void test_v003_flat_vram(void);
static void test_v003_pmem_and_coherence(void);
static void test_v003_dispatch_and_barrier2(void);
static void test_v003_dynamic_states_and_pso(void);
static void test_v003_render_pass2_and_scoping(void);
static void test_v003_copy_astc_indirect_query(void);
static void stage_compute_pipeline(uint32_t index, uint64_t id);
static void stage_image(uint32_t index, uint64_t id, uint32_t format, uint32_t width, uint32_t height, uint32_t usage);
static void stage_view(uint32_t index, uint64_t id, uint64_t image, uint32_t format);
static void put_program(uint32_t address, uint32_t stage, const uint32_t *entries, uint32_t count, uint32_t push);
static void stage_image_barrier(uint64_t cmdbuf, uint64_t image, uint32_t old_layout, uint32_t new_layout);
static void stage_copy_region(uint32_t width, uint32_t height);

int
main(
	int argc,
	char **argv)
{
	int failed;
	int tracing;

	/* fwtest -t FILE: the scene of the cases to FILE as well. */
	tracing = 0;
	if (argc == 3 && strcmp(argv[1], "-t") == 0) {
		tracing = 1;
		failed = host_trace_open(argv[2]);
		if (failed != 0) {
			printf("FAIL fwtest: cannot write %s\n", argv[2]);
			return 1;
		}
	}

	/* Each case on a fresh bench and firmware. */
	test_diag();
	test_sessions();
	test_buffers();
	test_images();
	test_draw();
	test_compute(0);
	test_transfer();
	test_mmu();

	/*
	 * Session protection: not in the scene (the harness's atg_top has no
	 * PROT capability).
	 */
	if (!tracing) {
		test_bind_epoch();
		test_compute(1);
		test_protection();
		test_v003_flat_vram();
		test_v003_pmem_and_coherence();
		test_v003_dispatch_and_barrier2();
		test_v003_dynamic_states_and_pso();
		test_v003_render_pass2_and_scoping();
		test_v003_copy_astc_indirect_query();
	}
	failed = host_trace_close();
	if (failed != 0) {
		printf("FAIL fwtest: the trace's writes\n");
		return 1;
	}

	if (host_failures != 0) {
		printf("FAIL fwtest: %d failures\n", host_failures);
		return 1;
	}
	printf("PASS fwtest\n");
	return 0;
}

/* Prints a case's result. */
static int
test_case(
	const char *name,
	int failures_before)
{
	host_trace_case(name);
	if (host_failures == failures_before) {
		printf("PASS fwtest.%s\n", name);
		return 1;
	}
	printf("FAIL fwtest.%s\n", name);
	return 0;
}

/* Starts the firmware's state and lends the heap; opens the session. */
static void
open_session(void)
{
	uint32_t args[9];

	host_reset();
	start_firmware();
	args[0] = TAG;
	args[1] = 0;
	args[2] = 0;
	args[3] = 0;
	host_ring(TAG, GHCI_GPU_OP_SESSION_OPEN, args, 4);
	host_check(host_ring_result() == 0, "GHCI_SESSION_OPEN");
}

/*
 * The same on a GPU with session protection (`slots` slots, 64 grants):
 * the driver's order (the table zeroed, PROT_TABLE, GHCI_HEAP), then the
 * session opened PROTECTED.
 */
static void
open_protected(
	uint32_t slots)
{
	uint32_t args[9];

	host_reset();
	host_prot_enable(slots, 64);
	host_prot_table(TABLE_BASE, 0, TABLE_GRANULES);
	fw_prot_init();
	start_firmware();
	args[0] = TAG;
	args[1] = 0;
	args[2] = 0;
	args[3] = 0;
	host_ring(TAG, GHCI_GPU_OP_SESSION_OPEN, args, 4);
	host_check(host_ring_result() == 0, "GHCI_SESSION_OPEN CAP_PROT");
}

/* The firmware's state from start-up, and the heap lent. */
static void
start_firmware(void)
{
	uint32_t args[5];

	fw_heap_init();
	fw_object_init();
	fw_mmu_init();
	fw_uop_reset();
	fw_ghci_bind_epoch_forget();
	args[0] = HOST_HEAP;
	args[1] = 0;
	args[2] = HOST_HEAP_BYTES;
	args[3] = 0;
	args[4] = 4;
	host_ring(0, GHCI_GPU_OP_HEAP, args, 5);
	host_check(host_ring_result() == 0, "GHCI_HEAP");
}

/* The table's bytes that name a slot as the owner. */
static uint32_t
table_count(
	uint32_t slot)
{
	uint32_t granule;
	uint32_t count;
	uint32_t byte;

	count = 0;
	for (granule = 0; granule < TABLE_GRANULES; granule++) {
		byte = host_prot_byte(granule << 12);
		if ((byte & 0x80u) == 0 && (byte & 0x3Fu) == slot)
			count++;
	}
	return count;
}

/* GHCI_MEMORY of a range. */
static void
stage_session_memory(
	uint32_t index,
	uint64_t id,
	uint32_t base,
	uint32_t bytes,
	uint32_t flags)
{
	host_record(GHCI_GPU_OP_MEMORY, index);
	host_u64(id);
	host_u64(base);
	host_u64(bytes);
	host_u32(flags);
}

/* GHCI_BUFFER_GRANT in the ring (session 0's packet). */
static void
ring_grant(
	uint32_t tag,
	uint32_t access,
	uint32_t address,
	uint32_t bytes)
{
	uint32_t args[6];

	args[0] = tag;
	args[1] = access;
	args[2] = address;
	args[3] = 0;
	args[4] = bytes;
	args[5] = 0;
	host_ring(0, GHCI_GPU_OP_BUFFER_GRANT, args, 6);
}

/* GHCI_BUFFER_REVOKE in the ring. */
static void
ring_revoke(
	uint32_t tag,
	uint32_t address,
	uint32_t bytes)
{
	uint32_t args[5];

	args[0] = tag;
	args[1] = address;
	args[2] = 0;
	args[3] = bytes;
	args[4] = 0;
	host_ring(0, GHCI_GPU_OP_BUFFER_REVOKE, args, 5);
}

/* GHCI_MEMORY of the cases' memory. */
static void
stage_memory(
	uint32_t index)
{
	host_record(GHCI_GPU_OP_MEMORY, index);
	host_u64(MEMORY);
	host_u64(MEMORY_BASE);
	host_u64(MEMORY_BYTES);
	host_u32(0);
}

/* CREATE_BUFFER. */
static void
stage_buffer(
	uint32_t index,
	uint64_t id,
	uint64_t size,
	uint32_t usage)
{
	host_record(GHCI_VK_CREATE_BUFFER, index);
	host_u64(DEVICE);
	host_u64(1);
	host_u32(ST_BUFFER);
	host_u64(0);
	host_u32(0);
	host_u64(size);
	host_u32(usage);
	host_u32(0);
	host_u32(0);
	host_u64(0);
	host_u64(0);
	host_u64(1);
	host_u64(id);
}

/* BIND_BUFFER_MEMORY. */
static void
stage_bind_buffer(
	uint32_t index,
	uint64_t buffer,
	uint64_t offset)
{
	host_record(GHCI_VK_BIND_BUFFER_MEMORY, index);
	host_u64(DEVICE);
	host_u64(buffer);
	host_u64(MEMORY);
	host_u64(offset);
}

/* CREATE_COMMAND_POOL and ALLOCATE_COMMAND_BUFFERS of one primary command buffer. */
static void
stage_pool_and_buffer(
	uint32_t index,
	uint64_t pool,
	uint64_t cmdbuf)
{
	host_record(GHCI_VK_CREATE_COMMAND_POOL, index);
	host_u64(DEVICE);
	host_u64(1);
	host_u32(ST_POOL);
	host_u64(0);
	host_u32(0);
	host_u32(0);
	host_u64(0);
	host_u64(1);
	host_u64(pool);
	host_record(GHCI_VK_ALLOCATE_COMMAND_BUFFERS, index + 1u);
	host_u64(DEVICE);
	host_u64(1);
	host_u32(ST_ALLOCATE);
	host_u64(0);
	host_u64(pool);
	host_u32(0);
	host_u32(1);
	host_u64(1);
	host_u64(cmdbuf);
}

/* BEGIN_COMMAND_BUFFER (one-time submit, no inheritance). */
static void
stage_begin(
	uint32_t index,
	uint64_t cmdbuf)
{
	host_record(GHCI_VK_BEGIN_COMMAND_BUFFER, index);
	host_u64(cmdbuf);
	host_u64(1);
	host_u32(ST_BEGIN);
	host_u64(0);
	host_u32(1);
	host_u64(0);
}

/* END_COMMAND_BUFFER. */
static void
stage_end(
	uint32_t index,
	uint64_t cmdbuf)
{
	host_record(GHCI_VK_END_COMMAND_BUFFER, index);
	host_u64(cmdbuf);
}

/* QUEUE_SUBMIT of one command buffer. */
static void
stage_submit(
	uint32_t index,
	uint64_t cmdbuf)
{
	host_record(GHCI_VK_QUEUE_SUBMIT, index);
	host_u64(0x9);
	host_u32(1);
	host_u64(1);
	host_u32(ST_SUBMIT);
	host_u64(0);
	host_u32(0);
	host_u64(0);
	host_u64(0);
	host_u32(1);
	host_u64(1);
	host_u64(cmdbuf);
	host_u32(0);
	host_u64(0);
	host_u64(0);
}

/* The ring-only gpu-ops and the session rules (docs/ghci.md sections 7.2, 11.6). */
static void
test_sessions(void)
{
	uint32_t args[5];
	uint32_t status;
	int before;

	before = host_failures;
	open_session();

	/* A second open of the session fails; a flag (PROTECTED) is not present. */
	args[0] = TAG;
	args[1] = 0;
	args[2] = 0;
	args[3] = 0;
	host_ring(TAG, GHCI_GPU_OP_SESSION_OPEN, args, 4);
	host_check(host_ring_result() == FW_VK_ERROR_INITIALIZATION_FAILED, "a second SESSION_OPEN");
	args[0] = 6;
	args[1] = GHCI_SESSION_PROTECTED;
	host_ring(6, GHCI_GPU_OP_SESSION_OPEN, args, 4);
	host_check(host_ring_result() == FW_VK_ERROR_FEATURE_NOT_PRESENT, "SESSION_OPEN PROTECTED");

	/* The heap cannot change while a session is open. */
	args[0] = HOST_HEAP;
	args[1] = 0;
	args[2] = HOST_HEAP_BYTES;
	args[3] = 0;
	args[4] = 4;
	host_ring(0, GHCI_GPU_OP_HEAP, args, 5);
	host_check(host_ring_result() == FW_VK_ERROR_INITIALIZATION_FAILED, "GHCI_HEAP with a session open");

	/* SESSION_OPEN, SESSION_CLOSE, GRANT inside a frame end it. */
	host_frame_begin();
	stage_memory(0);
	host_record(GHCI_GPU_OP_SESSION_CLOSE, 1);
	host_u32(TAG);
	stage_buffer(2, 0x200, 64, 3);
	status = host_frame_run(TAG, 3);
	host_check(status == (uint32_t)FW_VK_ERROR_FEATURE_NOT_PRESENT, "SESSION_CLOSE in a frame: the frame's status");
	host_check(host_peek(HOST_FRAME_RESULT + 4u) == 2, "SESSION_CLOSE in a frame: decoded records");
	host_check(host_result(0) == 0 && host_result(1) == FW_VK_ERROR_FEATURE_NOT_PRESENT, "the records");
	host_check(fw_session_is_open(TAG), "the session is still open");
	host_frame_begin();
	host_record(GHCI_GPU_OP_BUFFER_GRANT, 0);
	host_u32(TAG);
	host_u32(1);
	host_u64(0);
	host_u64(0);
	status = host_frame_run(TAG, 1);
	host_check(status == (uint32_t)FW_VK_ERROR_FEATURE_NOT_PRESENT, "BUFFER_GRANT");

	/* A frame of an unopened session makes no object. */
	host_frame_begin();
	stage_buffer(0, 0x300, 64, 3);
	(void)host_frame_run(9, 1);
	host_check(host_result(0) == FW_VK_ERROR_INITIALIZATION_FAILED, "an object of a closed session");

	/* Closing returns every object: the heap is whole again. */
	host_frame_begin();
	stage_memory(0);
	stage_pool_and_buffer(1, 0x500, 0x600);
	stage_begin(3, 0x600);
	(void)host_frame_run(TAG, 4);
	host_check(fw_object_find(TAG, 0x600, FW_OBJ_CMDBUF) != NULL, "the command buffer exists");
	args[0] = TAG;
	host_ring(TAG, GHCI_GPU_OP_SESSION_CLOSE, args, 1);
	host_check(fw_object_find(TAG, 0x600, FW_OBJ_CMDBUF) == NULL, "SESSION_CLOSE returned the objects");
	host_check(fw_heap_alloc(TAG, 64) == 0, "a closed session has no heap");
	args[0] = HOST_HEAP;
	args[1] = 0;
	args[2] = HOST_HEAP_BYTES;
	args[3] = 0;
	args[4] = 4;
	host_ring(0, GHCI_GPU_OP_HEAP, args, 5);
	host_check(host_ring_result() == 0, "GHCI_HEAP after the close");
	(void)test_case("sessions", before);
}

/*
 * GHCI_INIT and the diagnostics: the reply's words, the features before and
 * after the heap, another protocol, the echo, a pattern written and summed
 * in memory, the ranges refused, and INIT refused inside a frame.
 */
static void
test_diag(void)
{
	uint32_t args[16];
	uint32_t index;
	uint32_t word;
	uint32_t plain;
	uint32_t weighted;
	uint32_t status;
	int zero;
	int same;
	int before;

	before = host_failures;
	host_reset();
	fw_heap_init();
	fw_object_init();
	fw_uop_reset();

	/* INIT before the heap: the token, its complement, the firmware, where the packet was. */
	reply_clear();
	args[0] = 0x12345678u;
	args[1] = GHCI_INIT_PROTOCOL;
	host_ring(0, GHCI_GPU_OP_INIT, args, 2);
	host_check(host_ring_result() == 0, "INIT: VK_SUCCESS");
	host_check(reply_word(1) == 0x12345678u, "INIT: the token");
	host_check(reply_word(GHCI_INIT_NOT_TOKEN) == ~0x12345678u, "INIT: NOT token");
	host_check(reply_word(GHCI_INIT_VERSION) == FW_VERSION, "INIT: the version");
	host_check(reply_word(GHCI_INIT_PROTOCOL_WORD) == GHCI_INIT_PROTOCOL, "INIT: the protocol");
	host_check(reply_word(GHCI_INIT_FEATURES) == (GHCI_INIT_F_DIAG | GHCI_INIT_F_VULKAN), "INIT: the features without a heap");
	host_check(reply_word(GHCI_INIT_LINE) == FW_LINE_BYTES, "INIT: the line");
	host_check(reply_word(GHCI_INIT_SESSIONS) == FW_SESSIONS, "INIT: the sessions");
	host_check(reply_word(GHCI_INIT_PACKET) == HOST_PACKET, "INIT: where the packet was read");
	zero = reply_zero_from(GHCI_INIT_PACKET + 1u);
	host_check(zero, "INIT: the other words are 0");

	/* Another major version of the protocol: refused, with the rest of the reply. */
	reply_clear();
	args[0] = 0xCAFE0001u;
	args[1] = 0x00020000u;
	host_ring(0, GHCI_GPU_OP_INIT, args, 2);
	host_check(host_ring_result() == FW_VK_ERROR_INCOMPATIBLE_DRIVER, "INIT of protocol 2: refused");
	host_check(reply_word(1) == 0xCAFE0001u && reply_word(GHCI_INIT_NOT_TOKEN) == ~0xCAFE0001u, "INIT of protocol 2: the token");
	host_check(reply_word(GHCI_INIT_VERSION) == FW_VERSION, "INIT of protocol 2: the version");

	/* After the heap, INIT says it is lent. */
	start_firmware();
	reply_clear();
	args[0] = 0x0BADF00Du;
	args[1] = GHCI_INIT_PROTOCOL;
	host_ring(0, GHCI_GPU_OP_INIT, args, 2);
	host_check(host_ring_result() == 0, "INIT after the heap");
	host_check(reply_word(GHCI_INIT_FEATURES) == (GHCI_INIT_F_DIAG | GHCI_INIT_F_VULKAN | GHCI_INIT_F_HEAP), "INIT: the features with the heap");

	/* The echo of three words, and of more than the reply holds. */
	reply_clear();
	args[0] = 3;
	args[1] = 0x11111111u;
	args[2] = 0x22222222u;
	args[3] = 0xFFFFFFFFu;
	host_ring(0, GHCI_GPU_OP_DIAG_ECHO, args, 4);
	host_check(host_ring_result() == 0 && reply_word(1) == 3, "ECHO: the count");
	host_check(reply_word(2) == 0x11111111u && reply_word(3) == 0x22222222u && reply_word(4) == 0xFFFFFFFFu, "ECHO: the words");
	zero = reply_zero_from(5);
	host_check(zero, "ECHO: the other words are 0");
	reply_clear();
	args[0] = GHCI_DIAG_ECHO_WORDS + 1u;
	for (index = 1; index < 16; index++)
		args[index] = index;
	host_ring(0, GHCI_GPU_OP_DIAG_ECHO, args, 16);
	host_check(host_ring_result() == FW_VK_ERROR_INITIALIZATION_FAILED && reply_word(1) == 0, "ECHO of 15 words: refused");
	zero = reply_zero_from(2);
	host_check(zero, "ECHO of 15 words: no word");

	/* A pattern of 4 KiB and a line in memory, the words around it untouched. */
	for (index = 0; index < 0x1100u; index += 4u)
		host_poke(DIAG_ADDRESS - 0x40u + index, 0xEEEEEEEEu);
	reply_clear();
	args[0] = DIAG_ADDRESS;
	args[1] = 0;
	args[2] = 0x1000u;
	args[3] = 0xA5000000u;
	args[4] = 3;
	host_ring(0, GHCI_GPU_OP_DIAG_WRITE, args, 5);
	host_check(host_ring_result() == 0 && reply_word(1) == 0x1000u, "WRITE: the bytes written");
	zero = reply_zero_from(2);
	host_check(zero, "WRITE: the other words are 0");
	same = 1;
	for (index = 0; index < 0x400u; index++) {
		word = host_peek(DIAG_ADDRESS + index * 4u);
		if (word != 0xA5000000u + index * 3u)
			same = 0;
	}
	host_check(same, "WRITE: the pattern");
	host_check(host_peek(DIAG_ADDRESS - 4u) == 0xEEEEEEEEu && host_peek(DIAG_ADDRESS + 0x1000u) == 0xEEEEEEEEu, "WRITE: nothing around it");

	/* Its sums, as the driver works them out. */
	plain = 0;
	weighted = 0;
	for (index = 0; index < 0x400u; index++) {
		word = 0xA5000000u + index * 3u;
		plain += word;
		weighted += (index + 1u) * word;
	}
	reply_clear();
	args[0] = DIAG_ADDRESS;
	args[1] = 0;
	args[2] = 0x1000u;
	host_ring(0, GHCI_GPU_OP_DIAG_SUM, args, 3);
	host_check(host_ring_result() == 0 && reply_word(1) == 0x1000u, "SUM: the bytes read");
	host_check(reply_word(GHCI_DIAG_SUM_PLAIN) == plain, "SUM: the sum");
	host_check(reply_word(GHCI_DIAG_SUM_WEIGHTED) == weighted, "SUM: the weighted sum");
	host_check(reply_word(GHCI_DIAG_SUM_FIRST) == 0xA5000000u && reply_word(GHCI_DIAG_SUM_FIRST + 3u) == 0xA5000009u, "SUM: the first words");
	host_check(reply_word(GHCI_DIAG_SUM_LAST) == 0xA5000000u + 0x3FFu * 3u, "SUM: the last word");
	zero = reply_zero_from(GHCI_DIAG_SUM_LAST + 1u);
	host_check(zero, "SUM: the other words are 0");

	/* A fill of one line (step 0), summed. */
	args[0] = DIAG_ADDRESS + 0x40u;
	args[1] = 0;
	args[2] = FW_LINE_BYTES;
	args[3] = 0x5A5A5A5Au;
	args[4] = 0;
	host_ring(0, GHCI_GPU_OP_DIAG_WRITE, args, 5);
	host_check(host_ring_result() == 0 && host_peek(DIAG_ADDRESS + 0x40u + FW_LINE_BYTES - 4u) == 0x5A5A5A5Au, "WRITE: a fill of a line");
	reply_clear();
	args[2] = FW_LINE_BYTES;
	host_ring(0, GHCI_GPU_OP_DIAG_SUM, args, 3);
	host_check(reply_word(GHCI_DIAG_SUM_PLAIN) == 0x5A5A5A5Au * (FW_LINE_BYTES / 4u), "SUM: a line of the fill");

	/* Ranges that are not whole lines change nothing and are refused. */
	reply_clear();
	args[0] = DIAG_ADDRESS + 4u;
	args[1] = 0;
	args[2] = FW_LINE_BYTES;
	args[3] = 0;
	args[4] = 0;
	host_ring(0, GHCI_GPU_OP_DIAG_WRITE, args, 5);
	host_check(host_ring_result() == FW_VK_ERROR_INITIALIZATION_FAILED && reply_word(1) == 0, "WRITE at an unaligned address: refused");
	args[0] = DIAG_ADDRESS;
	args[2] = 0;
	host_ring(0, GHCI_GPU_OP_DIAG_WRITE, args, 5);
	host_check(host_ring_result() == FW_VK_ERROR_INITIALIZATION_FAILED, "WRITE of no bytes: refused");
	args[2] = 100;
	host_ring(0, GHCI_GPU_OP_DIAG_SUM, args, 3);
	host_check(host_ring_result() == FW_VK_ERROR_INITIALIZATION_FAILED, "SUM of part of a line: refused");
	args[2] = GHCI_DIAG_BYTES_MAX + FW_LINE_BYTES;
	host_ring(0, GHCI_GPU_OP_DIAG_SUM, args, 3);
	host_check(host_ring_result() == FW_VK_ERROR_INITIALIZATION_FAILED, "SUM of more than 1 MiB: refused");
	host_check(host_peek(DIAG_ADDRESS) == 0xA5000000u, "the refused writes changed nothing");

	/* INIT is a packet in the ring only: inside a frame it ends the frame. */
	host_frame_begin();
	host_record(GHCI_GPU_OP_INIT, 0);
	host_u32(1);
	host_u32(GHCI_INIT_PROTOCOL);
	status = host_frame_run(0, 1);
	host_check(status == (uint32_t)FW_VK_ERROR_FEATURE_NOT_PRESENT, "INIT in a frame");
	(void)test_case("diag", before);
}

/* Fills the reply of the next ring packet with a word the firmware never writes. */
static void
reply_clear(void)
{
	uint32_t index;

	/* Every word of the reply. */
	for (index = 0; index < GHCI_REPLY_WORDS; index++)
		host_poke(HOST_FRAME_RESULT + 16u + index * 4u, 0xCCCCCCCCu);
}

/* A word of the last ring packet's reply. */
static uint32_t
reply_word(
	uint32_t index)
{
	return host_peek(HOST_FRAME_RESULT + 16u + index * 4u);
}

/* Reports whether the reply's words from `first` to the end are 0: 1 when they are. */
static int
reply_zero_from(
	uint32_t first)
{
	uint32_t index;

	/* Each word to the end of the reply. */
	for (index = first; index < GHCI_REPLY_WORDS; index++) {
		if (reply_word(index) != 0)
			return 0;
	}

	/* Succeeded: the firmware wrote 0 there. */
	return 1;
}

/* vkCmdFillBuffer, vkCmdCopyBuffer (odd sizes), vkCmdUpdateBuffer, through a submit. */
static void
test_buffers(void)
{
	uint32_t index;
	uint32_t uops;
	uint32_t base_a;
	uint32_t base_b;
	uint32_t ok;
	int before;

	before = host_failures;
	open_session();
	for (index = 0; index < 0x4000u; index++)
		host_mem[MEMORY_BASE + index] = (uint8_t)(index * 7u + 3u);

	/* Two buffers, a command buffer recording fill, copy, update. */
	host_frame_begin();
	stage_memory(0);
	stage_buffer(1, 0x200, 0x2000, 3);
	stage_buffer(2, 0x201, 0x2000, 3);
	stage_bind_buffer(3, 0x200, 0);
	stage_bind_buffer(4, 0x201, 0x2000);
	stage_pool_and_buffer(5, 0x300, 0x400);
	stage_begin(7, 0x400);
	host_cmd(GHCI_VK_CMD_FILL_BUFFER);
	host_u64(0x400);
	host_u64(0x200);
	host_u64(0x10);
	host_u64(5200);
	host_u32(0xC0DE1234u);
	host_cmd(GHCI_VK_CMD_COPY_BUFFER);
	host_u64(0x400);
	host_u64(0x200);
	host_u64(0x201);
	host_u32(1);
	host_u64(1);
	host_u64(3);
	host_u64(1);
	host_u64(4097);
	host_cmd(GHCI_VK_CMD_UPDATE_BUFFER);
	host_u64(0x400);
	host_u64(0x201);
	host_u64(0x1800);
	host_u64(1200);
	host_u64(1200);
	for (index = 0; index < 300u; index++)
		host_u32(0xAB000000u | index);
	stage_end(8, 0x400);
	stage_submit(9, 0x400);
	host_check(host_frame_run(TAG, 13) == 0, "the frame's status");
	host_check(host_peek(HOST_FRAME_RESULT + 4u) == 13, "every record decoded");
	for (index = 0; index < 10u; index++) {
		if (host_result(index) != 0) {
			printf("  record %u: %d\n", index, host_result(index));
			host_check(0, "a record failed");
		}
	}

	/* The memory: the fill, then the copy of 4097 bytes from A+3 to B+1, then the update. */
	base_a = MEMORY_BASE;
	base_b = MEMORY_BASE + 0x2000u;
	ok = 1;
	for (index = 0x10; index < 0x10u + 5200u; index += 4u) {
		if (host_peek(base_a + index) != 0xC0DE1234u)
			ok = 0;
	}
	host_check(ok, "the fill");
	host_check(host_mem[base_a + 0x0F] == (uint8_t)(0x0Fu * 7u + 3u), "the fill's start");
	ok = 1;
	for (index = 0; index < 4097u; index++) {
		if (host_mem[base_b + 1u + index] != host_mem[base_a + 3u + index])
			ok = 0;
	}
	host_check(ok, "the copy of bytes");
	host_check(host_mem[base_b] == (uint8_t)(0x2000u * 7u + 3u), "the copy's start");
	ok = 1;
	for (index = 0; index < 300u; index++) {
		if (host_peek(base_b + 0x1800u + index * 4u) != (0xAB000000u | index))
			ok = 0;
	}
	host_check(ok, "the update");
	host_check(host_uops_of(GHCI_OP_BLIT) >= 4u, "blits went to the FIFO");
	host_check(host_dones == 3, "DONE after each packet");

	/* The one-time command buffer cannot be submitted again. */
	host_frame_begin();
	stage_submit(0, 0x400);
	(void)host_frame_run(TAG, 1);
	host_check(host_result(0) == FW_VK_ERROR_UNKNOWN, "a one-time command buffer submitted twice");

	/* As libvulkan sends them: begin alone, the records with the end, the submit, the reset. */
	host_frame_begin();
	stage_begin(0, 0x400);
	(void)host_frame_run(TAG, 1);
	host_check(host_result(0) == 0, "begin in a frame of its own");
	host_frame_begin();
	host_cmd(GHCI_VK_CMD_FILL_BUFFER);
	host_u64(0x400);
	host_u64(0x200);
	host_u64(0x10);
	host_u64(64);
	host_u32(0xC0DE5678u);
	stage_end(0, 0x400);
	(void)host_frame_run(TAG, 2);
	host_check(host_result(0) == 0, "records and end in a frame");
	host_frame_begin();
	stage_submit(0, 0x400);
	uops = host_uop_count;
	(void)host_frame_run(TAG, 1);
	host_check(host_result(0) == 0, "submit in a frame of its own");
	host_check(host_uop_find(GHCI_OP_BLIT, uops) != host_uop_count, "the replay of the submit");
	host_check(host_peek(MEMORY_BASE + 0x10u) == 0xC0DE5678u, "the fill of the replay");

	/* A record after a submit in its frame sees the submit's work: the replay runs before it. */
	host_frame_begin();
	host_record(GHCI_VK_RESET_COMMAND_BUFFER, 0);
	host_u64(0x400);
	host_u32(0);
	stage_begin(1, 0x400);
	host_cmd(GHCI_VK_CMD_FILL_BUFFER);
	host_u64(0x400);
	host_u64(0x200);
	host_u64(0x10);
	host_u64(64);
	host_u32(0xC0DE9ABCu);
	stage_end(2, 0x400);
	stage_submit(3, 0x400);
	uops = host_uop_count;
	host_record(GHCI_VK_RESET_COMMAND_BUFFER, 4);
	host_u64(0x400);
	host_u32(0);
	(void)host_frame_run(TAG, 6);
	host_check(host_result(3) == 0 && host_result(4) == 0, "submit, then a reset in its frame");
	host_check(host_uop_find(GHCI_OP_BLIT, uops) != host_uop_count, "the replay before the next record");
	host_check(host_peek(MEMORY_BASE + 0x10u) == 0xC0DE9ABCu, "the fill of the replay before the reset");

	/* A reset of the spent command buffer, in a frame of its own, then a destroy. */
	host_frame_begin();
	host_record(GHCI_VK_RESET_COMMAND_BUFFER, 0);
	host_u64(0x400);
	host_u32(0);
	(void)host_frame_run(TAG, 1);
	host_check(host_result(0) == 0, "reset after a one-time submit");
	host_frame_begin();
	host_record(GHCI_VK_DESTROY_BUFFER, 0);
	host_u64(DEVICE);
	host_u64(0x201);
	host_u64(0);
	(void)host_frame_run(TAG, 1);
	host_check(host_result(0) == 0, "destroy after the reset");
	(void)test_case("buffers", before);
}

/* Images, views and samplers: the layout and the texture slot's words. */
static void
test_images(void)
{
	struct fw_object *view;
	struct fw_object *sampler;
	struct fw_object *image;
	uint32_t words[16];
	int before;

	before = host_failures;
	open_session();
	host_frame_begin();
	stage_memory(0);

	/* A 2D RGBA8 image of 100 x 50 with 3 levels and 2 layers, sampled and an attachment. */
	host_record(GHCI_VK_CREATE_IMAGE, 1);
	host_u64(DEVICE);
	host_u64(1);
	host_u32(ST_IMAGE);
	host_u64(0);
	host_u32(0);
	host_u32(1);
	host_u32(FW_VK_FORMAT_R8G8B8A8_UNORM);
	host_u32(101);
	host_u32(50);
	host_u32(1);
	host_u32(3);
	host_u32(2);
	host_u32(1);
	host_u32(0);
	host_u32(0x14);
	host_u32(0);
	host_u32(0);
	host_u64(0);
	host_u32(0);
	host_u64(0);
	host_u64(1);
	host_u64(0x700);
	host_record(GHCI_VK_BIND_IMAGE_MEMORY, 2);
	host_u64(DEVICE);
	host_u64(0x700);
	host_u64(MEMORY);
	host_u64(0x10000);

	/* A view of level 1, layer 1, swizzled B G R A. */
	host_record(GHCI_VK_CREATE_IMAGE_VIEW, 3);
	host_u64(DEVICE);
	host_u64(1);
	host_u32(ST_IMAGE_VIEW);
	host_u64(0);
	host_u32(0);
	host_u64(0x700);
	host_u32(1);
	host_u32(FW_VK_FORMAT_R8G8B8A8_UNORM);
	host_u32(5);
	host_u32(4);
	host_u32(3);
	host_u32(6);
	host_u32(FW_ASPECT_COLOR);
	host_u32(1);
	host_u32(0xFFFFFFFFu);
	host_u32(1);
	host_u32(1);
	host_u64(0);
	host_u64(1);
	host_u64(0x800);

	/* A sampler: linear, clamp to edge, compare less, lod 0.5 to 4.25, bias -1.5. */
	host_record(GHCI_VK_CREATE_SAMPLER, 4);
	host_u64(DEVICE);
	host_u64(1);
	host_u32(ST_SAMPLER);
	host_u64(0);
	host_u32(0);
	host_u32(1);
	host_u32(1);
	host_u32(1);
	host_u32(2);
	host_u32(2);
	host_u32(0);
	host_u32(0xBFC00000u);
	host_u32(0);
	host_u32(0x3F800000u);
	host_u32(1);
	host_u32(1);
	host_u32(0x3F000000u);
	host_u32(0x40880000u);
	host_u32(3);
	host_u32(0);
	host_u64(0);
	host_u64(1);
	host_u64(0x900);

	/* A sampler: minLod 0.1, the W axis mirror-clamp-to-edge (4), maxLod 4.25. */
	host_record(GHCI_VK_CREATE_SAMPLER, 5);
	host_u64(DEVICE);
	host_u64(1);
	host_u32(ST_SAMPLER);
	host_u64(0);
	host_u32(0);
	host_u32(1);
	host_u32(1);
	host_u32(1);
	host_u32(2);
	host_u32(2);
	host_u32(4);
	host_u32(0xBFC00000u);
	host_u32(0);
	host_u32(0x3F800000u);
	host_u32(1);
	host_u32(1);
	host_u32(0x3DCCCCCDu);
	host_u32(0x40880000u);
	host_u32(3);
	host_u32(0);
	host_u64(0);
	host_u64(1);
	host_u64(0xA00);
	host_check(host_frame_run(TAG, 6) == 0, "the frame's status");

	/*
	 * The image: rows of 102 texels at level 0 (an attachment rounds the
	 * width to even): 408 x 50 = 20400 -> 20416; level 1 50 x 25: 5000 ->
	 * 5056; level 2 25 -> 26 x 12: 1248 -> 1280; the layer 26752.
	 */
	image = fw_object_find(TAG, 0x700, FW_OBJ_IMAGE);
	host_check(image != NULL && image->a == MEMORY_BASE + 0x10000u, "the bound image");
	if (image != NULL) {
		memcpy(words, &host_mem[image->block], 64);
		host_check(words[13] == 20416u + 5056u + 1280u, "the layer stride");
	}
	view = fw_object_find(TAG, 0x800, FW_OBJ_IMAGE_VIEW);
	host_check(view != NULL, "the view");
	if (view != NULL) {
		memcpy(words, &host_mem[view->block], 64);
		host_check(words[0] == MEMORY_BASE + 0x10000u + 26752u + 20416u, "the view's base");
		host_check(words[1] == 50u * 4u, "the view's row");
		host_check(words[9] == (25u << 16 | 50u), "TEX_SIZE");
		host_check(words[10] == (GHCI_IMG_LEVELS(2) | GHCI_IMG_TYPE(GHCI_IMG_TYPE_2D)), "TEX_IMAGE");
		host_check(words[11] == (GHCI_TFMT_VKFORMAT(37) | GHCI_TFMT_SWIZZLE(5, 4, 3, 6)), "TEX_FORMAT");
	}
	sampler = fw_object_find(TAG, 0x900, FW_OBJ_SAMPLER);
	host_check(sampler != NULL, "the sampler");
	if (sampler != NULL) {
		host_check(sampler->a == (GHCI_SAMP_WRAP_U(2) | GHCI_SAMP_WRAP_V(2) | GHCI_SAMP_MAG_LINEAR |
		    GHCI_SAMP_MIN_LINEAR | GHCI_SAMP_MIP_LINEAR | GHCI_SAMP_COMPARE | GHCI_SAMP_COMPARE_OP(1) |
		    GHCI_SAMP_BORDER(3) | GHCI_SAMP_LOD_BIAS((uint32_t)-384)), "TEX_SAMPLER");
		host_check(sampler->b == GHCI_TEX_LOD_VAL(8, 1088), "TEX_LOD");
	}
	sampler = fw_object_find(TAG, 0xA00, FW_OBJ_SAMPLER);
	host_check(sampler != NULL, "the mirror-clamp sampler");
	if (sampler != NULL) {
		host_check(sampler->a == (GHCI_SAMP_WRAP_U(2) | GHCI_SAMP_WRAP_V(2) | GHCI_SAMP_MAG_LINEAR |
		    GHCI_SAMP_MIN_LINEAR | GHCI_SAMP_MIP_LINEAR | GHCI_SAMP_COMPARE | GHCI_SAMP_COMPARE_OP(1) |
		    GHCI_SAMP_BORDER(3) | GHCI_SAMP_LOD_BIAS((uint32_t)-384)), "TEX_SAMPLER (mirror clamp)");
		host_check(sampler->b == (GHCI_TEX_LOD_VAL(2, 1088) | GHCI_TEX_LOD_MCE(4)), "TEX_LOD (mirror clamp)");
	}
	(void)test_case("images", before);
}

/* CREATE_IMAGE of a 2D image with one level and layer, and BIND_IMAGE_MEMORY at its offset. */
static void
stage_image(
	uint32_t index,
	uint64_t id,
	uint32_t format,
	uint32_t width,
	uint32_t height,
	uint32_t usage)
{
	host_record(GHCI_VK_CREATE_IMAGE, index);
	host_u64(DEVICE);
	host_u64(1);
	host_u32(ST_IMAGE);
	host_u64(0);
	host_u32(0);
	host_u32(1);
	host_u32(format);
	host_u32(width);
	host_u32(height);
	host_u32(1);
	host_u32(1);
	host_u32(1);
	host_u32(1);
	host_u32(0);
	host_u32(usage);
	host_u32(0);
	host_u32(0);
	host_u64(0);
	host_u32(0);
	host_u64(0);
	host_u64(1);
	host_u64(id);
}

/* CREATE_IMAGE_VIEW of a whole 2D image, identity swizzle. */
static void
stage_view(
	uint32_t index,
	uint64_t id,
	uint64_t image,
	uint32_t format)
{
	host_record(GHCI_VK_CREATE_IMAGE_VIEW, index);
	host_u64(DEVICE);
	host_u64(1);
	host_u32(ST_IMAGE_VIEW);
	host_u64(0);
	host_u32(0);
	host_u64(image);
	host_u32(1);
	host_u32(format);
	host_u32(0);
	host_u32(0);
	host_u32(0);
	host_u32(0);
	host_u32(FW_ASPECT_COLOR);
	host_u32(0);
	host_u32(1);
	host_u32(0);
	host_u32(1);
	host_u64(0);
	host_u64(1);
	host_u64(id);
}

/* A GSI1 binary at an address: the header, the interface entries, one `end`. */
static void
put_program(
	uint32_t address,
	uint32_t stage,
	const uint32_t *entries,
	uint32_t count,
	uint32_t push)
{
	uint32_t header[16];
	uint32_t index;

	memset(header, 0, sizeof(header));
	header[0] = 0x47534931u;
	header[1] = 1;
	header[2] = stage;
	header[4] = 2;
	header[5] = 16u + 4u * count;
	header[6] = 8;
	header[9] = 8;
	header[10] = 16;
	header[11] = count;
	header[13] = 1;
	header[14] = push;
	for (index = 0; index < 16u; index++)
		host_poke(address + index * 4u, header[index]);
	for (index = 0; index < 4u * count; index++)
		host_poke(address + 64u + index * 4u, entries[index]);
	host_poke(address + 64u + 16u * count, 0x0000700Bu);
	host_poke(address + 68u + 16u * count, 0);
}

/*
 * A draw in the command sequence of a frame of userland's vkdemo: the
 * texture's upload between two barriers, a render pass that clears a
 * 64x32 RGBA8 target, a pipeline of a vertex program (one attribute, a
 * uniform block, push constants) and a fragment program (a sampled
 * image), a descriptor set, a vertex buffer, then a barrier and the
 * target's readback: the STATE the draw leaves, the constant bank, the
 * clear, the upload and the readback.
 */
static void
test_draw(void)
{
	static const uint32_t vs_entries[] = {
		1, 0, 0, 0x0400u,			/* attribute: location 0, r0, 4 components */
		4, 0, 0, 4u | 4u << 8,			/* uniform block: set 0, binding 0, bank 4, 4 words */
		7, 0, 0, 0,				/* push constants at bank 0 */
		3, 0, 0, 0x0400u,			/* output: location 0, word 0, 4 components */
	};
	static const uint32_t fs_entries[] = {
		2, 0, 0, 0x0400u,			/* input: location 0 */
		5, 0, 1, 0,				/* sampled image: set 0, binding 1, slot 0 */
		3, 0, 0, 0x100u | 0xFu << 16,		/* output: attachment 0 */
	};
	uint32_t index;
	uint32_t uop;
	uint32_t bank;
	uint32_t base;
	uint32_t ok;
	struct fw_object *view;
	uint32_t view_words[16];
	int before;

	before = host_failures;
	open_session();

	/* The programs, in the memory object (the driver puts them there). */
	put_program(MEMORY_BASE + 0x700000u, 0, vs_entries, 4, 16);
	put_program(MEMORY_BASE + 0x701000u, 1, fs_entries, 3, 0);
	for (index = 0; index < 4u; index++)
		host_poke(MEMORY_BASE + 0x8000u + index * 4u, 0x51000000u | index);

	/* Frame 1: memory, the target and a texture, buffers, the sampler. */
	host_frame_begin();
	stage_memory(0);
	stage_image(1, 0x700, FW_VK_FORMAT_R8G8B8A8_UNORM, 64, 32, 0x14);
	host_record(GHCI_VK_BIND_IMAGE_MEMORY, 2);
	host_u64(DEVICE);
	host_u64(0x700);
	host_u64(MEMORY);
	host_u64(0x100000);
	stage_view(3, 0x701, 0x700, FW_VK_FORMAT_R8G8B8A8_UNORM);
	stage_image(4, 0x710, FW_VK_FORMAT_B8G8R8A8_UNORM, 16, 16, 0x4);
	host_record(GHCI_VK_BIND_IMAGE_MEMORY, 5);
	host_u64(DEVICE);
	host_u64(0x710);
	host_u64(MEMORY);
	host_u64(0x200000);
	stage_view(6, 0x711, 0x710, FW_VK_FORMAT_B8G8R8A8_UNORM);
	stage_buffer(7, 0x720, 0x1000, 0x80);
	stage_bind_buffer(8, 0x720, 0x4000);
	stage_buffer(9, 0x721, 0x100, 0x10);
	stage_bind_buffer(10, 0x721, 0x8000);
	host_record(GHCI_VK_CREATE_SAMPLER, 11);
	host_u64(DEVICE);
	host_u64(1);
	host_u32(ST_SAMPLER);
	host_u64(0);
	for (index = 0; index < 16u; index++)
		host_u32(0);
	host_u64(0);
	host_u64(1);
	host_u64(0x730);
	stage_buffer(12, 0x722, 0x400, 0x1);
	stage_bind_buffer(13, 0x722, 0x10000);
	stage_buffer(14, 0x723, 0x2000, 0x2);
	stage_bind_buffer(15, 0x723, 0x12000);
	host_check(host_frame_run(TAG, 16) == 0, "frame 1");
	for (index = 0; index < 16u; index++) {
		if (host_result(index) != 0) {
			printf("  frame 1 record %u: %d\n", index, host_result(index));
			host_check(0, "a record failed");
		}
	}

	/* Frame 2: the set layout, pool, set and its update; the pipeline layout; render pass; framebuffer. */
	host_frame_begin();
	host_record(GHCI_VK_CREATE_DESCRIPTOR_SET_LAYOUT, 0);
	host_u64(DEVICE);
	host_u64(1);
	host_u32(32);
	host_u64(0);
	host_u32(0);
	host_u32(2);
	host_u64(2);
	host_u32(0);
	host_u32(6);
	host_u32(1);
	host_u32(1);
	host_u64(0);
	host_u32(1);
	host_u32(1);
	host_u32(1);
	host_u32(0x10);
	host_u64(0);
	host_u64(0);
	host_u64(1);
	host_u64(0x740);
	host_record(GHCI_VK_CREATE_DESCRIPTOR_POOL, 1);
	host_u64(DEVICE);
	host_u64(1);
	host_u32(33);
	host_u64(0);
	host_u32(0);
	host_u32(4);
	host_u32(1);
	host_u64(1);
	host_u32(6);
	host_u32(16);
	host_u64(0);
	host_u64(1);
	host_u64(0x741);
	host_record(GHCI_VK_ALLOCATE_DESCRIPTOR_SETS, 2);
	host_u64(DEVICE);
	host_u64(1);
	host_u32(34);
	host_u64(0);
	host_u64(0x741);
	host_u32(1);
	host_u64(1);
	host_u64(0x740);
	host_u64(1);
	host_u64(0x742);
	host_record(GHCI_VK_UPDATE_DESCRIPTOR_SETS, 3);
	host_u64(DEVICE);
	host_u32(2);
	host_u64(2);
	host_u32(35);
	host_u64(0);
	host_u64(0x742);
	host_u32(0);
	host_u32(0);
	host_u32(1);
	host_u32(6);
	host_u64(0);
	host_u64(1);
	host_u64(0x721);
	host_u64(0);
	host_u64(~0ull);
	host_u64(0);
	host_u32(35);
	host_u64(0);
	host_u64(0x742);
	host_u32(1);
	host_u32(0);
	host_u32(1);
	host_u32(1);
	host_u64(1);
	host_u64(0x730);
	host_u64(0x711);
	host_u32(5);
	host_u64(0);
	host_u64(0);
	host_u32(0);
	host_u64(0);
	host_record(GHCI_VK_CREATE_PIPELINE_LAYOUT, 4);
	host_u64(DEVICE);
	host_u64(1);
	host_u32(30);
	host_u64(0);
	host_u32(0);
	host_u32(1);
	host_u64(1);
	host_u64(0x740);
	host_u32(1);
	host_u64(1);
	host_u32(1);
	host_u32(0);
	host_u32(16);
	host_u64(0);
	host_u64(1);
	host_u64(0x750);
	host_record(GHCI_VK_CREATE_RENDER_PASS, 5);
	host_u64(DEVICE);
	host_u64(1);
	host_u32(38);
	host_u64(0);
	host_u32(0);
	host_u32(1);
	host_u64(1);
	host_u32(0);
	host_u32(FW_VK_FORMAT_R8G8B8A8_UNORM);
	host_u32(1);
	host_u32(1);
	host_u32(0);
	host_u32(2);
	host_u32(1);
	host_u32(0);
	host_u32(2);
	host_u32(1);
	host_u64(1);
	host_u32(0);
	host_u32(0);
	host_u32(0);
	host_u64(0);
	host_u32(1);
	host_u64(1);
	host_u32(0);
	host_u32(2);
	host_u64(0);
	host_u64(0);
	host_u32(0);
	host_u64(0);
	host_u32(0);
	host_u64(0);
	host_u64(0);
	host_u64(1);
	host_u64(0x760);
	host_record(GHCI_VK_CREATE_FRAMEBUFFER, 6);
	host_u64(DEVICE);
	host_u64(1);
	host_u32(37);
	host_u64(0);
	host_u32(0);
	host_u64(0x760);
	host_u32(1);
	host_u64(1);
	host_u64(0x701);
	host_u32(64);
	host_u32(32);
	host_u32(1);
	host_u64(0);
	host_u64(1);
	host_u64(0x761);

	/* The two programs, then the pipeline. */
	host_record(GHCI_GPU_OP_PROGRAM, 7);
	host_u64(0x770);
	host_u32(0);
	host_u32(0x47534931u);
	host_u64(MEMORY_BASE + 0x700000u);
	host_u32(0x1000);
	host_u32(0);
	host_record(GHCI_GPU_OP_PROGRAM, 8);
	host_u64(0x770);
	host_u32(1);
	host_u32(0x47534931u);
	host_u64(MEMORY_BASE + 0x701000u);
	host_u32(0x1000);
	host_u32(0);
	host_record(GHCI_VK_CREATE_GRAPHICS_PIPELINES, 9);
	host_u64(DEVICE);
	host_u64(0);
	host_u32(1);
	host_u64(1);
	host_u32(28);
	host_u64(0);
	host_u32(0);
	host_u32(2);
	host_u64(2);
	for (index = 0; index < 2u; index++) {
		host_u32(18);
		host_u64(0);
		host_u32(0);
		host_u32(index == 0 ? 1u : 0x10u);
		host_u64(0x100 + index);
		host_u64(5);
		host_u32(0x6E69616Du);
		host_u32(0);
		host_u64(0);
	}
	host_u64(1);
	host_u32(19);
	host_u64(0);
	host_u32(0);
	host_u32(1);
	host_u64(1);
	host_u32(0);
	host_u32(16);
	host_u32(0);
	host_u32(1);
	host_u64(1);
	host_u32(0);
	host_u32(0);
	host_u32(109);
	host_u32(0);
	host_u64(1);
	host_u32(20);
	host_u64(0);
	host_u32(0);
	host_u32(3);
	host_u32(0);
	host_u64(0);
	host_u64(1);
	host_u32(22);
	host_u64(0);
	host_u32(0);
	host_u32(1);
	host_u64(1);
	host_u32(0);
	host_u32(0);
	host_u32(0x42800000u);
	host_u32(0x42000000u);
	host_u32(0);
	host_u32(0x3F800000u);
	host_u32(1);
	host_u64(1);
	host_u32(0);
	host_u32(0);
	host_u32(64);
	host_u32(32);
	host_u64(1);
	host_u32(23);
	host_u64(0);
	for (index = 0; index < 11u; index++)
		host_u32(index == 10u ? 0x3F800000u : (index == 4u ? 2u : 0u));
	host_u64(1);
	host_u32(24);
	host_u64(0);
	host_u32(0);
	host_u32(1);
	host_u32(0);
	host_u32(0);
	host_u64(0);
	host_u32(0);
	host_u32(0);
	host_u64(0);
	host_u64(1);
	host_u32(26);
	host_u64(0);
	host_u32(0);
	host_u32(0);
	host_u32(3);
	host_u32(1);
	host_u64(1);
	for (index = 0; index < 8u; index++)
		host_u32(index == 7u ? 0xFu : 0u);
	host_u64(4);
	for (index = 0; index < 4u; index++)
		host_u32(0);
	host_u64(0);
	host_u64(0x750);
	host_u64(0x760);
	host_u32(0);
	host_u64(0);
	host_u32(0xFFFFFFFFu);
	host_u64(0);
	host_u64(1);
	host_u64(0x770);
	host_check(host_frame_run(TAG, 10) == 0, "frame 2");
	for (index = 0; index < 10u; index++) {
		if (host_result(index) != 0) {
			printf("  frame 2 record %u: %d\n", index, host_result(index));
			host_check(0, "a record failed");
		}
	}

	/* Frame 3: the recording and its submit; first the texture's upload. */
	for (index = 0; index < 16u * 16u; index++)
		host_poke(MEMORY_BASE + 0x10000u + index * 4u, 0x77000000u + index);
	host_frame_begin();
	stage_pool_and_buffer(0, 0x780, 0x781);
	stage_begin(2, 0x781);
	stage_image_barrier(0x781, 0x710, 0, 7);
	host_cmd(GHCI_VK_CMD_COPY_BUFFER_TO_IMAGE);
	host_u64(0x781);
	host_u64(0x722);
	host_u64(0x710);
	host_u32(7);
	stage_copy_region(16, 16);
	stage_image_barrier(0x781, 0x710, 7, 5);
	host_cmd(GHCI_VK_CMD_BEGIN_RENDER_PASS);
	host_u64(0x781);
	host_u64(1);
	host_u32(43);
	host_u64(0);
	host_u64(0x760);
	host_u64(0x761);
	host_u32(0);
	host_u32(0);
	host_u32(64);
	host_u32(32);
	host_u32(1);
	host_u64(1);
	host_u32(0);
	host_u32(2);
	host_u64(4);
	host_u32(0x3F800000u);
	host_u32(0);
	host_u32(0);
	host_u32(0x3F800000u);
	host_u32(0);
	host_cmd(GHCI_VK_CMD_BIND_PIPELINE);
	host_u64(0x781);
	host_u32(0);
	host_u64(0x770);
	host_cmd(GHCI_VK_CMD_BIND_DESCRIPTOR_SETS);
	host_u64(0x781);
	host_u32(0);
	host_u64(0x750);
	host_u32(0);
	host_u32(1);
	host_u64(1);
	host_u64(0x742);
	host_u32(0);
	host_u64(0);
	host_cmd(GHCI_VK_CMD_BIND_VERTEX_BUFFERS);
	host_u64(0x781);
	host_u32(0);
	host_u32(1);
	host_u64(1);
	host_u64(0x720);
	host_u64(1);
	host_u64(0x40);
	host_cmd(GHCI_VK_CMD_PUSH_CONSTANTS);
	host_u64(0x781);
	host_u64(0x750);
	host_u32(1);
	host_u32(0);
	host_u32(16);
	host_u64(16);
	for (index = 0; index < 4u; index++)
		host_u32(0xC0000000u | index);
	host_cmd(GHCI_VK_CMD_DRAW);
	host_u64(0x781);
	host_u32(3);
	host_u32(1);
	host_u32(0);
	host_u32(0);
	host_cmd(GHCI_VK_CMD_END_RENDER_PASS);
	host_u64(0x781);

	/* The readback of the target. */
	stage_image_barrier(0x781, 0x700, 2, 6);
	host_cmd(GHCI_VK_CMD_COPY_IMAGE_TO_BUFFER);
	host_u64(0x781);
	host_u64(0x700);
	host_u32(6);
	host_u64(0x723);
	stage_copy_region(64, 32);
	stage_end(15, 0x781);
	stage_submit(16, 0x781);
	host_check(host_frame_run(TAG, 17) == 0, "frame 3");
	for (index = 0; index < 17u; index++) {
		if (host_result(index) != 0 && host_result(index) != -1) {
			printf("  frame 3 record %u: %d\n", index, host_result(index));
			host_check(0, "a record failed");
		}
	}

	/* The clear: every texel of the target R = 1, A = 1. */
	ok = 1;
	for (index = 0; index < 64u * 32u; index++) {
		if (host_peek(MEMORY_BASE + 0x100000u + index * 4u) != 0xFF0000FFu)
			ok = 0;
	}
	host_check(ok, "the render pass's clear");

	/* The upload into the texture and the readback of the target. */
	ok = 1;
	for (index = 0; index < 16u * 16u; index++) {
		if (host_peek(MEMORY_BASE + 0x200000u + index * 4u) != 0x77000000u + index)
			ok = 0;
	}
	host_check(ok, "the texture's upload");
	ok = 1;
	for (index = 0; index < 64u * 32u; index++) {
		if (host_peek(MEMORY_BASE + 0x12000u + index * 4u) != 0xFF0000FFu)
			ok = 0;
	}
	host_check(ok, "the target's readback");

	/* The render target, the pipeline's words, the attribute, the texture slot, the viewport. */
	view = fw_object_find(TAG, 0x711, FW_OBJ_IMAGE_VIEW);
	memset(view_words, 0, sizeof(view_words));
	if (view != NULL)
		memcpy(view_words, &host_mem[view->block], 64);
	host_check(host_state[GHCI_S_RT_BASE] == MEMORY_BASE + 0x100000u, "RT_BASE");
	host_check(host_state[GHCI_S_RT_STRIDE] == 256u, "RT_STRIDE");
	host_check(host_state[GHCI_S_RT_SIZE] == (32u << 16 | 64u), "RT_SIZE");
	host_check(host_state[GHCI_S_RT_FORMATS] == FW_VK_FORMAT_R8G8B8A8_UNORM, "RT_FORMATS");
	host_check(host_state[GHCI_S_WRITE_MASK] == 0xFu, "WRITE_MASK");
	host_check(host_state[GHCI_S_TOPOLOGY] == 3u, "TOPOLOGY");
	host_check(host_state[GHCI_S_CULL] == (2u | 4u), "CULL");
	host_check(host_state[GHCI_S_VS_BASE] == MEMORY_BASE + 0x700000u + 64u + 64u, "VS_BASE");
	host_check(host_state[GHCI_S_FS_BASE] == MEMORY_BASE + 0x701000u + 64u + 48u, "FS_BASE");
	host_check(host_state[GHCI_S_ATTR_DST] == (0u | 3u << 6 | 109u << 24), "ATTR_DST[0]");
	host_check(host_state[GHCI_S_ATTR] == MEMORY_BASE + 0x4000u + 0x40u, "ATTR_BASE[0]");
	host_check(host_state[GHCI_S_ATTR + 1u] == 16u, "ATTR_DESC[0]");
	host_check(host_state[GHCI_S_ATTR_LIMIT] == (0x80000000u | (0x1000u - 0x40u)), "ATTR_LIMIT[0]");
	host_check(host_state[GHCI_S_TEX(0, GHCI_TEX_BASE)] == view_words[0], "TEX_BASE");
	host_check(host_state[GHCI_S_TEX(0, GHCI_TEX_SIZE)] == (16u << 16 | 16u), "TEX_SIZE");
	host_check(host_state[GHCI_S_TEX(0, GHCI_TEX_FORMAT)] == FW_VK_FORMAT_B8G8R8A8_UNORM, "TEX_FORMAT");
	host_check(host_state[GHCI_S_VIEWPORT + 0u] == 0x42000000u, "VIEWPORT x scale");
	host_check(host_state[GHCI_S_VIEWPORT + 1u] == 0x41800000u, "VIEWPORT y scale");
	host_check(host_state[GHCI_S_VIEWPORT + 2u] == 0x42000000u, "VIEWPORT x offset");
	host_check(host_state[GHCI_S_VIEWPORT + 3u] == 0x41800000u, "VIEWPORT y offset");
	host_check(host_state[GHCI_S_VIEWPORT + 4u] == 0x3F800000u, "VIEWPORT z scale");
	host_check(host_state[GHCI_S_SCISSOR_MAX] == (32u << 16 | 64u), "SCISSOR_MAX");
	host_check(host_state[GHCI_S_COUNT] == 3u && host_state[GHCI_S_INSTANCE_COUNT] == 1u, "COUNT");
	host_check(host_uops_of(GHCI_OP_DRAW) == 1u, "one DRAW");

	/* The bank: push constants at 0-3, the uniform block's words at 4-7 (copied by a blit). */
	uop = host_uop_find(GHCI_OP_LOAD_CONST, 0);
	host_check(uop < host_uop_count, "LOAD_CONST");
	if (uop < host_uop_count) {
		bank = host_uops[uop + 2u];
		host_check(host_uops[uop + 3u] == 8u, "LOAD_CONST words");
		ok = 1;
		for (index = 0; index < 4u; index++) {
			if (host_peek(bank + index * 4u) != (0xC0000000u | index))
				ok = 0;
			if (host_peek(bank + 16u + index * 4u) != (0x51000000u | index))
				ok = 0;
		}
		host_check(ok, "the bank's words");
	}
	base = 0;
	(void)base;
	(void)test_case("draw", before);
}

/* CMD_PIPELINE_BARRIER of all commands with one image barrier of the whole colour image. */
static void
stage_image_barrier(
	uint64_t cmdbuf,
	uint64_t image,
	uint32_t old_layout,
	uint32_t new_layout)
{
	host_cmd(GHCI_VK_CMD_PIPELINE_BARRIER);
	host_u64(cmdbuf);
	host_u32(0x10000u);
	host_u32(0x10000u);
	host_u32(0);
	host_u32(0);
	host_u64(0);
	host_u32(0);
	host_u64(0);
	host_u32(1);
	host_u64(1);
	host_u32(45);
	host_u64(0);
	host_u32(0);
	host_u32(0);
	host_u32(old_layout);
	host_u32(new_layout);
	host_u32(0xFFFFFFFFu);
	host_u32(0xFFFFFFFFu);
	host_u64(image);
	host_u32(FW_ASPECT_COLOR);
	host_u32(0);
	host_u32(1);
	host_u32(0);
	host_u32(1);
}

/* One VkBufferImageCopy of a whole 2D colour image, the buffer packed from offset 0. */
static void
stage_copy_region(
	uint32_t width,
	uint32_t height)
{
	host_u32(1);
	host_u64(1);
	host_u64(0);
	host_u32(0);
	host_u32(0);
	host_u32(FW_ASPECT_COLOR);
	host_u32(0);
	host_u32(0);
	host_u32(1);
	host_u32(0);
	host_u32(0);
	host_u32(0);
	host_u32(width);
	host_u32(height);
	host_u32(1);
}

/* CREATE_COMPUTE_PIPELINES of one pipeline (its program came with GHCI_PROGRAM). */
static void
stage_compute_pipeline(
	uint32_t index,
	uint64_t id)
{
	host_record(GHCI_VK_CREATE_COMPUTE_PIPELINES, index);
	host_u64(DEVICE);
	host_u64(0);
	host_u32(1);
	host_u64(1);
	host_u32(29);
	host_u64(0);
	host_u32(0);
	host_u32(18);
	host_u64(0);
	host_u32(0);
	host_u32(0x20);
	host_u64(0x100);
	host_u64(5);
	host_u32(0x6E69616Du);
	host_u32(0);
	host_u64(0);
	host_u64(0x750);
	host_u64(0);
	host_u32(0xFFFFFFFFu);
	host_u64(0);
	host_u64(1);
	host_u64(id);
}

/*
 * A dispatch, an indirect dispatch, an event, an occlusion query and the
 * copy of its result: the program range, the bank (a storage buffer, push
 * constants, scratch memory), the indirect parameters, the event's word
 * and the query's copy.
 */
static void
test_compute(
	int protect)
{
	static const uint32_t cs_entries[] = {
		6, 0, 0, 0,		/* storage buffer: set 0, binding 0, bank 0 */
		7, 0, 0, 2,		/* push constants at bank 2 */
		14, 0, 4, 128,		/* scratch: bank word 4, 128 bytes per warp */
	};
	uint32_t index;
	uint32_t uop;
	uint32_t bank;
	uint32_t event;
	uint32_t pool;
	uint32_t slot;
	uint32_t scratch;
	uint32_t selfs;
	uint32_t args[1];
	int before;

	before = host_failures;
	bank = 0;
	scratch = 0;
	if (protect) {
		open_protected(31);
	} else {
		open_session();
	}
	put_program(MEMORY_BASE + 0x700000u, 2, cs_entries, 3, 8);
	host_poke(MEMORY_BASE + 0x700000u + 32u, 64);
	host_poke(MEMORY_BASE + 0x6010u, 3);
	host_poke(MEMORY_BASE + 0x6014u, 2);
	host_poke(MEMORY_BASE + 0x6018u, 1);

	/* The objects. */
	host_frame_begin();
	stage_memory(0);
	stage_buffer(1, 0x720, 0x1000, 0x20);
	stage_bind_buffer(2, 0x720, 0x4000);
	stage_buffer(3, 0x721, 0x100, 0x100);
	stage_bind_buffer(4, 0x721, 0x6000);
	host_record(GHCI_VK_CREATE_DESCRIPTOR_SET_LAYOUT, 5);
	host_u64(DEVICE);
	host_u64(1);
	host_u32(32);
	host_u64(0);
	host_u32(0);
	host_u32(1);
	host_u64(1);
	host_u32(0);
	host_u32(7);
	host_u32(1);
	host_u32(0x20);
	host_u64(0);
	host_u64(0);
	host_u64(1);
	host_u64(0x740);
	host_record(GHCI_VK_CREATE_DESCRIPTOR_POOL, 6);
	host_u64(DEVICE);
	host_u64(1);
	host_u32(33);
	host_u64(0);
	host_u32(1);
	host_u32(4);
	host_u32(1);
	host_u64(1);
	host_u32(7);
	host_u32(4);
	host_u64(0);
	host_u64(1);
	host_u64(0x741);
	host_record(GHCI_VK_ALLOCATE_DESCRIPTOR_SETS, 7);
	host_u64(DEVICE);
	host_u64(1);
	host_u32(34);
	host_u64(0);
	host_u64(0x741);
	host_u32(1);
	host_u64(1);
	host_u64(0x740);
	host_u64(1);
	host_u64(0x742);
	host_record(GHCI_VK_UPDATE_DESCRIPTOR_SETS, 8);
	host_u64(DEVICE);
	host_u32(1);
	host_u64(1);
	host_u32(35);
	host_u64(0);
	host_u64(0x742);
	host_u32(0);
	host_u32(0);
	host_u32(1);
	host_u32(7);
	host_u64(0);
	host_u64(1);
	host_u64(0x720);
	host_u64(0x100);
	host_u64(0x200);
	host_u64(0);
	host_u32(0);
	host_u64(0);
	host_record(GHCI_VK_CREATE_PIPELINE_LAYOUT, 9);
	host_u64(DEVICE);
	host_u64(1);
	host_u32(30);
	host_u64(0);
	host_u32(0);
	host_u32(1);
	host_u64(1);
	host_u64(0x740);
	host_u32(1);
	host_u64(1);
	host_u32(0x20);
	host_u32(0);
	host_u32(8);
	host_u64(0);
	host_u64(1);
	host_u64(0x750);
	host_record(GHCI_GPU_OP_PROGRAM, 10);
	host_u64(0x800);
	host_u32(2);
	host_u32(0x47534931u);
	host_u64(MEMORY_BASE + 0x700000u);
	host_u32(0x1000);
	host_u32(0);
	stage_compute_pipeline(11, 0x800);
	host_record(GHCI_VK_CREATE_EVENT, 12);
	host_u64(DEVICE);
	host_u64(1);
	host_u32(10);
	host_u64(0);
	host_u32(0);
	host_u64(0);
	host_u64(1);
	host_u64(0x810);
	host_record(GHCI_VK_CREATE_QUERY_POOL, 13);
	host_u64(DEVICE);
	host_u64(1);
	host_u32(11);
	host_u64(0);
	host_u32(0);
	host_u32(0);
	host_u32(2);
	host_u32(0);
	host_u64(0);
	host_u64(1);
	host_u64(0x820);
	host_check(host_frame_run(TAG, 14) == 0, "the objects' frame");
	for (index = 0; index < 14u; index++) {
		if (host_result(index) != 0) {
			printf("  record %u: %d\n", index, host_result(index));
			host_check(0, "a record failed");
		}
	}
	event = host_result_aux(12);
	pool = host_result_aux(13);

	/* The recording: dispatch, indirect dispatch, event, query and its copy. */
	host_frame_begin();
	stage_pool_and_buffer(0, 0x780, 0x781);
	stage_begin(2, 0x781);
	host_cmd(GHCI_VK_CMD_BIND_PIPELINE);
	host_u64(0x781);
	host_u32(1);
	host_u64(0x800);
	host_cmd(GHCI_VK_CMD_BIND_DESCRIPTOR_SETS);
	host_u64(0x781);
	host_u32(1);
	host_u64(0x750);
	host_u32(0);
	host_u32(1);
	host_u64(1);
	host_u64(0x742);
	host_u32(0);
	host_u64(0);
	host_cmd(GHCI_VK_CMD_PUSH_CONSTANTS);
	host_u64(0x781);
	host_u64(0x750);
	host_u32(0x20);
	host_u32(0);
	host_u32(8);
	host_u64(8);
	host_u32(0xAAAA0001u);
	host_u32(0xAAAA0002u);
	host_cmd(GHCI_VK_CMD_DISPATCH);
	host_u64(0x781);
	host_u32(4);
	host_u32(1);
	host_u32(1);
	host_cmd(GHCI_VK_CMD_DISPATCH_INDIRECT);
	host_u64(0x781);
	host_u64(0x721);
	host_u64(0x10);
	host_cmd(GHCI_VK_CMD_SET_EVENT);
	host_u64(0x781);
	host_u64(0x810);
	host_u32(1);
	host_cmd(GHCI_VK_CMD_RESET_QUERY_POOL);
	host_u64(0x781);
	host_u64(0x820);
	host_u32(0);
	host_u32(2);
	host_cmd(GHCI_VK_CMD_BEGIN_QUERY);
	host_u64(0x781);
	host_u64(0x820);
	host_u32(1);
	host_u32(0);
	host_cmd(GHCI_VK_CMD_END_QUERY);
	host_u64(0x781);
	host_u64(0x820);
	host_u32(1);
	host_cmd(GHCI_VK_CMD_COPY_QUERY_POOL_RESULTS);
	host_u64(0x781);
	host_u64(0x820);
	host_u32(0);
	host_u32(2);
	host_u64(0x721);
	host_u64(0x40);
	host_u64(16);
	host_u32(1u | 4u);
	stage_end(13, 0x781);
	stage_submit(14, 0x781);
	host_check(host_frame_run(TAG, 15) == 0, "the recording's frame");
	for (index = 0; index < 15u; index++) {
		if (host_result(index) != 0 && host_result(index) != -1) {
			printf("  record %u: %d\n", index, host_result(index));
			host_check(0, "a record failed");
		}
	}

	/* The program range and the two dispatches. */
	host_check(host_state[GHCI_S_CS_BASE] == MEMORY_BASE + 0x700000u + 64u + 48u, "CS_BASE");
	host_check(host_state[GHCI_S_WG_SIZE] == 64u, "WG_SIZE");
	uop = host_uop_find(GHCI_OP_DISPATCH, 0);
	host_check(uop < host_uop_count && host_uops[uop + 1u] == 4u, "the first DISPATCH");
	uop = host_uop_find(GHCI_OP_DISPATCH, uop + 1u);
	host_check(uop < host_uop_count && host_uops[uop + 1u] == 3u && host_uops[uop + 2u] == 2u &&
		   host_uops[uop + 3u] == 1u, "the indirect DISPATCH");

	/* The bank: {address, bytes} of the storage buffer, the push words, scratch. */
	uop = host_uop_find(GHCI_OP_LOAD_CONST, 0);
	host_check(uop < host_uop_count, "LOAD_CONST");
	if (uop < host_uop_count) {
		bank = host_uops[uop + 2u];
		host_check(host_peek(bank) == MEMORY_BASE + 0x4100u && host_peek(bank + 4u) == 0x200u, "the storage buffer's words");
		host_check(host_peek(bank + 8u) == 0xAAAA0001u && host_peek(bank + 12u) == 0xAAAA0002u, "the push words");
		host_check(host_peek(bank + 16u) != 0 && (host_peek(bank + 16u) & 63u) == 0, "the scratch address");
		scratch = host_peek(bank + 16u);
	}

	/* The event is set; the query's {count, availability} copied. */
	host_check(event != 0 && host_peek(event) == 1u, "the event's word");
	host_check(pool != 0, "the query pool's slots");
	host_check(host_peek(MEMORY_BASE + 0x6040u + 16u) == 7u && host_peek(MEMORY_BASE + 0x6040u + 24u) == 1u,
		   "the query's copy");
	host_check(host_peek(MEMORY_BASE + 0x6040u + 8u) == 0u, "the unavailable query's availability");
	if (!protect) {
		(void)test_case("compute", before);
		return;
	}

	/*
	 * Protected: the session's memory, the slabs of the event and the
	 * pool, the recording's data chunk (the bank) and the scratch block
	 * are the slot's; the program's, the indirect parameters' and the
	 * copy's DMA were checked and none refused; the built-in part is public.
	 */
	slot = host_prot_slot(TAG);
	host_check(slot != 0, "the session's slot");
	host_check(host_prot_byte(MEMORY_BASE) == slot && host_prot_byte(MEMORY_BASE + MEMORY_BYTES - 1u) == slot,
		   "the memory's granules");
	host_check(host_prot_byte(event) == slot && host_prot_byte(pool) == slot, "the event's and the pool's slab");
	host_check(host_prot_byte(bank) == slot, "the data chunk");
	host_check(host_prot_byte(scratch) == slot, "the scratch block");
	host_check(host_prot_checked >= 4u && host_prot_refused == 0, "checked DMA, none refused");
	host_check(host_prot_byte(HOST_HEAP) == 0x80u && host_prot_byte(HOST_HEAP + FW_BUILTIN_PUBLIC_BYTES - 1u) == 0x80u,
		   "the built-in part is public");
	host_check(host_prot_byte(HOST_HEAP + FW_BUILTIN_PUBLIC_BYTES) == 0, "the wait word's granule is private");

	/* The close drains, and every byte of the slot is free; the tag is unmapped. */
	selfs = host_prot_selfs;
	args[0] = TAG;
	host_ring(0, GHCI_GPU_OP_SESSION_CLOSE, args, 1);
	host_check(host_prot_selfs > selfs, "the close's drain");
	host_check(table_count(slot) == 0, "no byte of the slot after the close");
	host_check(host_prot_slot(TAG) == 0, "SLOT_MAP after the close");
	(void)test_case("prot.compute", before);
}

/*
 * The transfers of images: a depth/stencil clear, the stencil aspect to a
 * buffer (the built-in compute program), a scaled blit (the built-in
 * draw), a copy into an image.
 */
static void
test_transfer(void)
{
	uint32_t index;
	uint32_t ok;
	uint32_t words;
	uint32_t code;
	struct fw_object *image;
	int before;

	before = host_failures;
	open_session();
	host_frame_begin();
	stage_memory(0);
	stage_image(1, 0x700, FW_VK_FORMAT_D24_UNORM_S8_UINT, 16, 8, 0x23);
	host_record(GHCI_VK_BIND_IMAGE_MEMORY, 2);
	host_u64(DEVICE);
	host_u64(0x700);
	host_u64(MEMORY);
	host_u64(0x100000);
	stage_image(3, 0x701, FW_VK_FORMAT_R8G8B8A8_UNORM, 32, 16, 0x7);
	host_record(GHCI_VK_BIND_IMAGE_MEMORY, 4);
	host_u64(DEVICE);
	host_u64(0x701);
	host_u64(MEMORY);
	host_u64(0x200000);
	stage_image(5, 0x702, FW_VK_FORMAT_B8G8R8A8_UNORM, 64, 32, 0x16);
	host_record(GHCI_VK_BIND_IMAGE_MEMORY, 6);
	host_u64(DEVICE);
	host_u64(0x702);
	host_u64(MEMORY);
	host_u64(0x300000);
	stage_buffer(7, 0x720, 0x10000, 3);
	stage_bind_buffer(8, 0x720, 0x400000);
	stage_pool_and_buffer(9, 0x780, 0x781);
	stage_begin(11, 0x781);
	host_cmd(GHCI_VK_CMD_CLEAR_DEPTH_STENCIL_IMAGE);
	host_u64(0x781);
	host_u64(0x700);
	host_u32(7);
	host_u64(1);
	host_u32(0x3F800000u);
	host_u32(5);
	host_u32(1);
	host_u64(1);
	host_u32(FW_ASPECT_DEPTH | FW_ASPECT_STENCIL);
	host_u32(0);
	host_u32(1);
	host_u32(0);
	host_u32(1);
	host_cmd(GHCI_VK_CMD_COPY_IMAGE_TO_BUFFER);
	host_u64(0x781);
	host_u64(0x700);
	host_u32(6);
	host_u64(0x720);
	host_u32(1);
	host_u64(1);
	host_u64(0x100);
	host_u32(0);
	host_u32(0);
	host_u32(FW_ASPECT_STENCIL);
	host_u32(0);
	host_u32(0);
	host_u32(1);
	host_u32(0);
	host_u32(0);
	host_u32(0);
	host_u32(16);
	host_u32(8);
	host_u32(1);
	host_cmd(GHCI_VK_CMD_COPY_BUFFER_TO_IMAGE);
	host_u64(0x781);
	host_u64(0x720);
	host_u64(0x701);
	host_u32(7);
	host_u32(1);
	host_u64(1);
	host_u64(0x1000);
	host_u32(0);
	host_u32(0);
	host_u32(FW_ASPECT_COLOR);
	host_u32(0);
	host_u32(0);
	host_u32(1);
	host_u32(0);
	host_u32(0);
	host_u32(0);
	host_u32(32);
	host_u32(16);
	host_u32(1);
	host_cmd(GHCI_VK_CMD_BLIT_IMAGE);
	host_u64(0x781);
	host_u64(0x701);
	host_u32(6);
	host_u64(0x702);
	host_u32(7);
	host_u32(1);
	host_u64(1);
	host_u32(FW_ASPECT_COLOR);
	host_u32(0);
	host_u32(0);
	host_u32(1);
	host_u64(2);
	host_u32(0);
	host_u32(0);
	host_u32(0);
	host_u32(32);
	host_u32(16);
	host_u32(1);
	host_u32(FW_ASPECT_COLOR);
	host_u32(0);
	host_u32(0);
	host_u32(1);
	host_u64(2);
	host_u32(64);
	host_u32(0);
	host_u32(0);
	host_u32(0);
	host_u32(32);
	host_u32(1);
	host_u32(1);
	stage_end(16, 0x781);
	stage_submit(17, 0x781);
	for (index = 0; index < 32u * 16u; index++)
		host_poke(MEMORY_BASE + 0x401000u + index * 4u, 0x01020300u + index);
	host_check(host_frame_run(TAG, 18) == 0, "the frame");
	for (index = 0; index < 18u; index++) {
		if (host_result(index) != 0 && host_result(index) != -1) {
			printf("  record %u: %d\n", index, host_result(index));
			host_check(0, "a record failed");
		}
	}

	/* The clear: depth 1.0 (0xFFFFFF) and stencil 5 in every texel (rows of 16). */
	image = fw_object_find(TAG, 0x700, FW_OBJ_IMAGE);
	ok = image != NULL;
	for (index = 0; ok && index < 16u * 8u; index++) {
		if (host_peek(image->a + index * 4u) != 0x05FFFFFFu)
			ok = 0;
	}
	host_check(ok, "the depth/stencil clear");

	/* The stencil copy is the built-in compute program; the blit the built-in draw. */
	code = fw_builtin_program(FW_PROGRAM_S8_FROM_IMAGE, &words);
	host_check(host_uops_of(GHCI_OP_DISPATCH) == 1u, "one DISPATCH");
	host_check(host_state[GHCI_S_CS_BASE] == code, "the stencil program");
	code = fw_builtin_program(FW_PROGRAM_BLIT_VS, &words);
	host_check(host_uops_of(GHCI_OP_DRAW) == 1u, "one DRAW for the blit");
	host_check(host_state[GHCI_S_VS_BASE] == code, "the blit's vertex program");
	host_check(host_state[GHCI_S_RT_FORMATS] == FW_VK_FORMAT_B8G8R8A8_UNORM, "the blit's target format");
	host_check(host_state[GHCI_S_TEX(0, GHCI_TEX_FORMAT)] == FW_VK_FORMAT_R8G8B8A8_UNORM, "the blit's source format");
	host_check((host_state[GHCI_S_TEX(0, GHCI_TEX_SAMPLER)] & (GHCI_SAMP_UNNORM | GHCI_SAMP_MAG_LINEAR)) ==
		   (GHCI_SAMP_UNNORM | GHCI_SAMP_MAG_LINEAR), "the blit's sampler");

	/* The copy into the colour image. */
	image = fw_object_find(TAG, 0x701, FW_OBJ_IMAGE);
	ok = image != NULL;
	for (index = 0; ok && index < 32u * 16u; index++) {
		if (host_peek(image->a + index * 4u) != 0x01020300u + index)
			ok = 0;
	}
	host_check(ok, "the copy into the image");
	(void)test_case("transfer", before);
}

/*
 * Autonomous MMU: VM_MAP, VM_UNMAP, and SESSION_CLOSE cleanup.
 */
static void
test_mmu(void)
{
	uint32_t args[9];
	int before;

	before = host_failures;
	open_session();

	/* 0. Flat physical mode (CAP_MMU=0, CAP_PROT=0): VM_MAP/VM_UNMAP accepted (W01 0xFFFF no-op), SESSION_OPEN absent. */
	host_walker_enable(0);
	fw_mmu_init();

	args[0] = TAG;
	args[1] = GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE;
	args[2] = 0; /* reserved */
	args[3] = 0x40000000u;
	args[4] = 0;
	args[5] = 0x40000000u;
	args[6] = 0;
	args[7] = 0x2000u;
	args[8] = 0;
	host_ring(TAG, GHCI_GPU_OP_VM_MAP, args, 9);
	host_check(host_ring_result() == FW_VK_ERROR_INITIALIZATION_FAILED &&
		   host_peek(HOST_FRAME_RESULT + 20u) == GHCI_VM_MAP_INVALID_SESSION, "VM_MAP flat invalid session");

	args[0] = GHCI_SESSION_ALL;
	host_ring(0, GHCI_GPU_OP_VM_MAP, args, 9);
	host_check(host_ring_result() == 0, "VM_MAP flat 0xFFFF no-op");

	args[0] = TAG;
	args[1] = 0;
	args[2] = 0;
	args[3] = 0x40001000u;
	args[4] = 0;
	args[5] = 0x1000u;
	args[6] = 0;
	host_ring(TAG, GHCI_GPU_OP_VM_UNMAP, args, 7);
	host_check(host_ring_result() == FW_VK_ERROR_INITIALIZATION_FAILED &&
		   host_peek(HOST_FRAME_RESULT + 20u) == GHCI_VM_UNMAP_INVALID_SESSION, "VM_UNMAP flat invalid session");

	args[0] = GHCI_SESSION_ALL;
	host_ring(0, GHCI_GPU_OP_VM_UNMAP, args, 7);
	host_check(host_ring_result() == 0, "VM_UNMAP flat 0xFFFF no-op");

	args[0] = 6;
	args[1] = 0;
	args[2] = 0;
	args[3] = 0;
	host_ring(6, GHCI_GPU_OP_SESSION_OPEN, args, 4);
	host_check(host_ring_result() == FW_VK_ERROR_FEATURE_NOT_PRESENT, "SESSION_OPEN absent");

	/* Restore HW_WALKER present */
	host_walker_enable(1);
	fw_mmu_init();
	fw_mmu_set_pt_mem(0x01800000u, 0x40000u);

	/* W25: reject 0x0000 and 0xFFFF in SESSION_OPEN / SESSION_CLOSE */
	args[0] = GHCI_SESSION_KERNEL;
	args[1] = 0;
	args[2] = 0;
	args[3] = 0;
	host_ring(0, GHCI_GPU_OP_SESSION_OPEN, args, 4);
	host_check(host_ring_result() == FW_VK_ERROR_FEATURE_NOT_PRESENT, "SESSION_OPEN 0x0000 rejected");
	args[0] = GHCI_SESSION_ALL;
	host_ring(0, GHCI_GPU_OP_SESSION_OPEN, args, 4);
	host_check(host_ring_result() == FW_VK_ERROR_FEATURE_NOT_PRESENT, "SESSION_OPEN 0xFFFF rejected");
	args[0] = GHCI_SESSION_KERNEL;
	host_ring(0, GHCI_GPU_OP_SESSION_CLOSE, args, 1);
	host_check(host_ring_result() == FW_VK_ERROR_FEATURE_NOT_PRESENT, "SESSION_CLOSE 0x0000 rejected");
	args[0] = GHCI_SESSION_ALL;
	host_ring(0, GHCI_GPU_OP_SESSION_CLOSE, args, 1);
	host_check(host_ring_result() == FW_VK_ERROR_FEATURE_NOT_PRESENT, "SESSION_CLOSE 0xFFFF rejected");

	/* 1. Map 2 pages (8 KiB) at GPU VA 0x40000000 -> PA 0x10000000 */
	args[0] = TAG;
	args[1] = GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE;
	args[2] = 0; /* reserved */
	args[3] = 0x40000000u;
	args[4] = 0;
	args[5] = 0x10000000u;
	args[6] = 0;
	args[7] = 0x2000u;
	args[8] = 0;
	host_ring(TAG, GHCI_GPU_OP_VM_MAP, args, 9);
	host_check(host_ring_result() == 0, "VM_MAP 8KiB");

	/* 2. Map 1 page at GPU VA 0x40002000 -> PA 0x10002000 (same L2 table) */
	args[0] = TAG;
	args[1] = GHCI_VM_FLAG_READ;
	args[2] = 0;
	args[3] = 0x40002000u;
	args[4] = 0;
	args[5] = 0x10002000u;
	args[6] = 0;
	args[7] = 0x1000u;
	args[8] = 0;
	host_ring(TAG, GHCI_GPU_OP_VM_MAP, args, 9);
	host_check(host_ring_result() == 0, "VM_MAP second page");

	/* 3. Unmap 1 page at GPU VA 0x40001000 */
	args[0] = TAG;
	args[1] = 0;
	args[2] = 0;
	args[3] = 0x40001000u;
	args[4] = 0;
	args[5] = 0x1000u;
	args[6] = 0;
	host_ring(TAG, GHCI_GPU_OP_VM_UNMAP, args, 7);
	host_check(host_ring_result() == 0, "VM_UNMAP 4KiB");

	/* 4. Close session: frees L2 page tables and root page table */
	args[0] = TAG;
	host_ring(0, GHCI_GPU_OP_SESSION_CLOSE, args, 1);
	host_check(host_ring_result() == 0, "SESSION_CLOSE frees MMU tables");

	/* 5. W25 + W01: 16-bit logical session ID (0x1234) and 0xFFFF all-sessions VM_MAP/VM_UNMAP */
	args[0] = 0x1234u;
	args[1] = 0;
	args[2] = 0;
	args[3] = 0;
	host_ring(0, GHCI_GPU_OP_SESSION_OPEN, args, 4);
	host_check(host_ring_result() == 0 && fw_mmu_hw_slot(0x1234u) != 0u, "SESSION_OPEN 16-bit ID 0x1234");
	args[0] = GHCI_SESSION_ALL;
	args[1] = GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE;
	args[2] = 0;
	args[3] = 0x40010000u;
	args[4] = 0;
	args[5] = 0x10010000u;
	args[6] = 0;
	args[7] = 0x1000u;
	args[8] = 0;
	host_ring(0, GHCI_GPU_OP_VM_MAP, args, 9);
	host_check(host_ring_result() == 0, "VM_MAP 0xFFFF all-sessions");
	args[0] = 0x1234u;
	args[3] = 0x40020000u;
	args[5] = 0x10020000u;
	host_ring(0, GHCI_GPU_OP_VM_MAP, args, 9);
	host_check(host_ring_result() == 0, "VM_MAP 16-bit ID 0x1234");
	args[0] = GHCI_SESSION_ALL;
	args[1] = 0;
	args[2] = 0;
	args[3] = 0x40010000u;
	args[4] = 0;
	args[5] = 0x1000u;
	args[6] = 0;
	host_ring(0, GHCI_GPU_OP_VM_UNMAP, args, 7);
	host_check(host_ring_result() == 0, "VM_UNMAP 0xFFFF all-sessions");
	args[0] = 0x1234u;
	host_ring(0, GHCI_GPU_OP_SESSION_CLOSE, args, 1);
	host_check(host_ring_result() == 0 && fw_mmu_hw_slot(0x1234u) == 0u, "SESSION_CLOSE 16-bit ID 0x1234");

	(void)test_case("mmu", before);
}

/* Whether a SET_REG from the µop `from` on wrote a STATE word in [low, high). */
static int
set_reg_since(
	uint32_t from,
	uint32_t low,
	uint32_t high)
{
	uint32_t index;
	uint32_t word;

	index = host_uop_find(GHCI_OP_SET_REG, from);
	while (index < host_uop_count) {
		for (word = index + 1u; word + 1u <= index + (host_uops[index] & 0xFFu); word += 2u) {
			if (host_uops[word] >= low && host_uops[word] < high)
				return 1;
		}
		index = host_uop_find(GHCI_OP_SET_REG, index + 1u);
	}
	return 0;
}

/* Whether the firmware's state was reset (its base registers written), or the TU's slot windows written. */
static int
state_reset_since(
	uint32_t from)
{
	return set_reg_since(from, GHCI_S_VS_BASE, GHCI_S_VS_BASE + 1u);
}

static int
tu_window_since(
	uint32_t from)
{
	return set_reg_since(from, GHCI_S_TU, GHCI_S_TU + 256u) || set_reg_since(from, GHCI_S_TU_VS, GHCI_S_TU_VS + 256u);
}

/* A raw GHCI barrier and draw (they take the session's state in first). */
static void
raw_barrier_draw(void)
{
	uint32_t args[4];

	args[0] = 0;
	args[1] = 0;
	args[2] = 0;
	host_raw(TAG, GHCI_CMD_BARRIER | 4u << 8, args, 3);
	args[0] = 3;
	args[1] = 1;
	args[2] = 0;
	args[3] = 0;
	host_raw(TAG, GHCI_CMD_DRAW | 5u << 8, args, 4);
}

/* A raw BIND_SESSION of the kernel's session (no MMU, no protection). */
static void
raw_bind(void)
{
	uint32_t args[1];

	args[0] = GHCI_SESSION_KERNEL;
	host_raw(TAG, GHCI_CMD_BIND_SESSION | 2u << 8, args, 1);
}

/* A firmware start over the flat physical mode, the hardware's bind counter at `epoch`. */
static void
start_flat(
	uint32_t epoch)
{
	host_reset();
	host_walker_enable(0);
	fw_mmu_init();
	host_bind_epoch_set(epoch);
	start_firmware();
}

/*
 * The firmware's session state and the bind counter: the counter at the
 * firmware's start, a bind the counter has not caught up with, and the
 * firmware's own bind, reset nothing the firmware did not bind itself
 * and never write the TU's slot windows (that would put the TU in the
 * legacy descriptor mode).
 */
static void
test_bind_epoch(void)
{
	uint32_t mark;
	int before;

	before = host_failures;

	/* The counter is not zero at the start (a board reset left it so): no reset of the state. */
	start_flat(5);
	mark = host_uop_count;
	raw_barrier_draw();
	host_check(!state_reset_since(mark), "no reset at the start with the counter at 5");
	host_check(!tu_window_since(mark), "no TU window write at the start");

	/* A bind the firmware did not issue: the state is reset, still not the TU's windows. */
	host_bind_epoch_set(6);
	mark = host_uop_count;
	raw_barrier_draw();
	host_check(state_reset_since(mark), "a foreign bind resets the state");
	host_check(!tu_window_since(mark), "the reset leaves the TU windows");
	mark = host_uop_count;
	raw_barrier_draw();
	host_check(!state_reset_since(mark), "the reset happens once");

	/* The counter has not caught up with the firmware's bind: the next commands do not reset. */
	start_flat(5);
	raw_barrier_draw();
	host_bind_epoch_hold(1);
	raw_bind();
	host_check(host_state_written(0x1FCu), "the bind wrote the session register");
	mark = host_uop_count;
	raw_barrier_draw();
	host_check(!state_reset_since(mark), "no reset while the bind is pending");
	host_check(!tu_window_since(mark), "no TU window write while the bind is pending");
	host_bind_epoch_hold(0);
	mark = host_uop_count;
	raw_barrier_draw();
	host_check(!state_reset_since(mark), "no reset when the bind has run");

	/* The first command after the start is a bind (the counter at 5): the next command does not reset. */
	start_flat(5);
	host_bind_epoch_hold(1);
	raw_bind();
	host_bind_epoch_hold(0);
	mark = host_uop_count;
	raw_barrier_draw();
	host_check(!state_reset_since(mark), "no reset after a first bind");

	/* The firmware's own bind: the session register, no TU window, nothing more after it. */
	start_flat(0);
	mark = host_uop_count;
	raw_bind();
	host_check(set_reg_since(mark, 0x1FCu, 0x1FDu), "the bind writes the session register");
	host_check(!tu_window_since(mark), "the bind leaves the TU windows");
	mark = host_uop_count;
	raw_barrier_draw();
	host_check(!state_reset_since(mark), "no reset after the bind");

	(void)test_case("bind_epoch", before);
}

/*
 * Session protection (docs/ghci.md section 11.6, design §17.15): the
 * PROTECTED open's failures, MEMORY's table bytes (READ_ONLY, unaligned,
 * another session's range, IMPORTED, FREE_MEMORY), the grants (two of a
 * range, the session's share of the CAM, REVOKE after a drain), the
 * slabs (zeros, then the slot; an empty slab goes back), a PROGRAM in
 * another session's memory (the checked DMA is refused), and the close.
 */
static void
test_protection(void)
{
	static const uint32_t entries[] = { 7, 0, 0, 2 };
	uint32_t args[9];
	uint32_t slot;
	uint32_t other;
	uint32_t index;
	uint32_t event;
	uint32_t second;
	uint32_t selfs;
	uint32_t invs;
	uint32_t refused;
	int zero;
	int before;

	before = host_failures;

	/* No table: the open fails (INITIALIZATION_FAILED); flags[0] reserved; tag 0/0xFFFF never open. */
	host_reset();
	host_prot_enable(2, 64);
	fw_prot_init();
	start_firmware();
	args[0] = TAG;
	args[1] = 1u; /* reserved bit 0 must be rejected */
	args[2] = 0;
	args[3] = 0;
	host_ring(0, GHCI_GPU_OP_SESSION_OPEN, args, 4);
	host_check(host_ring_result() == FW_VK_ERROR_FEATURE_NOT_PRESENT, "SESSION_OPEN flags[0] reserved");
	args[1] = 0;
	host_ring(0, GHCI_GPU_OP_SESSION_OPEN, args, 4);
	host_check(host_ring_result() == FW_VK_ERROR_INITIALIZATION_FAILED, "PROTECTED without the table");
	host_check(!fw_session_is_open(TAG), "the session is not open");
	host_prot_table(TABLE_BASE, 0, TABLE_GRANULES);
	args[0] = 0;
	host_ring(0, GHCI_GPU_OP_SESSION_OPEN, args, 4);
	host_check(host_ring_result() == FW_VK_ERROR_FEATURE_NOT_PRESENT, "PROTECTED session 0");

	/* Two slots: the third protected session finds none. */
	for (index = 0; index < 3u; index++) {
		args[0] = TAG + index;
		host_ring(0, GHCI_GPU_OP_SESSION_OPEN, args, 4);
		if (index < 2u)
			host_check(host_ring_result() == 0, "a protected session");
	}
	host_check(host_ring_result() == FW_VK_ERROR_OUT_OF_DEVICE_MEMORY, "no slot left");
	host_check(host_prot_slot(TAG) != host_prot_slot(TAG + 1u) && host_prot_slot(TAG + 2u) == 0, "SLOT_MAP");
	slot = host_prot_slot(TAG);
	other = host_prot_slot(TAG + 1u);

	/* MEMORY: the slot's bytes, READ_ONLY's bit; unaligned and another session's are refused. */
	invs = host_prot_invs;
	host_frame_begin();
	stage_session_memory(0, 0x100, MEMORY_BASE, 0x2000, 0);
	stage_session_memory(1, 0x101, MEMORY_BASE + 0x2000u, 0x1000, GHCI_MEMORY_READ_ONLY);
	stage_session_memory(2, 0x102, MEMORY_BASE + 0x3000u, 0x800, 0);
	stage_session_memory(3, 0x103, MEMORY_BASE + 0x10000u, 0x1000, GHCI_MEMORY_IMPORTED);
	(void)host_frame_run(TAG, 4);
	host_check(host_result(0) == 0 && host_result(1) == 0, "MEMORY");
	host_check(host_result(2) == FW_VK_ERROR_INITIALIZATION_FAILED, "MEMORY not granule aligned");
	host_check(host_result(3) == 0, "MEMORY IMPORTED");
	host_check(host_prot_byte(MEMORY_BASE) == slot && host_prot_byte(MEMORY_BASE + 0x1000u) == slot, "the bytes");
	host_check(host_prot_byte(MEMORY_BASE + 0x2000u) == (slot | 0x40u), "the READ_ONLY byte");
	host_check(host_prot_byte(MEMORY_BASE + 0x3000u) == 0 && host_prot_byte(MEMORY_BASE + 0x10000u) == 0,
		   "no bytes for the refused or the imported range");
	host_check(host_prot_invs > invs, "the MC's copy invalidated");
	host_frame_begin();
	stage_session_memory(0, 0x200, MEMORY_BASE + 0x1000u, 0x1000, 0);
	stage_session_memory(1, 0x201, MEMORY_BASE + 0x20000u, 0x1000, 0);
	(void)host_frame_run(TAG + 1u, 2);
	host_check(host_result(0) == FW_VK_ERROR_INITIALIZATION_FAILED, "MEMORY of another session's range");
	host_check(host_result(1) == 0 && host_prot_byte(MEMORY_BASE + 0x20000u) == other, "the other session's MEMORY");
	host_check(host_prot_byte(MEMORY_BASE + 0x1000u) == slot, "the first session's byte is kept");
	host_check(host_prot_allowed(slot, MEMORY_BASE, 1) && !host_prot_allowed(other, MEMORY_BASE, 0) &&
		   !host_prot_allowed(slot, MEMORY_BASE + 0x2000u, 1) && host_prot_allowed(slot, MEMORY_BASE + 0x2000u, 0),
		   "the judgement of the bytes");

	/* FREE_MEMORY: the bytes are free. */
	host_frame_begin();
	host_record(GHCI_VK_FREE_MEMORY, 0);
	host_u64(DEVICE);
	host_u64(0x100);
	host_u64(0);
	(void)host_frame_run(TAG, 1);
	host_check(host_prot_byte(MEMORY_BASE) == 0 && host_prot_byte(MEMORY_BASE + 0x1000u) == 0, "FREE_MEMORY");

	/* GRANT: two of a range are two entries; the 64 entries are one pool, one session may take them all. */
	ring_grant(TAG, GHCI_GRANT_READ, MEMORY_BASE + 0x20000u, 0x1000);
	host_check(host_ring_result() == 0, "BUFFER_GRANT");
	ring_grant(TAG, GHCI_GRANT_READ, MEMORY_BASE + 0x20000u, 0x1000);
	host_check(host_prot_cam(slot, MEMORY_BASE + 0x20000u, 0x1000) == 2u, "two entries");
	host_check(host_prot_allowed(slot, MEMORY_BASE + 0x20000u, 0) && !host_prot_allowed(slot, MEMORY_BASE + 0x20000u, 1),
		   "a read grant");
	for (index = 2; index < 64u; index++) {
		ring_grant(TAG, GHCI_GRANT_READ, MEMORY_BASE + 0x20000u, 0x1000);
		if (host_ring_result() != 0)
			break;
	}
	host_check(index == 64u && host_prot_cam(slot, 0, 0) == 64u, "one session takes every entry");
	ring_grant(TAG, GHCI_GRANT_READ, MEMORY_BASE + 0x20000u, 0x1000);
	host_check(host_ring_result() == FW_VK_ERROR_OUT_OF_DEVICE_MEMORY, "no entry left");
	ring_grant(TAG + 1u, GHCI_GRANT_READ, MEMORY_BASE + 0x20000u, 0x1000);
	host_check(host_ring_result() == FW_VK_ERROR_OUT_OF_DEVICE_MEMORY, "none for another session either");
	ring_grant(TAG, GHCI_GRANT_READ, MEMORY_BASE + 0x20800u, 0x1000);
	host_check(host_ring_result() == FW_VK_ERROR_INITIALIZATION_FAILED, "a grant not granule aligned");

	/* REVOKE: after a drain (the firmware's SELF wait), one entry goes; none: nothing. */
	selfs = host_prot_selfs;
	ring_revoke(TAG, MEMORY_BASE + 0x20000u, 0x1000);
	host_check(host_ring_result() == 0 && host_prot_selfs > selfs, "BUFFER_REVOKE drains");
	host_check(host_prot_cam(slot, MEMORY_BASE + 0x20000u, 0x1000) == 63u, "one entry revoked");
	ring_grant(TAG + 1u, GHCI_GRANT_READ, MEMORY_BASE, 0x1000);
	host_check(host_ring_result() == 0 && host_prot_cam(other, MEMORY_BASE, 0x1000) == 1u,
		   "the freed entry to another session");
	ring_revoke(TAG, MEMORY_BASE + 0x30000u, 0x1000);
	host_check(host_ring_result() == 0, "REVOKE of no grant");

	/* A slab: zeros over the heap's old bytes, then the slot; two events share it. */
	memset(&host_mem[HOST_HEAP + FW_BUILTIN_BYTES], 0xA5, 0x40000);
	host_frame_begin();
	for (index = 0; index < 2u; index++) {
		host_record(GHCI_VK_CREATE_EVENT, index);
		host_u64(DEVICE);
		host_u64(1);
		host_u32(10);
		host_u64(0);
		host_u32(0);
		host_u64(0);
		host_u64(1);
		host_u64(0x810u + index);
	}
	(void)host_frame_run(TAG, 2);
	event = host_result_aux(0);
	second = host_result_aux(1);
	host_check(host_result(0) == 0 && host_result(1) == 0, "CREATE_EVENT");
	host_check((event & 0xFFFu) == 0 && (second & ~0xFFFu) == event, "two events in one slab");
	host_check(host_prot_byte(event) == slot, "the slab's byte");
	zero = 1;
	for (index = 0; index < 4096u; index += 4u) {
		if (host_peek(event + index) != 0)
			zero = 0;
	}
	host_check(zero, "the slab is zero");
	host_frame_begin();
	for (index = 0; index < 2u; index++) {
		host_record(GHCI_VK_DESTROY_EVENT, index);
		host_u64(DEVICE);
		host_u64(0x810u + index);
		host_u64(0);
	}
	(void)host_frame_run(TAG, 2);
	host_check(host_prot_byte(event) == 0, "an empty slab goes back");

	/* A PROGRAM in the other session's memory (not granted): the checked read is refused. */
	put_program(MEMORY_BASE + 0x40000u, 2, entries, 1, 8);
	refused = host_prot_refused;
	host_frame_begin();
	stage_session_memory(0, 0x202, MEMORY_BASE + 0x40000u, 0x1000, GHCI_MEMORY_READ_ONLY);
	host_record(GHCI_GPU_OP_PROGRAM, 1);
	host_u64(0x900);
	host_u32(2);
	host_u32(0x47534931u);
	host_u64(MEMORY_BASE + 0x40000u);
	host_u32(0x1000);
	host_u32(0);
	(void)host_frame_run(TAG + 1u, 2);
	host_check(host_result(0) == 0 && host_result(1) == 0 && host_prot_refused == refused,
		   "PROGRAM in the session's memory");
	host_frame_begin();
	host_record(GHCI_GPU_OP_PROGRAM, 0);
	host_u64(0x900);
	host_u32(2);
	host_u32(0x47534931u);
	host_u64(MEMORY_BASE + 0x40000u);
	host_u32(0x1000);
	host_u32(0);
	(void)host_frame_run(TAG, 1);
	host_check(host_result(0) == FW_VK_ERROR_INITIALIZATION_FAILED && host_prot_refused > refused,
		   "PROGRAM in another session's memory");

	/* The close: no byte of the slot, no entry, the slot unmapped; the other session keeps its own. */
	args[0] = TAG;
	host_ring(0, GHCI_GPU_OP_SESSION_CLOSE, args, 1);
	host_check(table_count(slot) == 0 && host_prot_cam(slot, 0, 0) == 0 && host_prot_slot(TAG) == 0, "the close");
	host_check(host_prot_byte(MEMORY_BASE + 0x20000u) == other, "the other session's byte");

	/* The slot comes back last: open 16-bit logical session 0x1234 and test W01 PROT VM_MAP / VM_UNMAP. */
	args[0] = 0x1234u;
	args[1] = 0;
	args[2] = 0;
	args[3] = 0;
	host_ring(0, GHCI_GPU_OP_SESSION_OPEN, args, 4);
	host_check(host_ring_result() == 0 && host_prot_slot(0x1234u) == slot, "the freed slot reused for 0x1234");

	/* W01 PROT VM_MAP: claim own writable range */
	args[0] = 0x1234u;
	args[1] = GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE;
	args[2] = 0;
	args[3] = MEMORY_BASE + 0x50000u;
	args[4] = 0;
	args[5] = MEMORY_BASE + 0x50000u;
	args[6] = 0;
	args[7] = 0x1000u;
	args[8] = 0;
	host_ring(0, GHCI_GPU_OP_VM_MAP, args, 9);
	host_check(host_ring_result() == 0 && host_prot_byte(MEMORY_BASE + 0x50000u) == slot,
		   "PROT VM_MAP own WRITE");

	/* W01 PROT VM_MAP 0xFFFF READ-only -> PUBLIC | READ_ONLY; WRITE -> COLLISION */
	args[0] = GHCI_SESSION_ALL;
	args[1] = GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE;
	args[3] = MEMORY_BASE + 0x51000u;
	args[5] = MEMORY_BASE + 0x51000u;
	host_ring(0, GHCI_GPU_OP_VM_MAP, args, 9);
	host_check(host_ring_result() == FW_VK_ERROR_INITIALIZATION_FAILED &&
		   host_peek(HOST_FRAME_RESULT + 20u) == 0u, "PROT VM_MAP 0xFFFF WRITE invalid");
	args[1] = GHCI_VM_FLAG_READ;
	host_ring(0, GHCI_GPU_OP_VM_MAP, args, 9);
	host_check(host_ring_result() == 0 && host_prot_byte(MEMORY_BASE + 0x51000u) == 0xC0u,
		   "PROT VM_MAP 0xFFFF PUBLIC");

	/* W01 foreign WRITE collision, then foreign READ-only grant, then NO_GRANT = 4 when CAM full */
	args[0] = TAG + 1u;
	args[1] = GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE;
	args[3] = MEMORY_BASE + 0x50000u;
	args[5] = MEMORY_BASE + 0x50000u;
	host_ring(0, GHCI_GPU_OP_VM_MAP, args, 9);
	host_check(host_ring_result() == FW_VK_ERROR_INITIALIZATION_FAILED &&
		   host_peek(HOST_FRAME_RESULT + 20u) == GHCI_VM_MAP_COLLISION, "PROT VM_MAP foreign WRITE collision");
	args[1] = GHCI_VM_FLAG_READ;
	host_ring(0, GHCI_GPU_OP_VM_MAP, args, 9);
	host_check(host_ring_result() == 0 && host_prot_cam(other, MEMORY_BASE + 0x50000u, 0x1000) == 1u,
		   "PROT VM_MAP foreign READ grant");

	/* Fill all remaining CAM entries (63 free out of 64) and verify NO_GRANT == 4 */
	for (index = 0u; index < 63u; index++) {
		args[0] = TAG + 1u;
		args[1] = GHCI_VM_FLAG_READ;
		args[3] = MEMORY_BASE + 0x50000u;
		args[5] = MEMORY_BASE + 0x50000u;
		host_ring(0, GHCI_GPU_OP_VM_MAP, args, 9);
		if (host_ring_result() != 0)
			break;
	}
	host_check(index == 63u && host_prot_cam(0, 0, 0) == 64u, "CAM filled to 64 grants");
	args[0] = TAG + 1u;
	args[1] = GHCI_VM_FLAG_READ;
	args[3] = MEMORY_BASE + 0x50000u;
	args[5] = MEMORY_BASE + 0x50000u;
	host_ring(0, GHCI_GPU_OP_VM_MAP, args, 9);
	host_check(host_ring_result() == FW_VK_ERROR_OUT_OF_DEVICE_MEMORY &&
		   host_peek(HOST_FRAME_RESULT + 20u) == GHCI_VM_MAP_NO_GRANT, "PROT VM_MAP NO_GRANT=4");

	/* Invalid session ID in VM_MAP */
	args[0] = 0x9999u;
	args[1] = GHCI_VM_FLAG_READ;
	host_ring(0, GHCI_GPU_OP_VM_MAP, args, 9);
	host_check(host_ring_result() == FW_VK_ERROR_INITIALIZATION_FAILED &&
		   host_peek(HOST_FRAME_RESULT + 20u) == GHCI_VM_MAP_INVALID_SESSION, "PROT VM_MAP INVALID_SESSION");

	/* PROT VM_UNMAP clears 0xFFFF PUBLIC and own range */
	args[0] = GHCI_SESSION_ALL;
	args[1] = 0;
	args[2] = 0;
	args[3] = MEMORY_BASE + 0x51000u;
	args[4] = 0;
	args[5] = 0x1000u;
	args[6] = 0;
	host_ring(0, GHCI_GPU_OP_VM_UNMAP, args, 7);
	host_check(host_ring_result() == 0 && host_prot_byte(MEMORY_BASE + 0x51000u) == 0u,
		   "PROT VM_UNMAP 0xFFFF");
	args[0] = 0x1234u;
	args[3] = MEMORY_BASE + 0x50000u;
	host_ring(0, GHCI_GPU_OP_VM_UNMAP, args, 7);
	host_check(host_ring_result() == 0 && host_prot_byte(MEMORY_BASE + 0x50000u) == 0u,
		   "PROT VM_UNMAP own");

	(void)test_case("prot", before);
}

/* ---------------- GHCI 1.1 / v003 Helpers & Test Suites ---------------- */

static uint32_t
v003_hdr(uint32_t op, uint32_t total_dwords, uint32_t flags)
{
	return (op & 0xFFu) | ((total_dwords & 0xFFu) << 8) | ((flags & 0xFFFFu) << 16);
}

static void
v003_raw_vm_map(
	uint32_t sid, uint32_t flags, uint64_t gpu_va, uint64_t phys,
	uint64_t size, uint64_t pt_pa, uint32_t pt_bytes, uint64_t comp_pa)
{
	uint32_t a[15];
	a[0] = sid;
	a[1] = flags;
	a[2] = 0u;
	a[3] = (uint32_t)gpu_va;
	a[4] = (uint32_t)(gpu_va >> 32);
	a[5] = (uint32_t)phys;
	a[6] = (uint32_t)(phys >> 32);
	a[7] = (uint32_t)size;
	a[8] = (uint32_t)(size >> 32);
	a[9] = (uint32_t)pt_pa;
	a[10] = (uint32_t)(pt_pa >> 32);
	a[11] = pt_bytes;
	a[12] = 0u;
	a[13] = (uint32_t)comp_pa;
	a[14] = (uint32_t)(comp_pa >> 32);
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_VM_MAP, 16u, 0u), a, 15u);
}

static void
v003_raw_vm_unmap(
	uint32_t sid, uint32_t flags, uint64_t gpu_va, uint64_t size,
	uint64_t comp_pa, uint32_t comp_bytes)
{
	uint32_t a[11];
	a[0] = sid;
	a[1] = flags;
	a[2] = 0u;
	a[3] = (uint32_t)gpu_va;
	a[4] = (uint32_t)(gpu_va >> 32);
	a[5] = (uint32_t)size;
	a[6] = (uint32_t)(size >> 32);
	a[7] = (uint32_t)comp_pa;
	a[8] = (uint32_t)(comp_pa >> 32);
	a[9] = comp_bytes;
	a[10] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_VM_UNMAP, 12u, 0u), a, 11u);
}

static void
v003_raw_session_open(uint32_t sid, uint32_t flags, uint64_t pt_pa, uint32_t pt_bytes)
{
	uint32_t a[5];
	a[0] = sid;
	a[1] = flags;
	a[2] = (uint32_t)pt_pa;
	a[3] = (uint32_t)(pt_pa >> 32);
	a[4] = pt_bytes;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SESSION_OPEN, 6u, 0u), a, 5u);
}

static void
v003_raw_session_close(uint32_t sid)
{
	uint32_t a[1];
	a[0] = sid;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SESSION_CLOSE, 2u, 0u), a, 1u);
}

static void
v003_raw_bind_session(uint32_t sid)
{
	uint32_t a[1];
	a[0] = sid;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BIND_SESSION, 2u, 0u), a, 1u);
}

static void
v003_raw_mmu_enable(uint64_t pt_pa, uint32_t pt_bytes)
{
	uint32_t a[5];
	a[0] = 0u;
	a[1] = (uint32_t)pt_pa;
	a[2] = (uint32_t)(pt_pa >> 32);
	a[3] = pt_bytes;
	a[4] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_MMU_ENABLE, 6u, 0u), a, 5u);
}

static void
v003_start_flat_vram(void)
{
	host_reset();
	host_walker_enable(0);
	host_set_boot_va_pa(32u, 40u);
	host_set_mem_layout(0x01000000u, 0x00800000u, 0x00800000u);
	fw_heap_init();
	fw_object_init();
	fw_prot_init();
	fw_mmu_init();
	fw_pmem_boot_init();
	fw_uop_reset();
	fw_ghci_bind_epoch_forget();
}

static void
v003_start_flat_simple(void)
{
	host_reset();
	host_walker_enable(0);
	host_set_boot_va_pa(32u, 40u);
	fw_heap_init();
	fw_object_init();
	fw_prot_init();
	fw_mmu_init();
	fw_pmem_boot_init();
	fw_uop_reset();
	fw_ghci_bind_epoch_forget();
	v003_raw_bind_session(0u);
}

static void
v003_make_gfx_pso(uint32_t pso_addr)
{
	GhciPipelineState pso;
	memset(&pso, 0, sizeof(pso));
	pso.vs_code_va = 0x00210000ull;
	pso.fs_code_va = 0x00211000ull;
	pso.flags = 3u; /* TRIANGLE */
	pso.raster_state = (16u << 6); /* line_width = 1.0 */
	pso.blend_state = (0xFu << 27);
	pso.shader_resource_limits = (8u << 0) | (8u << 8);
	memcpy(&host_mem[pso_addr], &pso, sizeof(pso));
}

static void
v003_bind_valid_gfx_pso(uint32_t tag, uint32_t pso_addr)
{
	uint32_t a[2];
	v003_make_gfx_pso(pso_addr);
	a[0] = pso_addr;
	a[1] = 0u;
	host_fault_clear();
	host_raw(tag, v003_hdr(GHCI_CMD_BIND_PIPELINE, 3u, 0u), a, 2u);
}

/*
 * 1. Flat-physical + Local-VRAM mode & CAP_PROT HOST_LIMIT bounds
 */
static void
test_v003_flat_vram(void)
{
	uint32_t comp_pa = 0x00200000u;
	uint32_t unmap_comp = 0x00200100u;
	uint32_t nc_before;
	uint32_t cpy[7];
	int before = host_failures;

	v003_start_flat_vram();
	host_check(host_prot_zero_done == 1u, "flat-vram boot signals prot_zero_done");

	/* Valid 0xFFFF VM_MAP in host range [0, HOST_LIMIT) */
	nc_before = host_dma_nocache_cnt;
	v003_raw_vm_map(GHCI_SESSION_ALL, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE,
			0x00300000ull, 0x00300000ull, 0x4000ull, 0ull, 0u, comp_pa);
	host_check(host_fault_count == 0u && host_peek(comp_pa) == 0u, "flat-vram VM_MAP host OK");
	host_check(host_dma_nocache_cnt > nc_before, "flat-vram VM_MAP comp_pa uses NOCACHE");

	/* Valid 0xFFFF VM_MAP in local VRAM [0x01000000, 0x01800000) */
	v003_raw_vm_map(GHCI_SESSION_ALL, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE,
			0x01000000ull, 0x01000000ull, 0x10000ull, 0ull, 0u, comp_pa);
	host_check(host_fault_count == 0u && host_peek(comp_pa) == 0u, "flat-vram VM_MAP VRAM OK");

	/* Rejects gpu_va != phys_addr */
	v003_raw_vm_map(GHCI_SESSION_ALL, GHCI_VM_FLAG_READ,
			0x00300000ull, 0x00301000ull, 0x1000ull, 0ull, 0u, comp_pa);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "flat-vram VM_MAP va!=pa INVALID_OP");

	/* Rejects non-0xFFFF session_id */
	v003_raw_vm_map(0u, GHCI_VM_FLAG_READ,
			0x00300000ull, 0x00300000ull, 0x1000ull, 0ull, 0u, comp_pa);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "flat-vram VM_MAP sid!=0xFFFF INVALID_OP");

	/* Rejects gap between HOST_LIMIT (0x800000) and VRAM (0x1000000) */
	v003_raw_vm_map(GHCI_SESSION_ALL, GHCI_VM_FLAG_READ,
			0x00900000ull, 0x00900000ull, 0x1000ull, 0ull, 0u, comp_pa);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "flat-vram VM_MAP gap INVALID_OP");

	/* Rejects host->VRAM spanning range */
	v003_raw_vm_map(GHCI_SESSION_ALL, GHCI_VM_FLAG_READ,
			0x007FF000ull, 0x007FF000ull, 0x2000ull, 0ull, 0u, comp_pa);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "flat-vram VM_MAP cross-limit INVALID_OP");

	/* Rejects 64-bit wrap & >2^max(VA,32) & size==0 */
	v003_raw_vm_map(GHCI_SESSION_ALL, GHCI_VM_FLAG_READ,
			0xFFFFF000ull, 0xFFFFF000ull, 0x2000ull, 0ull, 0u, comp_pa);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "flat-vram VM_MAP >2^32 INVALID_OP");
	v003_raw_vm_map(GHCI_SESSION_ALL, GHCI_VM_FLAG_READ,
			0x00300000ull, 0x00300000ull, 0ull, 0ull, 0u, comp_pa);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "flat-vram VM_MAP size==0 INVALID_OP");

	/* Rejects PROTECTED flag[5] when CAP_MMU==0 */
	v003_raw_vm_map(GHCI_SESSION_ALL, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_PROTECTED,
			0x01000000ull, 0x01000000ull, 0x1000ull, 0ull, 0u, comp_pa);
	host_check(host_fault_count == 1u && host_last_fault_kind == 2u, "flat-vram VM_MAP PROTECTED KICK_ABSENT");

	/* Valid and invalid VM_UNMAP in flat-vram mode */
	v003_raw_vm_unmap(GHCI_SESSION_ALL, 0u, 0x01000000ull, 0x10000ull, unmap_comp, 64u);
	host_check(host_fault_count == 0u && host_peek(unmap_comp) == 0u && host_peek(unmap_comp + 4u) == 0u,
		   "flat-vram VM_UNMAP VRAM OK");
	v003_raw_vm_unmap(GHCI_SESSION_ALL, 0u, 0x00900000ull, 0x1000ull, unmap_comp, 64u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "flat-vram VM_UNMAP gap INVALID_OP");

	/* BIND_SESSION 0 OK, non-zero INVALID_OP; SESSION_OPEN KICK_ABSENT */
	v003_raw_bind_session(0u);
	host_check(host_fault_count == 0u, "flat-vram BIND_SESSION(0) OK");
	v003_raw_bind_session(1u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "flat-vram BIND_SESSION(1) INVALID_OP");
	v003_raw_session_open(1u, 0u, 0ull, 0u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 2u, "flat-vram SESSION_OPEN KICK_ABSENT");

	/* CMD_COPY_BUFFER host <-> local VRAM */
	host_poke(0x00300000u, 0x11223344u);
	host_poke(0x00300004u, 0x55667788u);
	cpy[0] = 0x00300000u; cpy[1] = 0u;
	cpy[2] = 0x01000000u; cpy[3] = 0u;
	cpy[4] = 8u; cpy[5] = 0u; cpy[6] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_COPY_BUFFER, 8u, 0u), cpy, 7u);
	host_check(host_fault_count == 0u && host_peek(0x01000000u) == 0x11223344u &&
		   host_peek(0x01000004u) == 0x55667788u, "flat-vram COPY_BUFFER host->VRAM");

	/* CAP_PROT with HOST_LIMIT rejects PA >= HOST_LIMIT and uses NOCACHE on PROT_TABLE */
	host_reset();
	host_prot_enable(4u, 64u);
	host_set_mem_layout(0u, 0u, 0x00800000u);
	host_prot_table(TABLE_BASE, 0u, 0x00800000u >> 12);
	fw_heap_init();
	fw_object_init();
	fw_prot_init();
	fw_mmu_init();
	v003_raw_session_open(1u, 0u, 0ull, 0u);
	host_check(host_fault_count == 0u, "PROT session open OK");
	nc_before = host_dma_nocache_cnt;
	v003_raw_vm_map(1u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE,
			0x00300000ull, 0x00300000ull, 0x2000ull, 0ull, 0u, 0x00210000ull);
	host_check(host_fault_count == 0u && host_peek(0x00210000u) == 0u && host_dma_nocache_cnt > nc_before,
		   "PROT VM_MAP in HOST_LIMIT OK + NOCACHE");
	v003_raw_vm_map(1u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE,
			0x00800000ull, 0x00800000ull, 0x1000ull, 0ull, 0u, 0x00210000ull);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "PROT VM_MAP >= HOST_LIMIT INVALID_OP");

	(void)test_case("v003.flat_vram", before);
}

/*
 * 2. CAP_MMU + CAP_PROTECTED_MEMORY (PMEM bitmap, PTE.P, unidirectional rules, 4-step zeroing, post-CTRL.RESET zeroing)
 */
static void
test_v003_pmem_and_coherence(void)
{
	uint32_t vram_base = 0x01000000u;
	uint32_t vram_size = 0x00800000u; /* 8 MiB: bitmap = 4 KiB at 0x017FF000 */
	uint32_t comp_pa = 0x00200000u;
	uint32_t unmap_comp = 0x00200100u;
	uint32_t pt_kern = 0x01001000u;
	uint32_t pt_s1 = 0x01002000u;
	uint32_t pt_s2 = 0x01003000u;
	uint32_t pt_pool = 0x01010000u;
	uint32_t vram_prot_page = 0x01100000u;
	uint32_t vram_norm_page = 0x01101000u;
	uint32_t host_norm_page = 0x00300000u;
	uint32_t wmem[4];
	uint32_t l2_before, inv_before, prot_dma_before, nc_before;
	uint32_t i, all_zero;
	int before = host_failures;

	host_reset();
	host_walker_enable(1);
	host_set_boot_va_pa(32u, 40u);
	host_set_mem_layout(vram_base, vram_size, 0x00800000u);
	fw_heap_init();
	fw_object_init();
	fw_prot_init();
	fw_mmu_init();
	fw_pmem_boot_init();

	host_check(host_prot_zero_done == 1u, "PMEM POR sets prot_zero_done");
	host_check(host_pmem_tbase == (uint64_t)(vram_base + vram_size - 4096u), "PMEM POR bitmap at top of VRAM");
	host_check(host_pmem_invs >= 1u, "PMEM POR invalidates PLB");

	/* CMD_MMU_ENABLE rejects host PA and PMEM bitmap overlap, accepts VRAM PA */
	v003_raw_mmu_enable(0x00300000ull, 4096u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "MMU_ENABLE rejects host PA when VRAM exists");
	v003_raw_mmu_enable(host_pmem_tbase, 4096u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "MMU_ENABLE rejects PMEM bitmap PA");
	v003_raw_mmu_enable(pt_kern, 4096u);
	host_check(host_fault_count == 0u, "MMU_ENABLE in VRAM OK");

	/* CMD_SESSION_OPEN: normal sid=1, protected sid=2, reserved flags rejected */
	v003_raw_session_open(1u, 0u, pt_s1, 4096u);
	host_check(host_fault_count == 0u && host_mmu_slot_prot[fw_mmu_hw_slot(1u)] == 0u, "normal session open");
	v003_raw_session_open(2u, GHCI_SESSION_FLAG_PROTECTED, pt_s2, 4096u);
	host_check(host_fault_count == 0u && host_mmu_slot_prot[fw_mmu_hw_slot(2u)] == 1u, "protected session sets HW bit10");
	v003_raw_session_open(3u, 2u, 0x01004000ull, 4096u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "SESSION_OPEN reserved flags INVALID_OP");

	/* Map unprotected VRAM page into sid=1 */
	v003_raw_vm_map(1u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE,
			0x00100000ull, vram_norm_page, 4096ull, pt_pool, 0x4000u, comp_pa);
	host_check(host_fault_count == 0u && host_peek(comp_pa) == 0u, "sid=1 unprotected VRAM map OK");

	/* Reject PROTECTED flag on non-protected sid=1, host PA, bitmap PA, and already-unprotected VRAM PA */
	v003_raw_vm_map(1u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_PROTECTED,
			0x00101000ull, vram_prot_page, 4096ull, pt_pool + 0x4000u, 0x4000u, comp_pa);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "VM_MAP PROTECTED on non-prot session INVALID_OP");
	v003_raw_vm_map(2u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_PROTECTED,
			0x00200000ull, host_norm_page, 4096ull, pt_pool + 0x4000u, 0x4000u, comp_pa);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "VM_MAP PROTECTED on host PA INVALID_OP");
	v003_raw_vm_map(2u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_PROTECTED,
			0x00200000ull, host_pmem_tbase, 4096ull, pt_pool + 0x4000u, 0x4000u, comp_pa);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "VM_MAP PROTECTED on bitmap PA INVALID_OP");
	v003_raw_vm_map(2u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_PROTECTED,
			0x00200000ull, vram_norm_page, 4096ull, pt_pool + 0x4000u, 0x4000u, comp_pa);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u,
		   "VM_MAP PROTECTED on already-unprotected PA -> INVALID_OP");

	/* Valid PROTECTED map in sid=2 with COHERENT */
	inv_before = host_pmem_invs;
	v003_raw_vm_map(2u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE | GHCI_VM_FLAG_COHERENT | GHCI_VM_FLAG_PROTECTED,
			0x00200000ull, vram_prot_page, 4096ull, pt_pool + 0x8000u, 0x4000u, comp_pa);
	host_check(host_fault_count == 0u && host_peek(comp_pa) == 0u, "sid=2 PROTECTED+COHERENT map OK");
	host_check(host_pmem_invs > inv_before, "PROTECTED map invalidates PLB");
	/* Bitmap bit for vram_prot_page is set */
	{
		uint32_t pg = (vram_prot_page - vram_base) >> 12;
		uint8_t bm = host_mem[host_pmem_tbase + (pg >> 3)];
		host_check(((bm >> (pg & 7u)) & 1u) == 1u, "PMEM bitmap bit set for protected page");
	}
	/* Reject mapping that protected PA as unprotected in sid=1 */
	v003_raw_vm_map(1u, GHCI_VM_FLAG_READ,
			0x00102000ull, vram_prot_page, 4096ull, pt_pool + 0xC000u, 0x4000u, comp_pa);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u,
		   "VM_MAP unprotected on protected PA -> INVALID_OP");

	/* Map an unprotected host page RW into sid=2 to test unidirectional rule (read OK, write PERM_FAULT!) */
	v003_raw_vm_map(2u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE,
			0x00201000ull, host_norm_page, 4096ull, pt_pool + 0x10000u, 0x4000u, comp_pa);
	host_check(host_fault_count == 0u && host_peek(comp_pa) == 0u, "sid=2 maps unprotected page");

	/* Bind sid=2: write to PROTECTED+COHERENT page succeeds and sets DMA_GO_PROT | DMA_GO_NOCACHE */
	v003_raw_bind_session(2u);
	prot_dma_before = host_dma_prot_cnt;
	nc_before = host_dma_nocache_cnt;
	wmem[0] = 0x00200000u; wmem[1] = 0u; wmem[2] = 0xDEADBEEFu; wmem[3] = 0u;
	host_fault_clear();
	host_raw(2u, v003_hdr(GHCI_CMD_WRITE_MEM, 5u, 0u), wmem, 4u);
	host_check(host_fault_count == 0u && host_peek(vram_prot_page) == 0xDEADBEEFu,
		   "sid=2 WRITE_MEM to protected page OK");
	host_check(host_dma_prot_cnt > prot_dma_before && host_dma_nocache_cnt > nc_before,
		   "protected+coherent VA access sets DMA_GO_PROT & DMA_GO_NOCACHE");

	/* 4-step unmap of protected page: L2 flush + zero page + clear bitmap + PLB/TLB inval */
	l2_before = host_l2_flushes;
	inv_before = host_pmem_invs;
	v003_raw_vm_unmap(2u, 0u, 0x00200000ull, 4096ull, unmap_comp, 64u);
	host_check(host_fault_count == 0u && host_peek(unmap_comp) == 0u, "protected VM_UNMAP OK");
	host_check(host_l2_flushes > l2_before && host_pmem_invs > inv_before, "unmap flushes L2 & invalidates PLB");
	all_zero = 1u;
	for (i = 0u; i < 4096u; i += 4u) {
		if (host_peek(vram_prot_page + i) != 0u)
			all_zero = 0u;
	}
	host_check(all_zero != 0u, "protected page zeroed to 0 on VM_UNMAP");
	{
		uint32_t pg = (vram_prot_page - vram_base) >> 12;
		uint8_t bm = host_mem[host_pmem_tbase + (pg >> 3)];
		host_check(((bm >> (pg & 7u)) & 1u) == 0u, "PMEM bitmap bit cleared on VM_UNMAP");
	}

	/* Re-map protected page, test unidirectional PERM_FAULT (faults sid=2), then close zeroes page */
	host_poke(vram_prot_page, 0xCAFEBABEu);
	v003_raw_vm_map(2u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE | GHCI_VM_FLAG_PROTECTED,
			0x00202000ull, vram_prot_page, 4096ull, pt_pool + 0x14000u, 0x4000u, comp_pa);
	host_check(host_fault_count == 0u && host_peek(comp_pa) == 0u, "re-map protected page before fault+close");
	wmem[0] = 0x00201000u; wmem[1] = 0u; wmem[2] = 0xBAD0C0DEu; wmem[3] = 0u;
	host_fault_clear();
	host_raw(2u, v003_hdr(GHCI_CMD_WRITE_MEM, 5u, 0u), wmem, 4u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 10u && host_peek(host_norm_page) == 0u,
		   "protected session write to unprotected page -> PERM_FAULT");
	v003_raw_vm_unmap(2u, 0u, 0x00202000ull, 4096ull, unmap_comp, 64u);
	host_check(host_fault_count == 0u && host_peek(unmap_comp) == GHCI_VM_UNMAP_INVALID_SESSION,
		   "faulted session VM_UNMAP returns INVALID_SESSION");
	v003_raw_session_close(2u);
	host_check(host_fault_count == 0u && host_peek(vram_prot_page) == 0u, "protected page zeroed on SESSION_CLOSE");

	/* Post-CTRL.RESET zeroing: map protected page in sid=3, write secret, simulate CTRL.RESET */
	v003_raw_session_open(3u, GHCI_SESSION_FLAG_PROTECTED, 0x01005000ull, 4096u);
	v003_raw_vm_map(3u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE | GHCI_VM_FLAG_PROTECTED,
			0x00300000ull, vram_prot_page, 4096ull, pt_pool + 0x18000u, 0x4000u, comp_pa);
	host_poke(vram_prot_page, 0x5EC2E701u);
	host_poke(vram_prot_page + 4092u, 0x5EC2E702u);
	host_soft_reset();
	host_check(host_prot_zero_done == 1u, "post-CTRL.RESET sets prot_zero_done");
	host_check(host_peek(vram_prot_page) == 0u && host_peek(vram_prot_page + 4092u) == 0u,
		   "post-CTRL.RESET zeroes retained protected VRAM page");
	{
		uint32_t pg = (vram_prot_page - vram_base) >> 12;
		uint8_t bm = host_mem[host_pmem_tbase + (pg >> 3)];
		host_check(((bm >> (pg & 7u)) & 1u) == 0u, "post-CTRL.RESET clears PMEM bitmap");
	}

	/* CAP_PROTECTED_MEMORY == 0 -> SESSION_OPEN flags[0] raises KICK_ABSENT */
	host_cap_set(GHCI_CAP_W_EXT_CAP_FEATURE2, 0u);
	fw_mmu_init();
	fw_pmem_boot_init();
	v003_raw_mmu_enable(pt_kern, 4096u);
	v003_raw_session_open(4u, GHCI_SESSION_FLAG_PROTECTED, 0x01006000ull, 4096u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 2u, "SESSION_OPEN PROTECTED without cap -> KICK_ABSENT");

	(void)test_case("v003.pmem_coherence", before);
}

/*
 * 3. CMD_DISPATCH_BASE (0x2F), CMD_DISPATCH (0x30), CMD_BARRIER (0x31), CMD_BARRIER2 (0x38)
 */
static void
test_v003_dispatch_and_barrier2(void)
{
	uint32_t a[9];
	uint32_t mark, l2_before, idx;
	int before = host_failures;

	v003_start_flat_simple();

	/* Bind a valid compute PSO */
	{
		GhciPipelineState cpso;
		uint32_t ba[2] = { 0x00220000u, 0u };
		memset(&cpso, 0, sizeof(cpso));
		cpso.cs_code_va = 0x00221000ull;
		cpso.shader_resource_limits = (16u << 16);
		cpso.compute_local_size = (8u << 0) | (4u << 10) | (1u << 20);
		cpso.compute_lds_and_flags = 4096u; /* 4 KiB LDS -> S_ZERO_INIT_WG = 1 */
		memcpy(&host_mem[0x00220000u], &cpso, sizeof(cpso));
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_BIND_PIPELINE, 3u, 0u), ba, 2u);
		host_check(host_fault_count == 0u, "compute PSO bind OK");
		host_check(host_state[GHCI_S_ZERO_INIT_WG] == 1u, "compute PSO enables S_ZERO_INIT_WG");
	}

	/* CMD_DISPATCH_BASE valid */
	a[0] = 10u; a[1] = 20u; a[2] = 30u;
	a[3] = 4u;  a[4] = 5u;  a[5] = 6u;
	mark = host_uop_count;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_DISPATCH_BASE, 7u, 0u), a, 6u);
	host_check(host_fault_count == 0u, "DISPATCH_BASE valid OK");
	host_check(host_state[GHCI_S_BASE_GROUP_X] == 10u &&
		   host_state[GHCI_S_BASE_GROUP_Y] == 20u &&
		   host_state[GHCI_S_BASE_GROUP_Z] == 30u, "DISPATCH_BASE sets S_BASE_GROUP_X/Y/Z");
	host_check(host_uop_find(GHCI_OP_DISPATCH, mark) < host_uop_count, "DISPATCH_BASE emits OP_DISPATCH");

	/* CMD_DISPATCH_BASE zero count -> no-op */
	a[0] = 100u; a[1] = 0u; a[2] = 0u; a[3] = 4u; a[4] = 0u; a[5] = 1u;
	mark = host_uop_count;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_DISPATCH_BASE, 7u, 0u), a, 6u);
	host_check(host_fault_count == 0u && host_uop_find(GHCI_OP_DISPATCH, mark) == host_uop_count,
		   "DISPATCH_BASE zero count is no-op");

	/* CMD_DISPATCH_BASE base+count > 65535 (even when another axis count == 0, or 32-bit wrap!) */
	a[0] = 65535u; a[1] = 0u; a[2] = 0u; a[3] = 1u; a[4] = 1u; a[5] = 1u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_DISPATCH_BASE, 7u, 0u), a, 6u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "DISPATCH_BASE 65535+1 INVALID_OP");
	a[0] = 70000u; a[1] = 0u; a[2] = 0u; a[3] = 0u; a[4] = 0u; a[5] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_DISPATCH_BASE, 7u, 0u), a, 6u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "DISPATCH_BASE base>65535 w/ zero count INVALID_OP");
	a[0] = 0xFFFF0000u; a[1] = 0u; a[2] = 0u; a[3] = 0x00020000u; a[4] = 1u; a[5] = 1u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_DISPATCH_BASE, 7u, 0u), a, 6u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "DISPATCH_BASE u32 wrap INVALID_OP");

	/* CMD_DISPATCH resets base_group to 0 and rejects > 65535 */
	a[0] = 2u; a[1] = 3u; a[2] = 1u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_DISPATCH, 4u, 0u), a, 3u);
	host_check(host_fault_count == 0u && host_state[GHCI_S_BASE_GROUP_X] == 0u &&
		   host_state[GHCI_S_BASE_GROUP_Y] == 0u && host_state[GHCI_S_BASE_GROUP_Z] == 0u,
		   "DISPATCH resets S_BASE_GROUP to 0");
	a[0] = 65536u; a[1] = 1u; a[2] = 1u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_DISPATCH, 4u, 0u), a, 3u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "DISPATCH >65535 INVALID_OP");

	/* CMD_DISPATCH_INDIRECT > 65535 -> INVALID_OP (6 dwords) */
	host_poke(0x00230000u, 65536u);
	host_poke(0x00230004u, 1u);
	host_poke(0x00230008u, 1u);
	a[0] = 0x00230000u; a[1] = 0u; a[2] = 0u; a[3] = 0u; a[4] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_DISPATCH_INDIRECT, 6u, 0u), a, 5u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "DISPATCH_INDIRECT >65535 INVALID_OP");

	/* CMD_BARRIER flags[7] INVAL_L2 */
	l2_before = host_l2_flushes;
	a[0] = GHCI_STAGE_CS; a[1] = GHCI_STAGE_FS; a[2] = GHCI_BARRIER_FLAG_INVAL_L2;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BARRIER, 4u, 0u), a, 3u);
	host_check(host_fault_count == 0u && host_l2_flushes > l2_before, "BARRIER flags[7] INVAL_L2 OK");

	/* CMD_BARRIER2 AUTO_CACHE_OPS: HOST write + MEMORY_READ|DESCRIPTOR_READ -> INVAL_L2 + L1D|TEX|DESC, never ICACHE */
	memset(a, 0, sizeof(a));
	a[0] = (uint32_t)GHCI_STAGE2_HOST;
	a[2] = (uint32_t)GHCI_STAGE2_ALL_COMMANDS;
	a[4] = (uint32_t)GHCI_ACCESS2_HOST_WRITE;
	a[6] = (uint32_t)(GHCI_ACCESS2_MEMORY_READ | GHCI_ACCESS2_DESCRIPTOR_READ);
	a[8] = GHCI_BARRIER2_FLAG_AUTO_CACHE_OPS;
	l2_before = host_l2_flushes;
	mark = host_uop_count;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BARRIER2, 10u, 0u), a, 9u);
	host_check(host_fault_count == 0u && host_l2_flushes > l2_before, "BARRIER2 AUTO HOST_WRITE flushes/invals L2");
	idx = host_uop_find(GHCI_OP_INVALIDATE, mark);
	host_check(idx < host_uop_count && (((host_uops[idx] >> 8) & 0x1Fu) == 0x13u),
		   "BARRIER2 AUTO derives L1D|TEX|DESC (0x13) and NOT ICACHE (0x08)");

	/* CMD_BARRIER2 AUTO_CACHE_OPS: dst_access=SHADER_SAMPLED_READ -> INVAL_TEX only */
	memset(a, 0, sizeof(a));
	a[0] = (uint32_t)GHCI_STAGE2_ROP;
	a[2] = (uint32_t)GHCI_STAGE2_FS;
	a[4] = (uint32_t)GHCI_ACCESS2_COLOR_ATTACHMENT_WRITE;
	a[6] = (uint32_t)GHCI_ACCESS2_SHADER_SAMPLED_READ;
	a[8] = GHCI_BARRIER2_FLAG_AUTO_CACHE_OPS;
	mark = host_uop_count;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BARRIER2, 10u, 0u), a, 9u);
	idx = host_uop_find(GHCI_OP_INVALIDATE, mark);
	host_check(host_fault_count == 0u && idx < host_uop_count &&
		   (((host_uops[idx] >> 8) & 0x1Fu) == 0x02u), "BARRIER2 AUTO SHADER_SAMPLED_READ -> INVAL_TEX");

	/* CMD_BARRIER2 reserved bits -> INVALID_OP */
	memset(a, 0, sizeof(a));
	a[0] = (1u << 9); /* reserved stage bit 9 */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BARRIER2, 10u, 0u), a, 9u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "BARRIER2 reserved stage bit9 INVALID_OP");
	memset(a, 0, sizeof(a));
	a[4] = (1u << 21); /* reserved access bit 21 */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BARRIER2, 10u, 0u), a, 9u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "BARRIER2 reserved access bit21 INVALID_OP");
	memset(a, 0, sizeof(a));
	a[8] = (1u << 9); /* reserved cache_flags bit 9 */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BARRIER2, 10u, 0u), a, 9u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "BARRIER2 reserved cache_flags bit9 INVALID_OP");

	/* CAP_SYNC2 == 0 -> KICK_ABSENT */
	host_cap_set(GHCI_CAP_W_EXT_CAP_FEATURE2, 0u);
	memset(a, 0, sizeof(a));
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BARRIER2, 10u, 0u), a, 9u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 2u, "BARRIER2 without CAP_SYNC2 -> KICK_ABSENT");

	/* GHCI_MINOR == 0 precedence: 0x2F, 0x38, 0x31 flags[7] all -> INVALID_OP */
	host_set_v11_caps(0);
	memset(a, 0, sizeof(a));
	a[3] = 1u; a[4] = 1u; a[5] = 1u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_DISPATCH_BASE, 7u, 0u), a, 6u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "DISPATCH_BASE on GHCI_MINOR==0 -> INVALID_OP");
	memset(a, 0, sizeof(a));
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BARRIER2, 10u, 0u), a, 9u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "BARRIER2 on GHCI_MINOR==0 -> INVALID_OP");
	a[0] = 0u; a[1] = 0u; a[2] = GHCI_BARRIER_FLAG_INVAL_L2;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BARRIER, 4u, 0u), a, 3u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "BARRIER flags[7] on GHCI_MINOR==0 -> INVALID_OP");

	(void)test_case("v003.dispatch_barrier2", before);
}

/*
 * 4. Multi-Viewport/Scissor (0x24/0x25), Extended Dynamic States (0x26), Inline UBO (0x2D), PSO rules (0x20)
 */
static void
test_v003_dynamic_states_and_pso(void)
{
	uint32_t vp[18], sc[12], ds[5], a[4];
	uint32_t i;
	int before = host_failures;

	v003_start_flat_simple();
	v003_bind_valid_gfx_pso(0u, 0x00240000u);
	host_check(host_fault_count == 0u, "valid gfx PSO bind OK");

	/* Variable-length CMD_SET_VIEWPORT: first=2, count=3 (count_m1=2) -> 1+18=19 dwords */
	for (i = 0u; i < 3u; i++) {
		vp[6u * i + 0u] = 0x00000000u; /* x = 0.0 */
		vp[6u * i + 1u] = 0x00000000u; /* y = 0.0 */
		vp[6u * i + 2u] = 0x42000000u + (i << 23); /* w = 32.0, 64.0, 128.0 */
		vp[6u * i + 3u] = 0x42000000u; /* h = 32.0 */
		vp[6u * i + 4u] = 0x00000000u; /* min_z = 0.0 */
		vp[6u * i + 5u] = 0x3F800000u; /* max_z = 1.0 */
	}
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_VIEWPORT, 19u, 2u | (2u << 4)), vp, 18u);
	host_check(host_fault_count == 0u && host_viewports[2][0] == 0x41800000u &&
		   host_viewports[4][0] == 0x42800000u && host_viewports[4][5] == 0x00000000u,
		   "SET_VIEWPORT multi-slot 2..4 OK");

	/* SET_COUNT with first=0, count=2 -> S_VP_SC_CNT low byte = 2; SET_COUNT with first!=0 -> INVALID_OP */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_VIEWPORT, 13u, 0u | (1u << 4) | GHCI_VP_FLAG_SET_COUNT), vp, 12u);
	host_check(host_fault_count == 0u && (host_state[GHCI_S_VP_SC_CNT] & 0xFFu) == 2u,
		   "SET_VIEWPORT SET_COUNT updates active_vp_cnt");
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_VIEWPORT, 7u, 1u | GHCI_VP_FLAG_SET_COUNT), vp, 6u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "SET_VIEWPORT SET_COUNT first!=0 INVALID_OP");
	/* Length mismatch -> BAD_REG (kind 3) */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_VIEWPORT, 7u, 0u | (1u << 4)), vp, 6u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 3u, "SET_VIEWPORT length mismatch BAD_REG");

	/* Variable-length CMD_SET_SCISSOR: first=0, count=3, SET_COUNT -> 1+12=13 dwords */
	for (i = 0u; i < 3u; i++) {
		sc[4u * i + 0u] = i * 10u;
		sc[4u * i + 1u] = i * 20u;
		sc[4u * i + 2u] = 100u;
		sc[4u * i + 3u] = 50u;
	}
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_SCISSOR, 13u, 0u | (2u << 4) | GHCI_VP_FLAG_SET_COUNT), sc, 12u);
	host_check(host_fault_count == 0u && ((host_state[GHCI_S_VP_SC_CNT] >> 8) & 0xFFu) == 3u &&
		   host_scissors[2][0] == ((40u << 16) | 20u), "SET_SCISSOR multi-slot + SET_COUNT OK");

	/* 0x04 LINE_WIDTH clamping: NaN -> 1.0f, 0.5f -> 1.0f, 20.0f -> 15.9375f */
	ds[0] = GHCI_DYNAMIC_STATE_LINE_WIDTH; ds[1] = 0x7FC00000u; ds[2] = ds[3] = ds[4] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0u), ds, 5u);
	host_check(host_fault_count == 0u && host_state[GHCI_S_LINE_WIDTH] == 0x3F800000u, "LINE_WIDTH NaN -> 1.0f");
	ds[1] = 0x41A00000u; /* 20.0f */
	host_raw(0u, v003_hdr(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0u), ds, 5u);
	host_check(host_state[GHCI_S_LINE_WIDTH] == 0x417F0000u, "LINE_WIDTH 20.0f -> 15.9375f");

	/* 0x05 DEPTH_BOUNDS: enable=1 sets GHCI_S_DEPTH[9], MIN/MAX; gfx PSO bind resets bit 9 to 0 */
	ds[0] = GHCI_DYNAMIC_STATE_DEPTH_BOUNDS;
	ds[1] = 0x3E800000u; /* 0.25f */
	ds[2] = 0x3F400000u; /* 0.75f */
	ds[3] = 0x103u; /* update bounds + enable=1 */
	ds[4] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0u), ds, 5u);
	host_check(host_fault_count == 0u &&
		   host_state[GHCI_S_DEPTH_BOUNDS_MIN] == 0x3E800000u &&
		   host_state[GHCI_S_DEPTH_BOUNDS_MAX] == 0x3F400000u &&
		   ((host_state[GHCI_S_DEPTH] >> 9) & 1u) == 1u, "DEPTH_BOUNDS sets MIN/MAX & S_DEPTH[9]");
	v003_bind_valid_gfx_pso(0u, 0x00240000u);
	host_check(((host_state[GHCI_S_DEPTH] >> 9) & 1u) == 0u, "gfx PSO bind resets depth_bounds_en to 0");

	/* 0x11 RASTER_EXT, 0x12 PRIMITIVE_EXT, 0x13 DEPTH_EXT, 0x14 STENCIL_EXT */
	ds[0] = GHCI_DYNAMIC_STATE_RASTER_EXT; ds[1] = 0xFu; ds[2] = 2u | (1u << 2) | (1u << 5); ds[3] = ds[4] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0u), ds, 5u);
	host_check(host_fault_count == 0u && (host_state[GHCI_S_CULL] & 7u) == 2u &&
		   (host_state[GHCI_S_RAST_MODE] & 1u) == 1u, "RASTER_EXT updates cull/front/bias");

	ds[0] = GHCI_DYNAMIC_STATE_PRIMITIVE_EXT; ds[1] = 3u; ds[2] = 5u | (1u << 3); ds[3] = ds[4] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0u), ds, 5u);
	host_check(host_fault_count == 0u && host_state[GHCI_S_TOPOLOGY] == 5u &&
		   host_state[GHCI_S_PRIM_RESTART] == 1u, "PRIMITIVE_EXT sets TRIANGLE_FAN + restart");
	ds[2] = 7u; /* PATCH_LIST without CAP_TESSELLATION -> KICK_ABSENT */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0u), ds, 5u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 2u, "PRIMITIVE_EXT PATCH_LIST KICK_ABSENT");

	ds[0] = GHCI_DYNAMIC_STATE_DEPTH_EXT; ds[1] = 7u; ds[2] = 1u | 2u | (3u << 2); ds[3] = ds[4] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0u), ds, 5u);
	host_check(host_fault_count == 0u && (host_state[GHCI_S_DEPTH] & 0x1Fu) == 0x0Fu, "DEPTH_EXT updates S_DEPTH");

	ds[0] = GHCI_DYNAMIC_STATE_STENCIL_EXT;
	ds[1] = 7u;
	ds[2] = (1u << 5) | (0x123u << 6) | (2u << 15) | (0x145u << 18) | (4u << 27);
	ds[3] = ds[4] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0u), ds, 5u);
	host_check(host_fault_count == 0u &&
		   ((host_state[GHCI_S_DEPTH] >> 8) & 1u) == 1u &&
		   host_state[GHCI_S_STENCIL_OPS] == (0x123u | (0x145u << 16)), "STENCIL_EXT front/back ops OK");

	/* 0x15 VERTEX_STRIDE, 0x16 VIEWPORT_SCISSOR_CNT, 0x17 YCBCR_TABLE */
	ds[0] = GHCI_DYNAMIC_STATE_VIEWPORT_SCISSOR_CNT; ds[1] = 3u; ds[2] = 4u | (5u << 8); ds[3] = ds[4] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0u), ds, 5u);
	host_check(host_fault_count == 0u && host_state[GHCI_S_VP_SC_CNT] == (4u | (5u << 8)), "VP_SC_CNT OK");

	ds[0] = GHCI_DYNAMIC_STATE_YCBCR_TABLE; ds[1] = 0x00250000u; ds[2] = 0u; ds[3] = ds[4] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0u), ds, 5u);
	host_check(host_fault_count == 0u && host_state[GHCI_S_YCBCR_TBL_LO] == 0x00250000u, "YCBCR_TABLE OK");
	ds[1] = 0x00250020u; /* not 64B aligned */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0u), ds, 5u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "YCBCR_TABLE unaligned INVALID_OP");

	/* 0x15 VERTEX_STRIDE overrides GHCI_STRIDE_FROM_PSO */
	{
		uint32_t vb[5] = { (1u << 16) | 0u, 0x00251000u, 0u, 256u, 0xFFFFFFFFu };
		GhciPipelineState vpso;
		uint32_t vpa = 0x00242000u;
		uint32_t vba[2] = { vpa, 0u };
		v003_make_gfx_pso(vpa);
		memcpy(&vpso, &host_mem[vpa], sizeof(vpso));
		vpso.vertex_strides = 16u;
		vpso.attributes[0] = GHCI_FMT_R32G32B32A32_SFLOAT; /* binding 0, offset 0 */
		memcpy(&host_mem[vpa], &vpso, sizeof(vpso));
		host_raw(0u, v003_hdr(GHCI_CMD_BIND_PIPELINE, 3u, 0u), vba, 2u);
		host_raw(0u, v003_hdr(GHCI_CMD_BIND_VERTEX_BUFFERS, 6u, 0u), vb, 5u);
		host_check((host_state[GHCI_S_ATTR + 1u] & 0xFFFu) == 16u, "VB FROM_PSO starts at PSO stride 16");
		ds[0] = GHCI_DYNAMIC_STATE_VERTEX_STRIDE; ds[1] = 0u; ds[2] = 48u; ds[3] = ds[4] = 0u;
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0u), ds, 5u);
		host_check(host_fault_count == 0u && (host_state[GHCI_S_ATTR + 1u] & 0xFFFu) == 48u &&
			   (host_state[GHCI_S_VERTEX_STRIDE_DYN] & 0xFFFFu) == 48u,
			   "VERTEX_STRIDE dynamic state updates S_VERTEX_STRIDE_DYN & ATTR stride to 48");
	}

	/* DEPTH_BOUNDS cap=0 allows enable=0, rejects enable=1 w/ KICK_ABSENT */
	host_cap_set(GHCI_CAP_W_EXT_CAP_FEATURE2, 0u);
	ds[0] = GHCI_DYNAMIC_STATE_DEPTH_BOUNDS; ds[1] = 0u; ds[2] = 0x3F800000u; ds[3] = 0x003u; ds[4] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0u), ds, 5u);
	host_check(host_fault_count == 0u, "DEPTH_BOUNDS enable=0 allowed when CAP_DEPTH_BOUNDS==0");
	ds[3] = 0x102u; /* enable=1 */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0u), ds, 5u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 2u, "DEPTH_BOUNDS enable=1 KICK_ABSENT when cap==0");
	host_set_v11_caps(1);

	/* CMD_LOAD_CONST flags[0]=1 INLINE_UNIFORM_BLOCK (64 dwords via secondary command buffer) */
	{
		uint32_t sec_va = 0x00260000u;
		uint32_t sec[67];
		sec[0] = v003_hdr(GHCI_CMD_LOAD_CONST, 67u, GHCI_LOAD_CONST_FLAG_INLINE_UBO);
		sec[1] = 64u; /* offset */
		sec[2] = 64u; /* count = 64 dwords (256B) */
		for (i = 0u; i < 64u; i++)
			sec[3u + i] = 0xA0000000u + i;
		memcpy(&host_mem[sec_va], sec, sizeof(sec));
		a[0] = sec_va; a[1] = 0u; a[2] = 67u;
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_EXECUTE_COMMANDS, 4u, 0u), a, 3u);
		host_check(host_fault_count == 0u && host_lc_bank[64] == 0xA0000000u &&
			   host_lc_bank[127] == 0xA000003Fu, "LOAD_CONST 64-dw INLINE_UBO OK");
	}

	/* PSO rules: force_early_tests + S_EARLY_Z_CTRL, conflict w/ depth_export, depth_stencil[31], WG limit, fs_code_va==0 */
	{
		GhciPipelineState pso;
		uint32_t pa = 0x00241000u;
		uint32_t ba[2] = { pa, 0u };
		v003_make_gfx_pso(pa);
		memcpy(&pso, &host_mem[pa], sizeof(pso));
		pso.flags = 5u; /* TRIANGLE_FAN */
		pso.compute_lds_and_flags = (1u << 19) | (1u << 20); /* fs_side_effects + fs_force_early_tests */
		memcpy(&host_mem[pa], &pso, sizeof(pso));
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_BIND_PIPELINE, 3u, 0u), ba, 2u);
		host_check(host_fault_count == 0u && host_state[GHCI_S_EARLY_Z_CTRL] == 1u,
			   "PSO TRIANGLE_FAN + fs_force_early_tests OK");

		/* force_early_tests + fs_depth_export conflict -> INVALID_OP */
		pso.compute_lds_and_flags |= (1u << 17);
		memcpy(&host_mem[pa], &pso, sizeof(pso));
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_BIND_PIPELINE, 3u, 0u), ba, 2u);
		host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "PSO early_z + depth_export INVALID_OP");

		/* depth_stencil_state[31] reserved -> INVALID_OP */
		v003_make_gfx_pso(pa);
		memcpy(&pso, &host_mem[pa], sizeof(pso));
		pso.depth_stencil_state = (1u << 31);
		memcpy(&host_mem[pa], &pso, sizeof(pso));
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_BIND_PIPELINE, 3u, 0u), ba, 2u);
		host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "PSO depth_stencil[31] INVALID_OP");

		/* fs_code_va==0 without rasterizer_discard -> INVALID_OP; with discard=1 OK, then clearing discard via 0x11 faults DRAW */
		v003_make_gfx_pso(pa);
		memcpy(&pso, &host_mem[pa], sizeof(pso));
		pso.fs_code_va = 0ull;
		memcpy(&host_mem[pa], &pso, sizeof(pso));
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_BIND_PIPELINE, 3u, 0u), ba, 2u);
		host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "PSO fs==0 & discard==0 INVALID_OP");

		pso.raster_state |= (1u << 14); /* rasterizer_discard = 1 */
		memcpy(&host_mem[pa], &pso, sizeof(pso));
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_BIND_PIPELINE, 3u, 0u), ba, 2u);
		host_check(host_fault_count == 0u, "PSO fs==0 & discard==1 OK");
		{
			GhciRenderPassDesc rpd;
			uint32_t rp_va = 0x00270000u, col_va = 0x00280000u;
			uint32_t bpa[9] = { rp_va, 0u, 0u, (4u << 16) | 4u, 0u, 0u, 0u, 0u, 0u };
			uint32_t dr[4] = { 3u, 1u, 0u, 0u };
			memset(&rpd, 0, sizeof(rpd));
			rpd.colors[0].image_va = col_va; rpd.colors[0].row_pitch_bytes = 64u;
			rpd.colors[0].format = GHCI_FMT_R8G8B8A8_UNORM;
			rpd.width = 4u; rpd.height = 4u; rpd.layers = 1u; rpd.samples = 1u;
			memcpy(&host_mem[rp_va], &rpd, sizeof(rpd));
			host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
			ds[0] = GHCI_DYNAMIC_STATE_RASTER_EXT; ds[1] = 4u; ds[2] = 0u; ds[3] = ds[4] = 0u; /* clear discard */
			host_raw(0u, v003_hdr(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0u), ds, 5u);
			host_fault_clear();
			host_raw(0u, v003_hdr(GHCI_CMD_DRAW, 5u, 0u), dr, 4u);
			host_check(host_fault_count == 1u && host_last_fault_kind == 1u,
				   "DRAW after clearing rasterizer_discard with fs_code_va==0 -> INVALID_OP");
			host_raw(0u, v003_hdr(GHCI_CMD_END_RENDER_PASS, 1u, 0u), NULL, 0u);
		}

		/* GHCI_MINOR == 0 rejects GHCI 1.1 dynamic states 0x05/0x11..0x17 and SET_VIEWPORT flags */
		host_set_v11_caps(0);
		ds[0] = GHCI_DYNAMIC_STATE_RASTER_EXT; ds[1] = 1u; ds[2] = 0u; ds[3] = ds[4] = 0u;
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_SET_DYNAMIC_STATE, 6u, 0u), ds, 5u);
		host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "RASTER_EXT on GHCI_MINOR==0 -> INVALID_OP");
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_SET_VIEWPORT, 7u, GHCI_VP_FLAG_SET_COUNT), vp, 6u);
		host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "SET_VIEWPORT flags on GHCI_MINOR==0 -> INVALID_OP");
		host_set_v11_caps(1);

		/* Compute WG size vs RESIDENT_WARPS/NUM_SU (4 warps/SU -> max 128 invocations) */
		host_set_su_caps((63u << 16) | 4u);
		memset(&pso, 0, sizeof(pso));
		pso.cs_code_va = 0x00221000ull;
		pso.shader_resource_limits = (16u << 16);
		pso.compute_local_size = (256u << 0) | (1u << 10) | (1u << 20); /* 256 > 128! */
		memcpy(&host_mem[pa], &pso, sizeof(pso));
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_BIND_PIPELINE, 3u, 0u), ba, 2u);
		host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "compute WG > RESIDENT_WARPS/NUM_SU INVALID_OP");
	}

	(void)test_case("v003.dyn_states_pso", before);
}

/*
 * 5. RenderPass2, Dynamic Rendering, Layered, Multiview, HW+SW DS Resolve, Scoping & BIND_SESSION Fault Isolation
 */
static void
test_v003_render_pass2_and_scoping(void)
{
	GhciRenderPassDescExt rp;
	uint32_t rp_va = 0x00270000u;
	uint32_t col_va = 0x00280000u; /* 3 layers x 4 KiB */
	uint32_t ds_va = 0x00290000u;  /* 4x MSAA D24S8 / 2x MSAA D32S8 */
	uint32_t dsr_va = 0x002A0000u;
	uint32_t qpool_va = 0x002B0000u;
	uint32_t bpa[9], dr[4], qa[4];
	uint32_t mark, kicks_before;
	int before = host_failures;

	v003_start_flat_simple();
	v003_bind_valid_gfx_pso(0u, 0x00240000u);

	/* Scoping: CMD_DRAW outside RP -> INVALID_OP; CMD_END_RENDER_PASS outside RP -> benign no-op */
	dr[0] = 3u; dr[1] = 1u; dr[2] = 0u; dr[3] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_DRAW, 5u, 0u), dr, 4u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "DRAW outside RP -> INVALID_OP");
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_END_RENDER_PASS, 1u, 0u), NULL, 0u);
	host_check(host_fault_count == 0u, "END_RENDER_PASS outside RP -> benign no-op");

	/* Multiview (view_mask = 0x5: layers 0 and 2, skipping layer 1) + Dynamic Rendering + StoreOp=None + Occ Query */
	memset(&rp, 0, sizeof(rp));
	rp.base.colors[0].image_va = col_va;
	rp.base.colors[0].row_pitch_bytes = 64u;
	rp.base.colors[0].format = GHCI_FMT_R8G8B8A8_UNORM;
	rp.base.colors[0].ops = 1u | (2u << 2); /* LoadOp=Clear, StoreOp=None(2) */
	rp.base.width = 4u;
	rp.base.height = 4u;
	rp.base.layers = 3u;
	rp.base.samples = 1u;
	rp.base.reserved0 = GHCI_RP_FLAG_HAS_EXT | GHCI_RP_FLAG_DYNAMIC_RENDERING;
	rp.color_layer_stride_bytes[0] = 4096u;
	rp.view_mask = 0x5u; /* views 0 and 2 */
	memcpy(&host_mem[rp_va], &rp, sizeof(rp));
	memset(&host_mem[col_va], 0xAA, 3u * 4096u);

	bpa[0] = rp_va; bpa[1] = 0u;
	bpa[2] = 0u; bpa[3] = (4u << 16) | 4u;
	bpa[4] = 0xFF00FF00u; /* clear RGBA8 */
	bpa[5] = 0x3F800000u; bpa[6] = 0u; bpa[7] = 0u; bpa[8] = 0u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
	host_check(host_fault_count == 0u, "BEGIN_RENDER_PASS multiview+dynamic+StoreOp=None OK");
	host_check(host_peek(col_va) == 0xFF00FF00u &&
		   host_peek(col_va + 4096u) == 0xAAAAAAAAu &&
		   host_peek(col_va + 8192u) == 0xFF00FF00u,
		   "multiview clears ONLY active views 0 and 2 (layer 1 untouched)");
	host_check(host_rt_layer_stride[0] == 4096u, "RT0 layer stride emitted");

	/* Scoping inside RP: DISPATCH and nested BEGIN_RENDER_PASS -> INVALID_OP */
	{
		uint32_t d[3] = { 1u, 1u, 1u };
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_DISPATCH, 4u, 0u), d, 3u);
		host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "DISPATCH inside RP -> INVALID_OP");
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
		host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "nested BEGIN_RENDER_PASS -> INVALID_OP");
	}

	/* Multiview occlusion query (4 dwords): replays draw twice and writes slots 2 and 3 */
	host_set_query_val(11u);
	qa[0] = qpool_va; qa[1] = 0u; qa[2] = 2u;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_QUERY, 4u, 0u), qa, 3u);
	mark = host_uop_count;
	host_raw(0u, v003_hdr(GHCI_CMD_DRAW, 5u, 0u), dr, 4u);
	host_check(host_fault_count == 0u && host_uop_find(GHCI_OP_DRAW, mark) < host_uop_count, "multiview DRAW OK");
	host_raw(0u, v003_hdr(GHCI_CMD_END_QUERY, 4u, 0u), qa, 3u);
	host_check(host_fault_count == 0u &&
		   host_peek(qpool_va + 2u * 8u) == 11u &&
		   host_peek(qpool_va + 3u * 8u) == 11u, "multiview occlusion query writes consecutive slots 2 & 3");
	host_raw(0u, v003_hdr(GHCI_CMD_END_RENDER_PASS, 1u, 0u), NULL, 0u);
	host_check(host_fault_count == 0u, "END_RENDER_PASS multiview OK");

	/* Strict render_area & row_pitch_bytes validation */
	rp.base.colors[0].row_pitch_bytes = 12u; /* < P_min=16 and not mult of 8 */
	memcpy(&host_mem[rp_va], &rp, sizeof(rp));
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "BEGIN_RP bad row_pitch INVALID_OP");
	rp.base.colors[0].row_pitch_bytes = 64u;
	memcpy(&host_mem[rp_va], &rp, sizeof(rp));
	bpa[3] = 0u; /* zero render_area extent */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "BEGIN_RP zero render_area INVALID_OP");
	bpa[3] = (4u << 16) | 4u;

	/* HW Depth/Stencil Resolve: 4x MSAA D24S8 both aspects (dm=MIN, sm=MAX) */
	memset(&rp, 0, sizeof(rp));
	rp.base.depth_stencil.depth_stencil_va = ds_va;
	rp.base.depth_stencil.row_pitch_bytes = 64u; /* >= roundup(2,2)*4*4 = 32, mult of 32 */
	rp.base.depth_stencil.format = GHCI_FMT_D24_UNORM_S8_UINT;
	rp.base.width = 2u; rp.base.height = 1u; rp.base.layers = 1u; rp.base.samples = 4u;
	rp.base.reserved0 = GHCI_RP_FLAG_HAS_EXT;
	rp.depth_stencil_resolve.resolve_va = dsr_va;
	rp.depth_stencil_resolve.row_pitch_bytes = 64u;
	rp.depth_stencil_resolve.format = GHCI_FMT_D24_UNORM_S8_UINT;
	rp.depth_stencil_resolve.resolve_modes = GHCI_DS_RESOLVE_MIN | (GHCI_DS_RESOLVE_MAX << 4);
	memcpy(&host_mem[rp_va], &rp, sizeof(rp));
	/* Pixel 0: 4 samples with depths {0x30, 0x10, 0x40, 0x20} and stencils {0x05, 0x0A, 0x22, 0x11} */
	host_poke(ds_va + 0u,  (0x05u << 24) | 0x000030u);
	host_poke(ds_va + 4u,  (0x0Au << 24) | 0x000010u);
	host_poke(ds_va + 8u,  (0x22u << 24) | 0x000040u);
	host_poke(ds_va + 12u, (0x11u << 24) | 0x000020u);
	host_poke(dsr_va, 0x99FFFFFFu);
	bpa[2] = 0u; bpa[3] = (1u << 16) | 1u;
	kicks_before = host_ds_resolve_kicks;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
	host_raw(0u, v003_hdr(GHCI_CMD_END_RENDER_PASS, 1u, 0u), NULL, 0u);
	host_check(host_fault_count == 0u && host_ds_resolve_kicks == kicks_before + 1u &&
		   host_peek(dsr_va) == ((0x22u << 24) | 0x000010u),
		   "HW DS_RESOLVE D24S8 MIN depth + MAX stencil OK");

	/* SW Partial DS Resolve: D24S8 dm=MIN, sm=NONE -> MUST preserve pre-existing stencil 0x77! */
	rp.depth_stencil_resolve.resolve_modes = GHCI_DS_RESOLVE_MIN | (GHCI_DS_RESOLVE_NONE << 4);
	memcpy(&host_mem[rp_va], &rp, sizeof(rp));
	host_poke(dsr_va, (0x77u << 24) | 0xABCDEFu);
	kicks_before = host_ds_resolve_kicks;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
	host_raw(0u, v003_hdr(GHCI_CMD_END_RENDER_PASS, 1u, 0u), NULL, 0u);
	host_check(host_fault_count == 0u && host_ds_resolve_kicks == kicks_before &&
		   host_peek(dsr_va) == ((0x77u << 24) | 0x000010u),
		   "SW partial DS_RESOLVE preserves unresolved stencil byte (0x77)");

	/* SW Partial DS Resolve on D32_SFLOAT_S8_UINT (2x MSAA, dm=NONE, sm=MAX) preserves float32 depth */
	memset(&rp, 0, sizeof(rp));
	rp.base.depth_stencil.depth_stencil_va = ds_va;
	rp.base.depth_stencil.row_pitch_bytes = 64u;
	rp.base.depth_stencil.format = GHCI_FMT_D32_SFLOAT_S8_UINT;
	rp.base.width = 2u; rp.base.height = 1u; rp.base.layers = 1u; rp.base.samples = 2u;
	rp.base.reserved0 = GHCI_RP_FLAG_HAS_EXT;
	rp.depth_stencil_resolve.resolve_va = dsr_va;
	rp.depth_stencil_resolve.row_pitch_bytes = 64u;
	rp.depth_stencil_resolve.format = GHCI_FMT_D32_SFLOAT_S8_UINT;
	rp.depth_stencil_resolve.resolve_modes = GHCI_DS_RESOLVE_NONE | (GHCI_DS_RESOLVE_MAX << 4);
	memcpy(&host_mem[rp_va], &rp, sizeof(rp));
	host_poke(ds_va + 0u,  0x3F000000u); host_poke(ds_va + 4u,  0x00000012u);
	host_poke(ds_va + 8u,  0x3F400000u); host_poke(ds_va + 12u, 0x00000099u);
	host_poke(dsr_va + 0u, 0x3E800000u); host_poke(dsr_va + 4u, 0x00000001u);
	kicks_before = host_ds_resolve_kicks;
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
	host_raw(0u, v003_hdr(GHCI_CMD_END_RENDER_PASS, 1u, 0u), NULL, 0u);
	host_check(host_fault_count == 0u && host_ds_resolve_kicks == kicks_before &&
		   host_peek(dsr_va + 0u) == 0x3E800000u && (host_peek(dsr_va + 4u) & 0xFFu) == 0x99u,
		   "SW partial DS_RESOLVE D32S8 preserves float32 depth & takes MAX stencil 0x99");

	/* Reject DS_RESOLVE AVERAGE (2) -> INVALID_OP */
	rp.depth_stencil_resolve.resolve_modes = GHCI_DS_RESOLVE_AVERAGE_INVALID;
	memcpy(&host_mem[rp_va], &rp, sizeof(rp));
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "DS_RESOLVE AVERAGE -> INVALID_OP");

	/* CMD_BIND_SESSION with open RP in client session + single fault record per session */
	{
		uint32_t ring_pa = 0x002C0000u;
		uint32_t fsetup[6] = { ring_pa, 0u, 16u, 0u, 0u, 0u };
		uint32_t pt_k = 0x00500000u, pt_1 = 0x00501000u, pt_2 = 0x00502000u;
		uint32_t pt_p = 0x00510000u, cmp = 0x00200000u;
		GhciFaultRecord frec;

		host_reset();
		host_walker_enable(1);
		fw_heap_init(); fw_object_init(); fw_prot_init(); fw_mmu_init(); fw_pmem_boot_init();
		v003_raw_mmu_enable(pt_k, 4096u);
		host_raw(0u, v003_hdr(GHCI_CMD_FAULT_LOG_SETUP, 7u, 1u), fsetup, 6u);
		host_check(host_fault_count == 0u && host_fault_log_en == 1u, "FAULT_LOG_SETUP enable OK");

		v003_raw_session_open(1u, 0u, pt_1, 4096u);
		v003_raw_session_open(2u, 0u, pt_2, 4096u);
		v003_raw_vm_map(1u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE,
				rp_va, rp_va, 4096ull, pt_p, 0x4000u, cmp);
		v003_raw_vm_map(1u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE,
				col_va, col_va, 4096ull, pt_p + 0x4000u, 0x4000u, cmp);
		memset(&rp, 0, sizeof(rp));
		rp.base.colors[0].image_va = col_va;
		rp.base.colors[0].row_pitch_bytes = 64u;
		rp.base.colors[0].format = GHCI_FMT_R8G8B8A8_UNORM;
		rp.base.width = 4u; rp.base.height = 4u; rp.base.layers = 1u; rp.base.samples = 1u;
		memcpy(&host_mem[rp_va], &rp.base, sizeof(rp.base));

		/* Open RP in sid=1, then switch to sid=2 without closing RP */
		v003_raw_bind_session(1u);
		bpa[0] = rp_va; bpa[1] = 0u; bpa[2] = 0u; bpa[3] = (4u << 16) | 4u;
		bpa[4] = bpa[5] = bpa[6] = bpa[7] = bpa[8] = 0u;
		host_fault_clear();
		host_raw(1u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
		host_check(host_fault_count == 0u, "sid=1 BEGIN_RENDER_PASS OK");

		v003_raw_bind_session(2u);
		host_check(host_fault_count == 1u && host_last_fault_tag != 0u &&
			   host_last_fault_kind == 1u && host_last_fault_syndrome == 0x0002u,
			   "BIND_SESSION w/ open RP faults outgoing client session (syndrome 0x0002, NOT sid 0)");
		memcpy(&frec, &host_mem[ring_pa], sizeof(frec));
		host_check(frec.seq == 1ull && frec.session_id == 1u &&
			   (frec.fault_info_word & 0xFu) == 1u &&
			   ((frec.fault_info_word >> 20) & 0xFFFu) == 0x002u,
			   "fault log ring records outgoing sid=1 with syndrome 0x002");
		host_check(ghci_bound_session() == 2u, "BIND_SESSION(2) completed after faulting sid=1");

		/* Single fault record per client session: second fault for sid=1 must NOT append record 2 */
		(void)ghci_fault_log_write(1u, 0x1234ull, 9u);
		memcpy(&frec, &host_mem[ring_pa + sizeof(GhciFaultRecord)], sizeof(frec));
		host_check(frec.seq == 0ull, "at most one fault record per client session");
		/* Closing and re-opening sid=1 allows a new fault record */
		v003_raw_session_close(1u);
		v003_raw_session_open(1u, 0u, pt_1, 4096u);
		(void)ghci_fault_log_write(1u, 0x5678ull, 9u);
		memcpy(&frec, &host_mem[ring_pa + sizeof(GhciFaultRecord)], sizeof(frec));
		host_check(frec.seq == 2ull && frec.session_id == 1u, "re-opened session can log fault again");

		/* Session 0 open RP + CMD_BIND_SESSION -> fatal Session 0 fault (tag==0, syndrome 0x0002) */
		v003_raw_vm_map(0u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE,
				rp_va, rp_va, 4096ull, pt_p + 0x8000u, 0x4000u, cmp);
		v003_raw_vm_map(0u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE,
				col_va, col_va, 4096ull, pt_p + 0xC000u, 0x4000u, cmp);
		v003_raw_bind_session(0u);
		host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);
		v003_raw_bind_session(0u);
		host_check(host_fault_count == 1u && host_last_fault_tag == 0u &&
			   host_last_fault_kind == 1u && host_last_fault_syndrome == 0x0002u,
			   "Session 0 open RP + BIND_SESSION -> fatal Session 0 fault (syndrome 0x0002)");
	}

	(void)test_case("v003.rp2_scoping", before);
}

/*
 * 6. CMD_COPY_IMAGE (dw10[13:10], ASTC non-4x4), COPY_BUF_IMG alignment/tiled, DRAW_INDIRECT_COUNT, Query nesting
 */
static void
test_v003_copy_astc_indirect_query(void)
{
	uint32_t src_va = 0x002D0000u;
	uint32_t dst_va = 0x002E0000u;
	uint32_t ci[10], cbi[9], di[7], qa[4];
	uint32_t mark;
	int before = host_failures;

	v003_start_flat_simple();
	v003_bind_valid_gfx_pso(0u, 0x00240000u);

	/* CMD_COPY_IMAGE dw10[11:10] aspect=1 (depth only) on D24S8 preserves dst stencil */
	host_poke(src_va, (0x11u << 24) | 0x001234u);
	host_poke(dst_va, (0xAAu << 24) | 0xFFFFFFu);
	ci[0] = src_va; ci[1] = 0u; ci[2] = dst_va; ci[3] = 0u;
	ci[4] = 64u; ci[5] = 64u;
	ci[6] = 0u; ci[7] = 0u; ci[8] = (1u << 16) | 1u;
	ci[9] = GHCI_FMT_D24_UNORM_S8_UINT | (1u << 10); /* aspect=1 depth */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_COPY_IMAGE, 11u, 0u), ci, 10u);
	host_check(host_fault_count == 0u && host_peek(dst_va) == ((0xAAu << 24) | 0x001234u),
		   "COPY_IMAGE D24S8 aspect=1 preserves dst stencil");

	/* CMD_COPY_IMAGE dw10[11:10] aspect=2 (stencil only) on D32_SFLOAT_S8_UINT preserves dst depth */
	host_poke(src_va, 0x3F000000u);
	host_poke(src_va + 4u, 0x0000005Au);
	host_poke(dst_va, 0x3F800000u);
	host_poke(dst_va + 4u, 0x000000CCu);
	ci[9] = GHCI_FMT_D32_SFLOAT_S8_UINT | (2u << 10); /* aspect=2 stencil */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_COPY_IMAGE, 11u, 0u), ci, 10u);
	host_check(host_fault_count == 0u && host_peek(dst_va) == 0x3F800000u &&
		   (host_peek(dst_va + 4u) & 0xFFu) == 0x5Au,
		   "COPY_IMAGE D32S8 aspect=2 preserves dst float depth");

	/* CMD_COPY_IMAGE dw10[13:12] samples_log2=1 (2x MSAA) copies 2 samples per pixel */
	host_poke(src_va + 0u, 0x11111111u);
	host_poke(src_va + 4u, 0x22222222u);
	host_poke(dst_va + 0u, 0u);
	host_poke(dst_va + 4u, 0u);
	ci[9] = GHCI_FMT_R8G8B8A8_UNORM | (1u << 12); /* 2x */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_COPY_IMAGE, 11u, 0u), ci, 10u);
	host_check(host_fault_count == 0u && host_peek(dst_va) == 0x11111111u &&
		   host_peek(dst_va + 4u) == 0x22222222u, "COPY_IMAGE samples_log2=1 copies 2 samples");

	/* ASTC 5x4 (0xA2): block-aligned (5,4) succeeds, unaligned (3,0) faults, tiled==1 faults */
	memset(&host_mem[src_va], 0x55, 256u);
	memset(&host_mem[dst_va], 0x00, 256u);
	ci[4] = 64u; ci[5] = 64u;
	ci[6] = (4u << 16) | 5u; /* (5,4) = block (1,1) */
	ci[7] = (4u << 16) | 5u;
	ci[8] = (4u << 16) | 5u; /* 1x1 block */
	ci[9] = 0xA2u; /* ASTC_5x4_UNORM_BLK */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_COPY_IMAGE, 11u, 0u), ci, 10u);
	host_check(host_fault_count == 0u && host_peek(dst_va + 64u + 16u) == 0x55555555u,
		   "COPY_IMAGE ASTC 5x4 block (1,1) OK");
	ci[6] = 3u; /* unaligned x=3 */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_COPY_IMAGE, 11u, 0u), ci, 10u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "COPY_IMAGE ASTC unaligned INVALID_OP");
	ci[6] = 0u; ci[7] = 0u; ci[9] = 0xA2u | (1u << 8); /* tiled on _BLK */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_COPY_IMAGE, 11u, 0u), ci, 10u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "COPY_IMAGE tiled on _BLK INVALID_OP");

	/* COPY_BUFFER_TO_IMAGE: buf_va alignment (including 12B R32G32B32_SFLOAT) & tiled on 16B rejected */
	cbi[0] = src_va + 4u; cbi[1] = 0u; cbi[2] = dst_va; cbi[3] = 0u;
	cbi[4] = 48u; cbi[5] = 48u; cbi[6] = 0u; cbi[7] = (1u << 16) | 1u;
	cbi[8] = 0x64u; /* R32G32B32_SFLOAT (12B): src_va+4 not multiple of 12 */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_COPY_BUFFER_TO_IMAGE, 10u, 0u), cbi, 9u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "COPY_BUF_IMG 12B unaligned INVALID_OP");
	cbi[0] = src_va; cbi[8] = 0x6Cu | (1u << 8); /* 16B tiled==1 */
	host_fault_clear();
	host_raw(0u, v003_hdr(GHCI_CMD_COPY_BUFFER_TO_IMAGE, 10u, 0u), cbi, 9u);
	host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "COPY_BUF_IMG tiled on 16B INVALID_OP");

	/* CMD_DRAW_INDIRECT with count buffer (flags[1]=1) + stride<=1 rule + query nesting/mismatch */
	{
		GhciRenderPassDesc rp;
		uint32_t rp_va = 0x00270000u, col_va = 0x00280000u;
		uint32_t bpa[9] = { rp_va, 0u, 0u, (4u << 16) | 4u, 0u, 0u, 0u, 0u, 0u };
		uint32_t ind_va = 0x002F0000u, cnt_va = 0x002F1000u;
		uint32_t qpool = 0x002F2000u;
		uint32_t draws = 0u, idx;

		memset(&rp, 0, sizeof(rp));
		rp.colors[0].image_va = col_va; rp.colors[0].row_pitch_bytes = 64u;
		rp.colors[0].format = GHCI_FMT_R8G8B8A8_UNORM;
		rp.width = 4u; rp.height = 4u; rp.layers = 1u; rp.samples = 1u;
		memcpy(&host_mem[rp_va], &rp, sizeof(rp));
		host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0u), bpa, 9u);

		/* Indirect buffer: 2 draw records, count buffer = 2, max draw_count = 5 */
		host_poke(ind_va + 0u, 3u); host_poke(ind_va + 4u, 1u);
		host_poke(ind_va + 16u, 6u); host_poke(ind_va + 20u, 1u);
		host_poke(cnt_va, 2u);
		di[0] = ind_va; di[1] = 0u; di[2] = 0u; di[3] = 5u; di[4] = 16u;
		di[5] = cnt_va; di[6] = 0u;
		mark = host_uop_count;
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_DRAW_INDIRECT, 8u, 2u), di, 7u);
		idx = host_uop_find(GHCI_OP_DRAW, mark);
		while (idx < host_uop_count) {
			draws++;
			idx = host_uop_find(GHCI_OP_DRAW, idx + 1u);
		}
		host_check(host_fault_count == 0u && draws == 2u, "DRAW_INDIRECT_COUNT emits min(2,5)=2 draws");

		/* draw_count == 1 ignores stride=3; draw_count == 2 rejects stride=3 */
		di[3] = 1u; di[4] = 3u; di[5] = 0u;
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_DRAW_INDIRECT, 7u, 0u), di, 6u);
		host_check(host_fault_count == 0u, "DRAW_INDIRECT draw_count==1 ignores invalid stride");
		di[3] = 2u; di[4] = 3u;
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_DRAW_INDIRECT, 7u, 0u), di, 6u);
		host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "DRAW_INDIRECT draw_count==2 bad stride INVALID_OP");

		/* Query nesting & mismatch validation (4 dwords) */
		qa[0] = qpool; qa[1] = 0u; qa[2] = 0u;
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_QUERY, 4u, 0u), qa, 3u);
		host_check(host_fault_count == 0u, "BEGIN_QUERY OK");
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_BEGIN_QUERY, 4u, 0u), qa, 3u);
		host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "nested BEGIN_QUERY INVALID_OP");
		qa[2] = 1u; /* mismatched query_index */
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_END_QUERY, 4u, 0u), qa, 3u);
		host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "END_QUERY index mismatch INVALID_OP");
		qa[2] = 0u;
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_END_QUERY, 4u, 0u), qa, 3u);
		host_check(host_fault_count == 0u, "END_QUERY matching OK");
		host_fault_clear();
		host_raw(0u, v003_hdr(GHCI_CMD_END_QUERY, 4u, 0u), qa, 3u);
		host_check(host_fault_count == 1u && host_last_fault_kind == 1u, "END_QUERY without active INVALID_OP");

		host_raw(0u, v003_hdr(GHCI_CMD_END_RENDER_PASS, 1u, 0u), NULL, 0u);
	}

	(void)test_case("v003.copy_astc_indirect_query", before);
}
