/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * The CP firmware's internal interfaces (GHCI 1.0/1.1, GHCI_ONLY=1):
 * line DMA and packet reader, session registry, autonomous MMU and
 * CAP_PROTECTED_MEMORY bitmap/scrubbing, CAP_PROT bounds, direct hardware
 * µop FIFO builder, blitter helpers, format pack/unpack, and fp32 math.
 */

#ifndef FW_CP_FW_H
#define FW_CP_FW_H

#include <stddef.h>
#include <stdint.h>

/* The AMB line, set per board by fw/gpu-v003/Makefile (64 KC705). */
#ifndef FW_LINE_BYTES
#define FW_LINE_BYTES 64u
#endif

/* The firmware's version in CPFW_VERSION: [31:16] major, [15:0] minor. */
#define FW_VERSION 0x00030001u

/* The firmware's git commit hash (or 0 if unversioned). */
#ifndef FW_COMMIT_HASH
#define FW_COMMIT_HASH 0x00000000u
#endif

/* The firmware states in CPFW_STATUS[15:8]. */
#define FW_STATE_BOOT 0x01u	/* start-up */
#define FW_STATE_IDLE 0x02u	/* waiting for a packet */
#define FW_STATE_PACKET 0x03u	/* decoding a packet */
#define FW_STATE_PARKED 0x04u	/* stopped for a halt request */
#define FW_STATE_SCRUB 0x05u	/* post-reset protected VRAM scrub / init */
#define FW_STATE_TRAP 0xEEu	/* an interrupt came although none is enabled */

/* The value of MBOX3 at start-up: a .data word, restored on every boot. */
#define FW_DATA_CHECK 0x0DA7A001u

/* Lines the packet reader keeps (its buffer is this many lines). */
#define FW_READER_LINES 8u

/* Bytes rounded up to whole lines (a DMEM buffer the DMA reads or writes). */
#define FW_ROUND_LINES(bytes) (((bytes) + FW_LINE_BYTES - 1u) / FW_LINE_BYTES * FW_LINE_BYTES)

/* The sessions the firmware can hold open at once. */
#define FW_SESSIONS 32u

/* Internal status codes mapped by packet.c to GHCI fault kinds. */
#define FW_VK_SUCCESS 0
#define FW_VK_ERROR_OUT_OF_HOST_MEMORY (-1)
#define FW_VK_ERROR_OUT_OF_DEVICE_MEMORY (-2)
#define FW_VK_ERROR_INITIALIZATION_FAILED (-3)
#define FW_VK_ERROR_DEVICE_LOST (-4)
#define FW_VK_ERROR_FEATURE_NOT_PRESENT (-8)
#define FW_VK_ERROR_INCOMPATIBLE_DRIVER (-9)
#define FW_VK_ERROR_FORMAT_NOT_SUPPORTED (-11)
#define FW_VK_ERROR_FRAGMENTED_POOL (-12)
#define FW_VK_ERROR_UNKNOWN (-13)

/*
 * A cursor over a byte range of GPU memory (a ring packet or in-memory
 * secondary buffer).  Reads past the end or meeting a DMA error set the
 * sticky error and return 0.
 */
struct fw_reader {
	uint64_t addr;
	uint64_t end;
	const uint8_t *mem;
	int error;
};

/*
 * The decoding state of one structured GHCI ring command.
 */
struct fw_command {
	uint32_t number;
	uint32_t tag;
	struct fw_reader *reader;
	int32_t status;
	uint32_t aux;
	int stop;
};

/*
 * One format the GPU has (formats.inc): its VkFormat, the bytes of a texel
 * (or of a 4x4 block), its components, its type (FW_FMT_*), its flags and
 * where each component lies in the texel.
 */
struct fw_format_component {
	uint8_t position;
	uint8_t width;
};
struct fw_format {
	uint8_t format;
	uint8_t bytes;
	uint8_t components;
	uint8_t type;
	uint8_t flags;
	struct fw_format_component comp[4];
};

/* The types and flags of struct fw_format (mk/fmtmodel.py's numbers). */
#define FW_FMT_UNORM 0u
#define FW_FMT_SNORM 1u
#define FW_FMT_UINT 2u
#define FW_FMT_SINT 3u
#define FW_FMT_SFLOAT 4u
#define FW_FMT_SRGB 5u
#define FW_FMT_UFLOAT 6u
#define FW_FMT_E5 7u
#define FW_FMT_DEPTH 0x01u
#define FW_FMT_STENCIL 0x02u
#define FW_FMT_BLOCK 0x04u
#define FW_FMT_COLOR 0x08u	/* a colour attachment format */
#define FW_FMT_LINEAR 0x10u	/* linear filtering */

/* The VkFormats the firmware names. */
#define FW_VK_FORMAT_R5G6B5_UNORM_PACK16 4u
#define FW_VK_FORMAT_R8G8B8A8_UNORM 37u
#define FW_VK_FORMAT_R8G8B8A8_SRGB 43u
#define FW_VK_FORMAT_B8G8R8A8_UNORM 44u
#define FW_VK_FORMAT_B8G8R8A8_SRGB 50u
#define FW_VK_FORMAT_R32_UINT 98u
#define FW_VK_FORMAT_D16_UNORM 124u
#define FW_VK_FORMAT_X8_D24_UNORM_PACK32 125u
#define FW_VK_FORMAT_D32_SFLOAT 126u
#define FW_VK_FORMAT_S8_UINT 127u
#define FW_VK_FORMAT_D24_UNORM_S8_UINT 129u

/* VkImageAspectFlags. */
#define FW_ASPECT_COLOR 0x1u
#define FW_ASPECT_DEPTH 0x2u
#define FW_ASPECT_STENCIL 0x4u

void *memcpy(void *dst, const void *src, size_t bytes);
void *memset(void *dst, int value, size_t bytes);
int memcmp(const void *a, const void *b, size_t bytes);

/* dma.c: the line DMA and packet reader. */
int fw_dma_read(uint32_t address, void *dmem, uint32_t lines);
int fw_dma_write(uint32_t address, const void *dmem, uint32_t lines);
int fw_dma_read64(uint64_t address, void *dmem, uint32_t lines);
int fw_dma_write64(uint64_t address, const void *dmem, uint32_t lines);
#define FW_BOUNCE_BYTES 256u
int fw_copy_in(uint32_t address, void *dst, uint32_t bytes);
int fw_copy_in64(uint64_t address, void *dst, uint32_t bytes);
int fw_copy_in64_nc(uint64_t address, void *dst, uint32_t bytes);
int fw_copy_out(uint32_t address, const void *src, uint32_t bytes);
int fw_copy_out64(uint64_t address, const void *src, uint32_t bytes);
int fw_copy_out64_nc(uint64_t address, const void *src, uint32_t bytes);
void fw_reader_init(struct fw_reader *reader, uint64_t address, uint32_t bytes);
void fw_reader_init_mem(struct fw_reader *reader, const void *buf, uint32_t bytes);
uint32_t fw_reader_u32(struct fw_reader *reader);
uint64_t fw_reader_u64(struct fw_reader *reader);
void fw_reader_skip(struct fw_reader *reader, uint32_t bytes);
void fw_reader_words(struct fw_reader *reader, uint32_t *dst, uint32_t count);
#define FW_DMA_CHK 0x1u		/* checked for the packet's session slot */
#define FW_DMA_TBL 0x2u		/* writes the protection table or PMEM bitmap */
#define FW_DMA_NOCACHE 0x4u	/* bypass shared L2 cache (DMA_GO[19]) */
#define FW_DMA_PROT 0x8u	/* protected-session tagged access (DMA_GO[20]) */
uint32_t fw_dma_mode(uint32_t mode);
uint32_t fw_dma_mode_get(void);

/* prot.c: physical-range session protection (CAP_PROT). */
void fw_prot_init(void);
int fw_prot_present(void);
int fw_prot_check_read(uint32_t session_id, uint64_t addr, uint32_t bytes);
int fw_prot_check_write(uint32_t session_id, uint64_t addr, uint32_t bytes);
uint32_t fw_prot_slot(uint32_t tag);
uint32_t fw_prot_hw_tag(uint32_t tag);
void fw_prot_mark_faulted(uint32_t session_id);
int fw_prot_is_faulted(uint32_t session_id);
void fw_ghci_mark_faulted(void);
void fw_ghci_mark_faulted_session(uint32_t sid);
#ifdef FW_HOST
void fw_ghci_bind_epoch_forget(void);
void fw_ghci_reset_state(void);
#endif
uint32_t ghci_bound_session(void);
int ghci_fault_log_write(uint32_t sid, uint64_t addr, uint32_t info_word);
void ghci_fault_session_reset(uint32_t sid);
int fw_prot_open(uint32_t tag);
int fw_prot_vm_map(uint32_t session_id, uint32_t flags, uint64_t gpu_va, uint64_t phys_addr, uint64_t size_bytes);
int fw_prot_vm_unmap(uint32_t session_id, uint32_t flags, uint64_t gpu_va, uint64_t size_bytes);
void fw_prot_close(uint32_t tag);
int fw_prot_drain(void);

/* heap.c: open-session registry. */
void fw_heap_init(void);
int fw_session_open(uint32_t tag, uint64_t limit);
int fw_session_is_open(uint32_t tag);
void fw_session_close(uint32_t tag);
int fw_session_any(void);

/* mmu.c: autonomous page table, TLB, and PMEM protected-memory management. */
void fw_mmu_init(void);
void fw_pmem_boot_init(void);
void fw_wdt_hold(int hold);
int fw_mmu_walker_present(void);
int fw_mmu_pmem_enabled(void);
int fw_mmu_pmem_overlaps(uint64_t pa, uint64_t bytes);
uint32_t fw_mmu_hw_slot(uint32_t session_id);
void fw_mmu_set_pt_mem(uint64_t pt_mem_pa, uint32_t pt_mem_bytes);
uint32_t fw_mmu_used_pt_mem(void);
uint32_t fw_mmu_required_pt_mem(void);
void fw_mmu_mark_faulted(uint32_t session_id);
uint32_t fw_mmu_slot_session(uint32_t slot);
int fw_mmu_is_faulted(uint32_t session_id);
int fw_mmu_session_is_protected(uint32_t session_id);
void ghci_fault_poll(void);
int fw_mmu_map(uint32_t session_id, uint32_t flags, uint64_t gpu_va, uint64_t phys_addr, uint64_t size_bytes);
int fw_mmu_translate_ex(uint32_t session_id, uint64_t gpu_va, int is_write, uint64_t *pa_out, uint32_t *dma_flags_out);
int fw_mmu_translate_read(uint32_t session_id, uint64_t gpu_va, uint64_t *pa_out);
int fw_mmu_translate_write(uint32_t session_id, uint64_t gpu_va, uint64_t *pa_out);
int fw_mmu_unmap(uint32_t session_id, uint32_t flags, uint64_t gpu_va, uint64_t size_bytes);
int fw_mmu_unmap_ex(uint32_t session_id, uint32_t flags, uint64_t gpu_va, uint64_t size_bytes, uint64_t comp_pa, uint32_t max_freed, uint32_t *freed_total);
void fw_mmu_session_open(uint32_t session_id);
int fw_mmu_session_open_pt(uint32_t session_id, uint64_t init_pt_pa);
int fw_mmu_session_open_pt_ex(uint32_t session_id, uint64_t init_pt_pa, int is_protected);
int fw_mmu_enable_root(uint64_t init_pt_pa);
void fw_mmu_session_close(uint32_t session_id);

/*
 * One blit: the BLT words (spec/ghci-v003.md, BLT register block).
 */
struct fw_blt {
	uint32_t op;
	uint64_t dst;
	uint32_t dst_stride;
	uint64_t src;
	uint32_t src_stride;
	uint32_t dst_xy;
	uint32_t src_xy;
	uint32_t size;
	uint32_t color[4];
	uint32_t clip_min;
	uint32_t clip_max;
	uint32_t resolve;
};

/* transfer.c: blits. */
uint32_t fw_blt_pixel(uint32_t bytes);
void fw_blt_emit(const struct fw_blt *blt);
void fw_blt_fill_rect(uint64_t base, uint32_t stride, uint32_t texel_bytes, uint32_t samples, const uint32_t *rect, const uint32_t *raw, uint32_t keep);

/* uop.c: direct µops to the sequencer FIFO and unit-idle wait. */
#define FW_EMIT_PAYLOAD 32u	/* the longest payload of fw_emit_op */
void fw_uop_reset(void);
void fw_emit_begin_hw(uint32_t hw_tag);
void fw_emit_set_self(int self);
void fw_emit_ghci_fence_l2(void);
void fw_emit_ghci_write_mem64(uint64_t pa, uint32_t lo, uint32_t hi);
int fw_emit_end(void);
void fw_emit_set(uint32_t index, uint32_t value);
void fw_emit_op(uint32_t op, uint32_t flags, const uint32_t *payload, uint32_t count);
int fw_wait_units(void);

/* format.c: the formats and resolve average mode. */
const struct fw_format *fw_format_find(uint32_t format);
int fw_format_pack_color(uint32_t format, const uint32_t *color, uint32_t *raw);
int fw_format_unpack_color(uint32_t format, const uint32_t *raw, uint32_t *color);
int fw_format_pack_depth(uint32_t format, uint32_t depth, uint32_t stencil, uint32_t aspects, uint32_t *raw, uint32_t *keep);
uint32_t fw_resolve_average(uint32_t format);

/* float.c: fp32 arithmetic on IEEE bits. */
int32_t fw_f32_fixed(uint32_t bits, uint32_t fraction, int32_t minimum, int32_t maximum);
uint32_t fw_f32_from_int(int32_t value);
uint32_t fw_f32_add(uint32_t a, uint32_t b);

/* cmd.c, packet.c: structured GHCI ring command decoding. */
void fw_command_decode(struct fw_command *command);
void fw_packet_run(uint32_t info);

/* ghci_cmd.c: GHCI 1.0/1.1 Structured Command Handlers. */
void fw_cmd_vm_map_packet(struct fw_command *command);
void fw_cmd_vm_unmap_packet(struct fw_command *command);
void fw_cmd_session_open_packet(struct fw_command *command);
void fw_cmd_session_close_packet(struct fw_command *command);
void fw_cmd_bind_session_packet(struct fw_command *command);
void fw_cmd_fault_log_setup_packet(struct fw_command *command);
void fw_cmd_vm_query_pt_mem_packet(struct fw_command *command);
void fw_cmd_mmu_enable_packet(struct fw_command *command);
void fw_cmd_bind_pipeline_pso(struct fw_command *command);
void fw_cmd_bind_vertex_buffers_packet(struct fw_command *command);
void fw_cmd_bind_index_buffer_packet(struct fw_command *command);
void fw_cmd_set_viewport_packet(struct fw_command *command);
void fw_cmd_set_scissor_packet(struct fw_command *command);
void fw_cmd_set_dynamic_state_packet(struct fw_command *command);
void fw_cmd_draw_packet(struct fw_command *command);
void fw_cmd_draw_indexed_packet(struct fw_command *command);
void fw_cmd_draw_indirect_packet(struct fw_command *command);
void fw_cmd_begin_render_pass_packet(struct fw_command *command);
void fw_cmd_end_render_pass_packet(struct fw_command *command);
void fw_cmd_dispatch_indirect_packet(struct fw_command *command);
void fw_cmd_dispatch_base_packet(struct fw_command *command);
void fw_cmd_dispatch_packet(struct fw_command *command);
void fw_cmd_barrier_packet(struct fw_command *command);
void fw_cmd_barrier2_packet(struct fw_command *command);
void fw_cmd_bind_descriptor_table_packet(struct fw_command *command);
void fw_cmd_draw_mesh_tasks_packet(struct fw_command *command);
void fw_cmd_load_const_packet(struct fw_command *command);
uint64_t ghci_sec_fault_va(void);
uint32_t ghci_sec_fault_va_valid(void);
void ghci_fault_va_set(uint64_t va);
void ghci_fault_va_clear(void);
void fw_cmd_execute_commands_packet(struct fw_command *command);
void fw_cmd_copy_buffer_packet(struct fw_command *command);
void fw_cmd_copy_image_packet(struct fw_command *command);
void fw_cmd_blit_packet(struct fw_command *command);
void fw_cmd_fill_buffer_packet(struct fw_command *command);
void fw_cmd_resolve_image_packet(struct fw_command *command);
void fw_cmd_copy_buffer_to_image_packet(struct fw_command *command);
void fw_cmd_copy_image_to_buffer_packet(struct fw_command *command);
void fw_cmd_write_timestamp_packet(struct fw_command *command);
void fw_cmd_begin_query_packet(struct fw_command *command);
void fw_cmd_end_query_packet(struct fw_command *command);
void fw_cmd_write_mem_packet(struct fw_command *command);

#endif
