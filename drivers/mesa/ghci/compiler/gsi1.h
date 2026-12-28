/*
 * GHCI GPU Driver
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * gsi1.h: the GSI1 back end of NIR (ghci.md section 12).
 *
 * gsi1_lower_nir() brings a shader from spirv_to_nir() (with
 * gsi1_spirv_options()) to the form the back end takes; gsi1_compile()
 * selects GSI1 instructions, allocates registers and encodes the program:
 * raw 64-bit instructions with no container (ghci.md 12.10.1).  What the
 * pipeline state needs (used_regs, the local size, the LDS bytes, the
 * fragment flags of PSO dw15) comes back in struct gsi1_shader_info.
 *
 * The resource ABI (ghci.md 12.10.2, C-14):
 *  - push constants: c0..c31 (bytes 0..127), read as operands or with lwc;
 *  - descriptor set s: its 32-bit base address is loaded by the driver via
 *    CMD_LOAD_CONST into c[set_base_const_bytes / 4 + 2*s] (default byte 128
 *    = c32..c39; the CP does NOT mirror set bases on CMD_BIND_DESCRIPTOR_TABLE);
 *    a buffer descriptor is 16 bytes, base address in its first word;
 *  - buffers are reached with 32-bit GPU addresses (lw, sw), which suits
 *    GPUs whose VA_BITS is 32 or less; 64-bit addresses (ld.64) are not
 *    generated yet.
 */

#ifndef GSI1_H
#define GSI1_H

#include <stdbool.h>
#include <stdint.h>

#include "compiler/shader_enums.h"

#ifdef __cplusplus
extern "C" {
#endif

struct nir_shader;
struct nir_shader_compiler_options;
struct spirv_to_nir_options;

/* The operand count of the GSI1 register file (r0..r62). */
#define GSI1_MAX_REGS 63u

struct gsi1_compile_options {
   /* The registers the GPU gives a lane (CMD_QUERY_CAPS word 5 [23:16]);
    * the program must fit them: there is no spilling yet. */
   unsigned max_regs;

   /*
    * The byte offset of (set, binding) in its descriptor set, from the
    * pipeline layout; NULL means binding x 16 (one buffer descriptor per
    * binding).
    */
   uint32_t (*binding_offset)(void *data, unsigned set, unsigned binding);
   void *binding_offset_data;

   /* Vertex shaders: the components of the format of each vertex
    * attribute location (1..4), which set the registers the vertex
    * fetcher fills (ghci.md 12.10.3); 0 takes the shader's type. */
   uint8_t attribute_components[16];

   /* Constant-bank byte offset for descriptor set 0..3 bases (default 128 =
    * c[32..39] to leave c[0..31] free for 128-byte push constants, C-14). */
   uint32_t set_base_const_bytes;

   /* Constant-bank byte offset for dynamic UBO/SSBO offsets (0 -> 160). */
   uint32_t dynamic_offset_const_bytes;

   /* Constant-bank byte offset for GHCI 1.0 vkCmdDispatchBase {bx,by,bz}
    * (0 -> disabled; e.g. 224 = c[56..58], M-14). */
   uint32_t dispatch_base_const_bytes;

   /* Hardware PC_BITS limit from RESIDENT_WARPS[31:24] (0 -> 16 = 65536, C-15). */
   uint32_t pc_bits;

   /* Returns the dynamic offset index (0..15) for (set, binding), or -1. */
   int (*dynamic_offset_index)(void *data, unsigned set, unsigned binding);

   /* Maps (set, binding, array_idx) to HW Set 0 texture slot (0..15) or
    * HW Set 1 sampler slot (0..15), returning < 0 if invalid. */
   int (*tex_slot)(void *data, unsigned set, unsigned binding,
                   unsigned array_idx);
   int (*sampler_slot)(void *data, unsigned set, unsigned binding,
                       unsigned array_idx);
   void *slot_data;

   bool has_subgroup;
   bool has_msaa;
   bool no_transcendental;
   uint32_t unit_lanes;

   /* GHCI 1.1 / Vulkan 1.3 optional compiler feature flags */
   bool is_v11;
   bool has_storage_8bit;
   bool has_storage_16bit;
   bool has_int8;
   bool has_int64_atomic;
   bool has_int_dot_product;
   bool has_vmm;
   bool has_multiview;
   bool has_zero_init_wg_mem;
   bool has_fp16;
   /* lw.x and texf.x (CAP_LOAD_EXEC), which the fragment helper and killed
    * lanes make too; there a plain lw or texf gives those lanes 0. */
   bool has_load_exec;
   uint32_t max_wg_invocations;
};

struct gsi1_shader_info {
   mesa_shader_stage stage;
   /* PSO dw13: the registers r0..used_regs-1 the program uses (1..63). */
   unsigned used_regs;
   /* Vertex shaders: the varying vec4s exported (PSO dw13 [31:24]). */
   unsigned varying_count;
   /* Compute: PSO dw14 and dw15[15:0]. */
   uint16_t local_size[3];
   uint16_t hardware_size[3];
   uint32_t lds_bytes;
   /* Fragment: PSO dw15 flags. */
   bool fs_centroid;
   bool fs_depth_export;
   bool fs_discard;
   bool fs_side_effects;
   bool fs_force_early_tests;
   /* Bitmasks of HW Set 0 texture slots and Set 1 sampler slots used. */
   uint16_t tex_slots_used;
   uint16_t sampler_slots_used;
   /* The instructions of the program. */
   unsigned instr_count;
};

struct gsi1_binary {
   uint64_t *code;   /* malloc'ed, instr_count instructions */
   struct gsi1_shader_info info;
};

const struct nir_shader_compiler_options *gsi1_nir_options(void);
const struct nir_shader_compiler_options *
gsi1_nir_options_ex(bool has_int_dot_product);
void gsi1_spirv_options(struct spirv_to_nir_options *options);

/* Lowers a shader from spirv_to_nir() for gsi1_compile(). */
bool gsi1_lower_nir(struct nir_shader *nir,
                    const struct gsi1_compile_options *options);

/*
 * Compiles a lowered shader.  Returns false, with a message in *error
 * (malloc'ed) when error is not NULL, for a shader the back end can not
 * compile yet.
 */
bool gsi1_compile(struct nir_shader *nir,
                  const struct gsi1_compile_options *options,
                  struct gsi1_binary *binary, char **error);

void gsi1_binary_finish(struct gsi1_binary *binary);

/* Spec §12.11: 3-instruction null fragment program (movi -1, exp 0x105, end)
 * plus 8 trailing nop instructions (11 instructions = 88 bytes, M-07). */
#define GSI1_NULL_FS_INSTR_COUNT 11u
void gsi1_encode_null_fs(uint64_t out[GSI1_NULL_FS_INSTR_COUNT]);

#ifdef __cplusplus
}
#endif

#endif /* GSI1_H */
