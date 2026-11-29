/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * DXBC and DXIL to drv_gpu_shader_ir compiler frontend.
 */

#ifndef GHCI_DXIL_COMPILER_H
#define GHCI_DXIL_COMPILER_H

#include <stddef.h>
#include <stdint.h>

#include "drivers/gpu/compiler/ir.h"
#include "gsi1-compile.h"

#ifdef __cplusplus
extern "C" {
#endif

#define GHCI_DXBC_FOURCC(a, b, c, d) \
	(((uint32_t)(uint8_t)(a)) | ((uint32_t)(uint8_t)(b) << 8) | \
	 ((uint32_t)(uint8_t)(c) << 16) | ((uint32_t)(uint8_t)(d) << 24))

/*
 * Slice view of a single FourCC chunk inside a DXBC container.
 */
typedef struct GhciDxbcChunkView {
	uint32_t fourcc;
	const uint8_t *data;
	uint32_t size;
} GhciDxbcChunkView;

/*
 * Parsed DXBC container directory indexing standard shader and signature chunks.
 */
typedef struct GhciDxbcContainer {
	uint32_t total_bytes;
	uint32_t chunk_count;
	GhciDxbcChunkView isgn;
	GhciDxbcChunkView osgn;
	GhciDxbcChunkView psv0;
	GhciDxbcChunkView rts0;
	GhciDxbcChunkView dxil;
	GhciDxbcChunkView shex;
} GhciDxbcContainer;

/*
 * Decoded DXIL program header metadata preceding the LLVM 3.7 bitcode stream.
 */
typedef struct GhciDxilBitcodeInfo {
	uint32_t shader_kind;		/* 0=PS, 1=VS, 2=GS, 3=HS, 4=DS, 5=CS */
	uint32_t major_ver;
	uint32_t minor_ver;
	uint32_t bitcode_bytes;
} GhciDxilBitcodeInfo;

/* Parses a DXBC container header and locates its chunks. */
int ghci_dxbc_parse_container(const void *bytes, size_t len, GhciDxbcContainer *out);

/* Parses a DXIL program header and verifies the LLVM 3.7 bitcode magic. */
int ghci_dxil_inspect_bitcode(const uint8_t *dxil_chunk, uint32_t size, GhciDxilBitcodeInfo *out);

/* Lowers DXIL (SM6.x) or DXBC (SM4.0-5.1) directly into drv_gpu_shader_ir. */
int ghci_dxil_to_ir(const GhciDxbcContainer *c, struct drv_gpu_shader_ir *out_ir);
int ghci_dxbc_to_ir(const GhciDxbcContainer *c, struct drv_gpu_shader_ir *out_ir);

/* Frees IR allocated by ghci_dxil_to_ir or ghci_dxbc_to_ir. */
void ghci_dx_ir_free(struct drv_gpu_shader_ir *ir);

/* Compiles a DXBC/DXIL container end-to-end into GSI1 machine code. */
int ghci_d3d_compile_shader(const void *bytecode, size_t bytecode_len, const struct ghci_gsi1_options *opts, struct ghci_gsi1_bindings *bindings, struct ghci_gsi1_program **out_prog);

#ifdef __cplusplus
}
#endif

#endif /* GHCI_DXIL_COMPILER_H */
