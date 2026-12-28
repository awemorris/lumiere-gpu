/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * gsi1_isa.h: the GHCI standard shader ISA GSI1 for C (spec/ghci-1.1.md
 * section 12): operand numbers (12.3), instruction fields (12.4),
 * opcodes (12.5), export targets and register ABI conventions (12.10.3).
 * In GHCI 1.0, shaders execute as pure binaries without container headers
 * or reflection tables (§12.10.1); legacy pre-1.0 container header and
 * interface kinds are retained below for backward compatibility only.
 * mk/gsi1asm.py holds the same encoding.
 */

#ifndef GSI1_ISA_H
#define GSI1_ISA_H

/*
 * Legacy pre-1.0 container header & interface table (deprecated in GHCI 1.0).
 * GHCI 1.0 pipelines submit pure binaries via GhciPipelineState (§8.2, §12.10.1).
 * Word numbers of the legacy header.
 */
#define GSI1_MAGIC 0x47534931u		/* "GSI1", word 0 */
#define GSI1_VERSION 1u
#define GSI1_HEADER_WORDS 16u
#define GSI1_H_MAGIC 0u
#define GSI1_H_VERSION 1u
#define GSI1_H_STAGE 2u
#define GSI1_H_FLAGS 3u
#define GSI1_H_CODE_WORDS 4u		/* 2 per instruction */
#define GSI1_H_CODE_OFFSET 5u		/* words from the header's start, even */
#define GSI1_H_NREGS 6u			/* the highest r used + 1 */
#define GSI1_H_LDS_BYTES 7u
#define GSI1_H_WG_SIZE 8u		/* x | y << 8 | z << 16 */
#define GSI1_H_CONST_WORDS 9u		/* constant-bank words the program reads */
#define GSI1_H_IFACE_OFFSET 10u		/* words from the header's start */
#define GSI1_H_IFACE_ENTRIES 11u
#define GSI1_H_ENTRY 12u		/* instruction index */
#define GSI1_H_ISA_MIN_VERSION 13u
#define GSI1_H_PUSH_BYTES 14u
#define GSI1_H_RESERVED 15u		/* 0 */

/* Stages (word 2). */
#define GSI1_STAGE_VERTEX 0u
#define GSI1_STAGE_FRAGMENT 1u
#define GSI1_STAGE_COMPUTE 2u

/*
 * Flags (word 3, legacy container header). Feature gating in GHCI 1.0
 * is governed by DEVICE_CAPS and EXT_CAP_FEATURE registers (§3.2).
 */
#define GSI1_FLAG_PACKED (1u << 0)	/* packed fp16/int16 (CAP_FP16, DEVICE_CAPS[6]) */
#define GSI1_FLAG_SUBGROUP (1u << 1)	/* shfl, vote, ballot (CAP_SUBGROUP, EXT_CAP_FEATURE[29]) */
#define GSI1_FLAG_LDS (1u << 2)		/* lds, sts, bar */
#define GSI1_FLAG_ATOMIC (1u << 3)	/* atom */
#define GSI1_FLAG_CENTROID (1u << 5)	/* reads r7-r9: fs_centroid (PSO dw15 [16]) */
#define GSI1_FLAG_DEPTH (1u << 6)	/* exports DEPTH (0x104): fs_depth_export (PSO dw15 [17]) */
#define GSI1_FLAG_SAMPLE_MASK (1u << 7)	/* exports a SAMPLE_MASK of its own */
#define GSI1_FLAG_KILL (1u << 8)	/* may discard (kill): fs_discard (PSO dw15 [18]) */
#define GSI1_FLAG_POINTS (1u << 9)	/* built for points: r0, r1 = PointCoord */
#define GSI1_FLAG_SAMPLE_IN (1u << 10)	/* reads r6 (the sample mask in) */

/*
 * The interface table: entries of 4 words, kind, set, binding or
 * location, and the kind-specific word below.
 */
#define GSI1_IFACE_WORDS 4u
#define GSI1_IF_KIND 0u
#define GSI1_IF_SET 1u
#define GSI1_IF_BINDING 2u
#define GSI1_IF_SPECIFIC 3u

/* Kinds (word 0 of an entry). */
#define GSI1_KIND_ATTRIBUTE 1u		/* location; first register | components << 8 */
#define GSI1_KIND_VARYING_IN 2u		/* location; GSI1_VARY_* */
#define GSI1_KIND_OUTPUT 3u		/* location; GSI1_VARY_* (vertex) or GSI1_OUT_* (fragment) */
#define GSI1_KIND_UNIFORM_BLOCK 4u	/* GSI1_UBO_* */
#define GSI1_KIND_SAMPLED_IMAGE 5u	/* GSI1_TEX_* */
#define GSI1_KIND_STORAGE_BUFFER 6u	/* bank word of {address, bytes} */
#define GSI1_KIND_PUSH_CONSTANT 7u	/* bank word of the first push word */
#define GSI1_KIND_SHARED 8u		/* bytes */
#define GSI1_KIND_INPUT_ATTACHMENT 9u	/* bank word of {base, row bytes, samples | pixel bytes << 8} */
#define GSI1_KIND_STORAGE_IMAGE 10u	/* bank word of {base, row bytes, w | h << 16, layers, layer bytes} */
#define GSI1_KIND_TEXEL_BUFFER 11u	/* bank word of {base, elements}: a storage texel buffer */
#define GSI1_KIND_UNIFORM_MEMORY 12u	/* bank word of {address, bytes}: a uniform buffer read with lw */
#define GSI1_KIND_SYSTEM 13u		/* binding: GSI1_SYSTEM_*; the register it arrives in */
#define GSI1_KIND_SCRATCH 14u		/* binding: the bank word of the scratch memory's address; bytes per warp */

/*
 * The kind-specific word of a varying (kind 2, and kind 3 of a vertex
 * program): the first varying word (export target 0x010 + word, PT word
 * 4 + word), the components, and how a fragment program reads it.
 */
#define GSI1_VARY_WORD_MASK 0x3Fu
#define GSI1_VARY_COMPONENTS_SHIFT 8u	/* 1-4 */
#define GSI1_VARY_FLAT (1u << 16)
#define GSI1_VARY_NOPERSPECTIVE (1u << 17)
#define GSI1_VARY_CENTROID (1u << 18)

/*
 * The kind-specific word of a fragment program's output (kind 3): the
 * colour attachment's first export target and the components written
 * (bit c: component c).  The binding word is the attachment.
 */
#define GSI1_OUT_TARGET_MASK 0xFFFu
#define GSI1_OUT_COMPONENTS_SHIFT 16u

/*
 * The kind-specific word of a uniform block (kind 4): the bank words
 * [7:0] the block's first word goes to, the number of words [16:8] (1 to
 * 256) and the first word of the buffer they are copied from [28:17].
 */
#define GSI1_UBO_BANK_MASK 0xFFu
#define GSI1_UBO_WORDS_SHIFT 8u
#define GSI1_UBO_WORDS_MASK 0x1FFu
#define GSI1_UBO_FIRST_SHIFT 17u
#define GSI1_UBO_FIRST_MASK 0xFFFu

/*
 * The kind-specific word of a sampled image (kind 5): the texture slot;
 * for a uniform texel buffer [8] and the bank word [23:16] that holds its
 * element count (the slot is then a 2D image 256 texels wide).
 */
/*
 * Legacy pre-1.0 4-bit texture slot mask (kind 5); GHCI 1.0 uses the 6-bit
 * GSI1_W1_TEX_FIELD / GSI1_W1_SAMP_FIELD encodings (0..63).
 */
#define GSI1_TEX_SLOT_MASK 0xFu
#define GSI1_TEX_BUFFER (1u << 8)
#define GSI1_TEX_COUNT_SHIFT 16u
#define GSI1_TEX_COUNT_MASK 0xFFu

/* Texel buffers through a texture slot are 2D images this wide. */
#define GSI1_TEXEL_BUFFER_WIDTH 256u

/* The system inputs (section 12.10.3). */
#define GSI1_SYSTEM_VERTEX_INDEX 0u	/* index + vertexOffset, or firstVertex + n */
#define GSI1_SYSTEM_INSTANCE_INDEX 1u	/* firstInstance + i */
#define GSI1_VS_REG_VERTEX_INDEX 60u	/* gl_VertexIndex */
#define GSI1_VS_REG_INSTANCE_INDEX 61u	/* gl_InstanceIndex */
#define GSI1_VS_REG_SCRATCH 62u		/* compiler scratchpad */

/* Operand numbers (section 12.3). */
#define GSI1_R(n) (n)			/* r0-r62 */
#define GSI1_RQ 63u
#define GSI1_C(n) (64u + (n))		/* c0-c31 */
#define GSI1_C_COUNT 32u
#define GSI1_ZERO 96u
#define GSI1_ONE 97u			/* 1.0 */
#define GSI1_ONEI 98u			/* 1 */
#define GSI1_HALF 99u			/* 0.5 */
#define GSI1_TWO 100u			/* 2.0 */
#define GSI1_MONE 101u			/* -1.0 */
#define GSI1_LANE 102u
#define GSI1_WARP 103u
#define GSI1_EXEC 104u
#define GSI1_KILLED 105u
#define GSI1_WGX 106u
#define GSI1_WGY 107u
#define GSI1_WGZ 108u
#define GSI1_LIDX 109u
#define GSI1_LIDY 110u
#define GSI1_LIDZ 111u
#define GSI1_LIDN 112u
#define GSI1_PRIM 113u
#define GSI1_FRONT 114u
#define GSI1_NWGX 115u
#define GSI1_NWGY 116u
#define GSI1_NWGZ 117u
#define GSI1_ONEH2 118u
#define GSI1_MASK 119u
#define GSI1_VTX_INDEX 120u		/* gl_VertexIndex (system operand, N61) */
#define GSI1_INST_INDEX 121u		/* gl_InstanceIndex (system operand, N61) */
#define GSI1_INVID 122u			/* Invocation ID (GS/TCS) */
#define GSI1_PATCH_VTX_IN 123u		/* Input patch vertex count (TCS) */
#define GSI1_TESS_COORD_U 124u		/* Tessellation domain coordinate u (TES) */
#define GSI1_TESS_COORD_V 125u		/* Tessellation domain coordinate v (TES) */
#define GSI1_VIEW_IDX 126u		/* Multiview view index (GHCI 1.1 CAP_MULTIVIEW) */
#define GSI1_REGISTERS_MAX 63u		/* r0-r62 */

/* The fragment warp's inputs (section 12.11). */
#define GSI1_IN_B0 0u
#define GSI1_IN_B1 1u
#define GSI1_IN_B2 2u
#define GSI1_IN_Z 3u
#define GSI1_IN_X 4u			/* x + 0.5 */
#define GSI1_IN_Y 5u			/* y + 0.5 */
#define GSI1_IN_SAMPLE_MASK 6u
#define GSI1_IN_CENTROID_B0 7u		/* r7-r9 with PSO dw15[16] (fs_centroid) */
#define GSI1_IN_POINT_S 0u		/* a point's PointCoord (section 12.12) */
#define GSI1_IN_POINT_T 1u

/* Export targets (S immediate of exp). */
#define GSI1_EXP_POS(c) (0x000u + (c))
#define GSI1_EXP_POINT_SIZE 0x004u
#define GSI1_EXP_LAYER 0x005u
#define GSI1_EXP_VIEWPORT_INDEX 0x006u
#define GSI1_EXP_PRIMITIVE_ID 0x007u
#define GSI1_EXP_VARYING(w) (0x010u + (w))
#define GSI1_EXP_COLOR(k, c) (0x100u + 16u * ((k) & 7u) + (c))
#define GSI1_EXP_DEPTH 0x104u
#define GSI1_EXP_SAMPLE_MASK 0x105u
#define GSI1_EXP_COLOR0_SRC1(c) (0x108u + (c))
#define GSI1_EXP_GEOM_EMIT 0x200u
#define GSI1_EXP_GEOM_CUT 0x201u
#define GSI1_COLOR_ATTACHMENTS 8u

/*
 * lda's immediate (section 12.10.3): the PT word in [8:2] (varying w at
 * 4 + w; words 0-3 read clip-space POS.x..w) and the 5-bit static vertex
 * index in {imm[11:9], imm[1:0]} (0..31).
 * GHCI 1.0 supports 64 varying words (0-63, Vulkan's 64 output and input components).
 */
#define GSI1_LDA(word, vertex) \
	((((word) & 0x7Fu) << 2) | ((vertex) & 3u) | ((((vertex) >> 2) & 7u) << 9))
#define GSI1_PT_VARYING(w) (4u + (w))
#define GSI1_PT_LAYER 68u		/* Fragment PT word 68: LAYER (GHCI 1.1) */
#define GSI1_PT_VIEWPORT_INDEX 69u	/* Fragment PT word 69: VIEWPORT_INDEX (GHCI 1.1) */
#define GSI1_PT_PRIMITIVE_ID 70u	/* Fragment PT word 70: PRIMITIVE_ID (GHCI 1.1) */
#define GSI1_VARYING_WORDS 64u

/*
 * Instruction fields (section 12.4).  word0 is a RISC-V 32-bit layout;
 * word1 carries the high register bits, the modifiers, the sub-operation
 * and the high immediate.
 *
 * Values referenced: The RISC-V Instruction Set Manual, Volume I:
 * Unprivileged ISA, version 20240411, chapter "RV32I Base Integer
 * Instruction Set" (the R, I, S, B and U formats), and chapter "F"
 * (the R4 format).
 */
#define GSI1_W0_OPCODE_SHIFT 0u
#define GSI1_W0_RD_SHIFT 7u
#define GSI1_W0_FUNCT3_SHIFT 12u
#define GSI1_W0_RS1_SHIFT 15u
#define GSI1_W0_RS2_SHIFT 20u
#define GSI1_W0_FUNCT7_SHIFT 25u
#define GSI1_W0_RS3_SHIFT 27u
#define GSI1_W0_IMM_SHIFT 20u		/* I: imm[11:0] */
#define GSI1_W0_UIMM_SHIFT 12u		/* U: imm[31:12] */
#define GSI1_W1_RD_SHIFT 0u		/* rd[6:5] */
#define GSI1_W1_RS1_SHIFT 2u
#define GSI1_W1_RS2_SHIFT 4u
#define GSI1_W1_RS3_SHIFT 6u
#define GSI1_W1_N1 (1u << 8)
#define GSI1_W1_A1 (1u << 9)
#define GSI1_W1_N2 (1u << 10)
#define GSI1_W1_A2 (1u << 11)
#define GSI1_W1_N3 (1u << 12)
#define GSI1_W1_A3 (1u << 13)
#define GSI1_W1_SAT (1u << 14)		/* non-texture instructions only */
#define GSI1_W1_HSEL_SHIFT 15u		/* non-texture instructions: custom-2 hsel */
#define GSI1_W1_VMM_ORD_SHIFT 15u	/* non-texture custom-0 lds/sts/atom: VMM order (GSI1_VMM_ORD_*) */
#define GSI1_W1_SUB_SHIFT 17u
#define GSI1_W1_TEX_SLOT_SHIFT 17u	/* w1[20:17]: tex_field[3:0] (texture index bits 3..0) */
#define GSI1_W1_SAMP_SLOT_SHIFT 6u	/* w1[9:6]: samp_field[3:0] (sampler index bits 3..0) */

/*
 * Texture instructions (custom-1 texl/texb/texf/texsz, texg, texqlod) use a
 * single 6-bit descriptor index encoding (spec/ghci-1.1.md sections 12.4, 12.9):
 *   tex_field[5:0]  = {w1[15:14], w1[20:17]}          (0..63)
 *   samp_field[5:0] = {w1[30], w1[16], w1[9:6]}       (0..63; 0 for texf, texsz)
 *   w1[21] I/R: 0 = immediate index into set 0, 1 = register-indirect (.idx,
 *   tex_field names a GPR holding {set_id[2:0], index[12:0]})
 *   w1[31] must be 0.
 * In texture instructions w1[14] and w1[16:15] are index bits, not SAT/HSEL.
 * texsz is an I-form instruction whose imm_hi w1[31:22] overlaps
 * samp_field[5] (w1[30]): w1[31:22], w1[16] and w1[9:6] must all be 0.
 */
#define GSI1_W1_TEX_LO_SHIFT 17u	/* tex_field[3:0] -> w1[20:17] */
#define GSI1_W1_TEX_HI_SHIFT 14u	/* tex_field[5:4] -> w1[15:14] */
#define GSI1_W1_SAMP_LO_SHIFT 6u	/* samp_field[3:0] -> w1[9:6] */
#define GSI1_W1_SAMP_B4_SHIFT 16u	/* samp_field[4] -> w1[16] */
#define GSI1_W1_SAMP_B5_SHIFT 30u	/* samp_field[5] -> w1[30] */
#define GSI1_W1_TEX_IR (1u << 21)	/* 1 = register-indirect (.idx) */
#define GSI1_W1_TEX_RSV (1u << 31)	/* must be 0 in texture instructions */
#define GSI1_TEX_FIELD_MAX 63u
#define GSI1_W1_TEX_FIELD(i) \
	((((i) & 0xFu) << GSI1_W1_TEX_LO_SHIFT) | \
	 ((((i) >> 4) & 0x3u) << GSI1_W1_TEX_HI_SHIFT))
#define GSI1_W1_SAMP_FIELD(j) \
	((((j) & 0xFu) << GSI1_W1_SAMP_LO_SHIFT) | \
	 ((((j) >> 4) & 0x1u) << GSI1_W1_SAMP_B4_SHIFT) | \
	 ((((j) >> 5) & 0x1u) << GSI1_W1_SAMP_B5_SHIFT))
#define GSI1_W1_GET_TEX_FIELD(w1) \
	((((w1) >> GSI1_W1_TEX_LO_SHIFT) & 0xFu) | \
	 ((((w1) >> GSI1_W1_TEX_HI_SHIFT) & 0x3u) << 4))
#define GSI1_W1_GET_SAMP_FIELD(w1) \
	((((w1) >> GSI1_W1_SAMP_LO_SHIFT) & 0xFu) | \
	 ((((w1) >> GSI1_W1_SAMP_B4_SHIFT) & 0x1u) << 4) | \
	 ((((w1) >> GSI1_W1_SAMP_B5_SHIFT) & 0x1u) << 5))
#define GSI1_W1_IMM_HI_SHIFT 22u	/* I/S/B: + sext(imm_hi) << 12 */
#define GSI1_W1_MOVI_SHIFT 2u		/* U: movi's imm[11:0] */
#define GSI1_W1_TEX_DU_SHIFT 22u	/* texture R forms: texel offsets */
#define GSI1_W1_TEX_DV_SHIFT 26u
#define GSI1_W1_TEX_DW_SHIFT 10u
/*
 * Representable range of I/S/B immediates encoded as
 * sext12(imm12) + (sext10(imm_hi10) << 12):
 *   min = (-512 << 12) + (-2048) = -2099200 (-0x200800)
 *   max = ( 511 << 12) + (+2047) = +2095103 (+0x1FF7FF)
 * Values in [0x1FF800, 0x1FFFFF] would overflow signed 10-bit imm_hi10 (+512).
 */
#define GSI1_IMM_MIN (-2099200L)
#define GSI1_IMM_MAX (2095103L)

/*
 * Major opcodes (word0[6:0]) and their funct values.
 *
 * Values referenced: The RISC-V Instruction Set Manual, Volume I:
 * Unprivileged ISA, version 20240411, chapter "RV32I Base Integer
 * Instruction Set" (the opcode map: OP, OP-IMM, LUI, LOAD, STORE, BRANCH,
 * custom-0 to custom-3), "M" (funct7 0000001), "F" (OP-FP, the fused
 * multiply-add opcodes and their funct7 and rs2 values), "Zfa" (fround),
 * "Zbb" (min, max, minu, maxu, andn, orn, xnor).
 */
#define GSI1_OP_OP 0x33u
#define GSI1_OP_OPIMM 0x13u
#define GSI1_OP_LUI 0x37u
#define GSI1_OP_LOAD 0x03u
#define GSI1_OP_STORE 0x23u
#define GSI1_OP_BRANCH 0x63u
#define GSI1_OP_OPFP 0x53u
#define GSI1_OP_MADD 0x43u
#define GSI1_OP_MSUB 0x47u
#define GSI1_OP_NMSUB 0x4Bu
#define GSI1_OP_NMADD 0x4Fu
#define GSI1_OP_CUSTOM0 0x0Bu		/* memory and synchronization */
#define GSI1_OP_CUSTOM1 0x2Bu		/* texture, input and output, lanes */
#define GSI1_OP_CUSTOM2 0x5Bu		/* packed 16 bit */
#define GSI1_OP_CUSTOM3 0x7Bu		/* control, transcendental, select, vote */

/* OP: funct3 and funct7. */
#define GSI1_F3_ADD 0u			/* sub: funct7 0x20 */
#define GSI1_F3_SLL 1u
#define GSI1_F3_SLT 2u
#define GSI1_F3_SLTU 3u
#define GSI1_F3_XOR 4u
#define GSI1_F3_SRL 5u			/* sra: funct7 0x20 */
#define GSI1_F3_OR 6u
#define GSI1_F3_AND 7u
#define GSI1_F7_BASE 0x00u
#define GSI1_F7_ALT 0x20u		/* sub, sra, andn, orn, xnor */
#define GSI1_F7_MULDIV 0x01u
#define GSI1_F7_MINMAX 0x05u
#define GSI1_F3_MUL 0u
#define GSI1_F3_MULH 1u
#define GSI1_F3_MULHSU 2u
#define GSI1_F3_MULHU 3u
#define GSI1_F3_DIV 4u
#define GSI1_F3_DIVU 5u
#define GSI1_F3_REM 6u
#define GSI1_F3_REMU 7u
#define GSI1_F3_MIN 4u
#define GSI1_F3_MINU 5u
#define GSI1_F3_MAX 6u
#define GSI1_F3_MAXU 7u

/* LOAD and STORE: funct3 (GHCI 1.1 adds 8/16-bit LB/LH/LBU/LHU/SB/SH). */
#define GSI1_F3_LB 0u
#define GSI1_F3_LH 1u
#define GSI1_F3_LW 2u
#define GSI1_F3_LD64 3u
#define GSI1_F3_LBU 4u
#define GSI1_F3_LHU 5u
#define GSI1_F3_LWC 6u
#define GSI1_F3_SB 0u
#define GSI1_F3_SH 1u
#define GSI1_F3_SW 2u
#define GSI1_F3_SD64 3u

/* LOAD and STORE: the sub field (word1 [21:17]); [3:2] VMM memory order (GHCI 1.1). */
#define GSI1_MEM_A32 0u
#define GSI1_MEM_A64 2u
#define GSI1_SW_PLAIN 0u
#define GSI1_SW_X 1u
#define GSI1_SW_A64 2u
#define GSI1_LD_X 1u		/* LOAD sub[1:0]: lw.x, ld.64.x (GHCI 1.1, CAP_LOAD_EXEC) */
#define GSI1_MEM_ORDER_ACQ (1u << 2)	/* LOAD sub[3:2] = 01 (.acq, CAP_VULKAN_MEMORY_MODEL) */
#define GSI1_MEM_ORDER_REL (2u << 2)	/* STORE sub[3:2] = 10 (.rel, CAP_VULKAN_MEMORY_MODEL) */

/* BRANCH: funct3 (warp branches; the offset counts instructions). */
#define GSI1_F3_BANY 0u
#define GSI1_F3_BNONE 1u
#define GSI1_F3_BALL 2u
#define GSI1_F3_J 3u
#define GSI1_F3_BEXNZ 4u
#define GSI1_F3_BEXZ 5u

/* OP-FP: funct7 (fmt 00, single), and the rs2 of the one-source ones. */
#define GSI1_F7_FADD 0x00u
#define GSI1_F7_FSUB 0x04u
#define GSI1_F7_FMUL 0x08u
#define GSI1_F7_FSGNJ 0x10u		/* funct3 0 */
#define GSI1_F7_FMINMAX 0x14u		/* funct3 0 fmin, 1 fmax */
#define GSI1_F7_FROUND 0x20u		/* rs2 4 */
#define GSI1_F7_FSQRT 0x2Cu		/* rs2 0 */
#define GSI1_F7_FCMP 0x50u		/* funct3 2 feq, 1 flt, 0 fle, 3 fne */
#define GSI1_F7_FCVT_W_S 0x60u		/* rs2 0 fcvt.w.s, 1 fcvt.wu.s */
#define GSI1_F7_FCVT_S_W 0x68u		/* rs2 0 fcvt.s.w, 1 fcvt.s.wu */
#define GSI1_RS2_FROUND 4u
#define GSI1_F3_FEQ 2u
#define GSI1_F3_FLT 1u
#define GSI1_F3_FLE 0u
#define GSI1_F3_FNE 3u

/* Rounding modes (the funct3 of the float instructions). */
#define GSI1_RM_RNE 0u
#define GSI1_RM_RTZ 1u
#define GSI1_RM_RDN 2u
#define GSI1_RM_RUP 3u
#define GSI1_RM_RMM 4u

/* custom-0: funct3. */
#define GSI1_F3_LDS 0u
#define GSI1_F3_STS 1u
#define GSI1_F3_ATOM 2u			/* R4, sub = GSI1_ATOM_* [| GSI1_ATOM_SHARED] */
#define GSI1_F3_ATOM_A64 3u		/* R4, sub = GSI1_ATOM_* (64-bit EA {rs1+1, rs1}, global only) */
#define GSI1_F3_FENCE 4u		/* I, imm GSI1_FENCE_* */
#define GSI1_F3_BAR 5u
#define GSI1_F3_WAIT 6u			/* I, imm cm | ct << 4 | cx << 8 */
#define GSI1_F3_END 7u
#define GSI1_FENCE_GLOBAL 1u
#define GSI1_FENCE_SHARED 2u
#define GSI1_FENCE_ACQUIRE 4u
/* GHCI 1.1 Vulkan Memory Model fence imm[7:3], LDS/STS sub, R4 fmt, and atom order */
#define GSI1_FENCE_SCOPE_SHIFT 3u
#define GSI1_FENCE_SCOPE_SUBGROUP (0u << 3)
#define GSI1_FENCE_SCOPE_WORKGROUP (1u << 3)
#define GSI1_FENCE_SCOPE_DEVICE (2u << 3)
#define GSI1_FENCE_SCOPE_QUEUE_FAMILY (3u << 3)
#define GSI1_FENCE_AVAIL (1u << 5)
#define GSI1_FENCE_VIS (1u << 6)
#define GSI1_FENCE_NONPRIVATE (1u << 7)
#define GSI1_LDS_U32 0u
#define GSI1_LDS_S8 1u
#define GSI1_LDS_U8 2u
#define GSI1_LDS_S16 3u
#define GSI1_LDS_U16 4u
#define GSI1_STS_U32 0u
#define GSI1_STS_8 1u
#define GSI1_STS_16 2u
#define GSI1_VMM_ORD_RELAXED 0u
#define GSI1_VMM_ORD_ACQ 1u
#define GSI1_VMM_ORD_REL 2u
#define GSI1_VMM_ORD_ACQ_REL 3u
#define GSI1_R4_FMT_32 0u
#define GSI1_R4_FMT_64 1u
#define GSI1_ATOM_AND 0u
#define GSI1_ATOM_OR 1u
#define GSI1_ATOM_XOR 2u
#define GSI1_ATOM_XCHG 3u
#define GSI1_ATOM_ADD 4u
#define GSI1_ATOM_SUB 5u
#define GSI1_ATOM_SMAX 6u
#define GSI1_ATOM_SMIN 7u
#define GSI1_ATOM_UMAX 8u
#define GSI1_ATOM_UMIN 9u
#define GSI1_ATOM_CMPXCHG 10u		/* rs3 is the compare value */
#define GSI1_ATOM_SHARED (1u << 4)	/* atoms: shared memory (rs1 a byte address) */

/*
 * custom-1: funct3, the funct7 modifiers of the texture R forms (section
 * 12.9) and the texsz immediates.
 */
#define GSI1_F3_TEXL 0u
#define GSI1_F3_TEXB 1u
#define GSI1_F3_TEXF 2u
#define GSI1_F3_TEXSZ 3u
#define GSI1_F3_EXP 4u			/* S */
#define GSI1_F3_LDA 5u			/* I */
#define GSI1_F3_QD 6u
#define GSI1_F3_SHFL 7u
#define GSI1_TEX_F7_COMPARE (1u << 0)	/* .c: Dref after the coordinates */
#define GSI1_TEX_F7_GATHER (1u << 1)	/* texl: texg */
#define GSI1_TEX_F7_COMPONENT_SHIFT 2u	/* texg's component */
#define GSI1_TEX_F7_QUERY_LOD 0x10u	/* texb: texqlod */
#define GSI1_TEX_F7_FETCH_X (1u << 2)	/* texf.x (GHCI 1.1, CAP_LOAD_EXEC) */
#define GSI1_TEX_F7_THREE (1u << 5)	/* .3: a third coordinate in rs1+2 */
#define GSI1_TEXSZ_SIZE 0u		/* {height, width} of level rs1 */
#define GSI1_TEXSZ_LEVELS 1u		/* texsz.l */
#define GSI1_TEXSZ_DEPTH 2u		/* texsz.d: depth or layers of level rs1 */
#define GSI1_TEXSZ_SAMPLES 3u		/* texsz.s (CAP_MSAA_4X, DEVICE_CAPS[31]) */
#define GSI1_QD_DX 0u			/* fine, lane ^ 1 */
#define GSI1_QD_DY 1u			/* fine, lane ^ 2 */
#define GSI1_QD_SWAP1 2u
#define GSI1_QD_SWAP2 3u
#define GSI1_QD_SWAP3 4u
#define GSI1_QD_BCAST 5u		/* the quad's lane 0 */

/* custom-2: funct3 and funct7 (packh and unpackh are always there). */
#define GSI1_F3_DOT 3u			/* custom-2 R4 fmt=01 integer dot product (GHCI 1.1) */
#define GSI1_DOT_SDOT4 0u
#define GSI1_DOT_UDOT4 1u
#define GSI1_DOT_SUDOT4 2u
#define GSI1_DOT_SDOT2 3u
#define GSI1_DOT_UDOT2 4u
#define GSI1_DOT_SUDOT2 5u
#define GSI1_F3_I8_ALU 5u		/* custom-2 Int8 ALU (funct7 3..9, CAP_SHADER_INT8) */
#define GSI1_F7_IADD4 3u
#define GSI1_F7_ISUB4 4u
#define GSI1_F7_IMUL4 5u
#define GSI1_F7_IMIN4 6u
#define GSI1_F7_IMAX4 7u
#define GSI1_F7_UMIN4 8u
#define GSI1_F7_UMAX4 9u
#define GSI1_F3_I8_CMP 6u		/* custom-2 Int8 CMP (funct7 4..9, CAP_SHADER_INT8) */
#define GSI1_F7_ICMP4_LT 4u
#define GSI1_F7_ICMP4_GE 5u
#define GSI1_F7_ICMP4_EQ 6u
#define GSI1_F7_ICMP4_NE 7u
#define GSI1_F7_ICMP4_ULT 8u
#define GSI1_F7_ICMP4_UGE 9u
#define GSI1_F3_PACK 7u
#define GSI1_F7_PACKH 0u
#define GSI1_F7_UNPACKH 1u		/* sub 0 low, 1 high */
#define GSI1_F7_SWAPH 2u
#define GSI1_F7_SEXT_B 3u		/* sub[1:0] byte lane (CAP_SHADER_INT8) */
#define GSI1_F7_ZEXT_B 4u		/* sub[1:0] byte lane (CAP_SHADER_INT8) */
#define GSI1_F7_PACKB4 5u		/* {rs2[15:0], rs1[15:0]} (CAP_SHADER_INT8) */

/* custom-3: funct3 and sub. */
#define GSI1_F3_SEL 0u			/* R4 */
#define GSI1_F3_EXEC 1u
#define GSI1_F3_KILL 2u
#define GSI1_F3_XU 3u
#define GSI1_F3_VOTE 4u
#define GSI1_F3_BALLOT 5u
#define GSI1_F3_NOP 7u
#define GSI1_EXEC_SET 0u
#define GSI1_EXEC_AND 1u
#define GSI1_EXEC_OR 2u
#define GSI1_EXEC_SAVE 3u
#define GSI1_XU_RCP 0u
#define GSI1_XU_RSQ 1u
#define GSI1_XU_EXP2 2u
#define GSI1_XU_LOG2 3u
#define GSI1_XU_SIN 4u
#define GSI1_XU_COS 5u
#define GSI1_XU_FRACT 6u

#endif /* GSI1_ISA_H */
