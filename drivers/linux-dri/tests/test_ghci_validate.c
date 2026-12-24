/* SPDX-License-Identifier: Zlib */
/*
 * Userspace unit test compiling the exact Linux kernel primary-ring packet
 * validator (ghci_validate.h) for L-04 / L-27 / L-32.
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "ghci_validate.h"

static int failures = 0;

#define CHECK(cond, msg) do { \
	if (!(cond)) { \
		fprintf(stderr, "FAIL [%s:%d]: %s\n", __FILE__, __LINE__, (msg)); \
		failures++; \
	} \
} while (0)

static struct ghci_validate_ctx make_v11_ctx(void)
{
	struct ghci_validate_ctx ctx;
	memset(&ctx, 0, sizeof(ctx));
	ctx.is_v11 = true;
	ctx.dev_caps = (1u << 16) | GHCI_DEV_CAP_INDIRECT_DRAW |
		       GHCI_DEV_CAP_MESH_SHADER | GHCI_DEV_CAP_BLT |
		       GHCI_DEV_CAP_MSAA;
	ctx.ext_feat = GHCI_EXT_FEAT_MRT_BLEND;
	ctx.ext_cap_feature2 = GHCI_CAP2_SYNC2 | GHCI_CAP2_DEPTH_BOUNDS |
			       GHCI_CAP2_DRAW_INDIRECT_COUNT |
			       GHCI_CAP2_SAMPLER_YCBCR |
			       GHCI_CAP2_INLINE_UNIFORM_BLOCK;
	ctx.shader_stages = GHCI_CAP_GEOMETRY_SHADER | GHCI_CAP_TESSELLATION |
			    GHCI_STAGE_CAP_MESH_SHADER;
	ctx.max_viewports = 16u;
	ctx.flat_addr_bits = 32u;
	ctx.host_limit = 0x80000000ULL;
	ctx.local_base = 0x80000000ULL;
	ctx.local_size = 0x40000000ULL;
	ctx.fw_local_base = 0xBF000000ULL;
	ctx.fw_local_size = 0x01000000ULL;
	return ctx;
}

/* L-04, L-27, L-32, L-45: Verify EVERY whitelisted opcode accepts a valid
 * minimal payload at expected_len (returns 0), AND rejects the exact same
 * payload at expected_len - 1 (when > 1) and expected_len + 1 (-EINVAL). */
static void test_wrong_lengths_all_opcodes(void)
{
	struct ghci_validate_ctx ctx = make_v11_ctx();
	const struct {
		uint32_t op;
		uint32_t flags;
		uint32_t expected_len;
		uint32_t payload[12]; /* words 1..expected_len-1 */
	} fixed_ops[] = {
		{ 0x20u, 0u, 3u,  { 0x1000u, 0u } },                                   /* BIND_PIPELINE */
		{ 0x22u, 0u, 4u,  { 0x1000u, 0u, 0u } },                               /* BIND_INDEX_BUFFER */
		{ 0x23u, 0u, 4u,  { 0x1000u, 0u, (2u << 16) | 0u } },                  /* BIND_DESCRIPTOR_TABLE */
		{ 0x24u, 0u, 7u,  { 0u, 0u, 0x42800000u, 0x42800000u, 0u, 0x3F800000u } }, /* SET_VIEWPORT (1) */
		{ 0x25u, 0u, 5u,  { 0u, 0u, 64u, 64u } },                              /* SET_SCISSOR (1) */
		{ 0x26u, 0u, 6u,  { 0x01u, 0u, 0u, 0u, 0u } },                         /* SET_DYNAMIC_STATE (DEPTH_BIAS) */
		{ 0x27u, 0u, 5u,  { 3u, 1u, 0u, 0u } },                                /* DRAW */
		{ 0x28u, 0u, 6u,  { 3u, 1u, 0u, 0u, 0u } },                            /* DRAW_INDEXED */
		{ 0x29u, 0u, 7u,  { 0x1000u, 0u, 0u, 1u, 16u, 0u } },                  /* DRAW_INDIRECT */
		{ 0x29u, 2u, 8u,  { 0x1000u, 0u, 0u, 1u, 16u, 0x2000u, 0u } },         /* DRAW_INDIRECT_COUNT */
		{ 0x2Au, 0u, 4u,  { 1u, 1u, 1u } },                                    /* DRAW_MESH_TASKS */
		{ 0x2Bu, 0u, 10u, { 0x1000u, 0u, 0u, (64u << 16) | 64u, 0u, 0u, 0u, 0u, 0u } }, /* BEGIN_RENDER_PASS */
		{ 0x2Cu, 0u, 1u,  { 0u } },                                            /* END_RENDER_PASS */
		{ 0x2Eu, 0u, 6u,  { 0x1000u, 0u, 0u, 0u, 0u } },                       /* DISPATCH_INDIRECT */
		{ 0x2Fu, 0u, 7u,  { 1u, 0u, 0u, 2u, 1u, 1u } },                        /* DISPATCH_BASE */
		{ 0x30u, 0u, 4u,  { 1u, 1u, 1u } },                                    /* DISPATCH */
		{ 0x31u, 0u, 4u,  { 0x3Fu, 0x3Fu, 0x1Fu } },                           /* BARRIER */
		{ 0x35u, 0u, 4u,  { 0x1000u, 0u, 2u } },                               /* WRITE_TIMESTAMP */
		{ 0x36u, 0u, 4u,  { 0x1000u, 0u, (1u << 25) } },                       /* BEGIN_QUERY */
		{ 0x37u, 0u, 4u,  { 0x1000u, 0u, (1u << 25) } },                       /* END_QUERY */
		{ 0x38u, 0u, 10u, { 0x3Fu, 0u, 0x3Fu, 0u, 0u, 0u, 0u, 0u, 0x80u } },   /* BARRIER2 */
		{ 0x3Cu, 0u, 5u,  { 0x1000u, 0u, 1u, 0u } },                           /* WRITE_MEM */
		{ 0x40u, 0u, 8u,  { 0x1000u, 0u, 0x2000u, 0u, 64u, 0u, 0u } },         /* COPY_BUFFER */
		{ 0x41u, 0u, 11u, { 0x1000u, 0u, 0x2000u, 0u, 256u, 256u, 0u, 0u, (8u << 16) | 8u, 0x20u } }, /* COPY_IMAGE */
		{ 0x42u, 0u, 12u, { 0x1000u, 0u, 0x2000u, 0u, 256u, 256u, 0u, (8u << 16) | 8u, 0u, (8u << 16) | 8u, 0x2020u } }, /* BLIT */
		{ 0x43u, 0u, 5u,  { 0x1000u, 0u, 64u, 0u } },                          /* FILL_BUFFER */
		{ 0x44u, 0u, 11u, { 0x1000u, 0u, 0x2000u, 0u, 256u, 256u, 0u, 0u, (8u << 16) | 8u, 0x20u | (2u << 10) } }, /* RESOLVE_IMAGE (4x) */
		{ 0x45u, 0u, 10u, { 0x1000u, 0u, 0x2000u, 0u, 256u, 256u, 0u, (8u << 16) | 8u, 0x20u } }, /* COPY_BUFFER_TO_IMAGE */
		{ 0x46u, 0u, 10u, { 0x1000u, 0u, 0x2000u, 0u, 256u, 256u, 0u, (8u << 16) | 8u, 0x20u } }, /* COPY_IMAGE_TO_BUFFER */
	};

	for (size_t i = 0; i < ARRAY_SIZE(fixed_ops); i++) {
		uint32_t pkt[32];
		memset(pkt, 0, sizeof(pkt));
		memcpy(&pkt[1], fixed_ops[i].payload, sizeof(fixed_ops[i].payload));

		/* Exact valid length MUST pass (returns 0). */
		pkt[0] = GHCI_MAKE_HEADER(fixed_ops[i].op,
					  fixed_ops[i].expected_len,
					  fixed_ops[i].flags);
		CHECK(ghci_validate_packets_ctx(&ctx, pkt,
						fixed_ops[i].expected_len,
						true) == 0,
		      "valid minimal packet must pass");

		/* Same payload short by 1 (when > 1) MUST return -EINVAL. */
		if (fixed_ops[i].expected_len > 1u) {
			uint32_t bad = fixed_ops[i].expected_len - 1u;
			pkt[0] = GHCI_MAKE_HEADER(fixed_ops[i].op, bad, fixed_ops[i].flags);
			CHECK(ghci_validate_packets_ctx(&ctx, pkt, bad, false) == -EINVAL,
			      "short length must return -EINVAL");
		}
		/* Same payload long by 1 MUST return -EINVAL. */
		{
			uint32_t bad = fixed_ops[i].expected_len + 1u;
			pkt[0] = GHCI_MAKE_HEADER(fixed_ops[i].op, bad, fixed_ops[i].flags);
			CHECK(ghci_validate_packets_ctx(&ctx, pkt, bad, false) == -EINVAL,
			      "long length must return -EINVAL");
		}
	}

	/* Variable-length 0x21 (BIND_VERTEX_BUFFERS): count=1 requires 6 dwords */
	{
		uint32_t vb_bad[7] = {
			GHCI_MAKE_HEADER(0x21u, 5u, 0u),
			(1u << 16) | 0u,
			0x1000u, 0u, 64u,
		};
		CHECK(ghci_validate_packets_ctx(&ctx, vb_bad, 5u, false) == -EINVAL,
		      "BIND_VERTEX_BUFFERS wrong length rejected");

		uint32_t vb_ok[6] = {
			GHCI_MAKE_HEADER(0x21u, 6u, 0u),
			(1u << 16) | 0u,
			0x1000u, 0u, 64u, 16u,
		};
		CHECK(ghci_validate_packets_ctx(&ctx, vb_ok, 6u, true) == 0,
		      "BIND_VERTEX_BUFFERS valid accepted");
	}

	/* Variable-length 0x2D (LOAD_CONST): count=2 requires 5 dwords */
	{
		uint32_t lc_bad[6] = {
			GHCI_MAKE_HEADER(0x2Du, 6u, 0u),
			0u, 2u, 1u, 2u, 3u,
		};
		CHECK(ghci_validate_packets_ctx(&ctx, lc_bad, 6u, false) == -EINVAL,
		      "LOAD_CONST wrong length rejected");
	}
}

static void test_privileged_and_unknown_rejected(void)
{
	struct ghci_validate_ctx ctx = make_v11_ctx();
	const uint32_t forbidden[] = {
		0x10u, 0x11u, 0x12u, 0x13u, 0x14u, 0x15u, 0x16u, 0x17u, 0x18u,
		0x32u, 0x33u, 0x34u, 0x39u, 0x3Au, 0x3Bu,
		0x50u, 0x51u, 0x52u, 0x53u, 0x54u, 0x55u, 0x56u, 0x57u, 0xFFu
	};

	for (size_t i = 0; i < ARRAY_SIZE(forbidden); i++) {
		uint32_t pkt[4] = { GHCI_MAKE_HEADER(forbidden[i], 4u, 0u), 0, 0, 0 };
		CHECK(ghci_validate_packets_ctx(&ctx, pkt, 4u, false) == -EPERM,
		      "privileged/unknown opcode must be rejected with -EPERM");
	}

	/* CMD_WRITE_TIMESTAMP with flags[0] == 1 (host PA) rejected */
	{
		uint32_t ts[4] = { GHCI_MAKE_HEADER(0x35u, 4u, 1u), 0x1000u, 0u, 2u };
		CHECK(ghci_validate_packets_ctx(&ctx, ts, 4u, true) == -EPERM,
		      "CMD_WRITE_TIMESTAMP HOST_PA rejected");
	}
}

static void test_flat_span_fw_vram_and_crossing(void)
{
	struct ghci_validate_ctx ctx = make_v11_ctx();

	/* CMD_WRITE_MEM targeting MEM_FW_VRAM (0xBF000000) -> -ERANGE */
	{
		uint32_t wm[5] = {
			GHCI_MAKE_HEADER(0x3Cu, 5u, 0u),
			0xBF000000u, 0u, 0xDEADBEEFu, 0u,
		};
		CHECK(ghci_validate_packets_ctx(&ctx, wm, 5u, true) == -ERANGE,
		      "CMD_WRITE_MEM into MEM_FW_VRAM rejected");

		/* Same packet in host RAM (0x1000) -> OK */
		wm[1] = 0x1000u;
		CHECK(ghci_validate_packets_ctx(&ctx, wm, 5u, true) == 0,
		      "CMD_WRITE_MEM into usable host RAM accepted");
	}

	/* CMD_WRITE_TIMESTAMP targeting MEM_FW_VRAM -> -ERANGE */
	{
		uint32_t ts[4] = {
			GHCI_MAKE_HEADER(0x35u, 4u, 0u),
			0xBF000008u, 0u, 2u,
		};
		CHECK(ghci_validate_packets_ctx(&ctx, ts, 4u, true) == -ERANGE,
		      "CMD_WRITE_TIMESTAMP into MEM_FW_VRAM rejected");
	}

	/* CMD_BIND_PIPELINE targeting MEM_FW_VRAM -> -ERANGE */
	{
		uint32_t bp[3] = {
			GHCI_MAKE_HEADER(0x20u, 3u, 0u),
			0xBF000040u, 0u,
		};
		CHECK(ghci_validate_packets_ctx(&ctx, bp, 3u, true) == -ERANGE,
		      "CMD_BIND_PIPELINE in MEM_FW_VRAM rejected");
	}

	/* CMD_COPY_BUFFER crossing host/VRAM boundary (0x7FFFF000 + 0x2000) -> -ERANGE */
	{
		uint32_t cb[8] = {
			GHCI_MAKE_HEADER(0x40u, 8u, 0u),
			0x7FFFF000u, 0u, 0x1000u, 0u, 0x2000u, 0u, 0u,
		};
		CHECK(ghci_validate_packets_ctx(&ctx, cb, 8u, true) == -ERANGE,
		      "CMD_COPY_BUFFER crossing host/VRAM boundary rejected");
	}

	/* CMD_BEGIN_QUERY targeting MEM_FW_VRAM -> -ERANGE */
	{
		uint32_t bq[4] = {
			GHCI_MAKE_HEADER(0x36u, 4u, 0u),
			0xBF000000u, 0u, 0u,
		};
		CHECK(ghci_validate_packets_ctx(&ctx, bq, 4u, true) == -ERANGE,
		      "CMD_BEGIN_QUERY into MEM_FW_VRAM rejected");
	}

	/* CMD_DRAW_INDIRECT count buffer targeting MEM_FW_VRAM -> -ERANGE */
	{
		uint32_t di[8] = {
			GHCI_MAKE_HEADER(0x29u, 8u, 2u),
			0x1000u, 0u, 0u, 1u, 16u, 0xBF000000u, 0u,
		};
		CHECK(ghci_validate_packets_ctx(&ctx, di, 8u, true) == -ERANGE,
		      "CMD_DRAW_INDIRECT count_buffer in MEM_FW_VRAM rejected");
	}

	/* CMD_COPY_IMAGE targeting MEM_FW_VRAM -> -ERANGE */
	{
		uint32_t ci[11] = {
			GHCI_MAKE_HEADER(0x41u, 11u, 0u),
			0x1000u, 0u, 0xBF000000u, 0u,
			256u, 256u, 0u, 0u, (16u << 16) | 16u, 0x20u,
		};
		CHECK(ghci_validate_packets_ctx(&ctx, ci, 11u, true) == -ERANGE,
		      "CMD_COPY_IMAGE dst in MEM_FW_VRAM rejected");
	}

	/* CMD_SET_DYNAMIC_STATE YCBCR_TABLE in MEM_FW_VRAM -> -ERANGE */
	{
		uint32_t ds[6] = {
			GHCI_MAKE_HEADER(0x26u, 6u, 0u),
			GHCI_DYNAMIC_STATE_YCBCR_TABLE,
			0xBF000000u, 0u, 0u, 0u,
		};
		CHECK(ghci_validate_packets_ctx(&ctx, ds, 6u, true) == -ERANGE,
		      "CMD_SET_DYNAMIC_STATE YCBCR_TABLE in MEM_FW_VRAM rejected");
	}
}

int main(void)
{
	test_wrong_lengths_all_opcodes();
	test_privileged_and_unknown_rejected();
	test_flat_span_fw_vram_and_crossing();

	if (failures) {
		fprintf(stderr, "test_ghci_validate: %d FAILURE(S)\n", failures);
		return 1;
	}
	printf("test_ghci_validate: ALL PASSED\n");
	return 0;
}
