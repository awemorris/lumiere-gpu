/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * Comprehensive GHCI 1.1 / v003 & GHCI 1.0 regression tests for WDDM2 KMD + UMD.
 */

#include "mock_dxgkrnl.h"
#include "ghci_pkt_emit.h"
#include "ghci_d3d12_device.h"

#include <stdio.h>
#include <string.h>

/* Declared in umd/vk/ghci_vk_entry.c */
extern uint32_t ghci_vk_api_version_for_adapter(const GhciUmdAdapterInfo *info);
extern void (*vk_icdGetInstanceProcAddr(void *instance, const char *pName))(void);

static void
test_v10_vs_v11_caps_and_fallback(void)
{
	MockDxgkrnl m10, m11;
	MockGhciHwConfig cfg;
	GhciUmdAdapterInfo umd10, umd11;

	/* 1. GHCI 1.0 (minor == 0) synthesized CAP2 fallback (§16.1). */
	memset(&cfg, 0, sizeof(cfg));
	cfg.ghci_minor = 0;
	cfg.cap_mmu = 1;
	cfg.max_sessions = 4;
	TEST_CHECK(mock_dxgkrnl_init(&m10, &cfg) == 0);
	TEST_CHECK(m10.adapter.is_v11 == 0);
	TEST_CHECK(m10.adapter.caps_dwords_count == GHCI_CAPS_STD_DWORDS);
	TEST_CHECK((m10.adapter.ext_cap_feature2 & GHCI_CAP2_MIRROR_CLAMP_TO_EDGE) != 0);
	TEST_CHECK((m10.adapter.ext_cap_feature2 & GHCI_CAP2_SUBGROUP_SIZE_CONTROL) != 0);
	TEST_CHECK((m10.adapter.ext_cap_feature2 & GHCI_CAP2_SYNC2) == 0);
	TEST_CHECK(m10.adapter.cap_sync2 == 0);
	TEST_CHECK(m10.adapter.max_viewports == 1u);
	TEST_CHECK(m10.adapter.max_fb_layers == 1u);
	ghci_hw_fill_umd_adapter_info(&m10.adapter, &umd10);
	TEST_CHECK(umd10.has_v11 == 0);
	TEST_CHECK(ghci_vk_api_version_for_adapter(&umd10) == ((1u << 22) | (2u << 12)));
	mock_dxgkrnl_fini(&m10);

	/* 2. GHCI 1.1 (minor == 1) Block v2 + Word 18 EXT_CAP_FEATURE2. */
	memset(&cfg, 0, sizeof(cfg));
	cfg.ghci_minor = 1;
	cfg.cap_mmu = 1;
	cfg.max_sessions = 4;
	cfg.ext_cap_feature2 = GHCI_CAP2_VK13_PROFILE |
			       GHCI_CAP2_SYNC2 |
			       GHCI_CAP2_DYNAMIC_RENDERING |
			       GHCI_CAP2_BUFFER_DEVICE_ADDRESS |
			       GHCI_CAP2_SAMPLER_YCBCR |
			       GHCI_CAP2_PROTECTED_MEMORY;
	TEST_CHECK(mock_dxgkrnl_init(&m11, &cfg) == 0);
	TEST_CHECK(m11.adapter.is_v11 == 1);
	TEST_CHECK(m11.adapter.caps_dwords_count == 798u);
	TEST_CHECK(m11.adapter.cap_sync2 == 1);
	TEST_CHECK(m11.adapter.cap_protected_mem == 1);
	TEST_CHECK(m11.adapter.max_viewports == 16u);
	TEST_CHECK(m11.adapter.max_fb_layers == 256u);
	ghci_hw_fill_umd_adapter_info(&m11.adapter, &umd11);
	TEST_CHECK(umd11.has_v11 == 1);
	TEST_CHECK(umd11.ghci_version == ((1u << 16) | 1u));
	TEST_CHECK(ghci_vk_api_version_for_adapter(&umd11) == ((1u << 22) | (3u << 12)));

	/* Check vkEnumerateInstanceVersion entrypoint reports Vulkan 1.3. */
	{
		typedef int32_t (*PFN_EnumInstVer)(uint32_t *);
		PFN_EnumInstVer fn = (PFN_EnumInstVer)(uintptr_t)
			vk_icdGetInstanceProcAddr(NULL, "vkEnumerateInstanceVersion");
		uint32_t ver = 0;

		TEST_CHECK(fn != NULL);
		TEST_CHECK(fn(&ver) == 0);
		TEST_CHECK(ver == ((1u << 22) | (3u << 12)));
	}
	mock_dxgkrnl_fini(&m11);
}

static void
test_attach_invariants_3_2_0(void)
{
	MockDxgkrnl m;
	MockGhciHwConfig cfg;

	/* Reject CAP_MMU && CAP_PROT. */
	memset(&cfg, 0, sizeof(cfg));
	cfg.ghci_minor = 1;
	cfg.cap_mmu = 1;
	cfg.cap_prot = 1;
	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) != 0);
	mock_dxgkrnl_fini(&m);

	/* Reject CAP_PROT && vram_size != 0. */
	memset(&cfg, 0, sizeof(cfg));
	cfg.ghci_minor = 1;
	cfg.cap_prot = 1;
	cfg.cap_mem = 1;
	cfg.has_custom_widths = 1;
	cfg.va_bits_enc = 2u; /* 32-bit */
	cfg.has_custom_mem = 1;
	cfg.host_limit = 0x80000000ULL;
	cfg.vram_base = 0x80000000ULL;
	cfg.vram_size = 0x10000000ULL;
	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) != 0);
	mock_dxgkrnl_fini(&m);

	/* Reject flat VRAM exceeding 2^max(VA_BITS, 32). */
	memset(&cfg, 0, sizeof(cfg));
	cfg.ghci_minor = 1;
	cfg.cap_mem = 1;
	cfg.has_custom_widths = 1;
	cfg.va_bits_enc = 2u; /* 32-bit */
	cfg.has_custom_mem = 1;
	cfg.host_limit = 0x80000000ULL;
	cfg.vram_base = 0x100000000ULL; /* 4 GiB -> > 2^32 */
	cfg.vram_size = 0x10000000ULL;
	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) != 0);
	mock_dxgkrnl_fini(&m);

	/* Reject PCIe VRAM_BASE < HOST_LIMIT. */
	memset(&cfg, 0, sizeof(cfg));
	cfg.ghci_minor = 1;
	cfg.cap_mem = 1;
	cfg.has_custom_widths = 1;
	cfg.va_bits_enc = 2u;
	cfg.has_custom_mem = 1;
	cfg.host_limit = 0x90000000ULL;
	cfg.vram_base = 0x80000000ULL;
	cfg.vram_size = 0x10000000ULL;
	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) != 0);
	mock_dxgkrnl_fini(&m);

	/* Reject PCIe HOST_LIMIT == 0 when VRAM present. */
	memset(&cfg, 0, sizeof(cfg));
	cfg.ghci_minor = 1;
	cfg.cap_mem = 1;
	cfg.has_custom_widths = 1;
	cfg.va_bits_enc = 2u;
	cfg.has_custom_mem = 1;
	cfg.host_limit = 0ULL;
	cfg.vram_base = 0x80000000ULL;
	cfg.vram_size = 0x10000000ULL;
	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) != 0);
	mock_dxgkrnl_fini(&m);

	/* Reject MEM_FW_VRAM outside VRAM bounds. */
	memset(&cfg, 0, sizeof(cfg));
	cfg.ghci_minor = 1;
	cfg.cap_mem = 1;
	cfg.has_custom_widths = 1;
	cfg.va_bits_enc = 2u;
	cfg.has_custom_mem = 1;
	cfg.host_limit = 0x80000000ULL;
	cfg.vram_base = 0x80000000ULL;
	cfg.vram_size = 0x10000000ULL;
	cfg.fw_vram_base = 0x8F800000ULL;
	cfg.fw_vram_size = 0x01000000ULL; /* overflows 0x90000000 */
	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) != 0);
	mock_dxgkrnl_fini(&m);

	/* Reject unaligned MEM_VRAM_BASE. */
	memset(&cfg, 0, sizeof(cfg));
	cfg.ghci_minor = 1;
	cfg.cap_mem = 1;
	cfg.has_custom_widths = 1;
	cfg.va_bits_enc = 2u;
	cfg.has_custom_mem = 1;
	cfg.host_limit = 0x80000000ULL;
	cfg.vram_base = 0x80000040ULL;
	cfg.vram_size = 0x10000000ULL;
	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) != 0);
	mock_dxgkrnl_fini(&m);

	/* Reject HOST_LIMIT > 2^PA_BITS (PA_BITS = 40 -> 0x10000000000). */
	memset(&cfg, 0, sizeof(cfg));
	cfg.ghci_minor = 1;
	cfg.cap_mem = 1;
	cfg.has_custom_widths = 1;
	cfg.va_bits_enc = 10u;
	cfg.pa_bits_enc = 0u; /* 40-bit */
	cfg.has_custom_mem = 1;
	cfg.host_limit = 0x10100000000ULL;
	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) != 0);
	/* W-33: Duplicate ghci_hw_fini() must be a safe idempotent no-op. */
	ghci_hw_fini(&m.adapter);
	mock_dxgkrnl_fini(&m);
}

static void
test_flat_physical_local_vram_and_validator(void)
{
	MockDxgkrnl m;
	MockGhciHwConfig cfg;
	GHCI_SEGMENT_DESC segs[2];
	uint32_t seg_count;
	uint32_t buf[32];
	GhciPktWriter w;

	/* Valid flat-physical + local-VRAM mode (CAP_MMU==0 && CAP_PROT==0). */
	memset(&cfg, 0, sizeof(cfg));
	cfg.ghci_minor = 1;
	cfg.cap_mem = 1;
	cfg.cap_blt = 1;
	cfg.has_custom_widths = 1;
	cfg.va_bits_enc = 2u; /* 32-bit flat */
	cfg.has_custom_mem = 1;
	cfg.host_limit = 0x80000000ULL;
	cfg.vram_base = 0x80000000ULL;
	cfg.vram_size = 0x10000000ULL;     /* [0x80000000, 0x90000000) */
	cfg.fw_vram_base = 0x80000000ULL;
	cfg.fw_vram_size = 0x01000000ULL;  /* [0x80000000, 0x81000000) reserved */
	cfg.ext_cap_feature2 = GHCI_CAP2_VK13_PROFILE | GHCI_CAP2_SYNC2 |
			       GHCI_CAP2_SAMPLER_YCBCR;

	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) == 0);
	TEST_CHECK(ghci_adapter_is_flat_vram(&m.adapter) == 1);
	TEST_CHECK(ghci_adapter_has_sessions(&m.adapter) == 0);
	TEST_CHECK(m.adapter.session_mgr == NULL);

	/* Verify VidMm segments expose Host aperture + usable VRAM excluding MEM_FW_VRAM. */
	seg_count = ghci_vidmm_get_segments(&m.adapter, segs, 2u);
	TEST_CHECK(seg_count == 2u);
	TEST_CHECK(segs[1].base_pa == 0x81000000ULL);
	TEST_CHECK(segs[1].size_bytes == 0x0F000000ULL);

	/* Flat+VRAM skips CMD_VM_MAP in update_page_table. */
	TEST_CHECK(ghci_vidmm_update_page_table(&m.adapter, NULL, 0x81000000ULL,
					    0x81000000ULL, 4096u,
					    GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE, 1) == STATUS_SUCCESS);
	TEST_CHECK(m.hw.cnt_vm_map == 0);

	/* Direct byte-granular host -> usable VRAM paging copy succeeds. */
	TEST_CHECK(ghci_vidmm_paging_transfer(&m.adapter, 0x100000ULL, 0x81000000ULL, 13u) == STATUS_SUCCESS);
	TEST_CHECK(m.hw.cnt_copy_buffer == 1u);

	/* Paging copy touching MEM_FW_VRAM or crossing host/VRAM boundary is rejected. */
	TEST_CHECK(ghci_vidmm_paging_transfer(&m.adapter, 0x100000ULL, 0x80000000ULL, 64u) == STATUS_ACCESS_VIOLATION);
	TEST_CHECK(ghci_vidmm_paging_transfer(&m.adapter, 0x7FFFFF00ULL, 0x81000000ULL, 0x200u) == STATUS_ACCESS_VIOLATION);
	TEST_CHECK(ghci_vidmm_paging_transfer(&m.adapter, 0x100000ULL, 0x8FFFFF00ULL, 0x200u) == STATUS_ACCESS_VIOLATION);

	/* Flat validator: accept GHCI 1.1 CMD_DISPATCH_BASE & CMD_BARRIER2 & EDS1/EDS2. */
	ghci_pkt_writer_init(&w, buf, 32u);
	TEST_CHECK(ghci_pkt_emit_dispatch_base(&w, 1u, 2u, 0u, 4u, 4u, 1u) == 0);
	TEST_CHECK(ghci_pkt_emit_barrier2(&w, GHCI_STAGE2_COPY, GHCI_STAGE2_CS,
				      GHCI_ACCESS2_TRANSFER_WRITE,
				      GHCI_ACCESS2_SHADER_STORAGE_READ,
				      GHCI_BARRIER2_FLAG_AUTO_CACHE_OPS) == 0);
	TEST_CHECK(ghci_pkt_emit_set_dynamic_state(&w, GHCI_DYNAMIC_STATE_VERTEX_STRIDE, 0u, 64u, 0u, 0u) == 0);
	TEST_CHECK(ghci_validate_flat_packets_ex(&m.adapter, buf, w.used_dwords) == STATUS_SUCCESS);

	/* Reject CMD_DISPATCH_BASE overflow (base + count > 65535). */
	ghci_pkt_writer_init(&w, buf, 32u);
	TEST_CHECK(ghci_pkt_emit_dispatch_base(&w, 65530u, 0u, 0u, 10u, 1u, 1u) == 0);
	TEST_CHECK(ghci_validate_flat_packets_ex(&m.adapter, buf, w.used_dwords) == STATUS_INVALID_PARAMETER);

	/* Reject CMD_BARRIER2 reserved stage bit 9. */
	ghci_pkt_writer_init(&w, buf, 32u);
	TEST_CHECK(ghci_pkt_emit_barrier2(&w, GHCI_STAGE2_RESERVED_BIT9, GHCI_STAGE2_CS, 0, 0, 0) == 0);
	TEST_CHECK(ghci_validate_flat_packets_ex(&m.adapter, buf, w.used_dwords) == STATUS_INVALID_PARAMETER);

	/* Reject CMD_SET_DYNAMIC_STATE vertex stride > 4095. */
	ghci_pkt_writer_init(&w, buf, 32u);
	TEST_CHECK(ghci_pkt_emit_set_dynamic_state(&w, GHCI_DYNAMIC_STATE_VERTEX_STRIDE, 0u, 4096u, 0u, 0u) == 0);
	TEST_CHECK(ghci_validate_flat_packets_ex(&m.adapter, buf, w.used_dwords) == STATUS_INVALID_PARAMETER);

	/* Reject CMD_COPY_BUFFER overlapping MEM_FW_VRAM in flat stream. */
	ghci_pkt_writer_init(&w, buf, 32u);
	TEST_CHECK(ghci_pkt_emit_copy_buffer(&w, 0x100000ULL, 0x80FFFF00ULL, 0x200u, 0u, 0u) == 0);
	TEST_CHECK(ghci_validate_flat_packets_ex(&m.adapter, buf, w.used_dwords) == STATUS_ACCESS_VIOLATION);

	/* Verify GHCI 1.0 rejects CMD_DISPATCH_BASE, CMD_BARRIER2, and BARRIER INVAL_L2. */
	m.adapter.is_v11 = 0;
	ghci_pkt_writer_init(&w, buf, 32u);
	TEST_CHECK(ghci_pkt_emit_dispatch_base(&w, 0u, 0u, 0u, 1u, 1u, 1u) == 0);
	TEST_CHECK(ghci_validate_flat_packets_ex(&m.adapter, buf, w.used_dwords) == STATUS_PRIVILEGE_NOT_HELD);

	ghci_pkt_writer_init(&w, buf, 32u);
	TEST_CHECK(ghci_pkt_emit_barrier(&w, GHCI_STAGE_BLT, GHCI_STAGE_CS, GHCI_BARRIER_FLAG_INVAL_L2) == 0);
	TEST_CHECK(ghci_validate_flat_packets_ex(&m.adapter, buf, w.used_dwords) == STATUS_INVALID_PARAMETER);

	/* W-33: Duplicate ghci_hw_fini() must be a safe idempotent no-op. */
	ghci_hw_fini(&m.adapter);
	mock_dxgkrnl_fini(&m);
}

static void
test_protected_sessions_and_multi_dc_display(void)
{
	MockDxgkrnl m;
	MockGhciHwConfig cfg;
	GHCI_PROCESS_VM *pvm = NULL;
	GhciDisplayModeDesc mode_4k;

	memset(&cfg, 0, sizeof(cfg));
	cfg.ghci_minor = 1;
	cfg.cap_mmu = 1;
	cfg.cap_mem = 1;
	cfg.cap_disp = 1;
	cfg.max_sessions = 4;
	cfg.display_count = 3;
	cfg.tmds_scramble = 0; /* initially disabled */
	cfg.pclk_min_khz = 25000u;
	cfg.pclk_max_khz = 600000u;
	cfg.l2_kb = 64u;
	cfg.ext_cap_feature2 = GHCI_CAP2_VK13_PROFILE |
			       GHCI_CAP2_SYNC2 |
			       GHCI_CAP2_PROTECTED_MEMORY |
			       GHCI_CAP2_DISP_PROTECTED;
	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) == 0);

	/* Protected session creation + VRAM-only protected mapping check (§11.6). */
	TEST_CHECK(ghci_vm_create_ex(&m.adapter, 0, 1, &pvm) == STATUS_SUCCESS);
	TEST_CHECK(ghci_acquire_hw_session(&m.adapter, pvm) == STATUS_SUCCESS);
	TEST_CHECK((m.hw.last_session_open_flags & GHCI_SESSION_FLAG_PROTECTED) != 0);

	/* Protected mapping in usable VRAM succeeds; overlapping remap replaces cleanly (W-19);
	 * host or MEM_FW_VRAM fails. */
	TEST_CHECK(ghci_vm_map_range(&m.adapter, pvm, 0x200000ULL, 0x1000000000ULL, 4096u,
				 GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE | GHCI_VM_FLAG_PROTECTED) == STATUS_SUCCESS);
	TEST_CHECK((m.hw.last_vm_map_flags & GHCI_VM_FLAG_PROTECTED) != 0);
	TEST_CHECK(pvm->vma_count == 1u);
	TEST_CHECK(ghci_vm_map_range(&m.adapter, pvm, 0x200000ULL, 0x1000001000ULL, 4096u,
				 GHCI_VM_FLAG_READ | GHCI_VM_FLAG_PROTECTED) == STATUS_SUCCESS);
	TEST_CHECK(pvm->vma_count == 1u);
	{
		uint64_t rpa = 0;
		TEST_CHECK(ghci_vm_resolve_pa(pvm, 0x200000ULL, &rpa) == STATUS_SUCCESS);
		TEST_CHECK(rpa == 0x1000001000ULL);
	}
	TEST_CHECK(ghci_vm_map_range(&m.adapter, pvm, 0x210000ULL, 0x100000ULL, 4096u,
				 GHCI_VM_FLAG_READ | GHCI_VM_FLAG_PROTECTED) == STATUS_ACCESS_VIOLATION);
	TEST_CHECK(ghci_vm_map_range(&m.adapter, pvm, 0x220000ULL, 0x100F000000ULL, 4096u,
				 GHCI_VM_FLAG_READ | GHCI_VM_FLAG_PROTECTED) == STATUS_ACCESS_VIOLATION);
	ghci_vm_destroy(&m.adapter, pvm);

	/* Multi-DC display checks (3 DCs: 0, 1, 2). */
	TEST_CHECK(m.adapter.disp->display_count == 3u);
	TEST_CHECK(m.hw.cnt_disp_event_setup == 3u);

	/* Free HDMI 4K60 timing (594 MHz > 340 MHz) rejected without TMDS_SCRAMBLE. */
	memset(&mode_4k, 0, sizeof(mode_4k));
	mode_4k.struct_bytes = sizeof(mode_4k);
	mode_4k.pixel_clock_khz = 594000u;
	mode_4k.hactive = 3840u;
	mode_4k.hsync_start = 3888u;
	mode_4k.hsync_end = 3920u;
	mode_4k.htotal = 4000u;
	mode_4k.vactive = 2160u;
	mode_4k.vsync_start = 2168u;
	mode_4k.vsync_end = 2178u;
	mode_4k.vtotal = 2222u;
	TEST_CHECK(ghci_disp_validate_mode(&m.adapter, &mode_4k) == STATUS_NOT_SUPPORTED);

	/* Enable TMDS_SCRAMBLE and verify 4K60 commits cleanly on DC 2 with SCDC I2C write (W-13). */
	m.adapter.disp->tmds_scramble = 1u;
	TEST_CHECK(ghci_disp_validate_mode(&m.adapter, &mode_4k) == STATUS_SUCCESS);
	TEST_CHECK(ghci_disp_commit_mode(&m.adapter, 2u, &mode_4k, 0x1000000000ULL,
				     3840u * 4u, GHCI_FMT_B8G8R8A8_UNORM) == STATUS_SUCCESS);
	TEST_CHECK(m.hw.disp_dc_enabled[2] == 1u);
	TEST_CHECK(m.hw.cnt_scdc_writes == 1u);
	TEST_CHECK(m.hw.last_scdc_val == 0x03u);

	/* W-15: Reset queries display state before re-enabling event rings. */
	TEST_CHECK(NT_SUCCESS(ghci_hw_reset_and_reinit(&m.adapter)));
	TEST_CHECK(m.hw.cnt_disp_query_state >= 3u);

	/* Re-enable DC 2 after reset so event polling checks work. */
	TEST_CHECK(ghci_disp_commit_mode(&m.adapter, 2u, &mode_4k, 0x1000000000ULL,
				     3840u * 4u, GHCI_FMT_B8G8R8A8_UNORM) == STATUS_SUCCESS);

	/* Reject invalid display_id >= display_count. */
	TEST_CHECK(ghci_disp_flip(&m.adapter, 3u, 0x1000000000ULL, 3840u * 4u,
			      GHCI_FMT_B8G8R8A8_UNORM, 1u) == STATUS_INVALID_PARAMETER);

	/* Pre-flip FLUSH_L2 barrier emitted when l2_kb > 0. */
	{
		uint64_t before_bar = m.hw.cnt_barrier;
		TEST_CHECK(ghci_disp_flip(&m.adapter, 1u, 0x1000000000ULL, 3840u * 4u,
				      GHCI_FMT_B8G8R8A8_UNORM, 1u) == STATUS_SUCCESS);
		TEST_CHECK(m.hw.cnt_barrier == before_bar + 1u);
	}

	/* Inject VSync on DC 2 and GHCI_DISP_ERR_PROTECTED_SCANOUT on DC 1. */
	mock_ghci_hw_inject_disp_event(&m.hw, 2u, GHCI_DISP_EVENT_VSYNC, 0u);
	mock_ghci_hw_inject_disp_event(&m.hw, 1u, GHCI_DISP_EVENT_DISP_ERROR,
				       GHCI_DISP_ERR_PROTECTED_SCANOUT);
	ghci_disp_poll_events(&m.adapter);
	TEST_CHECK(m.vsync_events == 1u);
	TEST_CHECK(m.adapter.disp->dc[1].protected_scanout_errors == 1u);

	/* W-33: Duplicate ghci_hw_fini() must be a safe idempotent no-op. */
	ghci_hw_fini(&m.adapter);
	mock_dxgkrnl_fini(&m);
}

static void
test_umd_d3d12_v11_vs_v10_lowering(void)
{
	GhciUmdAdapterInfo info;
	GhciD3dAdapter *adp = NULL;
	GhciD3d12Device *dev = NULL;
	GhciD3d12CmdList *cl = NULL;

	/* 1. GHCI 1.1 with CAP2_SYNC2 -> native CMD_DISPATCH_BASE & CMD_BARRIER2. */
	memset(&info, 0, sizeof(info));
	info.magic = GHCI_UMD_IFACE_MAGIC;
	info.version = GHCI_UMD_IFACE_VERSION;
	info.has_v11 = 1u;
	info.ext_cap_feature2 = GHCI_CAP2_VK13_PROFILE | GHCI_CAP2_SYNC2;
	TEST_CHECK(ghci_d3d12_open_adapter(&info, &adp) == 0);
	TEST_CHECK(ghci_d3d12_device_create(adp, &dev) == 0);
	TEST_CHECK(dev->feature_level == 0xC000u);
	TEST_CHECK(ghci_d3d12_cmdlist_create(dev, 64u, &cl) == 0);
	TEST_CHECK(ghci_d3d12_cmdlist_dispatch_base(cl, 2u, 1u, 0u, 8u, 4u, 1u) == 0);
	TEST_CHECK(GHCI_HEADER_OPCODE(cl->storage[0]) == GHCI_CMD_DISPATCH_BASE);
	/* W-34: base + count > 65535 must be rejected. */
	TEST_CHECK(ghci_d3d12_cmdlist_dispatch_base(cl, 65530u, 0u, 0u, 10u, 1u, 1u) == -1);
	TEST_CHECK(ghci_d3d12_cmdlist_barrier2(cl, GHCI_STAGE2_COPY, GHCI_STAGE2_CS,
					   GHCI_ACCESS2_TRANSFER_WRITE,
					   GHCI_ACCESS2_SHADER_STORAGE_READ, 0u) == 0);
	TEST_CHECK(GHCI_HEADER_OPCODE(cl->storage[7]) == GHCI_CMD_BARRIER2);
	/* W-34: YCBCR_TABLE dynamic state requires CAP2_SAMPLER_YCBCR; unknown IDs fail. */
	TEST_CHECK(ghci_d3d12_cmdlist_set_dynamic_state(cl, GHCI_DYNAMIC_STATE_YCBCR_TABLE, 0u, 0u, 0u, 0u) == -1);
	TEST_CHECK(ghci_d3d12_cmdlist_set_dynamic_state(cl, 0x99u, 0u, 0u, 0u, 0u) == -1);
	TEST_CHECK(ghci_d3d12_cmdlist_set_dynamic_state(cl, GHCI_DYNAMIC_STATE_DEPTH_EXT, 1u, 1u, 0u, 0u) == 0);
	TEST_CHECK(ghci_d3d12_cmdlist_close(cl) == 0);
	ghci_d3d12_cmdlist_destroy(cl);
	ghci_d3d12_device_destroy(dev);
	ghci_d3d12_close_adapter(adp);

	/* 2. GHCI 1.0 -> lowers BARRIER2 to CMD_BARRIER, DISPATCH_BASE(0) to CMD_DISPATCH. */
	memset(&info, 0, sizeof(info));
	info.magic = GHCI_UMD_IFACE_MAGIC;
	info.version = GHCI_UMD_IFACE_VERSION;
	info.has_v11 = 0u;
	TEST_CHECK(ghci_d3d12_open_adapter(&info, &adp) == 0);
	TEST_CHECK(ghci_d3d12_device_create(adp, &dev) == 0);
	TEST_CHECK(dev->feature_level == 0xB000u);
	TEST_CHECK(ghci_d3d12_cmdlist_create(dev, 64u, &cl) == 0);
	TEST_CHECK(ghci_d3d12_cmdlist_dispatch_base(cl, 1u, 0u, 0u, 4u, 1u, 1u) == -1);
	TEST_CHECK(ghci_d3d12_cmdlist_dispatch_base(cl, 0u, 0u, 0u, 4u, 1u, 1u) == 0);
	TEST_CHECK(GHCI_HEADER_OPCODE(cl->storage[0]) == GHCI_CMD_DISPATCH);
	TEST_CHECK(ghci_d3d12_cmdlist_barrier2(cl, GHCI_STAGE2_COPY, GHCI_STAGE2_CS,
					   GHCI_ACCESS2_TRANSFER_WRITE,
					   GHCI_ACCESS2_SHADER_STORAGE_READ, 0u) == 0);
	TEST_CHECK(GHCI_HEADER_OPCODE(cl->storage[4]) == GHCI_CMD_BARRIER);
	TEST_CHECK(ghci_d3d12_cmdlist_set_dynamic_state(cl, GHCI_DYNAMIC_STATE_DEPTH_EXT, 1u, 1u, 0u, 0u) == -1);
	ghci_d3d12_cmdlist_destroy(cl);
	ghci_d3d12_device_destroy(dev);
	ghci_d3d12_close_adapter(adp);
}

static void
test_wave_a_bringup_fixes(void)
{
	MockDxgkrnl m;
	MockGhciHwConfig cfg;
	GHCI_PROCESS_VM *vm = NULL;
	GHCI_DEVICE dev;
	GHCI_CONTEXT ctx;
	GHCI_SEGMENT_DESC segs[2];
	uint32_t seg_count;
	uint8_t edid[128];
	GhciDisplayModeDesc modes[4];
	uint32_t mode_count = 0;

	/* W-01: Capability block magic "GCAP" and forward-compatible block version 3 (>= 1). */
	memset(&cfg, 0, sizeof(cfg));
	cfg.ghci_minor = 1;
	cfg.cap_mmu = 1;
	cfg.max_sessions = 4;
	cfg.force_cap_block_ver = 3u;
	cfg.l2_kb = 128u;
	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) == 0);
	TEST_CHECK(m.adapter.caps_dwords[GHCI_CAP_WORD_BLOCK_ID] == 0x50414347u);
	TEST_CHECK((m.adapter.caps_dwords[GHCI_CAP_WORD_BLOCK_INFO] & 0xFFFFu) == 3u);
	/* W-24: L2 size read from Word 12 MEM_CACHE_CFG, not DEVICE_CAPS[15:8] (PHYS_LANES=32). */
	TEST_CHECK(m.adapter.l2_kb == 128u);
	mock_dxgkrnl_fini(&m);

	/* W-02: STATUS_IO_TIMEOUT fails NT_SUCCESS on stalled reset and stalled ring. */
	memset(&cfg, 0, sizeof(cfg));
	cfg.ghci_minor = 1;
	cfg.stall_reset = 1;
	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) != 0);
	mock_dxgkrnl_fini(&m);

	memset(&cfg, 0, sizeof(cfg));
	cfg.ghci_minor = 1;
	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) == 0);
	m.hw.cfg.stall_ring = 1;
	{
		NTSTATUS tst = ghci_ring_emit_fence_and_wait(&m.adapter, NULL);
		TEST_CHECK(!NT_SUCCESS(tst));
		TEST_CHECK(tst == STATUS_IO_TIMEOUT);
	}
	m.hw.cfg.stall_ring = 0;
	mock_dxgkrnl_fini(&m);

	/* W-03: CPFW start at attach AND after reset when BOOT_CAPS[4] == 1 (§4.3). */
	memset(&cfg, 0, sizeof(cfg));
	cfg.ghci_minor = 1;
	cfg.cap_mmu = 1;
	cfg.cap_boot_cpfw = 1;
	cfg.max_sessions = 4;
	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) == 0);
	TEST_CHECK(m.hw.cpfw_running == 1u);
	TEST_CHECK(m.hw.cpfw_start_count == 1u);
	TEST_CHECK(m.hw.mmu_enabled == 1u);
	TEST_CHECK(NT_SUCCESS(ghci_hw_reset_and_reinit(&m.adapter)));
	TEST_CHECK(m.hw.cpfw_running == 1u);
	TEST_CHECK(m.hw.cpfw_start_count == 2u);
	TEST_CHECK(m.hw.mmu_enabled == 1u);
	mock_dxgkrnl_fini(&m);

	/* W-03 error cases: missing CPFW image (READY==0) and CPFW start hang fail attach. */
	memset(&cfg, 0, sizeof(cfg));
	cfg.ghci_minor = 1;
	cfg.cap_boot_cpfw = 1;
	cfg.cpfw_no_image = 1;
	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) != 0);
	mock_dxgkrnl_fini(&m);

	memset(&cfg, 0, sizeof(cfg));
	cfg.ghci_minor = 1;
	cfg.cap_boot_cpfw = 1;
	cfg.cpfw_hang = 1;
	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) != 0);
	mock_dxgkrnl_fini(&m);

	/* W-04 + W-07: MMU + discrete VRAM places all PTs in VRAM carveout and maps Session 0 for paging. */
	memset(&cfg, 0, sizeof(cfg));
	cfg.ghci_minor = 1;
	cfg.cap_mmu = 1;
	cfg.cap_mem = 1;
	cfg.cap_blt = 1;
	cfg.cap_boot_cpfw = 1;
	cfg.max_sessions = 4;
	cfg.force_need_pt_mem_once = 1;
	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) == 0);
	TEST_CHECK(m.adapter.session0_pt.is_vram == 1u);
	TEST_CHECK(m.adapter.session0_pt.cpu_va == NULL);
	TEST_CHECK(m.adapter.session0_pt.dma_pa >= m.adapter.vram_pt_pool_base);
	TEST_CHECK(m.adapter.session0_pt.dma_pa < m.adapter.vram_pt_pool_base + m.adapter.vram_pt_pool_size);
	seg_count = ghci_vidmm_get_segments(&m.adapter, segs, 2u);
	TEST_CHECK(seg_count == 2u);
	TEST_CHECK(segs[1].base_pa + segs[1].size_bytes <= m.adapter.vram_pt_pool_base);

	/* Session open + NEED_PT_MEM intermediate PT must also land in VRAM carveout. */
	TEST_CHECK(NT_SUCCESS(ghci_vm_create(&m.adapter, 0, &vm)));
	TEST_CHECK(NT_SUCCESS(ghci_acquire_hw_session(&m.adapter, vm)));
	TEST_CHECK(vm->init_pt.is_vram == 1u);
	TEST_CHECK(vm->init_pt.cpu_va == NULL);
	TEST_CHECK(NT_SUCCESS(ghci_vm_map_range(&m.adapter, vm, 0x200000ULL, 0x1000000000ULL,
						4096u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE)));
	TEST_CHECK(vm->pt_allocs != NULL);
	TEST_CHECK(vm->pt_allocs->buf.is_vram == 1u);
	TEST_CHECK(vm->pt_allocs->buf.cpu_va == NULL);
	TEST_CHECK(m.hw.illegal_session_packet_seen == 0);

	/* W-07: MMU paging transfer maps Session 0 windows before CMD_COPY_BUFFER and unmaps after. */
	{
		uint64_t vm_maps_before = m.hw.cnt_vm_map;
		uint64_t vm_unmaps_before = m.hw.cnt_vm_unmap;
		TEST_CHECK(ghci_vidmm_paging_transfer(&m.adapter,
						      0x100000ULL,
						      0x1000000000ULL,
						      128u) == STATUS_SUCCESS);
		TEST_CHECK(m.hw.cnt_copy_buffer == 1u);
		TEST_CHECK(m.hw.cnt_vm_map >= vm_maps_before + 2u);
		TEST_CHECK(m.hw.cnt_vm_unmap >= vm_unmaps_before + 2u);
		TEST_CHECK(m.hw.illegal_session_packet_seen == 0);
		/* Reject transfer into MEM_FW_VRAM or KMD PT pool even in MMU mode. */
		TEST_CHECK(ghci_vidmm_paging_transfer(&m.adapter,
						      0x100000ULL,
						      m.adapter.fw_vram_base,
						      64u) == STATUS_ACCESS_VIOLATION);
		TEST_CHECK(ghci_vidmm_paging_transfer(&m.adapter,
						      0x100000ULL,
						      m.adapter.vram_pt_pool_base,
						      64u) == STATUS_ACCESS_VIOLATION);
	}
	ghci_vm_destroy(&m.adapter, vm);
	mock_dxgkrnl_fini(&m);

	/* W-06: CAP_SECONDARY_RING == 0 (ATG1 v003 default): refuse virtual secondary, allow inline. */
	memset(&cfg, 0, sizeof(cfg));
	cfg.ghci_minor = 1;
	cfg.cap_mmu = 1;
	cfg.cap_mem = 1;
	cfg.cap_boot_cpfw = 1;
	cfg.disable_secondary_ring = 1;
	cfg.max_sessions = 4;
	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) == 0);
	TEST_CHECK(m.adapter.cap_secondary_ring == 0u);
	TEST_CHECK(NT_SUCCESS(ghci_vm_create(&m.adapter, 0, &vm)));
	dev.adapter = &m.adapter;
	dev.vm = vm;
	ctx.device = &dev;
	ctx.node_ordinal = 0;
	ctx.invalidated = 0;
	TEST_CHECK(ghci_submit_virtual(&ctx, 0x200000ULL, 16u, 0, 1u) == STATUS_NOT_SUPPORTED);
	TEST_CHECK(m.hw.cnt_exec == 0u);
	TEST_CHECK(m.hw.illegal_session_packet_seen == 0u);
	{
		uint32_t inline_pkts[4] = {
			GHCI_MAKE_HEADER(GHCI_CMD_BARRIER, 4u, 0u),
			GHCI_STAGE_CS, GHCI_STAGE_CS, 0u
		};
		TEST_CHECK(ghci_submit_virtual_inline(&ctx, inline_pkts, 4u, 0, 2u) == STATUS_SUCCESS);
		TEST_CHECK(m.hw.cnt_barrier == 1u);
		TEST_CHECK(m.hw.illegal_session_packet_seen == 0u);
	}
	ghci_vm_destroy(&m.adapter, vm);
	mock_dxgkrnl_fini(&m);

	/* W-12: Asynchronous DSQ completion wait (ring fence completes BEFORE DSQ finishes). */
	memset(&cfg, 0, sizeof(cfg));
	cfg.ghci_minor = 1;
	cfg.cap_mem = 1;
	cfg.cap_disp = 1;
	cfg.cap_boot_cpfw = 1;
	cfg.async_dsq_delay = 10u;
	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) == 0);
	TEST_CHECK(m.hw.dsq_deferred_completed >= 1u);
	TEST_CHECK(m.adapter.disp->dc[0].setup_next_seq == 1u);
	TEST_CHECK(ghci_disp_read_edid(&m.adapter, 0, edid) == STATUS_SUCCESS);
	TEST_CHECK(ghci_disp_verify_edid_checksum(edid) == 1u);
	TEST_CHECK(ghci_disp_query_modes(&m.adapter, 0, modes, 4u, &mode_count) == STATUS_SUCCESS);
	TEST_CHECK(mode_count == 1u);
	/* Commit mode twice: second commit must disable first so SET_MODE succeeds (§13.2 l.3493). */
	TEST_CHECK(ghci_disp_commit_mode(&m.adapter, 0, &modes[0], 0x1000000000ULL,
					 1920u * 4u, GHCI_FMT_B8G8R8A8_UNORM) == STATUS_SUCCESS);
	TEST_CHECK(ghci_disp_commit_mode(&m.adapter, 0, &modes[0], 0x1000000000ULL,
					 1920u * 4u, GHCI_FMT_B8G8R8A8_UNORM) == STATUS_SUCCESS);
	TEST_CHECK(m.hw.disp_dc_enabled[0] == 1u);
	TEST_CHECK(m.alloc_max_pa_violations == 0u);
	/* W-33: Duplicate ghci_hw_fini() must be a safe idempotent no-op. */
	ghci_hw_fini(&m.adapter);
	mock_dxgkrnl_fini(&m);
}

static void
test_wave_b_and_v6_regressions(void)
{
	MockDxgkrnl m;
	MockGhciHwConfig cfg;
	GHCI_PROCESS_VM *vm = NULL;
	GHCI_PROCESS_VM *vm2 = NULL;
	GHCI_DEVICE dev;
	GHCI_CONTEXT ctx;
	GhciUmdAdapterInfo umd_info;
	GhciDisplayModeDesc mode_ok, mode_bad;
	uint32_t i;

	/* 1. W-08 + W-18 + W-38 + W-43: PT reclaim on unmap, NEED_BUF retry, repeated paging. */
	memset(&cfg, 0, sizeof(cfg));
	cfg.ghci_minor = 1;
	cfg.cap_mmu = 1;
	cfg.cap_mem = 1;
	cfg.cap_blt = 1;
	cfg.cap_boot_cpfw = 1;
	cfg.max_sessions = 4;
	cfg.always_need_pt_mem = 1;
	cfg.force_unmap_need_buf_once = 1;
	cfg.ext_cap_feature2 = GHCI_CAP2_PROTECTED_MEMORY;
	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) == 0);
	TEST_CHECK(m.alloc_max_pa_violations == 0u);
	TEST_CHECK(m.alloc_count > 0u);
	/* W-08: verify GHCI_VM_FLAG_PROTECTED == bit 5 and reserved bits rejected. */
	TEST_CHECK(GHCI_VM_FLAG_PROTECTED == (1u << 5));
	TEST_CHECK(NT_SUCCESS(ghci_vm_create_ex(&m.adapter, 0, 1u, &vm)));
	TEST_CHECK(NT_SUCCESS(ghci_acquire_hw_session(&m.adapter, vm)));
	TEST_CHECK(ghci_vm_map_range(&m.adapter, vm, 0x200000ULL, 0x1000000000ULL,
				     4096u, GHCI_VM_FLAG_READ | (1u << 6)) == STATUS_INVALID_PARAMETER);
	TEST_CHECK(NT_SUCCESS(ghci_vm_map_range(&m.adapter, vm, 0x200000ULL, 0x1000000000ULL,
						4096u, GHCI_VM_FLAG_READ | GHCI_VM_FLAG_PROTECTED)));
	TEST_CHECK(m.hw.illegal_session_packet_seen == 0u);

	/* W-18 + W-38: client unmap handles NEED_BUF and returns freed PT page to pool. */
	TEST_CHECK(vm->pt_allocs != NULL);
	TEST_CHECK(NT_SUCCESS(ghci_vm_unmap_range(&m.adapter, vm, 0x200000ULL, 4096u)));
	TEST_CHECK(m.hw.unmap_need_buf_injected == 1u);
	TEST_CHECK(vm->pt_allocs == NULL);

	/* W-38: 40 repeated MMU paging transfers (80 map/unmap pairs) must NOT leak PT pool! */
	{
		uint32_t owned_before = m.hw.owned_pt_count;
		for (i = 0; i < 40u; i++) {
			TEST_CHECK(ghci_vidmm_paging_transfer(&m.adapter,
							      0x100000ULL + i * 64u,
							      0x1000000000ULL + i * 64u,
							      128u) == STATUS_SUCCESS);
		}
		TEST_CHECK(m.hw.owned_pt_count == owned_before);
		TEST_CHECK(m.adapter.session0_pt_allocs == NULL);
		TEST_CHECK(m.hw.pt_double_alloc_seen == 0u);
		TEST_CHECK(m.hw.illegal_session_packet_seen == 0u);
	}

	/* W-40: timeout during ghci_vm_destroy defers PT pages as zombies until CTRL.RESET. */
	m.hw.cfg.stall_ring = 1;
	ghci_vm_destroy(&m.adapter, vm);
	TEST_CHECK(m.adapter.reset_required == 1u);
	TEST_CHECK(m.adapter.zombie_dma_list != NULL);
	m.hw.cfg.stall_ring = 0;
	TEST_CHECK(NT_SUCCESS(ghci_hw_reset_and_reinit(&m.adapter)));
	TEST_CHECK(m.adapter.reset_required == 0u);
	TEST_CHECK(m.adapter.zombie_dma_list == NULL);
	mock_dxgkrnl_fini(&m);

	/* 2. W-41: PT pool exhaustion triggers LRU eviction + fragmentation splits large maps. */
	memset(&cfg, 0, sizeof(cfg));
	cfg.ghci_minor = 1;
	cfg.cap_mmu = 1;
	cfg.cap_mem = 1;
	cfg.cap_boot_cpfw = 1;
	cfg.max_sessions = 4;
	cfg.has_custom_mem = 1;
	cfg.host_limit = 0x1000000000ULL;
	cfg.vram_base = 0x1000000000ULL;
	cfg.vram_size = 0x00100000ULL; /* 1 MiB VRAM -> 64 KiB PT pool (16 pages) */
	cfg.need_pt_mem_per_2mib = 1;
	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) == 0);
	TEST_CHECK(m.adapter.vram_pt_pool_pages == 16u);
	TEST_CHECK(NT_SUCCESS(ghci_vm_create(&m.adapter, 0, &vm)));
	TEST_CHECK(NT_SUCCESS(ghci_vm_create(&m.adapter, 0, &vm2)));
	TEST_CHECK(NT_SUCCESS(ghci_acquire_hw_session(&m.adapter, vm)));
	/* Fill 12 pages in vm (24 MiB mapping) so only 2 pages remain free (15 total excl S0+vm root). */
	TEST_CHECK(NT_SUCCESS(ghci_vm_map_range(&m.adapter, vm, 0x1000000ULL,
						0x1000000000ULL, 24u * 1024u * 1024u,
						GHCI_VM_FLAG_READ)));
	/* Now acquire vm2 and map 24 MiB -> MUST evict vm to free PT pool pages (W-41)! */
	TEST_CHECK(NT_SUCCESS(ghci_acquire_hw_session(&m.adapter, vm2)));
	TEST_CHECK(NT_SUCCESS(ghci_vm_map_range(&m.adapter, vm2, 0x1000000ULL,
						0x1000000000ULL, 24u * 1024u * 1024u,
						GHCI_VM_FLAG_READ)));
	TEST_CHECK(m.adapter.session_mgr->eviction_count >= 1u);
	TEST_CHECK(vm->hw_session_open == 0u);
	TEST_CHECK(m.hw.pt_double_alloc_seen == 0u);

	/* W-41 fragmentation split: checkerboard the pool so no 4-page contiguous run exists,
	 * then map 8 MiB (needs 4 tables) -> driver splits into 2 MiB sub-maps! */
	{
		GHCI_DMA_BUF holes[16];
		uint32_t k;

		TEST_CHECK(NT_SUCCESS(ghci_vm_unmap_range(&m.adapter, vm2, 0x1000000ULL,
							  24u * 1024u * 1024u)));
		memset(holes, 0, sizeof(holes));
		for (k = 0; k < 12u; k++)
			TEST_CHECK(ghci_pt_alloc_mem(&m.adapter, 4096u, 4096u, &holes[k]) == 0);
		/* Free every other page (0, 2, 4, 6, 8, 10) -> 6 free pages, max run = 1 page! */
		for (k = 0; k < 12u; k += 2u)
			ghci_pt_free_mem(&m.adapter, &holes[k]);
		TEST_CHECK(NT_SUCCESS(ghci_vm_map_range(&m.adapter, vm2, 0x4000000ULL,
							0x1000000000ULL, 8u * 1024u * 1024u,
							GHCI_VM_FLAG_READ)));
		TEST_CHECK(m.hw.pt_double_alloc_seen == 0u);
		for (k = 1; k < 12u; k += 2u)
			ghci_pt_free_mem(&m.adapter, &holes[k]);
	}

	/* W-05: Whole-device STATUS.FAULTED preserves MMIO FAULT_INFO for TDR snapshot. */
	{
		uint32_t dbg_words[16];
		uint32_t written = 0;
		m.hw.regs[GHCI_REG_FAULT_INFO / 4u] = GHCI_FAULT_KIND_BAD_REG;
		m.hw.regs[GHCI_REG_STATUS / 4u] |= GHCI_STATUS_FAULTED;
		m.hw.regs[GHCI_REG_IRQ_STATUS / 4u] |= GHCI_IRQ_FAULT;
		ghci_process_irq_or_poll(&m.adapter);
		TEST_CHECK(m.adapter.device_faulted == 1u);
		TEST_CHECK(m.adapter.reset_required == 1u);
		/* MMIO FAULT_INFO MUST remain intact for ghci_tdr_collect_dbg_info! */
		TEST_CHECK(GHCI_MMIO_READ32(m.adapter.mmio_base, GHCI_REG_FAULT_INFO) == GHCI_FAULT_KIND_BAD_REG);
		ghci_tdr_collect_dbg_info(&m.adapter, dbg_words, sizeof(dbg_words), &written);
		TEST_CHECK(written > 0u);
		TEST_CHECK(dbg_words[3] == GHCI_FAULT_KIND_BAD_REG);
		TEST_CHECK(NT_SUCCESS(ghci_tdr_reset_from_timeout(&m.adapter)));
		TEST_CHECK(m.adapter.device_faulted == 0u);
	}

	ghci_vm_destroy(&m.adapter, vm);
	ghci_vm_destroy(&m.adapter, vm2);
	mock_dxgkrnl_fini(&m);

	/* 3. W-44 (m12): UMA + MMU + L2 paging uses COHERENT + INVAL_L2 barrier flag. */
	memset(&cfg, 0, sizeof(cfg));
	cfg.ghci_minor = 1;
	cfg.cap_mmu = 1;
	cfg.cap_mem = 0; /* UMA */
	cfg.cap_blt = 1;
	cfg.l2_kb = 64u;
	cfg.max_sessions = 4;
	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) == 0);
	{
		uint64_t bar_before = m.hw.cnt_barrier;
		TEST_CHECK(ghci_vidmm_paging_transfer(&m.adapter, 0x100000ULL, 0x200000ULL, 256u) == STATUS_SUCCESS);
		TEST_CHECK((m.hw.last_vm_map_flags & GHCI_VM_FLAG_COHERENT) != 0);
		TEST_CHECK(m.hw.cnt_barrier == bar_before + 1u);
		TEST_CHECK((m.hw.last_barrier_flags & GHCI_BARRIER_FLAG_INVAL_L2) != 0);
	}
	/* W-43 (m16): Unexpected COLLISION on 2nd S0 map escalates to reset_required. */
	m.hw.s0_map_call_count = 0;
	m.hw.cfg.fail_s0_map_after_n = 2u;
	TEST_CHECK(!NT_SUCCESS(ghci_vidmm_paging_transfer(&m.adapter, 0x100000ULL, 0x200000ULL, 256u)));
	TEST_CHECK(m.adapter.reset_required == 1u);
	m.hw.cfg.fail_s0_map_after_n = 0u;
	TEST_CHECK(NT_SUCCESS(ghci_hw_reset_and_reinit(&m.adapter)));
	TEST_CHECK(m.adapter.reset_required == 0u);
	mock_dxgkrnl_fini(&m);

	/* 4. W-26 + W-36 + W-37: Inflight FIFO backpressure, inline size bound & malformed framing reject. */
	memset(&cfg, 0, sizeof(cfg));
	cfg.ghci_minor = 1;
	cfg.cap_mmu = 1;
	cfg.cap_mem = 1;
	cfg.disable_secondary_ring = 1;
	cfg.max_sessions = 4;
	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) == 0);
	ghci_hw_fill_umd_adapter_info(&m.adapter, &umd_info);
	TEST_CHECK(umd_info.max_inline_submit_dwords == GHCI_KMD_MAX_INLINE_DWORDS);
	TEST_CHECK(NT_SUCCESS(ghci_vm_create(&m.adapter, 0, &vm)));
	dev.adapter = &m.adapter;
	dev.vm = vm;
	ctx.device = &dev;
	ctx.node_ordinal = 0;
	ctx.invalidated = 0;

	/* W-37: reject oversized inline stream up front without stalling ring lock. */
	{
		uint32_t dummy[4] = { GHCI_MAKE_HEADER(GHCI_CMD_BARRIER, 4u, 0), 0, 0, 0 };
		TEST_CHECK(ghci_submit_virtual_inline(&ctx, dummy, GHCI_KMD_MAX_INLINE_DWORDS + 1u, 0, 1u) ==
			   STATUS_INVALID_PARAMETER);
		/* W-10: ghci_submit_flat rejected on MMU adapter. */
		TEST_CHECK(ghci_submit_flat(&ctx, dummy, 4u, 0, 1u) == STATUS_INVALID_DEVICE_STATE);
	}
	/* W-36: malformed CMD_DRAW (wrong dwords=6) rejected BEFORE primary ring -> zero framing faults! */
	{
		uint32_t bad_inline[17] = {
			GHCI_MAKE_HEADER(GHCI_CMD_BEGIN_RENDER_PASS, 10u, 0),
			0x200000u, 0u, 0u, 0u, 64u, 64u, 0u, 0u, 0u,
			GHCI_MAKE_HEADER(GHCI_CMD_DRAW, 6u, 0), 3u, 1u, 0u, 0u, 0u,
			GHCI_MAKE_HEADER(GHCI_CMD_END_RENDER_PASS, 1u, 0)
		};
		TEST_CHECK(ghci_submit_virtual_inline(&ctx, bad_inline, 17u, 0, 1u) ==
			   STATUS_INVALID_PARAMETER);
		TEST_CHECK(m.hw.framing_fault_seen == 0u);
	}
	/* W-26: fill all 256 inflight slots; 257th returns STATUS_DEVICE_BUSY instead of overwriting. */
	{
		uint32_t bar_pkt[4] = {
			GHCI_MAKE_HEADER(GHCI_CMD_BARRIER, 4u, 0),
			GHCI_STAGE_CS, GHCI_STAGE_CS, 0u
		};
		for (i = 0; i < GHCI_KMD_MAX_INFLIGHT_SEQ; i++) {
			TEST_CHECK(ghci_submit_virtual_inline(&ctx, bar_pkt, 4u, 0, i + 1u) == STATUS_SUCCESS);
		}
		TEST_CHECK(ghci_submit_virtual_inline(&ctx, bar_pkt, 4u, 0, 999u) == STATUS_DEVICE_BUSY);
		ghci_process_irq_or_poll(&m.adapter);
		TEST_CHECK(m.dma_completed_events == GHCI_KMD_MAX_INFLIGHT_SEQ);
		TEST_CHECK(m.completed_fences[0] == GHCI_KMD_MAX_INFLIGHT_SEQ);
		TEST_CHECK(ghci_submit_virtual_inline(&ctx, bar_pkt, 4u, 0, 999u) == STATUS_SUCCESS);
	}
	ghci_vm_destroy(&m.adapter, vm);
	mock_dxgkrnl_fini(&m);

	/* 5. W-45 + W-46: DSQ attach timeout resets before free; CHECK_ONLY & flip rollback preserve display. */
	memset(&cfg, 0, sizeof(cfg));
	cfg.ghci_minor = 1;
	cfg.cap_mem = 1;
	cfg.cap_disp = 1;
	cfg.stall_dsq = 1;
	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) != 0);
	/* W-45: attach failure MUST have issued CTRL.RESET, cancelling the queued DSQ event setup. */
	TEST_CHECK(m.hw.dsq_cancelled_on_reset >= 1u);
	mock_dxgkrnl_fini(&m);

	memset(&cfg, 0, sizeof(cfg));
	cfg.ghci_minor = 1;
	cfg.cap_mem = 1;
	cfg.cap_disp = 1;
	cfg.async_dsq_delay = 2u;
	cfg.pclk_min_khz = 25000u;
	cfg.pclk_max_khz = 600000u;
	cfg.reject_mode_pclk_khz = 297000u;
	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) == 0);

	memset(&mode_ok, 0, sizeof(mode_ok));
	mode_ok.struct_bytes = sizeof(mode_ok);
	mode_ok.pixel_clock_khz = 148500u;
	mode_ok.hactive = 1920u;
	mode_ok.hsync_start = 2008u;
	mode_ok.hsync_end = 2052u;
	mode_ok.htotal = 2200u;
	mode_ok.vactive = 1080u;
	mode_ok.vsync_start = 1084u;
	mode_ok.vsync_end = 1089u;
	mode_ok.vtotal = 1125u;

	mode_bad = mode_ok;
	mode_bad.pixel_clock_khz = 297000u; /* Rejected by HW in CHECK_ONLY */

	/* Commit initial valid mode. */
	TEST_CHECK(ghci_disp_commit_mode(&m.adapter, 0, &mode_ok, 0x1000000000ULL,
					 1920u * 4u, GHCI_FMT_B8G8R8A8_UNORM) == STATUS_SUCCESS);
	TEST_CHECK(m.hw.disp_dc_enabled[0] == 1u);

	/* W-46: Unsupported mode rejected in CHECK_ONLY -> display NEVER disabled! */
	{
		uint64_t sets_before = m.hw.cnt_disp_set;
		TEST_CHECK(ghci_disp_commit_mode(&m.adapter, 0, &mode_bad, 0x1000000000ULL,
						 1920u * 4u, GHCI_FMT_B8G8R8A8_UNORM) == STATUS_NOT_SUPPORTED);
		TEST_CHECK(m.hw.cnt_disp_set == sets_before);
		TEST_CHECK(m.hw.disp_dc_enabled[0] == 1u);
	}

	/* W-46 / W-59 (m09): Cancelled flip on DIFFERENT mode restores previous mode (1920x1080)! */
	{
		GhciDisplayModeDesc mode_alt = mode_ok;
		mode_alt.pixel_clock_khz = 74250u;
		mode_alt.hactive = 1280u;
		mode_alt.hsync_start = 1390u;
		mode_alt.hsync_end = 1430u;
		mode_alt.htotal = 1650u;
		mode_alt.vactive = 720u;
		mode_alt.vsync_start = 725u;
		mode_alt.vsync_end = 730u;
		mode_alt.vtotal = 750u;

		m.hw.cfg.cancel_next_flip = 1;
		TEST_CHECK(ghci_disp_commit_mode(&m.adapter, 0, &mode_alt, 0x1000100000ULL,
						 1280u * 4u, GHCI_FMT_B8G8R8A8_UNORM) == STATUS_ACCESS_VIOLATION);
		TEST_CHECK(m.hw.disp_dc_enabled[0] == 1u);
		TEST_CHECK(m.hw.disp_dc_active_mode[0].hactive == 1920u);
		TEST_CHECK(m.hw.disp_dc_active_mode[0].vactive == 1080u);
		TEST_CHECK(m.hw.disp_dc_fb_pa[0] == 0x1000000000ULL);

		/* W-59: CTRL.RESET preserves display scanout; rollback STILL works after reset! */
		TEST_CHECK(NT_SUCCESS(ghci_hw_reset_and_reinit(&m.adapter)));
		TEST_CHECK(m.hw.disp_dc_enabled[0] == 1u);
		TEST_CHECK(m.adapter.disp->dc[0].enabled == 1u);
		TEST_CHECK(m.adapter.disp->dc[0].mode_valid == 1u);
		m.hw.cfg.cancel_next_flip = 1;
		TEST_CHECK(ghci_disp_commit_mode(&m.adapter, 0, &mode_alt, 0x1000200000ULL,
						 1280u * 4u, GHCI_FMT_B8G8R8A8_UNORM) == STATUS_ACCESS_VIOLATION);
		TEST_CHECK(m.hw.disp_dc_enabled[0] == 1u);
		TEST_CHECK(m.hw.disp_dc_active_mode[0].hactive == 1920u);
		TEST_CHECK(m.hw.disp_dc_fb_pa[0] == 0x1000000000ULL);
	}

	/* W-60: max_modes > 63 is clamped to modes_list_buf capacity without overrun. */
	{
		GhciDisplayModeDesc big_modes[64];
		uint32_t mcnt = 0;
		TEST_CHECK(ghci_disp_query_modes(&m.adapter, 0, big_modes, 200u, &mcnt) == STATUS_SUCCESS);
		TEST_CHECK(mcnt <= 63u);
	}

	/* W-45: Runtime DSQ stall -> timeout sets reset_required; next call blocked until reset! */
	m.hw.cfg.stall_dsq = 1;
	{
		uint8_t edid[128];
		TEST_CHECK(ghci_disp_read_edid(&m.adapter, 0, edid) == STATUS_IO_TIMEOUT);
		TEST_CHECK(m.adapter.reset_required == 1u);
		TEST_CHECK(ghci_disp_read_edid(&m.adapter, 0, edid) == STATUS_DEVICE_HUNG);
		m.hw.cfg.stall_dsq = 0;
		TEST_CHECK(NT_SUCCESS(ghci_hw_reset_and_reinit(&m.adapter)));
		TEST_CHECK(m.hw.dsq_cancelled_on_reset >= 1u);
		TEST_CHECK(ghci_disp_read_edid(&m.adapter, 0, edid) == STATUS_SUCCESS);
	}
	/* W-33: Duplicate ghci_hw_fini() must be a safe idempotent no-op. */
	ghci_hw_fini(&m.adapter);
	mock_dxgkrnl_fini(&m);

	/*
	 * 6. W-50 + W-54 + W-57 regressions:
	 *  - W-50: Unmap while reset_required OR when HW unmap times out MUST update
	 *    shadow so post-reset replay NEVER remaps OS-freed pages!
	 *  - W-50 (mirror): Map while reset_required records shadow so replay maps it.
	 *  - W-54: Real monotonic timeout under 15.625 ms Windows tick completes in ~1 s, not 156 s.
	 *  - W-57: Failed reset during ghci_hw_fini leaks DMA safely instead of freeing live HW DMA.
	 */
	memset(&cfg, 0, sizeof(cfg));
	cfg.ghci_minor = 1;
	cfg.cap_mmu = 1;
	cfg.cap_mem = 1;
	cfg.max_sessions = 4;
	cfg.sim_tick_us = 15625u; /* Simulate 15.625 ms Windows clock tick (W-54) */
	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) == 0);
	TEST_CHECK(NT_SUCCESS(ghci_vm_create(&m.adapter, 0, &vm)));
	dev.adapter = &m.adapter;
	dev.vm = vm;
	ctx.device = &dev;
	ctx.node_ordinal = 0;
	ctx.invalidated = 0;

	/* Map VA 0x100000 -> 0x20000000 (0x4000) and open HW session via submit. */
	TEST_CHECK(NT_SUCCESS(ghci_vidmm_update_page_table(&m.adapter, vm,
							   0x100000ULL, 0x20000000ULL, 0x4000ULL,
							   GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE, 1)));
	TEST_CHECK(NT_SUCCESS(ghci_submit_virtual(&ctx, 0x100000ULL, 8u, 0, 1u)));

	/* Stall ring -> trigger W-54 real-time fence timeout (~1 s even at 15.625 ms ticks). */
	{
		uint64_t t0 = m.hw.sim_time_us;
		uint64_t elapsed;

		m.hw.cfg.stall_ring = 1;
		TEST_CHECK(ghci_ring_emit_fence_and_wait_ms(&m.adapter, 1000u, NULL) == STATUS_IO_TIMEOUT);
		elapsed = m.hw.sim_time_us - t0;
		TEST_CHECK(elapsed >= 1000000ULL && elapsed <= 1050000ULL);
		TEST_CHECK(m.adapter.reset_required == 1u);
	}

	/* W-50: OS unmaps 0x100000 while reset_required == 1 -> MUST update shadow & succeed! */
	TEST_CHECK(ghci_vidmm_update_page_table(&m.adapter, vm,
						0x100000ULL, 0ULL, 0x4000ULL, 0u, 0) == STATUS_SUCCESS);
	TEST_CHECK(vm->vma_count == 0u);

	/* Reset and submit -> post-reset replay MUST emit ZERO CMD_VM_MAP for unmapped 0x100000! */
	m.hw.cfg.stall_ring = 0;
	TEST_CHECK(NT_SUCCESS(ghci_tdr_reset_from_timeout(&m.adapter)));
	{
		uint64_t maps_before = m.hw.cnt_vm_map;
		TEST_CHECK(NT_SUCCESS(ghci_submit_virtual(&ctx, 0x100000ULL, 8u, 0, 2u)));
		TEST_CHECK(m.hw.cnt_vm_map == maps_before);
	}

	/* W-50 case 2: Map 0x200000, then stall ring BEFORE unmap so HW unmap times out ->
	 * shadow STILL removed, reset_required latched, post-reset replay emits 0 maps! */
	TEST_CHECK(NT_SUCCESS(ghci_vidmm_update_page_table(&m.adapter, vm,
							   0x200000ULL, 0x20010000ULL, 0x4000ULL,
							   GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE, 1)));
	m.hw.cfg.stall_ring = 1;
	TEST_CHECK(ghci_vidmm_update_page_table(&m.adapter, vm,
						0x200000ULL, 0ULL, 0x4000ULL, 0u, 0) == STATUS_SUCCESS);
	TEST_CHECK(vm->vma_count == 0u);
	TEST_CHECK(m.adapter.reset_required == 1u);

	/* W-50 mirror: Map 0x300000 while reset_required == 1 -> recorded in shadow & replayed after reset! */
	TEST_CHECK(ghci_vidmm_update_page_table(&m.adapter, vm,
						0x300000ULL, 0x20020000ULL, 0x4000ULL,
						GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE, 1) == STATUS_SUCCESS);
	m.hw.cfg.stall_ring = 0;
	TEST_CHECK(NT_SUCCESS(ghci_tdr_reset_from_timeout(&m.adapter)));
	{
		uint64_t maps_before = m.hw.cnt_vm_map;
		TEST_CHECK(NT_SUCCESS(ghci_submit_virtual(&ctx, 0x300000ULL, 8u, 0, 3u)));
		TEST_CHECK(m.hw.cnt_vm_map == maps_before + 1u);
	}

	/* W-57: If CTRL.RESET stalls during ghci_hw_fini, do NOT free DMA buffers. */
	ghci_vm_destroy(&m.adapter, vm);
	m.hw.cfg.stall_reset = 1;
	{
		uint32_t allocs_before = m.alloc_count;
		ghci_hw_fini(&m.adapter);
		TEST_CHECK(m.alloc_count == allocs_before);
		TEST_CHECK(m.adapter.ring.cpu_va != NULL);
	}
	/* Re-enable reset and clean up leaked host test buffers cleanly. */
	m.hw.cfg.stall_reset = 0;
	m.adapter.hw_initialized = 1u;
	m.adapter.hw_running = 1u;
	mock_dxgkrnl_fini(&m);
}

/*
 * 7. Version 11 regression tests:
 *  - W-54(a): 12x100 ms advancing jobs AND single 1.2 s job ahead of EDID both
 *    succeed without false STATUS_IO_TIMEOUT / reset_required!
 *  - N-3: ghci_disp_flip updates active_fb_pa so failed commit rolls back to
 *    the flipped FB (not the earlier commit FB).
 *  - W-30: Fixed-mode matching checks sync positions and flags.
 *  - N-4: GHCI 1.0 fault-vs-fence emits BOTTOM (2) then TOP (0) timestamp stages.
 *  - N-5 / W-34: BARRIER2 lowering translates INVAL_L2 (0x100 -> 0x80), strips
 *    AUTO_CACHE_OPS (0x80), and preserves TCS/TES/GS/MS on GHCI 1.0.
 *  - N-1: Unmap while reset_required writes CTRL.HALT before returning SUCCESS.
 *  - W-14: ghci_hw_fini while reset_required retains cursor/flip DMA safely.
 */
static void
test_v11_recheck_regressions(void)
{
	MockDxgkrnl m;
	MockGhciHwConfig cfg;
	GHCI_PROCESS_VM *vm = NULL;
	GHCI_DEVICE dev;
	GHCI_CONTEXT ctx;
	uint8_t edid[128];
	uint32_t j;

	/* W-54(a) + N-3 + W-30 + W-14 */
	memset(&cfg, 0, sizeof(cfg));
	cfg.ghci_minor = 1;
	cfg.cap_mmu = 1;
	cfg.cap_mem = 1;
	cfg.cap_disp = 1;
	cfg.display_count = 2;
	cfg.pclk_min_khz = 25000u;
	cfg.pclk_max_khz = 600000u;
	cfg.max_sessions = 4;
	cfg.sim_tick_us = 10000u; /* 10 ms tick */
	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) == 0);
	TEST_CHECK(NT_SUCCESS(ghci_vm_create(&m.adapter, 0, &vm)));
	dev.adapter = &m.adapter;
	dev.vm = vm;
	ctx.device = &dev;
	ctx.node_ordinal = 0;
	ctx.invalidated = 0;
	TEST_CHECK(NT_SUCCESS(ghci_vidmm_update_page_table(&m.adapter, vm,
							   0x100000ULL, 0x20000000ULL, 0x4000ULL,
							   GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE, 1)));

	/* W-54(a) Case 1: 12 x 100 ms advancing jobs ahead of EDID -> MUST succeed! */
	m.hw.cfg.paced_job_us = 100000u;
	m.hw.ring_resume_us = m.hw.sim_time_us;
	for (j = 0; j < 12u; j++)
		TEST_CHECK(NT_SUCCESS(ghci_submit_virtual(&ctx, 0x100000ULL, 8u, 0, 10u + j)));
	TEST_CHECK(ghci_disp_read_edid(&m.adapter, 0, edid) == STATUS_SUCCESS);
	TEST_CHECK(m.adapter.reset_required == 0u);

	/* W-54(a) Case 2: 1 x 1200 ms job ahead of EDID -> MUST succeed (< 5 s ring stall)! */
	m.hw.cfg.paced_job_us = 1200000u;
	m.hw.ring_resume_us = m.hw.sim_time_us;
	TEST_CHECK(NT_SUCCESS(ghci_submit_virtual(&ctx, 0x100000ULL, 8u, 0, 30u)));
	TEST_CHECK(ghci_disp_read_edid(&m.adapter, 0, edid) == STATUS_SUCCESS);
	TEST_CHECK(m.adapter.reset_required == 0u);
	m.hw.cfg.paced_job_us = 0u;

	/* N-3: commit(FB0) -> flip(FB1) -> failed commit(alt, FB2) rolls back to FB1! */
	{
		GhciDisplayModeDesc mode_ok;
		GhciDisplayModeDesc mode_alt;

		memset(&mode_ok, 0, sizeof(mode_ok));
		mode_ok.struct_bytes = sizeof(mode_ok);
		mode_ok.pixel_clock_khz = 148500u;
		mode_ok.hactive = 1920u;
		mode_ok.hsync_start = 2008u;
		mode_ok.hsync_end = 2052u;
		mode_ok.htotal = 2200u;
		mode_ok.vactive = 1080u;
		mode_ok.vsync_start = 1084u;
		mode_ok.vsync_end = 1089u;
		mode_ok.vtotal = 1125u;
		mode_alt = mode_ok;
		mode_alt.pixel_clock_khz = 74250u;
		mode_alt.hactive = 1280u;
		mode_alt.hsync_start = 1390u;
		mode_alt.hsync_end = 1430u;
		mode_alt.htotal = 1650u;
		mode_alt.vactive = 720u;
		mode_alt.vsync_start = 725u;
		mode_alt.vsync_end = 730u;
		mode_alt.vtotal = 750u;

		TEST_CHECK(NT_SUCCESS(ghci_disp_commit_mode(&m.adapter, 0, &mode_ok,
							    0x1000000000ULL, 1920u * 4u,
							    GHCI_FMT_B8G8R8A8_UNORM)));
		TEST_CHECK(NT_SUCCESS(ghci_disp_flip(&m.adapter, 0, 0x1000400000ULL,
						     1920u * 4u, GHCI_FMT_B8G8R8A8_UNORM, 0)));
		TEST_CHECK(m.adapter.disp->dc[0].active_fb_pa == 0x1000400000ULL);
		m.hw.cfg.cancel_next_flip = 1;
		TEST_CHECK(ghci_disp_commit_mode(&m.adapter, 0, &mode_alt,
						 0x1000800000ULL, 1280u * 4u,
						 GHCI_FMT_B8G8R8A8_UNORM) == STATUS_ACCESS_VIOLATION);
		/* Must restore FB1 (0x1000400000), NOT old FB0 (0x1000000000)! */
		TEST_CHECK(m.hw.disp_dc_fb_pa[0] == 0x1000400000ULL);

		/* W-30: Fixed-mode match checks sync positions & flags. */
		m.adapter.disp->arbitrary_pclk = 0u;
		m.adapter.disp->dc[0].fixed_modes[0] = mode_ok;
		m.adapter.disp->dc[0].fixed_mode_count = 1u;
		TEST_CHECK(ghci_disp_validate_mode_dc(&m.adapter, 0, &mode_ok) == STATUS_SUCCESS);
		{
			GhciDisplayModeDesc bad_sync = mode_ok;
			bad_sync.hsync_start += 4u;
			TEST_CHECK(ghci_disp_validate_mode_dc(&m.adapter, 0, &bad_sync) == STATUS_NOT_SUPPORTED);
			bad_sync = mode_ok;
			bad_sync.flags ^= 1u;
			TEST_CHECK(ghci_disp_validate_mode_dc(&m.adapter, 0, &bad_sync) == STATUS_NOT_SUPPORTED);
		}
		m.adapter.disp->arbitrary_pclk = 1u;
	}

	/* N-1: Unmap while reset_required == 1 halts CP (STATUS.HALTED) before returning SUCCESS! */
	m.adapter.reset_required = 1u;
	TEST_CHECK((m.hw.regs[GHCI_REG_STATUS / 4u] & GHCI_STATUS_HALTED) == 0u);
	TEST_CHECK(ghci_vidmm_update_page_table(&m.adapter, vm,
						0x100000ULL, 0ULL, 0x4000ULL, 0u, 0) == STATUS_SUCCESS);
	TEST_CHECK((m.hw.regs[GHCI_REG_STATUS / 4u] & GHCI_STATUS_HALTED) != 0u);

	/* W-14: ghci_hw_fini while reset_required retains cursor & flip DMA buffers (no UAF). */
	ghci_vm_destroy(&m.adapter, vm);
	{
		void *kept_cursor = m.adapter.disp->cursor_buf.cpu_va;
		void *kept_flip0 = m.adapter.disp->dc[0].flip_record_buf.cpu_va;
		void *kept_flip1 = m.adapter.disp->dc[1].flip_record_buf.cpu_va;
		uint32_t live_before = m.alloc_count - m.free_count;

		ghci_hw_fini(&m.adapter);
		/* cursor_buf + 2 DC flip_record_bufs remain unfreed safely (other DMA freed). */
		TEST_CHECK((m.alloc_count - m.free_count) == 3u);
		TEST_CHECK(live_before > 3u);
		free(kept_cursor);
		free(kept_flip0);
		free(kept_flip1);
	}
	mock_dxgkrnl_fini(&m);

	/* N-4: GHCI 1.0 submit emits BOTTOM (stage=2) then TOP (stage=0) CMD_WRITE_TIMESTAMP. */
	memset(&cfg, 0, sizeof(cfg));
	cfg.ghci_minor = 0;
	cfg.cap_mmu = 1;
	cfg.cap_mem = 1;
	cfg.max_sessions = 4;
	TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) == 0);
	TEST_CHECK(ghci_vm_create(&m.adapter, 0, &vm) == STATUS_SUCCESS);
	dev.adapter = &m.adapter;
	dev.vm = vm;
	ctx.device = &dev;
	ctx.node_ordinal = 0;
	ctx.invalidated = 0;
	TEST_CHECK(NT_SUCCESS(ghci_vidmm_update_page_table(&m.adapter, vm,
							   0x100000ULL, 0x20000000ULL, 0x4000ULL,
							   GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE, 1)));
	m.hw.ts_stage_count = 0u;
	TEST_CHECK(NT_SUCCESS(ghci_submit_virtual(&ctx, 0x100000ULL, 8u, 0, 1u)));
	TEST_CHECK(m.hw.ts_stage_count == 2u);
	TEST_CHECK(m.hw.ts_stages[0] == GHCI_TIMESTAMP_STAGE_BOTTOM);
	TEST_CHECK(m.hw.ts_stages[1] == GHCI_TIMESTAMP_STAGE_TOP);
	ghci_vm_destroy(&m.adapter, vm);
	mock_dxgkrnl_fini(&m);

	/* N-5 / W-34: BARRIER2 lowering translates INVAL_L2 (0x100 -> 0x80), strips AUTO_CACHE_OPS (0x80),
	 * and keeps TCS/TES/GS/MS stages on GHCI 1.0. */
	{
		GhciUmdAdapterInfo info;
		GhciD3dAdapter *adp = NULL;
		GhciD3d12Device *umd_dev = NULL;
		GhciD3d12CmdList *cl = NULL;

		memset(&info, 0, sizeof(info));
		info.magic = GHCI_UMD_IFACE_MAGIC;
		info.version = GHCI_UMD_IFACE_VERSION;
		info.has_v11 = 1u;
		info.ext_cap_feature2 = 0u; /* CAP2_SYNC2 == 0 -> lowers to CMD_BARRIER */
		TEST_CHECK(ghci_d3d12_open_adapter(&info, &adp) == 0);
		TEST_CHECK(ghci_d3d12_device_create(adp, &umd_dev) == 0);
		TEST_CHECK(ghci_d3d12_cmdlist_create(umd_dev, 64u, &cl) == 0);
		TEST_CHECK(ghci_d3d12_cmdlist_barrier2(cl,
						       GHCI_STAGE2_CS, GHCI_STAGE2_FS,
						       0ULL, 0ULL,
						       GHCI_BARRIER2_FLAG_INVAL_L2 |
						       GHCI_BARRIER2_FLAG_AUTO_CACHE_OPS) == 0);
		TEST_CHECK(GHCI_HEADER_OPCODE(cl->storage[0]) == GHCI_CMD_BARRIER);
		/* Bit 7 (0x80 = GHCI_BARRIER_FLAG_INVAL_L2) MUST be set; bit 8 (0x100) MUST be 0! */
		TEST_CHECK(cl->storage[3] == GHCI_BARRIER_FLAG_INVAL_L2);
		ghci_d3d12_cmdlist_destroy(cl);

		/* Also verify AUTO_CACHE_OPS alone does NOT turn into INVAL_L2! */
		cl = NULL;
		TEST_CHECK(ghci_d3d12_cmdlist_create(umd_dev, 64u, &cl) == 0);
		TEST_CHECK(ghci_d3d12_cmdlist_barrier2(cl,
						       GHCI_STAGE2_CS, GHCI_STAGE2_FS,
						       0ULL, 0ULL,
						       GHCI_BARRIER2_FLAG_AUTO_CACHE_OPS) == 0);
		TEST_CHECK(cl->storage[3] == 0u);
		ghci_d3d12_cmdlist_destroy(cl);
		ghci_d3d12_device_destroy(umd_dev);
		ghci_d3d12_close_adapter(adp);

		/* GHCI 1.0 preserves TCS/TES/GS/MS stage bits in CMD_BARRIER lowering. */
		info.has_v11 = 0u;
		adp = NULL;
		umd_dev = NULL;
		cl = NULL;
		TEST_CHECK(ghci_d3d12_open_adapter(&info, &adp) == 0);
		TEST_CHECK(ghci_d3d12_device_create(adp, &umd_dev) == 0);
		TEST_CHECK(ghci_d3d12_cmdlist_create(umd_dev, 64u, &cl) == 0);
		TEST_CHECK(ghci_d3d12_cmdlist_barrier2(cl,
						       GHCI_STAGE2_TCS | GHCI_STAGE2_GS,
						       GHCI_STAGE2_TES | GHCI_STAGE2_MS,
						       0ULL, 0ULL, 0u) == 0);
		TEST_CHECK((cl->storage[1] & (GHCI_STAGE_TCS | GHCI_STAGE_GS)) ==
			   (GHCI_STAGE_TCS | GHCI_STAGE_GS));
		TEST_CHECK((cl->storage[2] & (GHCI_STAGE_TES | GHCI_STAGE_MS)) ==
			   (GHCI_STAGE_TES | GHCI_STAGE_MS));
		ghci_d3d12_cmdlist_destroy(cl);
		ghci_d3d12_device_destroy(umd_dev);
		ghci_d3d12_close_adapter(adp);
	}
}

/* The size of the display state snapshot follows the underlay capability and the buffer of the driver. */
static void
test_display_state_bytes(void)
{
	static const struct {
		uint8_t minor;
		uint32_t caps2;
		uint32_t dst_bytes;
		uint32_t struct_bytes;
		uint32_t written;
	} cases[] = {
		{1u, 0u, 192u, 128u, 128u},
		{1u, GHCI_CAP2_DISP_UNDERLAY, 192u, 192u, 192u},
		{1u, GHCI_CAP2_DISP_UNDERLAY, 128u, 192u, 128u},
		{0u, GHCI_CAP2_DISP_UNDERLAY, 192u, 192u, 192u},
	};
	MockDxgkrnl m;
	MockGhciHwConfig cfg;
	GhciPktWriter w;
	GhciCmdDispQueryState *cmd;
	uint32_t *pkt;
	uint8_t *buf;
	uint32_t struct_bytes;
	uint32_t i;
	uint32_t n;

	for (i = 0; i < sizeof(cases) / sizeof(cases[0]); i++) {
		memset(&cfg, 0, sizeof(cfg));
		cfg.ghci_minor = cases[i].minor;
		cfg.cap_disp = 1;
		cfg.display_count = 1;
		cfg.pclk_min_khz = 25000u;
		cfg.pclk_max_khz = 600000u;
		cfg.ext_cap_feature2 = cases[i].caps2;
		TEST_CHECK(mock_dxgkrnl_init(&m, &cfg) == 0);
		buf = (uint8_t *)m.adapter.disp->state_buf.cpu_va;
		memset(buf, 0xA5, sizeof(GhciDisplayState));

		/* Sends the query with the buffer size of this case. */
		TEST_CHECK(ghci_ring_lock_with_space(&m.adapter, sizeof(*cmd) / 4u) == STATUS_SUCCESS);
		pkt = ghci_ring_reserve_locked(&m.adapter, sizeof(*cmd) / 4u);
		TEST_CHECK(pkt != NULL);
		ghci_pkt_writer_init(&w, pkt, sizeof(*cmd) / 4u);
		TEST_CHECK(ghci_pkt_emit_disp_query_state(&w, 0u, 0u, m.adapter.disp->state_buf.dma_pa, 0u, 0u) == 0);
		cmd = (GhciCmdDispQueryState *)pkt;
		cmd->dst_bytes = cases[i].dst_bytes;
		ghci_ring_commit(&m.adapter);
		ghci_lock_release(&m.adapter.ring.lock);

		/* The bytes after the written part keep their old value. */
		memcpy(&struct_bytes, buf, sizeof(struct_bytes));
		TEST_CHECK(struct_bytes == cases[i].struct_bytes);
		for (n = 128u; n < sizeof(GhciDisplayState); n++)
			TEST_CHECK(buf[n] == (n < cases[i].written ? 0x00u : 0xA5u));
		mock_dxgkrnl_fini(&m);
	}
}

int
main(void)
{
	test_v10_vs_v11_caps_and_fallback();
	test_attach_invariants_3_2_0();
	test_flat_physical_local_vram_and_validator();
	test_protected_sessions_and_multi_dc_display();
	test_display_state_bytes();
	test_umd_d3d12_v11_vs_v10_lowering();
	test_wave_a_bringup_fixes();
	test_wave_b_and_v6_regressions();
	test_v11_recheck_regressions();

	printf("test_ghci_v11: ALL PASSED\n");
	return 0;
}
