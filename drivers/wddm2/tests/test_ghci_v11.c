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

#include <assert.h>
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
	assert(mock_dxgkrnl_init(&m10, &cfg) == 0);
	assert(m10.adapter.is_v11 == 0);
	assert(m10.adapter.caps_dwords_count == GHCI_CAPS_STD_DWORDS);
	assert((m10.adapter.ext_cap_feature2 & GHCI_CAP2_MIRROR_CLAMP_TO_EDGE) != 0);
	assert((m10.adapter.ext_cap_feature2 & GHCI_CAP2_SUBGROUP_SIZE_CONTROL) != 0);
	assert((m10.adapter.ext_cap_feature2 & GHCI_CAP2_SYNC2) == 0);
	assert(m10.adapter.cap_sync2 == 0);
	assert(m10.adapter.max_viewports == 1u);
	assert(m10.adapter.max_fb_layers == 1u);
	ghci_hw_fill_umd_adapter_info(&m10.adapter, &umd10);
	assert(umd10.has_v11 == 0);
	assert(ghci_vk_api_version_for_adapter(&umd10) == ((1u << 22) | (2u << 12)));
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
	assert(mock_dxgkrnl_init(&m11, &cfg) == 0);
	assert(m11.adapter.is_v11 == 1);
	assert(m11.adapter.caps_dwords_count == 798u);
	assert(m11.adapter.cap_sync2 == 1);
	assert(m11.adapter.cap_protected_mem == 1);
	assert(m11.adapter.max_viewports == 16u);
	assert(m11.adapter.max_fb_layers == 256u);
	ghci_hw_fill_umd_adapter_info(&m11.adapter, &umd11);
	assert(umd11.has_v11 == 1);
	assert(umd11.ghci_version == ((1u << 16) | 1u));
	assert(ghci_vk_api_version_for_adapter(&umd11) == ((1u << 22) | (3u << 12)));

	/* Check vkEnumerateInstanceVersion entrypoint reports Vulkan 1.3. */
	{
		typedef int32_t (*PFN_EnumInstVer)(uint32_t *);
		PFN_EnumInstVer fn = (PFN_EnumInstVer)(uintptr_t)
			vk_icdGetInstanceProcAddr(NULL, "vkEnumerateInstanceVersion");
		uint32_t ver = 0;

		assert(fn != NULL);
		assert(fn(&ver) == 0);
		assert(ver == ((1u << 22) | (3u << 12)));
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
	assert(mock_dxgkrnl_init(&m, &cfg) != 0);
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
	assert(mock_dxgkrnl_init(&m, &cfg) != 0);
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
	assert(mock_dxgkrnl_init(&m, &cfg) != 0);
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
	assert(mock_dxgkrnl_init(&m, &cfg) != 0);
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
	assert(mock_dxgkrnl_init(&m, &cfg) != 0);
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
	assert(mock_dxgkrnl_init(&m, &cfg) != 0);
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
	assert(mock_dxgkrnl_init(&m, &cfg) != 0);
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
	assert(mock_dxgkrnl_init(&m, &cfg) != 0);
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

	assert(mock_dxgkrnl_init(&m, &cfg) == 0);
	assert(ghci_adapter_is_flat_vram(&m.adapter) == 1);
	assert(ghci_adapter_has_sessions(&m.adapter) == 0);
	assert(m.adapter.session_mgr == NULL);

	/* Verify VidMm segments expose Host aperture + usable VRAM excluding MEM_FW_VRAM. */
	seg_count = ghci_vidmm_get_segments(&m.adapter, segs, 2u);
	assert(seg_count == 2u);
	assert(segs[1].base_pa == 0x81000000ULL);
	assert(segs[1].size_bytes == 0x0F000000ULL);

	/* Flat+VRAM skips CMD_VM_MAP in update_page_table. */
	assert(ghci_vidmm_update_page_table(&m.adapter, NULL, 0x81000000ULL,
					    0x81000000ULL, 4096u,
					    GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE, 1) == STATUS_SUCCESS);
	assert(m.hw.cnt_vm_map == 0);

	/* Direct byte-granular host -> usable VRAM paging copy succeeds. */
	assert(ghci_vidmm_paging_transfer(&m.adapter, 0x100000ULL, 0x81000000ULL, 13u) == STATUS_SUCCESS);
	assert(m.hw.cnt_copy_buffer == 1u);

	/* Paging copy touching MEM_FW_VRAM or crossing host/VRAM boundary is rejected. */
	assert(ghci_vidmm_paging_transfer(&m.adapter, 0x100000ULL, 0x80000000ULL, 64u) == STATUS_ACCESS_VIOLATION);
	assert(ghci_vidmm_paging_transfer(&m.adapter, 0x7FFFFF00ULL, 0x81000000ULL, 0x200u) == STATUS_ACCESS_VIOLATION);
	assert(ghci_vidmm_paging_transfer(&m.adapter, 0x100000ULL, 0x8FFFFF00ULL, 0x200u) == STATUS_ACCESS_VIOLATION);

	/* Flat validator: accept GHCI 1.1 CMD_DISPATCH_BASE & CMD_BARRIER2 & EDS1/EDS2. */
	ghci_pkt_writer_init(&w, buf, 32u);
	assert(ghci_pkt_emit_dispatch_base(&w, 1u, 2u, 0u, 4u, 4u, 1u) == 0);
	assert(ghci_pkt_emit_barrier2(&w, GHCI_STAGE2_COPY, GHCI_STAGE2_CS,
				      GHCI_ACCESS2_TRANSFER_WRITE,
				      GHCI_ACCESS2_SHADER_STORAGE_READ,
				      GHCI_BARRIER2_FLAG_AUTO_CACHE_OPS) == 0);
	assert(ghci_pkt_emit_set_dynamic_state(&w, GHCI_DYNAMIC_STATE_VERTEX_STRIDE, 0u, 64u, 0u, 0u) == 0);
	assert(ghci_validate_flat_packets_ex(&m.adapter, buf, w.used_dwords) == STATUS_SUCCESS);

	/* Reject CMD_DISPATCH_BASE overflow (base + count > 65535). */
	ghci_pkt_writer_init(&w, buf, 32u);
	assert(ghci_pkt_emit_dispatch_base(&w, 65530u, 0u, 0u, 10u, 1u, 1u) == 0);
	assert(ghci_validate_flat_packets_ex(&m.adapter, buf, w.used_dwords) == STATUS_INVALID_PARAMETER);

	/* Reject CMD_BARRIER2 reserved stage bit 9. */
	ghci_pkt_writer_init(&w, buf, 32u);
	assert(ghci_pkt_emit_barrier2(&w, GHCI_STAGE2_RESERVED_BIT9, GHCI_STAGE2_CS, 0, 0, 0) == 0);
	assert(ghci_validate_flat_packets_ex(&m.adapter, buf, w.used_dwords) == STATUS_INVALID_PARAMETER);

	/* Reject CMD_SET_DYNAMIC_STATE vertex stride > 4095. */
	ghci_pkt_writer_init(&w, buf, 32u);
	assert(ghci_pkt_emit_set_dynamic_state(&w, GHCI_DYNAMIC_STATE_VERTEX_STRIDE, 0u, 4096u, 0u, 0u) == 0);
	assert(ghci_validate_flat_packets_ex(&m.adapter, buf, w.used_dwords) == STATUS_INVALID_PARAMETER);

	/* Reject CMD_COPY_BUFFER overlapping MEM_FW_VRAM in flat stream. */
	ghci_pkt_writer_init(&w, buf, 32u);
	assert(ghci_pkt_emit_copy_buffer(&w, 0x100000ULL, 0x80FFFF00ULL, 0x200u, 0u, 0u) == 0);
	assert(ghci_validate_flat_packets_ex(&m.adapter, buf, w.used_dwords) == STATUS_ACCESS_VIOLATION);

	/* Verify GHCI 1.0 rejects CMD_DISPATCH_BASE, CMD_BARRIER2, and BARRIER INVAL_L2. */
	m.adapter.is_v11 = 0;
	ghci_pkt_writer_init(&w, buf, 32u);
	assert(ghci_pkt_emit_dispatch_base(&w, 0u, 0u, 0u, 1u, 1u, 1u) == 0);
	assert(ghci_validate_flat_packets_ex(&m.adapter, buf, w.used_dwords) == STATUS_PRIVILEGE_NOT_HELD);

	ghci_pkt_writer_init(&w, buf, 32u);
	assert(ghci_pkt_emit_barrier(&w, GHCI_STAGE_BLT, GHCI_STAGE_CS, GHCI_BARRIER_FLAG_INVAL_L2) == 0);
	assert(ghci_validate_flat_packets_ex(&m.adapter, buf, w.used_dwords) == STATUS_INVALID_PARAMETER);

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
	assert(mock_dxgkrnl_init(&m, &cfg) == 0);

	/* Protected session creation + VRAM-only protected mapping check (§11.6). */
	assert(ghci_vm_create_ex(&m.adapter, 0, 1, &pvm) == STATUS_SUCCESS);
	assert(ghci_acquire_hw_session(&m.adapter, pvm) == STATUS_SUCCESS);
	assert((m.hw.last_session_open_flags & GHCI_SESSION_FLAG_PROTECTED) != 0);

	/* Protected mapping in usable VRAM succeeds; host or MEM_FW_VRAM fails. */
	assert(ghci_vm_map_range(&m.adapter, pvm, 0x200000ULL, 0x1000000000ULL, 4096u,
				 GHCI_VM_FLAG_READ | GHCI_VM_FLAG_WRITE | GHCI_VM_FLAG_PROTECTED) == STATUS_SUCCESS);
	assert((m.hw.last_vm_map_flags & GHCI_VM_FLAG_PROTECTED) != 0);
	assert(ghci_vm_map_range(&m.adapter, pvm, 0x210000ULL, 0x100000ULL, 4096u,
				 GHCI_VM_FLAG_READ | GHCI_VM_FLAG_PROTECTED) == STATUS_ACCESS_VIOLATION);
	assert(ghci_vm_map_range(&m.adapter, pvm, 0x220000ULL, 0x100F000000ULL, 4096u,
				 GHCI_VM_FLAG_READ | GHCI_VM_FLAG_PROTECTED) == STATUS_ACCESS_VIOLATION);
	ghci_vm_destroy(&m.adapter, pvm);

	/* Multi-DC display checks (3 DCs: 0, 1, 2). */
	assert(m.adapter.disp->display_count == 3u);
	assert(m.hw.cnt_disp_event_setup == 3u);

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
	assert(ghci_disp_validate_mode(&m.adapter, &mode_4k) == STATUS_NOT_SUPPORTED);

	/* Enable TMDS_SCRAMBLE and verify 4K60 commits cleanly on DC 2. */
	m.adapter.disp->tmds_scramble = 1u;
	assert(ghci_disp_validate_mode(&m.adapter, &mode_4k) == STATUS_SUCCESS);
	assert(ghci_disp_commit_mode(&m.adapter, 2u, &mode_4k, 0x1000000000ULL,
				     3840u * 4u, GHCI_FMT_B8G8R8A8_UNORM) == STATUS_SUCCESS);
	assert(m.hw.disp_dc_enabled[2] == 1u);

	/* Reject invalid display_id >= display_count. */
	assert(ghci_disp_flip(&m.adapter, 3u, 0x1000000000ULL, 3840u * 4u,
			      GHCI_FMT_B8G8R8A8_UNORM, 1u) == STATUS_INVALID_PARAMETER);

	/* Pre-flip FLUSH_L2 barrier emitted when l2_kb > 0. */
	{
		uint64_t before_bar = m.hw.cnt_barrier;
		assert(ghci_disp_flip(&m.adapter, 1u, 0x1000000000ULL, 3840u * 4u,
				      GHCI_FMT_B8G8R8A8_UNORM, 1u) == STATUS_SUCCESS);
		assert(m.hw.cnt_barrier == before_bar + 1u);
	}

	/* Inject VSync on DC 2 and GHCI_DISP_ERR_PROTECTED_SCANOUT on DC 1. */
	mock_ghci_hw_inject_disp_event(&m.hw, 2u, GHCI_DISP_EVENT_VSYNC, 0u);
	mock_ghci_hw_inject_disp_event(&m.hw, 1u, GHCI_DISP_EVENT_DISP_ERROR,
				       GHCI_DISP_ERR_PROTECTED_SCANOUT);
	ghci_disp_poll_events(&m.adapter);
	assert(m.vsync_events == 1u);
	assert(m.adapter.disp->dc[1].protected_scanout_errors == 1u);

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
	assert(ghci_d3d12_open_adapter(&info, &adp) == 0);
	assert(ghci_d3d12_device_create(adp, &dev) == 0);
	assert(dev->feature_level == 0xC000u);
	assert(ghci_d3d12_cmdlist_create(dev, 64u, &cl) == 0);
	assert(ghci_d3d12_cmdlist_dispatch_base(cl, 2u, 1u, 0u, 8u, 4u, 1u) == 0);
	assert(GHCI_HEADER_OPCODE(cl->storage[0]) == GHCI_CMD_DISPATCH_BASE);
	assert(ghci_d3d12_cmdlist_barrier2(cl, GHCI_STAGE2_COPY, GHCI_STAGE2_CS,
					   GHCI_ACCESS2_TRANSFER_WRITE,
					   GHCI_ACCESS2_SHADER_STORAGE_READ, 0u) == 0);
	assert(GHCI_HEADER_OPCODE(cl->storage[7]) == GHCI_CMD_BARRIER2);
	assert(ghci_d3d12_cmdlist_set_dynamic_state(cl, GHCI_DYNAMIC_STATE_DEPTH_EXT, 1u, 1u, 0u, 0u) == 0);
	assert(ghci_d3d12_cmdlist_close(cl) == 0);
	ghci_d3d12_cmdlist_destroy(cl);
	ghci_d3d12_device_destroy(dev);
	ghci_d3d12_close_adapter(adp);

	/* 2. GHCI 1.0 -> lowers BARRIER2 to CMD_BARRIER, DISPATCH_BASE(0) to CMD_DISPATCH. */
	memset(&info, 0, sizeof(info));
	info.magic = GHCI_UMD_IFACE_MAGIC;
	info.version = GHCI_UMD_IFACE_VERSION;
	info.has_v11 = 0u;
	assert(ghci_d3d12_open_adapter(&info, &adp) == 0);
	assert(ghci_d3d12_device_create(adp, &dev) == 0);
	assert(dev->feature_level == 0xB000u);
	assert(ghci_d3d12_cmdlist_create(dev, 64u, &cl) == 0);
	assert(ghci_d3d12_cmdlist_dispatch_base(cl, 1u, 0u, 0u, 4u, 1u, 1u) == -1);
	assert(ghci_d3d12_cmdlist_dispatch_base(cl, 0u, 0u, 0u, 4u, 1u, 1u) == 0);
	assert(GHCI_HEADER_OPCODE(cl->storage[0]) == GHCI_CMD_DISPATCH);
	assert(ghci_d3d12_cmdlist_barrier2(cl, GHCI_STAGE2_COPY, GHCI_STAGE2_CS,
					   GHCI_ACCESS2_TRANSFER_WRITE,
					   GHCI_ACCESS2_SHADER_STORAGE_READ, 0u) == 0);
	assert(GHCI_HEADER_OPCODE(cl->storage[4]) == GHCI_CMD_BARRIER);
	assert(ghci_d3d12_cmdlist_set_dynamic_state(cl, GHCI_DYNAMIC_STATE_DEPTH_EXT, 1u, 1u, 0u, 0u) == -1);
	ghci_d3d12_cmdlist_destroy(cl);
	ghci_d3d12_device_destroy(dev);
	ghci_d3d12_close_adapter(adp);
}

int
main(void)
{
	test_v10_vs_v11_caps_and_fallback();
	test_attach_invariants_3_2_0();
	test_flat_physical_local_vram_and_validator();
	test_protected_sessions_and_multi_dc_display();
	test_umd_d3d12_v11_vs_v10_lowering();

	printf("test_ghci_v11: ALL PASSED\n");
	return 0;
}
