/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cp_caps_tb: unit testbench for atg_cp_caps.
 * Tests capability block dwords 0..191 and direct output ports
 * against authoritative specification across
 * multiple architectural and feature configurations:
 *   - Full default configuration
 *   - HAS_TU = 0 (SAMPLE, FILTER_LINEAR, BLIT_SRC masked; EXT_CAP_FMT0 bits 16, 19..22 masked)
 *   - HAS_ROP = 0 (COLOR, BLEND, DEPTH, BLIT_DST masked; ROP_PACK, DUAL_SRC masked)
 *   - HAS_VF = 0 (VERTEX_BUFFER masked in OPTIMAL, LINEAR, BUFFER)
 *   - HAS_FMT_SRGB = 0 (formats 43, 50, 57, 148, 150, 152 all 0; EXT_CAP_FMT0 bit 9 masked)
 *   - HAS_FMT_RGB565 = 0 (formats 3, 4, 8 all 0)
 *   - HAS_TEX_ARRAY = 0 (EXT_CAP_FMT0 bit 19 masked)
 *   - HAS_TEX_3D_CUBE = 0 (EXT_CAP_FMT0 bits 20..21 masked)
 *   - HAS_TEX_TRILINEAR = 0 (EXT_CAP_FMT0 bit 22 masked)
 *   - LOCAL_BYTES = 0 (UMA=1, MEM capability absent) vs LOCAL_BYTES != 0 (UMA=0, MEM present)
 *   - HAS_PROT = 0 vs HAS_PROT = 1 (PROT_CAPS word, EXTCAP_PRESENT bit 9, DEVICE_CAPS bit 24)
 *   - HAS_BC, HAS_BC6H, HAS_BC7 (EXT_CAP_FMT0 bits 6:0 and the FMT words of
 *     formats 0x80..0x8F)
 *   - Format query port (fmt_idx / fmt_val) comparison
 *   - Out of bounds indexing (dw >= 192 returns 0)
 */

`timescale 1ns / 1ps
`default_nettype none

`include "atg_config.vh"

module atg_cp_caps_tb;
	reg clk;
	reg rst_n;
	integer errors;

	/* Clock generation */
	initial begin
		clk = 1'b0;
		forever #5 clk = ~clk;
	end

`define ATG_TB_DEF_VF_CACHE_LINES 4'd8

`ifdef CFG_TU_L1_CACHE_KB
`define ATG_TB_DEF_TU_L1_CACHE_KB 4'd`CFG_TU_L1_CACHE_KB
`else
`define ATG_TB_DEF_TU_L1_CACHE_KB 4'd0
`endif

`ifdef CFG_MC_L2_WAYS
`define ATG_TB_DEF_MC_L2_WAYS 8'd`CFG_MC_L2_WAYS
`else
`define ATG_TB_DEF_MC_L2_WAYS 8'd0
`endif

`ifdef CFG_MC_L2_CACHE_KB
`define ATG_TB_DEF_MC_L2_CACHE_KB 16'd`CFG_MC_L2_CACHE_KB
`else
`define ATG_TB_DEF_MC_L2_CACHE_KB 16'd0
`endif

	wire [31:0] exp_mem_cache_cfg = {
		`ATG_TB_DEF_VF_CACHE_LINES, `ATG_TB_DEF_TU_L1_CACHE_KB,
		`ATG_TB_DEF_MC_L2_WAYS, `ATG_TB_DEF_MC_L2_CACHE_KB
	};

	/* Shared read index and query port */
	reg [9:0] r_idx;
	reg [7:0] fmt_idx;

	/* DUT 1: Full / default capabilities */
	wire [31:0] r_data_full;
	wire [31:0] boot_caps_full, dev_caps_full, feat_full, fmt0_full;
	wire [31:0] warps_full, isa_full, gclk_full, vend_full, devid_full, sub_full;
	wire [31:0] ver_full, mem_full, prot_full, perf_full, limits_full, xcap_full;
	wire [31:0] fmt_val_full;

	atg_cp_caps #(
		.GCLK_HZ(32'd200000000),
		.VENDOR_ID(32'h414D4154),
		.DEVICE_ID(32'h41544731),
		.DEVICE_VERSION(32'h00000002),
		.NATIVE_ISA_ID(32'h47534931),
		.RESIDENT_WARPS(16'd64),
		.NREGS(8'd32),
		.LOCAL_BASE(32'd0),
		.LOCAL_BYTES(32'd0),
		.WINDOW_BYTES(32'd0),
		.HOST_LIMIT(32'd0),
		.SUBSYSTEM_VENDOR(16'h1234),
		.SUBSYSTEM_DEVICE(16'h5678),
		.MEM_CACHE_CFG(32'd0),
		.MRT_COUNT(4'd4),
		.VA_BITS(32),
		.PA_BITS(40),
		.NSU(4),
		.SU_NPHYS(8),
		.SU_PACKED(1),
		.SU_SUBGROUP(1),
		.SU_LDS_KB(64),
		.HAS_BLT(1),
		.BLT_SCALE(1),
		.BLT_BLEND(1),
		.BLT_TILE(1),
		.HAS_DISP(1),
		.DC_HAS_CURSOR(1),
		.HAS_TU(1),
		.TU_BILINEAR(1),
		.HAS_FFILT(1),
		.HAS_ROP(1),
		.HAS_ROP_PACK(1),
		.HAS_D16(1),
		.HAS_D24S8(1),
		.HAS_D32F(1),
		.HAS_STENCIL(1),
		.HAS_FBLEND(1),
		.HAS_VF(1),
		.HAS_TEX_ARRAY(1),
		.HAS_TEX_3D_CUBE(1),
		.HAS_TEX_TRILINEAR(1),
		.HAS_FMT_SRGB(1),
		.HAS_FMT_RGB565(1),
		.HAS_MESH(0),
		.HAS_ETC(0),
		.MS4(0),
		.HAS_PROT(0),
		.HAS_INDIRECT_DRAW(0),
		.HAS_SECONDARY_RING(0),
		.HAS_HW_WALKER(0),
		.PERF_SRC(32'hFFFF0801)
	) dut_full (
		.clk(clk), .rst_n(rst_n),
		.r_idx(r_idx), .r_data(r_data_full),
		.boot_caps(boot_caps_full), .device_caps(dev_caps_full),
		.ext_cap_feature(feat_full), .ext_cap_fmt0(fmt0_full),
		.resident_warps(warps_full), .native_isa_id(isa_full),
		.gclk_hz(gclk_full), .vendor_id(vend_full), .device_id(devid_full),
		.subsystem(sub_full), .device_version(ver_full),
		.mem_cache_cfg(mem_full), .prot_caps(prot_full),
		.fmt_limits(limits_full),
		.extcap_present(xcap_full),
		.fmt_idx(fmt_idx), .fmt_val(fmt_val_full)
	);

	/* GHCI 1.1 (GHCI_MINOR 1): Word 18 with and without an SU */
	wire [31:0] r_data_v11, r_data_v11_nosu;
	atg_cp_caps #(
		.GHCI_MINOR(1), .NSU(1)
	) dut_v11 (
		.clk(clk), .rst_n(rst_n),
		.r_idx(r_idx), .r_data(r_data_v11),
		.boot_caps(), .device_caps(), .ext_cap_feature(),
		.ext_cap_fmt0(), .resident_warps(), .native_isa_id(),
		.gclk_hz(), .vendor_id(), .device_id(), .subsystem(),
		.device_version(), .mem_cache_cfg(), .prot_caps(),
		.fmt_limits(), .extcap_present(),
		.fmt_idx(fmt_idx), .fmt_val()
	);
	atg_cp_caps #(
		.GHCI_MINOR(1), .NSU(0)
	) dut_v11_nosu (
		.clk(clk), .rst_n(rst_n),
		.r_idx(r_idx), .r_data(r_data_v11_nosu),
		.boot_caps(), .device_caps(), .ext_cap_feature(),
		.ext_cap_fmt0(), .resident_warps(), .native_isa_id(),
		.gclk_hz(), .vendor_id(), .device_id(), .subsystem(),
		.device_version(), .mem_cache_cfg(), .prot_caps(),
		.fmt_limits(), .extcap_present(),
		.fmt_idx(fmt_idx), .fmt_val()
	);

	/* DUT 2: HAS_TU = 0 */
	wire [31:0] r_data_no_tu, fmt0_no_tu, fmt_val_no_tu;
	atg_cp_caps #(
		.HAS_TU(0), .HAS_ROP(1), .HAS_VF(1),
		.HAS_FMT_SRGB(1), .HAS_FMT_RGB565(1),
		.TU_BILINEAR(1), .HAS_FFILT(1), .HAS_ROP_PACK(1),
		.HAS_D16(1), .HAS_D24S8(1), .HAS_D32F(1), .HAS_STENCIL(1), .HAS_FBLEND(1)
	) dut_no_tu (
		.clk(clk), .rst_n(rst_n),
		.r_idx(r_idx), .r_data(r_data_no_tu),
		.boot_caps(), .device_caps(), .ext_cap_feature(),
		.ext_cap_fmt0(fmt0_no_tu), .resident_warps(), .native_isa_id(),
		.gclk_hz(), .vendor_id(), .device_id(), .subsystem(),
		.device_version(), .mem_cache_cfg(), .prot_caps(),
		.fmt_limits(), .extcap_present(),
		.fmt_idx(fmt_idx), .fmt_val(fmt_val_no_tu)
	);

	/* DUT 3: HAS_ROP = 0 */
	wire [31:0] r_data_no_rop, dev_caps_no_rop, feat_no_rop, fmt_val_no_rop;
	atg_cp_caps #(
		.NSU(4), .HAS_TU(1), .HAS_ROP(0), .HAS_VF(1),
		.HAS_FMT_SRGB(1), .HAS_FMT_RGB565(1),
		.TU_BILINEAR(1), .HAS_FFILT(1), .HAS_ROP_PACK(1),
		.HAS_D16(1), .HAS_D24S8(1), .HAS_D32F(1), .HAS_STENCIL(1), .HAS_FBLEND(1),
		.ROP_DUAL_SOURCE(1)
	) dut_no_rop (
		.clk(clk), .rst_n(rst_n),
		.r_idx(r_idx), .r_data(r_data_no_rop),
		.boot_caps(), .device_caps(dev_caps_no_rop), .ext_cap_feature(feat_no_rop),
		.ext_cap_fmt0(), .resident_warps(), .native_isa_id(),
		.gclk_hz(), .vendor_id(), .device_id(), .subsystem(),
		.device_version(), .mem_cache_cfg(), .prot_caps(),
		.fmt_limits(), .extcap_present(),
		.fmt_idx(fmt_idx), .fmt_val(fmt_val_no_rop)
	);

	/* DUT 4: HAS_VF = 0 */
	wire [31:0] r_data_no_vf, fmt_val_no_vf;
	atg_cp_caps #(
		.NSU(4), .HAS_TU(1), .HAS_ROP(1), .HAS_VF(0),
		.HAS_FMT_SRGB(1), .HAS_FMT_RGB565(1),
		.TU_BILINEAR(1), .HAS_FFILT(1), .HAS_ROP_PACK(1),
		.HAS_D16(1), .HAS_D24S8(1), .HAS_D32F(1), .HAS_STENCIL(1), .HAS_FBLEND(1)
	) dut_no_vf (
		.clk(clk), .rst_n(rst_n),
		.r_idx(r_idx), .r_data(r_data_no_vf),
		.boot_caps(), .device_caps(), .ext_cap_feature(),
		.ext_cap_fmt0(), .resident_warps(), .native_isa_id(),
		.gclk_hz(), .vendor_id(), .device_id(), .subsystem(),
		.device_version(), .mem_cache_cfg(), .prot_caps(),
		.fmt_limits(), .extcap_present(),
		.fmt_idx(fmt_idx), .fmt_val(fmt_val_no_vf)
	);

	/* DUT 5: HAS_FMT_SRGB = 0 */
	wire [31:0] r_data_no_srgb, fmt0_no_srgb, fmt_val_no_srgb;
	atg_cp_caps #(
		.NSU(4), .HAS_TU(1), .HAS_ROP(1), .HAS_VF(1),
		.HAS_FMT_SRGB(0), .HAS_FMT_RGB565(1),
		.TU_BILINEAR(1), .HAS_FFILT(1), .HAS_ROP_PACK(1),
		.HAS_D16(1), .HAS_D24S8(1), .HAS_D32F(1), .HAS_STENCIL(1), .HAS_FBLEND(1)
	) dut_no_srgb (
		.clk(clk), .rst_n(rst_n),
		.r_idx(r_idx), .r_data(r_data_no_srgb),
		.boot_caps(), .device_caps(), .ext_cap_feature(),
		.ext_cap_fmt0(fmt0_no_srgb), .resident_warps(), .native_isa_id(),
		.gclk_hz(), .vendor_id(), .device_id(), .subsystem(),
		.device_version(), .mem_cache_cfg(), .prot_caps(),
		.fmt_limits(), .extcap_present(),
		.fmt_idx(fmt_idx), .fmt_val(fmt_val_no_srgb)
	);

	/* DUT 6: HAS_FMT_RGB565 = 0 */
	wire [31:0] r_data_no_rgb565, fmt_val_no_rgb565;
	atg_cp_caps #(
		.NSU(4), .HAS_TU(1), .HAS_ROP(1), .HAS_VF(1),
		.HAS_FMT_SRGB(1), .HAS_FMT_RGB565(0),
		.TU_BILINEAR(1), .HAS_FFILT(1), .HAS_ROP_PACK(1),
		.HAS_D16(1), .HAS_D24S8(1), .HAS_D32F(1), .HAS_STENCIL(1), .HAS_FBLEND(1)
	) dut_no_rgb565 (
		.clk(clk), .rst_n(rst_n),
		.r_idx(r_idx), .r_data(r_data_no_rgb565),
		.boot_caps(), .device_caps(), .ext_cap_feature(),
		.ext_cap_fmt0(), .resident_warps(), .native_isa_id(),
		.gclk_hz(), .vendor_id(), .device_id(), .subsystem(),
		.device_version(), .mem_cache_cfg(), .prot_caps(),
		.fmt_limits(), .extcap_present(),
		.fmt_idx(fmt_idx), .fmt_val(fmt_val_no_rgb565)
	);

	/* DUT 7: Texture dimensional caps (ARRAY=0, 3D_CUBE=0, TRILINEAR=0) */
	wire [31:0] fmt0_no_array, fmt0_no_3d, fmt0_no_tri;
	atg_cp_caps #(
		.HAS_TU(1), .HAS_TEX_ARRAY(0), .HAS_TEX_3D_CUBE(1), .HAS_TEX_TRILINEAR(1)
	) dut_no_array (
		.clk(clk), .rst_n(rst_n),
		.r_idx(r_idx), .r_data(),
		.boot_caps(), .device_caps(), .ext_cap_feature(),
		.ext_cap_fmt0(fmt0_no_array), .resident_warps(), .native_isa_id(),
		.gclk_hz(), .vendor_id(), .device_id(), .subsystem(),
		.device_version(), .mem_cache_cfg(), .prot_caps(),
		.fmt_limits(), .extcap_present(),
		.fmt_idx(fmt_idx), .fmt_val()
	);
	atg_cp_caps #(
		.HAS_TU(1), .HAS_TEX_ARRAY(1), .HAS_TEX_3D_CUBE(0), .HAS_TEX_TRILINEAR(1)
	) dut_no_3d (
		.clk(clk), .rst_n(rst_n),
		.r_idx(r_idx), .r_data(),
		.boot_caps(), .device_caps(), .ext_cap_feature(),
		.ext_cap_fmt0(fmt0_no_3d), .resident_warps(), .native_isa_id(),
		.gclk_hz(), .vendor_id(), .device_id(), .subsystem(),
		.device_version(), .mem_cache_cfg(), .prot_caps(),
		.fmt_limits(), .extcap_present(),
		.fmt_idx(fmt_idx), .fmt_val()
	);
	atg_cp_caps #(
		.HAS_TU(1), .HAS_TEX_ARRAY(1), .HAS_TEX_3D_CUBE(1), .HAS_TEX_TRILINEAR(0)
	) dut_no_tri (
		.clk(clk), .rst_n(rst_n),
		.r_idx(r_idx), .r_data(),
		.boot_caps(), .device_caps(), .ext_cap_feature(),
		.ext_cap_fmt0(fmt0_no_tri), .resident_warps(), .native_isa_id(),
		.gclk_hz(), .vendor_id(), .device_id(), .subsystem(),
		.device_version(), .mem_cache_cfg(), .prot_caps(),
		.fmt_limits(), .extcap_present(),
		.fmt_idx(fmt_idx), .fmt_val()
	);

	/* DUT 8: Local memory present */
	wire [31:0] r_data_mem, dev_caps_mem, mem_cfg_mem, xcap_mem;
	atg_cp_caps #(
		.LOCAL_BASE(32'h10000000),
		.LOCAL_BYTES(32'h08000000),
		.MEM_CACHE_CFG(32'h12345678)
	) dut_local_mem (
		.clk(clk), .rst_n(rst_n),
		.r_idx(r_idx), .r_data(r_data_mem),
		.boot_caps(), .device_caps(dev_caps_mem), .ext_cap_feature(),
		.ext_cap_fmt0(), .resident_warps(), .native_isa_id(),
		.gclk_hz(), .vendor_id(), .device_id(), .subsystem(),
		.device_version(), .mem_cache_cfg(mem_cfg_mem), .prot_caps(),
		.fmt_limits(), .extcap_present(xcap_mem),
		.fmt_idx(fmt_idx), .fmt_val()
	);

	/* DUT 9: Session protection present */
	wire [31:0] r_data_prot, dev_caps_prot, prot_caps_prot, xcap_prot;
	atg_cp_caps #(
		.HAS_PROT(1),
		.PROT_SLOTS(8'd31),
		.PROT_GRANTS(16'd8)
	) dut_prot (
		.clk(clk), .rst_n(rst_n),
		.r_idx(r_idx), .r_data(r_data_prot),
		.boot_caps(), .device_caps(dev_caps_prot), .ext_cap_feature(),
		.ext_cap_fmt0(), .resident_warps(), .native_isa_id(),
		.gclk_hz(), .vendor_id(), .device_id(), .subsystem(),
		.device_version(), .mem_cache_cfg(), .prot_caps(prot_caps_prot),
		.fmt_limits(), .extcap_present(xcap_prot),
		.fmt_idx(fmt_idx), .fmt_val()
	);

	/* DUT 10..13: GHCI 1.1 optional polygon mode, D32S8, and S8 gates */
	wire [31:0] r_data_v11_def, fmt_val_v11_def;
	wire [31:0] r_data_v11_opt, fmt_val_v11_opt;
	wire [31:0] r_data_v11_no_rx;
	wire [31:0] r_data_v10_opt;
	atg_cp_caps #(
		.GHCI_MINOR(1),
		.MRT_COUNT(4'd4),
		.NSU(4),
		.HAS_BLT(1),
		.HAS_DISP(1),
		.HAS_TU(1),
		.TU_BILINEAR(1),
		.HAS_FFILT(1),
		.HAS_ROP(1),
		.HAS_D16(1),
		.HAS_D24S8(1),
		.HAS_D32F(1),
		.HAS_STENCIL(1),
		.HAS_VF(1),
		.HAS_RX(1)
	) dut_v11_def (
		.clk(clk), .rst_n(rst_n),
		.r_idx(r_idx), .r_data(r_data_v11_def), .cap_dwords_out(),
		.boot_caps(), .device_caps(), .ext_cap_feature(),
		.ext_cap_fmt0(), .resident_warps(), .native_isa_id(),
		.gclk_hz(), .vendor_id(), .device_id(), .subsystem(),
		.device_version(), .mem_cache_cfg(), .prot_caps(),
		.fmt_limits(), .extcap_present(),
		.fmt_idx(fmt_idx), .fmt_val(fmt_val_v11_def)
	);
	atg_cp_caps #(
		.GHCI_MINOR(1),
		.MRT_COUNT(4'd4),
		.NSU(4),
		.HAS_BLT(1),
		.HAS_DISP(1),
		.HAS_TU(1),
		.TU_BILINEAR(1),
		.HAS_FFILT(1),
		.HAS_ROP(1),
		.HAS_D16(1),
		.HAS_D24S8(1),
		.HAS_D32F(1),
		.HAS_STENCIL(1),
		.HAS_D32S8(1),
		.HAS_S8(1),
		.HAS_VF(1),
		.HAS_RX(1),
		.RX_ENABLE_POLYGON_MODE(1)
	) dut_v11_opt (
		.clk(clk), .rst_n(rst_n),
		.r_idx(r_idx), .r_data(r_data_v11_opt), .cap_dwords_out(),
		.boot_caps(), .device_caps(), .ext_cap_feature(),
		.ext_cap_fmt0(), .resident_warps(), .native_isa_id(),
		.gclk_hz(), .vendor_id(), .device_id(), .subsystem(),
		.device_version(), .mem_cache_cfg(), .prot_caps(),
		.fmt_limits(), .extcap_present(),
		.fmt_idx(fmt_idx), .fmt_val(fmt_val_v11_opt)
	);
	atg_cp_caps #(
		.GHCI_MINOR(1),
		.NSU(4),
		.HAS_RX(0),
		.RX_ENABLE_POLYGON_MODE(1)
	) dut_v11_no_rx (
		.clk(clk), .rst_n(rst_n),
		.r_idx(r_idx), .r_data(r_data_v11_no_rx), .cap_dwords_out(),
		.boot_caps(), .device_caps(), .ext_cap_feature(),
		.ext_cap_fmt0(), .resident_warps(), .native_isa_id(),
		.gclk_hz(), .vendor_id(), .device_id(), .subsystem(),
		.device_version(), .mem_cache_cfg(), .prot_caps(),
		.fmt_limits(), .extcap_present(),
		.fmt_idx(fmt_idx), .fmt_val()
	);
	atg_cp_caps #(
		.GHCI_MINOR(0),
		.MRT_COUNT(4'd4),
		.NSU(4),
		.HAS_TU(1),
		.HAS_FFILT(1),
		.HAS_ROP(1),
		.HAS_D32F(1),
		.HAS_STENCIL(1),
		.HAS_D32S8(1),
		.HAS_S8(1),
		.HAS_VF(1),
		.HAS_RX(1),
		.RX_ENABLE_POLYGON_MODE(1)
	) dut_v10_opt (
		.clk(clk), .rst_n(rst_n),
		.r_idx(r_idx), .r_data(r_data_v10_opt), .cap_dwords_out(),
		.boot_caps(), .device_caps(), .ext_cap_feature(),
		.ext_cap_fmt0(), .resident_warps(), .native_isa_id(),
		.gclk_hz(), .vendor_id(), .device_id(), .subsystem(),
		.device_version(), .mem_cache_cfg(), .prot_caps(),
		.fmt_limits(), .extcap_present(),
		.fmt_idx(fmt_idx), .fmt_val()
	);

	reg [7:0] bc_id;
	reg [127:0] bc_desc;

	wire [31:0] r_data_bc_only, fmt0_bc_only, fmt_val_bc_only;
	atg_cp_caps #(
		.NSU(4), .HAS_TU(1), .TU_BILINEAR(1), .HAS_FFILT(1),
		.HAS_FMT_SRGB(1),
		.HAS_BC(1), .HAS_BC6H(0), .HAS_BC7(0)
	) dut_bc_only (
		.clk(clk), .rst_n(rst_n),
		.r_idx(r_idx), .r_data(r_data_bc_only),
		.boot_caps(), .device_caps(), .ext_cap_feature(),
		.ext_cap_fmt0(fmt0_bc_only), .resident_warps(), .native_isa_id(),
		.gclk_hz(), .vendor_id(), .device_id(), .subsystem(),
		.device_version(), .mem_cache_cfg(), .prot_caps(),
		.fmt_limits(), .extcap_present(),
		.fmt_idx(fmt_idx), .fmt_val(fmt_val_bc_only)
	);

	wire [31:0] r_data_bc6h, fmt0_bc6h, fmt_val_bc6h;
	atg_cp_caps #(
		.NSU(4), .HAS_TU(1), .TU_BILINEAR(1), .HAS_FFILT(1),
		.HAS_FMT_SRGB(1),
		.HAS_BC(1), .HAS_BC6H(1), .HAS_BC7(0)
	) dut_bc6h (
		.clk(clk), .rst_n(rst_n),
		.r_idx(r_idx), .r_data(r_data_bc6h),
		.boot_caps(), .device_caps(), .ext_cap_feature(),
		.ext_cap_fmt0(fmt0_bc6h), .resident_warps(), .native_isa_id(),
		.gclk_hz(), .vendor_id(), .device_id(), .subsystem(),
		.device_version(), .mem_cache_cfg(), .prot_caps(),
		.fmt_limits(), .extcap_present(),
		.fmt_idx(fmt_idx), .fmt_val(fmt_val_bc6h)
	);

	wire [31:0] r_data_bc7, fmt0_bc7, fmt_val_bc7;
	atg_cp_caps #(
		.NSU(4), .HAS_TU(1), .TU_BILINEAR(1), .HAS_FFILT(1),
		.HAS_FMT_SRGB(1),
		.HAS_BC(1), .HAS_BC6H(0), .HAS_BC7(1)
	) dut_bc7 (
		.clk(clk), .rst_n(rst_n),
		.r_idx(r_idx), .r_data(r_data_bc7),
		.boot_caps(), .device_caps(), .ext_cap_feature(),
		.ext_cap_fmt0(fmt0_bc7), .resident_warps(), .native_isa_id(),
		.gclk_hz(), .vendor_id(), .device_id(), .subsystem(),
		.device_version(), .mem_cache_cfg(), .prot_caps(),
		.fmt_limits(), .extcap_present(),
		.fmt_idx(fmt_idx), .fmt_val(fmt_val_bc7)
	);

	wire [31:0] r_data_bc_all, fmt0_bc_all, fmt_val_bc_all;
	atg_cp_caps #(
		.NSU(4), .HAS_TU(1), .TU_BILINEAR(1), .HAS_FFILT(1),
		.HAS_FMT_SRGB(1),
		.HAS_BC(1), .HAS_BC6H(1), .HAS_BC7(1)
	) dut_bc_all (
		.clk(clk), .rst_n(rst_n),
		.r_idx(r_idx), .r_data(r_data_bc_all),
		.boot_caps(), .device_caps(), .ext_cap_feature(),
		.ext_cap_fmt0(fmt0_bc_all), .resident_warps(), .native_isa_id(),
		.gclk_hz(), .vendor_id(), .device_id(), .subsystem(),
		.device_version(), .mem_cache_cfg(), .prot_caps(),
		.fmt_limits(), .extcap_present(),
		.fmt_idx(fmt_idx), .fmt_val(fmt_val_bc_all)
	);

	wire [31:0] r_data_bc_off, fmt0_bc_off, fmt_val_bc_off;
	atg_cp_caps #(
		.NSU(4), .HAS_TU(1), .TU_BILINEAR(1), .HAS_FFILT(1),
		.HAS_FMT_SRGB(1),
		.HAS_BC(0), .HAS_BC6H(1), .HAS_BC7(1)
	) dut_bc_off (
		.clk(clk), .rst_n(rst_n),
		.r_idx(r_idx), .r_data(r_data_bc_off),
		.boot_caps(), .device_caps(), .ext_cap_feature(),
		.ext_cap_fmt0(fmt0_bc_off), .resident_warps(), .native_isa_id(),
		.gclk_hz(), .vendor_id(), .device_id(), .subsystem(),
		.device_version(), .mem_cache_cfg(), .prot_caps(),
		.fmt_limits(), .extcap_present(),
		.fmt_idx(fmt_idx), .fmt_val(fmt_val_bc_off)
	);

	/* Check helper task */
	task check_val;
		input [31:0] act;
		input [31:0] exp;
		input [127:0] desc;
		begin
			if (act !== exp) begin
				$display("FAIL: %0s: expected 0x%08X, got 0x%08X", desc, exp, act);
				errors = errors + 1;
			end
		end
	endtask

	initial begin
		errors = 0;
		rst_n = 1'b0;
		r_idx = 9'd0;
		fmt_idx = 8'd0;
		#20;
		rst_n = 1'b1;
		#10;

		/* ------------------------------------------------------------- */
		/* Test 1: Full configuration headers & registers (dw 0..31)     */
		/* ------------------------------------------------------------- */
		/* dw 0: BLOCK_ID = 0x50414347 ("GCAP") */
		r_idx = 9'd0; #1;
		check_val(r_data_full, 32'h50414347, "dw0 BLOCK_ID");

		/* dw 1: BLOCK_INFO = [15:0] 1, [31:16] 192 */
		r_idx = 9'd1; #1;
		check_val(r_data_full, {16'd192, 16'd1}, "dw1 BLOCK_INFO");

		/* dw 2: DEVICE_CAPS */
		r_idx = 9'd2; #1;
		check_val(r_data_full, dev_caps_full, "dw2 DEVICE_CAPS matches port");
		check_val(boot_caps_full, 32'h00000201, "boot_caps layout [0]=1, [11:8]=VA_ENC");
		check_val(dev_caps_full[0], 1'b1, "dw2 DEVICE_CAPS[0] UMA when LOCAL_BYTES=0");
		check_val(dev_caps_full[29], 1'b1, "dw2 DEVICE_CAPS[29] BLT");
		check_val(dev_caps_full[26], 1'b1, "dw2 DEVICE_CAPS[26] ROP_PACK");
		check_val(dev_caps_full[25], 1'b1, "dw2 DEVICE_CAPS[25] FFILT");
		check_val(dev_caps_full[23:16], 8'd4, "dw2 DEVICE_CAPS[23:16] NUM_SU");
		check_val(dev_caps_full[15:8], 8'd8, "dw2 DEVICE_CAPS[15:8] PHYS_LANES");
		check_val(dev_caps_full[7], 1'b1, "dw2 DEVICE_CAPS[7] GSI1");
		check_val(dev_caps_full[6], 1'b1, "dw2 DEVICE_CAPS[6] FP16");

		/* dw 3: EXT_CAP_FEATURE */
		r_idx = 9'd3; #1;
		check_val(r_data_full, feat_full, "dw3 EXT_CAP_FEATURE matches port");
		check_val(feat_full[31], 1'b1, "dw3 EXT_CAP_FEATURE[31] BLT_SCALE");
		check_val(feat_full[30], 1'b1, "dw3 EXT_CAP_FEATURE[30] CLIP_POLY");
		check_val(feat_full[29], 1'b1, "dw3 EXT_CAP_FEATURE[29] SUBGROUP");
		check_val(feat_full[28], 1'b1, "dw3 EXT_CAP_FEATURE[28] FP16");
		check_val(feat_full[27:20], 8'd64, "dw3 EXT_CAP_FEATURE[27:20] LDS_KB");
		check_val(feat_full[19:16], 4'd4, "dw3 EXT_CAP_FEATURE[19:16] MAX_MRT");
		check_val(feat_full[15], 1'b1, "dw3 EXT_CAP_FEATURE[15] MRT_BLEND");
		check_val(feat_full[13], 1'b0, "dw3 EXT_CAP_FEATURE[13] reserved 0");

		/* dw 4: EXT_CAP_FMT0 (Format capabilities: [19] ARRAY, [20] 3D, [21] CUBE, [22] TRILINEAR, [11]=0) */
		r_idx = 9'd4; #1;
		check_val(r_data_full, fmt0_full, "dw4 EXT_CAP_FMT0 matches port");
		check_val(fmt0_full[22], 1'b1, "dw4 EXT_CAP_FMT0[22] TEX_TRILINEAR");
		check_val(fmt0_full[21], 1'b1, "dw4 EXT_CAP_FMT0[21] TEX_CUBE");
		check_val(fmt0_full[20], 1'b1, "dw4 EXT_CAP_FMT0[20] TEX_3D");
		check_val(fmt0_full[19], 1'b1, "dw4 EXT_CAP_FMT0[19] TEX_ARRAY");
		check_val(fmt0_full[18], 1'b1, "dw4 EXT_CAP_FMT0[18] BLT_TILE");
		check_val(fmt0_full[17], 1'b1, "dw4 EXT_CAP_FMT0[17] BLT_BLEND");
		check_val(fmt0_full[16], 1'b1, "dw4 EXT_CAP_FMT0[16] TU_BILINEAR");
		check_val(fmt0_full[15:12], 4'd4, "dw4 EXT_CAP_FMT0[15:12] MAX_MRT");
		check_val(fmt0_full[11], 1'b1, "dw4 EXT_CAP_FMT0[11] FFILT_FP32");
		check_val(fmt0_full[10], 1'b1, "dw4 EXT_CAP_FMT0[10] FFILT_FP16");
		check_val(fmt0_full[9], 1'b1, "dw4 EXT_CAP_FMT0[9] SRGB");
		check_val(fmt0_full[31:23], 9'd0, "dw4 EXT_CAP_FMT0[31:23] must be 0");

		/* dw 5: RESIDENT_WARPS ({8'd0, NREGS, RESIDENT_WARPS}) */
		r_idx = 9'd5; #1;
		check_val(r_data_full, {8'd0, 8'd32, 16'd64}, "dw5 RESIDENT_WARPS");
		check_val(warps_full, {8'd0, 8'd32, 16'd64}, "resident_warps port");

		/* dw 6: NATIVE_ISA_ID (0x47534931) */
		r_idx = 9'd6; #1;
		check_val(r_data_full, 32'h47534931, "dw6 NATIVE_ISA_ID");
		check_val(isa_full, 32'h47534931, "native_isa_id port");

		/* dw 7: GCLK_HZ */
		r_idx = 9'd7; #1;
		check_val(r_data_full, 32'd200000000, "dw7 GCLK_HZ");
		check_val(gclk_full, 32'd200000000, "gclk_hz port");

		/* dw 8: VENDOR_ID */
		r_idx = 9'd8; #1;
		check_val(r_data_full, 32'h00004154, "dw8 VENDOR_ID");
		check_val(vend_full, 32'h00004154, "vendor_id port");

		/* dw 9: DEVICE_ID */
		r_idx = 9'd9; #1;
		check_val(r_data_full, 32'h00004731, "dw9 DEVICE_ID");
		check_val(devid_full, 32'h00004731, "device_id port");

		/* dw 10: SUBSYSTEM ({SUBSYSTEM_DEVICE, SUBSYSTEM_VENDOR}) */
		r_idx = 9'd10; #1;
		check_val(r_data_full, {16'h5678, 16'h1234}, "dw10 SUBSYSTEM");
		check_val(sub_full, {16'h5678, 16'h1234}, "subsystem port");

		/* dw 11: DEVICE_VERSION */
		r_idx = 9'd11; #1;
		check_val(r_data_full, 32'h00000002, "dw11 DEVICE_VERSION");
		check_val(ver_full, 32'h00000002, "device_version port");

		/* dw 12: MEM_CACHE_CFG (dut_full uses module parameter defaults: VF=8, TU_L1=8, HAS_L2=0) */
		r_idx = 9'd12; #1;
		check_val(r_data_full, 32'h88000000, "dw12 MEM_CACHE_CFG");
		check_val(mem_full, 32'h88000000, "mem_cache_cfg port");

		/* dw 13: PROT_CAPS (0 when HAS_PROT=0) */
		r_idx = 9'd13; #1;
		check_val(r_data_full, 32'd0, "dw13 PROT_CAPS (HAS_PROT=0)");
		check_val(prot_full, 32'd0, "prot_caps port");

		/* dw 14: SESSION_LIMITS (W25: 0 when !HAS_MMU && !HAS_PROT) */
		r_idx = 9'd14; #1;
		check_val(r_data_full, 32'd0, "dw14 SESSION_LIMITS (no MMU/PROT)");

		/* dw 15: FMT_LIMITS ([3:0] colour attachments = 4, rest 0) */
		r_idx = 9'd15; #1;
		check_val(r_data_full, {28'd0, 4'd4}, "dw15 FMT_LIMITS");
		check_val(limits_full, {28'd0, 4'd4}, "fmt_limits port");

		/* dw 16: FMT_FIRST (32) */
		r_idx = 9'd16; #1;
		check_val(r_data_full, 32'd32, "dw16 FMT_FIRST");

		/* dw 17: FMT_COUNT (160) */
		r_idx = 9'd17; #1;
		check_val(r_data_full, 32'd160, "dw17 FMT_COUNT");

		/* dw 18: Reserved 0 (port xcap_* kept for internal XCAP decode check) */
		r_idx = 9'd18; #1;
		check_val(r_data_full, 32'd0, "dw18 reserved 0");
		check_val(xcap_full[3], 1'b1, "xcap port bit 3 PERF");
		check_val(xcap_full[4], 1'b1, "xcap port bit 4 VEND");
		check_val(xcap_full[10], 1'b1, "xcap port bit 10 FMT");
		check_val(xcap_full[8], 1'b0, "xcap port bit 8 MEM (absent when LOCAL_BYTES=0)");
		check_val(xcap_full[9], 1'b0, "xcap port bit 9 PROT (absent when HAS_PROT=0)");

		/* dw 19..31: Extended stage/display/desc/tex/timestamp capabilities */
		r_idx = 9'd19; #1; check_val(r_data_full, 32'd0, "dw19 SHADER_STAGES (MESH=0)");
		r_idx = 9'd20; #1; check_val(r_data_full, 32'd0, "dw20 STAGE_LIMITS 0");
		r_idx = 9'd21; #1; check_val(r_data_full, 32'd0, "dw21 DISP_PCLK_MIN_KHZ 0");
		r_idx = 9'd22; #1; check_val(r_data_full, 32'd0, "dw22 DISP_PCLK_MAX_KHZ 0");
		r_idx = 9'd23; #1; check_val(r_data_full, 32'h022403E8, "dw23 DISP_PCLK_INFO");
		r_idx = 9'd24; #1; check_val(r_data_full, {16'd2200, 16'd1920}, "dw24 DISP_LIMITS_H");
		r_idx = 9'd25; #1; check_val(r_data_full, {16'd1125, 16'd1080}, "dw25 DISP_LIMITS_V");
		r_idx = 9'd26; #1; check_val(r_data_full, 32'h000D2008, "dw26 DESC_LIMITS");
		r_idx = 9'd27; #1; check_val(r_data_full, {16'd16384, 12'd2047, 4'd15}, "dw27 TEX_LIMITS");
		r_idx = 9'd28; #1; check_val(r_data_full, 32'h00010101, "dw28 DISP_MIN_H_BLANK");
		r_idx = 9'd29; #1; check_val(r_data_full, 32'h00010101, "dw29 DISP_MIN_V_BLANK");
		r_idx = 9'd30; #1; check_val(r_data_full, 32'd200000000, "dw30 TIMESTAMP_HZ");
		r_idx = 9'd31; #1; check_val(r_data_full, 32'd2048, "dw31 TEX_LIMITS_3D");

		/* ------------------------------------------------------------- */
		/* Test 2: Full configuration format table (dw 32..191)          */
		/* ------------------------------------------------------------- */
		/* Format 0x02 (R5G6B5_UNORM_P16, dw 34):
		 * OPTIMAL = 0x0CF, LINEAR = 0x0CF, BUFFER = 0, SCANOUT = 1 => 0x00419ECF */
		r_idx = 9'd34; fmt_idx = 8'h02; #1;
		check_val(r_data_full, 32'h00419ECF, "dw34 (FMT 0x02 R5G6B5)");
		check_val(fmt_val_full, 32'h00419ECF, "fmt_val port for FMT 0x02");

		/* Format 0x20 (R8G8B8A8_UNORM, dw 64):
		 * OPTIMAL = 0x0CF, LINEAR = 0x1CF, BUFFER = 0xA (STORAGE_TEXEL|VERTEX), SCANOUT = 1 => 0x006B9ECF */
		r_idx = 9'd64; fmt_idx = 8'h20; #1;
		check_val(r_data_full, 32'h006B9ECF, "dw64 (FMT 0x20 RGBA8_UNORM)");
		check_val(fmt_val_full, 32'h006B9ECF, "fmt_val port for FMT 0x20");

		/* Format 0x24 (R8G8B8A8_SRGB, dw 68):
		 * OPTIMAL = 0x0CF, LINEAR = 0x0CF, BUFFER = 0, SCANOUT = 1 => 0x00419ECF */
		r_idx = 9'd68; fmt_idx = 8'h24; #1;
		check_val(r_data_full, 32'h00419ECF, "dw68 (FMT 0x24 RGBA8_SRGB)");
		check_val(fmt_val_full, 32'h00419ECF, "fmt_val port for FMT 0x24");

		/* Format 0x70 (D16_UNORM, dw 144):
		 * OPTIMAL = 0x013, LINEAR = 0x013, BUFFER = 0, SCANOUT = 0 => 0x00002613 */
		r_idx = 9'd144; fmt_idx = 8'h70; #1;
		check_val(r_data_full, 32'h00002613, "dw144 (FMT 0x70 D16_UNORM)");
		check_val(fmt_val_full, 32'h00002613, "fmt_val port for FMT 0x70");

		/* dw 186..191: Unpopulated standard slots 0x9A..0x9F (must be 0) */
		r_idx = 9'd189; #1; check_val(r_data_full, 32'd0, "dw189 unpopulated 0");
		r_idx = 9'd190; #1; check_val(r_data_full, 32'd0, "dw190 unpopulated 0");
		r_idx = 9'd191; #1; check_val(r_data_full, 32'd0, "dw191 unpopulated 0");

		/* dw >= 192: Out of bounds (must be 0) */
		r_idx = 9'd192; #1; check_val(r_data_full, 32'd0, "dw192 out of bounds 0");
		r_idx = 9'd255; #1; check_val(r_data_full, 32'd0, "dw255 out of bounds 0");
		r_idx = 9'd511; #1; check_val(r_data_full, 32'd0, "dw511 out of bounds 0");

		/* ------------------------------------------------------------- */
		/* Test 3: HAS_TU = 0 (texture sampling disabled)                */
		/* ------------------------------------------------------------- */
		/* EXT_CAP_FMT0: bits 16, 19, 20, 21, 22 must be 0 */
		check_val(fmt0_no_tu[16], 1'b0, "no_tu FMT0[16] TU_BILINEAR is 0");
		check_val(fmt0_no_tu[19], 1'b0, "no_tu FMT0[19] TEX_ARRAY is 0");
		check_val(fmt0_no_tu[20], 1'b0, "no_tu FMT0[20] TEX_3D is 0");
		check_val(fmt0_no_tu[21], 1'b0, "no_tu FMT0[21] TEX_CUBE is 0");
		check_val(fmt0_no_tu[22], 1'b0, "no_tu FMT0[22] TEX_TRILINEAR is 0");

		/* Formats under HAS_TU=0 (dut_no_tu has HAS_BLT=0, NSU=0, HAS_DISP=0):
		 * SAMPLE(0), FILTER(1) masked to 0 */
		/* Format 0x02 (R5G6B5): OPTIMAL = 0x00C, LINEAR = 0x00C => 0x0000180C */
		r_idx = 9'd34; fmt_idx = 8'h02; #1;
		check_val(r_data_no_tu, 32'h0000180C, "no_tu dw34 (FMT 0x02)");
		check_val(fmt_val_no_tu, 32'h0000180C, "no_tu fmt_val for FMT 0x02");

		/* Format 0x20 (RGBA8_UNORM): OPTIMAL = 0x00C, LINEAR = 0x00C, BUFFER_VERTEX(21) = 1 => 0x0020180C */
		r_idx = 9'd64; fmt_idx = 8'h20; #1;
		check_val(r_data_no_tu, 32'h0020180C, "no_tu dw64 (FMT 0x20)");
		check_val(fmt_val_no_tu, 32'h0020180C, "no_tu fmt_val for FMT 0x20");

		/* ------------------------------------------------------------- */
		/* Test 4: HAS_ROP = 0 (raster operations disabled)               */
		/* ------------------------------------------------------------- */
		/* DEVICE_CAPS: bit 26 ROP_PACK = 0, bit 5 DUAL_SRC = 0 */
		check_val(dev_caps_no_rop[26], 1'b0, "no_rop DEVICE_CAPS[26] ROP_PACK is 0");
		check_val(dev_caps_no_rop[5], 1'b0, "no_rop DEVICE_CAPS[5] DUAL_SRC is 0");
		check_val(feat_no_rop[8], 1'b0, "no_rop EXT_CAP_FEATURE[8] DUAL_SRC is 0");

		/* Formats under HAS_ROP=0 (dut_no_rop has HAS_BLT=0, NSU=0, HAS_DISP=0):
		 * COLOR(2), BLEND(3), DEPTH(4) masked to 0 */
		/* Format 0x02 (R5G6B5): OPTIMAL = 0x003, LINEAR = 0x003 => 0x00000603 */
		r_idx = 9'd34; fmt_idx = 8'h02; #1;
		check_val(r_data_no_rop, 32'h00000603, "no_rop dw34 (FMT 0x02)");
		check_val(fmt_val_no_rop, 32'h00000603, "no_rop fmt_val for FMT 0x02");

		/* Format 0x70 (D16_UNORM): OPTIMAL = 0x003, LINEAR = 0x003 => 0x00000603 */
		r_idx = 9'd144; fmt_idx = 8'h70; #1;
		check_val(r_data_no_rop, 32'h00000603, "no_rop dw144 (FMT 0x70 Depth)");

		/* ------------------------------------------------------------- */
		/* Test 5: HAS_VF = 0 (vertex fetch disabled)                    */
		/* ------------------------------------------------------------- */
		/* Formats under HAS_VF=0 (dut_no_vf has NSU=4, HAS_BLT=0, HAS_DISP=0):
		 * BUFFER_VERTEX(21) masked to 0; LINEAR_STORAGE_IMAGE(17) and BUFFER_STORAGE_TEXEL(19) set for NSU!=0 */
		/* Format 0x20 (RGBA8_UNORM): OPTIMAL = 0x00F, LINEAR = 0x10F, BUFFER = 0x2 => 0x000A1E0F */
		r_idx = 9'd64; fmt_idx = 8'h20; #1;
		check_val(r_data_no_vf, 32'h000A1E0F, "no_vf dw64 (FMT 0x20 VERTEX masked)");
		check_val(fmt_val_no_vf, 32'h000A1E0F, "no_vf fmt_val for FMT 0x20");

		/* ------------------------------------------------------------- */
		/* Test 6: HAS_FMT_SRGB = 0 (sRGB formats disabled)              */
		/* ------------------------------------------------------------- */
		/* EXT_CAP_FMT0: bit 9 SRGB = 0 */
		check_val(fmt0_no_srgb[9], 1'b0, "no_srgb EXT_CAP_FMT0[9] SRGB is 0");

		/* Formats 0x24, 0x2C, 0x91, 0x93, 0x95 all bits must be 0 */
		r_idx = 9'd32 + 9'h24; fmt_idx = 8'h24; #1;
		check_val(r_data_no_srgb, 32'd0, "no_srgb FMT 0x24 is 0");
		check_val(fmt_val_no_srgb, 32'd0, "no_srgb fmt_val 0x24 is 0");

		r_idx = 9'd32 + 9'h2C; fmt_idx = 8'h2C; #1;
		check_val(r_data_no_srgb, 32'd0, "no_srgb FMT 0x2C is 0");
		check_val(fmt_val_no_srgb, 32'd0, "no_srgb fmt_val 0x2C is 0");

		r_idx = 9'd32 + 9'h91; fmt_idx = 8'h91; #1;
		check_val(r_data_no_srgb, 32'd0, "no_srgb FMT 0x91 is 0");
		check_val(fmt_val_no_srgb, 32'd0, "no_srgb fmt_val 0x91 is 0");

		r_idx = 9'd32 + 9'h93; fmt_idx = 8'h93; #1;
		check_val(r_data_no_srgb, 32'd0, "no_srgb FMT 0x93 is 0");
		check_val(fmt_val_no_srgb, 32'd0, "no_srgb fmt_val 0x93 is 0");

		r_idx = 9'd32 + 9'h95; fmt_idx = 8'h95; #1;
		check_val(r_data_no_srgb, 32'd0, "no_srgb FMT 0x95 is 0");
		check_val(fmt_val_no_srgb, 32'd0, "no_srgb fmt_val 0x95 is 0");

		/* Non-SRGB format 0x20 must still be valid (NSU=4 adds LINEAR_STORAGE_IMAGE[17] & BUFFER_STORAGE_TEXEL[19]) */
		r_idx = 9'd32 + 9'h20; fmt_idx = 8'h20; #1;
		check_val(r_data_no_srgb, 32'h002A1E0F, "no_srgb FMT 0x20 still non-zero");
		check_val(fmt_val_no_srgb, 32'h002A1E0F, "no_srgb fmt_val 0x20 still non-zero");

		/* ------------------------------------------------------------- */
		/* Test 7: HAS_FMT_RGB565 = 0 (RGB565 formats disabled)          */
		/* ------------------------------------------------------------- */
		/* Formats 0x01, 0x02, 0x03 all bits must be 0 */
		r_idx = 9'd32 + 9'h01; fmt_idx = 8'h01; #1;
		check_val(r_data_no_rgb565, 32'd0, "no_rgb565 FMT 0x01 is 0");

		r_idx = 9'd32 + 9'h02; fmt_idx = 8'h02; #1;
		check_val(r_data_no_rgb565, 32'd0, "no_rgb565 FMT 0x02 is 0");
		check_val(fmt_val_no_rgb565, 32'd0, "no_rgb565 fmt_val 0x02 is 0");

		r_idx = 9'd32 + 9'h03; fmt_idx = 8'h03; #1;
		check_val(r_data_no_rgb565, 32'd0, "no_rgb565 FMT 0x03 is 0");

		/* Non-RGB565 format 0x20 must still be valid */
		r_idx = 9'd32 + 9'h20; #1;
		check_val(r_data_no_rgb565, 32'h002A1E0F, "no_rgb565 FMT 0x20 still non-zero");

		/* ------------------------------------------------------------- */
		/* Test 8: Texture dimension features (EXT_CAP_FMT0)             */
		/* ------------------------------------------------------------- */
		/* HAS_TEX_ARRAY = 0: bit 19 = 0, bits [22:20] = 1 */
		check_val(fmt0_no_array[19], 1'b0, "no_array FMT0[19] ARRAY is 0");
		check_val(fmt0_no_array[22:20], 3'b111, "no_array FMT0[22:20] remain 1");

		/* HAS_TEX_3D_CUBE = 0: bits 20, 21 = 0, bits 19, 22 = 1 */
		check_val(fmt0_no_3d[20], 1'b0, "no_3d FMT0[20] 3D is 0");
		check_val(fmt0_no_3d[21], 1'b0, "no_3d FMT0[21] CUBE is 0");
		check_val(fmt0_no_3d[19], 1'b1, "no_3d FMT0[19] ARRAY remains 1");
		check_val(fmt0_no_3d[22], 1'b1, "no_3d FMT0[22] TRILINEAR remains 1");

		/* HAS_TEX_TRILINEAR = 0: bit 22 = 0, bits [21:19] = 1 */
		check_val(fmt0_no_tri[22], 1'b0, "no_tri FMT0[22] TRILINEAR is 0");
		check_val(fmt0_no_tri[21:19], 3'b111, "no_tri FMT0[21:19] remain 1");

		/* ------------------------------------------------------------- */
		/* Test 9: Local memory present (LOCAL_BYTES != 0)               */
		/* ------------------------------------------------------------- */
		/* DEVICE_CAPS[0] UMA must be 0 */
		check_val(dev_caps_mem[0], 1'b0, "local_mem DEVICE_CAPS[0] UMA is 0");
		/* dw 12 MEM_CACHE_CFG must be non-zero */
		r_idx = 9'd12; #1;
		check_val(r_data_mem, 32'h12345678, "local_mem dw12 MEM_CACHE_CFG");
		check_val(mem_cfg_mem, 32'h12345678, "local_mem mem_cache_cfg port");
		/* dw 18 EXTCAP_PRESENT retired (0 in ROM; extcap_present port keeps internal XCAP mask: PERF|VEND|MEM|FMT = 0x518) */
		r_idx = 9'd18; #1;
		check_val(r_data_mem, 32'd0, "local_mem dw18 reserved 0");
		check_val(xcap_mem, 32'h00000518, "local_mem extcap_present port");

		/* ------------------------------------------------------------- */
		/* Test 10: Session protection present (HAS_PROT = 1)            */
		/* ------------------------------------------------------------- */
		/* DEVICE_CAPS[24] PROT must be 1 */
		check_val(dev_caps_prot[24], 1'b1, "prot DEVICE_CAPS[24] PROT is 1");
		/* dw 13 PROT_CAPS: {16'd8, 8'd12, 8'd31} = 0x00080C1F */
		r_idx = 9'd13; #1;
		check_val(r_data_prot, 32'h00080C1F, "prot dw13 PROT_CAPS");
		check_val(prot_caps_prot, 32'h00080C1F, "prot prot_caps port");
		/* dw 14 SESSION_LIMITS: MAX_SESSIONS = PROT_SLOTS - 1 (30) */
		r_idx = 9'd14; #1;
		check_val(r_data_prot, 32'd30, "prot dw14 SESSION_LIMITS (MAX_SESSIONS=30)");
		/* dw 18 EXTCAP_PRESENT retired (0 in ROM; extcap_present port keeps internal XCAP mask: PERF|VEND|PROT|FMT = 0x618) */
		r_idx = 9'd18; #1;
		check_val(r_data_prot, 32'd0, "prot dw18 reserved 0");
		check_val(xcap_prot, 32'h00000618, "prot extcap_present port");

		/* GHCI 1.1: Word 18 [26] CAP_LOAD_EXEC is 1 with an SU. */
		r_idx = 9'd18; #1;
		check_val({31'd0, r_data_v11[26]}, 32'd1, "v11 dw18[26]");
		check_val({31'd0, r_data_v11_nosu[26]}, 32'd0, "v11 nosu [26]");
		check_val({26'd0, r_data_v11[31:27], r_data_v11[25]}, 32'd0, "v11 dw18 rsvd");

		/* ------------------------------------------------------------- */
		/* Test 11: GHCI 1.1 polygon mode, D32S8, and S8 gates           */
		/* ------------------------------------------------------------- */
		r_idx = 10'd18; #1;
		check_val(r_data_v11_def[25], 1'b0, "v11_def dw18[25]");
		check_val(r_data_v11_def[31:26], 6'd1, "v11_def dw18 hi");	/* LOAD_EXEC */
		check_val(r_data_v11_opt[25], 1'b1, "v11_opt dw18[25]");
		check_val(r_data_v11_opt ^ r_data_v11_def, 32'h02000000, "v11 dw18 diff");
		check_val(r_data_v11_no_rx[25], 1'b0, "v11_norx dw18");
		check_val(r_data_v10_opt, 32'd0, "v10_opt dw18");

		/* 0x73 (S8_UINT): 0 by default, OPT_DS|LIN_DS when enabled */
		r_idx = 10'd32 + 10'h73; fmt_idx = 8'h73; #1;
		check_val(r_data_v11_def, 32'd0, "v11_def FMT 73");
		check_val(fmt_val_v11_def, 32'd0, "v11_def val 73");
		check_val(r_data_v11_opt, 32'h00002010, "v11_opt FMT 73");
		check_val(fmt_val_v11_opt, 32'h00002010, "v11_opt val 73");
		check_val(r_data_v10_opt, 32'd0, "v10_opt FMT 73");

		/* 0x75 (D32_SFLOAT_S8_UINT): 0 by default, SAMPLED|DS when enabled */
		r_idx = 10'd32 + 10'h75; fmt_idx = 8'h75; #1;
		check_val(r_data_v11_def, 32'd0, "v11_def FMT 75");
		check_val(fmt_val_v11_def, 32'd0, "v11_def val 75");
		check_val(r_data_v11_opt, 32'h00002211, "v11_opt FMT 75");
		check_val(fmt_val_v11_opt, 32'h00002211, "v11_opt val 75");
		check_val(r_data_v10_opt, 32'd0, "v10_opt FMT 75");

		/* FMT2[0x73] and FMT2[0x75] are 0 by default (FMT2_FIRST_REG = 192) */
		r_idx = 10'd192 + 10'd2 * 10'h73; #1;
		check_val(r_data_v11_def, 32'd0, "v11_def F2lo 73");
		r_idx = 10'd192 + 10'd2 * 10'h73 + 10'd1; #1;
		check_val(r_data_v11_def, 32'd0, "v11_def F2hi 73");
		r_idx = 10'd192 + 10'd2 * 10'h75; #1;
		check_val(r_data_v11_def, 32'd0, "v11_def F2lo 75");
		r_idx = 10'd192 + 10'd2 * 10'h75 + 10'd1; #1;
		check_val(r_data_v11_def, 32'd0, "v11_def F2hi 75");

		/* Existing D32F (0x72) and D24S8 (0x74) remain active */
		r_idx = 10'd32 + 10'h72; #1;
		check_val(r_data_v11_def, 32'h00002613, "v11_def FMT 72");
		r_idx = 10'd32 + 10'h74; #1;
		check_val(r_data_v11_def, 32'h00002613, "v11_def FMT 74");

		/* ------------------------------------------------------------- */
		/* Test 12: BC1-BC5, BC6H and BC7 options                        */
		/* ------------------------------------------------------------- */
		check_val(fmt0_bc_only[6:0], 7'h1F, "bc_only FMT0");
		check_val(fmt0_bc6h[6:0], 7'h3F, "bc6h FMT0");
		check_val(fmt0_bc7[6:0], 7'h5F, "bc7 FMT0");
		check_val(fmt0_bc_all[6:0], 7'h7F, "bc_all FMT0");
		check_val(fmt0_bc_off[6:0], 7'h00, "bc_off FMT0");
		r_idx = 4; #1;
		check_val(r_data_bc_only[6:0], 7'h1F, "bc_only dw4");
		check_val(r_data_bc7[6:0], 7'h5F, "bc7 dw4");

		/* A compressed format that is present is sampled with point and
		 * linear filtering in both tilings: 0x603. */
		for (bc_id = 8'h80; bc_id <= 8'h8F; bc_id = bc_id + 8'd1) begin
			fmt_idx = bc_id; #1;
			$sformat(bc_desc, "bc_only %02h", bc_id);
			check_val(fmt_val_bc_only,
				(bc_id <= 8'h8B) ? 32'h00000603 : 32'd0, bc_desc);
			$sformat(bc_desc, "bc6h %02h", bc_id);
			check_val(fmt_val_bc6h,
				(bc_id <= 8'h8D) ? 32'h00000603 : 32'd0, bc_desc);
			$sformat(bc_desc, "bc7 %02h", bc_id);
			check_val(fmt_val_bc7,
				(bc_id <= 8'h8B || bc_id >= 8'h8E) ? 32'h00000603 : 32'd0,
				bc_desc);
			$sformat(bc_desc, "bc_all %02h", bc_id);
			check_val(fmt_val_bc_all, 32'h00000603, bc_desc);
			$sformat(bc_desc, "bc_off %02h", bc_id);
			check_val(fmt_val_bc_off, 32'd0, bc_desc);
		end

		/* ------------------------------------------------------------- */
		/* Completion                                                    */
		/* ------------------------------------------------------------- */
		if (errors == 0)
			$display("PASS atg_cp_caps");
		else
			$display("FAIL atg_cp_caps: %0d errors", errors);
		$finish;
	end

	initial begin
		#10000000;
		$display("FAIL atg_cp_caps: timeout");
		$finish;
	end
endmodule

`default_nettype wire
