/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_stc: Shader/Texture Complex (one atg_su paired with one optional
 * atg_tu, plus their local CP state/reset pipeline slices).
 *
 * Keeps the wide SU <-> TU texture request (715-bit) and return (529-bit)
 * buses internal to the complex so external ports carry only VF/RX/ROP/MC/CP
 * interfaces.  STC_TU_PIPE = 0 (default) connects SU and TU directly with
 * zero added cycles; STC_TU_PIPE != 0 inserts skid slices on tx and tr.
 * The SU's atomics go out on its data cache port (atg_su_atreq), to be
 * performed in the MC (atg_mc_atom_root); su_busy covers the one running.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_stc #(
	parameter NPHYS = 8,
`ifdef CFG_HAS_STG
	parameter BEAT_W = NPHYS * 32,
`endif
	parameter NWARPS = 4,
	parameter WARP_W = (NWARPS <= 2) ? 1 : ((NWARPS <= 4) ? 2 : 3),
	parameter GRP_W = 2,
	parameter NREGS = 32,
	parameter SB_ENTRIES = 4,
	parameter SBE_W = 2,
	parameter UOP_W = 113,
	parameter SHORT_LAT = 9,
	parameter NSU = 1,
	parameter SU_INDEX = 0,
	parameter FRAG_RESERVE = 1,
	parameter PACKED = 0,
	parameter PK_SHARED = 0,
	parameter SUBGROUP = 0,
	parameter HAS_MESH = 0,
	parameter MS4 = 0,
	parameter LDS_BYTES = 4096,
	parameter PT_ENTRIES = 64,
	parameter VARY_WORDS = 16,
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5,
	parameter MRT_COUNT = 8,
	parameter DUAL_SOURCE = 1,
	parameter SHARED_PT = 0,
	parameter HAS_GFX = 1,
	parameter HAS_TU = 1,
	parameter SKIP_EMPTY = 1,
	parameter GHCI_MINOR = 0,
	parameter ENABLE_DISPATCH_BASE = 0,
	parameter ENABLE_MULTIVIEW = 0,
	parameter ENABLE_NON_UNIFORM_TEX_IDX = 0,
	parameter ENABLE_ZERO_INIT_WG_MEM = 0,
	parameter ENABLE_STORAGE_8BIT = 0,
	parameter ENABLE_STORAGE_16BIT = 0,
	parameter ENABLE_SHADER_INT8 = 0,
	parameter ENABLE_INT64_ATOMIC = 0,
	parameter ENABLE_INT_DOT_PRODUCT = 0,
	parameter ENABLE_VULKAN_MEMORY_MODEL = 0,
	parameter TU_BILINEAR = 1,
	parameter HAS_FFILT = 1,
	parameter TU_ENABLE_ETC2 = 1,
	parameter TU_ENABLE_ARRAY = 1,
	parameter TU_ENABLE_3D_CUBE = 1,
	parameter TU_ENABLE_MIPMAP = 1,
	parameter TU_ENABLE_TRILINEAR = 1,
	parameter TU_ENABLE_BC = 1,
	parameter TU_ENABLE_BC6H = 0,
	parameter TU_ENABLE_BC7 = 0,
	parameter TU_ENABLE_ANISO = 0,
	parameter TU_ENABLE_SEAMLESS_CUBE = 0,
	parameter TU_ENABLE_MSAA = 0,
	parameter TU_NEAREST_ONLY = 0,
	parameter TU_ONE_TAP = 0,
	parameter ENABLE_TEXEL_BUFFER = 0,
	parameter TU_ENABLE_ASTC = 0,
	parameter TU_ENABLE_ASTC_HDR = 0,
	parameter ENABLE_SAMPLER_MINMAX = 0,
	parameter ENABLE_MIRROR_CLAMP_TO_EDGE = 1,
	parameter TU_ENABLE_SAMPLER_YCBCR = 0,
	parameter TU_ENABLE_DEPTH32F_S8 = 0,
	parameter TU_ENABLE_STENCIL8 = 0,
`ifdef SYNTH_KINTEX_ULTRASCALE
	parameter STC_TU_PIPE = 1
`else
	parameter STC_TU_PIPE = 0
`endif
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,
	/* STATE broadcast (from atg_cp_state) */
	input wire st_we,
	input wire [9:0] st_idx,
	input wire [31:0] st_wdata,
	/* From the CP */
	input wire cs_kick,
	input wire cs_mesh,
	input wire lc_kick,
	input wire [3:0] inv,
	input wire scrub,
	/* GHCI 1.0 Descriptor Table bind & invalidation (from atg_cp_seq) */
	input wire desc_bind_valid,
	input wire desc_bind_cs,
	input wire desc_bind_kind,
	input wire [2:0] desc_bind_set,
	input wire [63:0] desc_bind_va,
	input wire [15:0] desc_bind_size,
	input wire desc_inval,
	output reg su_kick_ack,
	output reg tu_st_ack,
	output reg desc_bind_ack,
	/* Vertex warps from the VF */
	input wire vl_req,
	output wire vl_gnt,
	output wire [WARP_W-1:0] vl_slot,
	output wire [7:0] vl_ptbase,
	output wire vl_avail,
	input wire vl_we,
	input wire [5:0] vl_reg,
	input wire [4:0] vl_lane,
`ifdef CFG_HAS_STG
	input wire [NPHYS-1:0] vl_lmask,
	input wire [BEAT_W-1:0] vl_data,
`else
	input wire [31:0] vl_data,
`endif
	input wire vl_go,
	input wire [31:0] vl_mask,
	input wire [7:0] vl_go_ptbase,
	/* Fragment warps from the RX */
	input wire fl_req,
	output wire fl_gnt,
	output wire [WARP_W-1:0] fl_slot,
	output wire fl_avail,
	input wire fl_we,
	input wire [5:0] fl_reg,
	input wire [4:0] fl_lane,
`ifdef CFG_HAS_STG
	input wire [NPHYS-1:0] fl_lmask,
	input wire [BEAT_W-1:0] fl_data,
`else
	input wire [31:0] fl_data,
`endif
	input wire fl_pw_we,
	input wire [11:0] fl_pw_addr,
`ifdef CFG_HAS_STG
	input wire [3:0] fl_pw_wmask,
	input wire [127:0] fl_pw_data,
`else
	input wire [31:0] fl_pw_data,
`endif
	input wire fl_go,
	input wire [31:0] fl_mask,
	input wire [95:0] fl_info,
	/* PT read for the RX (used when SHARED_PT == 0 && HAS_GFX != 0) */
	input wire pt_rd,
	input wire [7:0] pt_idx,
	input wire [6:0] pt_word,
	output wire [31:0] pt_rdata,
	input wire pt_free,
	input wire [7:0] pt_free_idx,
	output wire [7:0] pt_done,
	/* Shared Spine PT export stream (used when SHARED_PT != 0 && HAS_GFX != 0) */
	output wire pt_exp_valid,
	input wire pt_exp_ready,
	output wire pt_exp_end,
	output wire [2:0] pt_exp_blk,
	output wire [GRP_W-1:0] pt_exp_grp,
	output wire [6:0] pt_exp_word,
	output wire [NPHYS-1:0] pt_exp_mask,
	output wire [NPHYS*32-1:0] pt_exp_data,
	/* Export to ROP */
	output wire ex_valid,
	input wire ex_ready,
	output wire [15:0] ex_seq,
	output wire [31:0] ex_xy,
	output wire [3:0] ex_mask,
	output wire [511:0] ex_color,
	output wire [511:0] ex_color1,
	output wire ex_has_src1,
	output wire [127:0] ex_depth,
	output wire ex_last,
	input wire [15:0] ex_next,
	output wire [166:0] ex_aux,
	/* Meshlet Primitive Export to RX */
	output wire mesh_valid,
	input wire mesh_ready,
	output wire [701:0] mesh_tri,
	output wire mesh_last,
	output wire [15:0] mesh_id,
	/* SU D$ AMB client port */
	output wire d_req_valid,
	input wire d_req_ready,
	output wire d_req_write,
	output wire [ADDR_W-LINE_SHIFT-1:0] d_req_line,
	output wire [LINE_BYTES-1:0] d_req_be,
	output wire [LINE_BYTES*8-1:0] d_req_wdata,
	output wire [7:0] d_req_tag,
	output wire d_req_atom,
	input wire d_rsp_valid,
	input wire d_rsp_write,
	input wire [7:0] d_rsp_tag,
	input wire [LINE_BYTES*8-1:0] d_rsp_rdata,
	input wire d_rsp_error,
	input wire d_rsp_nocache,
	/* SU I$ AMB client port */
	output wire i_req_valid,
	input wire i_req_ready,
	output wire i_req_write,
	output wire [ADDR_W-LINE_SHIFT-1:0] i_req_line,
	output wire [LINE_BYTES-1:0] i_req_be,
	output wire [LINE_BYTES*8-1:0] i_req_wdata,
	output wire [7:0] i_req_tag,
	input wire i_rsp_valid,
	input wire i_rsp_write,
	input wire [7:0] i_rsp_tag,
	input wire [LINE_BYTES*8-1:0] i_rsp_rdata,
	input wire i_rsp_error,
	/* TU AMB client port (active when HAS_TU != 0) */
	output wire t_req_valid,
	input wire t_req_ready,
	output wire t_req_write,
	output wire [ADDR_W-LINE_SHIFT-1:0] t_req_line,
	output wire [LINE_BYTES-1:0] t_req_be,
	output wire [LINE_BYTES*8-1:0] t_req_wdata,
	output wire [7:0] t_req_tag,
	input wire t_rsp_valid,
	input wire t_rsp_write,
	input wire [7:0] t_rsp_tag,
	input wire [LINE_BYTES*8-1:0] t_rsp_rdata,
	input wire t_rsp_error,
	/* SU Status & Fault */
	output wire su_busy,
	output wire [3:0] su_fsm,
	output wire su_scrub_busy,
	output wire su_fault,
	output wire [7:0] su_fault_kind,
	output wire [63:0] su_fault_addr,
	output wire [3:0] su_fault_stage,
	output wire su_fault_wr,
	/* TU Status & Fault */
	output wire tu_busy,
	output wire tu_dt_fault,
	output wire [63:0] tu_dt_fault_addr
`ifdef CFG_HAS_STG
	, output wire warp_ret_valid,
	output wire [WARP_W-1:0] warp_ret_slot,
	input wire wg_valid,
	input wire wg_mesh,
	input wire [47:0] wg_id,
	input wire [NWARPS-1:0] wg_slot_mask,
	output wire wg_done
`endif
);
	localparam LINE_BITS = LINE_BYTES * 8;
	localparam LA_W = ADDR_W - LINE_SHIFT;

	/* SU state/reset pipeline: SU sees STATE[0..511] only. */
	wire        ust_we = st_we && !st_idx[9];
	wire [8:0]  ust_idx = st_idx[8:0];
	wire        su_st_we_u;
	wire [8:0]  su_st_idx_u;
	wire [31:0] su_st_wdata_u;
	wire        su_cs_kick_u, su_cs_mesh_u, su_lc_kick_u, su_scrub_u, su_sess_abort_u;
	wire [3:0]  su_inv_u;
	wire        su_rst_n_u;
	atg_cp_st_pipe #(.IDX_W(9), .CTRL_W(9)) u_su_st_pipe (
		.clk(clk), .rst_n(rst_n),
		.in_we(ust_we), .in_idx(ust_idx), .in_wdata(st_wdata),
		.in_ctrl({sess_abort, cs_kick, cs_mesh, lc_kick, inv, scrub}),
		.out_we(su_st_we_u), .out_idx(su_st_idx_u), .out_wdata(su_st_wdata_u),
		.out_ctrl({su_sess_abort_u, su_cs_kick_u, su_cs_mesh_u, su_lc_kick_u, su_inv_u, su_scrub_u}),
		.out_rst_n(su_rst_n_u)
	);

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			su_kick_ack <= 1'b0;
		else
			su_kick_ack <= su_cs_kick_u || su_lc_kick_u;
	end

	/* The SU's data cache port and its atomics, which atg_su_atreq puts on the
	 * one D$ port of the complex. */
	wire su_d_req_valid, su_d_req_ready, su_d_req_write;
	wire [ADDR_W-LINE_SHIFT-1:0] su_d_req_line;
	wire [LINE_BYTES-1:0] su_d_req_be;
	wire [LINE_BYTES*8-1:0] su_d_req_wdata;
	wire [7:0] su_d_req_tag;
	wire su_d_rsp_valid;
	wire at_valid, at_ready, at_rsp_valid, at_error;
	wire [1:0] at_stage;
	wire [3:0] at_op;
	wire [ADDR_W-3:0] at_addr;
	wire [31:0] at_a, at_b, at_old;
	wire su_core_busy, atreq_busy;
	assign su_busy = su_core_busy || atreq_busy;

	/* Internal SU <-> TU texture wires */
	wire su_tx_valid, su_tx_ready, su_tx_last;
	wire [7:0] su_tx_op;
	wire [15:0] su_tx_slot, su_tx_samp_slot;
	wire [1:0] su_tx_slot_oob;
	wire [3:0] su_tx_mask;
	wire su_tx_vs, su_tx_cs;
	wire [639:0] su_tx_coord;
	wire [11:0] su_tx_off;
	wire [15:0] su_tx_tag;
	wire su_tr_valid, su_tr_ready, su_tr_last;
	wire [15:0] su_tr_tag;
	wire [511:0] su_tr_data;
	wire su_scrub_busy_u;
	/* Register scrub_busy output with su_scrub_u ORed for zero-gap rise. */
	reg su_scrub_busy_r;
	always @(posedge clk or negedge su_rst_n_u) begin
		if (!su_rst_n_u)
			su_scrub_busy_r <= 1'b0;
		else
			su_scrub_busy_r <= su_scrub_busy_u || su_scrub_u;
	end
	assign su_scrub_busy = su_scrub_busy_r;

	atg_su #(
`ifdef CFG_HAS_STG
		.BEAT_W(BEAT_W),
`endif
		.NPHYS(NPHYS), .NWARPS(NWARPS), .WARP_W(WARP_W), .GRP_W(GRP_W),
		.NREGS(NREGS), .SB_ENTRIES(SB_ENTRIES), .SBE_W(SBE_W), .NSU(NSU),
		.SU_INDEX(SU_INDEX), .FRAG_RESERVE(FRAG_RESERVE), .PACKED(PACKED),
		.PK_SHARED(PK_SHARED), .SUBGROUP(SUBGROUP), .MS4(MS4),
		.HAS_MESH(HAS_MESH), .LDS_BYTES(LDS_BYTES), .PT_ENTRIES(PT_ENTRIES),
		.VARY_WORDS(VARY_WORDS), .ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES),
		.LINE_SHIFT(LINE_SHIFT), .MRT_COUNT(MRT_COUNT), .DUAL_SOURCE(DUAL_SOURCE),
		.SHARED_PT(SHARED_PT), .HAS_GFX(HAS_GFX), .HAS_TU(HAS_TU != 0 ? 1 : 0),
		.SKIP_EMPTY(SKIP_EMPTY), .GHCI_MINOR(GHCI_MINOR),
		.ENABLE_DISPATCH_BASE(ENABLE_DISPATCH_BASE),
		.ENABLE_MULTIVIEW(ENABLE_MULTIVIEW),
		.ENABLE_NON_UNIFORM_TEX_IDX(ENABLE_NON_UNIFORM_TEX_IDX),
		.ENABLE_ZERO_INIT_WG_MEM(ENABLE_ZERO_INIT_WG_MEM),
		.ENABLE_STORAGE_8BIT(ENABLE_STORAGE_8BIT),
		.ENABLE_STORAGE_16BIT(ENABLE_STORAGE_16BIT),
		.ENABLE_SHADER_INT8(ENABLE_SHADER_INT8),
		.ENABLE_INT64_ATOMIC(ENABLE_INT64_ATOMIC),
		.ENABLE_INT_DOT_PRODUCT(ENABLE_INT_DOT_PRODUCT),
		.ENABLE_VULKAN_MEMORY_MODEL(ENABLE_VULKAN_MEMORY_MODEL)
	) u_su (
		.clk(clk), .rst_n(su_rst_n_u), .sess_abort(su_sess_abort_u),
		.st_we(su_st_we_u), .st_idx(su_st_idx_u), .st_wdata(su_st_wdata_u),
		.cs_kick(su_cs_kick_u), .cs_mesh(su_cs_mesh_u), .lc_kick(su_lc_kick_u), .inv(su_inv_u),
		.vl_req(vl_req), .vl_gnt(vl_gnt), .vl_slot(vl_slot),
		.vl_ptbase(vl_ptbase), .vl_avail(vl_avail),
		.vl_we(vl_we), .vl_reg(vl_reg), .vl_lane(vl_lane),
`ifdef CFG_HAS_STG
		.vl_lmask(vl_lmask),
`endif
		.vl_data(vl_data),
		.vl_go(vl_go), .vl_mask(vl_mask), .vl_go_ptbase(vl_go_ptbase),
		.fl_req(fl_req), .fl_gnt(fl_gnt), .fl_slot(fl_slot),
		.fl_avail(fl_avail),
		.fl_we(fl_we), .fl_reg(fl_reg), .fl_lane(fl_lane),
`ifdef CFG_HAS_STG
		.fl_lmask(fl_lmask),
`endif
		.fl_data(fl_data),
		.fl_pw_we(fl_pw_we), .fl_pw_addr(fl_pw_addr),
`ifdef CFG_HAS_STG
		.fl_pw_wmask(fl_pw_wmask),
`endif
		.fl_pw_data(fl_pw_data),
		.fl_go(fl_go), .fl_mask(fl_mask), .fl_info(fl_info),
		.pt_rd(pt_rd), .pt_idx(pt_idx), .pt_word(pt_word), .pt_rdata(pt_rdata),
		.pt_free(pt_free), .pt_free_idx(pt_free_idx), .pt_done(pt_done),
		.pt_exp_valid(pt_exp_valid), .pt_exp_ready(pt_exp_ready),
		.pt_exp_end(pt_exp_end), .pt_exp_blk(pt_exp_blk),
		.pt_exp_grp(pt_exp_grp), .pt_exp_word(pt_exp_word),
		.pt_exp_mask(pt_exp_mask), .pt_exp_data(pt_exp_data),
		.tx_valid(su_tx_valid), .tx_ready(su_tx_ready), .tx_op(su_tx_op),
		.tx_slot(su_tx_slot), .tx_samp_slot(su_tx_samp_slot), .tx_slot_oob(su_tx_slot_oob), .tx_vs(su_tx_vs), .tx_cs(su_tx_cs),
		.tx_mask(su_tx_mask), .tx_coord(su_tx_coord), .tx_off(su_tx_off),
		.tx_tag(su_tx_tag), .tx_last(su_tx_last),
		.tr_valid(su_tr_valid), .tr_ready(su_tr_ready),
		.tr_tag(su_tr_tag), .tr_data(su_tr_data), .tr_last(su_tr_last),
		.ex_valid(ex_valid), .ex_ready(ex_ready),
		.ex_seq(ex_seq), .ex_xy(ex_xy),
		.ex_mask(ex_mask), .ex_color(ex_color), .ex_color1(ex_color1),
		.ex_has_src1(ex_has_src1), .ex_depth(ex_depth),
		.ex_last(ex_last), .ex_next(ex_next), .ex_aux(ex_aux),
		.mesh_valid(mesh_valid), .mesh_ready(mesh_ready), .mesh_tri(mesh_tri),
		.mesh_last(mesh_last), .mesh_id(mesh_id),
		.d_req_valid(su_d_req_valid), .d_req_ready(su_d_req_ready),
		.d_req_write(su_d_req_write), .d_req_line(su_d_req_line),
		.d_req_be(su_d_req_be), .d_req_wdata(su_d_req_wdata), .d_req_tag(su_d_req_tag),
		.d_rsp_valid(su_d_rsp_valid), .d_rsp_write(d_rsp_write), .d_rsp_tag(d_rsp_tag),
		.d_rsp_rdata(d_rsp_rdata), .d_rsp_error(d_rsp_error), .d_rsp_nocache(d_rsp_nocache),
		.i_req_valid(i_req_valid), .i_req_ready(i_req_ready),
		.i_req_write(i_req_write), .i_req_line(i_req_line),
		.i_req_be(i_req_be), .i_req_wdata(i_req_wdata), .i_req_tag(i_req_tag),
		.i_rsp_valid(i_rsp_valid), .i_rsp_write(i_rsp_write), .i_rsp_tag(i_rsp_tag),
		.i_rsp_rdata(i_rsp_rdata), .i_rsp_error(i_rsp_error),
		.at_valid(at_valid), .at_stage(at_stage), .at_ready(at_ready), .at_op(at_op),
		.at_addr(at_addr), .at_a(at_a), .at_b(at_b),
		.at_rsp_valid(at_rsp_valid), .at_old(at_old), .at_error(at_error),
		.busy(su_core_busy), .fault(su_fault),
`ifdef CFG_HAS_STG
		.warp_ret_valid(warp_ret_valid), .warp_ret_slot(warp_ret_slot),
		.wg_valid(wg_valid), .wg_mesh(wg_mesh), .wg_id(wg_id), .wg_slot_mask(wg_slot_mask), .wg_done(wg_done),
`endif
		.scrub(su_scrub_u), .scrub_busy(su_scrub_busy_u),
		.fault_kind(su_fault_kind), .fault_addr(su_fault_addr),
		.fault_stage(su_fault_stage), .fault_wr(su_fault_wr),
		.fsm(su_fsm)
	);

	atg_su_atreq #(.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT)) u_atreq (
		.clk(clk), .rst_n(su_rst_n_u), .sess_abort(su_sess_abort_u), .busy(atreq_busy),
		.d_req_valid(su_d_req_valid), .d_req_ready(su_d_req_ready),
		.d_req_write(su_d_req_write), .d_req_line(su_d_req_line),
		.d_req_be(su_d_req_be), .d_req_wdata(su_d_req_wdata), .d_req_tag(su_d_req_tag),
		.d_rsp_valid(su_d_rsp_valid),
		.at_valid(at_valid), .at_ready(at_ready), .at_op(at_op), .at_addr(at_addr),
		.at_a(at_a), .at_b(at_b), .at_stage(at_stage),
		.at_rsp_valid(at_rsp_valid), .at_old(at_old), .at_error(at_error),
		.m_req_valid(d_req_valid), .m_req_ready(d_req_ready), .m_req_write(d_req_write),
		.m_req_line(d_req_line), .m_req_be(d_req_be), .m_req_wdata(d_req_wdata),
		.m_req_tag(d_req_tag), .m_req_atom(d_req_atom), .m_rsp_valid(d_rsp_valid), .m_rsp_tag(d_rsp_tag),
		.m_rsp_old(d_rsp_rdata[31:0]), .m_rsp_error(d_rsp_error)
	);

	generate
	if (HAS_TU != 0) begin : g_tu
		wire        tu_st_we_u;
		wire [9:0]  tu_st_idx_u;
		wire [31:0] tu_st_wdata_u;
		wire        tu_inv1_u;
		wire        tu_sess_abort_u;
		wire        tu_rst_n_u;
		atg_cp_st_pipe #(.IDX_W(10), .CTRL_W(2)) u_tu_st_pipe (
			.clk(clk), .rst_n(rst_n),
			.in_we(st_we), .in_idx(st_idx), .in_wdata(st_wdata), .in_ctrl({sess_abort, inv[1]}),
			.out_we(tu_st_we_u), .out_idx(tu_st_idx_u), .out_wdata(tu_st_wdata_u), .out_ctrl({tu_sess_abort_u, tu_inv1_u}),
			.out_rst_n(tu_rst_n_u)
		);

		/* Keep descriptor bind and invalidation aligned with u_tu_st_pipe. */
		(* equivalent_register_removal = "no" *) reg        tu_desc_bind_valid_r;
		(* equivalent_register_removal = "no" *) reg        tu_desc_bind_cs_r;
		(* equivalent_register_removal = "no" *) reg        tu_desc_bind_kind_r;
		(* equivalent_register_removal = "no" *) reg [2:0]  tu_desc_bind_set_r;
		(* equivalent_register_removal = "no" *) reg [63:0] tu_desc_bind_va_r;
		(* equivalent_register_removal = "no" *) reg [15:0] tu_desc_bind_size_r;
		(* equivalent_register_removal = "no" *) reg        tu_desc_inval_r;

		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				tu_desc_bind_valid_r <= 1'b0;
				tu_desc_inval_r      <= 1'b0;
				desc_bind_ack        <= 1'b0;
				tu_st_ack            <= 1'b0;
			end else begin
				tu_desc_bind_valid_r <= desc_bind_valid;
				tu_desc_inval_r      <= desc_inval;
				desc_bind_ack        <= tu_desc_bind_valid_r;
				tu_st_ack            <= tu_st_we_u && ((tu_st_idx_u[9:8] == 2'b10) ||
					(!tu_st_idx_u[9] && (tu_st_idx_u[8] ? (!tu_st_idx_u[7] || (tu_st_idx_u[6:4] == 3'd0)) : (tu_st_idx_u[7] && (|tu_st_idx_u[6:4])))));
			end
		end

		always @(posedge clk) begin
			tu_desc_bind_cs_r   <= desc_bind_cs;
			tu_desc_bind_kind_r <= desc_bind_kind;
			tu_desc_bind_set_r  <= desc_bind_set;
			tu_desc_bind_va_r   <= desc_bind_va;
			tu_desc_bind_size_r <= desc_bind_size;
		end

		wire tu_tx_valid, tu_tx_ready, tu_tx_last;
		wire [7:0] tu_tx_op;
		wire [15:0] tu_tx_slot, tu_tx_samp_slot;
		wire [1:0] tu_tx_slot_oob;
		wire [3:0] tu_tx_mask;
		wire tu_tx_vs, tu_tx_cs;
		wire [639:0] tu_tx_coord;
		wire [11:0] tu_tx_off;
		wire [15:0] tu_tx_tag;
		wire tu_tr_valid, tu_tr_ready, tu_tr_last;
		wire [15:0] tu_tr_tag;
		wire [511:0] tu_tr_data;

		if (STC_TU_PIPE != 0) begin : g_tu_pipe
			atg_ex_rt_skid #(.WIDTH(717), .SL_S(7)) u_tx_pipe (
				.clk(clk), .rst_n(rst_n), .flush(sess_abort),
				.in_valid(su_tx_valid), .in_ready(su_tx_ready),
				.in_data({su_tx_op, su_tx_slot, su_tx_samp_slot, su_tx_slot_oob, su_tx_vs, su_tx_cs, su_tx_mask, su_tx_coord, su_tx_off, su_tx_tag, su_tx_last}),
				.out_valid(tu_tx_valid), .out_ready(tu_tx_ready),
				.out_data({tu_tx_op, tu_tx_slot, tu_tx_samp_slot, tu_tx_slot_oob, tu_tx_vs, tu_tx_cs, tu_tx_mask, tu_tx_coord, tu_tx_off, tu_tx_tag, tu_tx_last})
			);
			atg_ex_rt_skid #(.WIDTH(529), .SL_S(7)) u_tr_pipe (
				.clk(clk), .rst_n(rst_n), .flush(sess_abort),
				.in_valid(tu_tr_valid), .in_ready(tu_tr_ready),
				.in_data({tu_tr_tag, tu_tr_data, tu_tr_last}),
				.out_valid(su_tr_valid), .out_ready(su_tr_ready),
				.out_data({su_tr_tag, su_tr_data, su_tr_last})
			);
		end else begin : g_tu_direct
			assign tu_tx_valid     = su_tx_valid;
			assign su_tx_ready     = tu_tx_ready;
			assign tu_tx_op        = su_tx_op;
			assign tu_tx_slot      = su_tx_slot;
			assign tu_tx_samp_slot = su_tx_samp_slot;
			assign tu_tx_slot_oob  = su_tx_slot_oob;
			assign tu_tx_vs        = su_tx_vs;
			assign tu_tx_cs        = su_tx_cs;
			assign tu_tx_mask      = su_tx_mask;
			assign tu_tx_coord     = su_tx_coord;
			assign tu_tx_off       = su_tx_off;
			assign tu_tx_tag       = su_tx_tag;
			assign tu_tx_last      = su_tx_last;
			assign su_tr_valid     = tu_tr_valid;
			assign tu_tr_ready     = su_tr_ready;
			assign su_tr_tag       = tu_tr_tag;
			assign su_tr_data      = tu_tr_data;
			assign su_tr_last      = tu_tr_last;
		end

		atg_tu #(
			.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
			.ENABLE_BILINEAR(TU_BILINEAR != 0),
			.ENABLE_FFILT(HAS_FFILT != 0),
			.ENABLE_ETC2(TU_ENABLE_ETC2 != 0),
			.ENABLE_ARRAY(TU_ENABLE_ARRAY != 0),
			.ENABLE_3D_CUBE(TU_ENABLE_3D_CUBE != 0),
			.ENABLE_MIPMAP(TU_ENABLE_MIPMAP != 0),
			.ENABLE_TRILINEAR(TU_ENABLE_TRILINEAR != 0),
			.ENABLE_BC(TU_ENABLE_BC != 0),
			.ENABLE_BC6H(TU_ENABLE_BC6H != 0),
			.ENABLE_BC7(TU_ENABLE_BC7 != 0),
			.ENABLE_ANISO(TU_ENABLE_ANISO != 0),
			.ENABLE_SEAMLESS_CUBE(TU_ENABLE_SEAMLESS_CUBE != 0),
			.ENABLE_MSAA(TU_ENABLE_MSAA != 0),
			.NEAREST_ONLY(TU_NEAREST_ONLY != 0),
			.ONE_TAP(TU_ONE_TAP != 0),
			.GHCI_MINOR(GHCI_MINOR),
			.ENABLE_TEXEL_BUFFER(ENABLE_TEXEL_BUFFER),
			.ENABLE_ASTC(TU_ENABLE_ASTC),
			.ENABLE_ASTC_HDR(TU_ENABLE_ASTC_HDR),
			.ENABLE_SAMPLER_MINMAX(ENABLE_SAMPLER_MINMAX),
			.ENABLE_MIRROR_CLAMP_TO_EDGE(ENABLE_MIRROR_CLAMP_TO_EDGE),
			.ENABLE_SAMPLER_YCBCR(TU_ENABLE_SAMPLER_YCBCR),
			.ENABLE_NON_UNIFORM_TEX_IDX(ENABLE_NON_UNIFORM_TEX_IDX),
			.ENABLE_DEPTH32F_S8(TU_ENABLE_DEPTH32F_S8),
			.ENABLE_STENCIL8(TU_ENABLE_STENCIL8),
			.EXT_SLOT_OOB(1)
		) u_tu (
			.clk(clk), .rst_n(tu_rst_n_u), .sess_abort(tu_sess_abort_u),
			.st_we(tu_st_we_u), .st_idx(tu_st_idx_u), .st_wdata(tu_st_wdata_u),
			.inv(tu_inv1_u), .busy(tu_busy),
			.desc_bind_valid(tu_desc_bind_valid_r), .desc_bind_cs(tu_desc_bind_cs_r),
			.desc_bind_kind(tu_desc_bind_kind_r), .desc_bind_set(tu_desc_bind_set_r),
			.desc_bind_va(tu_desc_bind_va_r), .desc_bind_size(tu_desc_bind_size_r),
			.desc_inval(tu_desc_inval_r),
			.tx_valid(tu_tx_valid), .tx_ready(tu_tx_ready), .tx_op(tu_tx_op), .tx_slot(tu_tx_slot),
			.tx_samp_slot(tu_tx_samp_slot), .tx_slot_oob(tu_tx_slot_oob), .tx_vs(tu_tx_vs), .tx_cs(tu_tx_cs),
			.tx_mask(tu_tx_mask), .tx_coord(tu_tx_coord), .tx_off(tu_tx_off), .tx_tag(tu_tx_tag),
			.tx_last(tu_tx_last),
			.tr_valid(tu_tr_valid), .tr_ready(tu_tr_ready), .tr_tag(tu_tr_tag), .tr_data(tu_tr_data),
			.tr_last(tu_tr_last),
			.req_valid(t_req_valid), .req_ready(t_req_ready),
			.req_write(t_req_write), .req_line(t_req_line),
			.req_be(t_req_be), .req_wdata(t_req_wdata), .req_tag(t_req_tag),
			.rsp_valid(t_rsp_valid), .rsp_write(t_rsp_write), .rsp_tag(t_rsp_tag),
			.rsp_rdata(t_rsp_rdata), .rsp_error(t_rsp_error),
			.dt_fault(tu_dt_fault), .dt_fault_addr(tu_dt_fault_addr)
		);
	end else begin : g_no_tu
		assign tu_busy          = 1'b0;
		assign tu_dt_fault      = 1'b0;
		assign tu_dt_fault_addr = 64'd0;
		assign t_req_valid      = 1'b0;
		assign t_req_write      = 1'b0;
		assign t_req_line       = {LA_W{1'b0}};
		assign t_req_be         = {LINE_BYTES{1'b0}};
		assign t_req_wdata      = {LINE_BITS{1'b0}};
		assign t_req_tag        = 8'd0;
		assign su_tx_ready      = 1'b0;
		assign su_tr_valid      = 1'b0;
		assign su_tr_tag        = 16'd0;
		assign su_tr_data       = 512'd0;
		assign su_tr_last       = 1'b0;
		wire unused_tu = &{1'b0, desc_bind_valid, desc_bind_cs, desc_bind_kind, desc_bind_set,
			desc_bind_va, desc_bind_size, desc_inval,
			su_tx_valid, su_tx_op, su_tx_slot, su_tx_samp_slot, su_tx_vs, su_tx_cs,
			su_tx_mask, su_tx_coord, su_tx_off, su_tx_tag, su_tx_last, su_tr_ready,
			t_req_ready, t_rsp_valid, t_rsp_write, t_rsp_tag, t_rsp_rdata, t_rsp_error};
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				desc_bind_ack <= 1'b0;
				tu_st_ack     <= 1'b0;
			end else begin
				desc_bind_ack <= desc_bind_valid;
				tu_st_ack     <= st_we && ((st_idx[9:8] == 2'b10) ||
					(!st_idx[9] && (st_idx[8] ? (!st_idx[7] || (st_idx[6:4] == 3'd0)) : (st_idx[7] && (|st_idx[6:4])))));
			end
		end
	end
	endgenerate
endmodule

`default_nettype wire
