/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su: One shader unit (design §3): the warp scheduler, the front end
 * (fetch, I$, decode), the scoreboard issue stage, the register file and
 * operand collection, the execution units on one execution bus, the
 * write-back arbiter, and its memory ports (D$ client, I$+constant client,
 * atomics), the VF/RX inputs, the PT, the TU and ROP ports and the
 * reserved SA port.
 *
 * Wiring of its children; see spec/gpu/su/atg_su.md.
 */

`timescale 1ns / 1ps
`default_nettype none
`include "atg_config.vh"

module atg_su_skid #(
	parameter W = 32,
	parameter WIDTH = W,
	parameter SL_S = 8
) (
	input wire clk,
	input wire rst_n,

	input wire in_valid,
	output wire in_ready,
	input wire [WIDTH-1:0] in_data,

	output wire out_valid,
	input wire out_ready,
	output wire [WIDTH-1:0] out_data
);
`ifdef SYNTH_ASIC
	am_skid #(
		.WIDTH(WIDTH),
		.RST_DATA(0)
	) u_am_skid (
		.clk(clk),
		.rst_n(rst_n),
		.in_valid(in_valid),
		.in_ready(in_ready),
		.in_data(in_data),
		.out_valid(out_valid),
		.out_ready(out_ready),
		.out_data(out_data)
	);
`else
	(* keep = "true" *) reg in_ready_r;
	(* keep = "true" *) reg out_valid_r;
	assign in_ready  = in_ready_r;
	assign out_valid = out_valid_r;

	localparam N_SL = (WIDTH + SL_S - 1) / SL_S;
	localparam N_SK_GRP = N_SL;
	localparam N_SK_G1  = (N_SK_GRP + 7) / 8;
	wire [N_SK_G1-1:0]  out_ready_g1, in_valid_g1;
	wire [N_SK_GRP-1:0] out_ready_g;
	wire [N_SK_GRP-1:0] in_valid_g;
	genvar gkg;
	generate
`ifdef SYNTH_KINTEX7
		for (gkg = 0; gkg < N_SK_G1; gkg = gkg + 1) begin : g_sk_g1
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_or_g1 (.I0(out_ready), .O(out_ready_g1[gkg]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_iv_g1 (.I0(in_valid),  .O(in_valid_g1[gkg]));
		end
		for (gkg = 0; gkg < N_SK_GRP; gkg = gkg + 1) begin : g_sk_grp
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_or_g (.I0(out_ready_g1[gkg / 8]), .O(out_ready_g[gkg]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_iv_g (.I0(in_valid_g1[gkg / 8]),  .O(in_valid_g[gkg]));
		end
`elsif SYNTH_KINTEX_ULTRASCALE
		for (gkg = 0; gkg < N_SK_G1; gkg = gkg + 1) begin : g_sk_g1
			assign out_ready_g1[gkg] = out_ready;
			assign in_valid_g1[gkg] = in_valid;
		end
		for (gkg = 0; gkg < N_SK_GRP; gkg = gkg + 1) begin : g_sk_grp
			assign out_ready_g[gkg] = out_ready_g1[gkg / 8];
			assign in_valid_g[gkg] = in_valid_g1[gkg / 8];
		end
`else
		for (gkg = 0; gkg < N_SK_G1; gkg = gkg + 1) begin : g_sk_g1
			assign out_ready_g1[gkg] = out_ready;
			assign in_valid_g1[gkg]  = in_valid;
		end
		for (gkg = 0; gkg < N_SK_GRP; gkg = gkg + 1) begin : g_sk_grp
			assign out_ready_g[gkg] = out_ready_g1[gkg / 8];
			assign in_valid_g[gkg]  = in_valid_g1[gkg / 8];
		end
`endif
	endgenerate

	wire rst_p = !rst_n;
	(* keep = "true" *) reg skid_valid;

	genvar gs;
	generate
		for (gs = 0; gs < N_SL; gs = gs + 1) begin : g_skid_sl
			localparam SL_B = gs * SL_S;
			localparam SL_W = (SL_B + SL_S <= WIDTH) ? SL_S : (WIDTH - SL_B);
			wire sl_out_ready = out_ready_g[gs];
			wire sl_in_valid  = in_valid_g[gs];
			(* shreg_extract = "no" *) reg [SL_W-1:0] out_d_sl;
			(* shreg_extract = "no" *) reg [SL_W-1:0] skid_d_sl;
			(* dont_touch = "true" *) reg out_v_sl;
			(* dont_touch = "true" *) reg skid_v_sl;
			(* dont_touch = "true" *) reg in_r_sl;
			wire load_out_s = skid_v_sl ? sl_out_ready : (sl_in_valid && (sl_out_ready || !out_v_sl));
			wire skid_load_s = sl_in_valid && in_r_sl;
			wire [SL_W-1:0] next_out_s = skid_v_sl ? skid_d_sl : in_data[SL_B +: SL_W];

			always @(posedge clk) begin
				if (load_out_s)
					out_d_sl <= next_out_s;
				if (skid_load_s)
					skid_d_sl <= in_data[SL_B +: SL_W];
			end
			always @(posedge clk or posedge rst_p) begin
				if (rst_p) begin
					out_v_sl  <= 1'b0;
					skid_v_sl <= 1'b0;
					in_r_sl   <= 1'b1;
				end else begin
					if (skid_v_sl) begin
						if (sl_out_ready) begin
							out_v_sl  <= 1'b1;
							skid_v_sl <= 1'b0;
							in_r_sl   <= 1'b1;
						end
					end else begin
						if (sl_out_ready || !out_v_sl) begin
							out_v_sl <= sl_in_valid;
						end else if (sl_in_valid && in_r_sl) begin
							skid_v_sl <= 1'b1;
							in_r_sl   <= 1'b0;
						end
					end
				end
			end
			assign out_data[SL_B +: SL_W] = out_d_sl;
		end
	endgenerate

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			in_ready_r  <= 1'b1;
			out_valid_r <= 1'b0;
			skid_valid  <= 1'b0;
		end else begin
			if (skid_valid) begin
				if (out_ready) begin
					out_valid_r <= 1'b1;
					skid_valid  <= 1'b0;
					in_ready_r  <= 1'b1;
				end
			end else begin
				if (out_ready || !out_valid_r) begin
					out_valid_r <= in_valid;
				end else if (in_valid && in_ready_r) begin
					skid_valid <= 1'b1;
					in_ready_r <= 1'b0;
				end
			end
		end
	end
`endif
endmodule

module atg_su_amb_mux #(
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5,
	parameter N = 2,
	parameter ID_W = 1
) (
	input wire clk,
	input wire rst_n,
	input wire [N-1:0] i_req_valid,
	output wire [N-1:0] i_req_ready,
	input wire [N-1:0] i_req_write,
	input wire [N*(ADDR_W-LINE_SHIFT)-1:0] i_req_line,
	input wire [N*LINE_BYTES-1:0] i_req_be,
	input wire [N*LINE_BYTES*8-1:0] i_req_wdata,
	input wire [N*8-1:0] i_req_tag,
	output wire [N-1:0] i_rsp_valid,
	output wire i_rsp_write,
	output wire [7:0] i_rsp_tag,
	output wire [LINE_BYTES*8-1:0] i_rsp_rdata,
	output wire i_rsp_error,
	output wire o_req_valid,
	input wire o_req_ready,
	output wire o_req_write,
	output wire [ADDR_W-LINE_SHIFT-1:0] o_req_line,
	output wire [LINE_BYTES-1:0] o_req_be,
	output wire [LINE_BYTES*8-1:0] o_req_wdata,
	output wire [7:0] o_req_tag,
	input wire o_rsp_valid,
	input wire o_rsp_write,
	input wire [7:0] o_rsp_tag,
	input wire [LINE_BYTES*8-1:0] o_rsp_rdata,
	input wire o_rsp_error
);
	localparam SLA_W = ADDR_W - LINE_SHIFT;
	localparam SLB = LINE_BYTES * 8;
	localparam TAG_LO = 8 - ID_W;

	wire rst_p = !rst_n;
	reg [3:0] lock_r;
	reg [4*ID_W-1:0] lock_k_r;
	reg [ID_W-1:0] pick;
	reg any;
	integer i;

	always @(*) begin
		pick = {ID_W{1'b0}};
		any = 1'b0;
		for (i = N - 1; i >= 0; i = i - 1)
			if (i_req_valid[i]) begin
				/* verilator lint_off WIDTHTRUNC */
				pick = i;
				/* verilator lint_on WIDTHTRUNC */
				any = 1'b1;
			end
	end

	wire [ID_W-1:0] k0 = lock_r[0] ? lock_k_r[0*ID_W +: ID_W] : pick;
	wire [ID_W-1:0] k1 = lock_r[1] ? lock_k_r[1*ID_W +: ID_W] : pick;
	wire [ID_W-1:0] k2 = lock_r[2] ? lock_k_r[2*ID_W +: ID_W] : pick;
	wire [ID_W-1:0] k3 = lock_r[3] ? lock_k_r[3*ID_W +: ID_W] : pick;
	wire [ID_W-1:0] k3_tag, k3_ctl;
`ifdef SYNTH_KINTEX7
	genvar gk3;
	generate
		for (gk3 = 0; gk3 < ID_W; gk3 = gk3 + 1) begin : g_k3_buf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_k3t (.I0(k3[gk3]), .O(k3_tag[gk3]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_k3c (.I0(k3[gk3]), .O(k3_ctl[gk3]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar gk3;
	generate
		for (gk3 = 0; gk3 < ID_W; gk3 = gk3 + 1) begin : g_k3_buf
			assign k3_tag[gk3] = k3[gk3];
			assign k3_ctl[gk3] = k3[gk3];
		end
	endgenerate
`else
	assign k3_tag = k3;
	assign k3_ctl = k3;
`endif
	wire [7:0] tag_k = i_req_tag[k3_tag * 8 +: 8];

	genvar gb;
	generate
		for (gb = 0; gb < SLA_W; gb = gb + 1) begin : g_line_bit
			wire [ID_W-1:0] kb = (gb < 10) ? k0 : (gb < 20) ? k1 : k2;
			reg bit_v;
			integer ji;
			always @(*) begin
				bit_v = i_req_line[gb];
				for (ji = 1; ji < N; ji = ji + 1) begin
					if (kb == ji[ID_W-1:0])
						bit_v = i_req_line[ji * SLA_W + gb];
				end
			end
			assign o_req_line[gb] = bit_v;
		end
	endgenerate

	assign o_req_valid = lock_r[3] ? 1'b1 : any;
	assign o_req_write = i_req_write[k3_ctl];
	assign o_req_be = i_req_be[k3_ctl * LINE_BYTES +: LINE_BYTES];
	assign o_req_wdata = i_req_wdata[k3_ctl * SLB +: SLB];
	assign o_req_tag = {k3_tag, tag_k[TAG_LO-1:0]};

	wire o_rsp_tag7_a, o_rsp_tag7_b, o_rsp_valid_a, o_rsp_valid_b;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ort7a (.I0(o_rsp_tag[7]), .O(o_rsp_tag7_a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ort7b (.I0(o_rsp_tag[7]), .O(o_rsp_tag7_b));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_orva  (.I0(o_rsp_valid),  .O(o_rsp_valid_a));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_orvb  (.I0(o_rsp_valid),  .O(o_rsp_valid_b));
`else
	assign o_rsp_tag7_a = o_rsp_tag[7];
	assign o_rsp_tag7_b = o_rsp_tag[7];
	assign o_rsp_valid_a = o_rsp_valid;
	assign o_rsp_valid_b = o_rsp_valid;
`endif
	genvar g;
	generate
		for (g = 0; g < N; g = g + 1) begin : g_port
			wire o_rsp_tag7_g = (g < (N / 2)) ? o_rsp_tag7_a : o_rsp_tag7_b;
			wire o_rsp_valid_g = (g < (N / 2)) ? o_rsp_valid_a : o_rsp_valid_b;
			wire [7:TAG_LO] rt_hi;
			if (TAG_LO == 7) begin : g_t7
				assign rt_hi = o_rsp_tag7_g;
			end else begin : g_tn
				assign rt_hi = {o_rsp_tag7_g, o_rsp_tag[6:TAG_LO]};
			end
			assign i_req_ready[g] = o_req_valid && o_req_ready && k3 == g;
			assign i_rsp_valid[g] = o_rsp_valid_g && rt_hi == g;
		end
	endgenerate

	assign i_rsp_write = o_rsp_write;
	assign i_rsp_tag = {{ID_W{1'b0}}, o_rsp_tag[TAG_LO-1:0]};
	assign i_rsp_rdata = o_rsp_rdata;
	assign i_rsp_error = o_rsp_error;

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			lock_r <= 4'b0000;
			lock_k_r <= {(4*ID_W){1'b0}};
		end else begin
			lock_r <= {4{o_req_valid && !o_req_ready}};
			lock_k_r <= {k3, k2, k1, k0};
		end
	end

	wire unused_ok = &{1'b0, tag_k[7:TAG_LO]};
endmodule

module atg_su #(
`ifdef CFG_SU_NPHYS
	parameter NPHYS = `CFG_SU_NPHYS,	/* Physical lanes: 4, 8, 16 or 32 (a warp is 32 lanes, one instruction takes 32/NPHYS cycles) */
`else
	parameter NPHYS = 8,
`endif
`ifdef CFG_SU_NWARPS
	parameter NWARPS = `CFG_SU_NWARPS,	/* Resident warps (slots): 2, 4 or 8 */
`else
	parameter NWARPS = 4,
`endif
	parameter WARP_W = 2,	/* log2(NWARPS) */
`ifdef CFG_SU_GRP_W
	parameter GRP_W = `CFG_SU_GRP_W,	/* log2(32/NPHYS): the lane-group number of a warp (0 for NPHYS 32 is given as 1 bit) */
`else
	parameter GRP_W = 2,
`endif
`ifdef CFG_SU_NREGS
	parameter NREGS = `CFG_SU_NREGS,	/* GPRs per thread: 32 or 64 (r0..r62 at most; 63 is rq) */
`else
	parameter NREGS = 32,
`endif
	parameter SB_ENTRIES = 4,	/* Scoreboard entries per warp (KC705 8) */
	parameter SBE_W = 2,	/* log2(SB_ENTRIES); the value of all ones above the entries is "no entry" (an entry index is SBE_W+1 bits) */
	parameter UOP_W = 113,	/* Width of the decoded instruction (= ATG_UOP_W of include/atg_su_uop.vh) */
	parameter SHORT_LAT = 9,	/* Cycles from x_valid to the short result (one fixed pipeline for classes a and f, design §3.1.1) */
	parameter NSU = 1,	/* SUs in the GPU */
	parameter SU_INDEX = 0,	/* This SU's number */
	parameter FRAG_RESERVE = 1,	/* Slots kept for fragment warps */
`ifdef CFG_ENABLE_FP16
	parameter PACKED = 1,	/* Packed fp16 arithmetic */
`else
	parameter PACKED = 0,
`endif
	parameter PK_SHARED = 0,	/* With PACKED: the fp16 arithmetic on the FPU's fp32 datapath, a half a cycle (atg_su_fpu) */
`ifdef CFG_ENABLE_SUBGROUP
	parameter SUBGROUP = 1,	/* shfl/vote/ballot */
`else
	parameter SUBGROUP = 0,
`endif
`ifdef CFG_ENABLE_SA
	parameter HAS_SA = 1,	/* SA attached (v1 0) */
`else
	parameter HAS_SA = 0,
`endif
`ifdef CFG_ENABLE_MESH
	parameter HAS_MESH = (`CFG_ENABLE_MESH != 0),
`else
	parameter HAS_MESH = 0,
`endif
	parameter MS4 = 0,	/* 4x multisampling (CAPS[29]): texsz.s */
`ifdef CFG_SU_LDS_KB
	parameter LDS_BYTES = `CFG_SU_LDS_KB * 1024,	/* Shared memory bytes */
`else
	parameter LDS_BYTES = 4096,
`endif
`ifdef CFG_ENABLE_SFU
	parameter HAS_SFU = 1,	/* Hardware SFU (XU transcendental unit) */
`else
	parameter HAS_SFU = 0,
`endif
	parameter PT_ENTRIES = 64,	/* PT vertices */
	parameter VARY_WORDS = 16,	/* Varying words per vertex, at most 64 (KC705 64) */
	parameter ADDR_W = 32,	/* GPU address width */
	parameter LINE_BYTES = 32,	/* AMB line size: 32 or 64 (KC705) */
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter MRT_COUNT = 8,	/* Colour attachments supported (1..8) */
	parameter DUAL_SOURCE = 1,	/* Dual-source color1 export support (0/1) */
	parameter SHARED_PT = 0,	/* 1: vertex PT writes + wc_end stream out to Spine PT */
	parameter HAS_GFX = 1,		/* 1: VF/RX/ROP support; 0: compute-only SU */
	parameter HAS_TU = 1		/* 1: atg_su_tex present; 0: stubbed */
) (
	input wire clk,
	(* keep = "true" *) input wire rst_n,
	/* STATE broadcast (from atg_cp_state) */
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,
	/* From the CP */
	input wire cs_kick,
	input wire cs_mesh,
	input wire lc_kick,
	input wire [3:0] inv,
	/* Vertex warps from the VF */
	input wire vl_req,
	output wire vl_gnt,
	output wire [WARP_W-1:0] vl_slot,
	output wire [7:0] vl_ptbase,
	output wire vl_avail,
	input wire vl_we,
	input wire [5:0] vl_reg,
	input wire [4:0] vl_lane,
	input wire [31:0] vl_data,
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
	input wire [31:0] fl_data,
	input wire fl_pw_we,
	input wire [11:0] fl_pw_addr,
	input wire [31:0] fl_pw_data,
	input wire fl_go,
	input wire [31:0] fl_mask,
	input wire [63:0] fl_info,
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
	/* TU */
	output wire tx_valid,
	input wire tx_ready,
	output wire [7:0] tx_op,
	output wire [15:0] tx_slot,
	output wire [15:0] tx_samp_slot,
	output wire tx_vs,
	output wire tx_cs,
	output wire [3:0] tx_mask,
	output wire [639:0] tx_coord,
	output wire [11:0] tx_off,
	output wire [15:0] tx_tag,
	output wire tx_last,
	input wire tr_valid,
	output wire tr_ready,
	input wire [15:0] tr_tag,
	input wire [511:0] tr_data,
	input wire tr_last,
	/* ROP */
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
	output wire [154:0] ex_aux,	/* {rt[2:0], qlast, qfirst, nocol, front, d_s, zexp, smask} (atg_su_exp) */
	/* Meshlet Primitive Export to RX (atg_rx_setup) */
	output wire mesh_valid,
	input wire mesh_ready,
	output wire [701:0] mesh_tri,
	output wire mesh_last,
	output wire [15:0] mesh_id,
	/* AMB client port (design §4.1) */
	output wire d_req_valid,
	input wire d_req_ready,
	output wire d_req_write,
	output wire [ADDR_W-LINE_SHIFT-1:0] d_req_line,
	output wire [LINE_BYTES-1:0] d_req_be,
	output wire [LINE_BYTES*8-1:0] d_req_wdata,
	output wire [7:0] d_req_tag,
	input wire d_rsp_valid,
	input wire d_rsp_write,
	input wire [7:0] d_rsp_tag,
	input wire [LINE_BYTES*8-1:0] d_rsp_rdata,
	input wire d_rsp_error,
	/* AMB client port (design §4.1) */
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
	/* Atomics (atg_mc_atom) */
	output wire at_valid,
	output wire [1:0] at_stage,
	input wire at_ready,
	output wire [3:0] at_op,
	output wire [ADDR_W-3:0] at_addr,
	output wire [31:0] at_a,
	output wire [31:0] at_b,
	input wire at_rsp_valid,
	input wire [31:0] at_old,
	input wire at_error,
	/* Systolic array (reserved, design §3.9) */
	output wire sa_push_valid,
	input wire sa_push_ready,
	output wire [NPHYS*32-1:0] sa_push_data,
	input wire sa_pop_valid,
	output wire sa_pop_ready,
	input wire [NPHYS*32-1:0] sa_pop_data,
	output wire sa_ctl_valid,
	output wire [31:0] sa_ctl_data,
	input wire [31:0] sa_qstat,
	input wire [31:0] sa_stat,
	input wire [31:0] sa_qtag,
	/* Status */
	output wire busy,
	output wire [3:0] fsm,
	/* Session protection: clear the RF, LDS, primitive tables, constants and export buffer */
	input wire scrub,
	output wire scrub_busy,
	output wire fault,
	output wire [7:0] fault_kind,
	output wire [63:0] fault_addr,
	output wire [3:0] fault_stage,
	output wire fault_wr
);
	/* The memories' scrubs (session protection). */
	wire rst_p = !rst_n;
	wire scrub_rf, scrub_lda, scrub_lds, scrub_cbank, scrub_exp, scrub_pt;
	wire fl_go_sch, fl_go_ws, fl_go_exp, vl_go_sch, vl_go_ws, vl_go_pt;
	wire [4:0] fl_lane_exp, fl_lane_exp_w, fl_lane_wb;
	wire [31:0] fl_data_exp, fl_data_wb;
	wire [WARP_W-1:0] fl_slot_rf, fl_slot_exp, fl_slot_wb, vl_slot_rf, vl_slot_wb;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sc_rf  (.I0(scrub), .O(scrub_rf));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sc_lda (.I0(scrub), .O(scrub_lda));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sc_lds (.I0(scrub), .O(scrub_lds));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sc_cb  (.I0(scrub), .O(scrub_cbank));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sc_exp (.I0(scrub), .O(scrub_exp));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sc_pt  (.I0(scrub), .O(scrub_pt));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_fl_sch (.I0(fl_go), .O(fl_go_sch));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_fl_ws  (.I0(fl_go), .O(fl_go_ws));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_fl_exp (.I0(fl_go), .O(fl_go_exp));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_vl_sch (.I0(vl_go), .O(vl_go_sch));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_vl_ws  (.I0(vl_go), .O(vl_go_ws));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_vl_pt  (.I0(vl_go), .O(vl_go_pt));
	genvar gflb, gswb;
	for (gflb = 0; gflb < 5; gflb = gflb + 1) begin : g_fllb
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_fle  (.I0(fl_lane[gflb]), .O(fl_lane_exp[gflb]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_flew (.I0(fl_lane[gflb]), .O(fl_lane_exp_w[gflb]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_flw  (.I0(fl_lane[gflb]), .O(fl_lane_wb[gflb]));
	end
	for (gflb = 0; gflb < 32; gflb = gflb + 1) begin : g_fldb
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_fde (.I0(fl_data[gflb]), .O(fl_data_exp[gflb]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_fdw (.I0(fl_data[gflb]), .O(fl_data_wb[gflb]));
	end
	for (gswb = 0; gswb < WARP_W; gswb = gswb + 1) begin : g_fswb
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_fsrf  (.I0(fl_slot[gswb]), .O(fl_slot_rf[gswb]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_fsexp (.I0(fl_slot[gswb]), .O(fl_slot_exp[gswb]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_fswb  (.I0(fl_slot[gswb]), .O(fl_slot_wb[gswb]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_vsrf  (.I0(vl_slot[gswb]), .O(vl_slot_rf[gswb]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_vswb  (.I0(vl_slot[gswb]), .O(vl_slot_wb[gswb]));
	end
`elsif SYNTH_KINTEX_ULTRASCALE
	assign scrub_rf = scrub;
	assign scrub_lda = scrub;
	assign scrub_lds = scrub;
	assign scrub_cbank = scrub;
	assign scrub_exp = scrub;
	assign scrub_pt = scrub;
	assign fl_go_sch = fl_go;
	assign fl_go_ws = fl_go;
	assign fl_go_exp = fl_go;
	assign vl_go_sch = vl_go;
	assign vl_go_ws = vl_go;
	assign vl_go_pt = vl_go;
	genvar gflb, gswb;
	for (gflb = 0; gflb < 5; gflb = gflb + 1) begin : g_fllb
		assign fl_lane_exp[gflb] = fl_lane[gflb];
		assign fl_lane_exp_w[gflb] = fl_lane[gflb];
		assign fl_lane_wb[gflb] = fl_lane[gflb];
	end
	for (gflb = 0; gflb < 32; gflb = gflb + 1) begin : g_fldb
		assign fl_data_exp[gflb] = fl_data[gflb];
		assign fl_data_wb[gflb] = fl_data[gflb];
	end
	for (gswb = 0; gswb < WARP_W; gswb = gswb + 1) begin : g_fswb
		assign fl_slot_rf[gswb] = fl_slot[gswb];
		assign fl_slot_exp[gswb] = fl_slot[gswb];
		assign fl_slot_wb[gswb] = fl_slot[gswb];
		assign vl_slot_rf[gswb] = vl_slot[gswb];
		assign vl_slot_wb[gswb] = vl_slot[gswb];
	end
`else
	assign scrub_rf    = scrub;
	assign scrub_lda   = scrub;
	assign scrub_lds   = scrub;
	assign scrub_cbank = scrub;
	assign scrub_exp   = scrub;
	assign scrub_pt    = scrub;
	assign fl_go_sch   = fl_go;
	assign fl_go_ws    = fl_go;
	assign fl_go_exp   = fl_go;
	assign vl_go_sch   = vl_go;
	assign vl_go_ws    = vl_go;
	assign vl_go_pt    = vl_go;
	assign fl_lane_exp   = fl_lane;
	assign fl_lane_exp_w = fl_lane;
	assign fl_lane_wb    = fl_lane;
	assign fl_data_exp = fl_data;
	assign fl_data_wb  = fl_data;
	assign fl_slot_rf  = fl_slot;
	assign fl_slot_exp = fl_slot;
	assign fl_slot_wb  = fl_slot;
	assign vl_slot_rf  = vl_slot;
	assign vl_slot_wb  = vl_slot;
`endif
	wire scb_rf, scb_lda, scb_lds, scb_cbank, scb_exp, scb_pt;
	localparam DW = NPHYS * 32;
	localparam LA_W = ADDR_W - LINE_SHIFT;
	localparam LB = LINE_BYTES * 8;

	/* Front end. */
	wire f_valid, f_ready;
	wire [WARP_W-1:0] f_warp;
	wire [15:0] f_pc;
	wire [31:0] f_addr;
	wire ic_req, ic_ready, ic_rvalid;
	wire [31:0] ic_addr;
	wire [63:0] ic_rdata;
	wire d_valid, d_ready;
	wire [WARP_W-1:0] d_warp;
	wire [15:0] d_pc;
	wire [63:0] d_instr;
	wire u_valid, u_ready;
	wire [WARP_W-1:0] u_warp;
	wire [15:0] u_pc;
	wire [UOP_W-1:0] u_uop;
	wire i_valid, i_ready;
	wire [WARP_W-1:0] i_warp;
	wire [15:0] i_pc;
	wire [UOP_W-1:0] i_uop;
	wire [SBE_W:0] i_sbe;
	wire sb_fb_valid;
	wire [WARP_W-1:0] sb_fb_warp;
	wire [1:0] sb_fb_kind;
	wire [NWARPS-1:0] wake;
	(* max_fanout = 12 *) reg r_fb_valid;
	(* max_fanout = 12 *) reg [WARP_W-1:0] r_fb_warp;
	(* max_fanout = 12 *) reg [1:0] r_fb_kind;
	(* max_fanout = 12 *) reg [NWARPS-1:0] r_wake;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			r_fb_valid <= 1'b0;
			r_fb_warp <= {WARP_W{1'b0}};
			r_fb_kind <= 2'd0;
			r_wake <= {NWARPS{1'b0}};
		end else begin
			r_fb_valid <= sb_fb_valid;
			r_fb_warp <= sb_fb_warp;
			r_fb_kind <= sb_fb_kind;
			r_wake <= wake;
		end
	end
	wire wc_valid;
	wire [WARP_W-1:0] wc_warp;
	wire [1:0] wc_op;
	wire [15:0] wc_pc;
	wire [WARP_W-1:0] q_warp;
	wire [WARP_W-1:0] a_q_warp;
	wire [WARP_W*4-1:0] a_q_warp_rep;
	wire [159:0] q_info;
	wire [31:0] q_ext;
	wire [31:0] q_exec, q_killed;
	wire init_valid;
	wire [WARP_W-1:0] init_warp;
	wire [31:0] init_mask;
	wire pt_ok, xr_valid;
	wire [WARP_W-1:0] xr_warp;
	reg r_xr_valid;
	reg [WARP_W-1:0] r_xr_warp;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			r_xr_valid <= 1'b0;
			r_xr_warp  <= {WARP_W{1'b0}};
		end else begin
			r_xr_valid <= xr_valid;
			r_xr_warp  <= xr_warp;
		end
	end
	wire sched_busy, sb_busy, cbank_busy;
	wire sb_fault;
	wire [15:0] sb_fault_pc;
	wire [WARP_W-1:0] sb_fault_warp;
	/* Deferred release for faulted warps parked in S_WC so S_FAULTED aborts ahead of su_busy=0
	 * on whole-GPU faults while isolated session faults recover cleanly. */
	reg [15:0] fault_rel_sr;
	reg [NWARPS-1:0] fault_rel_pend;
	reg fault_rel_ready_r;
	reg [WARP_W-1:0] fault_rel_warp_r;
	reg [WARP_W-1:0] fault_rel_warp;
	integer fri;
	always @(*) begin
		fault_rel_warp = {WARP_W{1'b0}};
		for (fri = NWARPS - 1; fri >= 0; fri = fri - 1)
			if (fault_rel_pend[fri])
				fault_rel_warp = fri[WARP_W-1:0];
	end
	wire wc_valid_exp;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_wcvexp (.I0(wc_valid), .O(wc_valid_exp));
`else
	assign wc_valid_exp = wc_valid;
`endif
	wire fault_rel_fire = fault_rel_ready_r && !wc_valid;
	reg lds_bytes_nonzero_r;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p)
			lds_bytes_nonzero_r <= 1'b1;
		else if (st_we && (st_idx == 9'h198))
			lds_bytes_nonzero_r <= (st_wdata != 32'd0);
	end
	wire lds_fault = x_valid_lds && (x_uop_lds[3:0] == 4'd7) && warp_stage[x_warp_lds][1] && !lds_bytes_nonzero_r; /* ATG_UNIT_LDS */

	wire sb_fault_sr, sb_fault_pend, sb_fault_out_lo, sb_fault_out_hi_lo, sb_fault_out_hi_hi;
	wire lds_fault_sr, lds_fault_pend, lds_fault_out_lo, lds_fault_out_hi_lo0, lds_fault_out_hi_lo1, lds_fault_out_hi_hi;
	wire exp_fault_sr, exp_fault_pend, exp_fault_out_lo, exp_fault_out_hi_lo0, exp_fault_out_hi_lo1, exp_fault_out_hi_hi;
	wire [WARP_W-1:0] lsu_fw_pend, lsu_fw_out;
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sbfs   (.I0(sb_fault),  .O(sb_fault_sr));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sbfp   (.I0(sb_fault),  .O(sb_fault_pend));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sbfol  (.I0(sb_fault),  .O(sb_fault_out_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sbfohl (.I0(sb_fault),  .O(sb_fault_out_hi_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sbfohh (.I0(sb_fault),  .O(sb_fault_out_hi_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ldfs   (.I0(lds_fault), .O(lds_fault_sr));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ldfp   (.I0(lds_fault), .O(lds_fault_pend));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ldfol  (.I0(lds_fault), .O(lds_fault_out_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ldfohl0 (.I0(lds_fault), .O(lds_fault_out_hi_lo0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ldfohl1 (.I0(lds_fault), .O(lds_fault_out_hi_lo1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ldfohh  (.I0(lds_fault), .O(lds_fault_out_hi_hi));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_exfs  (.I0(exp_fault), .O(exp_fault_sr));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_exfp  (.I0(exp_fault), .O(exp_fault_pend));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_exfol (.I0(exp_fault), .O(exp_fault_out_lo));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_exfohl0 (.I0(exp_fault), .O(exp_fault_out_hi_lo0));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_exfohl1 (.I0(exp_fault), .O(exp_fault_out_hi_lo1));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_exfohh  (.I0(exp_fault), .O(exp_fault_out_hi_hi));
	genvar glfw;
	for (glfw = 0; glfw < WARP_W; glfw = glfw + 1) begin : g_lfw
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lfwp (.I0(lsu_fault_warp[glfw]), .O(lsu_fw_pend[glfw]));
		(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_lfwo (.I0(lsu_fault_warp[glfw]), .O(lsu_fw_out[glfw]));
	end
`else
	assign sb_fault_sr     = sb_fault;  assign sb_fault_pend   = sb_fault;
	assign sb_fault_out_lo = sb_fault;  assign sb_fault_out_hi_lo = sb_fault; assign sb_fault_out_hi_hi = sb_fault;
	assign lds_fault_sr    = lds_fault; assign lds_fault_pend  = lds_fault;
	assign lds_fault_out_lo= lds_fault; assign lds_fault_out_hi_lo0= lds_fault; assign lds_fault_out_hi_lo1= lds_fault; assign lds_fault_out_hi_hi= lds_fault;
	assign exp_fault_sr    = exp_fault; assign exp_fault_pend  = exp_fault;
	assign exp_fault_out_lo= exp_fault; assign exp_fault_out_hi_lo0= exp_fault; assign exp_fault_out_hi_lo1= exp_fault; assign exp_fault_out_hi_hi= exp_fault;
	assign lsu_fw_pend     = lsu_fault_warp;
	assign lsu_fw_out      = lsu_fault_warp;
`endif
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			fault_rel_sr      <= 16'd0;
			fault_rel_pend    <= {NWARPS{1'b0}};
			fault_rel_ready_r <= 1'b0;
			fault_rel_warp_r  <= {WARP_W{1'b0}};
		end else begin
			fault_rel_sr <= (sb_fault_sr || lsu_fault || lds_fault_sr || exp_fault_sr) ? 16'h0001 : {fault_rel_sr[14:0], 1'b0};
			if (sb_fault_pend)
				fault_rel_pend[sb_fault_warp] <= 1'b1;
			if (lsu_fault)
				fault_rel_pend[lsu_fw_pend] <= 1'b1;
			if (lds_fault_pend)
				fault_rel_pend[x_warp_lds] <= 1'b1;
			if (exp_fault_pend)
				fault_rel_pend[exp_fault_warp] <= 1'b1;
			if (fault_rel_fire && (!sb_fault_pend || (fault_rel_warp_r != sb_fault_warp)) && (!lsu_fault || (fault_rel_warp_r != lsu_fw_pend)) && (!lds_fault_pend || (fault_rel_warp_r != x_warp_lds)) && (!exp_fault_pend || (fault_rel_warp_r != exp_fault_warp)))
				fault_rel_pend[fault_rel_warp_r] <= 1'b0;
			fault_rel_ready_r <= !sb_fault_sr && !lsu_fault && !lds_fault_sr && !exp_fault_sr && !fault_rel_fire && (|fault_rel_pend) && (fault_rel_sr[14:0] == 15'd0);
			fault_rel_warp_r  <= fault_rel_warp;
		end
	end
	wire sch_wc_valid = wc_valid || fault_rel_ready_r;
	wire [WARP_W-1:0] sch_wc_warp = wc_valid ? wc_warp : fault_rel_warp_r;
	wire [1:0] sch_wc_op = wc_valid ? wc_op : 2'd3;
	/* Scoreboard releases, write port, rq. */
	wire rel_valid, wb_stall;
	wire [WARP_W-1:0] rel_warp;
	wire [SBE_W:0] rel_sbe;
	wire [2:0] rel_cls;
	wire w_en;
	wire [WARP_W-1:0] w_warp;
	wire [GRP_W-1:0] w_grp;
	wire [5:0] w_reg;
	wire [DW-1:0] w_data;
	wire [NPHYS-1:0] w_lanes;
	wire r_en;
	wire [7:0] r_en_rep;
	wire [WARP_W-1:0] r_warp;
	wire [GRP_W-1:0] r_grp;
	wire [11:0] r_regs;
	wire [DW-1:0] r_data1, r_data2;
	wire cr_en;
	wire [14:0] cr_idx;
	wire [95:0] cr_data;
	wire rq_pop, rq_push, rq_empty, rq_full;
	wire [DW-1:0] rq_pop_data, rq_push_data;
	/* The execution bus. */
	wire x_valid, x_last;
	wire [WARP_W-1:0] x_warp;
	wire [GRP_W-1:0] x_grp;
	wire [SBE_W:0] x_sbe;
	wire [15:0] x_pc;
	wire [UOP_W-1:0] x_uop;
	wire [DW-1:0] x_a, x_b, x_c;
	wire [2*NPHYS-1:0] x_mask;
	wire [31:0] x_info;
	wire alu_ready;
	wire fpu_ready;
	wire pk_ready;
	wire lane_ready;
	wire lane_sg_emit_done;
	wire lda_ready;
	wire exec_ready;
	wire lsu_ready;
	wire lds_ready;
	wire cbank_ready;
	wire tex_ready;
	wire xu_ready;
	wire div_ready;
	wire exp_ready;
	wire [15:0] unit_ready = {1'b1, 1'b1, exec_ready, lane_sg_emit_done, lda_ready, exp_ready,
		tex_ready, cbank_ready, lds_ready, lsu_ready, div_ready, xu_ready, pk_ready, fpu_ready,
		alu_ready, 1'b1};
	/* The last group of an instruction leaves atg_su_opd (atg_su_sb's interlock). */
	wire x_end;
	/* Short results. */
	wire alu_s_valid;
	wire [7:0] alu_s_valid_rep;
	wire [WARP_W-1:0] alu_s_warp;
	wire [GRP_W-1:0] alu_s_grp;
	wire [6:0] alu_s_rd;
	wire [DW-1:0] alu_s_data;
	wire [NPHYS-1:0] alu_s_lanes;
	wire fpu_s_valid;
	wire [7:0] fpu_s_valid_rep;
	wire [WARP_W-1:0] fpu_s_warp;
	wire [GRP_W-1:0] fpu_s_grp;
	wire [6:0] fpu_s_rd;
	wire [DW-1:0] fpu_s_data;
	wire [NPHYS-1:0] fpu_s_lanes;
	wire pk_s_valid;
	wire [7:0] pk_s_valid_rep;
	wire [WARP_W-1:0] pk_s_warp;
	wire [GRP_W-1:0] pk_s_grp;
	wire [6:0] pk_s_rd;
	wire [DW-1:0] pk_s_data;
	wire [NPHYS-1:0] pk_s_lanes;
	wire lane_s_valid;
	wire [7:0] lane_s_valid_rep;
	wire [WARP_W-1:0] lane_s_warp;
	wire [GRP_W-1:0] lane_s_grp;
	wire [6:0] lane_s_rd;
	wire [DW-1:0] lane_s_data;
	wire [NPHYS-1:0] lane_s_lanes;
	wire lda_s_valid;
	wire [7:0] lda_s_valid_rep;
	wire [WARP_W-1:0] lda_s_warp;
	wire [GRP_W-1:0] lda_s_grp;
	wire [6:0] lda_s_rd;
	wire [DW-1:0] lda_s_data;
	wire [NPHYS-1:0] lda_s_lanes;
	wire exec_s_valid;
	wire [7:0] exec_s_valid_rep;
	wire [WARP_W-1:0] exec_s_warp;
	wire [GRP_W-1:0] exec_s_grp;
	wire [6:0] exec_s_rd;
	wire [DW-1:0] exec_s_data;
	wire [NPHYS-1:0] exec_s_lanes;
	/* Long results. */
	wire lsu_l_valid, lsu_l_ready, lsu_l_wr, lsu_l_last;
	wire [WARP_W-1:0] lsu_l_warp;
	wire [GRP_W-1:0] lsu_l_grp;
	wire [6:0] lsu_l_rd;
	wire [DW-1:0] lsu_l_data;
	wire [NPHYS-1:0] lsu_l_lanes;
	wire [SBE_W:0] lsu_l_sbe;
	wire [2:0] lsu_l_cls;
	wire lds_l_valid, lds_l_ready, lds_l_wr, lds_l_last;
	wire [WARP_W-1:0] lds_l_warp;
	wire [GRP_W-1:0] lds_l_grp;
	wire [6:0] lds_l_rd;
	wire [DW-1:0] lds_l_data;
	wire [NPHYS-1:0] lds_l_lanes;
	wire [SBE_W:0] lds_l_sbe;
	wire [2:0] lds_l_cls;
	wire cbank_l_valid, cbank_l_ready, cbank_l_wr, cbank_l_last;
	wire [WARP_W-1:0] cbank_l_warp;
	wire [GRP_W-1:0] cbank_l_grp;
	wire [6:0] cbank_l_rd;
	wire [DW-1:0] cbank_l_data;
	wire [NPHYS-1:0] cbank_l_lanes;
	wire [SBE_W:0] cbank_l_sbe;
	wire [2:0] cbank_l_cls;
	wire tex_l_valid, tex_l_ready, tex_l_wr, tex_l_last;
	wire [WARP_W-1:0] tex_l_warp;
	wire [GRP_W-1:0] tex_l_grp;
	wire [6:0] tex_l_rd;
	wire [DW-1:0] tex_l_data;
	wire [NPHYS-1:0] tex_l_lanes;
	wire [SBE_W:0] tex_l_sbe;
	wire [2:0] tex_l_cls;
	wire xu_l_valid, xu_l_ready, xu_l_wr, xu_l_last;
	wire [WARP_W-1:0] xu_l_warp;
	wire [GRP_W-1:0] xu_l_grp;
	wire [6:0] xu_l_rd;
	wire [DW-1:0] xu_l_data;
	wire [NPHYS-1:0] xu_l_lanes;
	wire [SBE_W:0] xu_l_sbe;
	wire [2:0] xu_l_cls;
	wire div_l_valid, div_l_ready, div_l_wr, div_l_last;
	wire [WARP_W-1:0] div_l_warp;
	wire [GRP_W-1:0] div_l_grp;
	wire [6:0] div_l_rd;
	wire [DW-1:0] div_l_data;
	wire [NPHYS-1:0] div_l_lanes;
	wire [SBE_W:0] div_l_sbe;
	wire [2:0] div_l_cls;
	/* The LSU's D$ port, and the I$ and constant bank behind one MC port. */
	wire dc_req_valid, dc_req_ready, dc_req_write, dc_rsp_valid, dc_rsp_write, dc_rsp_error;
	wire [LA_W-1:0] dc_req_line;
	wire [LINE_BYTES-1:0] dc_req_be;
	wire [LB-1:0] dc_req_wdata, dc_rsp_rdata;
	wire [7:0] dc_req_tag, dc_rsp_tag;
	wire ic_m_req_valid, ic_m_req_ready, ic_m_req_write, ic_m_rsp_valid, ic_m_rsp_write, ic_m_rsp_error;
	wire [LA_W-1:0] ic_m_req_line;
	wire [LINE_BYTES-1:0] ic_m_req_be;
	wire [LB-1:0] ic_m_req_wdata, ic_m_rsp_rdata;
	wire [7:0] ic_m_req_tag, ic_m_rsp_tag;
	wire cb_m_req_valid, cb_m_req_ready, cb_m_req_write, cb_m_rsp_valid, cb_m_rsp_write, cb_m_rsp_error;
	wire [LA_W-1:0] cb_m_req_line;
	wire [LINE_BYTES-1:0] cb_m_req_be;
	wire [LB-1:0] cb_m_req_wdata, cb_m_rsp_rdata;
	wire [7:0] cb_m_req_tag, cb_m_rsp_tag;
	wire dc_inv;
	wire [1:0] im_rsp_valid_v;
	wire im_rsp_write, im_rsp_error;
	wire [7:0] im_rsp_tag;
	wire [LB-1:0] im_rsp_rdata;

	wire cs_is_mesh_act;
	reg [1:0] warp_stage [0:NWARPS-1];
	integer wsi;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			for (wsi = 0; wsi < NWARPS; wsi = wsi + 1)
				warp_stage[wsi] <= 2'd0;
		end else if (init_valid) begin
			warp_stage[init_warp] <= vl_go_ws ? 2'd0 : (fl_go_ws ? 2'd1 : (cs_is_mesh_act ? 2'd3 : 2'd2));
		end
	end

	wire [NWARPS*2-1:0] warp_stage_packed;
	genvar gwstg;
	generate
		for (gwstg = 0; gwstg < NWARPS; gwstg = gwstg + 1) begin : g_wstg
			assign warp_stage_packed[gwstg*2 +: 2] = warp_stage[gwstg];
		end
	endgenerate

	wire [NWARPS-1:0] warp_ready;
	wire sch_f_valid, sch_f_ready;
	wire [WARP_W-1:0] sch_f_warp;
	wire [15:0] sch_f_pc;
	wire [31:0] sch_f_addr;
	wire sch_f_addr_cy, sk_f_addr_cy;

	wire [31:0] sch_vs_base_hi, sch_fs_base_hi, sch_cs_base_hi;
	atg_su_sched #(
		.NPHYS(NPHYS), .NWARPS(NWARPS), .WARP_W(WARP_W), .NSU(NSU), .SU_INDEX(SU_INDEX),
		.FRAG_RESERVE(FRAG_RESERVE), .GTO(1), .USE_QW_REP(1),
		.HAS_GFX(HAS_GFX), .SHARED_PT(SHARED_PT)
	) sched (
		.clk(clk), .rst_n(rst_n), .st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.vs_base_hi(sch_vs_base_hi), .fs_base_hi(sch_fs_base_hi), .cs_base_hi(sch_cs_base_hi),
		.cs_kick(cs_kick), .cs_mesh(cs_mesh), .cs_is_mesh_act(cs_is_mesh_act),
		.vl_req(vl_req), .vl_gnt(vl_gnt), .vl_slot(vl_slot), .vl_avail(vl_avail),
		.vl_go(vl_go_sch), .vl_mask(vl_mask),
		.fl_req(fl_req), .fl_gnt(fl_gnt), .fl_slot(fl_slot), .fl_avail(fl_avail),
		.fl_go(fl_go_sch), .fl_mask(fl_mask),
		.fl_info(fl_info),
		.f_valid(sch_f_valid), .f_ready(sch_f_ready), .f_warp(sch_f_warp), .f_pc(sch_f_pc), .f_addr(sch_f_addr), .f_addr_cy(sch_f_addr_cy),
		.fb_valid(r_fb_valid), .fb_warp(r_fb_warp), .fb_kind(r_fb_kind), .wake(r_wake),
		.warp_ready(warp_ready),
		.wc_valid(sch_wc_valid), .wc_warp(sch_wc_warp), .wc_op(sch_wc_op), .wc_pc(wc_pc),
		.q_warp(a_q_warp), .q_warp_rep(a_q_warp_rep), .q_info(q_info), .q_ext(q_ext),
		.init_valid(init_valid), .init_warp(init_warp), .init_mask(init_mask),
		.pt_ok(pt_ok), .xr_valid(r_xr_valid), .xr_warp(r_xr_warp), .busy(sched_busy)
	);

	wire [3:0] sch_fv_b, f_rdy_b;
	wire [2:0] fet_sk_rdy_un, fet_sk_v_un;
`ifdef SYNTH_KINTEX7
	genvar gfsk;
	generate
		for (gfsk = 0; gfsk < 4; gfsk = gfsk + 1) begin : g_fsk_b
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_sfvb (.I0(sch_f_valid), .O(sch_fv_b[gfsk]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_frdb (.I0(f_ready),     .O(f_rdy_b[gfsk]));
		end
	endgenerate
`else
	assign sch_fv_b = {4{sch_f_valid}};
	assign f_rdy_b  = {4{f_ready}};
`endif
	atg_su_skid #(.W(WARP_W + 16)) u_fetch_skid (
		.clk(clk), .rst_n(rst_n),
		.in_valid(sch_fv_b[0]), .in_ready(sch_f_ready),
		.in_data({sch_f_warp, sch_f_pc}),
		.out_valid(f_valid), .out_ready(f_rdy_b[0]),
		.out_data({f_warp, f_pc})
	);
	atg_su_skid #(.W(11)) u_fetch_skid1 (
		.clk(clk), .rst_n(rst_n),
		.in_valid(sch_fv_b[1]), .in_ready(fet_sk_rdy_un[0]),
		.in_data(sch_f_addr[10:0]),
		.out_valid(fet_sk_v_un[0]), .out_ready(f_rdy_b[1]),
		.out_data(f_addr[10:0])
	);
	atg_su_skid #(.W(11)) u_fetch_skid2 (
		.clk(clk), .rst_n(rst_n),
		.in_valid(sch_fv_b[2]), .in_ready(fet_sk_rdy_un[1]),
		.in_data(sch_f_addr[21:11]),
		.out_valid(fet_sk_v_un[1]), .out_ready(f_rdy_b[2]),
		.out_data(f_addr[21:11])
	);
	atg_su_skid #(.W(12)) u_fetch_skid3 (
		.clk(clk), .rst_n(rst_n),
		.in_valid(sch_fv_b[3]), .in_ready(fet_sk_rdy_un[2]),
		.in_data({sch_f_addr[31:22], sch_f_addr_cy}),
		.out_valid(fet_sk_v_un[2]), .out_ready(f_rdy_b[3]),
		.out_data({f_addr[31:22], sk_f_addr_cy})
	);

	wire fet_d_valid, fet_d_ready;
	wire [WARP_W-1:0] fet_d_warp;
	wire [15:0] fet_d_pc;
	wire [63:0] fet_d_instr;

	wire [WARP_W-1:0] fet_ic_warp;
	wire fet_ic_req, fet_ic_ready;
	wire [31:0] fet_ic_addr;
	wire fet_ic_addr_cy;
	wire ic_raw_req, ic_raw_ready;
	wire [WARP_W-1:0] ic_raw_warp;
	wire [31:0] ic_raw_addr;
	wire ic_raw_addr_cy;
	wire ic_raw_rvalid;
	wire [63:0] ic_raw_rdata;
	reg ic_rvalid_r;
	reg [63:0] ic_rdata_r;

	assign ic_req    = ic_raw_req;
	assign ic_ready  = ic_raw_ready;
	assign ic_addr   = ic_raw_addr;
	assign ic_rvalid = ic_rvalid_r;
	assign ic_rdata  = ic_rdata_r;

	atg_su_fetch #(.WARP_W(WARP_W)) fetch (
		.clk(clk), .rst_n(rst_n),
		.f_valid(f_valid), .f_ready(f_ready), .f_warp(f_warp), .f_pc(f_pc), .f_addr(f_addr), .f_addr_cy(sk_f_addr_cy),
		.ic_req(fet_ic_req), .ic_warp(fet_ic_warp), .ic_ready(fet_ic_ready), .ic_addr(fet_ic_addr), .ic_addr_cy(fet_ic_addr_cy),
		.ic_rvalid(ic_rvalid_r), .ic_rdata(ic_rdata_r),
		.d_valid(fet_d_valid), .d_ready(fet_d_ready), .d_warp(fet_d_warp), .d_pc(fet_d_pc), .d_instr(fet_d_instr)
	);

	/* Registered skid buffer + return FF stage decoupling fetch from icache tag/fill compare */
	atg_su_skid #(.W(WARP_W + 33), .SL_S(8)) u_ic_req_skid (
		.clk(clk), .rst_n(rst_n),
		.in_valid(fet_ic_req), .in_ready(fet_ic_ready), .in_data({fet_ic_warp, fet_ic_addr_cy, fet_ic_addr}),
		.out_valid(ic_raw_req), .out_ready(ic_raw_ready), .out_data({ic_raw_warp, ic_raw_addr_cy, ic_raw_addr})
	);

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			ic_rvalid_r <= 1'b0;
			ic_rdata_r  <= 64'd0;
		end else begin
			ic_rvalid_r <= ic_raw_rvalid;
			if (ic_raw_rvalid)
				ic_rdata_r <= ic_raw_rdata;
		end
	end

	wire [31:0] ic_base_hi = warp_stage[ic_raw_warp][1] ? sch_cs_base_hi :
	                         warp_stage[ic_raw_warp][0] ? sch_fs_base_hi : sch_vs_base_hi;
	wire [31:0] ic_raw_addr_hi;
	wire ic_hi_co_unused;
	am_add #(.W(32)) u_ichi (.a(ic_base_hi), .b(32'd0), .ci(ic_raw_addr_cy), .s(ic_raw_addr_hi), .co(ic_hi_co_unused));
	atg_su_icache #(.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT)) icache (
		.clk(clk), .rst_n(rst_n),
		.ic_req(ic_raw_req), .ic_ready(ic_raw_ready), .ic_addr(ic_raw_addr), .ic_addr_hi(ic_raw_addr_hi), .ic_tag({6'd0, warp_stage[ic_raw_warp]}),
		.ic_rvalid(ic_raw_rvalid),
		.ic_rdata(ic_raw_rdata), .inv(inv[3]),
		.req_valid(ic_m_req_valid), .req_ready(ic_m_req_ready), .req_write(ic_m_req_write), .req_line(ic_m_req_line), .req_be(ic_m_req_be), .req_wdata(ic_m_req_wdata), .req_tag(ic_m_req_tag), .rsp_valid(ic_m_rsp_valid), .rsp_write(ic_m_rsp_write), .rsp_tag(ic_m_rsp_tag), .rsp_rdata(ic_m_rsp_rdata), .rsp_error(ic_m_rsp_error)
	);

	wire skid_d_valid, skid_d_ready;
	wire [WARP_W-1:0] skid_d_warp;
	wire [15:0] skid_d_pc;
	wire [63:0] skid_d_instr;

	/* Registered skid buffer between fetch and dec to break the 4.9ns decode path */
	wire [4:0] fet_dv_b, sk_dr_b;
	wire [3:0] fet_d_sk_rdy_un, fet_d_sk_v_un;
`ifdef SYNTH_KINTEX7
	genvar gfdsk;
	generate
		for (gfdsk = 0; gfdsk < 5; gfdsk = gfdsk + 1) begin : g_fdsk_b
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_fdvb (.I0(fet_d_valid),  .O(fet_dv_b[gfdsk]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_skdr (.I0(skid_d_ready), .O(sk_dr_b[gfdsk]));
		end
	endgenerate
`else
	assign fet_dv_b = {5{fet_d_valid}};
	assign sk_dr_b  = {5{skid_d_ready}};
`endif
	atg_su_skid #(.W(WARP_W + 16), .SL_S(6)) u_fet_skid (
		.clk(clk), .rst_n(rst_n),
		.in_valid(fet_dv_b[0]), .in_ready(fet_d_ready),
		.in_data({fet_d_warp, fet_d_pc}),
		.out_valid(skid_d_valid), .out_ready(sk_dr_b[0]),
		.out_data({skid_d_warp, skid_d_pc})
	);
	genvar gfins;
	generate
		for (gfins = 0; gfins < 4; gfins = gfins + 1) begin : g_fdsk_i
			atg_su_skid #(.W(16), .SL_S(6)) u_fet_skid_i (
				.clk(clk), .rst_n(rst_n),
				.in_valid(fet_dv_b[1 + gfins]), .in_ready(fet_d_sk_rdy_un[gfins]),
				.in_data(fet_d_instr[gfins*16 +: 16]),
				.out_valid(fet_d_sk_v_un[gfins]), .out_ready(sk_dr_b[1 + gfins]),
				.out_data(skid_d_instr[gfins*16 +: 16])
			);
		end
	endgenerate

	wire dec_u_valid, dec_u_ready;
	wire [WARP_W-1:0] dec_u_warp;
	wire [15:0] dec_u_pc;
	wire [UOP_W-1:0] dec_u_uop;

	localparam [6:0] NREGS_CLAMP = (NREGS > 63) ? 7'd63 : NREGS[6:0];
	reg [6:0] vs_nregs_r, fs_nregs_r, cs_nregs_r;
	reg vs_ge62_r;
	always @(posedge clk or negedge rst_n)
		if (!rst_n) begin
			vs_nregs_r <= NREGS_CLAMP;
			fs_nregs_r <= NREGS_CLAMP;
			cs_nregs_r <= NREGS_CLAMP;
			vs_ge62_r  <= 1'b0;
		end else if (st_we && (st_idx == 9'h191)) begin
			vs_nregs_r <= (st_wdata[7:0] != 8'd0 && st_wdata[7:0] < {1'b0, NREGS_CLAMP}) ? st_wdata[6:0] : NREGS_CLAMP;
			fs_nregs_r <= (st_wdata[15:8] != 8'd0 && st_wdata[15:8] < {1'b0, NREGS_CLAMP}) ? st_wdata[14:8] : NREGS_CLAMP;
			vs_ge62_r  <= (st_wdata[7:0] >= 8'd62);
		end else if (st_we && (st_idx == 9'h029)) begin
			vs_ge62_r  <= (st_wdata[7:0] >= 8'd62);
		end else if (st_we && (st_idx == 9'h195)) begin
			cs_nregs_r <= (st_wdata[23:16] != 8'd0 && st_wdata[23:16] < {1'b0, NREGS_CLAMP}) ? st_wdata[22:16] : NREGS_CLAMP;
		end

	wire [1:0] dec_stage_w = warp_stage[skid_d_warp];
	wire [6:0] dec_nregs_w = (dec_stage_w == 2'd1) ? fs_nregs_r : (dec_stage_w[1]) ? cs_nregs_r : vs_nregs_r;

	atg_su_dec #(
		.WARP_W(WARP_W), .UOP_W(UOP_W), .NREGS(NREGS), .PACKED(PACKED), .SUBGROUP(SUBGROUP),
		.HAS_SA(HAS_SA), .MS4(MS4), .PIPE_TAB(1), .ADDR_W(ADDR_W)
	) dec (
		.clk(clk), .rst_n(rst_n),
		.d_valid(skid_d_valid), .d_ready(skid_d_ready), .d_warp(skid_d_warp), .d_pc(skid_d_pc), .d_instr(skid_d_instr),
		.d_nregs(dec_nregs_w),
		.u_valid(dec_u_valid), .u_ready(dec_u_ready), .u_warp(dec_u_warp), .u_pc(dec_u_pc), .u_uop(dec_u_uop)
	);

	/* Registered skid buffer on dec-to-sb interface to break the 5.2ns hazard-check feedback loop */
	wire [8:0] dec_uv_b, u_rdy_b;
	wire [7:0] dec_sk_rdy_un, dec_sk_v_un;
`ifdef SYNTH_KINTEX7
	genvar gdsk;
	generate
		for (gdsk = 0; gdsk < 9; gdsk = gdsk + 1) begin : g_dsk_b
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_duvb (.I0(dec_u_valid), .O(dec_uv_b[gdsk]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_urdb (.I0(u_ready),     .O(u_rdy_b[gdsk]));
		end
	endgenerate
`else
	assign dec_uv_b = {9{dec_u_valid}};
	assign u_rdy_b  = {9{u_ready}};
`endif
	atg_su_skid #(.W(WARP_W + 16)) u_dec_skid (
		.clk(clk), .rst_n(rst_n),
		.in_valid(dec_uv_b[0]), .in_ready(dec_u_ready),
		.in_data({dec_u_warp, dec_u_pc}),
		.out_valid(u_valid), .out_ready(u_rdy_b[0]),
		.out_data({u_warp, u_pc})
	);
	genvar gduop;
	generate
		for (gduop = 0; gduop < 7; gduop = gduop + 1) begin : g_dsk_uop
			atg_su_skid #(.W(15)) u_dec_skid_s (
				.clk(clk), .rst_n(rst_n),
				.in_valid(dec_uv_b[1 + gduop]), .in_ready(dec_sk_rdy_un[gduop]),
				.in_data(dec_u_uop[gduop*15 +: 15]),
				.out_valid(dec_sk_v_un[gduop]), .out_ready(u_rdy_b[1 + gduop]),
				.out_data(u_uop[gduop*15 +: 15])
			);
		end
	endgenerate
	atg_su_skid #(.W(UOP_W - 105)) u_dec_skid_hi (
		.clk(clk), .rst_n(rst_n),
		.in_valid(dec_uv_b[8]), .in_ready(dec_sk_rdy_un[7]),
		.in_data(dec_u_uop[UOP_W-1:105]),
		.out_valid(dec_sk_v_un[7]), .out_ready(u_rdy_b[8]),
		.out_data(u_uop[UOP_W-1:105])
	);

	atg_su_sb #(
		.NPHYS(NPHYS), .SHORT_LAT(SHORT_LAT + (32 / NPHYS) + 1), .BYPASS(0), .NWARPS(NWARPS), .WARP_W(WARP_W), .SB_ENTRIES(SB_ENTRIES), .SBE_W(SBE_W), .UOP_W(UOP_W), .FAST_REL(0)
	) sb (
		.clk(clk), .rst_n(rst_n),
		.u_valid(u_valid), .u_ready(u_ready), .u_warp(u_warp), .u_pc(u_pc), .u_uop(u_uop),
		.i_valid(i_valid), .i_ready(i_ready), .i_warp(i_warp), .i_pc(i_pc), .i_uop(i_uop),
		.i_sbe(i_sbe), .x_end(x_end),
		.fb_valid(sb_fb_valid), .fb_warp(sb_fb_warp), .fb_kind(sb_fb_kind), .wake(wake),
		.warp_ready(warp_ready),
		.rel_valid(rel_valid), .rel_warp(rel_warp), .rel_sbe(rel_sbe), .rel_cls(rel_cls),
		.wb_stall(wb_stall), .rq_empty(rq_empty), .rq_full(rq_full),
		.busy(sb_busy), .fault(sb_fault), .fault_pc(sb_fault_pc),
		.fault_warp(sb_fault_warp)
	);

	atg_su_rf #(
		.NPHYS(NPHYS), .NWARPS(NWARPS), .WARP_W(WARP_W), .GRP_W(GRP_W), .NREGS(NREGS), .REG_IO(1), .USE_REN_REP(1)
	) rf (
		.scrub(scrub_rf), .scrub_busy(scb_rf),
		.clk(clk), .rst_n(rst_n),
		.w_en(w_en), .w_warp(w_warp), .w_grp(w_grp), .w_reg(w_reg), .w_data(w_data),
		.w_lanes(w_lanes),
		.r_en(r_en), .r_en_rep(r_en_rep), .r_warp(r_warp), .r_grp(r_grp), .r_reg1(r_regs[5:0]), .r_reg2(r_regs[11:6]),
		.r_data1(r_data1), .r_data2(r_data2)
	);

	wire alu_fwd_ex4_valid, alu_fwd_ex5_valid;
	wire [WARP_W-1:0] alu_fwd_ex4_warp, alu_fwd_ex5_warp;
	wire [GRP_W-1:0] alu_fwd_ex4_grp, alu_fwd_ex5_grp;
	wire [6:0] alu_fwd_ex4_rd, alu_fwd_ex5_rd;
	wire [DW-1:0] alu_fwd_ex4_data, alu_fwd_ex5_data;
	wire [NPHYS-1:0] alu_fwd_ex4_lanes, alu_fwd_ex5_lanes;

	wire fpu_fwd_ex4_valid, fpu_fwd_ex5_valid;
	wire [WARP_W-1:0] fpu_fwd_ex4_warp, fpu_fwd_ex5_warp;
	wire [GRP_W-1:0] fpu_fwd_ex4_grp, fpu_fwd_ex5_grp;
	wire [6:0] fpu_fwd_ex4_rd, fpu_fwd_ex5_rd;
	wire [DW-1:0] fpu_fwd_ex4_data, fpu_fwd_ex5_data;
	wire [NPHYS-1:0] fpu_fwd_ex4_lanes, fpu_fwd_ex5_lanes;

	wire fwd_wb_valid = w_en;
	wire [WARP_W-1:0] fwd_wb_warp = w_warp;
	wire [GRP_W-1:0] fwd_wb_grp = w_grp;
	wire [6:0] fwd_wb_rd = {1'b0, w_reg};
	wire [DW-1:0] fwd_wb_data = w_data;
	wire [NPHYS-1:0] fwd_wb_lanes = w_lanes;

	wire alu_fwd_ex3_valid;
	wire [WARP_W-1:0] alu_fwd_ex3_warp;
	wire [GRP_W-1:0] alu_fwd_ex3_grp;
	wire [6:0] alu_fwd_ex3_rd;
	wire [UOP_W-1:0] x_uop_pt_ded;
	wire [2*UOP_W-1:0] x_uop_rep;

	wire vl_sys_hit = vl_we && (vl_reg == 6'd60 || vl_reg == 6'd61);
	wire vl_we_rf   = vl_we && !(vl_sys_hit && (!vs_ge62_r || (NREGS < 62)));
	wire [4:0] vl_lane_opd_b, vl_lane_rf_b;
	wire [WARP_W-1:0] vl_slot_opd_b, vl_slot_rf_b;
`ifdef SYNTH_KINTEX7
	generate
		genvar gvlb;
		for (gvlb = 0; gvlb < 5; gvlb = gvlb + 1) begin : g_vll_b
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_vll_o (.I0(vl_lane[gvlb]), .O(vl_lane_opd_b[gvlb]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_vll_r (.I0(vl_lane[gvlb]), .O(vl_lane_rf_b[gvlb]));
		end
		for (gvlb = 0; gvlb < WARP_W; gvlb = gvlb + 1) begin : g_vls_b
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_vls_o (.I0(vl_slot_wb[gvlb]), .O(vl_slot_opd_b[gvlb]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_vls_r (.I0(vl_slot_wb[gvlb]), .O(vl_slot_rf_b[gvlb]));
		end
	endgenerate
`else
	assign vl_lane_opd_b = vl_lane;
	assign vl_lane_rf_b  = vl_lane;
	assign vl_slot_opd_b = vl_slot_wb;
	assign vl_slot_rf_b  = vl_slot_wb;
`endif

	wire [31:0] q_exec_opd, q_killed_opd;
`ifdef SYNTH_KINTEX7
	genvar gqe;
	generate
		for (gqe = 0; gqe < 32; gqe = gqe + 1) begin : g_qek_buf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_qeopd (.I0(q_exec[gqe]),   .O(q_exec_opd[gqe]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_qkopd (.I0(q_killed[gqe]), .O(q_killed_opd[gqe]));
		end
	endgenerate
`else
	assign q_exec_opd   = q_exec;
	assign q_killed_opd = q_killed;
`endif
	atg_su_opd #(
		.NPHYS(NPHYS), .WARP_W(WARP_W), .GRP_W(GRP_W), .SBE_W(SBE_W), .UOP_W(UOP_W),
		.WARP_BASE(SU_INDEX * NWARPS), .REG_IO(1)
	) opd (
		.clk(clk), .rst_n(rst_n),
		.i_valid(i_valid), .i_ready(i_ready), .i_warp(i_warp), .i_pc(i_pc), .i_uop(i_uop),
		.i_sbe(i_sbe),
		.r_en(r_en), .r_en_rep(r_en_rep), .r_warp(r_warp), .r_grp(r_grp), .r_regs(r_regs),
		.r_data({r_data2, r_data1}),
		.cr_en(cr_en), .cr_idx(cr_idx), .cr_data(cr_data),
		.a_q_warp(a_q_warp), .a_q_warp_rep(a_q_warp_rep), .q_warp(q_warp), .q_info(q_info), .q_ext(q_ext), .q_exec(q_exec_opd), .q_killed(q_killed_opd),
		.rq_pop(rq_pop), .rq_data(rq_pop_data),
		.x_valid(x_valid), .x_warp(x_warp), .x_grp(x_grp), .x_last(x_last), .x_sbe(x_sbe),
		.x_pc(x_pc), .x_uop(x_uop), .x_uop_pt(x_uop_pt_ded), .x_uop_rep(x_uop_rep), .x_a(x_a), .x_b(x_b), .x_c(x_c), .x_mask(x_mask),
		.x_info(x_info),
		.unit_ready(unit_ready),
		.fwd_alu_ex3_valid(alu_fwd_ex3_valid), .fwd_alu_ex3_warp(alu_fwd_ex3_warp), .fwd_alu_ex3_grp(alu_fwd_ex3_grp),
		.fwd_alu_ex3_rd(alu_fwd_ex3_rd),
		.fwd_alu_ex4_valid(alu_fwd_ex4_valid), .fwd_alu_ex4_warp(alu_fwd_ex4_warp), .fwd_alu_ex4_grp(alu_fwd_ex4_grp),
		.fwd_alu_ex4_rd(alu_fwd_ex4_rd), .fwd_alu_ex4_data(alu_fwd_ex4_data), .fwd_alu_ex4_lanes(alu_fwd_ex4_lanes),
		.fwd_alu_ex5_valid(alu_fwd_ex5_valid), .fwd_alu_ex5_warp(alu_fwd_ex5_warp), .fwd_alu_ex5_grp(alu_fwd_ex5_grp),
		.fwd_alu_ex5_rd(alu_fwd_ex5_rd), .fwd_alu_ex5_data(alu_fwd_ex5_data), .fwd_alu_ex5_lanes(alu_fwd_ex5_lanes),
		.fwd_fpu_ex4_valid(fpu_fwd_ex4_valid), .fwd_fpu_ex4_warp(fpu_fwd_ex4_warp), .fwd_fpu_ex4_grp(fpu_fwd_ex4_grp),
		.fwd_fpu_ex4_rd(fpu_fwd_ex4_rd), .fwd_fpu_ex4_data(fpu_fwd_ex4_data), .fwd_fpu_ex4_lanes(fpu_fwd_ex4_lanes),
		.fwd_fpu_ex5_valid(fpu_fwd_ex5_valid), .fwd_fpu_ex5_warp(fpu_fwd_ex5_warp), .fwd_fpu_ex5_grp(fpu_fwd_ex5_grp),
		.fwd_fpu_ex5_rd(fpu_fwd_ex5_rd), .fwd_fpu_ex5_data(fpu_fwd_ex5_data), .fwd_fpu_ex5_lanes(fpu_fwd_ex5_lanes),
		.fwd_wb_valid(fwd_wb_valid), .fwd_wb_warp(fwd_wb_warp), .fwd_wb_grp(fwd_wb_grp),
		.fwd_wb_rd(fwd_wb_rd), .fwd_wb_data(fwd_wb_data), .fwd_wb_lanes(fwd_wb_lanes),
		.vl_sys_we(vl_sys_hit), .vl_sys_sel(vl_reg[0]), .vl_sys_warp(vl_slot_opd_b), .vl_sys_lane(vl_lane_opd_b), .vl_sys_data(vl_data),
		.x_end_out(x_end)
	);

	localparam N_OGRP = 14;
	wire [N_OGRP*DW-1:0] x_a_grp, x_b_grp, x_c_grp;
	wire [N_OGRP*NPHYS*2-1:0] x_mask_grp;
	wire [N_OGRP*UOP_W-1:0] x_uop_grp;
	wire [N_OGRP-1:0] x_valid_grp;
	wire [N_OGRP*WARP_W-1:0] x_warp_grp;
	wire [N_OGRP*GRP_W-1:0] x_grp_grp;
	wire [N_OGRP-1:0] x_last_grp;
	wire [N_OGRP*(SBE_W+1)-1:0] x_sbe_grp;
	wire [DW-1:0] x_b_b01, x_b_b23, x_b_b46, x_b_b79, x_b_b1011, x_b_b1213;
	wire [DW-1:0] x_c_b01, x_c_b23, x_c_b46, x_c_b79, x_c_b1011, x_c_b1213;
`ifdef SYNTH_KINTEX7
	genvar gxab;
	generate
		for (gxab = 0; gxab < DW; gxab = gxab + 1) begin : g_xa_buf
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_xb_01   (.I0(x_b[gxab]), .O(x_b_b01[gxab]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_xb_23   (.I0(x_b[gxab]), .O(x_b_b23[gxab]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_xb_46   (.I0(x_b[gxab]), .O(x_b_b46[gxab]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_xb_79   (.I0(x_b[gxab]), .O(x_b_b79[gxab]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_xb_1011 (.I0(x_b[gxab]), .O(x_b_b1011[gxab]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_xb_1213 (.I0(x_b[gxab]), .O(x_b_b1213[gxab]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_xc_01   (.I0(x_c[gxab]), .O(x_c_b01[gxab]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_xc_23   (.I0(x_c[gxab]), .O(x_c_b23[gxab]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_xc_46   (.I0(x_c[gxab]), .O(x_c_b46[gxab]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_xc_79   (.I0(x_c[gxab]), .O(x_c_b79[gxab]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_xc_1011 (.I0(x_c[gxab]), .O(x_c_b1011[gxab]));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_xc_1213 (.I0(x_c[gxab]), .O(x_c_b1213[gxab]));
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	genvar gxab;
	generate
		for (gxab = 0; gxab < DW; gxab = gxab + 1) begin : g_xa_buf
			assign x_b_b01[gxab] = x_b[gxab];
			assign x_b_b23[gxab] = x_b[gxab];
			assign x_b_b46[gxab] = x_b[gxab];
			assign x_b_b79[gxab] = x_b[gxab];
			assign x_b_b1011[gxab] = x_b[gxab];
			assign x_b_b1213[gxab] = x_b[gxab];
			assign x_c_b01[gxab] = x_c[gxab];
			assign x_c_b23[gxab] = x_c[gxab];
			assign x_c_b46[gxab] = x_c[gxab];
			assign x_c_b79[gxab] = x_c[gxab];
			assign x_c_b1011[gxab] = x_c[gxab];
			assign x_c_b1213[gxab] = x_c[gxab];
		end
	endgenerate
`else
	assign x_b_b01   = x_b; assign x_b_b23   = x_b; assign x_b_b46   = x_b;
	assign x_b_b79   = x_b; assign x_b_b1011 = x_b; assign x_b_b1213 = x_b;
	assign x_c_b01   = x_c; assign x_c_b23   = x_c; assign x_c_b46   = x_c;
	assign x_c_b79   = x_c; assign x_c_b1011 = x_c; assign x_c_b1213 = x_c;
`endif
	genvar g_grp, g_opb;
	generate
		for (g_grp = 0; g_grp < N_OGRP; g_grp = g_grp + 1) begin : g_ogrp
			wire [DW-1:0] xa_g, xb_g, xc_g;
			wire [UOP_W-1:0] xuop_g;
			wire [NPHYS*2-1:0] xmsk_g;
			wire [WARP_W-1:0] xw_g;
			wire [GRP_W-1:0] xgp_g;
			wire [SBE_W:0] xsbe_g;
			wire xv_g, xl_g;
			wire [UOP_W-1:0] xuop_src =
				(g_grp == 1 || g_grp == 2 || g_grp == 4) ? x_uop_rep[0 +: UOP_W] :
				(g_grp == 3 || (g_grp >= 6 && g_grp <= 12)) ? x_uop_rep[UOP_W +: UOP_W] :
				x_uop;
			assign xb_g = (g_grp <= 1) ? x_b_b01 : (g_grp <= 3) ? x_b_b23 : (g_grp <= 6) ? x_b_b46 :
				(g_grp <= 9) ? x_b_b79 : (g_grp <= 11) ? x_b_b1011 : x_b_b1213;
			assign xc_g = (g_grp <= 1) ? x_c_b01 : (g_grp <= 3) ? x_c_b23 : (g_grp <= 6) ? x_c_b46 :
				(g_grp <= 9) ? x_c_b79 : (g_grp <= 11) ? x_c_b1011 : x_c_b1213;
`ifdef SYNTH_KINTEX7
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ogv (.I0(x_valid), .O(xv_g));
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ogl (.I0(x_last),  .O(xl_g));
			for (g_opb = 0; g_opb < DW; g_opb = g_opb + 1) begin : g_oxa
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_oxa (.I0(x_a[g_opb]), .O(xa_g[g_opb]));
			end
			for (g_opb = 0; g_opb < NPHYS*2; g_opb = g_opb + 1) begin : g_omsk
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_omsk (.I0(x_mask[g_opb]), .O(xmsk_g[g_opb]));
			end
			for (g_opb = 0; g_opb < UOP_W; g_opb = g_opb + 1) begin : g_ouop
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ouop (.I0(xuop_src[g_opb]), .O(xuop_g[g_opb]));
			end
			for (g_opb = 0; g_opb < WARP_W; g_opb = g_opb + 1) begin : g_ow
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ow (.I0(x_warp[g_opb]), .O(xw_g[g_opb]));
			end
			for (g_opb = 0; g_opb < GRP_W; g_opb = g_opb + 1) begin : g_ogp
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_ogp (.I0(x_grp[g_opb]), .O(xgp_g[g_opb]));
			end
			for (g_opb = 0; g_opb <= SBE_W; g_opb = g_opb + 1) begin : g_osbe
				(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_osbe (.I0(x_sbe[g_opb]), .O(xsbe_g[g_opb]));
			end
`elsif SYNTH_KINTEX_ULTRASCALE
			assign xv_g = x_valid;
			assign xl_g = x_last;
			for (g_opb = 0; g_opb < DW; g_opb = g_opb + 1) begin : g_oxa
				assign xa_g[g_opb] = x_a[g_opb];
			end
			for (g_opb = 0; g_opb < NPHYS*2; g_opb = g_opb + 1) begin : g_omsk
				assign xmsk_g[g_opb] = x_mask[g_opb];
			end
			for (g_opb = 0; g_opb < UOP_W; g_opb = g_opb + 1) begin : g_ouop
				assign xuop_g[g_opb] = xuop_src[g_opb];
			end
			for (g_opb = 0; g_opb < WARP_W; g_opb = g_opb + 1) begin : g_ow
				assign xw_g[g_opb] = x_warp[g_opb];
			end
			for (g_opb = 0; g_opb < GRP_W; g_opb = g_opb + 1) begin : g_ogp
				assign xgp_g[g_opb] = x_grp[g_opb];
			end
			for (g_opb = 0; g_opb <= SBE_W; g_opb = g_opb + 1) begin : g_osbe
				assign xsbe_g[g_opb] = x_sbe[g_opb];
			end
`else
			assign xa_g   = x_a;
			assign xmsk_g = x_mask;
			assign xuop_g = xuop_src;
			assign xv_g   = x_valid;
			assign xl_g   = x_last;
			assign xw_g   = x_warp;
			assign xgp_g  = x_grp;
			assign xsbe_g = x_sbe;
`endif
			assign x_a_grp[g_grp*DW +: DW] = xa_g;
			assign x_b_grp[g_grp*DW +: DW] = xb_g;
			assign x_c_grp[g_grp*DW +: DW] = xc_g;
			assign x_mask_grp[g_grp*NPHYS*2 +: NPHYS*2] = xmsk_g;
			assign x_uop_grp[g_grp*UOP_W +: UOP_W] = xuop_g;
			assign x_valid_grp[g_grp] = xv_g;
			assign x_last_grp[g_grp]  = xl_g;
			assign x_warp_grp[g_grp*WARP_W +: WARP_W] = xw_g;
			assign x_grp_grp[g_grp*GRP_W +: GRP_W] = xgp_g;
			assign x_sbe_grp[g_grp*(SBE_W+1) +: (SBE_W+1)] = xsbe_g;
		end
	endgenerate

	wire [DW-1:0] x_a_alu = x_a_grp[0*DW +: DW], x_b_alu = x_b_grp[0*DW +: DW], x_c_alu = x_c_grp[0*DW +: DW];
	wire [NPHYS*2-1:0] x_mask_alu = x_mask_grp[0*NPHYS*2 +: NPHYS*2];
	wire [UOP_W-1:0] x_uop_alu = x_uop_grp[0*UOP_W +: UOP_W];
	wire x_valid_alu = x_valid_grp[0], x_last_alu = x_last_grp[0];
	wire [WARP_W-1:0] x_warp_alu = x_warp_grp[0*WARP_W +: WARP_W];
	wire [GRP_W-1:0] x_grp_alu = x_grp_grp[0*GRP_W +: GRP_W];
	wire [SBE_W:0] x_sbe_alu = x_sbe_grp[0*(SBE_W+1) +: SBE_W+1];

	wire [DW-1:0] x_a_fpu = x_a_grp[1*DW +: DW], x_b_fpu = x_b_grp[1*DW +: DW], x_c_fpu = x_c_grp[1*DW +: DW];
	wire [NPHYS*2-1:0] x_mask_fpu = x_mask_grp[1*NPHYS*2 +: NPHYS*2];
	wire [UOP_W-1:0] x_uop_fpu = x_uop_grp[1*UOP_W +: UOP_W];
	wire x_valid_fpu = x_valid_grp[1], x_last_fpu = x_last_grp[1];
	wire [WARP_W-1:0] x_warp_fpu = x_warp_grp[1*WARP_W +: WARP_W];
	wire [GRP_W-1:0] x_grp_fpu = x_grp_grp[1*GRP_W +: GRP_W];
	wire [SBE_W:0] x_sbe_fpu = x_sbe_grp[1*(SBE_W+1) +: SBE_W+1];

	wire [DW-1:0] x_a_pk  = x_a_grp[2*DW +: DW], x_b_pk  = x_b_grp[2*DW +: DW], x_c_pk  = x_c_grp[2*DW +: DW];
	wire [NPHYS*2-1:0] x_mask_pk  = x_mask_grp[2*NPHYS*2 +: NPHYS*2];
	wire [UOP_W-1:0] x_uop_pk  = x_uop_grp[2*UOP_W +: UOP_W];
	wire x_valid_pk = x_valid_grp[2], x_last_pk = x_last_grp[2];
	wire [WARP_W-1:0] x_warp_pk = x_warp_grp[2*WARP_W +: WARP_W];
	wire [GRP_W-1:0] x_grp_pk = x_grp_grp[2*GRP_W +: GRP_W];
	wire [SBE_W:0] x_sbe_pk = x_sbe_grp[2*(SBE_W+1) +: SBE_W+1];

	wire [DW-1:0] x_a_lane= x_a_grp[3*DW +: DW], x_b_lane= x_b_grp[3*DW +: DW], x_c_lane= x_c_grp[3*DW +: DW];
	wire [NPHYS*2-1:0] x_mask_lane= x_mask_grp[3*NPHYS*2 +: NPHYS*2];
	wire [UOP_W-1:0] x_uop_lane= x_uop_grp[3*UOP_W +: UOP_W];
	wire x_valid_lane = x_valid_grp[3], x_last_lane = x_last_grp[3];
	wire [WARP_W-1:0] x_warp_lane = x_warp_grp[3*WARP_W +: WARP_W];
	wire [GRP_W-1:0] x_grp_lane = x_grp_grp[3*GRP_W +: GRP_W];
	wire [SBE_W:0] x_sbe_lane = x_sbe_grp[3*(SBE_W+1) +: SBE_W+1];

	wire [DW-1:0] x_a_lda = x_a_grp[4*DW +: DW], x_b_lda = x_b_grp[4*DW +: DW], x_c_lda = x_c_grp[4*DW +: DW];
	wire [NPHYS*2-1:0] x_mask_lda = x_mask_grp[4*NPHYS*2 +: NPHYS*2];
	wire [UOP_W-1:0] x_uop_lda = x_uop_grp[4*UOP_W +: UOP_W];
	wire x_valid_lda = x_valid_grp[4], x_last_lda = x_last_grp[4];
	wire [WARP_W-1:0] x_warp_lda = x_warp_grp[4*WARP_W +: WARP_W];
	wire [GRP_W-1:0] x_grp_lda = x_grp_grp[4*GRP_W +: GRP_W];
	wire [SBE_W:0] x_sbe_lda = x_sbe_grp[4*(SBE_W+1) +: SBE_W+1];

	wire [DW-1:0] x_a_exec= x_a_grp[5*DW +: DW], x_b_exec= x_b_grp[5*DW +: DW], x_c_exec= x_c_grp[5*DW +: DW];
	wire [NPHYS*2-1:0] x_mask_exec= x_mask_grp[5*NPHYS*2 +: NPHYS*2];
	wire [UOP_W-1:0] x_uop_exec= x_uop_grp[5*UOP_W +: UOP_W];
	wire x_valid_exec = x_valid_grp[5], x_last_exec = x_last_grp[5];
	wire [WARP_W-1:0] x_warp_exec = x_warp_grp[5*WARP_W +: WARP_W];
	wire [GRP_W-1:0] x_grp_exec = x_grp_grp[5*GRP_W +: GRP_W];
	wire [SBE_W:0] x_sbe_exec = x_sbe_grp[5*(SBE_W+1) +: SBE_W+1];

	wire [DW-1:0] x_a_lsu = x_a_grp[6*DW +: DW], x_b_lsu = x_b_grp[6*DW +: DW], x_c_lsu = x_c_grp[6*DW +: DW];
	wire [NPHYS*2-1:0] x_mask_lsu = x_mask_grp[6*NPHYS*2 +: NPHYS*2];
	wire [UOP_W-1:0] x_uop_lsu = x_uop_grp[6*UOP_W +: UOP_W];
	wire x_valid_lsu = x_valid_grp[6], x_last_lsu = x_last_grp[6];
	wire [WARP_W-1:0] x_warp_lsu = x_warp_grp[6*WARP_W +: WARP_W];
	wire [GRP_W-1:0] x_grp_lsu = x_grp_grp[6*GRP_W +: GRP_W];
	wire [SBE_W:0] x_sbe_lsu = x_sbe_grp[6*(SBE_W+1) +: SBE_W+1];

	wire [DW-1:0] x_a_lds = x_a_grp[7*DW +: DW], x_b_lds = x_b_grp[7*DW +: DW], x_c_lds = x_c_grp[7*DW +: DW];
	wire [NPHYS*2-1:0] x_mask_lds = x_mask_grp[7*NPHYS*2 +: NPHYS*2];
	wire [UOP_W-1:0] x_uop_lds = x_uop_grp[7*UOP_W +: UOP_W];
	wire x_valid_lds = x_valid_grp[7], x_last_lds = x_last_grp[7];
	wire [WARP_W-1:0] x_warp_lds = x_warp_grp[7*WARP_W +: WARP_W];
	wire [GRP_W-1:0] x_grp_lds = x_grp_grp[7*GRP_W +: GRP_W];
	wire [SBE_W:0] x_sbe_lds = x_sbe_grp[7*(SBE_W+1) +: SBE_W+1];

	wire [DW-1:0] x_a_cb  = x_a_grp[8*DW +: DW], x_b_cb  = x_b_grp[8*DW +: DW], x_c_cb  = x_c_grp[8*DW +: DW];
	wire [NPHYS*2-1:0] x_mask_cb  = x_mask_grp[8*NPHYS*2 +: NPHYS*2];
	wire [UOP_W-1:0] x_uop_cb  = x_uop_grp[8*UOP_W +: UOP_W];
	wire x_valid_cb = x_valid_grp[8], x_last_cb = x_last_grp[8];
	wire [WARP_W-1:0] x_warp_cb = x_warp_grp[8*WARP_W +: WARP_W];
	wire [GRP_W-1:0] x_grp_cb = x_grp_grp[8*GRP_W +: GRP_W];
	wire [SBE_W:0] x_sbe_cb = x_sbe_grp[8*(SBE_W+1) +: SBE_W+1];

	wire [DW-1:0] x_a_tex = x_a_grp[9*DW +: DW], x_b_tex = x_b_grp[9*DW +: DW], x_c_tex = x_c_grp[9*DW +: DW];
	wire [NPHYS*2-1:0] x_mask_tex = x_mask_grp[9*NPHYS*2 +: NPHYS*2];
	wire [UOP_W-1:0] x_uop_tex = x_uop_grp[9*UOP_W +: UOP_W];
	wire x_valid_tex = x_valid_grp[9], x_last_tex = x_last_grp[9];
	wire [WARP_W-1:0] x_warp_tex = x_warp_grp[9*WARP_W +: WARP_W];
	wire [GRP_W-1:0] x_grp_tex = x_grp_grp[9*GRP_W +: GRP_W];
	wire [SBE_W:0] x_sbe_tex = x_sbe_grp[9*(SBE_W+1) +: SBE_W+1];

	wire [DW-1:0] x_a_div = x_a_grp[10*DW +: DW], x_b_div = x_b_grp[10*DW +: DW], x_c_div = x_c_grp[10*DW +: DW];
	wire [NPHYS*2-1:0] x_mask_div = x_mask_grp[10*NPHYS*2 +: NPHYS*2];
	wire [UOP_W-1:0] x_uop_div = x_uop_grp[10*UOP_W +: UOP_W];
	wire x_valid_div = x_valid_grp[10], x_last_div = x_last_grp[10];
	wire [WARP_W-1:0] x_warp_div = x_warp_grp[10*WARP_W +: WARP_W];
	wire [GRP_W-1:0] x_grp_div = x_grp_grp[10*GRP_W +: GRP_W];
	wire [SBE_W:0] x_sbe_div = x_sbe_grp[10*(SBE_W+1) +: SBE_W+1];

	wire [DW-1:0] x_a_xu  = x_a_grp[11*DW +: DW], x_b_xu  = x_b_grp[11*DW +: DW], x_c_xu  = x_c_grp[11*DW +: DW];
	wire [NPHYS*2-1:0] x_mask_xu  = x_mask_grp[11*NPHYS*2 +: NPHYS*2];
	wire [UOP_W-1:0] x_uop_xu  = x_uop_grp[11*UOP_W +: UOP_W];
	wire x_valid_xu = x_valid_grp[11], x_last_xu = x_last_grp[11];
	wire [WARP_W-1:0] x_warp_xu = x_warp_grp[11*WARP_W +: WARP_W];
	wire [GRP_W-1:0] x_grp_xu = x_grp_grp[11*GRP_W +: GRP_W];
	wire [SBE_W:0] x_sbe_xu = x_sbe_grp[11*(SBE_W+1) +: SBE_W+1];

	wire [DW-1:0] x_a_exp = x_a_grp[12*DW +: DW], x_b_exp = x_b_grp[12*DW +: DW], x_c_exp = x_c_grp[12*DW +: DW];
	wire [NPHYS*2-1:0] x_mask_exp = x_mask_grp[12*NPHYS*2 +: NPHYS*2];
	wire [UOP_W-1:0] x_uop_exp = x_uop_grp[12*UOP_W +: UOP_W];
	wire x_valid_exp = x_valid_grp[12], x_last_exp = x_last_grp[12];
	wire [WARP_W-1:0] x_warp_exp = x_warp_grp[12*WARP_W +: WARP_W];
	wire [GRP_W-1:0] x_grp_exp = x_grp_grp[12*GRP_W +: GRP_W];
	wire [SBE_W:0] x_sbe_exp = x_sbe_grp[12*(SBE_W+1) +: SBE_W+1];

	wire [DW-1:0] x_a_pt  = x_a_grp[13*DW +: DW], x_b_pt  = x_b_grp[13*DW +: DW];
	wire [NPHYS*2-1:0] x_mask_pt  = x_mask_grp[13*NPHYS*2 +: NPHYS*2];
	wire [UOP_W-1:0] x_uop_pt  = x_uop_grp[13*UOP_W +: UOP_W];
	wire x_valid_pt = x_valid_grp[13];
	wire [WARP_W-1:0] x_warp_pt = x_warp_grp[13*WARP_W +: WARP_W];
	wire [GRP_W-1:0] x_grp_pt = x_grp_grp[13*GRP_W +: GRP_W];

	atg_su_alu #(.NPHYS(NPHYS), .NWARPS(NWARPS), .WARP_W(WARP_W), .GRP_W(GRP_W), .SBE_W(SBE_W), .UOP_W(UOP_W), .SHORT_LAT(SHORT_LAT)) alu (
		.clk(clk), .rst_n(rst_n), .en(1'b1),
		.x_valid(x_valid_alu), .x_warp(x_warp_alu), .x_grp(x_grp_alu), .x_last(x_last_alu), .x_sbe(x_sbe_alu),
		.x_pc(x_pc), .x_uop(x_uop_alu), .x_a(x_a_alu), .x_b(x_b_alu), .x_c(x_c_alu), .x_mask(x_mask_alu),
		.x_info(x_info), .x_ready(alu_ready),
		.s_valid(alu_s_valid), .s_valid_rep(alu_s_valid_rep), .s_warp(alu_s_warp), .s_grp(alu_s_grp), .s_rd(alu_s_rd),
		.s_data(alu_s_data), .s_lanes(alu_s_lanes),
		.fwd_ex3_valid(alu_fwd_ex3_valid), .fwd_ex3_warp(alu_fwd_ex3_warp), .fwd_ex3_grp(alu_fwd_ex3_grp),
		.fwd_ex3_rd(alu_fwd_ex3_rd),
		.fwd_ex4_valid(alu_fwd_ex4_valid), .fwd_ex4_warp(alu_fwd_ex4_warp), .fwd_ex4_grp(alu_fwd_ex4_grp),
		.fwd_ex4_rd(alu_fwd_ex4_rd), .fwd_ex4_data(alu_fwd_ex4_data), .fwd_ex4_lanes(alu_fwd_ex4_lanes),
		.fwd_ex5_valid(alu_fwd_ex5_valid), .fwd_ex5_warp(alu_fwd_ex5_warp), .fwd_ex5_grp(alu_fwd_ex5_grp),
		.fwd_ex5_rd(alu_fwd_ex5_rd), .fwd_ex5_data(alu_fwd_ex5_data), .fwd_ex5_lanes(alu_fwd_ex5_lanes)
	);

	atg_su_fpu #(.NPHYS(NPHYS), .NWARPS(NWARPS), .WARP_W(WARP_W), .GRP_W(GRP_W), .SBE_W(SBE_W), .UOP_W(UOP_W), .SHORT_LAT(SHORT_LAT),
		.PACKED(PACKED), .PK_SHARED(PK_SHARED)) fpu (
		.clk(clk), .rst_n(rst_n), .en(1'b1),
		.x_valid(x_valid_fpu), .x_warp(x_warp_fpu), .x_grp(x_grp_fpu), .x_last(x_last_fpu), .x_sbe(x_sbe_fpu),
		.x_pc(x_pc), .x_uop(x_uop_fpu), .x_a(x_a_fpu), .x_b(x_b_fpu), .x_c(x_c_fpu), .x_mask(x_mask_fpu),
		.x_info(x_info), .x_ready(fpu_ready),
		.s_valid(fpu_s_valid), .s_valid_rep(fpu_s_valid_rep), .s_warp(fpu_s_warp), .s_grp(fpu_s_grp), .s_rd(fpu_s_rd),
		.s_data(fpu_s_data), .s_lanes(fpu_s_lanes),
		.fwd_ex4_valid(fpu_fwd_ex4_valid), .fwd_ex4_warp(fpu_fwd_ex4_warp), .fwd_ex4_grp(fpu_fwd_ex4_grp),
		.fwd_ex4_rd(fpu_fwd_ex4_rd), .fwd_ex4_data(fpu_fwd_ex4_data), .fwd_ex4_lanes(fpu_fwd_ex4_lanes),
		.fwd_ex5_valid(fpu_fwd_ex5_valid), .fwd_ex5_warp(fpu_fwd_ex5_warp), .fwd_ex5_grp(fpu_fwd_ex5_grp),
		.fwd_ex5_rd(fpu_fwd_ex5_rd), .fwd_ex5_data(fpu_fwd_ex5_data), .fwd_ex5_lanes(fpu_fwd_ex5_lanes)
	);

	atg_su_pk #(.NPHYS(NPHYS), .NWARPS(NWARPS), .WARP_W(WARP_W), .GRP_W(GRP_W), .SBE_W(SBE_W), .UOP_W(UOP_W), .SHORT_LAT(SHORT_LAT), .PACKED(PACKED),
		.PK_SHARED(PK_SHARED)) pk (
		.clk(clk), .rst_n(rst_n),
		.x_valid(x_valid_pk), .x_warp(x_warp_pk), .x_grp(x_grp_pk), .x_last(x_last_pk), .x_sbe(x_sbe_pk),
		.x_pc(x_pc), .x_uop(x_uop_pk), .x_a(x_a_pk), .x_b(x_b_pk), .x_c(x_c_pk), .x_mask(x_mask_pk),
		.x_info(x_info), .x_ready(pk_ready),
		.s_valid(pk_s_valid), .s_valid_rep(pk_s_valid_rep), .s_warp(pk_s_warp), .s_grp(pk_s_grp), .s_rd(pk_s_rd),
		.s_data(pk_s_data), .s_lanes(pk_s_lanes)
	);

	atg_su_lane #(.NPHYS(NPHYS), .NWARPS(NWARPS), .WARP_W(WARP_W), .GRP_W(GRP_W), .SBE_W(SBE_W), .UOP_W(UOP_W), .SHORT_LAT(SHORT_LAT), .SUBGROUP(SUBGROUP)) lane (
		.clk(clk), .rst_n(rst_n),
		.x_valid(x_valid_lane), .x_warp(x_warp_lane), .x_grp(x_grp_lane), .x_last(x_last_lane), .x_sbe(x_sbe_lane),
		.x_pc(x_pc), .x_uop(x_uop_lane), .x_a(x_a_lane), .x_b(x_b_lane), .x_c(x_c_lane), .x_mask(x_mask_lane),
		.x_info(x_info), .x_ready(lane_ready), .sg_emit_done(lane_sg_emit_done),
		.s_valid(lane_s_valid), .s_valid_rep(lane_s_valid_rep), .s_warp(lane_s_warp), .s_grp(lane_s_grp), .s_rd(lane_s_rd),
		.s_data(lane_s_data), .s_lanes(lane_s_lanes)
	);

	atg_su_lda #(.NPHYS(NPHYS), .NWARPS(NWARPS), .WARP_W(WARP_W), .GRP_W(GRP_W), .SBE_W(SBE_W), .UOP_W(UOP_W), .SHORT_LAT(SHORT_LAT), .VARY_WORDS(VARY_WORDS)) lda (
		.scrub(scrub_lda), .scrub_busy(scb_lda),
		.clk(clk), .rst_n(rst_n),
		.x_valid(x_valid_lda), .x_warp(x_warp_lda), .x_grp(x_grp_lda), .x_last(x_last_lda), .x_sbe(x_sbe_lda),
		.x_pc(x_pc), .x_uop(x_uop_lda), .x_a(x_a_lda), .x_b(x_b_lda), .x_c(x_c_lda), .x_mask(x_mask_lda),
		.x_info(x_info), .x_ready(lda_ready),
		.s_valid(lda_s_valid), .s_valid_rep(lda_s_valid_rep), .s_warp(lda_s_warp), .s_grp(lda_s_grp), .s_rd(lda_s_rd),
		.s_data(lda_s_data), .s_lanes(lda_s_lanes),
		.pw_we(fl_pw_we), .pw_warp(fl_slot_rf), .pw_addr(fl_pw_addr), .pw_data(fl_pw_data)
	);

	atg_su_exec #(.NPHYS(NPHYS), .NWARPS(NWARPS), .WARP_W(WARP_W), .GRP_W(GRP_W), .SBE_W(SBE_W), .UOP_W(UOP_W), .SHORT_LAT(SHORT_LAT)) exec (
		.clk(clk), .rst_n(rst_n),
		.x_valid(x_valid_exec), .x_warp(x_warp_exec), .x_grp(x_grp_exec), .x_last(x_last_exec), .x_sbe(x_sbe_exec),
		.x_pc(x_pc), .x_uop(x_uop_exec), .x_a(x_a_exec), .x_b(x_b_exec), .x_c(x_c_exec), .x_mask(x_mask_exec),
		.x_info(x_info), .x_ready(exec_ready),
		.s_valid(exec_s_valid), .s_valid_rep(exec_s_valid_rep), .s_warp(exec_s_warp), .s_grp(exec_s_grp), .s_rd(exec_s_rd),
		.s_data(exec_s_data), .s_lanes(exec_s_lanes),
		.wc_valid(wc_valid), .wc_warp(wc_warp), .wc_op(wc_op), .wc_pc(wc_pc),
		.q_warp(q_warp), .q_exec(q_exec), .q_killed(q_killed),
		.init_valid(init_valid), .init_warp(init_warp), .init_mask(init_mask)
	);

	wire lsu_fault;
	wire [7:0] lsu_fault_kind;
	wire [63:0] lsu_fault_addr;
	wire lsu_fault_wr;
	wire [WARP_W-1:0] lsu_fault_warp;
	(* ram_style = "registers" *) reg [15:0] lsu_pc_r [0:NWARPS-1];
	always @(posedge clk) begin
		if (x_valid_lsu && lsu_ready)
			lsu_pc_r[x_warp_lsu] <= x_pc;
	end

	atg_su_lsu #(.NPHYS(NPHYS), .NWARPS(NWARPS), .WARP_W(WARP_W), .GRP_W(GRP_W), .SBE_W(SBE_W), .UOP_W(UOP_W), .ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT)) lsu (
		.clk(clk), .rst_n(rst_n),
		.x_valid(x_valid_lsu), .x_warp(x_warp_lsu), .warp_stage(warp_stage_packed), .x_grp(x_grp_lsu), .x_last(x_last_lsu), .x_sbe(x_sbe_lsu),
		.x_pc(x_pc), .x_uop(x_uop_lsu), .x_a(x_a_lsu), .x_b(x_b_lsu), .x_c(x_c_lsu), .x_mask(x_mask_lsu),
		.x_info(x_info), .x_ready(lsu_ready),
		.l_valid(lsu_l_valid), .l_ready(lsu_l_ready), .l_warp(lsu_l_warp),
		.l_grp(lsu_l_grp), .l_rd(lsu_l_rd), .l_data(lsu_l_data), .l_lanes(lsu_l_lanes),
		.l_wr(lsu_l_wr), .l_last(lsu_l_last), .l_sbe(lsu_l_sbe), .l_cls(lsu_l_cls),
		.dc_req_valid(dc_req_valid), .dc_req_ready(dc_req_ready), .dc_req_write(dc_req_write), .dc_req_line(dc_req_line), .dc_req_be(dc_req_be), .dc_req_wdata(dc_req_wdata), .dc_req_tag(dc_req_tag), .dc_rsp_valid(dc_rsp_valid), .dc_rsp_write(dc_rsp_write), .dc_rsp_tag(dc_rsp_tag), .dc_rsp_rdata(dc_rsp_rdata), .dc_rsp_error(dc_rsp_error),
		.at_valid(at_valid), .at_stage(at_stage), .at_ready(at_ready), .at_op(at_op), .at_addr(at_addr),
		.at_a(at_a), .at_b(at_b), .at_rsp_valid(at_rsp_valid), .at_old(at_old),
		.at_error(at_error), .dc_inv(dc_inv),
		.lsu_fault(lsu_fault), .lsu_fault_kind(lsu_fault_kind), .lsu_fault_addr(lsu_fault_addr),
		.lsu_fault_wr(lsu_fault_wr), .lsu_fault_warp(lsu_fault_warp)
	);

	localparam LDS_AW = $clog2(LDS_BYTES / 4);
	wire mesh_lds_rd_en;
	wire [LDS_AW-1:0] mesh_lds_rd_addr;
	wire [31:0] mesh_lds_rd_data;

	atg_su_lds #(.NPHYS(NPHYS), .NWARPS(NWARPS), .WARP_W(WARP_W), .GRP_W(GRP_W), .SBE_W(SBE_W), .UOP_W(UOP_W), .LDS_BYTES(LDS_BYTES)) lds (
		.scrub(scrub_lds), .scrub_busy(scb_lds),
		.clk(clk), .rst_n(rst_n),
		.x_valid(x_valid_lds), .x_warp(x_warp_lds), .x_grp(x_grp_lds), .x_last(x_last_lds), .x_sbe(x_sbe_lds),
		.x_pc(x_pc), .x_uop(x_uop_lds), .x_a(x_a_lds), .x_b(x_b_lds), .x_c(x_c_lds), .x_mask(x_mask_lds),
		.x_info(x_info), .x_ready(lds_ready),
		.l_valid(lds_l_valid), .l_ready(lds_l_ready), .l_warp(lds_l_warp),
		.l_grp(lds_l_grp), .l_rd(lds_l_rd), .l_data(lds_l_data), .l_lanes(lds_l_lanes),
		.l_wr(lds_l_wr), .l_last(lds_l_last), .l_sbe(lds_l_sbe), .l_cls(lds_l_cls),
		.mesh_rd_en(mesh_lds_rd_en), .mesh_rd_addr(mesh_lds_rd_addr), .mesh_rd_data(mesh_lds_rd_data)
	);

	atg_su_cbank #(.NPHYS(NPHYS), .NWARPS(NWARPS), .WARP_W(WARP_W), .GRP_W(GRP_W), .SBE_W(SBE_W), .UOP_W(UOP_W), .ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT)) cbank (
		.scrub(scrub_cbank), .scrub_busy(scb_cbank),
		.clk(clk), .rst_n(rst_n),
		.x_valid(x_valid_cb), .x_warp(x_warp_cb), .warp_stage(warp_stage_packed), .x_grp(x_grp_cb), .x_last(x_last_cb), .x_sbe(x_sbe_cb),
		.x_pc(x_pc), .x_uop(x_uop_cb), .x_a(x_a_cb), .x_b(x_b_cb), .x_c(x_c_cb), .x_mask(x_mask_cb),
		.x_info(x_info), .x_ready(cbank_ready),
		.l_valid(cbank_l_valid), .l_ready(cbank_l_ready), .l_warp(cbank_l_warp),
		.l_grp(cbank_l_grp), .l_rd(cbank_l_rd), .l_data(cbank_l_data), .l_lanes(cbank_l_lanes),
		.l_wr(cbank_l_wr), .l_last(cbank_l_last), .l_sbe(cbank_l_sbe), .l_cls(cbank_l_cls),
		.cr_en(cr_en), .cr_idx(cr_idx), .cr_data(cr_data),
		.st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata), .lc_kick(lc_kick),
		.inv(inv[2]), .busy(cbank_busy),
		.req_valid(cb_m_req_valid), .req_ready(cb_m_req_ready), .req_write(cb_m_req_write), .req_line(cb_m_req_line), .req_be(cb_m_req_be), .req_wdata(cb_m_req_wdata), .req_tag(cb_m_req_tag), .rsp_valid(cb_m_rsp_valid), .rsp_write(cb_m_rsp_write), .rsp_tag(cb_m_rsp_tag), .rsp_rdata(cb_m_rsp_rdata), .rsp_error(cb_m_rsp_error)
	);

	generate
		if (HAS_TU != 0) begin : g_tex
			atg_su_tex #(.NPHYS(NPHYS), .NWARPS(NWARPS), .WARP_W(WARP_W), .GRP_W(GRP_W), .SBE_W(SBE_W), .UOP_W(UOP_W)) tex (
				.clk(clk), .rst_n(rst_n),
				.x_valid(x_valid_tex), .x_warp(x_warp_tex), .x_grp(x_grp_tex), .x_last(x_last_tex), .x_sbe(x_sbe_tex),
				.x_pc(x_pc), .x_uop(x_uop_tex), .x_a(x_a_tex), .x_b(x_b_tex), .x_c(x_c_tex), .x_mask(x_mask_tex),
				.x_info(x_info), .x_ready(tex_ready),
				.l_valid(tex_l_valid), .l_ready(tex_l_ready), .l_warp(tex_l_warp),
				.l_grp(tex_l_grp), .l_rd(tex_l_rd), .l_data(tex_l_data), .l_lanes(tex_l_lanes),
				.l_wr(tex_l_wr), .l_last(tex_l_last), .l_sbe(tex_l_sbe), .l_cls(tex_l_cls),
				.tx_valid(tx_valid), .tx_ready(tx_ready), .tx_op(tx_op), .tx_slot(tx_slot),
				.tx_samp_slot(tx_samp_slot),
				.tx_vs(tx_vs),
				.tx_cs(tx_cs),
				.tx_mask(tx_mask), .tx_coord(tx_coord), .tx_off(tx_off), .tx_tag(tx_tag),
				.tx_last(tx_last),
				.tr_valid(tr_valid), .tr_ready(tr_ready), .tr_tag(tr_tag), .tr_data(tr_data),
				.tr_last(tr_last)
			);
		end else begin : g_no_tex
			assign tex_ready = 1'b0;
			assign tex_l_valid = 1'b0;
			assign tex_l_warp = {WARP_W{1'b0}};
			assign tex_l_grp = {GRP_W{1'b0}};
			assign tex_l_rd = 7'd0;
			assign tex_l_data = {DW{1'b0}};
			assign tex_l_lanes = {NPHYS{1'b0}};
			assign tex_l_wr = 1'b0;
			assign tex_l_last = 1'b0;
			assign tex_l_sbe = {(SBE_W+1){1'b0}};
			assign tex_l_cls = 3'd0;
			assign tx_valid = 1'b0;
			assign tx_op = 8'd0;
			assign tx_slot = 16'd0;
			assign tx_samp_slot = 16'd0;
			assign tx_vs = 1'b0;
			assign tx_cs = 1'b0;
			assign tx_mask = 4'd0;
			assign tx_coord = 640'd0;
			assign tx_off = 12'd0;
			assign tx_tag = 16'd0;
			assign tx_last = 1'b0;
			assign tr_ready = 1'b1;
			wire unused_tex = &{1'b0, x_valid_tex, x_warp_tex, x_grp_tex, x_last_tex, x_sbe_tex,
				x_uop_tex, x_a_tex, x_b_tex, x_c_tex, x_mask_tex, tex_l_ready, tx_ready,
				tr_valid, tr_tag, tr_data, tr_last};
		end
	endgenerate

	generate
		if (HAS_SFU) begin : g_xu
			atg_su_xu #(.NPHYS(NPHYS), .NWARPS(NWARPS), .WARP_W(WARP_W), .GRP_W(GRP_W), .SBE_W(SBE_W), .UOP_W(UOP_W)) xu (
				.clk(clk), .rst_n(rst_n),
				.x_valid(x_valid_xu), .x_warp(x_warp_xu), .x_grp(x_grp_xu), .x_last(x_last_xu), .x_sbe(x_sbe_xu),
				.x_pc(x_pc), .x_uop(x_uop_xu), .x_a(x_a_xu), .x_b(x_b_xu), .x_c(x_c_xu), .x_mask(x_mask_xu),
				.x_info(x_info), .x_ready(xu_ready),
				.l_valid(xu_l_valid), .l_ready(xu_l_ready), .l_warp(xu_l_warp),
				.l_grp(xu_l_grp), .l_rd(xu_l_rd), .l_data(xu_l_data), .l_lanes(xu_l_lanes),
				.l_wr(xu_l_wr), .l_last(xu_l_last), .l_sbe(xu_l_sbe), .l_cls(xu_l_cls)
			);
		end else begin : g_no_xu
			assign xu_ready = 1'b0;
			assign xu_l_valid = 1'b0;
			assign xu_l_warp = {WARP_W{1'b0}};
			assign xu_l_grp = {GRP_W{1'b0}};
			assign xu_l_rd = 7'd0;
			assign xu_l_data = {DW{1'b0}};
			assign xu_l_lanes = {NPHYS{1'b0}};
			assign xu_l_wr = 1'b0;
			assign xu_l_last = 1'b0;
			assign xu_l_sbe = {(SBE_W+1){1'b0}};
			assign xu_l_cls = 3'd0;
			wire unused_xu_ready = xu_l_ready;
		end
	endgenerate

	atg_su_div #(.NPHYS(NPHYS), .NWARPS(NWARPS), .WARP_W(WARP_W), .GRP_W(GRP_W), .SBE_W(SBE_W), .UOP_W(UOP_W)) div (
		.clk(clk), .rst_n(rst_n),
		.x_valid(x_valid_div), .x_warp(x_warp_div), .x_grp(x_grp_div), .x_last(x_last_div), .x_sbe(x_sbe_div),
		.x_pc(x_pc), .x_uop(x_uop_div), .x_a(x_a_div), .x_b(x_b_div), .x_c(x_c_div), .x_mask(x_mask_div),
		.x_info(x_info), .x_ready(div_ready),
		.l_valid(div_l_valid), .l_ready(div_l_ready), .l_warp(div_l_warp),
		.l_grp(div_l_grp), .l_rd(div_l_rd), .l_data(div_l_data), .l_lanes(div_l_lanes),
		.l_wr(div_l_wr), .l_last(div_l_last), .l_sbe(div_l_sbe), .l_cls(div_l_cls)
	);

	atg_su_dcache #(.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT)) dcache (
		.clk(clk), .rst_n(rst_n), .inv(inv[0] || dc_inv),
		.u_req_valid(dc_req_valid), .u_req_ready(dc_req_ready), .u_req_write(dc_req_write), .u_req_line(dc_req_line), .u_req_be(dc_req_be), .u_req_wdata(dc_req_wdata), .u_req_tag(dc_req_tag), .u_rsp_valid(dc_rsp_valid), .u_rsp_write(dc_rsp_write), .u_rsp_tag(dc_rsp_tag), .u_rsp_rdata(dc_rsp_rdata), .u_rsp_error(dc_rsp_error),
		.m_req_valid(d_req_valid), .m_req_ready(d_req_ready), .m_req_write(d_req_write), .m_req_line(d_req_line), .m_req_be(d_req_be), .m_req_wdata(d_req_wdata), .m_req_tag(d_req_tag), .m_rsp_valid(d_rsp_valid), .m_rsp_write(d_rsp_write), .m_rsp_tag(d_rsp_tag), .m_rsp_rdata(d_rsp_rdata), .m_rsp_error(d_rsp_error)
	);

	wire mesh_busy_unused;
	wire pt_q_busy;
	wire exp_fault;
	wire [WARP_W-1:0] exp_fault_warp;
	wire [15:0] exp_fault_pc;

	generate
		if (HAS_GFX != 0) begin : g_gfx
			wire exp_x_ready;
			wire exp_xr_valid;
			wire [WARP_W-1:0] exp_xr_warp;
			wire exp_wc_end = (SHARED_PT != 0) ?
				(wc_valid_exp && (wc_op == 2'd1) && (warp_stage[wc_warp] != 2'd0)) :
				(wc_valid_exp && (wc_op == 2'd1));

			atg_su_exp #(
				.NPHYS(NPHYS), .NWARPS(NWARPS), .WARP_W(WARP_W), .GRP_W(GRP_W), .SBE_W(SBE_W), .UOP_W(UOP_W),
				.LDS_BYTES(LDS_BYTES), .LDS_AW(LDS_AW), .HAS_MESH(HAS_MESH),
				.MRT_COUNT(MRT_COUNT), .DUAL_SOURCE(DUAL_SOURCE)
			) exp (
				.scrub(scrub_exp), .scrub_busy(scb_exp),
				.clk(clk), .rst_n(rst_n),
				.x_valid(x_valid_exp && ((SHARED_PT == 0) || exp_ready)),
				.x_is_mesh(warp_stage[x_warp_exp] == 2'd3),
				.x_warp(x_warp_exp), .x_grp(x_grp_exp), .x_last(x_last_exp), .x_sbe(x_sbe_exp),
				.x_pc(x_pc), .x_uop(x_uop_exp), .x_a(x_a_exp), .x_b(x_b_exp), .x_c(x_c_exp), .x_mask(x_mask_exp),
				.x_info(x_info), .x_ready(exp_x_ready),
				.ex_valid(ex_valid), .ex_ready(ex_ready), .ex_seq(ex_seq), .ex_xy(ex_xy),
				.ex_mask(ex_mask), .ex_color(ex_color), .ex_color1(ex_color1), .ex_has_src1(ex_has_src1), .ex_depth(ex_depth), .ex_last(ex_last),
				.ex_next(ex_next),
				.fl_we(fl_we), .fl_slot(fl_slot_exp), .fl_reg(fl_reg), .fl_lane(fl_lane_exp), .fl_data(fl_data_exp),
				.fl_go(fl_go_exp), .fl_info(fl_info),
				.fl_pw_we(fl_pw_we), .fl_pw_addr(fl_pw_addr), .fl_pw_data(fl_pw_data), .ex_aux(ex_aux),
				.xr_valid(exp_xr_valid), .xr_warp(exp_xr_warp),
				.wc_end(exp_wc_end), .wc_warp(wc_warp),
				.mesh_valid(mesh_valid), .mesh_ready(mesh_ready), .mesh_tri(mesh_tri), .mesh_last(mesh_last),
				.mesh_id(mesh_id), .mesh_busy(mesh_busy_unused),
				.mesh_lds_rd_en(mesh_lds_rd_en), .mesh_lds_rd_addr(mesh_lds_rd_addr), .mesh_lds_rd_data(mesh_lds_rd_data),
				.exp_fault(exp_fault), .exp_fault_warp(exp_fault_warp), .exp_fault_pc(exp_fault_pc)
			);

			if (SHARED_PT == 0) begin : g_local_pt
				assign exp_ready = exp_x_ready;
				assign xr_valid = exp_xr_valid;
				assign xr_warp = exp_xr_warp;
				assign pt_q_busy = 1'b0;
				assign pt_exp_valid = 1'b0;
				assign pt_exp_end = 1'b0;
				assign pt_exp_blk = 3'd0;
				assign pt_exp_grp = {GRP_W{1'b0}};
				assign pt_exp_word = 7'd0;
				assign pt_exp_mask = {NPHYS{1'b0}};
				assign pt_exp_data = {DW{1'b0}};

				atg_su_pt #(
					.NPHYS(NPHYS), .NWARPS(NWARPS), .WARP_W(WARP_W), .GRP_W(GRP_W),
					.UOP_W(UOP_W), .PT_ENTRIES(PT_ENTRIES), .VARY_WORDS(VARY_WORDS), .SHARED_PT(0)
				) pt (
					.scrub(scrub_pt), .scrub_busy(scb_pt),
					.clk(clk), .rst_n(rst_n),
					.x_valid(x_valid_pt), .x_warp(x_warp_pt), .x_grp(x_grp_pt), .x_uop(x_uop_pt_ded), .x_b(x_b_pt),
					.x_mask(x_mask_pt), .x_info(x_info),
					.pt_exp_valid(1'b0), .pt_exp_ready(), .pt_exp_end(1'b0),
					.pt_exp_blk(3'd0), .pt_exp_grp({GRP_W{1'b0}}), .pt_exp_word(7'd0),
					.pt_exp_mask({NPHYS{1'b0}}), .pt_exp_data({DW{1'b0}}),
					.pt_rd(pt_rd), .pt_idx(pt_idx), .pt_word(pt_word), .pt_rdata(pt_rdata),
					.pt_free(pt_free), .pt_free_idx(pt_free_idx),
					.pt_ok(pt_ok), .pt_take(vl_gnt), .pt_warp(vl_slot_rf), .pt_base(vl_ptbase),
					.vl_go(vl_go_pt), .vl_mask(vl_mask), .pt_done(pt_done),
					.wc_end(wc_valid_exp && wc_op == 2'd1), .wc_warp(wc_warp)
				);
				wire unused_spt = &{1'b0, vl_go_ptbase, pt_exp_ready};
			end else begin : g_shared_pt
				localparam PT_PKT_W = 1 + 3 + GRP_W + 7 + NPHYS + DW;
				localparam [7:0] VARY_LIM = 8'd16 + VARY_WORDS[7:0];

				assign pt_ok = 1'b1;
				assign vl_ptbase = 8'd0;
				assign pt_rdata = 32'd0;
				assign pt_done = 8'd0;
				assign scb_pt = 1'b0;

				reg [NWARPS*3-1:0] pt_wblk;
				reg [NWARPS-1:0] wc_pend;

				wire [31:0] pt_tgt = x_uop_pt_ded[40 +: 32];
				wire pt_tgt_hi0 = (pt_tgt[31:19] == 13'd0);
				wire pt_tgt_lo0 = (pt_tgt[18:7]  == 12'd0);
				wire [6:0] pt_tgt_v7;
				wire pt_tv_bo_unused;
				am_sub #(.W(7)) u_pt_tgt_v (
					.a(pt_tgt[6:0]), .b(7'd12), .bi(1'b0), .d(pt_tgt_v7), .bo(pt_tv_bo_unused)
				);
				wire pt_is_pos_lo = (pt_tgt[6:2] == 5'd0);
				wire [6:0] pt_wword7 = pt_is_pos_lo ? pt_tgt[6:0] : pt_tgt_v7;
				wire pt_lo_ok = pt_is_pos_lo || ((pt_tgt[6:0] >= 7'h10) && ({1'b0, pt_tgt[6:0]} < VARY_LIM));
				wire pt_cmd_ok = x_valid_pt && (x_uop_pt_ded[3:0] == 4'd10) && (x_info[17:16] == 2'd0);
				wire pt_wr_want = pt_cmd_ok && pt_tgt_hi0 && pt_tgt_lo0 && pt_lo_ok;

				wire pt_q_in_ready;
				wire [3:0] pt_q_cnt;
				wire pt_q_out_valid;
				wire [PT_PKT_W-1:0] pt_q_out_data;

				reg [WARP_W-1:0] pend_w;
				integer pwi;
				always @(*) begin
					pend_w = {WARP_W{1'b0}};
					for (pwi = NWARPS - 1; pwi >= 0; pwi = pwi - 1)
						if (wc_pend[pwi])
							pend_w = pwi[WARP_W-1:0];
				end
				wire pend_has = |wc_pend;
				reg pt_p1_valid, pt_q_full_r;
				reg [PT_PKT_W-1:0] pt_p1_data;
				wire pt_p1_ready = !pt_p1_valid || !pt_q_full_r;
				wire pt_wr_fire = pt_wr_want && pt_p1_ready;
				wire end_push = pend_has && !pt_wr_want && pt_p1_ready && !exp_xr_valid;
				wire wc_vtx_end = wc_valid_exp && (wc_op == 2'd1) && (warp_stage[wc_warp] == 2'd0);
				wire pt_q_full_nxt = (pt_q_cnt == 4'd8 && !pt_exp_ready) ||
					(pt_q_cnt == 4'd7 && pt_p1_valid && !pt_exp_ready);

				wire [PT_PKT_W-1:0] pt_wr_pkt = {1'b0, pt_wblk[x_warp_pt*3 +: 3], x_grp_pt, pt_wword7, x_mask_pt[2*NPHYS-1:NPHYS], x_b_pt};
				wire [PT_PKT_W-1:0] pt_end_pkt = {1'b1, pt_wblk[pend_w*3 +: 3], {GRP_W{1'b0}}, 7'd0, {NPHYS{1'b0}}, {DW{1'b0}}};
				wire [PT_PKT_W-1:0] pt_q_in_data = pt_wr_want ? pt_wr_pkt : pt_end_pkt;

				always @(posedge clk or posedge rst_p) begin
					if (rst_p) begin
						pt_p1_valid <= 1'b0;
						pt_p1_data  <= {PT_PKT_W{1'b0}};
						pt_q_full_r <= 1'b0;
					end else begin
						pt_q_full_r <= pt_q_full_nxt;
						if (pt_p1_ready) begin
							pt_p1_valid <= pt_wr_fire || end_push;
							pt_p1_data  <= pt_q_in_data;
						end
					end
				end

				wire unused_pt_q_in_rdy = pt_q_in_ready;

				am_fifo #(.W(PT_PKT_W), .DEPTH_LOG2(3)) u_pt_q (
					.clk(clk), .rst_n(rst_n),
					.in_valid(pt_p1_valid), .in_ready(pt_q_in_ready),
					.in_data(pt_p1_data),
					.out_valid(pt_q_out_valid), .out_ready(pt_exp_ready),
					.out_data(pt_q_out_data), .count(pt_q_cnt)
				);

				assign {pt_exp_end, pt_exp_blk, pt_exp_grp, pt_exp_word, pt_exp_mask, pt_exp_data} = pt_q_out_data;
				assign pt_exp_valid = pt_q_out_valid;
				assign exp_ready = exp_x_ready && (pt_p1_ready || (x_info[17:16] != 2'd0));
				assign xr_valid = exp_xr_valid || end_push;
				assign xr_warp = exp_xr_valid ? exp_xr_warp : pend_w;
				assign pt_q_busy = pt_q_out_valid || pt_p1_valid || pend_has;

				always @(posedge clk or posedge rst_p) begin
					if (rst_p) begin
						pt_wblk <= {(NWARPS*3){1'b0}};
						wc_pend <= {NWARPS{1'b0}};
					end else begin
						if (vl_go_pt)
							pt_wblk[vl_slot_rf*3 +: 3] <= vl_go_ptbase[7:5];
						if (end_push)
							wc_pend[pend_w] <= 1'b0;
						if (wc_vtx_end)
							wc_pend[wc_warp] <= 1'b1;
					end
				end
				wire unused_lpt = &{1'b0, pt_rd, pt_idx, pt_word, pt_free, pt_free_idx, scrub_pt,
					pt_tv_bo_unused, pt_q_cnt};
			end
		end else begin : g_no_gfx
			assign exp_fault = 1'b0;
			assign exp_fault_warp = {WARP_W{1'b0}};
			assign exp_fault_pc = 16'd0;
			reg xr_c_v;
			reg [WARP_W-1:0] xr_c_w;
			always @(posedge clk or posedge rst_p) begin
				if (rst_p) begin
					xr_c_v <= 1'b0;
					xr_c_w <= {WARP_W{1'b0}};
				end else begin
					xr_c_v <= wc_valid_exp && (wc_op == 2'd1);
					xr_c_w <= wc_warp;
				end
			end
			assign xr_valid = xr_c_v;
			assign xr_warp = xr_c_w;
			assign exp_ready = 1'b1;
			assign scb_exp = 1'b0;
			assign scb_pt = 1'b0;
			assign pt_ok = 1'b1;
			assign vl_ptbase = 8'd0;
			assign pt_rdata = 32'd0;
			assign pt_done = 8'd0;
			assign pt_q_busy = 1'b0;
			assign pt_exp_valid = 1'b0;
			assign pt_exp_end = 1'b0;
			assign pt_exp_blk = 3'd0;
			assign pt_exp_grp = {GRP_W{1'b0}};
			assign pt_exp_word = 7'd0;
			assign pt_exp_mask = {NPHYS{1'b0}};
			assign pt_exp_data = {DW{1'b0}};
			assign ex_valid = 1'b0;
			assign ex_seq = 16'd0;
			assign ex_xy = 32'd0;
			assign ex_mask = 4'd0;
			assign ex_color = 512'd0;
			assign ex_color1 = 512'd0;
			assign ex_has_src1 = 1'b0;
			assign ex_depth = 128'd0;
			assign ex_last = 1'b0;
			assign ex_aux = 155'd0;
			assign mesh_valid = 1'b0;
			assign mesh_tri = 702'd0;
			assign mesh_last = 1'b0;
			assign mesh_id = 16'd0;
			assign mesh_busy_unused = 1'b0;
			assign mesh_lds_rd_en = 1'b0;
			assign mesh_lds_rd_addr = {LDS_AW{1'b0}};
			wire unused_nogfx = &{1'b0, scrub_exp, scrub_pt, x_valid_exp, x_warp_exp, x_grp_exp,
				x_last_exp, x_sbe_exp, x_uop_exp, x_a_exp, x_b_exp, x_c_exp, x_mask_exp,
				x_valid_pt, x_warp_pt, x_grp_pt, x_b_pt, x_mask_pt, x_uop_pt_ded,
				ex_ready, ex_next, fl_we, fl_reg, fl_lane_exp, fl_data_exp, fl_go_exp, fl_info,
				fl_pw_we, fl_pw_addr, fl_pw_data, mesh_ready, mesh_lds_rd_data,
				pt_rd, pt_idx, pt_word, pt_free, pt_free_idx, vl_go_pt, vl_go_ptbase,
				pt_exp_ready, vl_slot_rf, fl_slot_exp};
		end
	endgenerate

	atg_su_rq #(.NPHYS(NPHYS), .UOP_W(UOP_W), .HAS_SA(HAS_SA)) rq (
		.clk(clk), .rst_n(rst_n),
		.pop(rq_pop), .pop_data(rq_pop_data), .push(rq_push), .push_data(rq_push_data),
		.empty(rq_empty), .full(rq_full),
		.ctl_valid(x_valid && x_grp == {GRP_W{1'b0}} && x_uop_pt[3:0] == 4'd15),
		.ctl_data(x_a_pt[31:0]),
		.sa_push_valid(sa_push_valid), .sa_push_ready(sa_push_ready),
		.sa_push_data(sa_push_data), .sa_pop_valid(sa_pop_valid), .sa_pop_ready(sa_pop_ready),
		.sa_pop_data(sa_pop_data), .sa_ctl_valid(sa_ctl_valid), .sa_ctl_data(sa_ctl_data),
		.sa_qstat(sa_qstat), .sa_stat(sa_stat), .sa_qtag(sa_qtag)
	);

	atg_su_wb #(.NPHYS(NPHYS), .WARP_W(WARP_W), .GRP_W(GRP_W), .SBE_W(SBE_W), .NS(6), .NL(6),
		.SHORT_LAT(SHORT_LAT), .REG_LONG(1), .USE_SV_REP(1)) wb (
		.clk(clk), .rst_n(rst_n),
		.s_valid({exec_s_valid, lda_s_valid, lane_s_valid, pk_s_valid, fpu_s_valid, alu_s_valid}),
		.s_valid_rep({exec_s_valid_rep, lda_s_valid_rep, lane_s_valid_rep, pk_s_valid_rep, fpu_s_valid_rep, alu_s_valid_rep}),
		.s_warp({exec_s_warp, lda_s_warp, lane_s_warp, pk_s_warp, fpu_s_warp, alu_s_warp}),
		.s_grp({exec_s_grp, lda_s_grp, lane_s_grp, pk_s_grp, fpu_s_grp, alu_s_grp}),
		.s_rd({exec_s_rd, lda_s_rd, lane_s_rd, pk_s_rd, fpu_s_rd, alu_s_rd}),
		.s_data({exec_s_data, lda_s_data, lane_s_data, pk_s_data, fpu_s_data, alu_s_data}),
		.s_lanes({exec_s_lanes, lda_s_lanes, lane_s_lanes, pk_s_lanes, fpu_s_lanes, alu_s_lanes}),
		.l_valid({div_l_valid, xu_l_valid, tex_l_valid, cbank_l_valid, lds_l_valid, lsu_l_valid}),
		.l_ready({div_l_ready, xu_l_ready, tex_l_ready, cbank_l_ready, lds_l_ready, lsu_l_ready}),
		.l_warp({div_l_warp, xu_l_warp, tex_l_warp, cbank_l_warp, lds_l_warp, lsu_l_warp}),
		.l_grp({div_l_grp, xu_l_grp, tex_l_grp, cbank_l_grp, lds_l_grp, lsu_l_grp}),
		.l_rd({div_l_rd, xu_l_rd, tex_l_rd, cbank_l_rd, lds_l_rd, lsu_l_rd}),
		.l_data({div_l_data, xu_l_data, tex_l_data, cbank_l_data, lds_l_data, lsu_l_data}),
		.l_lanes({div_l_lanes, xu_l_lanes, tex_l_lanes, cbank_l_lanes, lds_l_lanes, lsu_l_lanes}),
		.l_wr({div_l_wr, xu_l_wr, tex_l_wr, cbank_l_wr, lds_l_wr, lsu_l_wr}),
		.l_last({div_l_last, xu_l_last, tex_l_last, cbank_l_last, lds_l_last, lsu_l_last}),
		.l_sbe({div_l_sbe, xu_l_sbe, tex_l_sbe, cbank_l_sbe, lds_l_sbe, lsu_l_sbe}),
		.l_cls({div_l_cls, xu_l_cls, tex_l_cls, cbank_l_cls, lds_l_cls, lsu_l_cls}),
		.in_we({fl_we, vl_we_rf}), .in_warp({fl_slot_wb, vl_slot_rf_b}), .in_reg({fl_reg, vl_reg}),
		.in_lane({fl_lane_wb, vl_lane_rf_b}), .in_data({fl_data_wb, vl_data}),
		.w_en(w_en), .w_warp(w_warp), .w_grp(w_grp), .w_reg(w_reg), .w_data(w_data),
		.w_lanes(w_lanes),
		.rel_valid(rel_valid), .rel_warp(rel_warp), .rel_sbe(rel_sbe), .rel_cls(rel_cls),
		.rq_push(rq_push), .rq_data(rq_push_data), .wb_stall(wb_stall)
	);

	/* The I$ (requester 0) and the constant bank (1) share MC client i_*. */
	atg_su_amb_mux #(.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT), .N(2), .ID_W(1)) imux (
		.clk(clk), .rst_n(rst_n),
		.i_req_valid({cb_m_req_valid, ic_m_req_valid}),
		.i_req_ready({cb_m_req_ready, ic_m_req_ready}),
		.i_req_write({cb_m_req_write, ic_m_req_write}),
		.i_req_line({cb_m_req_line, ic_m_req_line}),
		.i_req_be({cb_m_req_be, ic_m_req_be}),
		.i_req_wdata({cb_m_req_wdata, ic_m_req_wdata}),
		.i_req_tag({cb_m_req_tag, ic_m_req_tag}),
		.i_rsp_valid(im_rsp_valid_v), .i_rsp_write(im_rsp_write), .i_rsp_tag(im_rsp_tag),
		.i_rsp_rdata(im_rsp_rdata), .i_rsp_error(im_rsp_error),
		.o_req_valid(i_req_valid), .o_req_ready(i_req_ready), .o_req_write(i_req_write), .o_req_line(i_req_line), .o_req_be(i_req_be), .o_req_wdata(i_req_wdata), .o_req_tag(i_req_tag), .o_rsp_valid(i_rsp_valid), .o_rsp_write(i_rsp_write), .o_rsp_tag(i_rsp_tag), .o_rsp_rdata(i_rsp_rdata), .o_rsp_error(i_rsp_error)
	);

	assign ic_m_rsp_valid = im_rsp_valid_v[0];
	assign cb_m_rsp_valid = im_rsp_valid_v[1];
`ifdef SYNTH_KINTEX7
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_imrwi (.I0(im_rsp_write), .O(ic_m_rsp_write));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_imrwc (.I0(im_rsp_write), .O(cb_m_rsp_write));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_imrei (.I0(im_rsp_error), .O(ic_m_rsp_error));
	(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_imrec (.I0(im_rsp_error), .O(cb_m_rsp_error));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign ic_m_rsp_write = im_rsp_write;
	assign cb_m_rsp_write = im_rsp_write;
	assign ic_m_rsp_error = im_rsp_error;
	assign cb_m_rsp_error = im_rsp_error;
`else
	assign ic_m_rsp_write = im_rsp_write;
	assign cb_m_rsp_write = im_rsp_write;
	assign ic_m_rsp_error = im_rsp_error;
	assign cb_m_rsp_error = im_rsp_error;
`endif
	assign ic_m_rsp_tag = im_rsp_tag;
	assign cb_m_rsp_tag = im_rsp_tag;
	assign ic_m_rsp_rdata = im_rsp_rdata;
	assign cb_m_rsp_rdata = im_rsp_rdata;

	/* Register busy output on SU clock to break cross-chip combinational path to CP (Rule 3).
	 * Keep all SU start triggers in the OR below so busy rises with 0-cycle gap on kick. */
	reg r_busy;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p)
			r_busy <= 1'b0;
		else
			r_busy <= lc_kick || cs_kick || vl_req || fl_req || vl_go || fl_go ||
				sched_busy || sb_busy || cbank_busy || pt_q_busy;
	end
	assign busy = r_busy;
	assign fsm = {scrub_busy, cbank_busy, sb_busy, sched_busy};
	assign scrub_busy = scb_rf || scb_lda || scb_lds || scb_cbank || scb_exp || scb_pt;

	wire lsu_is_mem_flt = (lsu_fault_kind == 8'd9) || (lsu_fault_kind == 8'd10);
	wire [3:0] lsu_is_mem_flt_b;
`ifdef SYNTH_KINTEX7
	genvar gfmb;
	generate
		for (gfmb = 0; gfmb < 4; gfmb = gfmb + 1) begin : g_fmb
			(* dont_touch = "true" *) LUT1 #(.INIT(2'b10)) u_fmb (.I0(lsu_is_mem_flt), .O(lsu_is_mem_flt_b[gfmb]));
		end
	endgenerate
`else
	assign lsu_is_mem_flt_b = {4{lsu_is_mem_flt}};
`endif
	assign fault = sb_fault_out_lo || lsu_fault || lds_fault_out_lo || exp_fault_out_lo;
	assign fault_kind = sb_fault_out_lo ? 8'h01 : lds_fault_out_lo ? 8'h01 : exp_fault_out_lo ? 8'h01 : lsu_fault_kind;
	assign fault_addr[7:0] = sb_fault_out_hi_lo ? sb_fault_pc[7:0] :
		lds_fault_out_hi_lo0 ? x_pc[7:0] :
		exp_fault_out_hi_lo0 ? exp_fault_pc[7:0] :
		lsu_is_mem_flt_b[0] ? lsu_fault_addr[7:0] : lsu_pc_r[lsu_fw_out][7:0];
	assign fault_addr[15:8] = sb_fault_out_hi_lo ? sb_fault_pc[15:8] :
		lds_fault_out_hi_lo1 ? x_pc[15:8] :
		exp_fault_out_hi_lo1 ? exp_fault_pc[15:8] :
		lsu_is_mem_flt_b[1] ? lsu_fault_addr[15:8] : lsu_pc_r[lsu_fw_out][15:8];
	assign fault_addr[39:16] = sb_fault_out_hi_hi ? 24'd0 :
		lds_fault_out_hi_hi ? 24'd0 :
		exp_fault_out_hi_hi ? 24'd0 :
		lsu_is_mem_flt_b[2] ? lsu_fault_addr[39:16] : 24'd0;
	assign fault_addr[63:40] = sb_fault_out_hi_hi ? 24'd0 :
		lds_fault_out_hi_hi ? 24'd0 :
		exp_fault_out_hi_hi ? 24'd0 :
		lsu_is_mem_flt_b[3] ? lsu_fault_addr[63:40] : 24'd0;
	assign fault_stage = {2'd0, warp_stage[sb_fault_out_lo ? sb_fault_warp : lds_fault_out_lo ? x_warp_lds : exp_fault_out_lo ? exp_fault_warp : lsu_fw_out]};
	assign fault_wr = sb_fault_out_lo ? 1'b0 : lds_fault_out_lo ? 1'b0 : exp_fault_out_lo ? 1'b0 : lsu_fault_wr;

	wire unused_ok = &{1'b0, inv[1], mesh_busy_unused, fet_sk_rdy_un, fet_sk_v_un, fet_d_sk_rdy_un, fet_d_sk_v_un, dec_sk_rdy_un, dec_sk_v_un};	/* T$: the TU's */
endmodule

`default_nettype wire
