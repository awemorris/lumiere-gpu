/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_cp_prot: the CP's side of session protection
 * (spec/gpu/cp/atg_cp_prot.md, docs/ghci.md section 11.6).
 *
 *   - SLOT_MAP (job tag -> protected slot, 0 = not checked; tag 0 always 0)
 *     and SLOT_TAG (slot -> tag), written by the firmware (PROT_SLOT).
 *   - The slot of the µop in the sequencer: a ring µop's is SLOT_MAP of its
 *     tag, a firmware µop's comes with it from the UOP_FIFO (u_side, with
 *     SELF).  The fence unit's µops of the firmware are checked for that
 *     slot unless SELF (f_chk, f_slot); the ring's are not (the driver's).
 *   - The units run for one session at a time, prot_unit (their requests
 *     carry it).  A µop that starts a unit (u_req[0]) for another slot
 *     waits (u_ok = 0) while this module switches: DRAIN (drain_ok: the
 *     units idle, no unit request waiting at a leaf or in the MC, every
 *     unit request answered), INV (sw_inv for one cycle: the caches and
 *     the occlusion counter), SCRUB (only when the slot is not 0 and the
 *     shader units still hold another owner's data: scrub, then wait for
 *     !scrub_busy), then prot_unit = the slot.
 *   - resid, the owner of the data in the shader units: none (scrubbed), a
 *     slot (0, unchecked work, is an owner too) or mixed.  A µop that uses
 *     the shader units (u_req[1]) adds prot_unit.  Reset: mixed (RESET does
 *     not clear those memories).  Clearing a slot's SLOT_MAP entry makes a
 *     resid of that slot mixed and a prot_unit of that slot 0 (unknown), so
 *     that a new session in the same slot does not see the old one's data.
 *   - The registers: PROT_CAPS, PROT_TABLE (4 KiB aligned, written only
 *     while no slot is mapped; writes of APERTURE_* and the reset set it
 *     to 0), PROT_TABLE_BYTES, at the PROT capability's offset (hcr_*);
 *     the firmware's window (sub-bus 0x28-0x33): PROT_SLOT, PROT_INV_G,
 *     PROT_INV_N (writing it invalidates the MC's PLB), the CAM's
 *     GIDX/GBASE/GLIMIT/GCTL (writing GCTL writes the entry), PROT_INFO,
 *     PROT_TBASE, PROT_G0, PROT_G1 (0x32 UOP_SELF is atg_cpu_win's).
 *   - The host's KICK starts a unit on the driver's state outside the
 *     sequencer: it is taken only while the units are session 0's
 *     (kick_ok: no switch, prot_unit 0); a kick of the shader units
 *     (su_kick, also the sequencer's) adds prot_unit to resid.
 *   - Faults: fault_tag = SLOT_TAG of the MC's refused request's slot,
 *     unit_tag = SLOT_TAG of prot_unit; wdt_tag = unit_tag during a switch
 *     (the watchdog then counts the drained session's work), else 0.
 *
 * rst_n is the CP's core reset (CTRL.RESET).
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_cp_prot #(
	parameter ADDR_W = 32,
	parameter [7:0] SLOTS = 8'd31,	/* PROT_CAPS[7:0] */
	parameter [15:0] GRANTS = 16'd8,	/* PROT_CAPS[31:16] */
	parameter GIDX_W = 3,	/* clog2(GRANTS) */
	parameter [11:0] REG_OFF = 12'h1D0	/* the capability's registers */
) (
	input wire clk,
	input wire rst_n,
	input wire por_rst_n,
	input wire cp_idle,
	output wire any_sess_open,

	/* Host registers (atg_cp_regs' snoop bus). */
	input wire hcr_we,
	input wire [9:0] hcr_widx,
	input wire [31:0] hcr_wdata,
	input wire [31:0] hcr_wmask,
	input wire [9:0] hcr_ridx,
	output reg [31:0] hcr_rdata,
	input wire [ADDR_W-1:0] aperture_base,
	input wire [ADDR_W-1:0] aperture_limit,

	/* The firmware's window (atg_cpu's sub-bus). */
	input wire sb_we,
	input wire [5:0] sb_idx,
	input wire [31:0] sb_wdata,
	output reg [31:0] sb_rdata,
	input wire [7:0] v_tag,
	output wire [5:0] v_slot,

	/* The sequencer's µop. */
	input wire [7:0] u_tag,
	input wire u_fw,
	input wire [6:0] u_side,
	input wire [1:0] u_req,	/* [0] it starts a unit, [1] it uses the shader units */
	output wire u_ok,
	output wire u_active,
	output wire f_chk,
	output wire [5:0] f_slot,

	/* The units. */
	input wire drain_ok,
	output wire sw_inv,
	output wire scrub,
	input wire scrub_busy,
	output reg [5:0] prot_unit,

	/* The MC (atg_mc_prot). */
	output wire [ADDR_W-1:0] tbase,
	output wire inv_valid,
	output reg [ADDR_W-13:0] inv_g,
	output reg [31:0] inv_n,
	input wire inv_pending,
	output wire gw_valid,
	output reg [GIDX_W-1:0] gw_idx,
	output wire [73:0] gw_data,

	/* Faults. */
	input wire [5:0] fault_slot,
	output wire [7:0] fault_tag,
	output wire [15:0] fault_session_id,
	output wire [7:0] unit_tag,
	output wire [15:0] unit_session_id,
	output wire [7:0] wdt_tag,
	input wire fault_clear_en,
	input wire [7:0] fault_clear_tag,

	/* The host's KICK. */
	output wire kick_ok,
	input wire su_kick
);
	`include "ghci_regs.vh"

	localparam GW = ADDR_W - 12;
	localparam [9:0] I_CAPS     = REG_OFF[11:2];
	localparam [9:0] I_TBYTES   = REG_OFF[11:2] + 10'd1;
	localparam [9:0] I_TABLE_LO = REG_OFF[11:2] + 10'd2;
	localparam [9:0] I_TABLE_HI = REG_OFF[11:2] + 10'd3;

	localparam [5:0] W_SLOT = 6'h28;
	localparam [5:0] W_INV_G = 6'h29;
	localparam [5:0] W_GIDX = 6'h2A;
	localparam [5:0] W_GBASE = 6'h2B;
	localparam [5:0] W_GLIMIT = 6'h2C;
	localparam [5:0] W_GCTL = 6'h2D;
	localparam [5:0] W_INFO = 6'h2E;
	localparam [5:0] W_TBASE = 6'h2F;
	localparam [5:0] W_G0 = 6'h30;
	localparam [5:0] W_G1 = 6'h31;
	localparam [5:0] W_G0_HI = 6'h29;
	localparam [5:0] W_G1_HI = 6'h2A;
	localparam [5:0] W_INV_N = 6'h33;
	localparam [5:0] W_TBASE_HI = 6'h32;

	/* ------------------------------------------- SLOT_MAP, SLOT_TAG */

	reg [31:0] map_v_b [0:7];
	reg [31:0] map_flt_b [0:7];
	reg [63:0] slot_faulted;
	reg [63:0] tag_v;
	reg [7:0] tag_d [0:63];
	reg [15:0] sess_id_d [0:63];
	reg [6:0] n_slots;

	wire [7:0] w_tag = sb_wdata[7:0];
	wire [5:0] w_slot = sb_wdata[13:8];
	wire [15:0] w_sess_id = (sb_wdata[31:16] != 16'd0) ? sb_wdata[31:16] : {8'd0, w_tag};
	wire slot_wr = sb_we && sb_idx == W_SLOT && w_tag != 8'd0;

	/* Stage-1 registered W_SLOT pipeline + 4 mirrored 8x32x6b SRAMs (ABITS+W=11 <= 16, RD_ADDR port_fo=8). */
	reg sw_go_r, sw_slot_nz_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg sw_go_r0, sw_go_r1, sw_go_r2;
	reg [7:0] sw_tag_r;
	reg [15:0] sw_sess_id_r, sw_td_sess_ft0_r, tgt_sess_r, unit_sess_r;
	reg [5:0] sw_slot_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] sw_slot_v_r, sw_slot_u_r, sw_slot_fc_r, sw_slot_sw_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] sw_slot_sw0_r, sw_slot_sw1_r, sw_slot_sw2_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] sw_bank_mdv_r, sw_bank_mdu_r, sw_bank_mdfc_r, sw_bank_mdsw_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] sw_bank_v0_r, sw_bank_v1_r, sw_bank_f0_r, sw_bank_f1_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] fc_bank_v0_r, fc_bank_v1_r, fc_bank_f0_r, fc_bank_f1_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] sw_tag_v0_b_r [0:7];
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] sw_tag_v1_b_r [0:7];
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] sw_tag_f0_b_r [0:7];
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] sw_tag_f1_b_r [0:7];
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] sw_mv_q0_r, sw_mv_q1_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] u_mv_q0_r, u_mv_q1_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg unit_tag_v_r, wdt_tag_v_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] fc_tag_v0_b_r [0:7];
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] fc_tag_v1_b_r [0:7];
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] fc_tag_v0_c_r [0:7], fc_tag_v1_c_r [0:7];
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] fc_tag_v_hi_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] fc_tag_v_hi_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] fc_tag_f0_b_r [0:7];
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] fc_tag_f1_b_r [0:7];
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] sw_slot_nz_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] sw_tag_hi_rep;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] sw_tag_hi_b0, sw_tag_hi_b1, sw_tag_hi_b2, sw_tag_hi_b3, sw_tag_hi_b4, sw_tag_hi_b5;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] prot_unit_m0_r, prot_unit_m1_r, prot_unit_sw_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] r_slot_m0_r, r_slot_m1_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] st_idle_rep;
	/* Stage-2 registered updates for tag_v, tag_d, and slot_faulted (fanout <= 16, depth <= 11). */
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] sw_go_tv_r, sw_slot_nz_tv_r, sw_go_sf_r, sw_slot_nz_sf_r, fc_en_sf_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] w_old_tv_r [0:7];
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] sw_slot_tv_r [0:7];
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] sw_slot_sf_r [0:7];
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] fc_slot_sf_r [0:7];
	(* keep = "true", equivalent_register_removal = "no" *) reg [31:0] sw_td_bank_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] sw_td_slot_lo_r [0:3];
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] sw_td_tag_r [0:3];
	(* keep = "true", equivalent_register_removal = "no" *) reg sw_go_ft_r, sw_slot_nz_ft_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] sw_ft_en_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] w_old_ft_r, sw_slot_ft0_r, sw_slot_ft1_r, sw_slot_ft2_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] sw_td_tag_ft0_r, sw_td_tag_ft1_r, sw_td_tag_ft2_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] sw_tag_hi_oh0_r, sw_tag_hi_oh1_r, sw_tag_hi_oh2_r, sw_tag_hi_oh3_r;
	reg [5:0] sw_map_d_8 [0:7];
	reg [5:0] fc_map_d_8 [0:7];
	reg [5:0] v_map_d_8 [0:7];
	reg [5:0] u_map_d_8 [0:7];
	wire [7:0] fc_mv_8;
	/* Pre-compute bank-parallel sw_mv_cur_8[7:0] and u_mv_cur_8[7:0] so Stage-1 uses 32:1 mux + 2:1 bypass only (depth <= 10). */
	wire [7:0] sw_mv_cur_8, u_mv_cur_8;
	genvar gsi;
	generate
		for (gsi = 0; gsi < 8; gsi = gsi + 1) begin : g_prot_mv8
			assign fc_mv_8[gsi] = fc_tag_v_hi_r[gsi] ?
				map_v_b[gsi][{1'b1, fc_tag_v1_c_r[gsi]}] :
				map_v_b[gsi][{1'b0, fc_tag_v0_c_r[gsi]}];
			assign sw_mv_cur_8[gsi] =
				(sw_bank_v0_r[gsi] && (sw_tag_v0_b_r[gsi] == w_tag[4:0])) ? sw_slot_nz_b[gsi] :
				(map_v_b[gsi][w_tag[4:0]] | map_flt_b[gsi][w_tag[4:0]]);
			assign u_mv_cur_8[gsi] =
				(sw_bank_v0_r[gsi] && (sw_tag_v0_b_r[gsi] == u_tag[4:0])) ? sw_slot_nz_b[8 + gsi] :
				(fc_bank_v0_r[gsi] && (fc_tag_v0_b_r[gsi] == u_tag[4:0])) ? 1'b0 :
				map_v_b[gsi][u_tag[4:0]];
		end
	endgenerate
	wire [5:0] w_old_raw0 =
		({6{sw_tag_hi_oh0_r[0]}} & sw_map_d_8[0]) | ({6{sw_tag_hi_oh0_r[1]}} & sw_map_d_8[1]) |
		({6{sw_tag_hi_oh0_r[2]}} & sw_map_d_8[2]) | ({6{sw_tag_hi_oh0_r[3]}} & sw_map_d_8[3]) |
		({6{sw_tag_hi_oh0_r[4]}} & sw_map_d_8[4]) | ({6{sw_tag_hi_oh0_r[5]}} & sw_map_d_8[5]) |
		({6{sw_tag_hi_oh0_r[6]}} & sw_map_d_8[6]) | ({6{sw_tag_hi_oh0_r[7]}} & sw_map_d_8[7]);
	wire [5:0] w_old_raw1 =
		({6{sw_tag_hi_oh1_r[0]}} & sw_map_d_8[0]) | ({6{sw_tag_hi_oh1_r[1]}} & sw_map_d_8[1]) |
		({6{sw_tag_hi_oh1_r[2]}} & sw_map_d_8[2]) | ({6{sw_tag_hi_oh1_r[3]}} & sw_map_d_8[3]) |
		({6{sw_tag_hi_oh1_r[4]}} & sw_map_d_8[4]) | ({6{sw_tag_hi_oh1_r[5]}} & sw_map_d_8[5]) |
		({6{sw_tag_hi_oh1_r[6]}} & sw_map_d_8[6]) | ({6{sw_tag_hi_oh1_r[7]}} & sw_map_d_8[7]);
	wire [5:0] w_old_raw2 = sw_map_d_8[sw_tag_hi_b1];
	wire [5:0] w_old_raw3 = sw_map_d_8[sw_tag_hi_b2];
	wire [5:0] w_old_raw4 = sw_map_d_8[sw_tag_hi_b3];
	wire [5:0] w_old_raw5 = sw_map_d_8[sw_tag_hi_b4];
	wire sw_mv_w0 = |(sw_mv_q0_r & sw_tag_hi_oh0_r);
	wire sw_mv_w1 = |(sw_mv_q0_r & sw_tag_hi_oh1_r);
	wire sw_mv_w2 = sw_mv_q1_r[sw_tag_hi_b1];
	wire sw_mv_w3 = sw_mv_q1_r[sw_tag_hi_b2];
	wire sw_mv_w4 = sw_mv_q1_r[sw_tag_hi_b4];
	wire sw_slot_nz_w0 = (sw_slot_v_r  != 6'd0);
	wire sw_slot_nz_w1 = (sw_slot_u_r  != 6'd0);
	wire sw_slot_nz_w2 = (sw_slot_fc_r != 6'd0);
	wire sw_slot_nz_w3 = (sw_slot_sw_r != 6'd0);
	wire [5:0] w_old = sw_mv_w0 ? w_old_raw0 : 6'd0;
	wire [7:0] sw_gone_cand_w;
	genvar gsg;
	generate
		for (gsg = 0; gsg < 8; gsg = gsg + 1) begin : g_sw_gone
			assign sw_gone_cand_w[gsg] = (sw_map_d_8[gsg] != 6'd0) && (sw_map_d_8[gsg] != sw_slot_sw0_r);
		end
	endgenerate
	wire slot_gone = sw_go_r0 && sw_mv_w1 && sw_gone_cand_w[sw_tag_hi_b0];

	/* n_slots + 1 or - 1 in parallel with w_old (registered sw_mv_q*_r cuts depth <= 11). */
	wire ns_hit = sw_mv_w0 && (w_old_raw1 != 6'd0);
	wire ns_upd = ns_hit ^ sw_slot_nz_w0;
	wire [6:0] n_slots_inc, n_slots_dec;
	wire ns_inc_co, ns_dec_co;

	am_add #(.W(7)) ns_add_inc (
		.a(n_slots), .b(7'd0), .ci(1'b1), .s(n_slots_inc), .co(ns_inc_co)
	);
	am_add #(.W(7)) ns_add_dec (
		.a(n_slots), .b(7'h7F), .ci(1'b0), .s(n_slots_dec), .co(ns_dec_co)
	);
	wire [6:0] n_slots_n = sw_slot_nz_w0 ? n_slots_inc : n_slots_dec;
	reg [7:0] unit_tag_r;
	reg [7:0] tgt_tag_r;
	reg ft_hit_en_r, ft_clr_en_r;
	wire ft_hit_w = ft_hit_en_r && (sw_slot_ft0_r == fault_slot);
	wire ft_clr_w = ft_clr_en_r && (w_old_ft_r == fault_slot);
	wire ft_show_old_w = !ft_hit_w && !ft_clr_w && tag_v[fault_slot];
	wire [7:0] ft_tag_d_w = tag_d[fault_slot];
	wire [15:0] ft_sess_d_w = sess_id_d[fault_slot];
	assign fault_tag = ft_hit_w ? sw_td_tag_ft0_r : (ft_show_old_w ? ft_tag_d_w : 8'd0);
	assign fault_session_id = ft_hit_w ? sw_td_sess_ft0_r : (ft_show_old_w ? ft_sess_d_w : 16'd0);
	assign unit_tag = unit_tag_v_r ? unit_tag_r : 8'd0;
	assign unit_session_id = unit_tag_v_r ? unit_sess_r : 16'd0;

	/* Pipelined fault_clear decode (fanout <= 16, depth <= 8). */
	reg fc_en_r, fc_en_r2;
	reg [7:0] fc_tag_r;
	reg [5:0] fc_slot_r;
	integer fi, fi_b, fi_c, fj, fb_i, fr_i, fc_i;	/* fi, fi_b, fi_c: one per always block */

	/* 4 mirrored 8-bank x 32-entry x 6-bit SRAM arrays (ABITS=5, WIDTH=6 -> ABITS+W=11 <= 16). */
	genvar g_mb;
	generate
		for (g_mb = 0; g_mb < 8; g_mb = g_mb + 1) begin : g_map_b
			reg [5:0] md_v  [0:31];
			reg [5:0] md_u  [0:31];
			reg [5:0] md_fc [0:31];
			reg [5:0] md_sw [0:31];
			reg [5:0] vq_r, uq_r, fcq_r, swq_r, swq_r2;
			always @(posedge clk) begin
				vq_r  <= md_v[v_tag[4:0]];
				uq_r  <= md_u[u_tag[4:0]];
				fcq_r <= md_fc[fault_clear_tag[4:0]];
				swq_r <= md_sw[w_tag[4:0]];
				swq_r2 <= swq_r;
				if (sw_bank_mdv_r[g_mb])
					md_v[sw_tag_v0_b_r[g_mb]]  <= sw_slot_v_r;
				if (sw_bank_mdu_r[g_mb])
					md_u[sw_tag_v0_b_r[g_mb]]  <= sw_slot_u_r;
				if (sw_bank_mdfc_r[g_mb])
					md_fc[sw_tag_f0_b_r[g_mb]] <= sw_slot_fc_r;
				if (sw_bank_mdsw_r[g_mb])
					md_sw[sw_tag_f0_b_r[g_mb]] <= sw_slot_sw_r;
			end
			always @(*) begin
				v_map_d_8[g_mb]  = vq_r;
				u_map_d_8[g_mb]  = uq_r;
				fc_map_d_8[g_mb] = fcq_r;
				sw_map_d_8[g_mb] = swq_r2;
			end
		end
	endgenerate

	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] v_tag_q1_0_b [0:7], v_tag_q1_1_b [0:7];
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] v_tag_q1_s_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] v_tag_q1_hi_b, v_tag_q1_b_d;
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] u_tag_q1_f0_b [0:7], u_tag_q1_f1_b [0:7];
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] u_tag_q1_f_s_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] u_tag_q1_v_hi0_b, u_tag_q1_v_hi1_b, u_tag_q1_v_hi2_b, u_tag_q1_v_hi3_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] u_tag_q1_v_d_hi0_b, u_tag_q1_v_d_hi1_b, u_tag_q1_v_d_hi2_b, u_tag_q1_v_d_hi3_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] u_tag_q1_f_hi_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] u_fw_q1_b;
	(* keep = "true", equivalent_register_removal = "no" *) reg [4:0] fc_tag_v_b_q [0:7];
	reg [7:0] fc_tag_v_r;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			sw_go_r <= 1'b0;
			sw_go_r0 <= 1'b0; sw_go_r1 <= 1'b0; sw_go_r2 <= 1'b0;
			sw_slot_nz_r <= 1'b0;
			sw_tag_r <= 8'd0;
			sw_slot_r <= 6'd0;
			sw_slot_v_r <= 6'd0; sw_slot_u_r <= 6'd0; sw_slot_fc_r <= 6'd0; sw_slot_sw_r <= 6'd0;
			sw_slot_sw0_r <= 6'd0; sw_slot_sw1_r <= 6'd0; sw_slot_sw2_r <= 6'd0;
			sw_tag_hi_rep <= 8'd0;
			sw_tag_hi_b0 <= 3'd0; sw_tag_hi_b1 <= 3'd0; sw_tag_hi_b2 <= 3'd0; sw_tag_hi_b3 <= 3'd0; sw_tag_hi_b4 <= 3'd0; sw_tag_hi_b5 <= 3'd0;
			fc_tag_v_hi_r <= 8'd0; fc_tag_v_hi_b <= 3'd0;
			sw_tag_hi_oh0_r <= 8'd0; sw_tag_hi_oh1_r <= 8'd0;
			sw_tag_hi_oh2_r <= 8'd0; sw_tag_hi_oh3_r <= 8'd0;
			sw_bank_mdv_r <= 8'd0; sw_bank_mdu_r <= 8'd0;
			sw_bank_mdfc_r <= 8'd0; sw_bank_mdsw_r <= 8'd0;
			sw_bank_v0_r <= 8'd0; sw_bank_v1_r <= 8'd0; sw_bank_f0_r <= 8'd0; sw_bank_f1_r <= 8'd0;
			fc_bank_v0_r <= 8'd0; fc_bank_v1_r <= 8'd0; fc_bank_f0_r <= 8'd0; fc_bank_f1_r <= 8'd0;
			sw_mv_q0_r <= 8'd0;
			sw_mv_q1_r <= 8'd0;
			for (fi = 0; fi < 8; fi = fi + 1) begin
				sw_tag_v0_b_r[fi] <= 5'd0; sw_tag_v1_b_r[fi] <= 5'd0;
				sw_tag_f0_b_r[fi] <= 5'd0; sw_tag_f1_b_r[fi] <= 5'd0;
				fc_tag_v0_b_r[fi] <= 5'd0; fc_tag_v1_b_r[fi] <= 5'd0;
				fc_tag_v0_c_r[fi] <= 4'd0; fc_tag_v1_c_r[fi] <= 4'd0;
				fc_tag_f0_b_r[fi] <= 5'd0; fc_tag_f1_b_r[fi] <= 5'd0;
			end
			sw_slot_nz_b <= 16'd0;
			sw_go_tv_r <= 8'd0;
			sw_slot_nz_tv_r <= 8'd0;
			sw_go_sf_r <= 8'd0;
			sw_slot_nz_sf_r <= 8'd0;
			fc_en_sf_r <= 8'd0;
			sw_td_bank_r <= 32'd0;
			sw_go_ft_r <= 1'b0;
			sw_slot_nz_ft_r <= 1'b0;
			ft_hit_en_r <= 1'b0;
			ft_clr_en_r <= 1'b0;
			sw_ft_en_r <= 8'd0;
			w_old_ft_r <= 6'd0;
			sw_slot_ft0_r <= 6'd0; sw_slot_ft1_r <= 6'd0; sw_slot_ft2_r <= 6'd0;
			sw_td_tag_ft0_r <= 8'd0; sw_td_tag_ft1_r <= 8'd0; sw_td_tag_ft2_r <= 8'd0;
			sw_sess_id_r <= 16'd0; sw_td_sess_ft0_r <= 16'd0;
			for (fi = 0; fi < 8; fi = fi + 1) begin
				w_old_tv_r[fi] <= 6'd0;
				sw_slot_tv_r[fi] <= 6'd0;
				sw_slot_sf_r[fi] <= 6'd0;
				fc_slot_sf_r[fi] <= 6'd0;
			end
			for (fi = 0; fi < 4; fi = fi + 1) begin
				sw_td_slot_lo_r[fi] <= 8'd0;
				sw_td_tag_r[fi] <= 8'd0;
			end
			fc_en_r <= 1'b0;
			fc_en_r2 <= 1'b0;
			fc_tag_r <= 8'd0;
			fc_tag_v_r <= 8'd0;
			fc_slot_r <= 6'd0;
		end else begin
			sw_go_r      <= slot_wr;
			sw_go_r0     <= slot_wr; sw_go_r1 <= slot_wr; sw_go_r2 <= slot_wr;
			sw_slot_nz_r <= slot_wr && (w_slot != 6'd0);
			sw_tag_r     <= w_tag;
			sw_sess_id_r <= w_sess_id;
			sw_slot_r    <= w_slot;
			sw_slot_v_r  <= w_slot; sw_slot_u_r <= w_slot; sw_slot_fc_r <= w_slot; sw_slot_sw_r <= w_slot;
			sw_slot_sw0_r <= w_slot; sw_slot_sw1_r <= w_slot; sw_slot_sw2_r <= w_slot;
			sw_tag_hi_rep <= {2'b00, w_tag[7:5], w_tag[7:5]};
			sw_tag_hi_b0 <= w_tag[7:5]; sw_tag_hi_b1 <= w_tag[7:5]; sw_tag_hi_b2 <= w_tag[7:5];
			sw_tag_hi_b3 <= w_tag[7:5]; sw_tag_hi_b4 <= w_tag[7:5]; sw_tag_hi_b5 <= w_tag[7:5];
			for (fi = 0; fi < 8; fi = fi + 1) begin
				sw_tag_hi_oh0_r[fi] <= (w_tag[7:5] == fi[2:0]);
				sw_tag_hi_oh1_r[fi] <= (w_tag[7:5] == fi[2:0]);
			end
			fc_tag_v_hi_r  <= {8{fault_clear_tag[4]}};
			fc_tag_v_hi_b  <= fault_clear_tag[7:5];
			sw_mv_q0_r     <= sw_mv_cur_8;
			sw_mv_q1_r     <= sw_mv_cur_8;
			for (fi = 0; fi < 8; fi = fi + 1) begin
				sw_bank_mdv_r[fi]  <= sb_we && (sb_idx == W_SLOT) && (w_tag[7:5] == fi[2:0]) && ((fi != 0) || (w_tag[4:0] != 5'd0));
				sw_bank_mdu_r[fi]  <= sb_we && (sb_idx == W_SLOT) && (w_tag[7:5] == fi[2:0]) && ((fi != 0) || (w_tag[4:0] != 5'd0));
				sw_bank_v0_r[fi]   <= sb_we && (sb_idx == W_SLOT) && (w_tag[7:5] == fi[2:0]) && ((fi != 0) || (w_tag[4:0] != 5'd0));
				sw_bank_v1_r[fi]   <= sb_we && (sb_idx == W_SLOT) && (w_tag[7:5] == fi[2:0]) && ((fi != 0) || (w_tag[4:0] != 5'd0));
				sw_bank_mdfc_r[fi] <= sb_we && (sb_idx == W_SLOT) && (w_tag[7:5] == fi[2:0]);
				sw_bank_mdsw_r[fi] <= sb_we && (sb_idx == W_SLOT) && (w_tag[7:5] == fi[2:0]);
				sw_bank_f0_r[fi]   <= sb_we && (sb_idx == W_SLOT) && (w_tag[7:5] == fi[2:0]);
				sw_bank_f1_r[fi]   <= sb_we && (sb_idx == W_SLOT) && (w_tag[7:5] == fi[2:0]);
				fc_bank_v0_r[fi]   <= fault_clear_en && (fault_clear_tag != 8'd0) && (fault_clear_tag[7:5] == fi[2:0]);
				fc_bank_v1_r[fi]   <= fault_clear_en && (fault_clear_tag != 8'd0) && (fault_clear_tag[7:5] == fi[2:0]);
				fc_bank_f0_r[fi]   <= fault_clear_en && (fault_clear_tag != 8'd0) && (fault_clear_tag[7:5] == fi[2:0]);
				fc_bank_f1_r[fi]   <= fault_clear_en && (fault_clear_tag != 8'd0) && (fault_clear_tag[7:5] == fi[2:0]);
				sw_tag_v0_b_r[fi] <= w_tag[4:0];
				sw_tag_v1_b_r[fi] <= w_tag[4:0];
				sw_tag_f0_b_r[fi] <= w_tag[4:0];
				sw_tag_f1_b_r[fi] <= w_tag[4:0];
				fc_tag_v0_b_r[fi] <= fault_clear_tag[4:0];
				fc_tag_v1_b_r[fi] <= fault_clear_tag[4:0];
				fc_tag_v0_c_r[fi] <= fault_clear_tag[3:0];
				fc_tag_v1_c_r[fi] <= fault_clear_tag[3:0];
				fc_tag_f0_b_r[fi] <= fault_clear_tag[4:0];
				fc_tag_f1_b_r[fi] <= fault_clear_tag[4:0];
			end
			sw_slot_nz_b <= {16{(w_slot != 6'd0)}};

			fc_en_r    <= fault_clear_en && (fault_clear_tag != 8'd0);
			fc_tag_r   <= fault_clear_tag;
			fc_tag_v_r <= fault_clear_tag;
			fc_en_r2   <= fc_en_r;
			fc_slot_r  <= fc_mv_8[fc_tag_v_hi_b] ? fc_map_d_8[fc_tag_r[7:5]] : 6'd0;

			sw_go_tv_r      <= {8{sw_go_r0}};
			sw_slot_nz_tv_r <= {8{sw_slot_nz_w1}};
			sw_go_sf_r      <= {8{sw_go_r1}};
			sw_slot_nz_sf_r <= {8{sw_slot_nz_w2}};
			fc_en_sf_r      <= {8{fc_en_r2 && (fc_slot_r != 6'd0)}};
			sw_go_ft_r      <= sw_go_r2;
			sw_slot_nz_ft_r <= sw_slot_nz_w3;
			ft_hit_en_r     <= sw_go_r2 && sw_slot_nz_w3;
			ft_clr_en_r     <= sw_go_r2 && (w_old != 6'd0) && (w_old != sw_slot_sw_r);
			sw_ft_en_r      <= {8{sw_go_r2 && sw_slot_nz_w3}};
			w_old_ft_r      <= w_old;
			sw_slot_ft0_r   <= sw_slot_v_r; sw_slot_ft1_r <= sw_slot_fc_r; sw_slot_ft2_r <= sw_slot_u_r;
			sw_td_tag_ft0_r <= sw_tag_r;  sw_td_tag_ft1_r <= sw_tag_r; sw_td_tag_ft2_r <= sw_tag_r;
			sw_td_sess_ft0_r <= sw_sess_id_r;
			for (fi = 0; fi < 8; fi = fi + 1) begin
				w_old_tv_r[fi]      <= w_old;
				sw_slot_tv_r[fi]    <= (fi < 4) ? sw_slot_v_r  : sw_slot_sw_r;
				sw_slot_sf_r[fi]    <= (fi < 4) ? sw_slot_u_r  : sw_slot_fc_r;
				fc_slot_sf_r[fi]    <= fc_slot_r;
			end
			for (fi = 0; fi < 4; fi = fi + 1) begin
				sw_td_tag_r[fi]     <= sw_tag_r;
				for (fj = 0; fj < 8; fj = fj + 1)
					sw_td_slot_lo_r[fi][fj] <= (((fi < 2) ? sw_slot_sw_r[2:0] : sw_slot_fc_r[2:0]) == fj[2:0]);
			end
			for (fi = 0; fi < 8; fi = fi + 1)
				for (fj = 0; fj < 4; fj = fj + 1)
					sw_td_bank_r[fi*4 + fj] <= (fi < 4 ? sw_go_r2 : sw_go_r1) && (fi < 4 ? sw_slot_nz_w1 : sw_slot_nz_w2) && (((fi < 4) ? sw_slot_v_r[5:3] : sw_slot_u_r[5:3]) == fi[2:0]);
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			for (fb_i = 0; fb_i < 8; fb_i = fb_i + 1) begin
				map_v_b[fb_i]   <= 32'd0;
				map_flt_b[fb_i] <= 32'd0;
			end
			slot_faulted <= 64'd0;
			tag_v <= 64'd0;
			n_slots <= 7'd0;
		end else begin
			for (fb_i = 0; fb_i < 8; fb_i = fb_i + 1) begin : g_map_upd
				reg [3:0] sw_qv, sw_qf, fc_qv, fc_qf;
				reg [7:0] sw_cv0, sw_cv1, sw_cf0, sw_cf1, fc_cv0, fc_cv1, fc_cf0, fc_cf1;
				for (fr_i = 0; fr_i < 4; fr_i = fr_i + 1) begin
					sw_qv[fr_i] = (fr_i < 2 ? sw_bank_v0_r[fb_i] : sw_bank_v1_r[fb_i]) && (fr_i < 2 ? (sw_tag_v0_b_r[fb_i][4:3] == fr_i[1:0]) : (sw_tag_v1_b_r[fb_i][4:3] == fr_i[1:0]));
					sw_qf[fr_i] = (fr_i < 2 ? sw_bank_f0_r[fb_i] : sw_bank_f1_r[fb_i]) && (fr_i < 2 ? (sw_tag_f0_b_r[fb_i][4:3] == fr_i[1:0]) : (sw_tag_f1_b_r[fb_i][4:3] == fr_i[1:0]));
					fc_qv[fr_i] = (fr_i < 2 ? fc_bank_v0_r[fb_i] : fc_bank_v1_r[fb_i]) && (fr_i < 2 ? (fc_tag_v0_b_r[fb_i][4:3] == fr_i[1:0]) : (fc_tag_v1_b_r[fb_i][4:3] == fr_i[1:0]));
					fc_qf[fr_i] = (fr_i < 2 ? fc_bank_f0_r[fb_i] : fc_bank_f1_r[fb_i]) && (fr_i < 2 ? (fc_tag_f0_b_r[fb_i][4:3] == fr_i[1:0]) : (fc_tag_f1_b_r[fb_i][4:3] == fr_i[1:0]));
				end
				for (fc_i = 0; fc_i < 8; fc_i = fc_i + 1) begin
					sw_cv0[fc_i] = (sw_tag_v0_b_r[fb_i][2:0] == fc_i[2:0]);
					sw_cv1[fc_i] = (sw_tag_v1_b_r[fb_i][2:0] == fc_i[2:0]);
					sw_cf0[fc_i] = (sw_tag_f0_b_r[fb_i][2:0] == fc_i[2:0]);
					sw_cf1[fc_i] = (sw_tag_f1_b_r[fb_i][2:0] == fc_i[2:0]);
					fc_cv0[fc_i] = (fc_tag_v0_b_r[fb_i][2:0] == fc_i[2:0]);
					fc_cv1[fc_i] = (fc_tag_v1_b_r[fb_i][2:0] == fc_i[2:0]);
					fc_cf0[fc_i] = (fc_tag_f0_b_r[fb_i][2:0] == fc_i[2:0]);
					fc_cf1[fc_i] = (fc_tag_f1_b_r[fb_i][2:0] == fc_i[2:0]);
				end
				for (fr_i = 0; fr_i < 2; fr_i = fr_i + 1) begin
					for (fc_i = 0; fc_i < 8; fc_i = fc_i + 1) begin
						if (sw_qv[fr_i] && sw_cv0[fc_i])
							map_v_b[fb_i][fr_i*8 + fc_i] <= sw_slot_nz_b[fb_i*2];
						else if (fc_qv[fr_i] && fc_cv0[fc_i])
							map_v_b[fb_i][fr_i*8 + fc_i] <= 1'b0;

						if (sw_qf[fr_i] && sw_cf0[fc_i])
							map_flt_b[fb_i][fr_i*8 + fc_i] <= 1'b0;
						else if (fc_qf[fr_i] && fc_cf0[fc_i])
							map_flt_b[fb_i][fr_i*8 + fc_i] <= 1'b1;
					end
				end
				for (fr_i = 2; fr_i < 4; fr_i = fr_i + 1) begin
					for (fc_i = 0; fc_i < 8; fc_i = fc_i + 1) begin
						if (sw_qv[fr_i] && sw_cv1[fc_i])
							map_v_b[fb_i][fr_i*8 + fc_i] <= sw_slot_nz_b[fb_i*2 + 1];
						else if (fc_qv[fr_i] && fc_cv1[fc_i])
							map_v_b[fb_i][fr_i*8 + fc_i] <= 1'b0;

						if (sw_qf[fr_i] && sw_cf1[fc_i])
							map_flt_b[fb_i][fr_i*8 + fc_i] <= 1'b0;
						else if (fc_qf[fr_i] && fc_cf1[fc_i])
							map_flt_b[fb_i][fr_i*8 + fc_i] <= 1'b1;
					end
				end
			end
			for (fr_i = 0; fr_i < 8; fr_i = fr_i + 1) begin : g_sf_q
				for (fc_i = 0; fc_i < 8; fc_i = fc_i + 1) begin
					if (fc_en_sf_r[fr_i] && (fc_slot_sf_r[fr_i] == {fr_i[2:0], fc_i[2:0]}))
						slot_faulted[fr_i*8 + fc_i] <= 1'b1;
					if (sw_go_sf_r[fr_i] && sw_slot_nz_sf_r[fr_i] && (sw_slot_sf_r[fr_i] == {fr_i[2:0], fc_i[2:0]}))
						slot_faulted[fr_i*8 + fc_i] <= 1'b0;
					else if (sw_go_sf_r[fr_i] && (w_old_tv_r[fr_i] == {fr_i[2:0], fc_i[2:0]}) && (sw_slot_sf_r[fr_i] != {fr_i[2:0], fc_i[2:0]}))
						slot_faulted[fr_i*8 + fc_i] <= 1'b0;
				end
			end
			for (fr_i = 0; fr_i < 8; fr_i = fr_i + 1) begin : g_tv_q
				for (fc_i = 0; fc_i < 8; fc_i = fc_i + 1) begin
					if ((fr_i != 0 || fc_i != 0) && sw_go_tv_r[fr_i]) begin
						if (sw_slot_nz_tv_r[fr_i] && (sw_slot_tv_r[fr_i] == {fr_i[2:0], fc_i[2:0]}))
							tag_v[fr_i*8 + fc_i] <= 1'b1;
						else if ((w_old_tv_r[fr_i] == {fr_i[2:0], fc_i[2:0]}) && (sw_slot_tv_r[fr_i] != {fr_i[2:0], fc_i[2:0]}))
							tag_v[fr_i*8 + fc_i] <= 1'b0;
					end
				end
			end
			if (sw_go_r && ns_upd)
				n_slots <= n_slots_n;
		end
	end

	always @(posedge clk) begin
		for (fb_i = 0; fb_i < 8; fb_i = fb_i + 1) begin
			for (fc_i = 0; fc_i < 8; fc_i = fc_i + 1) begin
				if (sw_td_bank_r[fb_i*4 + (fc_i >> 1)] && sw_td_slot_lo_r[fb_i >> 1][fc_i])
					tag_d[fb_i*8 + fc_i] <= sw_td_tag_r[fb_i >> 1];
			end
		end
		if (ft_hit_en_r)
			sess_id_d[sw_slot_ft0_r] <= sw_td_sess_ft0_r;
	end

	/* Pipelined v_tag -> v_slot (2 stages: 8x32x6b SRAM + 8:1 mux, depth <= 11, port_fo <= 8). */
	wire [7:0] v_mv_8;
	generate
		for (gsi = 0; gsi < 8; gsi = gsi + 1) begin : g_prot_vmv
			assign v_mv_8[gsi] = v_tag_q1_s_r[gsi] ?
				map_v_b[gsi][{1'b1, v_tag_q1_1_b[gsi]}] :
				map_v_b[gsi][{1'b0, v_tag_q1_0_b[gsi]}];
		end
	endgenerate
	reg [5:0] v_slot_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			for (fi_b = 0; fi_b < 8; fi_b = fi_b + 1) begin
				v_tag_q1_0_b[fi_b] <= 4'd0;
				v_tag_q1_1_b[fi_b] <= 4'd0;
			end
			v_tag_q1_s_r <= 8'd0;
			v_tag_q1_hi_b <= 3'd0;
			v_tag_q1_b_d <= 3'd0;
			v_slot_r <= 6'd0;
		end else begin
			for (fi_b = 0; fi_b < 8; fi_b = fi_b + 1) begin
				v_tag_q1_0_b[fi_b] <= v_tag[3:0];
				v_tag_q1_1_b[fi_b] <= v_tag[3:0];
			end
			v_tag_q1_s_r <= {8{v_tag[4]}};
			v_tag_q1_hi_b <= v_tag[7:5];
			v_tag_q1_b_d <= v_tag[7:5];
			v_slot_r <= v_mv_8[v_tag_q1_hi_b] ? v_map_d_8[v_tag_q1_b_d] : 6'd0;
		end
	end
	assign v_slot = v_slot_r;

	/* ------------------------------------------- the µop's slot (2-stage lookup + registered active/ok) */

	reg [7:0] u_tag_q1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [7:0] u_tag_q1_a, u_tag_q1_b;
	reg u_fw_q1, u_tag_nz_q1, u_fw_flt_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg u_fw_q1_a, u_fw_q1_b_eq;
	reg [6:0] u_side_q1;
	(* keep = "true", equivalent_register_removal = "no" *) reg [6:0] u_side_q1_a, u_side_q1_b;
	reg [5:0] cur_slot_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] cur_slot_tgt_r, cur_slot_tgt2_r, cur_slot_tgt3_r;
	reg u_fchk_r, u_active_r;
	reg u_req_q;
	reg u_in_stable_1, u_in_stable_2;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] u_in_stable_2_b;

	wire [7:0] u_mf_8;
	generate
		for (gsi = 0; gsi < 8; gsi = gsi + 1) begin : g_prot_umf
			assign u_mf_8[gsi] = u_tag_q1_f_s_r[gsi] ?
				map_flt_b[gsi][{1'b1, u_tag_q1_f1_b[gsi]}] :
				map_flt_b[gsi][{1'b0, u_tag_q1_f0_b[gsi]}];
		end
	endgenerate
	wire u_in_clr_w = !slot_wr && !sw_go_r && !fault_clear_en && !fc_en_r;
	wire u_in_eq_0 = (u_tag == u_tag_q1)   && (u_fw == u_fw_q1)      && (u_side == u_side_q1)   && u_in_clr_w;
	wire u_in_eq_1 = (u_tag == u_tag_q1_a) && (u_fw == u_fw_q1_a)    && (u_side == u_side_q1_a) && u_in_clr_w;
	wire u_in_eq_2 = (u_tag == u_tag_q1_b) && (u_fw == u_fw_q1_b_eq) && (u_side == u_side_q1_b) && u_in_clr_w;
	wire u_tag_flt_w = u_tag_nz_q1 && u_mf_8[u_tag_q1_f_hi_b];
	wire u_fw_flt_w = (u_side_q1[5:0] != 6'd0) ? u_fw_flt_r : u_tag_flt_w;

`ifdef MUT_CPPROT_FCHK
	assign f_chk = 1'b0;
`else
	assign f_chk = u_fchk_r;
`endif
	assign f_slot = cur_slot_r;
	assign u_active = u_active_r;

	/* ------------------------------------------- the switch */

	localparam [2:0] S_IDLE = 3'd0;
	localparam [2:0] S_DRAIN = 3'd1;
	localparam [2:0] S_INV = 3'd2;
	localparam [2:0] S_SCRUB = 3'd3;
	localparam [2:0] S_SWAIT = 3'd4;
	localparam [1:0] R_NONE = 2'd0;
	localparam [1:0] R_SLOT = 2'd1;
	localparam [1:0] R_MIXED = 2'd2;

	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] st, st_a, st_b, st_c;
	reg known;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] known_b;
	reg [5:0] tgt;
	(* keep = "true", equivalent_register_removal = "no" *) reg [5:0] tgt_m0_r, tgt_m1_r, tgt_sw_r, tgt_st_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] tgt_b_r [0:15];
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] tgt_hi_r [0:1];
	(* keep = "true", equivalent_register_removal = "no" *) reg [2:0] tgt_tv_r [0:3];
	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] tgt_tv_hi_r;
	reg [7:0] tgt_bank_d_r [0:7];
	reg tgt_v_r;
	reg [1:0] r_kind;
	reg [5:0] r_slot;
	reg [1:0] sw_cnt;
	(* keep = "true", equivalent_register_removal = "no" *) reg [1:0] sw_cnt_a, sw_cnt_b, sw_cnt_c;
	wire [1:0] sw_cnt_n;	/* sw_cnt + 1 */
	wire sw_co;

	am_add #(.W(2)) sw_add (.a(sw_cnt), .b(2'd0), .ci(1'b1), .s(sw_cnt_n), .co(sw_co));

	wire [7:0] sgt_cmp_8, pug_a_cmp_8, pug_b_cmp_8, rsg_cmp_8, pug_sw_cmp_8;
	generate
		for (gsi = 0; gsi < 8; gsi = gsi + 1) begin : g_prot_cmp8
			assign sgt_cmp_8[gsi]    = (sw_map_d_8[gsi] == tgt_sw_r);
			assign pug_a_cmp_8[gsi]  = (sw_map_d_8[gsi] == prot_unit_m0_r);
			assign pug_b_cmp_8[gsi]  = (sw_map_d_8[gsi] == prot_unit_m1_r);
			assign pug_sw_cmp_8[gsi] = (sw_map_d_8[gsi] == prot_unit_sw_r);
			assign rsg_cmp_8[gsi]    = (sw_map_d_8[gsi] == r_slot_m0_r);
		end
	endgenerate
	wire sgt_v_w    = (tgt_sw_r != 6'd0) && (tgt_sw_r != sw_slot_sw1_r);
	wire pug_a_v_w  = (prot_unit_m0_r != 6'd0) && (prot_unit_m0_r != sw_slot_sw0_r);
	wire pug_b_v_w  = (prot_unit_m1_r != 6'd0) && (prot_unit_m1_r != sw_slot_sw1_r);
	wire pug_sw_v_w = (prot_unit_sw_r != 6'd0) && (prot_unit_sw_r != sw_slot_sw0_r);
	wire rsg_v_w    = (r_slot_m0_r != 6'd0) && (r_slot_m0_r != sw_slot_sw2_r);
	wire slot_gone_tgt = sw_go_r1 && sw_mv_w2 && sgt_v_w && sgt_cmp_8[sw_tag_hi_b5];
	wire pu_gone       = sw_go_r0 && sw_mv_w3 && pug_sw_v_w && pug_sw_cmp_8[sw_tag_hi_b2];
	wire pu_gone_a     = sw_go_r0 && sw_mv_w1 && pug_a_v_w && pug_a_cmp_8[sw_tag_hi_b2];
	wire pu_gone_k     = sw_go_r0 && sw_mv_w2 && pug_a_v_w && pug_a_cmp_8[sw_tag_hi_b1];
	wire pu_gone_b     = sw_go_r0 && sw_mv_w3 && pug_b_v_w && pug_b_cmp_8[sw_tag_hi_b3];
	wire rs_gone       = (r_kind == R_SLOT) && sw_go_r2 && sw_mv_w4 && rsg_v_w && rsg_cmp_8[sw_tag_hi_b4];
	wire [7:0] tgt_bank_mux_w = {
		tgt_bank_d_r[tgt_hi_r[1]][7:4],
		tgt_bank_d_r[tgt_hi_r[0]][3:0]
	};
	wire ut_r1_hit_w = sw_go_r1 && sw_slot_nz_w3 && (sw_slot_r == tgt_sw_r);
	wire ut_ft_hit_w = sw_go_ft_r && sw_slot_nz_ft_r && (sw_slot_ft0_r == tgt_sw_r);
	wire ut_ft_clr_w = sw_go_ft_r && (w_old_ft_r != 6'd0) && (w_old_ft_r != sw_slot_ft0_r) && (w_old_ft_r == tgt_sw_r);
	wire ut_zero_w   = !ut_r1_hit_w && !ut_ft_hit_w && (ut_ft_clr_w || !tgt_v_r);
	wire [7:0] ut_bind_core_w = ut_r1_hit_w ? sw_tag_r :
		(ut_ft_hit_w ? sw_td_tag_ft0_r : (ut_zero_w ? 8'd0 : tgt_bank_mux_w));
	wire [15:0] ut_sess_core_w = ut_r1_hit_w ? sw_sess_id_r :
		(ut_ft_hit_w ? sw_td_sess_ft0_r : (ut_zero_w ? 16'd0 : tgt_sess_r));
	wire scrub_need;
	wire stc_bind_w = (st_c == S_INV && !scrub_need) || (st_c == S_SWAIT && sw_cnt_c == 2'd2 && !scrub_busy);
	wire sw_r1_pu_w = sw_go_r1 && sw_slot_nz_w3 && (sw_slot_r == prot_unit_sw_r);
	wire [3:0] tgt_v_q_w = {
		tag_v[{2'd3, tgt_tv_hi_r[3], tgt_tv_r[3]}],
		tag_v[{2'd2, tgt_tv_hi_r[2], tgt_tv_r[2]}],
		tag_v[{2'd1, tgt_tv_hi_r[1], tgt_tv_r[1]}],
		tag_v[{2'd0, tgt_tv_hi_r[0], tgt_tv_r[0]}]
	};
	wire tgt_v_c = (tgt_st_r[5:4] == 2'd0) ? tgt_v_q_w[0] : (tgt_st_r[5:4] == 2'd1) ? tgt_v_q_w[1] : (tgt_st_r[5:4] == 2'd2) ? tgt_v_q_w[2] : tgt_v_q_w[3];

	wire need_slot_c = (cur_slot_r != prot_unit) || !known;
	wire u_lookup_rdy = u_req_q && u_in_stable_2;
	wire need = u_req[0] && u_lookup_rdy && need_slot_c;
	wire need_a = u_req[0] && u_in_stable_2_b[0] && ((cur_slot_r != prot_unit) || !known_b[0]);
	wire need_b = u_req[0] && u_in_stable_2_b[1] && ((cur_slot_tgt_r != prot_unit_m0_r) || !known_b[1]);
	wire need_c = u_req[0] && u_in_stable_2_b[2] && ((cur_slot_tgt2_r != prot_unit_m1_r) || !known_b[2]);
	wire need_d = u_req[0] && u_in_stable_2_b[3] && ((cur_slot_tgt_r != prot_unit_sw_r) || !known_b[3]);
	wire need_e = u_req[0] && u_in_stable_2_b[4] && ((cur_slot_tgt2_r != prot_unit) || !known_b[4]);
	wire need_f = u_req[0] && u_in_stable_2_b[5] && ((cur_slot_r != prot_unit_m0_r) || !known_b[5]);
	assign u_ok = st_idle_rep[0] && (!u_req[0] || (u_lookup_rdy && !need_slot_c));
	assign kick_ok = st_idle_rep[1] && prot_unit == 6'd0;
	assign wdt_tag = (!st_idle_rep[2] && wdt_tag_v_r) ? unit_tag_r : 8'd0;
`ifdef MUT_CPPROT_NOINV
	assign sw_inv = 1'b0;
`else
	assign sw_inv = st == S_INV;
`endif
	assign scrub = st == S_SCRUB;
`ifdef MUT_CPPROT_NOSCRUB
	assign scrub_need = 1'b0;
`else
	assign scrub_need = tgt_st_r != 6'd0 && r_kind != R_NONE && !(r_kind == R_SLOT && r_slot == tgt_st_r);
`endif
`ifdef MUT_CPPROT_NODRAIN
	wire drained = 1'b1;
`else
	wire drained = drain_ok;
`endif
`ifdef MUT_CPPROT_RESID0
	localparam [1:0] R_RESET = R_NONE;
`else
	localparam [1:0] R_RESET = R_MIXED;
`endif
`ifdef MUT_CPPROT_CLOSEKEEP
	wire gone = 1'b0;
`else
	wire gone = slot_gone;
`endif
	wire rk_trig_yes_w = (u_req[1] && u_lookup_rdy) || su_kick;
	wire rk_trig_no_w  = su_kick && !(u_req[0] && u_lookup_rdy);
	wire rk_trig_w     = (st == S_IDLE) && (need_slot_c ? rk_trig_no_w : rk_trig_yes_w);
	wire rk_rslot_neq_pu_w = (r_slot != prot_unit);

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			u_tag_q1 <= 8'd0;
			u_tag_q1_a <= 8'd0; u_tag_q1_b <= 8'd0;
			for (fi_c = 0; fi_c < 8; fi_c = fi_c + 1) begin
				u_tag_q1_f0_b[fi_c] <= 4'd0; u_tag_q1_f1_b[fi_c] <= 4'd0;
			end
			u_mv_q0_r <= 8'd0; u_mv_q1_r <= 8'd0;
			u_tag_q1_f_s_r <= 8'd0;
			u_tag_q1_v_hi0_b <= 3'd0; u_tag_q1_v_hi1_b <= 3'd0; u_tag_q1_v_hi2_b <= 3'd0; u_tag_q1_v_hi3_b <= 3'd0;
			u_tag_q1_v_d_hi0_b <= 3'd0; u_tag_q1_v_d_hi1_b <= 3'd0; u_tag_q1_v_d_hi2_b <= 3'd0; u_tag_q1_v_d_hi3_b <= 3'd0;
			u_tag_q1_f_hi_b <= 3'd0;
			u_fw_q1 <= 1'b0;
			u_fw_q1_a <= 1'b0; u_fw_q1_b_eq <= 1'b0;
			u_fw_q1_b <= 5'd0;
			u_tag_nz_q1 <= 1'b0;
			u_fw_flt_r <= 1'b0;
			u_side_q1 <= 7'd0;
			u_side_q1_a <= 7'd0; u_side_q1_b <= 7'd0;
			cur_slot_r <= 6'd0;
			cur_slot_tgt_r <= 6'd0;
			cur_slot_tgt2_r <= 6'd0;
			cur_slot_tgt3_r <= 6'd0;
			u_fchk_r <= 1'b0;
			u_active_r <= 1'b1;
			u_req_q <= 1'b0;
			u_in_stable_1 <= 1'b0;
			u_in_stable_2 <= 1'b0;
			u_in_stable_2_b <= 6'd0;
			st <= S_IDLE;
			st_a <= S_IDLE; st_b <= S_IDLE; st_c <= S_IDLE;
			st_idle_rep <= 4'hF;
			known <= 1'b0;
			known_b <= 6'd0;
			prot_unit <= 6'd0;
			prot_unit_m0_r <= 6'd0; prot_unit_m1_r <= 6'd0; prot_unit_sw_r <= 6'd0;
			unit_tag_r <= 8'd0;
			unit_sess_r <= 16'd0;
			tgt_sess_r <= 16'd0;
			unit_tag_v_r <= 1'b0;
			wdt_tag_v_r <= 1'b0;
			tgt <= 6'd0;
			tgt_m0_r <= 6'd0; tgt_m1_r <= 6'd0; tgt_sw_r <= 6'd0; tgt_st_r <= 6'd0;
			for (fi_c = 0; fi_c < 16; fi_c = fi_c + 1) tgt_b_r[fi_c] <= 3'd0;
			tgt_hi_r[0] <= 3'd0; tgt_hi_r[1] <= 3'd0;
			for (fi_c = 0; fi_c < 4; fi_c = fi_c + 1) tgt_tv_r[fi_c] <= 3'd0;
			tgt_tv_hi_r <= 4'd0;
			for (fi_c = 0; fi_c < 8; fi_c = fi_c + 1) tgt_bank_d_r[fi_c] <= 8'd0;
			tgt_v_r <= 1'b0;
			r_kind <= R_RESET;
			r_slot <= 6'd0;
			r_slot_m0_r <= 6'd0; r_slot_m1_r <= 6'd0;
			sw_cnt <= 2'd0;
			sw_cnt_a <= 2'd0; sw_cnt_b <= 2'd0; sw_cnt_c <= 2'd0;
		end else begin
			u_tag_q1 <= u_tag;
			u_tag_q1_a <= u_tag; u_tag_q1_b <= u_tag;
			for (fi_c = 0; fi_c < 8; fi_c = fi_c + 1) begin
				u_tag_q1_f0_b[fi_c] <= u_tag[3:0]; u_tag_q1_f1_b[fi_c] <= u_tag[3:0];
			end
			u_mv_q0_r <= u_mv_cur_8; u_mv_q1_r <= u_mv_cur_8;
			u_tag_q1_f_s_r <= {8{u_tag[4]}};
			u_tag_q1_v_hi0_b <= u_tag[7:5]; u_tag_q1_v_hi1_b <= u_tag[7:5]; u_tag_q1_v_hi2_b <= u_tag[7:5]; u_tag_q1_v_hi3_b <= u_tag[7:5];
			u_tag_q1_v_d_hi0_b <= u_tag[7:5]; u_tag_q1_v_d_hi1_b <= u_tag[7:5]; u_tag_q1_v_d_hi2_b <= u_tag[7:5]; u_tag_q1_v_d_hi3_b <= u_tag[7:5];
			u_tag_q1_f_hi_b <= u_tag[7:5];
			u_fw_q1 <= u_fw;
			u_fw_q1_a <= u_fw; u_fw_q1_b_eq <= u_fw;
			u_fw_q1_b <= {5{u_fw}};
			u_tag_nz_q1 <= (u_tag != 8'd0);
			u_fw_flt_r <= !u_side[6] && (u_side[5:0] != 6'd0 ? slot_faulted[u_side[5:0]] : 1'b0);
			u_side_q1 <= u_side;
			u_side_q1_a <= u_side; u_side_q1_b <= u_side;
			cur_slot_r      <= u_fw_q1_b[0] ? u_side_q1[5:0] : (u_mv_q0_r[u_tag_q1_v_hi0_b] ? u_map_d_8[u_tag_q1_v_d_hi0_b] : 6'd0);
			cur_slot_tgt_r  <= u_fw_q1_b[1] ? u_side_q1[5:0] : (u_mv_q1_r[u_tag_q1_v_hi1_b] ? u_map_d_8[u_tag_q1_v_d_hi1_b] : 6'd0);
			cur_slot_tgt2_r <= u_fw_q1_b[2] ? u_side_q1[5:0] : (u_mv_q1_r[u_tag_q1_v_hi2_b] ? u_map_d_8[u_tag_q1_v_d_hi2_b] : 6'd0);
			cur_slot_tgt3_r <= u_fw_q1_b[4] ? u_side_q1[5:0] : (u_mv_q1_r[u_tag_q1_v_hi3_b] ? u_map_d_8[u_tag_q1_v_d_hi3_b] : 6'd0);
			u_fchk_r <= u_fw_q1_b[3] && !u_side_q1[6] && (u_side_q1[5:0] != 6'd0);
			u_active_r <= !(u_fw_q1_b[3] ? u_fw_flt_w : u_tag_flt_w);
			u_req_q <= u_req[0];
			u_in_stable_1 <= u_in_eq_0;
			u_in_stable_2 <= u_in_stable_1 && u_in_eq_1 && st_idle_rep[3];
			u_in_stable_2_b[2:0] <= {3{u_in_stable_1 && u_in_eq_1 && st_idle_rep[3]}};
			u_in_stable_2_b[5:3] <= {3{u_in_stable_1 && u_in_eq_2 && st_idle_rep[3]}};

			if (st_a == S_IDLE && need_a) begin
				tgt <= cur_slot_tgt_r;
				tgt_m0_r <= cur_slot_tgt_r;
			end
			if (st_a == S_IDLE && need_b) begin
				tgt_st_r <= cur_slot_tgt_r;
				tgt_m1_r <= cur_slot_tgt2_r;
			end
			if (st_b == S_IDLE && need_c) begin
				tgt_sw_r <= cur_slot_tgt2_r;
				tgt_hi_r[0] <= cur_slot_tgt_r[5:3];
				tgt_hi_r[1] <= cur_slot_tgt2_r[5:3];
			end
			if (st_b == S_IDLE && need_d) begin
				for (fi_c = 0; fi_c < 4; fi_c = fi_c + 1) tgt_b_r[fi_c] <= cur_slot_tgt_r[2:0];
			end
			if (st_c == S_IDLE && need_d) begin
				for (fi_c = 4; fi_c < 8; fi_c = fi_c + 1) tgt_b_r[fi_c] <= cur_slot_tgt_r[2:0];
			end
			if (st_b == S_IDLE && need_e) begin
				for (fi_c = 8; fi_c < 12; fi_c = fi_c + 1) tgt_b_r[fi_c] <= cur_slot_tgt2_r[2:0];
			end
			if (st_c == S_IDLE && need_e) begin
				for (fi_c = 12; fi_c < 16; fi_c = fi_c + 1) tgt_b_r[fi_c] <= cur_slot_tgt2_r[2:0];
			end
			if (st_c == S_IDLE && need_f) begin
				for (fi_c = 0; fi_c < 4; fi_c = fi_c + 1) tgt_tv_r[fi_c] <= cur_slot_tgt3_r[2:0];
				tgt_tv_hi_r <= {4{cur_slot_tgt3_r[3]}};
			end

			case (st)
			S_IDLE:
				if (need) begin
					st <= S_DRAIN;
					st_a <= S_DRAIN; st_b <= S_DRAIN; st_c <= S_DRAIN;
					st_idle_rep <= 4'd0;
				end else if (rk_trig_w) begin
					/* The shader units get prot_unit's data. */
					if (r_kind == R_NONE) begin
						r_slot <= prot_unit;
						r_slot_m0_r <= prot_unit;
						r_slot_m1_r <= prot_unit;
					end
				end
			S_DRAIN:
				if (drained) begin
					st <= S_INV;
					st_a <= S_INV; st_b <= S_INV; st_c <= S_INV;
				end
			S_INV: begin
				st <= scrub_need ? S_SCRUB : S_IDLE;
				st_a <= scrub_need ? S_SCRUB : S_IDLE;
				st_b <= scrub_need ? S_SCRUB : S_IDLE;
				st_c <= scrub_need ? S_SCRUB : S_IDLE;
				st_idle_rep <= {4{!scrub_need}};
			end
			S_SCRUB: begin
				sw_cnt <= 2'd0;
				sw_cnt_a <= 2'd0; sw_cnt_b <= 2'd0; sw_cnt_c <= 2'd0;
				st <= S_SWAIT;
				st_a <= S_SWAIT; st_b <= S_SWAIT; st_c <= S_SWAIT;
			end
			default:	/* S_SWAIT: the SUs' busy rises after scrub, then falls */
				if (sw_cnt != 2'd2) begin
					sw_cnt <= sw_cnt_n;
					sw_cnt_a <= sw_cnt_n; sw_cnt_b <= sw_cnt_n; sw_cnt_c <= sw_cnt_n;
				end else if (!scrub_busy) begin
					st <= S_IDLE;
					st_a <= S_IDLE; st_b <= S_IDLE; st_c <= S_IDLE;
					st_idle_rep <= 4'hF;
				end
			endcase
			if (rs_gone)
				r_kind <= R_MIXED;
			else if (st == S_SWAIT && sw_cnt == 2'd2 && !scrub_busy)
				r_kind <= R_NONE;
			else if (rk_trig_w) begin
				if (r_kind == R_NONE)
					r_kind <= R_SLOT;
				else if (r_kind == R_SLOT && rk_rslot_neq_pu_w)
					r_kind <= R_MIXED;
			end
			for (fi_c = 0; fi_c < 8; fi_c = fi_c + 1) begin
				if (sw_ft_en_r[fi_c] && (sw_slot_ft1_r == {fi_c[2:0], tgt_b_r[fi_c*2]}))
					tgt_bank_d_r[fi_c][3:0] <= sw_td_tag_ft1_r[3:0];
				else
					tgt_bank_d_r[fi_c][3:0] <= tag_d[{fi_c[2:0], tgt_b_r[fi_c*2]}][3:0];
				if (sw_ft_en_r[fi_c] && (sw_slot_ft2_r == {fi_c[2:0], tgt_b_r[fi_c*2 + 1]}))
					tgt_bank_d_r[fi_c][7:4] <= sw_td_tag_ft2_r[7:4];
				else
					tgt_bank_d_r[fi_c][7:4] <= tag_d[{fi_c[2:0], tgt_b_r[fi_c*2 + 1]}][7:4];
			end
			tgt_v_r <= (sw_go_ft_r && sw_slot_nz_ft_r && (sw_slot_ft0_r == tgt_sw_r)) ? 1'b1 :
			           (sw_go_ft_r && (w_old_ft_r != 6'd0) && (w_old_ft_r != sw_slot_ft0_r) && (w_old_ft_r == tgt_sw_r)) ? 1'b0 : tgt_v_c;
			tgt_sess_r <= (ft_hit_en_r && (sw_slot_ft0_r == tgt_sw_r)) ? sw_td_sess_ft0_r : sess_id_d[tgt_sw_r];
			if (st_a == S_INV && !scrub_need || st_a == S_SWAIT && sw_cnt_a == 2'd2 && !scrub_busy) begin
				prot_unit <= tgt_st_r;
				prot_unit_m0_r <= tgt_st_r;
				known <= 1'b1;
				known_b <= 6'h3F;
			end
			if (st_b == S_INV && !scrub_need || st_b == S_SWAIT && sw_cnt_b == 2'd2 && !scrub_busy) begin
				prot_unit_m1_r <= tgt_st_r;
				prot_unit_sw_r <= tgt_st_r;
			end
			if (stc_bind_w) begin
				unit_tag_r  <= ut_bind_core_w;
				unit_sess_r <= ut_sess_core_w;
			end else if (sw_r1_pu_w) begin
				unit_tag_r  <= sw_tag_r;
				unit_sess_r <= sw_sess_id_r;
			end

			if (pu_gone) begin
				unit_tag_v_r <= 1'b0;
				wdt_tag_v_r  <= 1'b0;
			end else if (stc_bind_w) begin
				unit_tag_v_r <= !slot_gone_tgt;
				wdt_tag_v_r  <= !slot_gone_tgt;
			end else if (sw_r1_pu_w) begin
				unit_tag_v_r <= 1'b1;
				wdt_tag_v_r  <= 1'b1;
			end
			/* A slot's session ended: its data and its prot_unit are not its successor's. */
`ifndef MUT_CPPROT_CLOSEKEEP
			if (pu_gone_a) begin
				prot_unit <= 6'd0;
				prot_unit_m0_r <= 6'd0;
			end
			if (pu_gone_k) begin
				known <= 1'b0;
				known_b <= 6'd0;
			end
			if (pu_gone_b) begin
				prot_unit_m1_r <= 6'd0;
				prot_unit_sw_r <= 6'd0;
			end
`endif
		end
	end

	/* ------------------------------------------- registers */

	wire [GW-1:0] g0 = aperture_base[ADDR_W-1:12];
	/*
	 * The table's bytes for the aperture: one byte a 4 KiB granule of
	 * [g0, g1), g1 the limit rounded up, rounded up to 4 KiB (pipelined
	 * in 3 stages so each stage stays <= 12 cmos3 gates and 0 feedthroughs).
	 */
	wire [GW:0] g1_w;
	wire [GW:0] g_span_w;
	wire [ADDR_W-24:0] tgran_hi;
	wire lim_co, span_bo, tg_co;

	am_add #(.W(GW + 1)) lim_add (
		.a({1'b0, aperture_limit[ADDR_W-1:12]}), .b({(GW+1){1'b0}}), .ci(|aperture_limit[11:0]),
		.s(g1_w), .co(lim_co)
	);
	reg [GW-1:0] g0_r;
	reg [GW:0] g1_r;
	reg [GW:0] g_span_r;
	reg [ADDR_W-1:0] tbytes_r;

	am_sub #(.W(GW + 1)) span_sub (.a(g1_r), .b({1'b0, g0_r}), .bi(1'b0), .d(g_span_w), .bo(span_bo));
	am_add #(.W(ADDR_W - 23)) tg_add (
		.a(g_span_r[GW:12]), .b({(ADDR_W-23){1'b0}}), .ci(|g_span_r[11:0]),
		.s(tgran_hi), .co(tg_co)
	);

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			g0_r <= {GW{1'b0}};
			g1_r <= {(GW+1){1'b0}};
			g_span_r <= {(GW+1){1'b0}};
			tbytes_r <= {ADDR_W{1'b0}};
		end else begin
			g0_r <= g0;
			g1_r <= g1_w;
			g_span_r <= g_span_w;
			tbytes_r <= {{11{1'b0}}, tgran_hi, 12'd0};
		end
	end
	wire [63:0] sb_wdata64 = {32'd0, sb_wdata};
	localparam [63:0] ADDR_MASK = {{(64-ADDR_W){1'b0}}, {ADDR_W{1'b1}}};
	reg [19:0] tbase_lo_r;
	reg [31:0] tbase_hi_r;
	reg [31:0] tbase_hi_live_r;
	reg prot_en_r;

	wire any_sess_open_w = (|tag_v[63:1]) || (n_slots != 7'd0);
	assign any_sess_open = any_sess_open_w;

	wire [63:0] tbase_full_w = prot_en_r ? {tbase_hi_live_r, tbase_lo_r, 12'd0} : 64'd0;
	assign tbase = tbase_full_w[ADDR_W-1:0];

	wire [19:0] tbase_lo_next =
		((tbase_lo_r & ~hcr_wmask[31:12]) | (hcr_wdata[31:12] & hcr_wmask[31:12])) &
		ADDR_MASK[31:12];
	wire [31:0] tbase_hi_next =
		((tbase_hi_r & ~hcr_wmask) | (hcr_wdata & hcr_wmask)) &
		ADDR_MASK[63:32];

	wire [63:0] tbase_ext = {{(64-ADDR_W){1'b0}}, tbase};
	wire [63:0] tbytes_ext = {{(64-ADDR_W){1'b0}}, tbytes_r};
	wire [63:0] g0_ext = {{(64-GW){1'b0}}, g0_r};
	wire [63:0] g1_ext = {{(63-GW){1'b0}}, g1_r};

	reg inv_p, gw_p;
	(* keep = "true", equivalent_register_removal = "no" *) reg sw_go_tb0_r, sw_go_tb1_r;
	reg [31:0] gbase;
	reg [32:0] glimit;
	reg [9:0] gctl;

	wire prot_tbl_wr_ok0 = hcr_we && cp_idle && !any_sess_open_w && !sw_go_tb0_r;
	wire prot_tbl_wr_ok1 = hcr_we && cp_idle && !any_sess_open_w && !sw_go_tb1_r;

	/* Table address registers survive CTRL.RESET (por_rst_n only); HI latches live on LO write. */
	always @(posedge clk or negedge por_rst_n) begin
		if (!por_rst_n) begin
			tbase_lo_r      <= 20'd0;
			tbase_hi_r      <= 32'd0;
			tbase_hi_live_r <= 32'd0;
		end else begin
			if (prot_tbl_wr_ok1 && hcr_widx == I_TABLE_HI)
				tbase_hi_r <= tbase_hi_next;
			if (prot_tbl_wr_ok0 && hcr_widx == I_TABLE_LO) begin
				tbase_lo_r      <= tbase_lo_next;
				tbase_hi_live_r <= tbase_hi_r;
			end
		end
	end

	assign inv_valid = inv_p;
	assign gw_valid = gw_p;
	assign gw_data = {glimit, gbase, gctl[2], gctl[1], gctl[9:4], gctl[0]};

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			prot_en_r <= 1'b0;
			sw_go_tb0_r <= 1'b0;
			sw_go_tb1_r <= 1'b0;
			inv_p <= 1'b0;
			inv_g <= {GW{1'b0}};
			inv_n <= 32'd0;
			gw_p <= 1'b0;
			gw_idx <= {GIDX_W{1'b0}};
			gbase <= 32'd0;
			glimit <= 33'd0;
			gctl <= 10'd0;
		end else begin
			sw_go_tb0_r <= slot_wr;
			sw_go_tb1_r <= slot_wr;
			inv_p <= 1'b0;
			gw_p <= 1'b0;
			if (prot_tbl_wr_ok0 && hcr_widx == I_TABLE_LO && hcr_wmask[0])
				prot_en_r <= hcr_wdata[0];
			if (sb_we) begin
				case (sb_idx)
				W_INV_G: inv_g <= sb_wdata64[GW-1:0];
				W_INV_N: begin
					inv_n <= sb_wdata;
					inv_p <= 1'b1;
				end
				W_GIDX: gw_idx <= sb_wdata[GIDX_W-1:0];
				W_GBASE: gbase <= sb_wdata;
				W_GLIMIT: glimit <= {1'b0, sb_wdata};
				W_GCTL: begin
					gctl <= {sb_wdata[13:8], 1'b0, sb_wdata[2:0]};
					gw_p <= 1'b1;
				end
				default: ;
				endcase
			end
		end
	end

	function [2:0] pop4;
		input [3:0] b;
		reg p01, p23, g01, g23;
		begin
			p01 = b[0] ^ b[1];
			p23 = b[2] ^ b[3];
			g01 = b[0] & b[1];
			g23 = b[2] & b[3];
			pop4[0] = p01 ^ p23;
			pop4[1] = (g01 ^ g23) | (p01 & p23);
			pop4[2] = g01 & g23;
		end
	endfunction

	wire [63:0] active_slot_vec = {tag_v[63:1] & ~slot_faulted[63:1], 1'b0};
	wire [3:0] ac_s1 [0:7];
	reg  [3:0] ac_s1_r [0:7];
	wire [4:0] ac_s2 [0:3];
	reg  [4:0] ac_s2_r [0:3];
	wire [5:0] ac_s3 [0:1];
	reg  [5:0] ac_s3_r [0:1];
	wire [6:0] active_sess_cnt_w;
	reg  [6:0] active_sess_cnt_r;
	wire [7:0] ac_co1;
	wire [3:0] ac_co2;
	wire [1:0] ac_co3;
	wire ac_co4;
	genvar gac;
	generate
		for (gac = 0; gac < 8; gac = gac + 1) begin : g_ac1
			am_add #(.W(4)) u_ac1 (.a({1'b0, pop4(active_slot_vec[gac*8 +: 4])}),
				.b({1'b0, pop4(active_slot_vec[gac*8 + 4 +: 4])}), .ci(1'b0), .s(ac_s1[gac]), .co(ac_co1[gac]));
		end
		for (gac = 0; gac < 4; gac = gac + 1) begin : g_ac2
			am_add #(.W(5)) u_ac2 (.a({1'b0, ac_s1_r[2*gac]}), .b({1'b0, ac_s1_r[2*gac+1]}), .ci(1'b0), .s(ac_s2[gac]), .co(ac_co2[gac]));
		end
		for (gac = 0; gac < 2; gac = gac + 1) begin : g_ac3
			am_add #(.W(6)) u_ac3 (.a({1'b0, ac_s2_r[2*gac]}), .b({1'b0, ac_s2_r[2*gac+1]}), .ci(1'b0), .s(ac_s3[gac]), .co(ac_co3[gac]));
		end
	endgenerate
	am_add #(.W(7)) u_ac4 (.a({1'b0, ac_s3_r[0]}), .b({1'b0, ac_s3_r[1]}), .ci(1'b0), .s(active_sess_cnt_w), .co(ac_co4));

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			ac_s1_r[0] <= 4'd0; ac_s1_r[1] <= 4'd0; ac_s1_r[2] <= 4'd0; ac_s1_r[3] <= 4'd0;
			ac_s1_r[4] <= 4'd0; ac_s1_r[5] <= 4'd0; ac_s1_r[6] <= 4'd0; ac_s1_r[7] <= 4'd0;
			ac_s2_r[0] <= 5'd0; ac_s2_r[1] <= 5'd0;
			ac_s2_r[2] <= 5'd0; ac_s2_r[3] <= 5'd0;
			ac_s3_r[0] <= 6'd0; ac_s3_r[1] <= 6'd0;
			active_sess_cnt_r <= 7'd0;
		end else begin
			ac_s1_r[0] <= ac_s1[0]; ac_s1_r[1] <= ac_s1[1]; ac_s1_r[2] <= ac_s1[2]; ac_s1_r[3] <= ac_s1[3];
			ac_s1_r[4] <= ac_s1[4]; ac_s1_r[5] <= ac_s1[5]; ac_s1_r[6] <= ac_s1[6]; ac_s1_r[7] <= ac_s1[7];
			ac_s2_r[0] <= ac_s2[0]; ac_s2_r[1] <= ac_s2[1];
			ac_s2_r[2] <= ac_s2[2]; ac_s2_r[3] <= ac_s2[3];
			ac_s3_r[0] <= ac_s3[0]; ac_s3_r[1] <= ac_s3[1];
			active_sess_cnt_r <= active_sess_cnt_w;
		end
	end

	always @(*) begin
		hcr_rdata = 32'd0;
		case (hcr_ridx)
		HCR_IDX_SESSION_ACTIVE: hcr_rdata = {25'd0, active_sess_cnt_r};
		I_CAPS:     hcr_rdata = {GRANTS, 8'd12, SLOTS};
		I_TBYTES:   hcr_rdata = (|tbytes_ext[63:32]) ? 32'hFFFFFFFF : tbytes_ext[31:0];
		I_TABLE_LO: hcr_rdata = {tbase_lo_r, 11'd0, prot_en_r};
		I_TABLE_HI: hcr_rdata = tbase_hi_r;
		default: ;
		endcase
		sb_rdata = 32'd0;
		case (sb_idx)
		W_INFO: sb_rdata = {GRANTS, 2'd0, SLOTS[5:0], 4'd0, inv_pending, drain_ok, tbase != 0,
			1'b1};
		W_TBASE: sb_rdata = tbase_ext[31:0];
		W_TBASE_HI: sb_rdata = tbase_ext[63:32];
		W_G0: sb_rdata = g0_ext[31:0];
		W_G1: sb_rdata = g1_ext[31:0];
		W_G0_HI: sb_rdata = g0_ext[63:32];
		W_G1_HI: sb_rdata = g1_ext[63:32];
		default: ;
		endcase
	end

	wire unused_ok = &{1'b0, hcr_wdata, hcr_wmask[11:1], SLOTS[7:6], gctl[3], aperture_base[11:0],
		ns_inc_co, ns_dec_co, sw_co, lim_co, span_bo, tg_co, g_span_r[GW], sw_tag_hi_rep[7:6],
		w_old_raw2, w_old_raw3, w_old_raw4, w_old_raw5, ADDR_MASK[11:0], tbase_full_w[63:ADDR_W],
		sw_slot_nz_b[15:2], ac_co1, ac_co2, ac_co3, ac_co4,
		sb_wdata64[63:32]};
endmodule

`default_nettype wire
