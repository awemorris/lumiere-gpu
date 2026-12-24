/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_rop_hazard: Pixel Lock CAM and RAW Hazard Tracker for ROP pipeline.
 *
 * Tracks in-flight quad coordinates {RT[2:0], Y[15:1], X[15:1]} across the
 * ROP pipeline (Phase 003: MRT 8 attachments).
 * High-frequency 5nm ASIC implementation:
 * - Pure-LUT equality slices (0 CARRY4s, 3 LUT6 levels to o_grp_hit, 4 LUT6 levels to alloc_ready/valid).
 * - 2-level priority tree for empty slot selection (<= 3 LUT6 levels).
 * - Buffered write-enable trees to keep all net fanouts <= 16.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_rop_hazard #(
	parameter NUM_ENTRIES = 16,
	parameter TAG_W = 33	/* {RT[2:0], Y[15:1], X[15:1]} */
) (
	input wire clk,
	input wire rst_n,

	/* Allocation interface (pipeline issue stage) */
	input wire alloc_valid,
	output wire alloc_ready,	/* not full and no RAW hazard */
	input wire [TAG_W-1:0] alloc_tag,
	output reg [3:0] alloc_id,	/* allocated entry ID */
	output wire [2:0] o_grp_hit,	/* Level-3 group hit / full flags */

	/* Release interface (pipeline commit stage) */
	input wire release_valid,
	input wire [3:0] release_id
);
	reg [NUM_ENTRIES-1:0] valid;
	(* keep = "true", dont_touch = "true" *)
	reg [NUM_ENTRIES-1:0] valid_s1, valid_s2, valid_s3;
	reg [TAG_W-1:0] tag [0:NUM_ENTRIES-1];

	(* keep = "true", equivalent_register_removal = "no" *) reg [3:0] rst_n_rep;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			rst_n_rep <= 4'b0000;
		else
			rst_n_rep <= 4'b1111;
	end

	/* Buffer release_valid, release_id, and alloc_tag */
	wire [1:0] rel_v_buf;
	wire [3:0] rel_id_buf [0:1];
	wire [TAG_W-1:0] alloc_tag_buf [0:1];
	genvar gh;
	generate
	for (gh = 0; gh < 2; gh = gh + 1) begin : g_rel_buf
		assign rel_v_buf[gh] = release_valid;
		assign rel_id_buf[gh] = release_id;
		assign alloc_tag_buf[gh] = alloc_tag;
	end
	endgenerate

	(* keep = "true" *) wire [NUM_ENTRIES-1:0] hit_ent;
	(* keep = "true" *) wire [NUM_ENTRIES-1:0] empty;
	(* keep = "true" *) wire [NUM_ENTRIES-1:0] i_val_vec;
	genvar i, gs, gp;

	/* Balanced CAM compare + speculative valid-free tag write (gate_fo <= 16) */
	wire [3:0] rel_lo_w;
	wire [3:0] rel_hi_w;
	wire [15:0] rel_hit_w;
	wire [15:0] busy_s [0:3];
	wire [15:0] free_s [0:3];
	wire [7:0]  grp_p2_s [0:3];
	wire [3:0]  grp_busy_n_s [0:3];
	wire [15:0] hit_ent_n;
	genvar gc, gl;
	generate
	for (gl = 0; gl < 4; gl = gl + 1) begin : g_rel_dec
		assign rel_lo_w[gl] = (release_id[1:0] == gl[1:0]);
		assign rel_hi_w[gl] = release_valid && (release_id[3:2] == gl[1:0]);
	end
	for (gl = 0; gl < 16; gl = gl + 1) begin : g_rel_hit
		assign rel_hit_w[gl] = rel_lo_w[gl % 4] & rel_hi_w[gl / 4];
	end
	for (gc = 0; gc < 4; gc = gc + 1) begin : g_pri_cp
		for (gl = 0; gl < 16; gl = gl + 1) begin : g_bf
			wire vbit = (gc == 0) ? valid[gl] : (gc == 1) ? valid_s1[gl] : (gc == 2) ? valid_s2[gl] : valid_s3[gl];
			assign free_s[gc][gl] = !vbit || rel_hit_w[gl];
			assign busy_s[gc][gl] = !free_s[gc][gl];
		end
		for (gl = 0; gl < 4; gl = gl + 1) begin : g_gb
			assign grp_p2_s[gc][2*gl+0] = !(free_s[gc][4*gl+0] | free_s[gc][4*gl+1]);
			assign grp_p2_s[gc][2*gl+1] = !(free_s[gc][4*gl+2] | free_s[gc][4*gl+3]);
			assign grp_busy_n_s[gc][gl] = !(grp_p2_s[gc][2*gl+0] & grp_p2_s[gc][2*gl+1]);
		end
	end
	localparam integer H_EQ3_N = (TAG_W + 2) / 3;
	localparam integer H_EQ3_W = H_EQ3_N * 3;
	for (i = 0; i < NUM_ENTRIES; i = i + 1) begin : g_cam
		assign i_val_vec[i] = busy_s[0][i];
		assign empty[i]     = free_s[0][i];

		if (H_EQ3_N <= 15) begin : g_eq_tree
			wire [H_EQ3_W-1:0] tag_pad;
			wire [H_EQ3_W-1:0] atag_pad;
			if (H_EQ3_W == TAG_W) begin : g_peq
				assign tag_pad  = tag[i];
				assign atag_pad = alloc_tag;
			end else begin : g_pext
				assign tag_pad  = {{(H_EQ3_W-TAG_W){1'b0}}, tag[i]};
				assign atag_pad = {{(H_EQ3_W-TAG_W){1'b0}}, alloc_tag};
			end
			wire [H_EQ3_W-1:0] neq_bit = tag_pad ^ atag_pad;
			wire [14:0] eq3;
			for (gs = 0; gs < 15; gs = gs + 1) begin : g_eq3
				if (gs < H_EQ3_N) begin : g_b
					assign eq3[gs] = !(neq_bit[3*gs] | neq_bit[3*gs+1] | neq_bit[3*gs+2]);
				end else begin : g_c
					assign eq3[gs] = 1'b1;
				end
			end
			wire [4:0] eq9_n;
			assign eq9_n[0] = !(eq3[0]  & eq3[1]  & eq3[2]);
			assign eq9_n[1] = !(eq3[3]  & eq3[4]  & eq3[5]);
			assign eq9_n[2] = !(eq3[6]  & eq3[7]  & eq3[8]);
			assign eq9_n[3] = !(eq3[9]  & eq3[10] & eq3[11]);
			assign eq9_n[4] = !(eq3[12] & eq3[13] & eq3[14]);
			wire eq_g0 = !(eq9_n[0] | eq9_n[1] | eq9_n[2]);
			wire eq_g1 = !(eq9_n[3] | eq9_n[4] | !busy_s[0][i]);
			assign hit_ent_n[i] = !(eq_g0 & eq_g1);
			assign hit_ent[i]   = eq_g0 & eq_g1;
		end else begin : g_eq_gen
			wire eq_all = (tag[i] == alloc_tag);
			assign hit_ent[i]   = busy_s[0][i] && eq_all;
			assign hit_ent_n[i] = !hit_ent[i];
		end
	end
	endgenerate

	/* 2-level priority & empty tree across 4 groups of 4 entries */
	wire [3:0] grp_has;
	wire [7:0] grp_id_flat;
	wire [NUM_ENTRIES-1:0] loc_sel;
	genvar gg;
	generate
	for (gg = 0; gg < 4; gg = gg + 1) begin : g_grp
		wire e0 = empty[4*gg + 0];
		wire e1 = empty[4*gg + 1];
		wire e2 = empty[4*gg + 2];
		wire e3 = empty[4*gg + 3];
		assign grp_has[gg] = e0 | e1 | e2 | e3;
		assign grp_id_flat[2*gg + 1] = !e0 && !e1;
		assign grp_id_flat[2*gg + 0] = !e0 && (e1 || !e2);
		assign loc_sel[4*gg + 0] = e0;
		assign loc_sel[4*gg + 1] = !e0 && e1;
		assign loc_sel[4*gg + 2] = !e0 && !e1 && e2;
		assign loc_sel[4*gg + 3] = !e0 && !e1 && !e2 && e3;
	end
	endgenerate

	wire [3:0] grp_sel;
	assign grp_sel[0] = 1'b1;
	assign grp_sel[1] = &valid[3:0];
	assign grp_sel[2] = (&valid[7:4]) & (&valid[3:0]);
	assign grp_sel[3] = (&valid[11:8]) & (&valid[7:4]) & (&valid[3:0]);

	(* keep = "true" *) wire [2:0] grp_hit_int;
	(* keep = "true" *) wire [2:0] grp_hit_ext;
	(* keep = "true" *) wire cam_full = ~(|grp_has);

	/* Level 3: combine 6 entries per LUT6 (3 LUT6s total) + replicated copy for external output */
	assign grp_hit_int[0] = |hit_ent[5:0];
	assign grp_hit_int[1] = |hit_ent[11:6];
	assign grp_hit_int[2] = (|hit_ent[15:12]) | cam_full;

	assign grp_hit_ext[0] = |hit_ent[5:0];
	assign grp_hit_ext[1] = |hit_ent[11:6];
	assign grp_hit_ext[2] = (|hit_ent[15:12]) | cam_full;

	assign o_grp_hit = grp_hit_ext;

	/* Level 4: single 3-input NOR produces alloc_ready */
	assign alloc_ready = ~(|grp_hit_ext);

	/* 2-LUT-level priority encoder for alloc_id */
	always @(*) begin
		alloc_id[3] = !grp_has[0] && !grp_has[1];
		alloc_id[2] = !grp_has[0] && (grp_has[1] || !grp_has[2]);
		if (grp_has[0])      alloc_id[1:0] = grp_id_flat[1:0];
		else if (grp_has[1]) alloc_id[1:0] = grp_id_flat[3:2];
		else if (grp_has[2]) alloc_id[1:0] = grp_id_flat[5:4];
		else                 alloc_id[1:0] = grp_id_flat[7:6];
	end

	/* Split 4x4 balanced reduction on hit_ent_n */
	wire [3:0] hm4_n;
	genvar gm;
	for (gm = 0; gm < 4; gm = gm + 1) begin : g_hm4
		assign hm4_n[gm] = hit_ent_n[4*gm] & hit_ent_n[4*gm+1] & hit_ent_n[4*gm+2] & hit_ent_n[4*gm+3];
	end
	wire no_hit = &hm4_n;

	localparam S0_W = TAG_W / 3;
	localparam S1_W = TAG_W / 3;
	generate
	for (i = 0; i < NUM_ENTRIES; i = i + 1) begin : g_ent
		localparam G_IDX = i / 4;
		localparam L_IDX = i % 4;
		localparam H_IDX = i / 8;
		/* Shannon-expanded val_next_s0 and speculative free-slot we_t0/1/2 (gate_fo <= 16) */
		wire ppre_ok_0 = (G_IDX == 0) ? 1'b1 : (G_IDX == 1) ? !grp_busy_n_s[0][0] : (G_IDX == 2) ? !(grp_busy_n_s[0][0] | grp_busy_n_s[0][1]) : !(grp_busy_n_s[0][0] | grp_busy_n_s[0][1] | grp_busy_n_s[0][2]);
		wire lpre_ok_0 = (L_IDX == 0) ? 1'b1 : (L_IDX == 1) ? !free_s[0][4*G_IDX] : (L_IDX == 2) ? !(free_s[0][4*G_IDX] | free_s[0][4*G_IDX+1]) : !(free_s[0][4*G_IDX] | free_s[0][4*G_IDX+1] | free_s[0][4*G_IDX+2]);
		wire sgo0_pre  = ppre_ok_0 & lpre_ok_0;

		wire ppre_ok_1 = (G_IDX == 0) ? 1'b1 : (G_IDX == 1) ? !grp_busy_n_s[1][0] : (G_IDX == 2) ? !(grp_busy_n_s[1][0] | grp_busy_n_s[1][1]) : !(grp_busy_n_s[1][0] | grp_busy_n_s[1][1] | grp_busy_n_s[1][2]);
		wire lpre_ok_1 = (L_IDX == 0) ? 1'b1 : (L_IDX == 1) ? !free_s[1][4*G_IDX] : (L_IDX == 2) ? !(free_s[1][4*G_IDX] | free_s[1][4*G_IDX+1]) : !(free_s[1][4*G_IDX] | free_s[1][4*G_IDX+1] | free_s[1][4*G_IDX+2]);
		wire we_t1     = free_s[1][i] & ppre_ok_1 & lpre_ok_1;

		wire ppre_ok_2 = (G_IDX == 0) ? 1'b1 : (G_IDX == 1) ? !grp_busy_n_s[2][0] : (G_IDX == 2) ? !(grp_busy_n_s[2][0] | grp_busy_n_s[2][1]) : !(grp_busy_n_s[2][0] | grp_busy_n_s[2][1] | grp_busy_n_s[2][2]);
		wire lpre_ok_2 = (L_IDX == 0) ? 1'b1 : (L_IDX == 1) ? !free_s[2][4*G_IDX] : (L_IDX == 2) ? !(free_s[2][4*G_IDX] | free_s[2][4*G_IDX+1]) : !(free_s[2][4*G_IDX] | free_s[2][4*G_IDX+1] | free_s[2][4*G_IDX+2]);
		wire we_t2     = free_s[2][i] & ppre_ok_2 & lpre_ok_2;

		wire ppre_ok_3 = (G_IDX == 0) ? 1'b1 : (G_IDX == 1) ? !grp_busy_n_s[3][0] : (G_IDX == 2) ? !(grp_busy_n_s[3][0] | grp_busy_n_s[3][1]) : !(grp_busy_n_s[3][0] | grp_busy_n_s[3][1] | grp_busy_n_s[3][2]);
		wire lpre_ok_3 = (L_IDX == 0) ? 1'b1 : (L_IDX == 1) ? !free_s[3][4*G_IDX] : (L_IDX == 2) ? !(free_s[3][4*G_IDX] | free_s[3][4*G_IDX+1]) : !(free_s[3][4*G_IDX] | free_s[3][4*G_IDX+1] | free_s[3][4*G_IDX+2]);
		wire we_t0     = free_s[3][i] & ppre_ok_3 & lpre_ok_3;

		wire sgo0_av     = sgo0_pre & alloc_valid;
		wire go_av_n     = !(sgo0_av & no_hit);
		wire val_next_s0 = !(!busy_s[0][i] & go_av_n);
		always @(posedge clk or negedge rst_n_rep[0]) begin
			if (!rst_n_rep[0]) valid[i] <= 1'b0;
			else               valid[i] <= val_next_s0;
		end
		always @(posedge clk or negedge rst_n_rep[1]) begin
			if (!rst_n_rep[1]) valid_s1[i] <= 1'b0;
			else               valid_s1[i] <= val_next_s0;
		end
		always @(posedge clk or negedge rst_n_rep[2]) begin
			if (!rst_n_rep[2]) valid_s2[i] <= 1'b0;
			else               valid_s2[i] <= val_next_s0;
		end
		always @(posedge clk or negedge rst_n_rep[3]) begin
			if (!rst_n_rep[3]) valid_s3[i] <= 1'b0;
			else               valid_s3[i] <= val_next_s0;
		end
		always @(posedge clk) begin
			if (we_t0)
				tag[i][S0_W-1:0]         <= alloc_tag[S0_W-1:0];
			if (we_t1)
				tag[i][S0_W+S1_W-1:S0_W] <= alloc_tag[S0_W+S1_W-1:S0_W];
			if (we_t2)
				tag[i][TAG_W-1:S0_W+S1_W] <= alloc_tag[TAG_W-1:S0_W+S1_W];
		end
	end
	endgenerate
	wire unused_haz_asic = &{1'b0, grp_hit_int, grp_sel, loc_sel, rel_v_buf, rel_id_buf[0], rel_id_buf[1], alloc_tag_buf[0], alloc_tag_buf[1]};
endmodule

/*
 * atg_rop_hazard_pipe: Pipelined tag-match Pixel Lock CAM for high-freq ASIC.
 * Evaluates pre_tag == tag[i] into r_tag_match[i] when pre_load advances Stage S1,
 * so Stage S1 stall/issue sees registered match flags + 1-hot release_oh.
 */
module atg_rop_hazard_pipe #(
	parameter NUM_ENTRIES = 16,
	parameter TAG_W = 33
) (
	input wire clk,
	input wire rst_n,
	input wire clear,

	input wire pre_load,
	input wire [42:0] pre_load_vec,
	input wire [TAG_W-1:0] pre_tag,
	input wire [TAG_W-1:0] pre_tag_b,
	input wire [1:0] di_load_vec,
	input wire [TAG_W-1:0] di_pre_tag,

	input wire alloc_valid,
	output wire alloc_ready,
	input wire [TAG_W-1:0] alloc_tag,
	input wire [TAG_W-1:0] alloc_tag_self,
	output reg [3:0] alloc_id,
	output wire [2:0] o_grp_hit,

	input wire release_valid,
	input wire [3:0] release_id,
	input wire [NUM_ENTRIES-1:0] release_oh,
	input wire next_release_valid,
	input wire [3:0] next_release_id,
	input wire [NUM_ENTRIES-1:0] next_release_oh,
	output wire o_vhit_any,
	output wire [3:0] o_vhit_id,
	output wire o_haz_clear,
	output wire [11:0] o_haz_clear_rep,
	output wire o_cam_full,
	output wire [11:0] o_cam_full_rep,
	output wire [11:0] o_hv_clear_rep,
	output wire [11:0] o_v16_rep,
	output wire [11:0] o_vrel_or0_rep,
	output wire [11:0] o_vrel_or1_rep,
	output wire [11:0] o_arel_or0_rep,
	output wire [11:0] o_arel_or1_rep,
	output wire [11:0] o_vhit_a_rep
);
	localparam integer N_HREP = 12;
	reg [NUM_ENTRIES-1:0] valid;
	(* keep = "true", dont_touch = "true" *)
	reg [NUM_ENTRIES-1:0] valid_s1, valid_s2;
	reg [TAG_W-1:0] tag [0:NUM_ENTRIES-1];

	/* 2-level registered clear fanout tree (clear FO = 8, L1 FO <= 12, L2 FO <= 12) */
	(* keep = "true", dont_touch = "true" *) reg [7:0] r_clr_l1;
	(* keep = "true", dont_touch = "true" *) reg r_clr_cam, r_clr_di_lo, r_clr_di_hi, r_clr_va;
	(* keep = "true", dont_touch = "true" *) reg r_clr_voh_lo, r_clr_voh_hi, r_clr_aoh_lo, r_clr_aoh_hi, r_clr_roh_lo, r_clr_roh_hi;
	(* keep = "true", dont_touch = "true" *) reg r_clr_var0, r_clr_var1;
	(* keep = "true", dont_touch = "true" *) reg [N_HREP-1:0] r_clr_rep_v_lo, r_clr_rep_v_hi;
	(* keep = "true", dont_touch = "true" *) reg [N_HREP-1:0] r_clr_rep_a_lo, r_clr_rep_a_hi;
	(* keep = "true", dont_touch = "true" *) reg [N_HREP-1:0] r_clr_rep_r_lo, r_clr_rep_r_hi;
	(* keep = "true", dont_touch = "true" *) reg [5:0] r_clr_val;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_clr_l1       <= 8'd0;
			r_clr_cam      <= 1'b0;
			r_clr_di_lo    <= 1'b0; r_clr_di_hi    <= 1'b0;
			r_clr_va       <= 1'b0;
			r_clr_voh_lo   <= 1'b0; r_clr_voh_hi   <= 1'b0;
			r_clr_aoh_lo   <= 1'b0; r_clr_aoh_hi   <= 1'b0;
			r_clr_roh_lo   <= 1'b0; r_clr_roh_hi   <= 1'b0;
			r_clr_var0     <= 1'b0; r_clr_var1     <= 1'b0;
			r_clr_rep_v_lo <= {N_HREP{1'b0}}; r_clr_rep_v_hi <= {N_HREP{1'b0}};
			r_clr_rep_a_lo <= {N_HREP{1'b0}}; r_clr_rep_a_hi <= {N_HREP{1'b0}};
			r_clr_rep_r_lo <= {N_HREP{1'b0}}; r_clr_rep_r_hi <= {N_HREP{1'b0}};
			r_clr_val      <= 6'd0;
		end else begin
			r_clr_l1       <= {8{clear}};
			r_clr_cam      <= r_clr_l1[0];
			r_clr_di_lo    <= r_clr_l1[0]; r_clr_di_hi    <= r_clr_l1[0];
			r_clr_va       <= r_clr_l1[0];
			r_clr_voh_lo   <= r_clr_l1[0]; r_clr_voh_hi   <= r_clr_l1[0];
			r_clr_aoh_lo   <= r_clr_l1[0]; r_clr_aoh_hi   <= r_clr_l1[0];
			r_clr_roh_lo   <= r_clr_l1[0]; r_clr_roh_hi   <= r_clr_l1[0];
			r_clr_var0     <= r_clr_l1[1]; r_clr_var1     <= r_clr_l1[1];
			r_clr_val      <= {6{r_clr_l1[1]}};
			r_clr_rep_v_lo <= {N_HREP{r_clr_l1[2]}};
			r_clr_rep_v_hi <= {N_HREP{r_clr_l1[3]}};
			r_clr_rep_a_lo <= {N_HREP{r_clr_l1[4]}};
			r_clr_rep_a_hi <= {N_HREP{r_clr_l1[5]}};
			r_clr_rep_r_lo <= {N_HREP{r_clr_l1[6]}};
			r_clr_rep_r_hi <= {N_HREP{r_clr_l1[7]}};
		end
	end
	reg r_vhit_a;
	reg [3:0] r_vhit_aid;
	reg [NUM_ENTRIES-1:0] r_vhit_oh;
	reg [NUM_ENTRIES-1:0] r_vhit_a_oh;
	(* equivalent_register_removal = "no", max_fanout = 16 *) reg [NUM_ENTRIES-1:0] r_rel_oh;
	wire [3:0] r_vhit_g = {
		|r_vhit_oh[15:12],
		|r_vhit_oh[11:8],
		|r_vhit_oh[7:4],
		|r_vhit_oh[3:0]
	};
	reg r_cam_full;
	(* keep = "true", dont_touch = "true" *)
	reg [N_HREP-1:0] r_vhit_a_rep, r_vhit_a_n_rep, r_cam_full_rep;
	(* keep = "true", dont_touch = "true" *)
	reg [NUM_ENTRIES-1:0] r_vhit_oh_rep [0:N_HREP-1];
	(* keep = "true", dont_touch = "true" *)
	reg [NUM_ENTRIES-1:0] r_vhit_a_oh_rep [0:N_HREP-1];
	(* keep = "true", dont_touch = "true" *)
	reg [NUM_ENTRIES-1:0] r_rel_oh_rep [0:N_HREP-1];
	wire [3:0] oh_grp_id [0:3];
	genvar go;
	generate
	for (go = 0; go < 4; go = go + 1) begin : g_oh_id
		assign oh_grp_id[go] = {
			2'b00,
			r_vhit_oh[4*go + 2] | r_vhit_oh[4*go + 3],
			r_vhit_oh[4*go + 1] | r_vhit_oh[4*go + 3]
		};
	end
	endgenerate
	wire [1:0] vhit_hi_w = {r_vhit_g[3] | r_vhit_g[2], r_vhit_g[3] | r_vhit_g[1]};
	wire [1:0] vhit_lo_w =
		({2{r_vhit_g[0]}} & oh_grp_id[0][1:0]) |
		({2{r_vhit_g[1]}} & oh_grp_id[1][1:0]) |
		({2{r_vhit_g[2]}} & oh_grp_id[2][1:0]) |
		({2{r_vhit_g[3]}} & oh_grp_id[3][1:0]);
	assign o_vhit_any = r_vhit_a || (|r_vhit_g);
	assign o_vhit_id  = r_vhit_a ? r_vhit_aid : {vhit_hi_w, vhit_lo_w};
	assign o_cam_full = r_cam_full;

	wire [TAG_W-1:0] alloc_tag_buf [0:1];
	wire [TAG_W-1:0] pre_tag_buf [0:2];
	wire [42:0] pre_load_buf = pre_load_vec;
	genvar gh;
	generate
	for (gh = 0; gh < 2; gh = gh + 1) begin : g_atag_buf
		assign alloc_tag_buf[gh] = alloc_tag;
	end
	for (gh = 0; gh < 3; gh = gh + 1) begin : g_ptag_buf
		assign pre_tag_buf[gh] = (gh == 0) ? pre_tag : pre_tag_b;
	end
	endgenerate

	(* keep = "true" *) wire [TAG_W-1:0] di_tag_lo_n = ~di_pre_tag;
	(* keep = "true" *) wire [TAG_W-1:0] di_tag_hi_n = ~di_pre_tag;

	localparam integer EQ3_N = (TAG_W + 2) / 3;
	localparam integer EQ3_W = EQ3_N * 3;
	wire [NUM_ENTRIES-1:0] cur_hit_vec;
	wire [NUM_ENTRIES-1:0] cur_hit_n_vec;
	wire [NUM_ENTRIES-1:0] eq_cur;
	wire [NUM_ENTRIES-1:0] empty;
	wire [NUM_ENTRIES-1:0] i_val_vec;
	wire [NUM_ENTRIES-1:0] di_hit_vec;
	reg [NUM_ENTRIES-1:0] r_di_oh;
	genvar i, gs;
	generate
	for (i = 0; i < NUM_ENTRIES; i = i + 1) begin : g_cam
		localparam H_IDX = i / 8;
		wire i_val = valid[i] && !r_rel_oh[i];
		assign i_val_vec[i] = i_val;
		assign empty[i] = !valid[i];
		if (EQ3_N <= 15) begin : g_eq_tree
			wire [EQ3_W-1:0] tag_pad, pre_tag_pad, di_pad_n;
			if (EQ3_W == TAG_W) begin : g_peq
				assign tag_pad     = tag[i];
				assign pre_tag_pad = pre_tag_buf[H_IDX];
				assign di_pad_n    = (H_IDX == 0) ? di_tag_lo_n : di_tag_hi_n;
			end else begin : g_pext
				assign tag_pad     = {{(EQ3_W-TAG_W){1'b0}}, tag[i]};
				assign pre_tag_pad = {{(EQ3_W-TAG_W){1'b0}}, pre_tag_buf[H_IDX]};
				assign di_pad_n    = {{(EQ3_W-TAG_W){1'b1}}, (H_IDX == 0) ? di_tag_lo_n : di_tag_hi_n};
			end
			/* Balanced 3-input NOR/NAND equality tree (covers TAG_W <= 45, cur_hit_n_vec depth <= 7 cmos3) */
			wire [EQ3_W-1:0] eq_diff = tag_pad ^ pre_tag_pad;
			wire [14:0] eq3;
			for (gs = 0; gs < 15; gs = gs + 1) begin : g_eq3
				if (gs < EQ3_N) begin : g_b
					assign eq3[gs] = !(eq_diff[3*gs] | eq_diff[3*gs+1] | eq_diff[3*gs+2]);
				end else begin : g_c
					assign eq3[gs] = 1'b1;
				end
			end
			wire [4:0] eq9_n;
			assign eq9_n[0] = !(eq3[0]  & eq3[1]  & eq3[2]);
			assign eq9_n[1] = !(eq3[3]  & eq3[4]  & eq3[5]);
			assign eq9_n[2] = !(eq3[6]  & eq3[7]  & eq3[8]);
			assign eq9_n[3] = !(eq3[9]  & eq3[10] & eq3[11]);
			assign eq9_n[4] = !(eq3[12] & eq3[13] & eq3[14]);
			wire eq_g0 = !(eq9_n[0] | eq9_n[1] | eq9_n[2]);
			wire eq_g1 = !(eq9_n[3] | eq9_n[4] | !i_val);
			assign cur_hit_n_vec[i] = !(eq_g0 & eq_g1);
			assign cur_hit_vec[i]   = !cur_hit_n_vec[i];
			assign eq_cur[i]        = cur_hit_vec[i];

			/* Active-low split di_pre_tag buffers (di_pre_tag FO = 2, di_tag_*_n FO <= 9) */
			wire [EQ3_W-1:0] deq_eq = tag_pad ^ di_pad_n;
			wire [14:0] deq3_n;
			for (gs = 0; gs < 15; gs = gs + 1) begin : g_deq3
				if (gs < EQ3_N) begin : g_b
					assign deq3_n[gs] = !(deq_eq[3*gs] & deq_eq[3*gs+1] & deq_eq[3*gs+2]);
				end else begin : g_c
					assign deq3_n[gs] = 1'b0;
				end
			end
			wire [4:0] deq9;
			assign deq9[0] = !(deq3_n[0]  | deq3_n[1]  | deq3_n[2]);
			assign deq9[1] = !(deq3_n[3]  | deq3_n[4]  | deq3_n[5]);
			assign deq9[2] = !(deq3_n[6]  | deq3_n[7]  | deq3_n[8]);
			assign deq9[3] = !(deq3_n[9]  | deq3_n[10] | deq3_n[11]);
			assign deq9[4] = !(deq3_n[12] | deq3_n[13] | deq3_n[14]);
			wire deq_g0_n = !(deq9[0] & deq9[1] & deq9[2]);
			wire deq_g1_n = !(deq9[3] & deq9[4] & i_val);
			assign di_hit_vec[i] = !(deq_g0_n | deq_g1_n);
		end else begin : g_eq_gen
			assign cur_hit_vec[i]   = i_val && (tag[i] == pre_tag_buf[H_IDX]);
			assign cur_hit_n_vec[i] = !cur_hit_vec[i];
			assign eq_cur[i]        = cur_hit_vec[i];
			assign di_hit_vec[i]    = i_val && (tag[i] == ~((H_IDX == 0) ? di_tag_lo_n : di_tag_hi_n));
		end
	end
	endgenerate

	wire eq_alloc_n;
	generate
	if (EQ3_N <= 15) begin : g_self_tree
		wire [EQ3_W-1:0] pre_pad_self, alloc_pad_self;
		if (EQ3_W == TAG_W) begin : g_speq
			assign pre_pad_self   = pre_tag_buf[2];
			assign alloc_pad_self = alloc_tag_self;
		end else begin : g_spext
			assign pre_pad_self   = {{(EQ3_W-TAG_W){1'b0}}, pre_tag_buf[2]};
			assign alloc_pad_self = {{(EQ3_W-TAG_W){1'b0}}, alloc_tag_self};
		end
		wire [EQ3_W-1:0] eq_self_diff = pre_pad_self ^ alloc_pad_self;
		wire [14:0] eqs3;
		for (gs = 0; gs < 15; gs = gs + 1) begin : g_self_eq3
			if (gs < EQ3_N) begin : g_b
				assign eqs3[gs] = !(eq_self_diff[3*gs] | eq_self_diff[3*gs+1] | eq_self_diff[3*gs+2]);
			end else begin : g_c
				assign eqs3[gs] = 1'b1;
			end
		end
		wire [4:0] eqs9_n;
		assign eqs9_n[0] = !(eqs3[0]  & eqs3[1]  & eqs3[2]);
		assign eqs9_n[1] = !(eqs3[3]  & eqs3[4]  & eqs3[5]);
		assign eqs9_n[2] = !(eqs3[6]  & eqs3[7]  & eqs3[8]);
		assign eqs9_n[3] = !(eqs3[9]  & eqs3[10] & eqs3[11]);
		assign eqs9_n[4] = !(eqs3[12] & eqs3[13] & eqs3[14]);
		wire eqs_g0 = !(eqs9_n[0] | eqs9_n[1] | eqs9_n[2]);
		wire eqs_g1 = !(eqs9_n[3] | eqs9_n[4]);
		assign eq_alloc_n = !(eqs_g0 & eqs_g1);
	end else begin : g_self_gen
		assign eq_alloc_n = (pre_tag_buf[2] != alloc_tag_self);
	end
	endgenerate

	/* 2-level priority & empty tree across 4 groups of 4 entries */
	wire [3:0] grp_has;
	wire [7:0] grp_id_flat;
	wire [NUM_ENTRIES-1:0] loc_sel;
	wire [3:0] grp_two, grp_one_only, grp_zero;
	genvar gg;
	generate
	for (gg = 0; gg < 4; gg = gg + 1) begin : g_grp
		wire e0 = empty[4*gg + 0];
		wire e1 = empty[4*gg + 1];
		wire e2 = empty[4*gg + 2];
		wire e3 = empty[4*gg + 3];
		assign grp_has[gg] = e0 | e1 | e2 | e3;
		assign grp_zero[gg] = !(e0 | e1 | e2 | e3);
		assign grp_two[gg] = (e0 & e1) | (e2 & e3) | ((e0 | e1) & (e2 | e3));
		assign grp_one_only[gg] =
			( e0 & !e1 & !e2 & !e3) | (!e0 &  e1 & !e2 & !e3) |
			(!e0 & !e1 &  e2 & !e3) | (!e0 & !e1 & !e2 &  e3);
		assign grp_id_flat[2*gg + 1] = !e0 && !e1;
		assign grp_id_flat[2*gg + 0] = !e0 && (e1 || !e2);
		assign loc_sel[4*gg + 0] = e0;
		assign loc_sel[4*gg + 1] = !e0 && e1;
		assign loc_sel[4*gg + 2] = !e0 && !e1 && e2;
		assign loc_sel[4*gg + 3] = !e0 && !e1 && !e2 && e3;
	end
	endgenerate
	wire one_empty_w =
		(grp_one_only[0] & grp_zero[1] & grp_zero[2] & grp_zero[3]) |
		(grp_zero[0] & grp_one_only[1] & grp_zero[2] & grp_zero[3]) |
		(grp_zero[0] & grp_zero[1] & grp_one_only[2] & grp_zero[3]) |
		(grp_zero[0] & grp_zero[1] & grp_zero[2] & grp_one_only[3]);
	wire [3:0] grp_two_unused = grp_two;
	wire rel_any_w = |r_rel_oh;

	wire [3:0] grp_full = {&valid[15:12], &valid[11:8], &valid[7:4], &valid[3:0]};
	wire [3:0] grp_sel;
	assign grp_sel[0] = 1'b1;
	assign grp_sel[1] = grp_full[0];
	assign grp_sel[2] = grp_full[0] & grp_full[1];
	assign grp_sel[3] = grp_full[0] & grp_full[1] & grp_full[2];
	wire [3:0] nrel_grp_hit;
	generate
	for (gg = 0; gg < 4; gg = gg + 1) begin : g_nrel_grp
		assign nrel_grp_hit[gg] = |(loc_sel[4*gg +: 4] & next_release_oh[4*gg +: 4]);
	end
	endgenerate
	wire slot_nrel = nrel_grp_hit[0] | (grp_full[0] & nrel_grp_hit[1]) |
		(grp_full[0] & grp_full[1] & nrel_grp_hit[2]) |
		(grp_full[0] & grp_full[1] & grp_full[2] & nrel_grp_hit[3]);

	(* keep = "true" *) wire cam_full = r_cam_full;
	(* keep = "true" *) wire [2:0] grp_hit_int;
	(* keep = "true" *) wire [2:0] grp_hit_ext;
	/* Registered release_oh & one-hot r_vhit_a_oh evaluation (0 Check3 seq pairs, flat <= 5 cmos3) */
	wire [15:0] voh_rel = r_vhit_oh & r_rel_oh;
	wire [15:0] aoh_rel = r_vhit_a_oh & r_rel_oh;
	(* keep = "true" *) wire eq_rel_a = r_vhit_a && (|aoh_rel);
	wire eq_rel_any = eq_rel_a || (|voh_rel);
	wire haz_v_clear = !r_vhit_a && ~(|r_vhit_oh);
	wire haz_tag_hit = (r_vhit_a || (|r_vhit_oh)) && !eq_rel_any;
	assign o_haz_clear = !cam_full && (haz_v_clear || eq_rel_any);
	wire [N_HREP-1:0] haz_or_ok_rep;
	genvar grc, grb;
	generate
	for (grc = 0; grc < N_HREP; grc = grc + 1) begin : g_hc_rep
		wire [4:0] v3_n;
		for (grb = 0; grb < 5; grb = grb + 1) begin : g_hv3
			assign v3_n[grb] = !(r_vhit_oh_rep[grc][3*grb] | r_vhit_oh_rep[grc][3*grb+1] | r_vhit_oh_rep[grc][3*grb+2]);
		end
		wire v15_r_n = !r_vhit_oh_rep[grc][15];
		wire v9_0 = !(v3_n[0] & v3_n[1] & v3_n[2]);
		wire v9_1 = !(v3_n[3] & v3_n[4] & v15_r_n);
		wire v16  = v9_0 | v9_1;
		wire hv_clear = !(v9_0 | v9_1 | r_vhit_a_rep[grc]);

		wire [15:0] vm_n, va_n;
		wire [4:0]  m3, a3;
		for (grb = 0; grb < 16; grb = grb + 1) begin : g_rm1
			assign vm_n[grb] = !(r_vhit_oh_rep[grc][grb] & r_rel_oh_rep[grc][grb]);
			assign va_n[grb] = !(r_vhit_a_oh_rep[grc][grb] & r_rel_oh_rep[grc][grb]);
		end
		for (grb = 0; grb < 5; grb = grb + 1) begin : g_rm3
			assign m3[grb] = !(vm_n[3*grb] & vm_n[3*grb+1] & vm_n[3*grb+2]);
			assign a3[grb] = !(va_n[3*grb] & va_n[3*grb+1] & va_n[3*grb+2]);
		end
		wire m6_n = !(m3[0] | m3[1] | m3[2]);
		wire m10_n = !(m3[3] | m3[4] | !vm_n[15]);
		wire a6_n = !(a3[0] | a3[1] | a3[2]);
		wire a10_n = !(a3[3] | a3[4] | !va_n[15]);
		wire m16_w  = !(m6_n & m10_n);
		wire a16_w  = !(a6_n & a10_n);
		wire a6_p   = !(a6_n  | r_vhit_a_n_rep[grc]);
		wire a10_p  = !(a10_n | r_vhit_a_n_rep[grc]);
		wire c0_n   = !(hv_clear | m16_w);
		wire c1_n   = !(a6_p | a10_p);
		wire haz_or_ok = !(c0_n & c1_n);
		assign haz_or_ok_rep[grc] = haz_or_ok;

		assign o_cam_full_rep[grc] = r_cam_full_rep[grc];
		assign o_hv_clear_rep[grc] = hv_clear;
		assign o_v16_rep[grc]      = v16;
		assign o_vrel_or0_rep[grc] = !m6_n;
		assign o_vrel_or1_rep[grc] = !m10_n;
		assign o_arel_or0_rep[grc] = !a6_n;
		assign o_arel_or1_rep[grc] = !a10_n;
		assign o_vhit_a_rep[grc]   = r_vhit_a_rep[grc];
		assign o_haz_clear_rep[grc] = !r_cam_full_rep[grc] & haz_or_ok;
		wire unused_a16_w = a16_w;
	end
	endgenerate
	assign grp_hit_int[0] = haz_tag_hit;
	assign grp_hit_int[1] = 1'b0;
	assign grp_hit_int[2] = cam_full;

	assign grp_hit_ext[0] = grp_hit_int[0];
	assign grp_hit_ext[1] = grp_hit_int[1];
	assign grp_hit_ext[2] = grp_hit_int[2];

	assign o_grp_hit = grp_hit_ext;
	assign alloc_ready = !((|r_di_oh) || cam_full);

	always @(*) begin
		alloc_id[3] = !grp_has[0] && !grp_has[1];
		alloc_id[2] = !grp_has[0] && (grp_has[1] || !grp_has[2]);
		if (grp_has[0])      alloc_id[1:0] = grp_id_flat[1:0];
		else if (grp_has[1]) alloc_id[1:0] = grp_id_flat[3:2];
		else if (grp_has[2]) alloc_id[1:0] = grp_id_flat[5:4];
		else                 alloc_id[1:0] = grp_id_flat[7:6];
	end

	/* Active-low 3-input NAND pre-enables keep tag[i].E depth <= 9 cmos3 and FO <= 8 */
	wire [6:0] alloc_en_n_asic;
	assign alloc_en_n_asic[0] = !(alloc_valid & !r_cam_full_rep[0] & haz_or_ok_rep[0]);
	assign alloc_en_n_asic[1] = !(alloc_valid & !r_cam_full_rep[1] & haz_or_ok_rep[1]);
	assign alloc_en_n_asic[2] = !(alloc_valid & !r_cam_full_rep[2] & haz_or_ok_rep[2]);
	assign alloc_en_n_asic[3] = !(alloc_valid & !r_cam_full_rep[3] & haz_or_ok_rep[3]);
	assign alloc_en_n_asic[4] = !(alloc_valid & !r_cam_full_rep[4] & haz_or_ok_rep[4]);
	assign alloc_en_n_asic[5] = !(alloc_valid & !r_cam_full_rep[5] & haz_or_ok_rep[5]);
	assign alloc_en_n_asic[6] = !(alloc_valid & !r_cam_full_rep[6] & haz_or_ok_rep[6]);
	wire alloc_go = !alloc_en_n_asic[4];
	wire unused_haz_or_hi = &{1'b0, haz_or_ok_rep[11:7]};

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_cam_full <= 1'b0;
			r_cam_full_rep <= {N_HREP{1'b0}};
		end else if (r_clr_cam) begin
			r_cam_full <= 1'b0;
			r_cam_full_rep <= {N_HREP{1'b0}};
		end else begin
			r_cam_full <= !rel_any_w && (r_cam_full || (one_empty_w && alloc_go));
			r_cam_full_rep <= {N_HREP{!rel_any_w && (r_cam_full || (one_empty_w && alloc_go))}};
		end
	end

	wire [NUM_ENTRIES-1:0] slot_sel_vec;
	generate
	for (i = 0; i < NUM_ENTRIES; i = i + 1) begin : g_ssv
		assign slot_sel_vec[i] = grp_sel[i / 4] && loc_sel[i];
	end
	endgenerate

	(* keep = "true" *) wire alloc_hit_w = !(alloc_en_n_asic[4] | eq_alloc_n);
	wire unused_rel_ports = &{1'b0, nrel_grp_hit, slot_nrel, eq_cur, release_valid, release_id, release_oh, next_release_valid, next_release_id, pre_load, pre_load_buf[42:41]};
	integer k_vh;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_di_oh[7:0] <= 8'd0;
		end else if (r_clr_di_lo) begin
			r_di_oh[7:0] <= 8'd0;
		end else if (di_load_vec[0]) begin
			r_di_oh[7:0] <= di_hit_vec[7:0];
		end else begin
			r_di_oh[7:0] <= r_di_oh[7:0] & ~r_rel_oh[7:0];
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_di_oh[15:8] <= 8'd0;
		end else if (r_clr_di_hi) begin
			r_di_oh[15:8] <= 8'd0;
		end else if (di_load_vec[1]) begin
			r_di_oh[15:8] <= di_hit_vec[15:8];
		end else begin
			r_di_oh[15:8] <= r_di_oh[15:8] & ~r_rel_oh[15:8];
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_vhit_a   <= 1'b0;
			r_vhit_aid <= 4'd0;
		end else if (r_clr_va) begin
			r_vhit_a   <= 1'b0;
			r_vhit_aid <= 4'd0;
		end else if (pre_load_buf[24]) begin
			r_vhit_a   <= alloc_hit_w;
			r_vhit_aid <= alloc_id;
		end else if (eq_rel_a) begin
			r_vhit_a <= 1'b0;
		end
	end
	wire [7:0]  voh_lo_nxt_n = ~((pre_load_buf[25] ? 8'd0 : (r_vhit_oh[7:0]  & ~r_rel_oh[7:0]))  | ~({8{!pre_load_buf[25]}} | cur_hit_n_vec[7:0]));
	wire [15:8] voh_hi_nxt_n = ~((pre_load_buf[26] ? 8'd0 : (r_vhit_oh[15:8] & ~r_rel_oh[15:8])) | ~({8{!pre_load_buf[26]}} | cur_hit_n_vec[15:8]));
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			r_vhit_oh[7:0] <= 8'd0;
		else
			r_vhit_oh[7:0] <= ~({8{r_clr_voh_lo}} | voh_lo_nxt_n);
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			r_vhit_oh[15:8] <= 8'd0;
		else
			r_vhit_oh[15:8] <= ~({8{r_clr_voh_hi}} | voh_hi_nxt_n);
	end
	wire en_aoh_lo = r_clr_aoh_lo || pre_load_buf[41];
	wire en_aoh_hi = r_clr_aoh_hi || pre_load_buf[42];
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			r_vhit_a_oh[7:0] <= 8'd0;
		else if (en_aoh_lo)
			r_vhit_a_oh[7:0] <= r_clr_aoh_lo ? 8'd0 : slot_sel_vec[7:0];
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			r_vhit_a_oh[15:8] <= 8'd0;
		else if (en_aoh_hi)
			r_vhit_a_oh[15:8] <= r_clr_aoh_hi ? 8'd0 : slot_sel_vec[15:8];
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			r_rel_oh[7:0] <= 8'd0;
		else
			r_rel_oh[7:0] <= r_clr_roh_lo ? 8'd0 : next_release_oh[7:0];
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			r_rel_oh[15:8] <= 8'd0;
		else
			r_rel_oh[15:8] <= r_clr_roh_hi ? 8'd0 : next_release_oh[15:8];
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_vhit_a_rep[5:0]   <= 6'd0;
			r_vhit_a_n_rep[5:0] <= 6'h3F;
		end else if (r_clr_var0) begin
			r_vhit_a_rep[5:0]   <= 6'd0;
			r_vhit_a_n_rep[5:0] <= 6'h3F;
		end else if (pre_load_buf[27]) begin
			r_vhit_a_rep[5:0]   <= {6{alloc_hit_w}};
			r_vhit_a_n_rep[5:0] <= {6{!alloc_hit_w}};
		end else if (eq_rel_a) begin
			r_vhit_a_rep[5:0]   <= 6'd0;
			r_vhit_a_n_rep[5:0] <= 6'h3F;
		end
	end
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			r_vhit_a_rep[11:6]   <= 6'd0;
			r_vhit_a_n_rep[11:6] <= 6'h3F;
		end else if (r_clr_var1) begin
			r_vhit_a_rep[11:6]   <= 6'd0;
			r_vhit_a_n_rep[11:6] <= 6'h3F;
		end else if (pre_load_buf[28]) begin
			r_vhit_a_rep[11:6]   <= {6{alloc_hit_w}};
			r_vhit_a_n_rep[11:6] <= {6{!alloc_hit_w}};
		end else if (eq_rel_a) begin
			r_vhit_a_rep[11:6]   <= 6'd0;
			r_vhit_a_n_rep[11:6] <= 6'h3F;
		end
	end
	generate
	for (i = 0; i < N_HREP; i = i + 1) begin : g_hrep_clr
		integer k_v2;
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)
				r_rel_oh_rep[i][7:0] <= 8'd0;
			else
				r_rel_oh_rep[i][7:0] <= r_clr_rep_r_lo[i] ? 8'd0 : next_release_oh[7:0];
		end
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)
				r_rel_oh_rep[i][15:8] <= 8'd0;
			else
				r_rel_oh_rep[i][15:8] <= r_clr_rep_r_hi[i] ? 8'd0 : next_release_oh[15:8];
		end
		wire en_va_rep_lo = r_clr_rep_a_lo[i] || pre_load_buf[12 + i];
		wire en_va_rep_hi = r_clr_rep_a_hi[i] || pre_load_buf[12 + i];
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)
				r_vhit_a_oh_rep[i][7:0] <= 8'd0;
			else if (en_va_rep_lo)
				r_vhit_a_oh_rep[i][7:0] <= r_clr_rep_a_lo[i] ? 8'd0 : slot_sel_vec[7:0];
		end
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)
				r_vhit_a_oh_rep[i][15:8] <= 8'd0;
			else if (en_va_rep_hi)
				r_vhit_a_oh_rep[i][15:8] <= r_clr_rep_a_hi[i] ? 8'd0 : slot_sel_vec[15:8];
		end
		wire [7:0]  rv_lo_nxt_n = ~((pre_load_buf[i]      ? 8'd0 : (r_vhit_oh_rep[i][7:0]  & ~r_rel_oh[7:0]))  | ~({8{!pre_load_buf[i]}}      | cur_hit_n_vec[7:0]));
		wire [15:8] rv_hi_nxt_n = ~((pre_load_buf[29 + i] ? 8'd0 : (r_vhit_oh_rep[i][15:8] & ~r_rel_oh[15:8])) | ~({8{!pre_load_buf[29 + i]}} | cur_hit_n_vec[15:8]));
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)
				r_vhit_oh_rep[i][7:0] <= 8'd0;
			else
				r_vhit_oh_rep[i][7:0] <= ~({8{r_clr_rep_v_lo[i]}} | rv_lo_nxt_n);
		end
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)
				r_vhit_oh_rep[i][15:8] <= 8'd0;
			else
				r_vhit_oh_rep[i][15:8] <= ~({8{r_clr_rep_v_hi[i]}} | rv_hi_nxt_n);
		end
	end
	endgenerate

	localparam S0_W = TAG_W / 3;
	localparam S1_W = TAG_W / 3;
	generate
	for (i = 0; i < NUM_ENTRIES; i = i + 1) begin : g_ent
		localparam G_IDX = i / 4;
		localparam H_IDX = i / 8;
		wire slot_sel_i_n = !(grp_sel[G_IDX] && loc_sel[i]);
		wire alloc_slot_i = !(alloc_en_n_asic[H_IDX] | slot_sel_i_n);
		wire val_next_i = alloc_slot_i || i_val_vec[i];

		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)
				valid[i] <= 1'b0;
			else
				valid[i] <= r_clr_val[H_IDX] ? 1'b0 : val_next_i;
		end
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)
				valid_s1[i] <= 1'b0;
			else
				valid_s1[i] <= r_clr_val[2 + H_IDX] ? 1'b0 : val_next_i;
		end
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)
				valid_s2[i] <= 1'b0;
			else
				valid_s2[i] <= r_clr_val[4 + H_IDX] ? 1'b0 : val_next_i;
		end

		wire [3:0] em1_g = ~valid_s1[4*G_IDX +: 4];
		wire [3:0] em2_g = ~valid_s2[4*G_IDX +: 4];
		wire g1_full0 = &valid_s1[3:0];
		wire g1_full1 = &valid_s1[7:4];
		wire g1_full2 = &valid_s1[11:8];
		wire g2_full0 = &valid_s2[3:0];
		wire g2_full1 = &valid_s2[7:4];
		wire g2_full2 = &valid_s2[11:8];
		wire gsel1 = (G_IDX == 0) ? 1'b1 : (G_IDX == 1) ? g1_full0 : (G_IDX == 2) ? (g1_full0 & g1_full1) : (g1_full0 & g1_full1 & g1_full2);
		wire gsel2 = (G_IDX == 0) ? 1'b1 : (G_IDX == 1) ? g2_full0 : (G_IDX == 2) ? (g2_full0 & g2_full1) : (g2_full0 & g2_full1 & g2_full2);
		wire lsel1 = (i % 4 == 0) ? em1_g[0] : (i % 4 == 1) ? (!em1_g[0] && em1_g[1]) : (i % 4 == 2) ? (!em1_g[0] && !em1_g[1] && em1_g[2]) : (!em1_g[0] && !em1_g[1] && !em1_g[2] && em1_g[3]);
		wire lsel2 = (i % 4 == 0) ? em2_g[0] : (i % 4 == 1) ? (!em2_g[0] && em2_g[1]) : (i % 4 == 2) ? (!em2_g[0] && !em2_g[1] && em2_g[2]) : (!em2_g[0] && !em2_g[1] && !em2_g[2] && em2_g[3]);
		wire alloc_slot_s1 = !((H_IDX == 0 ? alloc_en_n_asic[2] : alloc_en_n_asic[5]) | !(gsel1 & lsel1));
		wire alloc_slot_s2 = !((H_IDX == 0 ? alloc_en_n_asic[3] : alloc_en_n_asic[6]) | !(gsel2 & lsel2));
		always @(posedge clk) begin
			if (alloc_slot_i)
				tag[i][S0_W-1:0] <= alloc_tag_buf[H_IDX][S0_W-1:0];
			if (alloc_slot_s1)
				tag[i][S0_W+S1_W-1:S0_W] <= alloc_tag_buf[H_IDX][S0_W+S1_W-1:S0_W];
			if (alloc_slot_s2)
				tag[i][TAG_W-1:S0_W+S1_W] <= alloc_tag_buf[H_IDX][TAG_W-1:S0_W+S1_W];
		end
	end
	endgenerate
	wire unused_rel_v = release_valid;
endmodule

`default_nettype wire
