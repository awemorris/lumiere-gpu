/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_mc_grant: the grant CAM of session protection
 * (spec/gpu/mc/atg_mc_grant.md, docs/ghci.md section 11.6).  NGRANT
 * entries, each {valid, slot, read, write, base, limit}: the protected
 * session in slot `slot` may also read (write) the granules [base, limit)
 * (absolute granule numbers, address >> 12; limit has one bit more so
 * that 2^20 can be the end).
 *
 * Lookup (2-cycle ASIC pipeline): input reg (s0) -> per-entry chunked
 * compare reg (s1) -> OR reduction (hit).  Slot 0 never hits (it is not
 * a protected session).
 *
 * Write port (the firmware, through the CP): 1-cycle registered write
 * (w_valid for one cycle replaces the entry w_idx with w_data).
 * rst_n and flush (the CP's RESET) make every entry invalid.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_mc_grant #(
	parameter NGRANT = 8,
	parameter IDX_W = 3	/* clog2(NGRANT) */
) (
	input wire clk,
	input wire rst_n,
	input wire flush,

	input wire w_valid,
	input wire [IDX_W-1:0] w_idx,
	input wire [73:0] w_data,

	input wire [5:0] slot,
	input wire [31:0] g,
	input wire write,
	output wire hit
);
	localparam integer N_LGRP = NGRANT;
	localparam integer N_WGRP = NGRANT;

	reg [NGRANT-1:0] e_valid;
	reg [NGRANT*6-1:0] e_slot;
	reg [NGRANT-1:0] e_read;
	reg [NGRANT-1:0] e_write;
	reg [NGRANT*32-1:0] e_base;
	reg [NGRANT*33-1:0] e_limit;

	/* 2-stage registered write port: s0 decodes entry (8 FFs), s1 replicates enables, s2 writes CAM */
	(* keep = "true", dont_touch = "true" *) reg [NGRANT-1:0]   we_ent_r;
	(* keep = "true", dont_touch = "true" *) reg [NGRANT-1:0]   we_ctl_r, we_b0_r, we_b1_r, we_l0_r, we_l1_r;
	reg [73:0] w_data_s0;
	(* keep = "true", dont_touch = "true" *) reg [N_WGRP*74-1:0] w_data_r;
	(* keep = "true", dont_touch = "true" *) reg [N_LGRP-1:0]  flush_r;

`ifdef SYNTH_KINTEX7
	(* keep = "true", dont_touch = "true" *) wire grant_rst_high;
	(* DONT_TOUCH = "TRUE" *) LUT1 #(.INIT(2'h1)) u_grant_rst_inv (.I0(rst_n), .O(grant_rst_high));
`else
	wire grant_rst_high = ~rst_n;
`endif

	integer gi;
	always @(posedge clk or posedge grant_rst_high) begin
		if (grant_rst_high) begin
			we_ent_r <= {NGRANT{1'b0}};
			we_ctl_r <= {NGRANT{1'b0}};
			we_b0_r  <= {NGRANT{1'b0}};
			we_b1_r  <= {NGRANT{1'b0}};
			we_l0_r  <= {NGRANT{1'b0}};
			we_l1_r  <= {NGRANT{1'b0}};
			w_data_s0 <= 74'd0;
			w_data_r <= {(N_WGRP*74){1'b0}};
			flush_r  <= {N_LGRP{1'b0}};
		end else begin
			flush_r   <= {N_LGRP{flush}};
			w_data_s0 <= w_data;
			w_data_r  <= {N_WGRP{w_data_s0}};
			for (gi = 0; gi < NGRANT; gi = gi + 1) begin
				we_ent_r[gi] <= w_valid && (w_idx == gi[IDX_W-1:0]);
				we_ctl_r[gi] <= we_ent_r[gi];
				we_b0_r[gi]  <= we_ent_r[gi];
				we_b1_r[gi]  <= we_ent_r[gi];
				we_l0_r[gi]  <= we_ent_r[gi];
				we_l1_r[gi]  <= we_ent_r[gi];
			end
		end
	end

	genvar ge;
	generate
		for (ge = 0; ge < NGRANT; ge = ge + 1) begin : g_wr_ent
			wire [73:0] wd_w = w_data_r[ge*74 +: 74];

			always @(posedge clk or posedge grant_rst_high) begin
				if (grant_rst_high) begin
					e_valid[ge] <= 1'b0;
				end else if (flush_r[ge]) begin
					e_valid[ge] <= 1'b0;
				end else if (we_ctl_r[ge]) begin
					e_valid[ge] <= wd_w[0];
				end
			end

			always @(posedge clk) begin
				if (we_ctl_r[ge]) begin
					e_read[ge]  <= wd_w[7];
					e_write[ge] <= wd_w[8];
					e_slot[ge*6 +: 6] <= wd_w[6:1];
				end
				if (we_b0_r[ge])
					e_base[ge*32 +: 16] <= wd_w[24:9];
				if (we_b1_r[ge])
					e_base[ge*32+16 +: 16] <= wd_w[40:25];
				if (we_l0_r[ge])
					e_limit[ge*33 +: 16] <= wd_w[56:41];
				if (we_l1_r[ge])
					e_limit[ge*33+16 +: 17] <= wd_w[73:57];
			end
		end
	endgenerate

	/* Registered lookup inputs (s0 -> s1) */
	(* keep = "true", dont_touch = "true" *) reg [N_LGRP*6-1:0]  lk_slot_r;
	(* keep = "true", dont_touch = "true" *) reg [N_LGRP*32-1:0] lk_g_r;
	(* keep = "true", dont_touch = "true" *) reg [N_LGRP-1:0]    lk_write_r;

	always @(posedge clk or posedge grant_rst_high) begin
		if (grant_rst_high) begin
			lk_slot_r  <= {(N_LGRP*6){1'b0}};
			lk_g_r     <= {(N_LGRP*32){1'b0}};
			lk_write_r <= {N_LGRP{1'b0}};
		end else begin
			lk_slot_r  <= {N_LGRP{slot}};
			lk_g_r     <= {N_LGRP{g}};
			lk_write_r <= {N_LGRP{write}};
		end
	end

	/* Parallel per-entry chunked compare -> registered entry_hit_r (<= 11 cmos3) */
	reg [NGRANT-1:0] entry_hit_r;
	reg slot_nz_r;

	always @(posedge clk or posedge grant_rst_high) begin
		if (grant_rst_high)
			slot_nz_r <= 1'b0;
		else if (flush_r[0])
			slot_nz_r <= 1'b0;
		else
			slot_nz_r <= (lk_slot_r[5:0] != 6'd0);
	end

	genvar gk;
	generate
		for (gk = 0; gk < NGRANT; gk = gk + 1) begin : g_ent
			wire [5:0]  sl_l = lk_slot_r[gk*6 +: 6];
			wire [31:0] g_l  = lk_g_r[gk*32 +: 32];
			wire        wr_l = lk_write_r[gk];
			wire [31:0] eb   = e_base[gk*32 +: 32];
			wire [32:0] el   = e_limit[gk*33 +: 33];
			wire dir_ok  = wr_l ? e_write[gk] : e_read[gk];
			wire slot_ok = e_slot[gk*6 +: 6] == sl_l;

			/* 2-level chunked unsigned eb <= g (5+5+5+5+6+6) */
			wire le_b0 = eb[4:0] <= g_l[4:0];
			wire eq_b1 = eb[9:5] == g_l[9:5];
			wire lt_b1 = eb[9:5] <  g_l[9:5];
			wire eq_b2 = eb[14:10] == g_l[14:10];
			wire lt_b2 = eb[14:10] <  g_l[14:10];
			wire eq_b3 = eb[19:15] == g_l[19:15];
			wire lt_b3 = eb[19:15] <  g_l[19:15];
			wire eq_b4 = eb[25:20] == g_l[25:20];
			wire lt_b4 = eb[25:20] <  g_l[25:20];
			wire eq_b5 = eb[31:26] == g_l[31:26];
			wire lt_b5 = eb[31:26] <  g_l[31:26];
			wire lo_01 = lt_b1 || (eq_b1 && le_b0);
			wire eq_23 = eq_b3 && eq_b2;
			wire lt_23 = lt_b3 || (eq_b3 && lt_b2);
			wire eq_45 = eq_b5 && eq_b4;
			wire lt_45 = lt_b5 || (eq_b5 && lt_b4);
			wire lo_03 = lt_23 || (eq_23 && lo_01);
			wire lo_ok = lt_45 || (eq_45 && lo_03);

			/* 2-level chunked unsigned {1'b0, g} < el (5+5+5+5+6+7) */
			wire lt_l0 = g_l[4:0] < el[4:0];
			wire eq_l1 = g_l[9:5] == el[9:5];
			wire lt_l1 = g_l[9:5] < el[9:5];
			wire eq_l2 = g_l[14:10] == el[14:10];
			wire lt_l2 = g_l[14:10] < el[14:10];
			wire eq_l3 = g_l[19:15] == el[19:15];
			wire lt_l3 = g_l[19:15] < el[19:15];
			wire eq_l4 = g_l[25:20] == el[25:20];
			wire lt_l4 = g_l[25:20] < el[25:20];
			wire eq_l5 = {1'b0, g_l[31:26]} == el[32:26];
			wire lt_l5 = {1'b0, g_l[31:26]} <  el[32:26];
`ifdef MUT_PROT_LIMIT
			wire le_l0 = g_l[4:0] <= el[4:0];
			wire hi_01 = lt_l1 || (eq_l1 && le_l0);
`else
			wire hi_01 = lt_l1 || (eq_l1 && lt_l0);
`endif
			wire eq_h23 = eq_l3 && eq_l2;
			wire lt_h23 = lt_l3 || (eq_l3 && lt_l2);
			wire eq_h45 = eq_l5 && eq_l4;
			wire lt_h45 = lt_l5 || (eq_l5 && lt_l4);
			wire hi_03 = lt_h23 || (eq_h23 && hi_01);
			wire hi_ok = lt_h45 || (eq_h45 && hi_03);

			wire eh_c = e_valid[gk] && dir_ok && slot_ok && lo_ok && hi_ok;
			always @(posedge clk or posedge grant_rst_high) begin
				if (grant_rst_high)
					entry_hit_r[gk] <= 1'b0;
				else if (flush_r[gk])
					entry_hit_r[gk] <= 1'b0;
				else
					entry_hit_r[gk] <= eh_c;
			end
		end
	endgenerate

	assign hit = slot_nz_r && (|entry_hit_r);
endmodule

`default_nettype wire
