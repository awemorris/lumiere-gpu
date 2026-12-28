/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_dc_amb_mux: Round-robin N-to-1 AMB client multiplexer for merging
 * multiple atg_dc scanout controllers (N = 1..7) into the single C_DC root
 * port of atg_mc.
 *
 * ASIC implementation (zero bare arithmetic, zero feedthrough, FO <= 16,
 * cmos3 depth <= 12):
 *   - When N == 1, isolates both request (am_skid) and response (1-cycle FF)
 *     channels with zero feedthrough and full 100% throughput.
 *   - When N > 1, uses a thermometer-mask round-robin arbiter with a 2-stage
 *     registered grant fanout tree (s1 -> s2 -> out) and 1-cycle registered
 *     response demux.  Every primary output is driven directly from a FF.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_dc_amb_mux #(
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5,
	parameter N = 1,
	parameter ID_W = 3
) (
	input wire clk,
	input wire rst_n,

	/* Per-DC requesters (packed, DC 0 in low bits) */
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

	/* Merged C_DC AMB root client port */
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
	localparam SLA_W  = ADDR_W - LINE_SHIFT;
	localparam SLB    = LINE_BYTES * 8;
	localparam TAG_LO = 8 - ID_W;

	generate
	if (N == 1) begin : g_pass
		localparam integer REQ_W = 1 + SLA_W + LINE_BYTES + SLB + 8;

		am_skid #(.W(REQ_W), .RST_DATA(0)) u_req_skid (
			.clk(clk),
			.rst_n(rst_n),
			.in_valid(i_req_valid[0]),
			.in_ready(i_req_ready[0]),
			.in_data({i_req_write[0], i_req_line, i_req_be, i_req_wdata, i_req_tag}),
			.out_valid(o_req_valid),
			.out_ready(o_req_ready),
			.out_data({o_req_write, o_req_line, o_req_be, o_req_wdata, o_req_tag})
		);

		reg           r_rsp_valid;
		reg           r_rsp_write;
		reg [7:0]     r_rsp_tag;
		reg [SLB-1:0] r_rsp_rdata;
		reg           r_rsp_error;

		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				r_rsp_valid <= 1'b0;
				r_rsp_write <= 1'b0;
				r_rsp_tag   <= 8'd0;
				r_rsp_error <= 1'b0;
			end else begin
				r_rsp_valid <= o_rsp_valid;
				r_rsp_write <= o_rsp_write;
				r_rsp_tag   <= o_rsp_tag;
				r_rsp_error <= o_rsp_error;
			end
		end

		always @(posedge clk) begin
			r_rsp_rdata <= o_rsp_rdata;
		end

		assign i_rsp_valid[0] = r_rsp_valid;
		assign i_rsp_write    = r_rsp_write;
		assign i_rsp_tag      = r_rsp_tag;
		assign i_rsp_rdata    = r_rsp_rdata;
		assign i_rsp_error    = r_rsp_error;
	end else begin : g_mux
		/*
		 * Thermometer-mask round-robin arbiter (zero bare arithmetic,
		 * parallel prefix decode, depth <= 8 cmos3, FO <= 16 for all N <= 7):
		 * rr_mask[m] == 1 iff requester m >= rr_ptr.
		 * Three replicated rr_mask copies isolate hi_any fanout across
		 * pick (ID_W), pick_oh (N), and next_rr_mask (N).
		 */
		(* keep = "true", dont_touch = "true" *) reg [N-1:0] rr_mask_k;
		(* keep = "true", dont_touch = "true" *) reg [N-1:0] rr_mask_oh;
		(* keep = "true", dont_touch = "true" *) reg [N-1:0] rr_mask_rr;

		wire [N-1:0] hi_req_k  = i_req_valid & rr_mask_k;
		wire [N-1:0] hi_req_oh = i_req_valid & rr_mask_oh;
		wire [N-1:0] hi_req_rr = i_req_valid & rr_mask_rr;

		wire hi_any_k  = |hi_req_k;
		wire hi_any_oh = |hi_req_oh;
		wire hi_any_rr = |hi_req_rr;
		wire lo_any    = |i_req_valid;

		wire [N-1:0] hi_oh, lo_oh;
		assign hi_oh[0] = hi_req_oh[0];
		assign lo_oh[0] = i_req_valid[0];
		genvar goh;
		for (goh = 1; goh < N; goh = goh + 1) begin : g_oh
			assign hi_oh[goh] = hi_req_oh[goh] && !(|hi_req_oh[goh-1:0]);
			assign lo_oh[goh] = i_req_valid[goh] && !(|i_req_valid[goh-1:0]);
		end
		wire [N-1:0] pick_oh = hi_any_oh ? hi_oh : lo_oh;

		reg [ID_W-1:0] hi_pick, lo_pick;
		integer a;
		always @(*) begin
			hi_pick = {ID_W{1'b0}};
			lo_pick = {ID_W{1'b0}};
			for (a = N - 1; a >= 0; a = a - 1) begin
				if (hi_req_k[a]) begin
					/* verilator lint_off WIDTHTRUNC */
					hi_pick = a[ID_W-1:0];
					/* verilator lint_on WIDTHTRUNC */
				end
				if (i_req_valid[a]) begin
					/* verilator lint_off WIDTHTRUNC */
					lo_pick = a[ID_W-1:0];
					/* verilator lint_on WIDTHTRUNC */
				end
			end
		end

		wire            any  = hi_any_k || lo_any;
		wire [ID_W-1:0] pick = hi_any_k ? hi_pick : lo_pick;

		wire hi_wrap = !(|hi_req_rr[N-2:0]);
		wire lo_wrap = !(|i_req_valid[N-2:0]);
		wire [N-1:0] next_hi_rr, next_lo_rr, next_rr_mask;
		assign next_hi_rr[0] = hi_wrap;
		assign next_lo_rr[0] = lo_wrap;
		genvar gm;
		for (gm = 1; gm < N; gm = gm + 1) begin : g_rrm
			assign next_hi_rr[gm] = hi_wrap || (|hi_req_rr[gm-1:0]);
			assign next_lo_rr[gm] = lo_wrap || (|i_req_valid[gm-1:0]);
		end
		assign next_rr_mask = hi_any_rr ? next_hi_rr : next_lo_rr;

		/*
		 * 2-stage registered grant tree (s1 -> s2 -> out):
		 * Invariant: at most one of {s1_v, s2_v, o_req_valid_r} is 1,
		 * except s1_v can be set on the exact cycle o_req_valid_r retires
		 * (o_req_valid_r && o_req_ready).
		 * Replicated control copies keep fanout <= 16 for all N <= 7 and
		 * LINE_BYTES <= 64.
		 */
		(* keep = "true", dont_touch = "true" *) reg s1_v_oh, s1_v_rr0, s1_v_rr1, s1_v_rr2, s1_v_dp;
		(* keep = "true", dont_touch = "true" *) reg s2_v_oh, s2_v_rr0, s2_v_rr1, s2_v_rr2, s2_v_dp;
		(* keep = "true", dont_touch = "true" *) reg o_v_oh,  o_v_rr0,  o_v_rr1,  o_v_rr2,  o_v_dp;
		reg           o_req_valid_r;
		reg [N-1:0]   s1_oh;
		reg [N-1:0]   i_req_ready_r;

		wire grant_fire_oh  = !s1_v_oh  && !s2_v_oh  && (!o_v_oh  || o_req_ready) && any;
		wire grant_fire_rr0 = !s1_v_rr0 && !s2_v_rr0 && (!o_v_rr0 || o_req_ready) && any;
		wire grant_fire_rr1 = !s1_v_rr1 && !s2_v_rr1 && (!o_v_rr1 || o_req_ready) && any;
		wire grant_fire_rr2 = !s1_v_rr2 && !s2_v_rr2 && (!o_v_rr2 || o_req_ready) && any;
		wire grant_fire_dp  = !s1_v_dp  && !s2_v_dp  && (!o_v_dp  || o_req_ready) && any;

		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				rr_mask_k     <= {N{1'b1}};
				rr_mask_oh    <= {N{1'b1}};
				rr_mask_rr    <= {N{1'b1}};
				s1_v_oh       <= 1'b0;
				s1_v_rr0      <= 1'b0;
				s1_v_rr1      <= 1'b0;
				s1_v_rr2      <= 1'b0;
				s1_v_dp       <= 1'b0;
				s2_v_oh       <= 1'b0;
				s2_v_rr0      <= 1'b0;
				s2_v_rr1      <= 1'b0;
				s2_v_rr2      <= 1'b0;
				s2_v_dp       <= 1'b0;
				o_v_oh        <= 1'b0;
				o_v_rr0       <= 1'b0;
				o_v_rr1       <= 1'b0;
				o_v_rr2       <= 1'b0;
				o_v_dp        <= 1'b0;
				o_req_valid_r <= 1'b0;
				s1_oh         <= {N{1'b0}};
				i_req_ready_r <= {N{1'b0}};
			end else begin
				if (grant_fire_rr0) rr_mask_k  <= next_rr_mask;
				if (grant_fire_rr1) rr_mask_oh <= next_rr_mask;
				if (grant_fire_rr2) rr_mask_rr <= next_rr_mask;

				s1_v_oh  <= grant_fire_oh;
				s1_v_rr0 <= grant_fire_rr0;
				s1_v_rr1 <= grant_fire_rr1;
				s1_v_rr2 <= grant_fire_rr2;
				s1_v_dp  <= grant_fire_dp;

				s2_v_oh  <= s1_v_oh;
				s2_v_rr0 <= s1_v_rr0;
				s2_v_rr1 <= s1_v_rr1;
				s2_v_rr2 <= s1_v_rr2;
				s2_v_dp  <= s1_v_dp;

				s1_oh         <= grant_fire_oh ? pick_oh : {N{1'b0}};
				i_req_ready_r <= s1_v_oh ? s1_oh : {N{1'b0}};

				if (s2_v_oh) begin
					o_req_valid_r <= 1'b1;
					o_v_oh        <= 1'b1;
					o_v_rr0       <= 1'b1;
					o_v_rr1       <= 1'b1;
					o_v_rr2       <= 1'b1;
					o_v_dp        <= 1'b1;
				end else if (o_req_ready) begin
					o_req_valid_r <= 1'b0;
					o_v_oh        <= 1'b0;
					o_v_rr0       <= 1'b0;
					o_v_rr1       <= 1'b0;
					o_v_rr2       <= 1'b0;
					o_v_dp        <= 1'b0;
				end
			end
		end

		/* Datapath slice dimensions (each leaf drives <= 4 bits -> FO <= 12) */
		localparam integer WD_SL  = 4;
		localparam integer N_WDSL = SLB / WD_SL;
		localparam integer WD_GSZ = 12;
		localparam integer N_WDG  = (N_WDSL + WD_GSZ - 1) / WD_GSZ;

		localparam integer BE_SL  = 4;
		localparam integer N_BESL = LINE_BYTES / BE_SL;
		localparam integer BE_GSZ = 8;
		localparam integer N_BEG  = (N_BESL + BE_GSZ - 1) / BE_GSZ;

		localparam integer LA_SL  = 4;
		localparam integer N_LASL = (SLA_W + LA_SL - 1) / LA_SL;

		/* Stage-1 group FFs (fanout from grant_fire_dp and pick <= 14) */
		(* keep = "true", dont_touch = "true" *) reg [N_WDG-1:0]       s1_v_wd;
		(* keep = "true", dont_touch = "true" *) reg [N_WDG*ID_W-1:0]  s1_k_wd;
		(* keep = "true", dont_touch = "true" *) reg [N_BEG-1:0]       s1_v_be;
		(* keep = "true", dont_touch = "true" *) reg [N_BEG*ID_W-1:0]  s1_k_be;
		(* keep = "true", dont_touch = "true" *) reg                   s1_v_la;
		(* keep = "true", dont_touch = "true" *) reg [ID_W-1:0]        s1_k_la;

		/* Stage-2 leaf FFs */
		(* keep = "true", dont_touch = "true" *) reg [N_WDSL-1:0]      s2_v_wd;
		(* keep = "true", dont_touch = "true" *) reg [N_WDSL*ID_W-1:0] s2_k_wd;
		(* keep = "true", dont_touch = "true" *) reg [N_BESL-1:0]      s2_v_be;
		(* keep = "true", dont_touch = "true" *) reg [N_BESL*ID_W-1:0] s2_k_be;
		(* keep = "true", dont_touch = "true" *) reg [N_LASL-1:0]      s2_v_la;
		(* keep = "true", dont_touch = "true" *) reg [N_LASL*ID_W-1:0] s2_k_la;
		(* keep = "true", dont_touch = "true" *) reg                   s2_v_ctl;
		(* keep = "true", dont_touch = "true" *) reg [ID_W-1:0]        s2_k_ctl;
		(* keep = "true", dont_touch = "true" *) reg                   s2_v_tag;
		(* keep = "true", dont_touch = "true" *) reg [ID_W-1:0]        s2_k_tag;

		/* Registered outputs (zero feedthrough) */
		reg                o_req_write_r;
		reg [SLA_W-1:0]    o_req_line_r;
		reg [LINE_BYTES-1:0] o_req_be_r;
		reg [SLB-1:0]      o_req_wdata_r;
		reg [7:0]          o_req_tag_r;

		/* Stage-1 group FF updates */
		genvar gwg, gbg;
		for (gwg = 0; gwg < N_WDG; gwg = gwg + 1) begin : g_s1_wd
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					s1_v_wd[gwg] <= 1'b0;
				else
					s1_v_wd[gwg] <= grant_fire_dp;
			end
			always @(posedge clk) begin
				s1_k_wd[gwg*ID_W +: ID_W] <= pick;
			end
		end
		for (gbg = 0; gbg < N_BEG; gbg = gbg + 1) begin : g_s1_be
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					s1_v_be[gbg] <= 1'b0;
				else
					s1_v_be[gbg] <= grant_fire_dp;
			end
			always @(posedge clk) begin
				s1_k_be[gbg*ID_W +: ID_W] <= pick;
			end
		end
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)
				s1_v_la <= 1'b0;
			else
				s1_v_la <= grant_fire_dp;
		end
		always @(posedge clk) begin
			s1_k_la <= pick;
		end

		/* Stage-2 leaf FFs + N:1 muxes + output registers: wdata */
		genvar gws;
		for (gws = 0; gws < N_WDSL; gws = gws + 1) begin : g_wd_sl
			localparam integer GIDX = gws / WD_GSZ;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					s2_v_wd[gws] <= 1'b0;
				else
					s2_v_wd[gws] <= s1_v_wd[GIDX];
			end
			always @(posedge clk) begin
				s2_k_wd[gws*ID_W +: ID_W] <= s1_k_wd[GIDX*ID_W +: ID_W];
			end

			wire [ID_W-1:0] k_ws = s2_k_wd[gws*ID_W +: ID_W];
			reg [WD_SL-1:0] wd_mux;
			integer iw;
			always @(*) begin
				wd_mux = {WD_SL{1'b0}};
				for (iw = 0; iw < N; iw = iw + 1) begin
					if (k_ws == iw[ID_W-1:0])
						wd_mux = i_req_wdata[iw*SLB + gws*WD_SL +: WD_SL];
				end
			end
			always @(posedge clk) begin
				if (s2_v_wd[gws])
					o_req_wdata_r[gws*WD_SL +: WD_SL] <= wd_mux;
			end
		end

		/* Stage-2 leaf FFs + N:1 muxes + output registers: be */
		genvar gbs;
		for (gbs = 0; gbs < N_BESL; gbs = gbs + 1) begin : g_be_sl
			localparam integer GIDX = gbs / BE_GSZ;
			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					s2_v_be[gbs] <= 1'b0;
				else
					s2_v_be[gbs] <= s1_v_be[GIDX];
			end
			always @(posedge clk) begin
				s2_k_be[gbs*ID_W +: ID_W] <= s1_k_be[GIDX*ID_W +: ID_W];
			end

			wire [ID_W-1:0] k_bs = s2_k_be[gbs*ID_W +: ID_W];
			reg [BE_SL-1:0] be_mux;
			integer ib;
			always @(*) begin
				be_mux = {BE_SL{1'b0}};
				for (ib = 0; ib < N; ib = ib + 1) begin
					if (k_bs == ib[ID_W-1:0])
						be_mux = i_req_be[ib*LINE_BYTES + gbs*BE_SL +: BE_SL];
				end
			end
			always @(posedge clk) begin
				if (s2_v_be[gbs])
					o_req_be_r[gbs*BE_SL +: BE_SL] <= be_mux;
			end
		end

		/* Stage-2 leaf FFs + N:1 muxes + output registers: line */
		genvar gls;
		for (gls = 0; gls < N_LASL; gls = gls + 1) begin : g_la_sl
			localparam integer LO = gls * LA_SL;
			localparam integer HI = ((gls + 1) * LA_SL > SLA_W) ? (SLA_W - 1) : ((gls + 1) * LA_SL - 1);
			localparam integer SW = HI - LO + 1;

			always @(posedge clk or negedge rst_n) begin
				if (!rst_n)
					s2_v_la[gls] <= 1'b0;
				else
					s2_v_la[gls] <= s1_v_la;
			end
			always @(posedge clk) begin
				s2_k_la[gls*ID_W +: ID_W] <= s1_k_la;
			end

			wire [ID_W-1:0] k_ls = s2_k_la[gls*ID_W +: ID_W];
			reg [SW-1:0] la_mux;
			integer il;
			always @(*) begin
				la_mux = {SW{1'b0}};
				for (il = 0; il < N; il = il + 1) begin
					if (k_ls == il[ID_W-1:0])
						la_mux = i_req_line[il*SLA_W + LO +: SW];
				end
			end
			always @(posedge clk) begin
				if (s2_v_la[gls])
					o_req_line_r[LO +: SW] <= la_mux;
			end
		end

		/* Stage-2 leaf FFs + N:1 muxes + output registers: write & tag */
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				s2_v_ctl <= 1'b0;
				s2_v_tag <= 1'b0;
			end else begin
				s2_v_ctl <= s1_v_la;
				s2_v_tag <= s1_v_la;
			end
		end
		always @(posedge clk) begin
			s2_k_ctl <= s1_k_la;
			s2_k_tag <= s1_k_la;
		end

		reg       wr_mux;
		reg [7:0] tag_mux;
		integer ic;
		always @(*) begin
			wr_mux  = 1'b0;
			tag_mux = 8'd0;
			for (ic = 0; ic < N; ic = ic + 1) begin
				if (s2_k_ctl == ic[ID_W-1:0])
					wr_mux = i_req_write[ic];
				if (s2_k_tag == ic[ID_W-1:0])
					tag_mux = i_req_tag[ic*8 +: 8];
			end
		end

		always @(posedge clk) begin
			if (s2_v_ctl)
				o_req_write_r <= wr_mux;
			if (s2_v_tag)
				o_req_tag_r <= {s2_k_tag, tag_mux[TAG_LO-1:0]};
		end

		/* Registered response demux (zero feedthrough) */
		reg [N-1:0]   i_rsp_valid_r;
		reg           i_rsp_write_r;
		reg [7:0]     i_rsp_tag_r;
		reg [SLB-1:0] i_rsp_rdata_r;
		reg           i_rsp_error_r;

		integer ri;
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				i_rsp_valid_r <= {N{1'b0}};
				i_rsp_write_r <= 1'b0;
				i_rsp_tag_r   <= 8'd0;
				i_rsp_error_r <= 1'b0;
			end else begin
				for (ri = 0; ri < N; ri = ri + 1)
					i_rsp_valid_r[ri] <= o_rsp_valid && (o_rsp_tag[7:TAG_LO] == ri[ID_W-1:0]);
				i_rsp_write_r <= o_rsp_write;
				i_rsp_tag_r   <= {{ID_W{1'b0}}, o_rsp_tag[TAG_LO-1:0]};
				i_rsp_error_r <= o_rsp_error;
			end
		end
		always @(posedge clk) begin
			i_rsp_rdata_r <= o_rsp_rdata;
		end

		assign i_req_ready = i_req_ready_r;
		assign o_req_valid = o_req_valid_r;
		assign o_req_write = o_req_write_r;
		assign o_req_line  = o_req_line_r;
		assign o_req_be    = o_req_be_r;
		assign o_req_wdata = o_req_wdata_r;
		assign o_req_tag   = o_req_tag_r;

		assign i_rsp_valid = i_rsp_valid_r;
		assign i_rsp_write = i_rsp_write_r;
		assign i_rsp_tag   = i_rsp_tag_r;
		assign i_rsp_rdata = i_rsp_rdata_r;
		assign i_rsp_error = i_rsp_error_r;

		wire unused_ok = &{1'b0, tag_mux[7:TAG_LO]};
	end
	endgenerate
endmodule

`default_nettype wire
