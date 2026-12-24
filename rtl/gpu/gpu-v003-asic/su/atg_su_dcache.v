/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_su_dcache: The SU's data cache: direct-mapped, write-through,
 * read-allocate (unless m_rsp_nocache is set for COHERENT accesses),
 * flash-invalidated; between the LSU's line requests and the MC.
 *
 * ASIC implementation:
 *  - Tag array and split data arrays instantiated as am_bram_sdp SRAM macros
 *    (0 logic before SRAM inputs, dedicated output pipe register -> MemRd=0,
 *    MemIn=0, UnmapMem=0, SRAM latency=2).
 *  - Registered 3-cycle lookup pipeline (IDLE -> LOOKUP1 -> LOOKUP2 -> LOOKUP3)
 *    for <= 12 cmos3 depth and <= 16 fanout at any LINE_BYTES / ADDR_W.
 *  - COHERENT non-allocating L1D: when m_rsp_nocache is asserted on a read
 *    miss response, tag/valid/data fill is suppressed.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_su_dcache #(
	parameter ADDR_W = 32,	/* GPU address width */
	parameter LINE_BYTES = 32,	/* AMB line size: 32 or 64 */
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter DC_BYTES = 1024	/* Size in bytes */
) (
	input wire clk,
	input wire rst_n,
	input wire inv,
	/* AMB client port (design §4.1) */
	input wire u_req_valid,
	output wire u_req_ready,
	input wire u_req_write,
	input wire [ADDR_W-LINE_SHIFT-1:0] u_req_line,
	input wire [LINE_BYTES-1:0] u_req_be,
	input wire [LINE_BYTES*8-1:0] u_req_wdata,
	input wire [7:0] u_req_tag,
	output wire u_rsp_valid,
	output wire u_rsp_write,
	output wire [7:0] u_rsp_tag,
	output wire [LINE_BYTES*8-1:0] u_rsp_rdata,
	output wire u_rsp_error,
	/* AMB client port (design §4.1) */
	output wire m_req_valid,
	input wire m_req_ready,
	output wire m_req_write,
	output wire [ADDR_W-LINE_SHIFT-1:0] m_req_line,
	output wire [LINE_BYTES-1:0] m_req_be,
	output wire [LINE_BYTES*8-1:0] m_req_wdata,
	output wire [7:0] m_req_tag,
	input wire m_rsp_valid,
	input wire m_rsp_write,
	input wire [7:0] m_rsp_tag,
	input wire [LINE_BYTES*8-1:0] m_rsp_rdata,
	input wire m_rsp_error,
	input wire m_rsp_nocache
);
	localparam LA_W = ADDR_W - LINE_SHIFT;
	localparam LB = LINE_BYTES * 8;
	localparam NL = DC_BYTES / LINE_BYTES;
	localparam IW = (NL > 1) ? $clog2(NL) : 1;
	localparam TW = LA_W - IW;
	localparam LB_HALF = LB / 2;
	localparam N_NSL = LB / 4;		/* 4-bit nibble slices (64 for 32B, 128 for 64B) */
	localparam N_B = LINE_BYTES;
	localparam V_SL = (NL >= 8) ? (NL / 8) : 1;
	localparam V_SW = NL / V_SL;
	localparam N_TEQ = (TW + 2) / 3;
	/* Fanout-bounded control tree sizes (<= 6 loads per branch -> <= 12 cmos3 loads) */
	localparam N_L2 = (N_NSL + 5) / 6;	/* 11 for 32B, 22 for 64B */
	localparam N_L1 = (N_L2 + 5) / 6;	/* 2 for 32B, 4 for 64B */

	localparam [2:0]
		IDLE    = 3'd0,
		LOOKUP1 = 3'd1,
		LOOKUP2 = 3'd2,
		LOOKUP3 = 3'd3,
		MREQ    = 3'd4,
		MWAIT   = 3'd5,
		RESP    = 3'd6;

	wire rst_p = !rst_n;

	/* Post-reset non-constant fanout-isolation enable FFs */
	(* keep = "true", equivalent_register_removal = "no" *) reg [15:0] en_dc0, en_dc1, en_dc2, en_dc3, en_dc4;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			en_dc0 <= 16'd0;
			en_dc1 <= 16'd0;
			en_dc2 <= 16'd0;
			en_dc3 <= 16'd0;
			en_dc4 <= 16'd0;
		end else begin
			en_dc0 <= 16'hFFFF;
			en_dc1 <= 16'hFFFF;
			en_dc2 <= 16'hFFFF;
			en_dc3 <= 16'hFFFF;
			en_dc4 <= 16'hFFFF;
		end
	end

	/* Main FSM and replicated per-state / per-slice controls */
	reg [2:0] st;
	(* keep = "true", equivalent_register_removal = "no" *) reg st_idle_r, st_idle_ctl, st_mreq_r, st_mreq_ctl, st_mwait_ctl, st_resp_r, st_resp_ctl;
	(* keep = "true", equivalent_register_removal = "no" *) reg st_lkp1_dlo, st_lkp1_dhi, st_lkp1_tag, st_lkp1_val;
	(* keep = "true", equivalent_register_removal = "no" *) reg st_lkp2_r, st_lkp3_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_L1-1:0] take_l1_q;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_L1-1:0] lkp1_l1_r, mwait_l1_r;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_L2-1:0] st_lkp1_hit_l2, st_lkp1_qwr_l2, q_write_l2;
	(* keep = "true", equivalent_register_removal = "no" *) reg [N_NSL-1:0] st_idle_ns, st_mwait_r_ns, st_mwait_w_ns, r_hit_ns, q_write_ns;
	(* keep = "true", equivalent_register_removal = "no" *) reg [V_SL-1:0] st_mwait_v, q_write_v, q_drop_v;

	/* Request registers */
	(* keep = "true", equivalent_register_removal = "no" *) reg q_write, q_write_ctl, q_write_l2a, q_write_l2b;
	reg q_drop, q_hit_r;
	reg [LA_W-1:0] q_line;
	reg [7:0] q_tag;
	reg r_write, r_error;
	(* keep = "true", equivalent_register_removal = "no" *) reg [IW-1:0] q_idx_dlo, q_idx_dhi, q_idx_tag;
	(* keep = "true", equivalent_register_removal = "no" *) reg [IW-1:0] q_idx_v_sl [0:V_SL-1];
	reg [IW-1:0] q_idx_vhi;

	wire [LINE_BYTES-1:0] q_be_out, q_be_m;
	wire [LB-1:0] q_wdata;
	wire [LB-1:0] dc_wdata_r;
	wire [LB-1:0] merged;

	/* SRAM macros: split data RAM + tag RAM (0 logic before inputs, registered outputs) */
	(* keep = "true", equivalent_register_removal = "no" *) reg wr_data_pend_lo, wr_data_pend_hi, wr_tag_pend;
	wire [LB_HALF-1:0] d_q_lo, d_q_hi;
	wire [TW-1:0] tag_sram_rd;

	am_bram_sdp #(.W(LB_HALF), .ADDR_W(IW)) u_data_lo (
		.clk(clk),
		.we(wr_data_pend_lo),
		.waddr(q_idx_dlo),
		.wdata(dc_wdata_r[LB_HALF-1:0]),
		.re(st_lkp1_dlo),
		.raddr(q_idx_dlo),
		.rdata(d_q_lo)
	);
	am_bram_sdp #(.W(LB_HALF), .ADDR_W(IW)) u_data_hi (
		.clk(clk),
		.we(wr_data_pend_hi),
		.waddr(q_idx_dhi),
		.wdata(dc_wdata_r[LB_HALF +: LB_HALF]),
		.re(st_lkp1_dhi),
		.raddr(q_idx_dhi),
		.rdata(d_q_hi)
	);
	am_bram_sdp #(.W(TW), .ADDR_W(IW)) u_tags (
		.clk(clk),
		.we(wr_tag_pend),
		.waddr(q_idx_tag),
		.wdata(q_line[LA_W-1:IW]),
		.re(st_lkp1_tag),
		.raddr(q_idx_tag),
		.rdata(tag_sram_rd)
	);

	/* Dedicated SRAM output pipeline registers (MemRd == 0) */
	(* dont_touch = "true" *) reg [LB-1:0] d_q_pipe;
	(* dont_touch = "true" *) reg [TW-1:0] q_tag_rd_r;
	always @(posedge clk) begin
		d_q_pipe   <= {d_q_hi, d_q_lo};
		q_tag_rd_r <= tag_sram_rd;
	end

	/* Valid bit array (sliced in groups of V_SW=8 bits for <= 8 fanout) */
	wire [NL-1:0] valid;
	reg [V_SL-1:0] val_q_sl_r;
	reg q_val_r;
	wire mrsp_fill_ok = m_rsp_valid && !m_rsp_error && !m_rsp_nocache;
	genvar gvs, gvi;
	generate
		for (gvs = 0; gvs < V_SL; gvs = gvs + 1) begin : g_val_sl
			wire [35:0] q_idx_pad = {{(36-IW){1'b0}}, q_idx_v_sl[gvs]};
			wire mrsp_ok_sl = mrsp_fill_ok && en_dc4[gvs % 16];
			wire v_set_sl = st_mwait_v[gvs] && mrsp_ok_sl &&
				!q_drop_v[gvs] && !q_write_v[gvs] && (q_idx_pad[35:3] == gvs);
			wire inv_v_sl = inv && en_dc0[gvs % 16];
			for (gvi = 0; gvi < V_SW; gvi = gvi + 1) begin : g_val_bit
				reg valid_bit;
				always @(posedge clk or posedge rst_p) begin
					if (rst_p)
						valid_bit <= 1'b0;
					else if (inv_v_sl)
						valid_bit <= 1'b0;
					else if (v_set_sl && (q_idx_pad[2:0] == gvi[2:0]))
						valid_bit <= 1'b1;
				end
				assign valid[gvs*V_SW + gvi] = valid_bit;
			end
			wire [V_SW-1:0] val_sl = valid[gvs*V_SW +: V_SW];
			always @(posedge clk or posedge rst_p) begin
				if (rst_p)
					val_q_sl_r[gvs] <= 1'b0;
				else if (st_lkp1_val)
					val_q_sl_r[gvs] <= val_sl[q_idx_v_sl[gvs][2:0]];
			end
		end
	endgenerate

	always @(posedge clk or posedge rst_p) begin
		if (rst_p)
			q_val_r <= 1'b0;
		else if (st_lkp2_r)
			q_val_r <= (V_SL > 1) ? val_q_sl_r[q_idx_vhi[IW-1:3]] : val_q_sl_r[0];
	end

	/* Tag compare in LOOKUP3 (flat 2-bit XNOR + balanced AND tree -> <= 8 cmos3) */
	wire [TW-1:0] q_tag_in = q_line[LA_W-1:IW];
	wire [TW-1:0] q_txeq   = ~(q_tag_rd_r ^ q_tag_in);
	wire [N_TEQ-1:0] q_teq_g;
	genvar gteq;
	generate
		for (gteq = 0; gteq < N_TEQ; gteq = gteq + 1) begin : g_teq
			localparam TB = gteq * 3;
			localparam TW_C = (TB + 3 <= TW) ? 3 : (TW - TB);
			assign q_teq_g[gteq] = &q_txeq[TB +: TW_C];
		end
	endgenerate
	wire q_teq_lo = &q_teq_g[N_TEQ/2-1:0];
	wire q_teq_hi = &q_teq_g[N_TEQ-1:N_TEQ/2];
	wire lkp_hit  = q_val_r && !q_drop && !inv && q_teq_lo && q_teq_hi;

	/* 4-bit nibble-sliced datapath registers & muxes (<= 8 loads per enable/select bit) */
	genvar gn;
	generate
		for (gn = 0; gn < N_NSL; gn = gn + 1) begin : g_nib
			localparam integer B_IDX = gn / 2;
			(* shreg_extract = "no" *) reg [3:0] q_wdata_n, r_rdata_n, dc_wdata_n;
			always @(posedge clk) begin
				if (st_idle_ns[gn])
					q_wdata_n <= u_req_wdata[gn*4 +: 4];
				if (st_mwait_r_ns[gn])
					r_rdata_n <= m_rsp_rdata[gn*4 +: 4];
				if (st_mwait_w_ns[gn])
					dc_wdata_n <= q_write_ns[gn] ? merged[gn*4 +: 4] : m_rsp_rdata[gn*4 +: 4];
			end
			assign q_wdata[gn*4 +: 4]     = q_wdata_n;
			assign dc_wdata_r[gn*4 +: 4]  = dc_wdata_n;
			assign merged[gn*4 +: 4]      = q_be_m[B_IDX] ? q_wdata_n : d_q_pipe[gn*4 +: 4];
			assign u_rsp_rdata[gn*4 +: 4] = r_hit_ns[gn] ? d_q_pipe[gn*4 +: 4] : r_rdata_n;
		end
	endgenerate

	genvar gb;
	generate
		for (gb = 0; gb < N_B; gb = gb + 1) begin : g_be
			(* shreg_extract = "no", keep = "true", equivalent_register_removal = "no" *) reg q_be_o_r, q_be_m_r;
			always @(posedge clk) begin
				if (st_idle_ns[gb*2])     q_be_o_r <= u_req_be[gb];
				if (st_idle_ns[gb*2 + 1]) q_be_m_r <= u_req_be[gb];
			end
			assign q_be_out[gb] = q_be_o_r;
			assign q_be_m[gb]   = q_be_m_r;
		end
	endgenerate

	/* SRAM write-pending control */
	wire mrsp_fire    = st_mwait_ctl && m_rsp_valid;
	wire wr_tag_next  = mrsp_fire && !m_rsp_error && !m_rsp_nocache && !q_drop && !inv && !q_write_ctl;
	wire wr_data_next = mrsp_fire && !m_rsp_error && !q_drop && !inv && ((!q_write_ctl && !m_rsp_nocache) || (q_write_ctl && q_hit_r));
	wire wr_data_lo_n = wr_data_next && en_dc0[8];
	wire wr_data_hi_n = wr_data_next && en_dc0[9];

	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			wr_tag_pend     <= 1'b0;
			wr_data_pend_lo <= 1'b0;
			wr_data_pend_hi <= 1'b0;
		end else begin
			wr_tag_pend     <= wr_tag_next;
			wr_data_pend_lo <= wr_data_lo_n;
			wr_data_pend_hi <= wr_data_hi_n;
		end
	end

	/* Balanced control fanout trees for slice enable FFs (<= 6 loads per node) */
	wire take_ctl  = st_idle_ctl && u_req_valid;
	wire mreq_fire = st_mreq_ctl && m_req_ready;
	wire resp_done = st_resp_ctl;

	wire [N_L1-1:0] take_b1, resp_b1, mreq_b1, mrsp_b1;
	genvar gl1;
	generate
		for (gl1 = 0; gl1 < N_L1; gl1 = gl1 + 1) begin : g_l1_w
			assign take_b1[gl1] = take_ctl  && en_dc0[gl1];
			assign resp_b1[gl1] = resp_done && en_dc0[4 + gl1];
			assign mreq_b1[gl1] = mreq_fire && en_dc3[gl1];
			assign mrsp_b1[gl1] = mrsp_fire && en_dc3[4 + gl1];
		end
	endgenerate

	wire [N_L2-1:0] idle_set_l2, idle_clr_l2;
	wire [N_L2-1:0] mwait_r_set_l2, mwait_r_clr_l2;
	wire [N_L2-1:0] mwait_w_set_l2, mwait_w_clr_l2;
	wire [N_L2-1:0] hit_set_l2, hit_clr_l2;
	wire [N_L2-1:0] qwr_ce_l2;
	genvar gl2;
	generate
		for (gl2 = 0; gl2 < N_L2; gl2 = gl2 + 1) begin : g_l2_w
			localparam integer P1 = gl2 / 6;
			wire en_a, en_b;
			if (gl2 < 16) begin : g_en_lo
				assign en_a = en_dc1[gl2];
				assign en_b = en_dc2[gl2];
			end else begin : g_en_hi
				assign en_a = en_dc2[gl2 - 16];
				assign en_b = en_dc3[8 + ((gl2 - 16) % 8)];
			end
			wire en_c = en_dc1[(gl2 + 5) % 16];
			assign idle_clr_l2[gl2]    = take_b1[P1]    && en_a;
			assign idle_set_l2[gl2]    = resp_b1[P1]    && en_a;
			assign mwait_r_set_l2[gl2] = mreq_b1[P1]    && en_a;
			assign mwait_r_clr_l2[gl2] = mrsp_b1[P1]    && en_a;
			assign mwait_w_set_l2[gl2] = mreq_b1[P1]    && en_b;
			assign mwait_w_clr_l2[gl2] = mrsp_b1[P1]    && en_b;
			assign hit_set_l2[gl2]     = lkp1_l1_r[P1]  && en_c;
			assign hit_clr_l2[gl2]     = mwait_l1_r[P1] && en_b;
			assign qwr_ce_l2[gl2]      = take_l1_q[P1]  && en_c;
		end
	endgenerate

	wire take_q_l0  = take_ctl && en_dc0[10];
	wire take_q_l1  = take_ctl && en_dc0[11];
	wire take_q_l2  = take_ctl && en_dc0[12];
	wire take_q_tag = take_ctl && en_dc0[13];
	wire take_q_ctl = take_ctl && en_dc0[14];
	wire take_q_ix0 = take_ctl && en_dc0[15];
	wire take_q_ix1 = take_ctl && en_dc4[8];
	wire take_q_vs0 = take_ctl && en_dc4[9];
	wire take_q_vs1 = take_ctl && en_dc4[10];
	localparam integer LA_S1 = LA_W / 3;
	localparam integer LA_S2 = (LA_W * 2) / 3;
	localparam integer V_HALF = (V_SL > 1) ? (V_SL / 2) : 1;

	integer k1, k2, kn, kv;
	always @(posedge clk or posedge rst_p) begin
		if (rst_p) begin
			st           <= IDLE;
			st_idle_r    <= 1'b1;
			st_idle_ctl  <= 1'b1;
			st_mreq_r    <= 1'b0;
			st_mreq_ctl  <= 1'b0;
			st_mwait_ctl <= 1'b0;
			st_resp_r    <= 1'b0;
			st_resp_ctl  <= 1'b0;
			st_lkp1_dlo  <= 1'b0;
			st_lkp1_dhi  <= 1'b0;
			st_lkp1_tag  <= 1'b0;
			st_lkp1_val  <= 1'b0;
			st_lkp2_r    <= 1'b0;
			st_lkp3_r    <= 1'b0;
			take_l1_q    <= {N_L1{1'b0}};
			lkp1_l1_r      <= {N_L1{1'b0}};
			mwait_l1_r     <= {N_L1{1'b0}};
			st_lkp1_hit_l2 <= {N_L2{1'b0}};
			st_lkp1_qwr_l2 <= {N_L2{1'b0}};
			q_write_l2     <= {N_L2{1'b0}};
			st_idle_ns    <= {N_NSL{1'b1}};
			st_mwait_r_ns <= {N_NSL{1'b0}};
			st_mwait_w_ns <= {N_NSL{1'b0}};
			r_hit_ns      <= {N_NSL{1'b0}};
			q_write_ns    <= {N_NSL{1'b0}};
			st_mwait_v    <= {V_SL{1'b0}};
			q_write_v     <= {V_SL{1'b0}};
			q_drop_v      <= {V_SL{1'b0}};
			q_write     <= 1'b0;
			q_write_ctl <= 1'b0;
			q_write_l2a <= 1'b0;
			q_write_l2b <= 1'b0;
			q_drop   <= 1'b0;
			q_hit_r  <= 1'b0;
			q_line   <= {LA_W{1'b0}};
			q_tag    <= 8'd0;
			r_write  <= 1'b0;
			r_error  <= 1'b0;
			q_idx_dlo <= {IW{1'b0}};
			q_idx_dhi <= {IW{1'b0}};
			q_idx_tag <= {IW{1'b0}};
			q_idx_vhi <= {IW{1'b0}};
			for (kv = 0; kv < V_SL; kv = kv + 1)
				q_idx_v_sl[kv] <= {IW{1'b0}};
		end else begin
			/* Capture request fields on IDLE -> LOOKUP1 (<= 12 FFs per enable!) */
			if (take_q_l0)  q_line[LA_S1-1:0]     <= u_req_line[LA_S1-1:0];
			if (take_q_l1)  q_line[LA_S2-1:LA_S1] <= u_req_line[LA_S2-1:LA_S1];
			if (take_q_l2)  q_line[LA_W-1:LA_S2]  <= u_req_line[LA_W-1:LA_S2];
			if (take_q_tag) q_tag                 <= u_req_tag;
			if (take_q_ctl) begin
				q_write     <= u_req_write;
				q_write_ctl <= u_req_write;
				q_write_l2a <= u_req_write;
				q_write_l2b <= u_req_write;
				r_write     <= u_req_write;
				r_error     <= 1'b0;
			end
			if (take_q_ix0) begin
				q_idx_dlo <= u_req_line[IW-1:0];
				q_idx_dhi <= u_req_line[IW-1:0];
			end
			if (take_q_ix1) begin
				q_idx_tag <= u_req_line[IW-1:0];
				q_idx_vhi <= u_req_line[IW-1:0];
			end
			if (take_q_vs0) begin
				for (kv = 0; kv < V_HALF; kv = kv + 1)
					q_idx_v_sl[kv] <= u_req_line[IW-1:0];
				q_write_v[V_HALF-1:0] <= {V_HALF{u_req_write}};
			end
			if (take_q_vs1) begin
				for (kv = V_HALF; kv < V_SL; kv = kv + 1)
					q_idx_v_sl[kv] <= u_req_line[IW-1:0];
				if (V_SL > V_HALF)
					q_write_v[V_SL-1:V_HALF] <= {(V_SL-V_HALF){u_req_write}};
			end

			if (take_q_ctl) begin
				q_drop   <= 1'b0;
				q_drop_v <= {V_SL{1'b0}};
			end else if (inv) begin
				q_drop   <= 1'b1;
				q_drop_v <= {V_SL{1'b1}};
			end

			/* L1 control registers (aligned 1 cycle after take/mreq) */
			for (k1 = 0; k1 < N_L1; k1 = k1 + 1) begin
				take_l1_q[k1]  <= take_ctl;
				lkp1_l1_r[k1]  <= take_ctl;
				mwait_l1_r[k1] <= mreq_fire;
			end

			/* L2 control registers */
			for (k2 = 0; k2 < N_L2; k2 = k2 + 1) begin
				st_lkp1_hit_l2[k2] <= hit_set_l2[k2];
				st_lkp1_qwr_l2[k2] <= hit_set_l2[k2];
				if (qwr_ce_l2[k2])
					q_write_l2[k2] <= (k2 < (N_L2 / 2)) ? q_write_l2a : q_write_l2b;
			end

			/* Leaf nibble-slice enable FFs (<= 6 FFs per L2 node -> FO <= 12) */
			for (kn = 0; kn < N_NSL; kn = kn + 1) begin
				if (idle_clr_l2[kn / 6])      st_idle_ns[kn] <= 1'b0;
				else if (idle_set_l2[kn / 6]) st_idle_ns[kn] <= 1'b1;

				if (mwait_r_set_l2[kn / 6])      st_mwait_r_ns[kn] <= 1'b1;
				else if (mwait_r_clr_l2[kn / 6]) st_mwait_r_ns[kn] <= 1'b0;

				if (mwait_w_set_l2[kn / 6])      st_mwait_w_ns[kn] <= 1'b1;
				else if (mwait_w_clr_l2[kn / 6]) st_mwait_w_ns[kn] <= 1'b0;

				if (st_lkp1_hit_l2[kn / 6])
					r_hit_ns[kn] <= 1'b1;
				else if (hit_clr_l2[kn / 6])
					r_hit_ns[kn] <= 1'b0;

				if (st_lkp1_qwr_l2[kn / 6])
					q_write_ns[kn] <= q_write_l2[kn / 6];
			end

			/* Default single-cycle pulse clears */
			st_lkp1_dlo <= 1'b0;
			st_lkp1_dhi <= 1'b0;
			st_lkp1_tag <= 1'b0;
			st_lkp1_val <= 1'b0;
			st_lkp2_r   <= 1'b0;
			st_lkp3_r   <= 1'b0;

			if (st_idle_ctl && u_req_valid) begin
				st          <= LOOKUP1;
				st_idle_r   <= 1'b0;
				st_idle_ctl <= 1'b0;
				st_lkp1_dlo <= 1'b1;
				st_lkp1_dhi <= 1'b1;
				st_lkp1_tag <= 1'b1;
				st_lkp1_val <= 1'b1;
			end else if (st_lkp1_val) begin
				st        <= LOOKUP2;
				st_lkp2_r <= 1'b1;
			end else if (st_lkp2_r) begin
				st        <= LOOKUP3;
				st_lkp3_r <= 1'b1;
			end else if (st_lkp3_r) begin
				q_hit_r <= lkp_hit;
				if (!q_write_ctl && lkp_hit) begin
					st          <= RESP;
					st_resp_r   <= 1'b1;
					st_resp_ctl <= 1'b1;
				end else begin
					st          <= MREQ;
					st_mreq_r   <= 1'b1;
					st_mreq_ctl <= 1'b1;
				end
			end else if (st_mreq_ctl && m_req_ready) begin
				st           <= MWAIT;
				st_mreq_r    <= 1'b0;
				st_mreq_ctl  <= 1'b0;
				st_mwait_ctl <= 1'b1;
				st_mwait_v   <= {V_SL{1'b1}};
			end else if (st_mwait_ctl && m_rsp_valid) begin
				r_error      <= m_rsp_error;
				st           <= RESP;
				st_mwait_ctl <= 1'b0;
				st_resp_r    <= 1'b1;
				st_resp_ctl  <= 1'b1;
				st_mwait_v   <= {V_SL{1'b0}};
			end else if (st_resp_ctl) begin
				st          <= IDLE;
				st_resp_r   <= 1'b0;
				st_resp_ctl <= 1'b0;
				st_idle_r   <= 1'b1;
				st_idle_ctl <= 1'b1;
			end
		end
	end

	assign u_req_ready = st_idle_r;
	assign u_rsp_valid = st_resp_r;
	assign u_rsp_write = r_write;
	assign u_rsp_tag   = q_tag;
	assign u_rsp_error = r_error;
	assign m_req_valid = st_mreq_r;
	assign m_req_write = q_write;
	assign m_req_line  = q_line;
	assign m_req_be    = q_be_out;
	assign m_req_wdata = q_wdata;
	assign m_req_tag   = q_tag;

	wire unused_ok = &{1'b0, st, m_rsp_write, m_rsp_tag, q_idx_vhi[2:0],
		en_dc0, en_dc1, en_dc2, en_dc3, en_dc4};
endmodule

`default_nettype wire
