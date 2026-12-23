/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_dc_core: Display Controller core (Stage 2 Base RTL, Verilog-2005, arith-lint = 0).
 *
 * Interface Contract: Class E (valid/ready on all channels, 1-deep skid buffers).
 * Fixed 640x480@60 VGA timing (H_ACTIVE=640, H_TOTAL=800, V_ACTIVE=480, V_TOTAL=525).
 *
 * Boundary Struct Bit-Maps (MSB-first):
 *   _cfg_r        [56:0]  DcConfig   : {enable[56], fb_base[55:16], pitch_bytes[15:0]}
 *   _amb_req_s    [619:0] AmbReq     : {write[619], line[618:585], be[584:521], wdata[520:9],
 *                                       tag[8:1], nocache[0]}
 *   _amb_rsp_r    [522:0] AmbRsp     : {write[522], tag[521:514], rdata[513:2], error[1],
 *                                       nocache[0]}
 *   _fifo_req_s   [513:0] DcFifoReq  : {write[513], clear[512], wdata[511:0]}
 *   _fifo_rdata_r [511:0] bits[512]  : {rdata[511:0]}
 *   _px_s         [58:0]  DcPixelOut : {rgb[58:35], de[34], hs[33], vs[32], tmds[31:2],
 *                                       urgent[1], panic[0]}
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_dc_core (
	input  wire         clk,
	input  wire         rst_n,
	input  wire [56:0]  _cfg_r,
	input  wire         _cfg_r_vld,
	output wire         _cfg_r_rdy,
	output wire [619:0] _amb_req_s,
	output wire         _amb_req_s_vld,
	input  wire         _amb_req_s_rdy,
	input  wire [522:0] _amb_rsp_r,
	input  wire         _amb_rsp_r_vld,
	output wire         _amb_rsp_r_rdy,
	output wire [513:0] _fifo_req_s,
	output wire         _fifo_req_s_vld,
	input  wire         _fifo_req_s_rdy,
	input  wire [511:0] _fifo_rdata_r,
	input  wire         _fifo_rdata_r_vld,
	output wire         _fifo_rdata_r_rdy,
	output wire [58:0]  _px_s,
	output wire         _px_s_vld,
	input  wire         _px_s_rdy
);

	/* ========================================================================
	 * Localparams
	 * ======================================================================== */

	localparam [9:0]  H_ACTIVE_U10     = 10'd640;
	localparam [9:0]  H_LAST_U10       = 10'd799;
	localparam [9:0]  H_SYNC_START     = 10'd655; /* > 655 => >= 656 */
	localparam [9:0]  H_SYNC_END       = 10'd752; /* < 752 */
	localparam [9:0]  V_ACTIVE_U10     = 10'd480;
	localparam [9:0]  V_LAST_U10       = 10'd524;
	localparam [9:0]  V_SYNC_START     = 10'd489; /* > 489 => >= 490 */
	localparam [9:0]  V_SYNC_END       = 10'd492; /* < 492 */
	localparam [5:0]  LINES_PER_ROW_M1 = 6'd39;   /* > 39 => >= 40 */
	localparam [8:0]  V_ACTIVE_U9      = 9'd480;
	localparam [11:0] URGENT_THRESH    = 12'd819;
	localparam [11:0] PANIC_THRESH     = 12'd409;
	localparam [15:0] DEFAULT_PITCH    = 16'd2560;

	/* ========================================================================
	 * Architectural State & Pipeline Registers
	 * ======================================================================== */

	/* Architectural state (DcState) */
	reg         cfg_enable_q;
	reg  [39:0] cfg_fb_base_q;
	reg  [15:0] cfg_pitch_bytes_q;
	reg  [11:0] fifo_words_q;
	reg [511:0] cur_line_q;
	reg [511:0] next_line_buf_q;
	reg   [3:0] px_in_line_q;
	reg   [9:0] h_cnt_q;
	reg   [9:0] v_cnt_q;
	reg   [5:0] dma_col_q;
	reg   [8:0] dma_row_q;
	reg  [31:0] dma_row_base_q;
	reg         waiting_rsp_q;
	reg         line_valid_q;
	reg         next_line_valid_q;
	reg         fifo_pop_pending_q;
	reg         drop_rsp_q;
	reg         drop_fifo_rsp_q;

	/* Stage 0 -> Stage 1 pipeline registers */
	reg         p1_inputs_vld_q;
	reg         p0_scan_ready_q;
	reg         p0_fifo_reset_q;
	reg         p0_need_clear_q;
	reg         p0_push_ok_q;
	reg         p0_not_pop_pending_q;
	reg         p0_consuming_q;
	reg         p0_de_q;
	reg         p0_hs_q;
	reg         p0_vs_q;
	reg         p0_urgent_q;
	reg         p0_panic_q;
	reg         p0_need_pop_q;
	reg         p0_px_active_q;
	reg         p0_fifo_allow_q;
	reg [511:0] p0_push_wdata_q;

	/* Channel non-blocking / already-done flags */
	reg         amb_req_sent_q;
	reg         fifo_req_sent_q;
	reg         px_sent_q;
	reg         amb_rsp_unlatched_q;
	reg         cfg_unlatched_q;
	reg         fifo_rdata_unlatched_q;

	/* Class E 1-deep skid buffers */
	reg  [56:0] cfg_dat_q;
	reg         cfg_vld_q;
	reg  [56:0] cfg_skid_dat_q;
	reg         cfg_skid_vld_q;

	reg [522:0] amb_rsp_dat_q;
	reg         amb_rsp_vld_q;
	reg [522:0] amb_rsp_skid_dat_q;
	reg         amb_rsp_skid_vld_q;

	reg [511:0] fifo_rdata_dat_q;
	reg         fifo_rdata_vld_q;
	reg [511:0] fifo_rdata_skid_dat_q;
	reg         fifo_rdata_skid_vld_q;

	reg [619:0] amb_req_dat_q;
	reg         amb_req_vld_q;
	reg [619:0] amb_req_skid_dat_q;
	reg         amb_req_skid_vld_q;

	reg [513:0] fifo_req_dat_q;
	reg         fifo_req_vld_q;
	reg [513:0] fifo_req_skid_dat_q;
	reg         fifo_req_skid_vld_q;

	reg  [58:0] px_dat_q;
	reg         px_vld_q;
	reg  [58:0] px_skid_dat_q;
	reg         px_skid_vld_q;

	/* ========================================================================
	 * Arithmetic Helper Outputs (arith-lint = 0)
	 * ======================================================================== */

	wire  [10:0] v_cnt_inc;
	wire  [11:0] fifo_words_inc;
	wire  [11:0] fifo_words_dec;
	wire   [5:0] dma_col_inc;
	wire   [8:0] dma_row_inc;
	wire  [31:0] dma_row_base_inc;
	wire   [9:0] h_cnt_inc;
	wire   [3:0] px_in_line_inc;
	wire  [39:0] row_base_pa;
	wire  [33:0] req_line_pa;
	wire [511:0] line_shifted;

	/* ========================================================================
	 * Skid Buffer Handshake & Stage Control
	 * ======================================================================== */

	/* Input channel _cfg_r */
	wire        cfg_any_vld     = cfg_vld_q | cfg_skid_vld_q;
	wire        cfg_v           = cfg_any_vld & cfg_unlatched_q;
	wire [56:0] cfg_sel         = cfg_skid_vld_q ? cfg_skid_dat_q : cfg_dat_q;
	wire [56:0] cfg_mux         = cfg_v ? cfg_sel : 57'd0;
	wire        cfg_in_enable   = cfg_mux[56];
	wire [39:0] cfg_in_fb_base  = cfg_mux[55:16];
	wire [15:0] cfg_in_pitch    = cfg_mux[15:0];

	wire        cfg_enable      = cfg_v ? cfg_in_enable  : cfg_enable_q;
	wire [39:0] cfg_fb_base     = cfg_v ? cfg_in_fb_base : cfg_fb_base_q;
	wire [15:0] cfg_pitch_bytes = cfg_v ? cfg_in_pitch   : cfg_pitch_bytes_q;
	wire [15:0] row_bytes_u16   = (cfg_pitch_bytes == 16'd0) ? DEFAULT_PITCH : cfg_pitch_bytes;
	wire [31:0] row_bytes       = {16'd0, row_bytes_u16};

	/* Input channel _amb_rsp_r */
	wire         amb_rsp_any_vld = amb_rsp_vld_q | amb_rsp_skid_vld_q;
	wire         rsp_v           = amb_rsp_any_vld & amb_rsp_unlatched_q;
	wire [522:0] amb_rsp_sel     = amb_rsp_skid_vld_q ? amb_rsp_skid_dat_q : amb_rsp_dat_q;
	wire [522:0] rsp             = rsp_v ? amb_rsp_sel : 523'd0;
	wire [511:0] rsp_rdata       = rsp[513:2];
	wire         rsp_error       = rsp[1];

	/* Input channel _fifo_rdata_r */
	wire         fifo_rdata_any_vld = fifo_rdata_vld_q | fifo_rdata_skid_vld_q;
	wire         fifo_rdata_rd_en   = fifo_pop_pending_q & fifo_rdata_unlatched_q;
	wire         f_v                = fifo_rdata_rd_en & fifo_rdata_any_vld;
	wire [511:0] fifo_rdata_sel     = fifo_rdata_skid_vld_q ?
	                                  fifo_rdata_skid_dat_q : fifo_rdata_dat_q;
	wire [511:0] fdata              = f_v ? fifo_rdata_sel : 512'd0;

	/* ========================================================================
	 * Stage 0 Combinational Logic (Timing, AMB Req, FIFO Push/Pop Decision)
	 * ======================================================================== */

	wire        h_nonzero      = |h_cnt_q;
	wire        v_nonzero      = |v_cnt_q;
	wire        scan_ready     = cfg_enable & (line_valid_q | h_nonzero | v_nonzero);
	wire        h_wrap         = h_cnt_q > H_LAST_U10;
	wire        v_wrap         = v_cnt_q > V_LAST_U10;
	wire        next_h_zero    = ~scan_ready | h_wrap;
	wire [10:0] v_cnt_u11      = {1'b0, v_cnt_q};
	wire [10:0] next_v_u11     = next_h_zero ? (v_cnt_u11 & {11{~v_wrap}}) : v_cnt_u11;
	wire        frame_wrap     = cfg_enable & h_wrap & (v_cnt_inc == 11'd0 ? 1'b0 : 1'b0);
	/* Note: next_v_u11 check above matches XLS: frame_wrap when h_wrap & next_v == 0 */
	wire [10:0] next_v_after_h = next_h_zero ? (v_wrap ? 11'd0 : v_cnt_inc) : v_cnt_u11;
	wire        frame_wrap_ok  = cfg_enable & h_wrap & (next_v_after_h == 11'd0);
	wire        fifo_reset     = ~cfg_enable | frame_wrap_ok;
	wire        fifo_allow     = ~fifo_reset;
	wire        unused_frame_wrap = frame_wrap | (|next_v_u11);

	wire        h_active_px    = h_cnt_q < H_ACTIVE_U10;
	wire        v_active_ln    = v_cnt_q < V_ACTIVE_U10;
	wire        de             = h_active_px & v_active_ln;
	wire        hs             = ~((h_cnt_q > H_SYNC_START) & (h_cnt_q < H_SYNC_END));
	wire        vs             = ~((v_cnt_q > V_SYNC_START) & (v_cnt_q < V_SYNC_END));
	wire        consuming      = cfg_enable & de & line_valid_q;
	wire        px_active      = de & line_valid_q;

	wire        push_ok        = rsp_v & fifo_allow & ~drop_rsp_q;
	wire [511:0] push_wdata    = rsp_rdata & {512{push_ok & ~rsp_error}};
	wire [11:0] fifo_after_push = push_ok ? fifo_words_inc : fifo_words_q;
	wire        waiting_after_rsp = waiting_rsp_q & ~rsp_v;

	wire        dma_active     = dma_row_q < V_ACTIVE_U9;
	wire        wm_enable      = fifo_allow & dma_active;
	wire        urgent         = wm_enable & (fifo_after_push < URGENT_THRESH);
	wire        panic          = wm_enable & (fifo_after_push < PANIC_THRESH);

	wire        can_req        = fifo_allow & ~waiting_after_rsp & dma_active &
	                             ~fifo_after_push[11];
	wire        col_wrap       = dma_col_inc > LINES_PER_ROW_M1;

	wire        fifo_nonempty  = |fifo_words_q;
	wire        need_pop       = ~push_ok & fifo_allow & ~(line_valid_q & next_line_valid_q) &
	                             ~fifo_pop_pending_q & fifo_nonempty;
	wire        need_clear     = fifo_reset & fifo_nonempty;
	wire        next_waiting   = can_req | waiting_after_rsp;

	/* ========================================================================
	 * Stage 1 Combinational Logic (FIFO Rdata, Double-Buffer Shift, Pixel Out)
	 * ======================================================================== */

	wire        f_use            = f_v & p0_fifo_allow_q & ~drop_fifo_rsp_q;
	wire        fifo_req_needed  = p0_push_ok_q | p0_need_pop_q | p0_need_clear_q;
	wire        line_end         = p0_consuming_q & (px_in_line_q == 4'hF);
	wire        next_pop_pending = p0_need_pop_q | (fifo_pop_pending_q & ~f_v);

	wire  [8:0] px_shift_amt     = {px_in_line_q, 5'h00};
	wire [23:0] rgb              = line_shifted[23:0] & {24{p0_px_active_q}};

	wire        next_cur_v       = p0_fifo_allow_q &
	                               (f_use | (line_end ? next_line_valid_q : line_valid_q));
	wire        next_nb_v        = p0_fifo_allow_q &
	                               (line_end ? (next_line_valid_q & f_use) :
	                                ((~line_valid_q & f_use) ? next_line_valid_q :
	                                 (f_use | next_line_valid_q)));

	/* Stage handshakes */
	wire        p0_idle          = ~p1_inputs_vld_q;
	wire        amb_req_flop_rdy = ~amb_req_skid_vld_q | ~amb_req_vld_q;
	wire        fifo_req_flop_rdy = ~fifo_req_skid_vld_q | ~fifo_req_vld_q;
	wire        px_flop_rdy      = ~px_skid_vld_q | ~px_vld_q;

	wire        p0_outputs_rdy   = amb_req_flop_rdy | amb_req_sent_q | ~can_req;
	wire        p1_outputs_rdy   = (fifo_req_flop_rdy | fifo_req_sent_q | ~fifo_req_needed) &
	                               (px_flop_rdy | px_sent_q | ~p0_scan_ready_q);

	wire        p0_stage_done    = p0_idle & p0_outputs_rdy;
	wire        p1_stage_done    = p1_inputs_vld_q & p1_outputs_rdy;

	/* ========================================================================
	 * Next-State Logic (always @(*))
	 * ======================================================================== */

	reg  [11:0] fifo_words_d;
	reg         fifo_words_en;
	reg [511:0] cur_line_d;
	reg         cur_line_en;
	reg [511:0] next_line_buf_d;
	reg         next_line_buf_en;
	reg   [3:0] px_in_line_d;
	reg         px_in_line_en;
	reg   [5:0] dma_col_d;
	reg         dma_col_en;
	reg   [8:0] dma_row_d;
	reg  [31:0] dma_row_base_d;
	reg         dma_row_en;
	reg   [9:0] h_cnt_d;
	reg   [9:0] v_cnt_d;
	reg         v_cnt_en;
	reg         drop_rsp_d;
	reg         drop_fifo_rsp_d;

	always @(*) begin
		/* fifo_words_q */
		fifo_words_d  = fifo_words_q;
		fifo_words_en = 1'b0;
		if (p0_stage_done) begin
			if (fifo_reset) begin
				fifo_words_d  = 12'd0;
				fifo_words_en = 1'b1;
			end else if (need_pop) begin
				fifo_words_d  = fifo_words_dec;
				fifo_words_en = 1'b1;
			end else if (push_ok) begin
				fifo_words_d  = fifo_words_inc;
				fifo_words_en = 1'b1;
			end
		end

		/* cur_line_q */
		cur_line_d  = cur_line_q;
		cur_line_en = 1'b0;
		if (p1_stage_done) begin
			if (p0_fifo_reset_q) begin
				cur_line_d  = 512'd0;
				cur_line_en = 1'b1;
			end else if (!line_valid_q && f_use) begin
				cur_line_d  = fdata;
				cur_line_en = 1'b1;
			end else if (line_end && next_line_valid_q) begin
				cur_line_d  = next_line_buf_q;
				cur_line_en = 1'b1;
			end else if (line_end && f_use) begin
				cur_line_d  = fdata;
				cur_line_en = 1'b1;
			end else if (line_end) begin
				cur_line_d  = 512'd0;
				cur_line_en = 1'b1;
			end
		end

		/* next_line_buf_q */
		next_line_buf_d  = next_line_buf_q;
		next_line_buf_en = 1'b0;
		if (p1_stage_done) begin
			if (p0_fifo_reset_q) begin
				next_line_buf_d  = 512'd0;
				next_line_buf_en = 1'b1;
			end else if (!line_end && line_valid_q && f_use) begin
				next_line_buf_d  = fdata;
				next_line_buf_en = 1'b1;
			end else if (line_end && !next_line_valid_q) begin
				next_line_buf_d  = 512'd0;
				next_line_buf_en = 1'b1;
			end else if (line_end && next_line_valid_q) begin
				next_line_buf_d  = fdata;
				next_line_buf_en = 1'b1;
			end
		end

		/* px_in_line_q */
		px_in_line_d  = px_in_line_q;
		px_in_line_en = 1'b0;
		if (p1_stage_done) begin
			if (p0_fifo_reset_q) begin
				px_in_line_d  = 4'd0;
				px_in_line_en = 1'b1;
			end else if (p0_consuming_q) begin
				px_in_line_d  = px_in_line_inc;
				px_in_line_en = 1'b1;
			end
		end

		/* dma_col_q */
		dma_col_d  = dma_col_q;
		dma_col_en = 1'b0;
		if (p0_stage_done) begin
			if (fifo_reset) begin
				dma_col_d  = 6'd0;
				dma_col_en = 1'b1;
			end else if (can_req && !col_wrap) begin
				dma_col_d  = dma_col_inc;
				dma_col_en = 1'b1;
			end else if (can_req && col_wrap) begin
				dma_col_d  = 6'd0;
				dma_col_en = 1'b1;
			end
		end

		/* dma_row_q & dma_row_base_q */
		dma_row_d      = dma_row_q;
		dma_row_base_d = dma_row_base_q;
		dma_row_en     = 1'b0;
		if (p0_stage_done) begin
			if (fifo_reset) begin
				dma_row_d      = 9'd0;
				dma_row_base_d = 32'd0;
				dma_row_en     = 1'b1;
			end else if (can_req && col_wrap) begin
				dma_row_d      = dma_row_inc;
				dma_row_base_d = dma_row_base_inc;
				dma_row_en     = 1'b1;
			end
		end

		/* h_cnt_q */
		if (next_h_zero) begin
			h_cnt_d = 10'd0;
		end else begin
			h_cnt_d = h_cnt_inc;
		end

		/* v_cnt_q */
		v_cnt_d  = v_cnt_q;
		v_cnt_en = 1'b0;
		if (p0_stage_done) begin
			if (!scan_ready) begin
				v_cnt_d  = 10'd0;
				v_cnt_en = 1'b1;
			end else if (h_wrap && !v_wrap) begin
				v_cnt_d  = v_cnt_inc[9:0];
				v_cnt_en = 1'b1;
			end else if (h_wrap && v_wrap) begin
				v_cnt_d  = 10'd0;
				v_cnt_en = 1'b1;
			end
		end

		/* drop_rsp_q & drop_fifo_rsp_q */
		drop_rsp_d      = fifo_reset ? next_waiting : (drop_rsp_q & ~rsp_v);
		drop_fifo_rsp_d = p0_fifo_reset_q ? next_pop_pending : (drop_fifo_rsp_q & ~f_v);
	end

	/* ========================================================================
	 * Skid Buffer Control Wires
	 * ======================================================================== */

	wire amb_rsp_pop_en    = p0_stage_done & amb_rsp_unlatched_q;
	wire cfg_pop_en        = p0_stage_done & cfg_unlatched_q;
	wire fifo_rdata_pop_en = p1_stage_done & fifo_rdata_rd_en;

	wire amb_rsp_flop_rdy    = ~amb_rsp_skid_vld_q | ~amb_rsp_vld_q;
	wire cfg_flop_rdy        = ~cfg_skid_vld_q | ~cfg_vld_q;
	wire fifo_rdata_flop_rdy = ~fifo_rdata_skid_vld_q | ~fifo_rdata_vld_q;

	wire amb_rsp_load_en    = _amb_rsp_r_vld & amb_rsp_flop_rdy;
	wire cfg_load_en        = _cfg_r_vld & cfg_flop_rdy;
	wire fifo_rdata_load_en = _fifo_rdata_r_vld & fifo_rdata_flop_rdy;

	wire amb_rsp_skid_load_en    = amb_rsp_vld_q & ~amb_rsp_skid_vld_q & ~amb_rsp_pop_en;
	wire amb_rsp_skid_clr        = amb_rsp_skid_vld_q & amb_rsp_pop_en;
	wire amb_rsp_skid_vld_en     = amb_rsp_skid_load_en | amb_rsp_skid_clr;

	wire cfg_skid_load_en        = cfg_vld_q & ~cfg_skid_vld_q & ~cfg_pop_en;
	wire cfg_skid_clr            = cfg_skid_vld_q & cfg_pop_en;
	wire cfg_skid_vld_en         = cfg_skid_load_en | cfg_skid_clr;

	wire fifo_rdata_skid_load_en = fifo_rdata_vld_q & ~fifo_rdata_skid_vld_q & ~fifo_rdata_pop_en;
	wire fifo_rdata_skid_clr     = fifo_rdata_skid_vld_q & fifo_rdata_pop_en;
	wire fifo_rdata_skid_vld_en  = fifo_rdata_skid_load_en | fifo_rdata_skid_clr;

	wire amb_req_vld_buf         = p0_idle & can_req & ~amb_req_sent_q;
	wire amb_req_load_en         = amb_req_vld_buf & amb_req_flop_rdy;
	wire amb_req_skid_load_en    = amb_req_vld_q & ~amb_req_skid_vld_q & ~_amb_req_s_rdy;
	wire amb_req_skid_clr        = amb_req_skid_vld_q & _amb_req_s_rdy;
	wire amb_req_skid_vld_en     = amb_req_skid_load_en | amb_req_skid_clr;

	wire fifo_req_vld_buf        = p1_inputs_vld_q & fifo_req_needed & ~fifo_req_sent_q;
	wire fifo_req_load_en        = fifo_req_vld_buf & fifo_req_flop_rdy;
	wire fifo_req_skid_load_en   = fifo_req_vld_q & ~fifo_req_skid_vld_q & ~_fifo_req_s_rdy;
	wire fifo_req_skid_clr       = fifo_req_skid_vld_q & _fifo_req_s_rdy;
	wire fifo_req_skid_vld_en    = fifo_req_skid_load_en | fifo_req_skid_clr;

	wire px_vld_buf              = p1_inputs_vld_q & p0_scan_ready_q & ~px_sent_q;
	wire px_load_en              = px_vld_buf & px_flop_rdy;
	wire px_skid_load_en         = px_vld_q & ~px_skid_vld_q & ~_px_s_rdy;
	wire px_skid_clr             = px_skid_vld_q & _px_s_rdy;
	wire px_skid_vld_en          = px_skid_load_en | px_skid_clr;

	wire [619:0] amb_req_buf  = {1'b0, req_line_pa, 64'd0, 512'd0, 8'd0, 1'b1};
	wire [513:0] fifo_req_buf = {p0_push_ok_q, p0_need_clear_q, p0_push_wdata_q};
	wire  [58:0] px_buf       = {rgb, p0_de_q, p0_hs_q, p0_vs_q, {6'd0, rgb},
	                             p0_urgent_q, p0_panic_q};

	/* ========================================================================
	 * Sequential Logic
	 * ======================================================================== */

	always @(posedge clk) begin
		if (p0_stage_done) begin
			p0_scan_ready_q      <= scan_ready;
			p0_fifo_reset_q      <= fifo_reset;
			p0_need_clear_q      <= need_clear;
			p0_push_ok_q         <= push_ok;
			p0_not_pop_pending_q <= ~fifo_pop_pending_q;
			p0_consuming_q       <= consuming;
			p0_de_q              <= de;
			p0_hs_q              <= hs;
			p0_vs_q              <= vs;
			p0_urgent_q          <= urgent;
			p0_panic_q           <= panic;
			p0_need_pop_q        <= need_pop;
			p0_px_active_q       <= px_active;
			p0_fifo_allow_q      <= fifo_allow;
			p0_push_wdata_q      <= push_wdata;
		end
		if (amb_req_skid_load_en)    amb_req_skid_dat_q    <= amb_req_dat_q;
		if (amb_req_load_en)         amb_req_dat_q         <= amb_req_buf;
		if (amb_rsp_skid_load_en)    amb_rsp_skid_dat_q    <= amb_rsp_dat_q;
		if (amb_rsp_load_en)         amb_rsp_dat_q         <= _amb_rsp_r;
		if (cfg_skid_load_en)        cfg_skid_dat_q        <= cfg_dat_q;
		if (cfg_load_en)             cfg_dat_q             <= _cfg_r;
		if (fifo_rdata_skid_load_en) fifo_rdata_skid_dat_q <= fifo_rdata_dat_q;
		if (fifo_rdata_load_en)      fifo_rdata_dat_q      <= _fifo_rdata_r;
		if (fifo_req_skid_load_en)   fifo_req_skid_dat_q   <= fifo_req_dat_q;
		if (fifo_req_load_en)        fifo_req_dat_q        <= fifo_req_buf;
		if (px_skid_load_en)         px_skid_dat_q         <= px_dat_q;
		if (px_load_en)              px_dat_q              <= px_buf;
	end

	always @(posedge clk) begin
		if (!rst_n) begin
			cfg_enable_q           <= 1'b0;
			cfg_fb_base_q          <= 40'd0;
			cfg_pitch_bytes_q      <= 16'd0;
			fifo_words_q           <= 12'd0;
			cur_line_q             <= 512'd0;
			next_line_buf_q        <= 512'd0;
			px_in_line_q           <= 4'd0;
			h_cnt_q                <= 10'd0;
			v_cnt_q                <= 10'd0;
			dma_col_q              <= 6'd0;
			dma_row_q              <= 9'd0;
			dma_row_base_q         <= 32'd0;
			waiting_rsp_q          <= 1'b0;
			line_valid_q           <= 1'b0;
			next_line_valid_q      <= 1'b0;
			fifo_pop_pending_q     <= 1'b0;
			drop_rsp_q             <= 1'b0;
			drop_fifo_rsp_q        <= 1'b0;
			amb_req_sent_q         <= 1'b0;
			fifo_req_sent_q        <= 1'b0;
			px_sent_q              <= 1'b0;
			amb_rsp_unlatched_q    <= 1'b1;
			cfg_unlatched_q        <= 1'b1;
			fifo_rdata_unlatched_q <= 1'b1;
			amb_req_skid_vld_q     <= 1'b0;
			amb_req_vld_q          <= 1'b0;
			amb_rsp_skid_vld_q     <= 1'b0;
			amb_rsp_vld_q          <= 1'b0;
			cfg_skid_vld_q         <= 1'b0;
			cfg_vld_q              <= 1'b0;
			fifo_rdata_skid_vld_q  <= 1'b0;
			fifo_rdata_vld_q       <= 1'b0;
			fifo_req_skid_vld_q    <= 1'b0;
			fifo_req_vld_q         <= 1'b0;
			px_skid_vld_q          <= 1'b0;
			px_vld_q               <= 1'b0;
			p1_inputs_vld_q        <= 1'b0;
		end else begin
			if (p0_stage_done && cfg_v) begin
				cfg_enable_q      <= cfg_in_enable;
				cfg_fb_base_q     <= cfg_in_fb_base;
				cfg_pitch_bytes_q <= cfg_in_pitch;
			end
			if (fifo_words_en)    fifo_words_q    <= fifo_words_d;
			if (cur_line_en)      cur_line_q      <= cur_line_d;
			if (next_line_buf_en) next_line_buf_q <= next_line_buf_d;
			if (px_in_line_en)    px_in_line_q    <= px_in_line_d;
			if (dma_col_en)       dma_col_q       <= dma_col_d;
			if (dma_row_en) begin
				dma_row_q      <= dma_row_d;
				dma_row_base_q <= dma_row_base_d;
			end
			if (p0_stage_done) begin
				waiting_rsp_q <= next_waiting;
				h_cnt_q       <= h_cnt_d;
				drop_rsp_q    <= drop_rsp_d;
			end
			if (v_cnt_en)         v_cnt_q         <= v_cnt_d;
			if (p1_stage_done) begin
				line_valid_q       <= next_cur_v;
				next_line_valid_q  <= next_nb_v;
				fifo_pop_pending_q <= next_pop_pending;
				drop_fifo_rsp_q    <= drop_fifo_rsp_d;
			end

			if (amb_req_load_en || (can_req && p0_stage_done)) begin
				amb_req_sent_q <= amb_req_load_en & ~(can_req & p0_stage_done);
			end
			if (fifo_req_load_en || (fifo_req_needed && p1_stage_done)) begin
				fifo_req_sent_q <= fifo_req_load_en & ~(fifo_req_needed && p1_stage_done);
			end
			if (px_load_en || (p0_scan_ready_q && p1_stage_done)) begin
				px_sent_q <= px_load_en & ~(p0_scan_ready_q && p1_stage_done);
			end

			if ((p0_idle && !amb_rsp_any_vld) || p0_stage_done) begin
				amb_rsp_unlatched_q <= p0_stage_done;
			end
			if ((p0_idle && !cfg_any_vld) || p0_stage_done) begin
				cfg_unlatched_q <= p0_stage_done;
			end
			if ((p1_inputs_vld_q && !fifo_rdata_any_vld && fifo_pop_pending_q) || p1_stage_done) begin
				fifo_rdata_unlatched_q <= p1_stage_done;
			end

			if (amb_req_skid_vld_en)    amb_req_skid_vld_q    <= ~amb_req_skid_vld_q;
			if (amb_req_flop_rdy)       amb_req_vld_q         <= amb_req_vld_buf;
			if (amb_rsp_skid_vld_en)    amb_rsp_skid_vld_q    <= ~amb_rsp_skid_vld_q;
			if (amb_rsp_flop_rdy)       amb_rsp_vld_q         <= _amb_rsp_r_vld;
			if (cfg_skid_vld_en)        cfg_skid_vld_q        <= ~cfg_skid_vld_q;
			if (cfg_flop_rdy)           cfg_vld_q             <= _cfg_r_vld;
			if (fifo_rdata_skid_vld_en) fifo_rdata_skid_vld_q <= ~fifo_rdata_skid_vld_q;
			if (fifo_rdata_flop_rdy)    fifo_rdata_vld_q      <= _fifo_rdata_r_vld;
			if (fifo_req_skid_vld_en)   fifo_req_skid_vld_q   <= ~fifo_req_skid_vld_q;
			if (fifo_req_flop_rdy)      fifo_req_vld_q        <= fifo_req_vld_buf;
			if (px_skid_vld_en)         px_skid_vld_q         <= ~px_skid_vld_q;
			if (px_flop_rdy)            px_vld_q              <= px_vld_buf;

			if (p0_stage_done || p1_stage_done) begin
				p1_inputs_vld_q <= p0_stage_done;
			end
		end
	end

	/* ========================================================================
	 * Arithmetic Module Instantiations (hw_add / hw_shift)
	 * ======================================================================== */

	/* verilator lint_off PINCONNECTEMPTY */
	hw_add #(.W(11)) u_v_cnt_inc (
		.a(v_cnt_u11), .b(11'd1), .ci(1'b0), .s(v_cnt_inc), .co()
	);
	hw_add #(.W(12)) u_fifo_words_inc (
		.a(fifo_words_q), .b(12'd1), .ci(1'b0), .s(fifo_words_inc), .co()
	);
	hw_add #(.W(12)) u_fifo_words_dec (
		.a(fifo_words_q), .b(12'hFFF), .ci(1'b0), .s(fifo_words_dec), .co()
	);
	hw_add #(.W(6)) u_dma_col_inc (
		.a(dma_col_q), .b(6'd1), .ci(1'b0), .s(dma_col_inc), .co()
	);
	hw_add #(.W(40)) u_row_base_pa (
		.a(cfg_fb_base), .b({8'd0, dma_row_base_q}), .ci(1'b0), .s(row_base_pa), .co()
	);
	hw_add #(.W(34)) u_req_line_pa (
		.a(row_base_pa[39:6]), .b({28'd0, dma_col_q}), .ci(1'b0), .s(req_line_pa), .co()
	);
	hw_add #(.W(4)) u_px_in_line_inc (
		.a(px_in_line_q), .b(4'd1), .ci(1'b0), .s(px_in_line_inc), .co()
	);
	hw_add #(.W(9)) u_dma_row_inc (
		.a(dma_row_q), .b(9'd1), .ci(1'b0), .s(dma_row_inc), .co()
	);
	hw_add #(.W(32)) u_dma_row_base_inc (
		.a(dma_row_base_q), .b(row_bytes), .ci(1'b0), .s(dma_row_base_inc), .co()
	);
	hw_add #(.W(10)) u_h_cnt_inc (
		.a(h_cnt_q), .b(10'd1), .ci(1'b0), .s(h_cnt_inc), .co()
	);
	/* verilator lint_on PINCONNECTEMPTY */

	hw_shift #(.W(512), .SW(9), .DIR(1)) u_line_shrl (
		.a(cur_line_q), .amt(px_shift_amt), .left(1'b0), .arith(1'b0), .y(line_shifted)
	);

	/* ========================================================================
	 * Output Assignments
	 * ======================================================================== */

	assign _cfg_r_rdy        = cfg_flop_rdy;
	assign _amb_req_s        = amb_req_skid_vld_q ? amb_req_skid_dat_q : amb_req_dat_q;
	assign _amb_req_s_vld    = amb_req_vld_q | amb_req_skid_vld_q;
	assign _amb_rsp_r_rdy    = amb_rsp_flop_rdy;
	assign _fifo_req_s       = fifo_req_skid_vld_q ? fifo_req_skid_dat_q : fifo_req_dat_q;
	assign _fifo_req_s_vld   = fifo_req_vld_q | fifo_req_skid_vld_q;
	assign _fifo_rdata_r_rdy = fifo_rdata_flop_rdy;
	assign _px_s             = px_skid_vld_q ? px_skid_dat_q : px_dat_q;
	assign _px_s_vld         = px_vld_q | px_skid_vld_q;

	wire unused_ok = &{1'b0, p0_not_pop_pending_q, unused_frame_wrap,
	                   v_cnt_inc[10], row_base_pa[5:0], rsp[522:514], rsp[0],
	                   line_shifted[511:24]};

endmodule

`default_nettype wire
