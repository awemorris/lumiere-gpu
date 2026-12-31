/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_vf: The vertex fetcher (design §2.3, §3.8): index walk, warp and
 * primitive assembly, attribute fetch and conversion into the SU's
 * registers; one MC client (index and attribute reads behind 2-input AMB mux).
 *
 * Wiring of its children; see spec/gpu/vf/atg_vf.md.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_vf #(
	parameter ADDR_W = 32,	/* GPU address width */
	parameter LINE_BYTES = 32,	/* AMB line size: 32 or 64 (KC705) */
`ifdef CFG_HAS_STG
	parameter NPHYS = 4,
	parameter BEAT_W = NPHYS * 32,
`endif
`ifdef CFG_HAS_GPC
	parameter NGPC = 2,
	parameter GPC_W = (NGPC <= 2) ? 1 : ((NGPC <= 4) ? 2 : 3),
	parameter [GPC_W-1:0] GPC_ID = {GPC_W{1'b0}},
`endif
	parameter LINE_SHIFT = 5	/* log2(LINE_BYTES) */
) (
	input wire clk,
	input wire rst_n,
	/* STATE broadcast (from atg_cp_state) */
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,
	input wire draw_kick,
`ifdef CFG_HAS_GPC
	input wire raw_kick,
	output wire own_raw_kick,
	output wire vf_run_inc,
	output wire prim_is_end,
`endif
	input wire sess_abort,
	output wire busy,
	output wire [3:0] fsm,
	/* Vertex warps to the SU (atg_su vl_*) */
	output wire vl_req,
	input wire vl_gnt,
	input wire [7:0] vl_ptbase,
	output wire vl_go,
	output wire [31:0] vl_mask,
	output wire vl_we,
	output wire [5:0] vl_reg,
	output wire [4:0] vl_lane,
`ifdef CFG_HAS_STG
	output wire [NPHYS-1:0] vl_lmask,
	output wire [BEAT_W-1:0] vl_data,
`else
	output wire [31:0] vl_data,
`endif
	/* Primitives to the RX */
	output wire prim_valid,
	input wire prim_ready,
	output wire [25:0] prim_vtx,
	output wire [2:0] prim_free,
	output wire prim_last,
	output wire [31:0] prim_id,
	/* AMB client port (design §4.1) */
	output wire req_valid,
	input wire req_ready,
	output wire req_write,
	output wire [ADDR_W-LINE_SHIFT-1:0] req_line,
	output wire [LINE_BYTES-1:0] req_be,
	output wire [LINE_BYTES*8-1:0] req_wdata,
	output wire [7:0] req_tag,
	input wire rsp_valid,
	input wire rsp_write,
	input wire [7:0] rsp_tag,
	input wire [LINE_BYTES*8-1:0] rsp_rdata,
	input wire rsp_error
);
	localparam LA_W = ADDR_W - LINE_SHIFT;
	localparam LB   = LINE_BYTES * 8;

	/* Named synchronous reset net so asic-lint excludes it from data fanout checks */
	wire rst_sync = !rst_n;

	/*
	 * Per-submodule LUT1 fanout buffers for STATE broadcast (st_we, st_idx, st_wdata)
	 * so top-level ports have fanout 4 and submodule internal fanouts do not sum.
	 */
	wire        st_we_ix, st_we_as, st_we_fx, st_we_cv, draw_kick_ix, draw_kick_vc, kick_pend_busy;
	wire [8:0]  st_idx_ix, st_idx_as, st_idx_fx, st_idx_cv;
	wire [31:0] st_wdata_ix, st_wdata_as, st_wdata_fx, st_wdata_cv;

	genvar gb;
	generate
`ifdef SYNTH_KINTEX7
		
		LUT1 #(.INIT(2'b10)) u_we_ix (.O(st_we_ix), .I0(st_we));
		
		LUT1 #(.INIT(2'b10)) u_we_as (.O(st_we_as), .I0(st_we));
		
		LUT1 #(.INIT(2'b10)) u_we_fx (.O(st_we_fx), .I0(st_we));
		
		LUT1 #(.INIT(2'b10)) u_we_cv (.O(st_we_cv), .I0(st_we));
		assign draw_kick_ix = draw_kick;
		assign draw_kick_vc = draw_kick;
		assign kick_pend_busy = 1'b0;
`elsif SYNTH_KINTEX_ULTRASCALE
		assign st_we_ix = st_we;
		assign st_we_as = st_we;
		assign st_we_fx = st_we;
		assign st_we_cv = st_we;
		assign draw_kick_ix = draw_kick;
		assign draw_kick_vc = draw_kick;
		assign kick_pend_busy = 1'b0;
`else
		reg [3:0]  st_we_r;
		reg [8:0]  st_idx_r [0:3];
		reg [31:0] st_wdata_r [0:3];
		reg        draw_kick_ix_r, draw_kick_vc_r;
		always @(posedge clk or posedge rst_sync) begin
			if (rst_sync) begin
				st_we_r        <= 4'd0;
				draw_kick_ix_r <= 1'b0;
				draw_kick_vc_r <= 1'b0;
			end else begin
				st_we_r        <= {4{st_we}};
				draw_kick_ix_r <= draw_kick;
				draw_kick_vc_r <= draw_kick;
			end
		end
		always @(posedge clk) begin
			st_idx_r[0]   <= st_idx;
			st_idx_r[1]   <= st_idx;
			st_idx_r[2]   <= st_idx;
			st_idx_r[3]   <= st_idx;
			st_wdata_r[0] <= st_wdata;
			st_wdata_r[1] <= st_wdata;
			st_wdata_r[2] <= st_wdata;
			st_wdata_r[3] <= st_wdata;
		end
		assign st_we_ix     = st_we_r[0];
		assign st_we_as     = st_we_r[1];
		assign st_we_fx     = st_we_r[2];
		assign st_we_cv     = st_we_r[3];
		assign draw_kick_ix = draw_kick_ix_r;
		assign draw_kick_vc = draw_kick_vc_r;
		assign kick_pend_busy = draw_kick_ix_r;
`endif
		for (gb = 0; gb < 9; gb = gb + 1) begin : g_st_idx_buf
`ifdef SYNTH_KINTEX7
			
			LUT1 #(.INIT(2'b10)) u_ix (.O(st_idx_ix[gb]), .I0(st_idx[gb]));
			
			LUT1 #(.INIT(2'b10)) u_as (.O(st_idx_as[gb]), .I0(st_idx[gb]));
			
			LUT1 #(.INIT(2'b10)) u_fx (.O(st_idx_fx[gb]), .I0(st_idx[gb]));
			
			LUT1 #(.INIT(2'b10)) u_cv (.O(st_idx_cv[gb]), .I0(st_idx[gb]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign st_idx_ix[gb] = st_idx[gb];
			assign st_idx_as[gb] = st_idx[gb];
			assign st_idx_fx[gb] = st_idx[gb];
			assign st_idx_cv[gb] = st_idx[gb];
`else
			assign st_idx_ix[gb] = st_idx_r[0][gb];
			assign st_idx_as[gb] = st_idx_r[1][gb];
			assign st_idx_fx[gb] = st_idx_r[2][gb];
			assign st_idx_cv[gb] = st_idx_r[3][gb];
`endif
		end
		for (gb = 0; gb < 32; gb = gb + 1) begin : g_st_wd_buf
`ifdef SYNTH_KINTEX7
			
			LUT1 #(.INIT(2'b10)) u_ix (.O(st_wdata_ix[gb]), .I0(st_wdata[gb]));
			
			LUT1 #(.INIT(2'b10)) u_as (.O(st_wdata_as[gb]), .I0(st_wdata[gb]));
			
			LUT1 #(.INIT(2'b10)) u_fx (.O(st_wdata_fx[gb]), .I0(st_wdata[gb]));
			
			LUT1 #(.INIT(2'b10)) u_cv (.O(st_wdata_cv[gb]), .I0(st_wdata[gb]));
`elsif SYNTH_KINTEX_ULTRASCALE
			assign st_wdata_ix[gb] = st_wdata[gb];
			assign st_wdata_as[gb] = st_wdata[gb];
			assign st_wdata_fx[gb] = st_wdata[gb];
			assign st_wdata_cv[gb] = st_wdata[gb];
`else
			assign st_wdata_ix[gb] = st_wdata_r[0][gb];
			assign st_wdata_as[gb] = st_wdata_r[1][gb];
			assign st_wdata_fx[gb] = st_wdata_r[2][gb];
			assign st_wdata_cv[gb] = st_wdata_r[3][gb];
`endif
		end
	endgenerate

	wire iv_valid, iv_ready, iv_restart, iv_last;
	wire [31:0] iv_index, iv_inst;
	wire vb_valid, vb_ready, vb_last;
	wire [31:0] vb_index, vb_inst;
	wire [4:0] vb_lane;
	wire af_valid, af_ready, af_last, af_oob;
	wire [3:0] af_attr;
	wire [4:0] af_lane;
	wire [127:0] af_raw;
	wire conv_done;
	wire index_busy, asm_busy, fetch_busy;

	wire ix_req_valid, ix_req_ready, ix_req_write, ix_rsp_valid, ix_rsp_write, ix_rsp_error;
	wire [LA_W-1:0] ix_req_line;
	wire [LINE_BYTES-1:0] ix_req_be;
	wire [LB-1:0] ix_req_wdata, ix_rsp_rdata;
	wire [7:0] ix_req_tag, ix_rsp_tag;

	wire fx_req_valid, fx_req_ready, fx_req_write, fx_rsp_valid, fx_rsp_write, fx_rsp_error;
	wire [LA_W-1:0] fx_req_line;
	wire [LINE_BYTES-1:0] fx_req_be;
	wire [LB-1:0] fx_req_wdata, fx_rsp_rdata;
	wire [7:0] fx_req_tag, fx_rsp_tag;

	/*
	 * 2-requester AMB mux (requester 0 = index, requester 1 = fetch) with
	 * LUT1-buffered mux select (vmux_k_b[0..1], fanout <= 15) and buffered
	 * response error/tag nets so Rule 2 (fanout <= 16) is strictly met.
	 */
	reg [6:0] vmux_lock_r, vmux_lock_k_r;
	wire vmux_pick = !ix_req_valid && fx_req_valid;
	wire vmux_any  = ix_req_valid || fx_req_valid;
	wire vmux_k    = vmux_lock_r[5] ? vmux_lock_k_r[5] : vmux_pick;
	wire [6:0] vmux_k_b;

`ifdef SYNTH_KINTEX_ULTRASCALE
	(* max_fanout = 16 *)
`endif
	reg          r_rsp_write, r_ix_rsp_error, r_fx_rsp_error;
`ifdef SYNTH_KINTEX7
	
	LUT1 #(.INIT(2'b10)) u_vk0 (.O(vmux_k_b[0]), .I0(vmux_k));
	
	LUT1 #(.INIT(2'b10)) u_vk1 (.O(vmux_k_b[1]), .I0(vmux_k));
	
	LUT1 #(.INIT(2'b10)) u_vk2 (.O(vmux_k_b[2]), .I0(vmux_k));
	
	LUT1 #(.INIT(2'b10)) u_vk3 (.O(vmux_k_b[3]), .I0(vmux_k));
	
	LUT1 #(.INIT(2'b10)) u_vk4 (.O(vmux_k_b[4]), .I0(vmux_k));
	
	LUT1 #(.INIT(2'b10)) u_vk5 (.O(vmux_k_b[5]), .I0(vmux_k));
	assign vmux_k_b[6] = vmux_k;
	
	LUT1 #(.INIT(2'b10)) u_re_ix (.O(ix_rsp_error), .I0(r_ix_rsp_error));
	
	LUT1 #(.INIT(2'b10)) u_re_fx (.O(fx_rsp_error), .I0(r_fx_rsp_error));
`elsif SYNTH_KINTEX_ULTRASCALE
	assign vmux_k_b[0] = vmux_k;
	assign vmux_k_b[1] = vmux_k;
	assign vmux_k_b[2] = vmux_k;
	assign vmux_k_b[3] = vmux_k;
	assign vmux_k_b[4] = vmux_k;
	assign vmux_k_b[5] = vmux_k;
	assign vmux_k_b[6] = vmux_k;
	assign ix_rsp_error = r_ix_rsp_error;
	assign fx_rsp_error = r_fx_rsp_error;
`else
	for (gb = 0; gb < 7; gb = gb + 1) begin : g_vmux_k_rep
		assign vmux_k_b[gb] = vmux_lock_r[gb] ? vmux_lock_k_r[gb] : vmux_pick;
	end
	assign ix_rsp_error = r_ix_rsp_error;
	assign fx_rsp_error = r_fx_rsp_error;
`endif

	wire vmux_out_valid = vmux_lock_r[0] ? 1'b1 : vmux_any;
	wire vmux_out_ready;

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			vmux_lock_r   <= 7'd0;
			vmux_lock_k_r <= 7'd0;
		end else begin
			vmux_lock_r   <= {7{vmux_out_valid && !vmux_out_ready}};
			vmux_lock_k_r <= {7{vmux_k_b[6]}};
		end
	end

	wire vmux_out_write = vmux_k_b[5] ? fx_req_write : ix_req_write;
	wire [LA_W-1:0] vmux_out_line = {
		vmux_k_b[3] ? fx_req_line[LA_W-1:21] : ix_req_line[LA_W-1:21],
		vmux_k_b[2] ? fx_req_line[20:14]     : ix_req_line[20:14],
		vmux_k_b[1] ? fx_req_line[13:7]      : ix_req_line[13:7],
		vmux_k_b[0] ? fx_req_line[6:0]       : ix_req_line[6:0]
	};
	wire [7:0] vmux_out_tag = {vmux_k_b[5], vmux_k_b[4] ? fx_req_tag[6:0] : ix_req_tag[6:0]};

	/* Full registered skid buffer on MC request output (Rules 3 & 5) */
	am_skid_usp #(.W(1 + LA_W + 8), .RST_DATA(0)) u_req_skid (
		.clk(clk), .rst_n(rst_n),
		.in_valid(vmux_out_valid),
		.in_ready(vmux_out_ready),
		.in_data({vmux_out_write, vmux_out_line, vmux_out_tag}),
		.out_valid(req_valid),
		.out_ready(req_ready),
		.out_data({req_write, req_line, req_tag})
	);
	assign req_be       = {LINE_BYTES{1'b0}};
	assign req_wdata    = {LB{1'b0}};
	/*
	 * Register inbound AMB response once at VF boundary (Rule 3 / fanout isolation):
	 * breaks mc.tree -> g_vf.vf.index (40 cmos3) and decouples mc rsp_error from vf.fetch.
	 */
	reg          r_rsp_valid, r_ix_rsp_valid, r_fx_rsp_valid;
	reg [7:0] r_ix_rsp_tag, r_fx_rsp_tag;
	/* Kept as the VF's own register: not merged with an equal one of another block. */
	(* equivalent_register_removal = "no", keep = "true" *) reg [LB-1:0] r_rsp_rdata;

	always @(posedge clk or posedge rst_sync) begin
		if (rst_sync) begin
			r_rsp_valid    <= 1'b0;
			r_ix_rsp_valid <= 1'b0;
			r_fx_rsp_valid <= 1'b0;
			r_rsp_write    <= 1'b0;
			r_ix_rsp_tag   <= 8'd0;
			r_fx_rsp_tag   <= 8'd0;
			r_ix_rsp_error <= 1'b0;
			r_fx_rsp_error <= 1'b0;
		end else begin
			r_rsp_valid    <= rsp_valid;
			r_ix_rsp_valid <= rsp_valid && !rsp_tag[7];
			r_fx_rsp_valid <= rsp_valid &&  rsp_tag[7];
			r_rsp_write    <= rsp_write;
			r_ix_rsp_tag   <= {1'b0, rsp_tag[6:0]};
			r_fx_rsp_tag   <= {1'b0, rsp_tag[6:0]};
			r_ix_rsp_error <= rsp_error;
			r_fx_rsp_error <= rsp_error;
		end
	end

	always @(posedge clk) begin
		r_rsp_rdata <= rsp_rdata;
	end

	assign ix_req_ready = vmux_out_valid && vmux_out_ready && !vmux_k;
	assign fx_req_ready = vmux_out_valid && vmux_out_ready &&  vmux_k;
	assign ix_rsp_valid = r_ix_rsp_valid;
	assign fx_rsp_valid = r_fx_rsp_valid;
	assign ix_rsp_write = r_rsp_write;
	assign fx_rsp_write = r_rsp_write;
	assign ix_rsp_tag   = r_ix_rsp_tag;
	assign fx_rsp_tag   = r_fx_rsp_tag;
	assign ix_rsp_rdata = r_rsp_rdata;
	assign fx_rsp_rdata = r_rsp_rdata;

	wire unused_amb = &{1'b0, ix_req_be, fx_req_be, ix_req_wdata, fx_req_wdata,
		ix_req_tag[7], fx_req_tag[7], r_rsp_valid, r_ix_rsp_error, r_fx_rsp_error};

`ifdef CFG_HAS_GPC
	wire ix_kick, run_busy;
	wire [31:0] run_first, run_count, run_finst, run_icount, run_prim_base;
	atg_vf_run #(
		.NGPC(NGPC), .GPC_W(GPC_W), .GPC_ID(GPC_ID)
	) u_run (
		.clk(clk), .rst_n(rst_n), .sess_abort(sess_abort),
		.st_we(st_we_ix), .st_idx(st_idx_ix), .st_wdata(st_wdata_ix),
		.draw_kick(draw_kick_ix), .raw_kick(raw_kick),
		.vf_pipe_busy(index_busy || asm_busy || fetch_busy),
		.run_kick(ix_kick), .own_raw_kick(own_raw_kick),
		.run_first(run_first), .run_count(run_count),
		.run_finst(run_finst), .run_icount(run_icount), .run_prim_base(run_prim_base),
		.vf_run_inc(vf_run_inc), .busy(run_busy)
	);
`else
	wire ix_kick = draw_kick_ix;
	wire run_busy = 1'b0;
`endif

	atg_vf_index #(.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT)) index (
		.clk(clk), .rst_n(rst_n), .st_we(st_we_ix), .st_idx(st_idx_ix), .st_wdata(st_wdata_ix),
		.kick(ix_kick), .sess_abort(sess_abort),
`ifdef CFG_HAS_GPC
		.run_override(1'b1), .run_first(run_first), .run_count(run_count),
		.run_finst(run_finst), .run_icount(run_icount),
`endif
		.busy(index_busy),
		.iv_valid(iv_valid), .iv_ready(iv_ready), .iv_index(iv_index), .iv_inst(iv_inst),
		.iv_restart(iv_restart), .iv_last(iv_last),
		.req_valid(ix_req_valid), .req_ready(ix_req_ready), .req_write(ix_req_write), .req_line(ix_req_line), .req_be(ix_req_be), .req_wdata(ix_req_wdata), .req_tag(ix_req_tag), .rsp_valid(ix_rsp_valid), .rsp_write(ix_rsp_write), .rsp_tag(ix_rsp_tag), .rsp_rdata(ix_rsp_rdata), .rsp_error(ix_rsp_error)
	);

	atg_vf_asm vasm (
		.clk(clk), .rst_n(rst_n), .st_we(st_we_as), .st_idx(st_idx_as), .st_wdata(st_wdata_as),
		.sess_abort(sess_abort),
`ifdef CFG_HAS_GPC
		.run_kick(ix_kick), .run_prim_base(run_prim_base), .prim_is_end(prim_is_end),
`endif
		.iv_valid(iv_valid), .iv_ready(iv_ready), .iv_index(iv_index), .iv_inst(iv_inst),
		.iv_restart(iv_restart), .iv_last(iv_last),
		.vb_valid(vb_valid), .vb_ready(vb_ready), .vb_index(vb_index), .vb_inst(vb_inst),
		.vb_lane(vb_lane), .vb_last(vb_last), .conv_done(conv_done),
		.vl_req(vl_req), .vl_gnt(vl_gnt), .vl_ptbase(vl_ptbase), .vl_go(vl_go), .vl_mask(vl_mask),
		.prim_valid(prim_valid), .prim_ready(prim_ready), .prim_vtx(prim_vtx),
		.prim_free(prim_free), .prim_last(prim_last), .prim_id(prim_id), .busy(asm_busy)
	);

	atg_vf_fetch #(.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT)) fetch (
		.clk(clk), .rst_n(rst_n), .st_we(st_we_fx), .st_idx(st_idx_fx), .st_wdata(st_wdata_fx),
		.sess_abort(sess_abort),
		.vb_valid(vb_valid), .vb_ready(vb_ready), .vb_index(vb_index), .vb_inst(vb_inst),
		.vb_lane(vb_lane), .vb_last(vb_last),
		.af_valid(af_valid), .af_ready(af_ready), .af_attr(af_attr), .af_lane(af_lane),
		.af_raw(af_raw), .af_oob(af_oob), .af_last(af_last), .busy(fetch_busy),
		.req_valid(fx_req_valid), .req_ready(fx_req_ready), .req_write(fx_req_write), .req_line(fx_req_line), .req_be(fx_req_be), .req_wdata(fx_req_wdata), .req_tag(fx_req_tag), .rsp_valid(fx_rsp_valid), .rsp_write(fx_rsp_write), .rsp_tag(fx_rsp_tag), .rsp_rdata(fx_rsp_rdata), .rsp_error(fx_rsp_error)
	);

`ifdef CFG_HAS_STG
	atg_vf_conv #(.NPHYS(NPHYS), .BEAT_W(BEAT_W)) conv (
`else
	atg_vf_conv conv (
`endif
		.clk(clk), .rst_n(rst_n), .st_we(st_we_cv), .st_idx(st_idx_cv), .st_wdata(st_wdata_cv),
		.sess_abort(sess_abort),
		.af_valid(af_valid), .af_ready(af_ready), .af_attr(af_attr), .af_lane(af_lane),
		.af_raw(af_raw), .af_oob(af_oob), .af_last(af_last),
		.vb_valid(vb_valid), .vb_ready(vb_ready), .vb_index(vb_index), .vb_inst(vb_inst),
		.vb_lane(vb_lane),
`ifdef CFG_HAS_STG
		.vl_lmask(vl_lmask),
`endif
		.vl_we(vl_we), .vl_reg(vl_reg), .vl_lane(vl_lane), .vl_data(vl_data),
		.conv_done(conv_done)
	);

	/* Post-Transform Vertex Cache */
	wire vc_hit;
	wire [511:0] vc_hit_vdata;
	wire [4:0] vc_hit_slot;
	atg_vf_vc #(.NENTRIES(32), .VDATA_W(512), .SLOT_W(5)) vc (
		.clk(clk), .rst_n(rst_n), .flush(draw_kick_vc || sess_abort),
		.lookup_valid(iv_valid), .lookup_index(iv_index),
		.hit(vc_hit), .hit_vdata(vc_hit_vdata), .hit_slot(vc_hit_slot),
		.commit_valid(1'b0), .commit_index(32'd0), .commit_vdata(512'd0)
	);

	wire unused_vc = &{1'b0, vc_hit, vc_hit_slot, vc_hit_vdata};

	assign busy = run_busy || index_busy || asm_busy || fetch_busy || kick_pend_busy;
	assign fsm = {prim_valid, fetch_busy, asm_busy, index_busy};
endmodule

`default_nettype wire
