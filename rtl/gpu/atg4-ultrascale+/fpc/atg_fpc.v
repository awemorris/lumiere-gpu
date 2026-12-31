/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_fpc: The fixed pipeline complex: the vertex fetcher (atg_vf), the
 * rasterizer (atg_rx) and the ROP (atg_rop), each with its STATE pipe, and
 * the paths between them.  A primitive waits until the vertex warp of its
 * PT block has ended (pt_done).  With HAS_PT the post-transform buffer (PT,
 * atg_su_pt) and its allocator are here as well: the VF takes a block with
 * the grant of a vertex warp, the SU sends the exports and the end of the
 * warp over pt_exp_*, and the RX reads.  With LINK_FF (which needs HAS_PT)
 * the links to the SUs have one stage of flip-flops in here: the signals of
 * the VF's and of the RX's link all take the same stage, so that vl_go and
 * fl_go stay behind the last write; the exports to the PT and to the ROP
 * pass a skid each (the RX is busy while the PT's holds one), and ex_next
 * passes a register.  Absent units (HAS_* = 0) drive constants.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_fpc #(
	parameter HAS_VF = 1,
	parameter HAS_RX = 1,
	parameter HAS_ROP = 1,
	parameter HAS_SU = 1,	/* a shader unit exists: RX starts warps */
	parameter ADDR_W = 32,	/* unit address width */
	parameter LINE_BYTES = 64,
	parameter LINE_SHIFT = 6,
	parameter PATH_REGS = 0,	/* registers on VF -> RX and RX -> ROP */
	parameter RX_ENABLE_MSAA = 0,
	parameter RX_MSAA_SAMPLES = 1,
	parameter RX_ENABLE_EARLY_Z = 0,
	parameter RX_COARSE_SCAN = 0,
	parameter RX_ENABLE_CPOLY = 0,
	parameter RX_ENABLE_MULTIVIEWPORT = 0,
	parameter MAX_VIEWPORTS = 1,
	parameter MAX_FB_LAYERS = 1,
	parameter ROP_STENCIL = 1,
	parameter [3:0] MRT_COUNT = 4'd1,
	parameter ROP_ENABLE_DEPTH32F = 0,
	parameter ROP_ENABLE_DEPTH24_S8 = 0,
	parameter ROP_ENABLE_DEPTH16 = 0,
	parameter HAS_ROP_FBLEND = 0,
	parameter HAS_ROP_PACK = 0,
	parameter HAS_FMT_RGB565 = 0,
	parameter ENABLE_DEPTH_BOUNDS = 0,
	parameter HAS_DS_CACHE = 0,
	parameter HAS_PT = 0,	/* 1: the PT is in here (one STC); 0: outside, pt_rd..pt_done and vl_ptbase */
	parameter NPHYS = 8,	/* physical lanes of the SU */
	parameter GRP_W = 2,	/* log2(32/NPHYS) */
	parameter PT_ENTRIES = 64,
	parameter VARY_WORDS = 16,
`ifdef CFG_HAS_STG
	parameter BEAT_W = NPHYS * 32,
`endif
`ifdef CFG_HAS_GPC
	parameter NGPC = 2,
	parameter GPC_W = (NGPC <= 2) ? 1 : ((NGPC <= 4) ? 2 : 3),
	parameter [GPC_W-1:0] GPC_ID = {GPC_W{1'b0}},
	parameter MSG_W = 2792,
`endif
	parameter LINK_FF = 0	/* 1: flip-flops on the four links to the SUs */
) (
	input wire clk,
	input wire rst_n,
	input wire sess_abort,
	/* STATE writes, kicks and status (atg_cp) */
	input wire st_we,
	input wire [8:0] st_idx,
	input wire [31:0] st_wdata,
	input wire draw_kick,
	input wire raw_kick,
	input wire occ_clear,
	output wire [39:0] occ_count,
	input wire up_busy,	/* registered: the VF, the RX or a SU works */
	input wire flush_hint,	/* the CP waits for the ROP */
	output wire vf_busy,
	output wire rx_busy,
	output wire rop_busy,
	output reg draw_kick_ack,
	output reg raw_kick_ack,
	output wire [3:0] vf_fsm,
	output wire [3:0] rx_fsm,
	output wire [3:0] rop_fsm,
	/* Link 1: vertex warps to the SU */
	output wire vl_req,
	input wire vl_gnt,
	input wire [7:0] vl_ptbase,
	output wire vl_we,
	output wire [5:0] vl_reg,
	output wire [4:0] vl_lane,
`ifdef CFG_HAS_STG
	output wire [NPHYS-1:0] vl_lmask,
	output wire [BEAT_W-1:0] vl_data,
`else
	output wire [31:0] vl_data,
`endif
	output wire vl_go,
	output wire [31:0] vl_mask,
	/* Link 2: fragment warps to the SU */
	output wire fl_req,
	input wire fl_gnt,
	output wire fl_we,
	output wire [5:0] fl_reg,
	output wire [4:0] fl_lane,
`ifdef CFG_HAS_STG
	output wire [NPHYS-1:0] fl_lmask,
	output wire [BEAT_W-1:0] fl_data,
`else
	output wire [31:0] fl_data,
`endif
	output wire fl_pw_we,
	output wire [11:0] fl_pw_addr,
`ifdef CFG_HAS_STG
	output wire [3:0] fl_pw_wmask,
	output wire [127:0] fl_pw_data,
`else
	output wire [31:0] fl_pw_data,
`endif
	output wire fl_go,
	output wire [31:0] fl_mask,
	output wire [95:0] fl_info,
	/* PT: read port, entry return, ended blocks */
	output wire pt_rd,
	output wire [7:0] pt_idx,
	output wire [6:0] pt_word,
	input wire [31:0] pt_rdata,
	output wire pt_free,
	output wire [7:0] pt_free_idx,
	input wire [7:0] pt_done,
	/* Link 4: fragment exports from the SU */
	input wire ex_valid,
	output wire ex_ready,
	input wire [15:0] ex_seq,
	input wire [31:0] ex_xy,
	input wire [3:0] ex_mask,
	input wire [511:0] ex_color,
	input wire [511:0] ex_color1,
	input wire ex_has_src1,
	input wire [127:0] ex_depth,
	input wire ex_last,
	input wire [166:0] ex_aux,
	output wire [15:0] ex_next,
	/* Mesh triangles from the SU */
	input wire mesh_valid,
	output wire mesh_ready,
	input wire [701:0] mesh_tri,
	input wire mesh_last,
	input wire [15:0] mesh_id,
	/* Memory port of the VF (AMB) */
	output wire v_req_valid,
	input wire v_req_ready,
	output wire v_req_write,
	output wire [ADDR_W-LINE_SHIFT-1:0] v_req_line,
	output wire [LINE_BYTES-1:0] v_req_be,
	output wire [LINE_BYTES*8-1:0] v_req_wdata,
	output wire [7:0] v_req_tag,
	input wire v_rsp_valid,
	input wire v_rsp_write,
	input wire [7:0] v_rsp_tag,
	input wire [LINE_BYTES*8-1:0] v_rsp_rdata,
	input wire v_rsp_error,
	/* Memory port of the ROP (AMB) */
	output wire r_req_valid,
	input wire r_req_ready,
	output wire r_req_write,
	output wire [ADDR_W-LINE_SHIFT-1:0] r_req_line,
	output wire [LINE_BYTES-1:0] r_req_be,
	output wire [LINE_BYTES*8-1:0] r_req_wdata,
	output wire [7:0] r_req_tag,
	input wire r_rsp_valid,
	input wire r_rsp_write,
	input wire [7:0] r_rsp_tag,
	input wire [LINE_BYTES*8-1:0] r_rsp_rdata,
	input wire r_rsp_error,
	/* HAS_PT: the PT block of the warp that vl_go starts, scrub */
	output wire [7:0] vl_go_ptbase,
	input wire scrub,
	output wire pt_scrub_busy,
	/* Link 3: vertex exports from the SU (HAS_PT) */
	input wire pt_exp_valid,
	output wire pt_exp_ready,
	input wire pt_exp_end,	/* the end of a vertex warp; no data */
	input wire [2:0] pt_exp_blk,
	input wire [GRP_W-1:0] pt_exp_grp,
	input wire [6:0] pt_exp_word,
	input wire [NPHYS-1:0] pt_exp_mask,
`ifdef CFG_HAS_GPC
	input wire [NPHYS*32-1:0] pt_exp_data,
	/* Primitive ring interface (Type C) */
	output wire pr_tx_valid,
	input wire pr_tx_ready,
	output wire [NGPC-1:0] pr_tx_dst_mask,
	output wire [MSG_W-1:0] pr_tx_msg,
	input wire pr_rx_valid,
	input wire [GPC_W-1:0] pr_rx_src,
	input wire [MSG_W-1:0] pr_rx_msg,
	output wire pr_lret_valid,
	input wire pr_lret_ready,
	output wire [GPC_W-1:0] pr_lret_dst,
	input wire pr_tx_ret_valid,
	input wire [GPC_W-1:0] pr_tx_ret_dst
`else
	input wire [NPHYS*32-1:0] pt_exp_data
`endif
);
	/* The inner ends of the links to the SUs (the FPC's side of the
	 * flip-flops of g_link_ff). */
	wire vl_req_i, vl_gnt_i, vl_we_i, vl_go_i;
	wire [5:0] vl_reg_i;
	wire [4:0] vl_lane_i;
`ifdef CFG_HAS_STG
	wire [NPHYS-1:0] vl_lmask_i;
	wire [BEAT_W-1:0] vl_data_i;
	wire [31:0] vl_mask_i;
`else
	wire [31:0] vl_data_i, vl_mask_i;
`endif
	wire [7:0] vl_go_ptbase_i;
	wire fl_req_i, fl_gnt_i, fl_we_i, fl_pw_we_i, fl_go_i;
	wire [5:0] fl_reg_i;
	wire [4:0] fl_lane_i;
`ifdef CFG_HAS_STG
	wire [NPHYS-1:0] fl_lmask_i;
	wire [BEAT_W-1:0] fl_data_i;
	wire [3:0] fl_pw_wmask_i;
	wire [127:0] fl_pw_data_i;
	wire [31:0] fl_mask_i;
`else
	wire [31:0] fl_data_i, fl_pw_data_i, fl_mask_i;
`endif
	wire [11:0] fl_pw_addr_i;
	wire [95:0] fl_info_i;
	wire pxq_valid, pxq_ready, pxq_end;	/* exports to the PT */
	wire [2:0] pxq_blk;
	wire [GRP_W-1:0] pxq_grp;
	wire [6:0] pxq_word;
	wire [NPHYS-1:0] pxq_mask;
	wire [NPHYS*32-1:0] pxq_data;
	wire pt_exp_wait;	/* a word waits in the skid */
	wire rx_busy_i;
	assign rx_busy = rx_busy_i || pt_exp_wait;
	wire exq_valid, exq_ready, exq_has_src1, exq_last;	/* exports to the ROP */
	wire [15:0] exq_seq, exq_next;
	wire [31:0] exq_xy;
	wire [3:0] exq_mask;
	wire [511:0] exq_color, exq_color1;
	wire [127:0] exq_depth;
	wire [166:0] exq_aux;
	/* VF -> RX (a primitive waits until the vertex warp of its PT block has
	 * ended: pt_done, atg_su_pt). */
	wire vf_prim_valid, vf_prim_ready, vf_prim_last;
	wire [25:0] vf_prim_vtx;
	wire [31:0] vf_prim_id;
	wire [2:0] vf_prim_free;
	wire prim_valid, prim_ready, prim_last, rx_prim_ready;
	/* The VF's request and PT base, the RX's PT accesses, the ended blocks. */
	wire vf_vl_req;
	wire [7:0] vf_vl_ptbase;
	wire rx_pt_rd, rx_pt_free;
	wire [7:0] rx_pt_idx, rx_pt_free_idx;
	wire [6:0] rx_pt_word;
	wire [31:0] rx_pt_rdata;
`ifdef CFG_HAS_STG
	wire [BEAT_W-1:0] rx_pt_rdata_w;
`endif
	wire [7:0] blk_done;
	reg [7:0] pt_done_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			pt_done_r <= 8'd0;
		else if (sess_abort)
			pt_done_r <= 8'd0;
		else
			pt_done_r <= blk_done;
	end
	wire [25:0] prim_vtx;
	wire [31:0] prim_id;
	wire prim_ok = pt_done_r[prim_vtx[7:5]];
	wire [2:0] prim_free;
	/* Early Fragment Tests handshake: RX <-> ROP (PSO.dw15[20]) */
	wire eds_req_valid, eds_req_ready, eds_req_front, eds_rsp_valid;
	wire [31:0] eds_req_xy;
	wire [15:0] eds_req_smask, eds_rsp_smask;
	wire [511:0] eds_req_sdepth;
	wire [11:0] eds_req_layer;
	/* RX -> ROP. */
	wire rx_dx_valid, rx_dx_ready, rx_dx_last;
	wire [15:0] rx_dx_seq;
	wire [31:0] rx_dx_xy;
	wire [3:0] rx_dx_mask;
	wire [127:0] rx_dx_depth;
	wire dx_valid, dx_ready, dx_last, ord_valid;
	wire [15:0] dx_seq, ord_seq;
	wire [31:0] dx_xy;
	wire [3:0] dx_mask;
	wire [127:0] dx_depth;

	generate
	if (HAS_PT != 0 && HAS_VF != 0 && HAS_RX != 0) begin : g_pt
		wire pt_ok;
		wire [7:0] pt_base;
		/* A block is taken with the grant and named again with vl_go. */
		reg vl_hold;		/* from the grant to vl_go */
		reg [7:0] vl_blk;	/* pt_base at the grant */
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				vl_hold <= 1'b0;
				vl_blk <= 8'd0;
			end else if (sess_abort) begin
				vl_hold <= 1'b0;
				vl_blk <= 8'd0;
			end else if (vl_gnt_i) begin
				vl_hold <= 1'b1;
				vl_blk <= pt_base;
			end else if (vl_go_i) begin
				vl_hold <= 1'b0;
			end
		end
		assign vl_req_i = vf_vl_req && pt_ok && !vl_hold;
		assign vl_go_ptbase_i = vl_blk;
		assign vf_vl_ptbase = pt_base;

		atg_su_pt #(
			.NPHYS(NPHYS), .NWARPS(2), .WARP_W(1), .GRP_W(GRP_W),
			.UOP_W(113), .PT_ENTRIES(PT_ENTRIES), .VARY_WORDS(VARY_WORDS), .SHARED_PT(1)
		) pt (
			.clk(clk), .rst_n(rst_n), .sess_abort(sess_abort),
			.x_valid(1'b0), .x_warp(1'b0), .x_grp({GRP_W{1'b0}}),
			.x_uop(113'd0), .x_b({(NPHYS*32){1'b0}}), .x_mask({(2*NPHYS){1'b0}}), .x_info(32'd0),
			.pt_exp_valid(pxq_valid), .pt_exp_ready(pxq_ready),
			.pt_exp_end(pxq_end), .pt_exp_blk(pxq_blk),
			.pt_exp_grp(pxq_grp), .pt_exp_word(pxq_word),
			.pt_exp_mask(pxq_mask), .pt_exp_data(pxq_data),
			.pt_rd(rx_pt_rd), .pt_idx(rx_pt_idx), .pt_word(rx_pt_word), .pt_rdata(rx_pt_rdata),
`ifdef CFG_HAS_STG
			.pt_rdata_w(rx_pt_rdata_w),
`else
			.pt_rdata_w(),
`endif
			.pt_free(rx_pt_free), .pt_free_idx(rx_pt_free_idx),
			.pt_ok(pt_ok), .pt_take(vl_gnt_i), .pt_warp(1'b0),
			.pt_base(pt_base), .vl_go(vl_go_i), .vl_mask(vl_mask_i), .pt_done(blk_done),
			.wc_end(1'b0), .wc_warp(1'b0),
			.scrub(scrub), .scrub_busy(pt_scrub_busy)
		);

		assign pt_rd = 1'b0;
		assign pt_idx = 8'd0;
		assign pt_word = 7'd0;
		assign pt_free = 1'b0;
		assign pt_free_idx = 8'd0;
		wire unused_pt = &{1'b0, vl_ptbase, pt_rdata, pt_done};

`ifndef SYNTHESIS
		/* The block of a warp without lanes would be free again at vl_go, and
		 * the end of the warp would then mark its next owner. */
		always @(posedge clk) begin
			if (vl_go_i && vl_mask_i == 32'd0) begin
				$display("ERROR [atg_fpc]: vertex warp without lanes");
				$fatal(1);
			end
		end
`endif
	end else begin : g_no_pt
		assign vl_req_i = vf_vl_req;
		assign vf_vl_ptbase = vl_ptbase;
		assign vl_go_ptbase_i = 8'd0;
		assign pt_rd = rx_pt_rd;
		assign pt_idx = rx_pt_idx;
		assign pt_word = rx_pt_word;
		assign pt_free = rx_pt_free;
		assign pt_free_idx = rx_pt_free_idx;
		assign rx_pt_rdata = pt_rdata;
`ifdef CFG_HAS_STG
		assign rx_pt_rdata_w = {NPHYS{pt_rdata}};
`endif
		assign blk_done = pt_done;
		assign pt_scrub_busy = 1'b0;
		assign pxq_ready = 1'b0;
		wire unused_no_pt = &{1'b0, scrub, pxq_valid, pxq_end, pxq_blk, pxq_grp,
			pxq_word, pxq_mask, pxq_data};
	end

	if (LINK_FF != 0) begin : g_link_ff
		/* VF -> SU and RX -> SU, one stage each way; the valid bits are
		 * cleared by an abort. */
		reg vl_req_r, vl_we_r, vl_go_r, vl_gnt_r;
		reg [5:0] vl_reg_r;
		reg [4:0] vl_lane_r;
`ifdef CFG_HAS_STG
		reg [NPHYS-1:0] vl_lmask_r;
		reg [BEAT_W-1:0] vl_data_r;
		reg [31:0] vl_mask_r;
`else
		reg [31:0] vl_data_r, vl_mask_r;
`endif
		reg [7:0] vl_go_ptbase_r;
		reg fl_req_r, fl_we_r, fl_pw_we_r, fl_go_r, fl_gnt_r;
		reg [5:0] fl_reg_r;
		reg [4:0] fl_lane_r;
`ifdef CFG_HAS_STG
		reg [NPHYS-1:0] fl_lmask_r;
		reg [BEAT_W-1:0] fl_data_r;
		reg [3:0] fl_pw_wmask_r;
		reg [127:0] fl_pw_data_r;
		reg [31:0] fl_mask_r;
`else
		reg [31:0] fl_data_r, fl_pw_data_r, fl_mask_r;
`endif
		reg [11:0] fl_pw_addr_r;
		reg [95:0] fl_info_r;
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				{vl_req_r, vl_we_r, vl_go_r, vl_gnt_r} <= 4'd0;
				{fl_req_r, fl_we_r, fl_pw_we_r, fl_go_r, fl_gnt_r} <= 5'd0;
			end else if (sess_abort) begin
				{vl_req_r, vl_we_r, vl_go_r, vl_gnt_r} <= 4'd0;
				{fl_req_r, fl_we_r, fl_pw_we_r, fl_go_r, fl_gnt_r} <= 5'd0;
			end else begin
				{vl_req_r, vl_we_r, vl_go_r, vl_gnt_r} <= {vl_req_i, vl_we_i, vl_go_i, vl_gnt};
				{fl_req_r, fl_we_r, fl_pw_we_r, fl_go_r, fl_gnt_r} <=
					{fl_req_i, fl_we_i, fl_pw_we_i, fl_go_i, fl_gnt};
			end
		end
		always @(posedge clk) begin
			vl_reg_r <= vl_reg_i;
			vl_lane_r <= vl_lane_i;
`ifdef CFG_HAS_STG
			vl_lmask_r <= vl_lmask_i;
`endif
			vl_data_r <= vl_data_i;
			vl_mask_r <= vl_mask_i;
			vl_go_ptbase_r <= vl_go_ptbase_i;
			fl_reg_r <= fl_reg_i;
			fl_lane_r <= fl_lane_i;
`ifdef CFG_HAS_STG
			fl_lmask_r <= fl_lmask_i;
			fl_pw_wmask_r <= fl_pw_wmask_i;
`endif
			fl_data_r <= fl_data_i;
			fl_pw_addr_r <= fl_pw_addr_i;
			fl_pw_data_r <= fl_pw_data_i;
			fl_mask_r <= fl_mask_i;
			fl_info_r <= fl_info_i;
		end
		assign vl_req = vl_req_r;
		assign vl_gnt_i = vl_gnt_r;
		assign vl_we = vl_we_r;
		assign vl_reg = vl_reg_r;
		assign vl_lane = vl_lane_r;
`ifdef CFG_HAS_STG
		assign vl_lmask = vl_lmask_r;
`endif
		assign vl_data = vl_data_r;
		assign vl_go = vl_go_r;
		assign vl_mask = vl_mask_r;
		assign vl_go_ptbase = vl_go_ptbase_r;
		assign fl_req = fl_req_r;
		assign fl_gnt_i = fl_gnt_r;
		assign fl_we = fl_we_r;
		assign fl_reg = fl_reg_r;
		assign fl_lane = fl_lane_r;
`ifdef CFG_HAS_STG
		assign fl_lmask = fl_lmask_r;
		assign fl_pw_wmask = fl_pw_wmask_r;
`endif
		assign fl_data = fl_data_r;
		assign fl_pw_we = fl_pw_we_r;
		assign fl_pw_addr = fl_pw_addr_r;
		assign fl_pw_data = fl_pw_data_r;
		assign fl_go = fl_go_r;
		assign fl_mask = fl_mask_r;
		assign fl_info = fl_info_r;

		/* SU -> PT: not cleared by an abort, as the SU's own FIFO is not. */
		atg_ex_rt_skid #(.WIDTH(1 + 3 + GRP_W + 7 + NPHYS + NPHYS*32), .SL_S(7)) u_exp (
			.clk(clk), .rst_n(rst_n), .flush(1'b0),
			.in_valid(pt_exp_valid), .in_ready(pt_exp_ready),
			.in_data({pt_exp_end, pt_exp_blk, pt_exp_grp, pt_exp_word, pt_exp_mask, pt_exp_data}),
			.out_valid(pxq_valid), .out_ready(pxq_ready),
			.out_data({pxq_end, pxq_blk, pxq_grp, pxq_word, pxq_mask, pxq_data})
		);
		assign pt_exp_wait = pxq_valid;

		/* SU -> ROP: one quad a beat, and the next number back. */
		atg_ex_rt_skid #(.WIDTH(1373), .SL_S(7)) u_ex (
			.clk(clk), .rst_n(rst_n), .flush(sess_abort),
			.in_valid(ex_valid), .in_ready(ex_ready),
			.in_data({ex_seq, ex_xy, ex_mask, ex_color, ex_color1, ex_has_src1, ex_depth, ex_aux, ex_last}),
			.out_valid(exq_valid), .out_ready(exq_ready),
			.out_data({exq_seq, exq_xy, exq_mask, exq_color, exq_color1, exq_has_src1, exq_depth, exq_aux, exq_last})
		);
		reg [15:0] ex_next_r;
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)
				ex_next_r <= 16'd0;
			else if (sess_abort)
				ex_next_r <= 16'd0;
			else
				ex_next_r <= exq_next;
		end
		assign ex_next = ex_next_r;

`ifndef SYNTHESIS
		/* A link's writes come between its grant and its go, and the next
		 * grant comes after the go. */
		reg vl_open, fl_open;	/* granted, the go not yet out */
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				vl_open <= 1'b0;
				fl_open <= 1'b0;
			end else if (sess_abort) begin
				vl_open <= 1'b0;
				fl_open <= 1'b0;
			end else begin
				if ((vl_we && !vl_open) || (vl_gnt && vl_open)) begin
					$display("ERROR [atg_fpc]: VF to SU link out of order");
					$fatal(1);
				end
				if (((fl_we || fl_pw_we) && !fl_open) || (fl_gnt && fl_open)) begin
					$display("ERROR [atg_fpc]: RX to SU link out of order");
					$fatal(1);
				end
				if (vl_gnt)
					vl_open <= 1'b1;
				else if (vl_go)
					vl_open <= 1'b0;
				if (fl_gnt)
					fl_open <= 1'b1;
				else if (fl_go)
					fl_open <= 1'b0;
			end
		end
`endif
	end else begin : g_link_direct
		assign vl_req = vl_req_i;
		assign vl_gnt_i = vl_gnt;
		assign vl_we = vl_we_i;
		assign vl_reg = vl_reg_i;
		assign vl_lane = vl_lane_i;
`ifdef CFG_HAS_STG
		assign vl_lmask = vl_lmask_i;
`endif
		assign vl_data = vl_data_i;
		assign vl_go = vl_go_i;
		assign vl_mask = vl_mask_i;
		assign vl_go_ptbase = vl_go_ptbase_i;
		assign fl_req = fl_req_i;
		assign fl_gnt_i = fl_gnt;
		assign fl_we = fl_we_i;
		assign fl_reg = fl_reg_i;
		assign fl_lane = fl_lane_i;
`ifdef CFG_HAS_STG
		assign fl_lmask = fl_lmask_i;
		assign fl_pw_wmask = fl_pw_wmask_i;
`endif
		assign fl_data = fl_data_i;
		assign fl_pw_we = fl_pw_we_i;
		assign fl_pw_addr = fl_pw_addr_i;
		assign fl_pw_data = fl_pw_data_i;
		assign fl_go = fl_go_i;
		assign fl_mask = fl_mask_i;
		assign fl_info = fl_info_i;
		assign pxq_valid = pt_exp_valid;
		assign pt_exp_ready = pxq_ready;
		assign pxq_end = pt_exp_end;
		assign pxq_blk = pt_exp_blk;
		assign pxq_grp = pt_exp_grp;
		assign pxq_word = pt_exp_word;
		assign pxq_mask = pt_exp_mask;
		assign pxq_data = pt_exp_data;
		assign pt_exp_wait = 1'b0;
		assign exq_valid = ex_valid;
		assign ex_ready = exq_ready;
		assign exq_seq = ex_seq;
		assign exq_xy = ex_xy;
		assign exq_mask = ex_mask;
		assign exq_color = ex_color;
		assign exq_color1 = ex_color1;
		assign exq_has_src1 = ex_has_src1;
		assign exq_depth = ex_depth;
		assign exq_aux = ex_aux;
		assign exq_last = ex_last;
		assign ex_next = exq_next;
	end

`ifdef CFG_HAS_GPC
	wire        vf_run_inc;
	wire        vf_own_raw_kick;
	wire        vf_prim_is_end;
	wire        prim_is_end;
`endif
	if (PATH_REGS != 0) begin : g_path_reg
`ifdef CFG_HAS_GPC
		atg_ex_rt_skid #(.WIDTH(63), .SL_S(7)) u_prim_rep (
			.clk(clk), .rst_n(rst_n), .flush(sess_abort),
			.in_valid(vf_prim_valid), .in_ready(vf_prim_ready),
			.in_data({vf_prim_id, vf_prim_vtx, vf_prim_free, vf_prim_last, vf_prim_is_end}),
			.out_valid(prim_valid), .out_ready(prim_ready),
			.out_data({prim_id, prim_vtx, prim_free, prim_last, prim_is_end})
		);
`else
		atg_ex_rt_skid #(.WIDTH(62), .SL_S(7)) u_prim_rep (
			.clk(clk), .rst_n(rst_n), .flush(sess_abort),
			.in_valid(vf_prim_valid), .in_ready(vf_prim_ready),
			.in_data({vf_prim_id, vf_prim_vtx, vf_prim_free, vf_prim_last}),
			.out_valid(prim_valid), .out_ready(prim_ready),
			.out_data({prim_id, prim_vtx, prim_free, prim_last})
		);
`endif
		atg_ex_rt_skid #(.WIDTH(181), .SL_S(7)) u_dx_rep (
			.clk(clk), .rst_n(rst_n), .flush(sess_abort),
			.in_valid(rx_dx_valid), .in_ready(rx_dx_ready),
			.in_data({rx_dx_seq, rx_dx_xy, rx_dx_mask, rx_dx_depth, rx_dx_last}),
			.out_valid(dx_valid), .out_ready(dx_ready),
			.out_data({dx_seq, dx_xy, dx_mask, dx_depth, dx_last})
		);
	end else begin : g_path_direct
		assign prim_valid    = vf_prim_valid;
		assign vf_prim_ready = prim_ready;
		assign prim_vtx      = vf_prim_vtx;
		assign prim_id       = vf_prim_id;
		assign prim_free     = vf_prim_free;
		assign prim_last     = vf_prim_last;
`ifdef CFG_HAS_GPC
		assign prim_is_end   = vf_prim_is_end;
`endif
		assign dx_valid      = rx_dx_valid;
		assign rx_dx_ready   = dx_ready;
		assign dx_seq        = rx_dx_seq;
		assign dx_xy         = rx_dx_xy;
		assign dx_mask       = rx_dx_mask;
		assign dx_depth      = rx_dx_depth;
		assign dx_last       = rx_dx_last;
	end

	if (HAS_VF != 0) begin : g_vf
		wire        vf_st_we_u;
		wire [8:0]  vf_st_idx_u;
		wire [31:0] vf_st_wdata_u;
		wire        vf_draw_kick_u;
		wire        vf_raw_kick_u;
		wire        vf_sess_abort_u;
		wire        vf_rst_n_u;
		atg_cp_st_pipe #(.IDX_W(9), .CTRL_W(3)) u_vf_st_pipe (
			.clk(clk), .rst_n(rst_n),
			.in_we(st_we), .in_idx(st_idx), .in_wdata(st_wdata), .in_ctrl({sess_abort, raw_kick, draw_kick}),
			.out_we(vf_st_we_u), .out_idx(vf_st_idx_u), .out_wdata(vf_st_wdata_u), .out_ctrl({vf_sess_abort_u, vf_raw_kick_u, vf_draw_kick_u}),
			.out_rst_n(vf_rst_n_u)
		);

`ifdef CFG_HAS_GPC
		atg_vf #(.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .NPHYS(NPHYS), .BEAT_W(BEAT_W), .NGPC(NGPC), .GPC_W(GPC_W), .GPC_ID(GPC_ID), .LINE_SHIFT(LINE_SHIFT)) vf (
`elsif CFG_HAS_STG
		atg_vf #(.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .NPHYS(NPHYS), .BEAT_W(BEAT_W), .LINE_SHIFT(LINE_SHIFT)) vf (
`else
		atg_vf #(.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT)) vf (
`endif
			.clk(clk), .rst_n(vf_rst_n_u), .sess_abort(vf_sess_abort_u), .st_we(vf_st_we_u), .st_idx(vf_st_idx_u), .st_wdata(vf_st_wdata_u),
`ifdef CFG_HAS_GPC
			.raw_kick(vf_raw_kick_u), .own_raw_kick(vf_own_raw_kick), .vf_run_inc(vf_run_inc), .prim_is_end(vf_prim_is_end),
`endif
			.draw_kick(vf_draw_kick_u), .busy(vf_busy), .fsm(vf_fsm),
			.vl_req(vf_vl_req), .vl_gnt(vl_gnt_i), .vl_ptbase(vf_vl_ptbase), .vl_go(vl_go_i),
			.vl_mask(vl_mask_i), .vl_we(vl_we_i), .vl_reg(vl_reg_i), .vl_lane(vl_lane_i),
`ifdef CFG_HAS_STG
			.vl_lmask(vl_lmask_i),
`endif
			.vl_data(vl_data_i),
			.prim_valid(vf_prim_valid), .prim_ready(vf_prim_ready), .prim_vtx(vf_prim_vtx),
			.prim_id(vf_prim_id), .prim_free(vf_prim_free), .prim_last(vf_prim_last),
			.req_valid(v_req_valid), .req_ready(v_req_ready),
			.req_write(v_req_write), .req_line(v_req_line),
			.req_be(v_req_be),
			.req_wdata(v_req_wdata),
			.req_tag(v_req_tag),
			.rsp_valid(v_rsp_valid), .rsp_write(v_rsp_write), .rsp_tag(v_rsp_tag),
			.rsp_rdata(v_rsp_rdata), .rsp_error(v_rsp_error)
		);
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)
				draw_kick_ack <= 1'b0;
			else
				draw_kick_ack <= vf_draw_kick_u;
		end
	end else begin : g_no_vf
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)
				draw_kick_ack <= 1'b0;
			else
				draw_kick_ack <= draw_kick;
		end
		assign vf_busy = 1'b0;
		assign vf_fsm = 4'd0;
		assign vf_vl_req = 1'b0;
		assign vl_go_i = 1'b0;
		assign vl_mask_i = 32'd0;
		assign vl_we_i = 1'b0;
		assign vl_reg_i = 6'd0;
		assign vl_lane_i = 5'd0;
`ifdef CFG_HAS_STG
		assign vl_lmask_i = {NPHYS{1'b0}};
		assign vl_data_i = {BEAT_W{1'b0}};
`else
		assign vl_data_i = 32'd0;
`endif
		assign vf_prim_valid = 1'b0;
		assign vf_prim_vtx = 26'd0;
		assign vf_prim_id = 32'd0;
		assign vf_prim_free = 3'd0;
		assign vf_prim_last = 1'b0;
		assign v_req_valid = 1'b0;
		assign v_req_write = 1'b0;
		assign v_req_line = {(ADDR_W-LINE_SHIFT){1'b0}};
		assign v_req_be = {LINE_BYTES{1'b0}};
		assign v_req_wdata = {LINE_BYTES*8{1'b0}};
		assign v_req_tag = 8'd0;
`ifdef CFG_HAS_GPC
		assign vf_run_inc = 1'b0;
		assign vf_own_raw_kick = 1'b0;
		assign vf_prim_is_end = 1'b0;
`endif
		wire unused_vf = &{1'b0, draw_kick, raw_kick, vl_gnt_i, vf_vl_ptbase, vf_prim_ready,
			v_req_ready, v_rsp_valid, v_rsp_write, v_rsp_tag, v_rsp_rdata, v_rsp_error};
	end

	if (HAS_RX != 0) begin : g_rx
		wire        rx_st_we_u;
		wire [8:0]  rx_st_idx_u;
		wire [31:0] rx_st_wdata_u;
		wire        rx_raw_kick_u;
		wire        rx_sess_abort_u;
		wire        rx_rst_n_u;
		atg_cp_st_pipe #(.IDX_W(9), .CTRL_W(2)) u_rx_st_pipe (
			.clk(clk), .rst_n(rst_n),
			.in_we(st_we), .in_idx(st_idx), .in_wdata(st_wdata), .in_ctrl({sess_abort, raw_kick}),
			.out_we(rx_st_we_u), .out_idx(rx_st_idx_u), .out_wdata(rx_st_wdata_u), .out_ctrl({rx_sess_abort_u, rx_raw_kick_u}),
			.out_rst_n(rx_rst_n_u)
		);
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)
				raw_kick_ack <= 1'b0;
			else
				raw_kick_ack <= rx_raw_kick_u;
		end

`ifdef CFG_HAS_GPC
		atg_rx_gpc #(
			.NGPC(NGPC),
			.GPC_W(GPC_W),
			.GPC_ID(GPC_ID),
			.MSG_W(MSG_W),
			.HAS_SU(HAS_SU),
			.ENABLE_MSAA(RX_ENABLE_MSAA),
			.MSAA_SAMPLES(RX_MSAA_SAMPLES),
			.ENABLE_EARLY_Z(RX_ENABLE_EARLY_Z),
			.COARSE_SCAN(RX_COARSE_SCAN),
			.ENABLE_CPOLY(RX_ENABLE_CPOLY),
			.ENABLE_MULTIVIEWPORT(RX_ENABLE_MULTIVIEWPORT),
			.MAX_VIEWPORTS(MAX_VIEWPORTS),
			.MAX_FB_LAYERS(MAX_FB_LAYERS),
			.NPHYS(NPHYS),
			.BEAT_W(BEAT_W),
			.ENABLE_EARLY_DS(HAS_ROP != 0 ? 1 : 0)
		) rx (
			.clk(clk), .rst_n(rx_rst_n_u), .sess_abort(rx_sess_abort_u), .st_we(rx_st_we_u), .st_idx(rx_st_idx_u), .st_wdata(rx_st_wdata_u),
			.raw_kick(vf_own_raw_kick), .vf_run_inc(vf_run_inc), .busy(rx_busy_i), .fsm(rx_fsm),
			.prim_valid(prim_valid && (prim_ok || prim_is_end)), .prim_ready(rx_prim_ready),
			.prim_vtx(prim_vtx), .prim_id(prim_id), .prim_free(prim_free), .prim_last(prim_last),
			.prim_is_end(prim_is_end),
			.pt_rd(rx_pt_rd), .pt_idx(rx_pt_idx), .pt_word(rx_pt_word), .pt_rdata(rx_pt_rdata),
`ifdef CFG_HAS_STG
			.pt_rdata_w(rx_pt_rdata_w),
`endif
			.pt_free(rx_pt_free), .pt_free_idx(rx_pt_free_idx),
			.fl_req(fl_req_i), .fl_gnt(fl_gnt_i), .fl_we(fl_we_i), .fl_reg(fl_reg_i),
			.fl_lane(fl_lane_i),
			.fl_lmask(fl_lmask_i),
			.fl_data(fl_data_i), .fl_pw_we(fl_pw_we_i),
			.fl_pw_addr(fl_pw_addr_i),
`ifdef CFG_HAS_STG
			.fl_pw_wmask(fl_pw_wmask_i),
`endif
			.fl_pw_data(fl_pw_data_i), .fl_go(fl_go_i),
			.fl_mask(fl_mask_i), .fl_info(fl_info_i),
			.eds_req_valid(eds_req_valid), .eds_req_ready(eds_req_ready),
			.eds_req_xy(eds_req_xy), .eds_req_smask(eds_req_smask),
			.eds_req_sdepth(eds_req_sdepth), .eds_req_front(eds_req_front),
			.eds_req_layer(eds_req_layer),
			.eds_rsp_valid(eds_rsp_valid), .eds_rsp_smask(eds_rsp_smask),
			.dx_valid(rx_dx_valid), .dx_ready(rx_dx_ready), .dx_seq(rx_dx_seq), .dx_xy(rx_dx_xy),
			.dx_mask(rx_dx_mask), .dx_depth(rx_dx_depth), .dx_last(rx_dx_last),
			.ord_valid(ord_valid), .ord_seq(ord_seq),
			.mesh_valid(mesh_valid), .mesh_ready(mesh_ready),
			.mesh_tri(mesh_tri), .mesh_last(mesh_last), .mesh_id(mesh_id),
			.pr_tx_valid(pr_tx_valid), .pr_tx_ready(pr_tx_ready),
			.pr_tx_dst_mask(pr_tx_dst_mask), .pr_tx_msg(pr_tx_msg),
			.pr_rx_valid(pr_rx_valid), .pr_rx_src(pr_rx_src), .pr_rx_msg(pr_rx_msg),
			.pr_lret_valid(pr_lret_valid), .pr_lret_ready(pr_lret_ready), .pr_lret_dst(pr_lret_dst),
			.pr_tx_ret_valid(pr_tx_ret_valid), .pr_tx_ret_dst(pr_tx_ret_dst)
		);
`else
		atg_rx #(
			.HAS_SU(HAS_SU),
			.ENABLE_MSAA(RX_ENABLE_MSAA),
			.MSAA_SAMPLES(RX_MSAA_SAMPLES),
			.ENABLE_EARLY_Z(RX_ENABLE_EARLY_Z),
			.COARSE_SCAN(RX_COARSE_SCAN),
			.ENABLE_CPOLY(RX_ENABLE_CPOLY),
			.ENABLE_MULTIVIEWPORT(RX_ENABLE_MULTIVIEWPORT),
			.MAX_VIEWPORTS(MAX_VIEWPORTS),
			.MAX_FB_LAYERS(MAX_FB_LAYERS),
`ifdef CFG_HAS_STG
			.NPHYS(NPHYS),
			.BEAT_W(BEAT_W),
`endif
			.ENABLE_EARLY_DS(HAS_ROP != 0 ? 1 : 0)
		) rx (
			.clk(clk), .rst_n(rx_rst_n_u), .sess_abort(rx_sess_abort_u), .st_we(rx_st_we_u), .st_idx(rx_st_idx_u), .st_wdata(rx_st_wdata_u),
			.raw_kick(rx_raw_kick_u), .busy(rx_busy_i), .fsm(rx_fsm),
			.prim_valid(prim_valid && prim_ok), .prim_ready(rx_prim_ready),
			.prim_vtx(prim_vtx), .prim_id(prim_id), .prim_free(prim_free), .prim_last(prim_last),
			.pt_rd(rx_pt_rd), .pt_idx(rx_pt_idx), .pt_word(rx_pt_word), .pt_rdata(rx_pt_rdata),
`ifdef CFG_HAS_STG
			.pt_rdata_w(rx_pt_rdata_w),
`endif
			.pt_free(rx_pt_free), .pt_free_idx(rx_pt_free_idx),
			.fl_req(fl_req_i), .fl_gnt(fl_gnt_i), .fl_we(fl_we_i), .fl_reg(fl_reg_i),
			.fl_lane(fl_lane_i),
`ifdef CFG_HAS_STG
			.fl_lmask(fl_lmask_i),
`endif
			.fl_data(fl_data_i), .fl_pw_we(fl_pw_we_i),
			.fl_pw_addr(fl_pw_addr_i),
`ifdef CFG_HAS_STG
			.fl_pw_wmask(fl_pw_wmask_i),
`endif
			.fl_pw_data(fl_pw_data_i), .fl_go(fl_go_i),
			.fl_mask(fl_mask_i), .fl_info(fl_info_i),
			.eds_req_valid(eds_req_valid), .eds_req_ready(eds_req_ready),
			.eds_req_xy(eds_req_xy), .eds_req_smask(eds_req_smask),
			.eds_req_sdepth(eds_req_sdepth), .eds_req_front(eds_req_front),
			.eds_req_layer(eds_req_layer),
			.eds_rsp_valid(eds_rsp_valid), .eds_rsp_smask(eds_rsp_smask),
			.dx_valid(rx_dx_valid), .dx_ready(rx_dx_ready), .dx_seq(rx_dx_seq), .dx_xy(rx_dx_xy),
			.dx_mask(rx_dx_mask), .dx_depth(rx_dx_depth), .dx_last(rx_dx_last),
			.ord_valid(ord_valid), .ord_seq(ord_seq),
			.mesh_valid(mesh_valid), .mesh_ready(mesh_ready),
			.mesh_tri(mesh_tri), .mesh_last(mesh_last), .mesh_id(mesh_id)
		);
`endif
`ifdef CFG_HAS_GPC
		assign prim_ready = rx_prim_ready && (prim_ok || prim_is_end);
`else
		assign prim_ready = rx_prim_ready && prim_ok;
`endif
	end else begin : g_no_rx
		assign rx_busy_i = 1'b0;
		assign rx_fsm = 4'd0;
		assign prim_ready = 1'b0;
		assign rx_prim_ready = 1'b0;
		assign mesh_ready = 1'b0;
		assign rx_pt_rd = 1'b0;
		assign rx_pt_idx = 8'd0;
		assign rx_pt_word = 7'd0;
		assign rx_pt_free = 1'b0;
		assign rx_pt_free_idx = 8'd0;
		assign fl_req_i = 1'b0;
		assign fl_we_i = 1'b0;
		assign fl_reg_i = 6'd0;
		assign fl_lane_i = 5'd0;
`ifdef CFG_HAS_STG
		assign fl_lmask_i = {NPHYS{1'b0}};
		assign fl_data_i = {BEAT_W{1'b0}};
`else
		assign fl_data_i = 32'd0;
`endif
		assign fl_pw_we_i = 1'b0;
		assign fl_pw_addr_i = 12'd0;
`ifdef CFG_HAS_STG
		assign fl_pw_wmask_i = 4'd0;
		assign fl_pw_data_i = 128'd0;
`else
		assign fl_pw_data_i = 32'd0;
`endif
		assign fl_go_i = 1'b0;
		assign fl_mask_i = 32'd0;
		assign fl_info_i = 96'd0;
		assign eds_req_valid = 1'b0;
		assign eds_req_xy = 32'd0;
		assign eds_req_smask = 16'd0;
		assign eds_req_sdepth = 512'd0;
		assign eds_req_front = 1'b0;
		assign eds_req_layer = 12'd0;
		assign rx_dx_valid = 1'b0;
		assign rx_dx_seq = 16'd0;
		assign rx_dx_xy = 32'd0;
		assign rx_dx_mask = 4'd0;
		assign rx_dx_depth = 128'd0;
		assign rx_dx_last = 1'b0;
		assign ord_valid = 1'b0;
		assign ord_seq = 16'd0;
		wire unused_rx = &{1'b0, raw_kick, prim_valid, prim_vtx, prim_id, prim_free, prim_last,
			rx_pt_rdata, fl_gnt_i, rx_dx_ready, prim_ok, rx_prim_ready,
			eds_req_ready, eds_rsp_valid, eds_rsp_smask,
			mesh_valid, mesh_last, mesh_tri, mesh_id};
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)
				raw_kick_ack <= 1'b0;
			else
				raw_kick_ack <= raw_kick;
		end
	end

	if (HAS_ROP != 0) begin : g_rop
		wire        rop_st_we_u;
		wire [8:0]  rop_st_idx_u;
		wire [31:0] rop_st_wdata_u;
		wire        rop_occ_clear_u;
		wire        rop_sess_abort_u;
		wire        rop_rst_n_u;
		atg_cp_st_pipe #(.IDX_W(9), .CTRL_W(2)) u_rop_st_pipe (
			.clk(clk), .rst_n(rst_n),
			.in_we(st_we), .in_idx(st_idx), .in_wdata(st_wdata), .in_ctrl({sess_abort, occ_clear}),
			.out_we(rop_st_we_u), .out_idx(rop_st_idx_u), .out_wdata(rop_st_wdata_u), .out_ctrl({rop_sess_abort_u, rop_occ_clear_u}),
			.out_rst_n(rop_rst_n_u)
		);

		atg_rop #(
			.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
			.STENCIL(ROP_STENCIL),
			.MRT_COUNT(MRT_COUNT),
			.ENABLE_MSAA(RX_ENABLE_MSAA),
			.ENABLE_DEPTH32F(ROP_ENABLE_DEPTH32F),
			.ENABLE_DEPTH24_S8(ROP_ENABLE_DEPTH24_S8),
			.ENABLE_DEPTH16(ROP_ENABLE_DEPTH16),
			.ENABLE_FBLEND(HAS_ROP_FBLEND),
			.ENABLE_PACK(HAS_ROP_PACK),
			.ENABLE_RGB565(HAS_FMT_RGB565),
			.MAX_FB_LAYERS(MAX_FB_LAYERS),
			.ENABLE_DEPTH_BOUNDS(ENABLE_DEPTH_BOUNDS),
			.ENABLE_EARLY_DS(HAS_RX != 0 ? 1 : 0),
			.HAS_DS_CACHE(HAS_DS_CACHE)
		) rop (
			.clk(clk), .rst_n(rop_rst_n_u), .sess_abort(rop_sess_abort_u),
			.up_busy(up_busy), .flush_hint(flush_hint),
			.st_we(rop_st_we_u), .st_idx(rop_st_idx_u), .st_wdata(rop_st_wdata_u),
			.busy(rop_busy), .fsm(rop_fsm),
			.ex_valid(exq_valid), .ex_ready(exq_ready), .ex_seq(exq_seq), .ex_xy(exq_xy),
			.ex_mask(exq_mask), .ex_color(exq_color), .ex_color1(exq_color1),
			.ex_has_src1(exq_has_src1), .ex_depth(exq_depth), .ex_last(exq_last),
			.ex_next(exq_next), .ex_aux(exq_aux),
			.eds_req_valid(eds_req_valid), .eds_req_ready(eds_req_ready),
			.eds_req_xy(eds_req_xy), .eds_req_smask(eds_req_smask),
			.eds_req_sdepth(eds_req_sdepth), .eds_req_front(eds_req_front),
			.eds_req_layer(eds_req_layer),
			.eds_rsp_valid(eds_rsp_valid), .eds_rsp_smask(eds_rsp_smask),
			.dx_valid(dx_valid), .dx_ready(dx_ready), .dx_seq(dx_seq), .dx_xy(dx_xy),
			.dx_mask(dx_mask), .dx_depth(dx_depth), .dx_last(dx_last),
			.ord_valid(ord_valid), .ord_seq(ord_seq),
			.occ_count(occ_count), .occ_clear(rop_occ_clear_u),
			.req_valid(r_req_valid), .req_ready(r_req_ready),
			.req_write(r_req_write), .req_line(r_req_line),
			.req_be(r_req_be),
			.req_wdata(r_req_wdata),
			.req_tag(r_req_tag),
			.rsp_valid(r_rsp_valid), .rsp_write(r_rsp_write), .rsp_tag(r_rsp_tag),
			.rsp_rdata(r_rsp_rdata), .rsp_error(r_rsp_error)
		);
	end else begin : g_no_rop
		assign rop_busy = 1'b0;
		assign rop_fsm = 4'd0;
		assign occ_count = 40'd0;
		assign exq_ready = 1'b0;
		assign exq_next = 16'd0;
		assign dx_ready = 1'b0;
		assign eds_req_ready = 1'b0;
		assign eds_rsp_valid = 1'b0;
		assign eds_rsp_smask = 16'd0;
		assign r_req_valid = 1'b0;
		assign r_req_write = 1'b0;
		assign r_req_line = {(ADDR_W-LINE_SHIFT){1'b0}};
		assign r_req_be = {LINE_BYTES{1'b0}};
		assign r_req_wdata = {LINE_BYTES*8{1'b0}};
		assign r_req_tag = 8'd0;
		wire unused_rop = &{1'b0, exq_valid, exq_seq, exq_xy, exq_mask, exq_color, exq_color1,
			exq_has_src1, exq_depth, exq_last, exq_aux,
			dx_valid, dx_seq, dx_xy, dx_mask, dx_depth, dx_last, ord_valid, ord_seq, occ_clear,
			eds_req_valid, eds_req_xy, eds_req_smask, eds_req_sdepth, eds_req_front, eds_req_layer,
			up_busy, flush_hint, r_req_ready, r_rsp_valid, r_rsp_write, r_rsp_tag, r_rsp_rdata, r_rsp_error};
	end
	endgenerate
endmodule

`default_nettype wire
