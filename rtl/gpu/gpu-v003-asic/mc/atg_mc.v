/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_mc: the memory controller.  NCLIENT blocks share one AXI master
 * (am_axi_master) through the Amaterrace memory bus (AMB), a line-wide
 * request/response port per client:
 *
 *   request   c_req_valid/ready, c_req_write, c_req_line (the address
 *             without its low LINE_SHIFT bits), c_req_be (one bit per byte
 *             of the line), c_req_wdata, c_req_tag (8 bits, the client's)
 *   response  rsp_valid[client] for one cycle with that client's
 *             rsp_write, rsp_tag, rsp_rdata and rsp_error; no back-pressure
 *
 * Every request gets one response (a write's after its BRESP).  A client's
 * reads are answered in order and so are its writes; a read is not ordered
 * against an earlier write, so a client that reads what it wrote waits for
 * the write's response first.  Client vectors are packed with client 0 in
 * the low bits.
 *
 * The clients reach the root through a tree of 2-way routers (atg_mc_tree:
 * am_amb_to_rt leaves, atg_rt routers, design §4.1), one register stage
 * per hop each way.  A
 * request is a header flit and, for a write, a data flit; a response is one
 * flit.  The clients of HIGH_MASK send with the priority bit, which wins at
 * every router; the others take turns at each router.  ROOT_CLIENT (the
 * KC705's DC; -1 for none) is one hop from the root.  Addresses travel as
 * VRAM_AW-bit window offsets; the root adds VRAM_BASE.
 *
 * The root: a request (assembled from its flits) whose line is outside
 * [aperture_base, aperture_limit) (atg_mc_aper; both line-aligned), or
 * outside the VRAM window, is not executed.  It gets an error response and
 * a one-cycle fault pulse with the client, address and direction; nothing
 * is granted while that response waits to go out.  That error response may
 * come before the responses of the client's earlier requests (the CP treats
 * the fault as a device fault, quiesces and waits for RESET).
 *
 * Quiesce: while quiesce is 1 the clients' leaves start no new packet
 * (except those of QUIESCE_EXEMPT: the CP, whose debug port must work in
 * HALTED and FAULTED); the packets already in the tree are still granted,
 * and axi_idle becomes 1 when no request is in the tree or the root, every
 * granted one is answered and its response has left the tree.  flush (with
 * quiesce held) empties the tree and the root (the CP's RESET resets the
 * clients in the same cycle).  The AXI ports are those of am_axi_master.
 * The atomic unit (atg_mc_atom) is a client of its own.
 *
 * Session protection (HAS_PROT, spec/gpu/mc/atg_mc_prot.md, docs/ghci.md
 * section 11.6): each client gives its requests chk, tbl and a 6-bit slot
 * with the request (held like the rest); the root's grant (atg_mc_prot)
 * checks those with chk against the protection table at prot_tbase and
 * the grant CAM, and refuses a write into the table without tbl.  A
 * refusal for protection pulses fault with fault_prot and fault_slot; a
 * table read with an AXI error refuses its request with fault_mem.  With
 * HAS_PROT, ROOT_CLIENT (the DC) has its own entry at the root and is not
 * held by a stall of the tree.  chk_idle: no request with chk is in the
 * tree or the root.  unit_idle: every request that UNIT_MASK's clients
 * gave the MC has been answered (counted from the leaf to the response).
 * A refused read returns zeros.
 *
 * Destinations (ws288 p039, docs/ghci.md section 11.2): a granted request
 * (a walk too) whose line is in [LOCAL_BASE, LOCAL_BASE + LOCAL_BYTES) is
 * local and goes out with AXI ID 0; every other is a host access with ID 1
 * (LOCAL_BYTES = 0: everything is ID 0).  The board routes by the address
 * (am_axi_split with the same range).  am_axi_master keeps each client's
 * order (its key is the client, 0xFF for a walk): a request of a client
 * that has requests of the same direction outstanding at the other
 * destination waits at the root until they are answered.
 * ROOT_KEEP (with ROOT_CLIENT; the KC705's DC, design §18.2): ROOT_CLIENT
 * has its own entry at the root (as with HAS_PROT) that flush does not
 * empty, and axi_idle does not wait for its requests (it counts the other
 * clients' requests from the leaf to the root, those the root granted to
 * the AXI master until its response, and a refusal's response).  The caller
 * puts it in QUIESCE_EXEMPT: its scan-out reads go on through HALTED,
 * FAULTED and the GPU's reset.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_mc #(
	parameter NCLIENT = 2,
	parameter [NCLIENT-1:0] HIGH_MASK = {NCLIENT{1'b0}},
	parameter [NCLIENT-1:0] QUIESCE_EXEMPT = {NCLIENT{1'b0}},	/* clients that quiesce does not hold */
	parameter ROOT_CLIENT = -1,	/* the client one hop from the root, or -1 */
	parameter ROOT_KEEP = 0,	/* 1: flush and axi_idle leave ROOT_CLIENT alone */
	parameter ADDR_W = 32,
	parameter LINE_BYTES = 32,
	parameter LINE_SHIFT = 5,	/* log2(LINE_BYTES) */
	parameter DATA_W = 64,
	parameter OUTSTANDING_LOG2 = 2,
	parameter VRAM_AW = 32,	/* address bits carried in the tree */
	parameter [ADDR_W-1:0] VRAM_BASE = {ADDR_W{1'b0}},
	parameter [ADDR_W-1:0] LOCAL_BASE = {ADDR_W{1'b0}},	/* local memory (the MEM capability) */
	parameter [ADDR_W-1:0] LOCAL_BYTES = {ADDR_W{1'b0}},	/* 0: none, one AXI ID */
	parameter [NCLIENT-1:0] UNIT_MASK = {NCLIENT{1'b0}},	/* clients counted by unit_idle */
	parameter HAS_PROT = 0,	/* session protection */
	parameter HAS_PMEM = 0,	/* PA-level protected memory bitmap */
	parameter [NCLIENT-1:0] RMW_MASK = {NCLIENT{1'b0}},	/* reads judged as writes (atomics) */
	parameter PROT_PLB = 4,	/* PLB lines */
	parameter PROT_PLB_W = 2,	/* clog2(PROT_PLB) */
	parameter PROT_GRANTS = 8,	/* grant CAM entries */
	parameter PROT_GIDX_W = 3,	/* clog2(PROT_GRANTS) */
	parameter HAS_L2 = 0,		/* 256 KiB 16-way L2 cache (LLC) */
	parameter L2_WAYS = 16,
	parameter L2_SET_W = 8,
	parameter USE_FLUSH_REP = 0,
	parameter HAS_MMU_WALK = 0,
	parameter USE_NOC_FABRIC = 0,	/* 0: flat crossbar (FPGA minimal), 1: Fat-Tree NoC (atg_rt2/3/4) */
	parameter SU_BASE = NCLIENT,	/* client index where SU subtree starts (used when USE_NOC_FABRIC=1) */
	parameter HAS_BLT = 1,		/* 0 when BLT client slot 1 is unused */
	parameter [NCLIENT-1:0] AXE_SELF_MASK = {NCLIENT{1'b0}}	/* clients that report their own AXI errors */
) (
	input wire clk,
	input wire rst_n,

	input wire [NCLIENT-1:0] c_req_valid,
	output wire [NCLIENT-1:0] c_req_ready,
	input wire [NCLIENT-1:0] c_req_write,
	input wire [NCLIENT*(ADDR_W-LINE_SHIFT)-1:0] c_req_line,
	input wire [NCLIENT*LINE_BYTES-1:0] c_req_be,
	input wire [NCLIENT*LINE_BYTES*8-1:0] c_req_wdata,
	input wire [NCLIENT*8-1:0] c_req_tag,
	input wire [NCLIENT-1:0] c_req_chk,
	input wire [NCLIENT-1:0] c_req_tbl,
	input wire [NCLIENT*6-1:0] c_req_slot,
	input wire [NCLIENT*4-1:0] c_req_session,
	input wire [NCLIENT*2-1:0] c_req_exec_type,
	input wire [NCLIENT-1:0] c_req_nocache,
	input wire [NCLIENT-1:0] c_req_prot,

	output wire [NCLIENT-1:0] rsp_valid,
	output wire [NCLIENT-1:0] rsp_write,
	output wire [NCLIENT*8-1:0] rsp_tag,
	output wire [NCLIENT*LINE_BYTES*8-1:0] rsp_rdata,
	output wire [NCLIENT-1:0] rsp_error,
	output wire [NCLIENT-1:0] rsp_nocache,

	input wire quiesce,
	input wire flush,
	input wire [3:0] flush_rep,
	input wire l2_flush,
	output wire l2_flush_done,
	output wire l2_idle_out,
	input wire [ADDR_W-1:0] aperture_base,
	input wire [ADDR_W-1:0] aperture_limit,
	output wire axi_idle,
	output reg fault,
	output reg [7:0] fault_client,
	output reg [ADDR_W-1:0] fault_addr,
	output reg fault_write,
	output reg fault_prot,	/* the refusal was for protection (FAULT_INFO[9]) */
	output reg [5:0] fault_slot,
	output reg fault_mem,	/* a protection table read had an AXI error (kind 5) */
	output reg [7:0] fault_tag,
	output wire chk_idle,
	output wire unit_idle,
	output wire [3:0] fsm,
	/* Display Controller watermark preemption signals (ws001-p039) */
	input wire dc_urgent,
	input wire dc_panic,

	/* Session protection, from the CP. */
	input wire [ADDR_W-1:0] prot_tbase,
	input wire prot_inv_valid,
	input wire [ADDR_W-13:0] prot_inv_g,
	input wire [31:0] prot_inv_n,
	output wire prot_inv_pending,
	input wire prot_gw_valid,
	input wire [PROT_GIDX_W-1:0] prot_gw_idx,
	input wire [73:0] prot_gw_data,

	/* PA-level protected memory & CP-disp flip check (HAS_PMEM=1) */
	input wire dc_prot_allow,
	input wire disp_prot_chk_valid,
	input wire [ADDR_W-1:0] disp_prot_chk_pa,
	output wire disp_prot_chk_ready,
	output wire disp_prot_chk_hit,
	output wire mc_bus_stall,

	/* Hardware MMU page-table walker read-only interface (HAS_MMU_WALK=1) */
	input wire mmu_walk_req_valid,
	output wire mmu_walk_req_ready,
	input wire [ADDR_W-1:0] mmu_walk_req_addr,
	output reg mmu_walk_rsp_valid,
	output reg [63:0] mmu_walk_rsp_data,
	output reg mmu_walk_rsp_error,

	output wire m_awid,	/* 0 local, 1 host */
	output wire [ADDR_W-1:0] m_awaddr,
	output wire [7:0] m_awlen,
	output wire [2:0] m_awsize,
	output wire [1:0] m_awburst,
	output wire [3:0] m_awcache,
	output wire [2:0] m_awprot,
	output wire m_awvalid,
	input wire m_awready,
	output wire [DATA_W-1:0] m_wdata,
	output wire [DATA_W/8-1:0] m_wstrb,
	output wire m_wlast,
	output wire m_wvalid,
	input wire m_wready,
	input wire m_bid,
	input wire [1:0] m_bresp,
	input wire m_bvalid,
	output wire m_bready,
	output wire m_arid,
	output wire [ADDR_W-1:0] m_araddr,
	output wire [7:0] m_arlen,
	output wire [2:0] m_arsize,
	output wire [1:0] m_arburst,
	output wire [3:0] m_arcache,
	output wire [2:0] m_arprot,
	output wire m_arvalid,
	input wire m_arready,
	input wire m_rid,
	input wire [DATA_W-1:0] m_rdata,
	input wire [1:0] m_rresp,
	input wire m_rlast,
	input wire m_rvalid,
	output wire m_rready
);
	localparam LA_W = ADDR_W - LINE_SHIFT;
	localparam LINE_BITS = LINE_BYTES * 8;
	localparam HAS_ROOT = (ROOT_CLIENT >= 0 && ROOT_CLIENT < NCLIENT) ? 1 : 0;
	localparam NT = NCLIENT - HAS_ROOT;
	localparam TREE_L = NT > 1 ? $clog2(NT) : 0;
	localparam RW = (USE_NOC_FABRIC != 0) ? (HAS_ROOT + 6) : ((TREE_L + HAS_ROOT > 0) ? (TREE_L + HAS_ROOT) : 1);
	localparam LAW = VRAM_AW - LINE_SHIFT;
	localparam HW = 20 + RW + LAW + LINE_BYTES;	/* header bits used */
	localparam RFW = LINE_BITS + 10 + RW + 1;
	localparam UW = 16 + RW + 1;
	localparam AX_UW = UW + 1;
	localparam RC = HAS_ROOT != 0 ? ROOT_CLIENT : 0;
	localparam HAS_KEEP = ROOT_KEEP != 0 && HAS_ROOT != 0 ? 1 : 0;
	localparam HAS_DC = (HAS_PROT != 0 || HAS_PMEM != 0 || HAS_KEEP != 0) && HAS_ROOT != 0 ? 1 : 0;
	localparam [NCLIENT-1:0] KEEP_MASK = HAS_KEEP != 0 ?
		{{(NCLIENT-1){1'b0}}, 1'b1} << RC : {NCLIENT{1'b0}};
	localparam HPW = HW + 7;
	localparam HAS_LOCAL = LOCAL_BYTES != {ADDR_W{1'b0}} ? 1 : 0;
	localparam [ADDR_W:0] LOCAL_END = {1'b0, LOCAL_BASE} + {1'b0, LOCAL_BYTES};

	/* The tree. */
	wire t_req_valid, t_req_ready, t_req_last;
	wire [LINE_BITS-1:0] t_req_data;
	wire t_rsp_valid, t_rsp_ready, t_rsp_idle;
	wire [RFW-1:0] t_rsp_data;
	wire s_req_valid, s_req_ready, s_req_last, s_rsp_valid;
	wire [LINE_BITS-1:0] s_req_data;
	wire [RFW-1:0] s_rsp_data;

	/* DC preemption: when dc_urgent or dc_panic is asserted AND DC is requesting,
	 * hold other rendering clients (exempting Client 0: CP). */
	wire [NCLIENT-1:0] dc_preempt = (HAS_DC != 0 && (dc_urgent || dc_panic) && c_req_valid[RC]) ?
		(~({{(NCLIENT-1){1'b0}}, 1'b1} << RC) & ~{{(NCLIENT-1){1'b0}}, 1'b1}) : {NCLIENT{1'b0}};

	reg [NCLIENT-1:0] tree_hold_r;
	/* Keep non-root clients held until pipelined tree/router flush waves drain. */
	reg [9:0] flush_hold_sr;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			flush_hold_sr <= 10'd0;
			tree_hold_r   <= {NCLIENT{1'b0}};
		end else begin
			flush_hold_sr <= {flush_hold_sr[8:0], flush || (USE_FLUSH_REP != 0 && (|flush_rep))};
			tree_hold_r   <= ({NCLIENT{quiesce || flush || (|flush_hold_sr)}} & ~QUIESCE_EXEMPT) | dc_preempt;
		end
	end

	wire [NCLIENT-1:0] tree_hold = tree_hold_r;
	wire [NCLIENT-1:0] c_req_ready_raw;
	wire m_bready_raw;

	assign c_req_ready = c_req_ready_raw;
	assign m_bready = m_bready_raw;

	/* Split flush fanout across independent replicated CP registers or LUT1 buffers */
	(* keep = "true", dont_touch = "true" *) reg [5:0] flush_mc_q;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) flush_mc_q <= 6'd0;
		else if (USE_FLUSH_REP) flush_mc_q <= {flush_rep[1], flush_rep[1], flush_rep[3], flush_rep[2], flush_rep[1], flush_rep[0]};
		else flush_mc_q <= {6{flush}};
	end
	wire flush_tree = flush_mc_q[0];
	wire flush_asm  = flush_mc_q[1];
	wire flush_cnt  = flush_mc_q[2];
	wire flush_l2   = flush_mc_q[3];
	wire flush_prot = flush_mc_q[4];
	wire flush_asmb = flush_mc_q[5];

	generate
	if (USE_NOC_FABRIC == 0) begin : g_xbar
		atg_mc_tree #(
			.NCLIENT(NCLIENT), .HIGH_MASK(HIGH_MASK), .HAS_ROOT(HAS_ROOT), .ROOT_SPLIT(HAS_DC),
			.ROOT_KEEP(HAS_KEEP), .ROOT_CLIENT(RC), .TREE_L(TREE_L), .RW(RW), .ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES),
			.LINE_SHIFT(LINE_SHIFT), .VRAM_AW(VRAM_AW), .VRAM_BASE(VRAM_BASE)
		) tree (
			.clk(clk), .rst_n(rst_n), .flush(flush_tree), .hold(tree_hold),
			.c_req_valid(c_req_valid), .c_req_ready(c_req_ready_raw), .c_req_write(c_req_write),
			.c_req_line(c_req_line), .c_req_be(c_req_be), .c_req_wdata(c_req_wdata),
			.c_req_tag(c_req_tag),
			.c_req_chk(HAS_PROT != 0 ? c_req_chk : {NCLIENT{1'b0}}),
			.c_req_tbl((HAS_PROT != 0 || HAS_PMEM != 0) ? c_req_tbl : {NCLIENT{1'b0}}),
			.c_req_slot(HAS_PROT != 0 ? c_req_slot : {6*NCLIENT{1'b0}}),
			.c_req_nocache(c_req_nocache),
			.c_req_prot(c_req_prot),
			.c_rsp_valid(rsp_valid), .c_rsp_write(rsp_write), .c_rsp_tag(rsp_tag),
			.c_rsp_rdata(rsp_rdata), .c_rsp_error(rsp_error), .rsp_nocache(rsp_nocache),
			.r_req_valid(t_req_valid), .r_req_ready(t_req_ready), .r_req_data(t_req_data),
			.r_req_last(t_req_last),
			.r_rsp_valid(t_rsp_valid), .r_rsp_ready(t_rsp_ready), .r_rsp_data(t_rsp_data),
			.s_req_valid(s_req_valid), .s_req_ready(s_req_ready), .s_req_data(s_req_data),
			.s_req_last(s_req_last), .s_rsp_valid(s_rsp_valid), .s_rsp_data(s_rsp_data),
			.rsp_idle(t_rsp_idle)
		);
		wire unused_noc_meta = &{1'b0, c_req_session, c_req_exec_type, SU_BASE[0]};
	end else begin : g_noc
		atg_mc_noc #(
			.NCLIENT(NCLIENT), .HIGH_MASK(HIGH_MASK), .HAS_ROOT(HAS_ROOT), .ROOT_SPLIT(HAS_DC),
			.ROOT_KEEP(HAS_KEEP), .ROOT_CLIENT(RC), .SU_BASE(SU_BASE), .HAS_BLT(HAS_BLT), .RW(RW),
			.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
			.VRAM_AW(VRAM_AW), .VRAM_BASE(VRAM_BASE)
		) tree (
			.clk(clk), .rst_n(rst_n), .flush(flush_tree), .hold(tree_hold),
			.c_req_valid(c_req_valid), .c_req_ready(c_req_ready_raw), .c_req_write(c_req_write),
			.c_req_line(c_req_line), .c_req_be(c_req_be), .c_req_wdata(c_req_wdata),
			.c_req_tag(c_req_tag),
			.c_req_chk(HAS_PROT != 0 ? c_req_chk : {NCLIENT{1'b0}}),
			.c_req_tbl((HAS_PROT != 0 || HAS_PMEM != 0) ? c_req_tbl : {NCLIENT{1'b0}}),
			.c_req_slot(HAS_PROT != 0 ? c_req_slot : {6*NCLIENT{1'b0}}),
			.c_req_session(c_req_session),
			.c_req_exec_type(c_req_exec_type),
			.c_req_nocache(c_req_nocache),
			.c_req_prot(c_req_prot),
			.c_rsp_valid(rsp_valid), .c_rsp_write(rsp_write), .c_rsp_tag(rsp_tag),
			.c_rsp_rdata(rsp_rdata), .c_rsp_error(rsp_error), .rsp_nocache(rsp_nocache),
			.r_req_valid(t_req_valid), .r_req_ready(t_req_ready), .r_req_data(t_req_data),
			.r_req_last(t_req_last),
			.r_rsp_valid(t_rsp_valid), .r_rsp_ready(t_rsp_ready), .r_rsp_data(t_rsp_data),
			.s_req_valid(s_req_valid), .s_req_ready(s_req_ready), .s_req_data(s_req_data),
			.s_req_last(s_req_last), .s_rsp_valid(s_rsp_valid), .s_rsp_data(s_rsp_data),
			.rsp_idle(t_rsp_idle)
		);
	end
	endgenerate

	/*
	 * The requests being assembled at the root: the tree's (A) and the DC's
	 * own (D, HAS_DC; without it D stays empty).  Aperture check is computed
	 * on the incoming header flit and registered alongside head in atg_mc_asm.
	 */
	function [LA_W-1:0] mc_line_of;
		input [LAW-1:0] off;
		begin
			mc_line_of = {LA_W{1'b0}};
			mc_line_of[LAW-1:0] = off;
			if (VRAM_AW < ADDR_W)
				mc_line_of = mc_line_of | (VRAM_BASE[ADDR_W-1:LINE_SHIFT] &
					~{{(ADDR_W-VRAM_AW){1'b0}}, {LAW{1'b1}}});
		end
	endfunction

	wire [LA_W-1:0] t_req_line = mc_line_of(t_req_data[20+RW +: LAW]);
	wire [LA_W-1:0] s_req_line = mc_line_of(s_req_data[20+RW +: LAW]);
	wire t_req_ap, s_req_ap, a_ap, d_ap;

	atg_mc_aper #(.ADDR_W(ADDR_W), .LINE_SHIFT(LINE_SHIFT)) aper_a (
		.line(t_req_line), .base(aperture_base), .limit(aperture_limit), .ok(t_req_ap)
	);
	atg_mc_aper #(.ADDR_W(ADDR_W), .LINE_SHIFT(LINE_SHIFT)) aper_d (
		.line(s_req_line), .base(aperture_base), .limit(aperture_limit), .ok(s_req_ap)
	);

	wire a_full, d_full, a_take, a_take_raw, d_take, t_req_ready_raw;
	wire [LINE_BITS-1:0] a_head, a_data, d_head, d_data;

	atg_mc_asm #(.LINE_BYTES(LINE_BYTES)) asm_a (
		.clk(clk), .rst_n(rst_n), .flush(flush_asm), .t_valid(t_req_valid), .t_ready(t_req_ready_raw),
		.t_data(t_req_data), .t_last(t_req_last), .t_ap(t_req_ap), .full(a_full), .head(a_head),
		.data(a_data), .ap_ok(a_ap), .take(a_take)
	);
	atg_mc_asm #(.LINE_BYTES(LINE_BYTES)) asm_d (
		.clk(clk), .rst_n(rst_n), .flush(flush_asmb && HAS_KEEP == 0), .t_valid(HAS_DC != 0 && s_req_valid),
		.t_ready(s_req_ready), .t_data(s_req_data), .t_last(s_req_last), .t_ap(s_req_ap), .full(d_full),
		.head(d_head), .data(d_data), .ap_ok(d_ap), .take(d_take)
	);

	/* The error response of a refused request. */
	reg err_v, bad_r;
	(* keep = "true", dont_touch = "true" *)
	reg [6:0] bad_rq;
	reg [RW-1:0] err_route;
	reg [7:0] err_tag;
	reg err_write;

	wire pg_valid, pg_ready, pg_write, pg_nc;
	wire [LA_W-1:0] pg_line;
	wire [LINE_BYTES-1:0] pg_be;
	wire [LINE_BITS-1:0] pg_wdata;
	wire [16+RW-1:0] pg_user;
	wire g_valid, g_ready, g_write, g_nc;
	wire [LA_W-1:0] g_line;
	wire [LINE_BYTES-1:0] g_be;
	wire [LINE_BITS-1:0] g_wdata;
	wire [UW-1:0] g_user;
	wire bad, bad_prot, bad_mem, bad_nofault, done, done_chk;
	wire [HPW-1:0] bad_head;
	wire [LA_W-1:0] bad_line;

	/* Responses from L2 cache / AXI master subsystem (+ optional DC bypass stream when HAS_L2!=0) */
	wire l2_rsp_raw_valid;
	wire l2_rsp_raw_write;
	wire [UW-1:0] l2_rsp_raw_user;
	wire [LINE_BITS-1:0] l2_rsp_raw_rdata;
	wire l2_rsp_raw_error;
	wire dc_rsp_raw_valid;
	wire dc_rsp_raw_write;
	wire [UW-1:0] dc_rsp_raw_user;
	wire [LINE_BITS-1:0] dc_rsp_raw_rdata;
	wire dc_rsp_raw_error;
	wire l2_rsp_valid;
	wire l2_rsp_write;
	wire [UW-1:0] l2_rsp_user;
	wire [LINE_BITS-1:0] l2_rsp_rdata;
	wire l2_rsp_error;
	wire [LA_W-1:0] l2_rsp_line;	/* the response's line (AXI errors; 0 with HAS_L2) */
	wire [LA_W-1:0] ax_rsp_line;
	wire l2_idle;
	wire m_idle;
	wire axi_pipe_idle;
	wire l2_walk = l2_rsp_user[15:8] == 8'hFF;
	localparam [7:0] MMU_WALK_KEY = 8'hFE;
	wire l2_mmu_walk = (HAS_MMU_WALK != 0) && (l2_rsp_user[15:8] == MMU_WALK_KEY);

	wire l2_rsp_raw_walk = l2_rsp_raw_user[15:8] == 8'hFF;
	wire l2_rsp_raw_mmu_walk = (HAS_MMU_WALK != 0) && (l2_rsp_raw_user[15:8] == MMU_WALK_KEY);
	wire dc_rsp_raw_walk = dc_rsp_raw_user[15:8] == 8'hFF;
	wire dc_rsp_raw_mmu_walk = (HAS_MMU_WALK != 0) && (dc_rsp_raw_user[15:8] == MMU_WALK_KEY);
	wire l2_m_out_d0 = l2_rsp_raw_valid && !l2_rsp_raw_walk && !l2_rsp_raw_mmu_walk;
	wire dc_m_out_d0 = (HAS_L2 != 0) && dc_rsp_raw_valid && !l2_rsp_raw_valid &&
		!dc_rsp_raw_walk && !dc_rsp_raw_mmu_walk;
	wire m_out_d0 = l2_m_out_d0 || dc_m_out_d0;
	wire l2_rsp_nonkeep0 = (l2_m_out_d0 && (l2_rsp_raw_user[16] || (HAS_KEEP == 0))) ||
		(dc_m_out_d0 && (dc_rsp_raw_user[16] || (HAS_KEEP == 0)));

	reg                    l2_rsp_q1_v, l2_rsp_q1_w, l2_rsp_q1_e, l2_rsp_q1_nk;
	reg [UW-1:0]           l2_rsp_q1_u;
	reg [LINE_BITS-1:0]    l2_rsp_q1_d;
	reg                    dc_rsp_q1_w, dc_rsp_q1_e;
	reg [UW-1:0]           dc_rsp_q1_u;
	reg [LINE_BITS-1:0]    dc_rsp_q1_d;
	(* keep = "true", dont_touch = "true" *) reg [9:0]  l2_sel_q1;
	(* keep = "true", dont_touch = "true" *) reg [1:0]  m_out_q1;
	reg                    l2_rsp_q2_v, l2_rsp_q2_w, l2_rsp_q2_e, l2_rsp_q2_nk;
	reg [UW-1:0]           l2_rsp_q2_u;
	reg [LINE_BITS-1:0]    l2_rsp_q2_d;
	(* keep = "true", dont_touch = "true" *) reg [19:0] m_out_q2;
	reg                    m_idle_q;

	/* C(5,2) x C(5,2) = 100 distinct 4-subsets of l2_sel_q1[9:0] for FO <= 14 q1->q2 mux */
	localparam integer L2M_W   = LINE_BITS + UW + 2;
	localparam integer L2M_SLW = 7;
	localparam integer L2M_NSL = (L2M_W + L2M_SLW - 1) / L2M_SLW;
	wire [L2M_W-1:0] l2_q1_pack = {l2_rsp_q1_w, l2_rsp_q1_e, l2_rsp_q1_u, l2_rsp_q1_d};
	wire [L2M_W-1:0] dc_q1_pack = {dc_rsp_q1_w, dc_rsp_q1_e, dc_rsp_q1_u, dc_rsp_q1_d};
	wire [L2M_W-1:0] l2_q1_muxed;

	genvar g_rs, g_rli, g_rlj;
	generate
		if (HAS_L2 != 0) begin : g_l2_rsp_mux
			wire [9:0] rs_lp, rs_rp;
			assign rs_lp[0] = l2_sel_q1[0] && l2_sel_q1[1];
			assign rs_lp[1] = l2_sel_q1[0] && l2_sel_q1[2];
			assign rs_lp[2] = l2_sel_q1[0] && l2_sel_q1[3];
			assign rs_lp[3] = l2_sel_q1[0] && l2_sel_q1[4];
			assign rs_lp[4] = l2_sel_q1[1] && l2_sel_q1[2];
			assign rs_lp[5] = l2_sel_q1[1] && l2_sel_q1[3];
			assign rs_lp[6] = l2_sel_q1[1] && l2_sel_q1[4];
			assign rs_lp[7] = l2_sel_q1[2] && l2_sel_q1[3];
			assign rs_lp[8] = l2_sel_q1[2] && l2_sel_q1[4];
			assign rs_lp[9] = l2_sel_q1[3] && l2_sel_q1[4];
			assign rs_rp[0] = l2_sel_q1[5] && l2_sel_q1[6];
			assign rs_rp[1] = l2_sel_q1[5] && l2_sel_q1[7];
			assign rs_rp[2] = l2_sel_q1[5] && l2_sel_q1[8];
			assign rs_rp[3] = l2_sel_q1[5] && l2_sel_q1[9];
			assign rs_rp[4] = l2_sel_q1[6] && l2_sel_q1[7];
			assign rs_rp[5] = l2_sel_q1[6] && l2_sel_q1[8];
			assign rs_rp[6] = l2_sel_q1[6] && l2_sel_q1[9];
			assign rs_rp[7] = l2_sel_q1[7] && l2_sel_q1[8];
			assign rs_rp[8] = l2_sel_q1[7] && l2_sel_q1[9];
			assign rs_rp[9] = l2_sel_q1[8] && l2_sel_q1[9];
			wire [99:0] rs_q4;
			for (g_rli = 0; g_rli < 10; g_rli = g_rli + 1) begin : g_l
				for (g_rlj = 0; g_rlj < 10; g_rlj = g_rlj + 1) begin : g_r
					assign rs_q4[g_rli*10 + g_rlj] = rs_lp[g_rli] && rs_rp[g_rlj];
				end
			end
			for (g_rs = 0; g_rs < L2M_NSL; g_rs = g_rs + 1) begin : g_sl
				localparam integer B0 = g_rs * L2M_SLW;
				localparam integer BW = (B0 + L2M_SLW <= L2M_W) ? L2M_SLW : (L2M_W - B0);
				assign l2_q1_muxed[B0 +: BW] = rs_q4[g_rs] ? l2_q1_pack[B0 +: BW] : dc_q1_pack[B0 +: BW];
			end
			wire unused_rs_q4 = &{1'b0, rs_q4};
		end else begin : g_nl2_rsp_direct
			assign l2_q1_muxed = l2_q1_pack;
			wire unused_dc_q1 = &{1'b0, dc_q1_pack, l2_sel_q1};
		end
	endgenerate

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			l2_rsp_q1_v  <= 1'b0;
			l2_rsp_q1_w  <= 1'b0;
			l2_rsp_q1_e  <= 1'b0;
			l2_rsp_q1_nk <= 1'b0;
			l2_rsp_q1_u  <= {UW{1'b0}};
			dc_rsp_q1_w  <= 1'b0;
			dc_rsp_q1_e  <= 1'b0;
			dc_rsp_q1_u  <= {UW{1'b0}};
			l2_sel_q1    <= 10'd0;
			m_out_q1     <= 2'd0;
			l2_rsp_q2_v  <= 1'b0;
			l2_rsp_q2_w  <= 1'b0;
			l2_rsp_q2_e  <= 1'b0;
			l2_rsp_q2_nk <= 1'b0;
			l2_rsp_q2_u  <= {UW{1'b0}};
			m_out_q2     <= 20'd0;
			m_idle_q     <= 1'b1;
		end else begin
			l2_rsp_q1_v  <= l2_rsp_raw_valid || ((HAS_L2 != 0) && dc_rsp_raw_valid);
			l2_rsp_q1_w  <= l2_rsp_raw_write;
			l2_rsp_q1_e  <= l2_rsp_raw_error;
			l2_rsp_q1_nk <= l2_rsp_nonkeep0;
			l2_rsp_q1_u  <= l2_rsp_raw_user;
			dc_rsp_q1_w  <= dc_rsp_raw_write;
			dc_rsp_q1_e  <= dc_rsp_raw_error;
			dc_rsp_q1_u  <= dc_rsp_raw_user;
			l2_sel_q1    <= {10{l2_rsp_raw_valid}};
			m_out_q1     <= {2{m_out_d0}};
			l2_rsp_q2_v  <= l2_rsp_q1_v;
			l2_rsp_q2_w  <= l2_q1_muxed[L2M_W-1];
			l2_rsp_q2_e  <= l2_q1_muxed[L2M_W-2];
			l2_rsp_q2_nk <= l2_rsp_q1_nk;
			l2_rsp_q2_u  <= l2_q1_muxed[LINE_BITS +: UW];
			m_out_q2[9:0]   <= {10{m_out_q1[0]}};
			m_out_q2[19:10] <= {10{m_out_q1[1]}};
			m_idle_q     <= m_idle;
		end
	end
	reg [LA_W-1:0] l2_rsp_q1_a, l2_rsp_q2_a;
	always @(posedge clk) begin
		l2_rsp_q1_d <= l2_rsp_raw_rdata;
		dc_rsp_q1_d <= dc_rsp_raw_rdata;
		l2_rsp_q2_d <= l2_q1_muxed[LINE_BITS-1:0];
		l2_rsp_q1_a <= (HAS_L2 != 0) ? {LA_W{1'b0}} : ax_rsp_line;
		l2_rsp_q2_a <= l2_rsp_q1_a;
	end
	assign l2_rsp_line = l2_rsp_q2_a;
	assign l2_rsp_valid  = l2_rsp_q2_v;
	assign l2_rsp_write  = l2_rsp_q2_w;
	assign l2_rsp_user   = l2_rsp_q2_u;
	assign l2_rsp_rdata  = l2_rsp_q2_d;
	assign l2_rsp_error  = l2_rsp_q2_e;
	assign axi_pipe_idle = !l2_rsp_q1_nk && !l2_rsp_q2_nk;
	wire err_busy_w = err_v || bad_rq[0];
	wire m_idle_fsm = m_idle_q;

	atg_mc_prot #(
		.HAS_PROT(HAS_PROT), .HAS_PMEM(HAS_PMEM), .HAS_DC(HAS_DC), .NCLIENT(NCLIENT), .RMW_MASK(RMW_MASK),
		.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT), .VRAM_AW(VRAM_AW),
		.VRAM_BASE(VRAM_BASE), .LOCAL_BASE(LOCAL_BASE), .LOCAL_BYTES(LOCAL_BYTES),
		.RW(RW), .PLB(PROT_PLB), .PLB_W(PROT_PLB_W),
		.NGRANT(PROT_GRANTS), .GIDX_W(PROT_GIDX_W), .ROOT_KEEP(HAS_KEEP)
	) grant (
		.clk(clk), .rst_n(rst_n), .flush(flush_prot),
		.a_valid(a_full && !(HAS_DC != 0 && dc_panic && d_full)), .a_head(a_head), .a_data(a_data),
		.a_ap(a_ap), .a_take(a_take_raw),
		.d_valid(d_full), .d_head(d_head), .d_data(d_data), .d_ap(d_ap), .d_take(d_take),
		.aperture_base(aperture_base), .aperture_limit(aperture_limit),
		.g_valid(pg_valid), .g_ready(pg_ready), .g_write(pg_write), .g_line(pg_line), .g_be(pg_be),
		.g_wdata(pg_wdata), .g_user(pg_user), .g_nc(pg_nc),
		.err_busy(err_busy_w), .bad(bad), .bad_head(bad_head), .bad_line(bad_line),
		.bad_prot(bad_prot), .bad_mem(bad_mem), .bad_nofault(bad_nofault), .done(done), .done_chk(done_chk),
		.w_valid(l2_rsp_valid && l2_walk), .w_error(l2_rsp_error), .w_rdata(l2_rsp_rdata),
		.tbase(prot_tbase), .inv_valid(prot_inv_valid), .inv_g(prot_inv_g),
		.inv_n(prot_inv_n), .inv_pending(prot_inv_pending),
		.gw_valid(prot_gw_valid), .gw_idx(prot_gw_idx), .gw_data(prot_gw_data),
		.dc_prot_allow(dc_prot_allow), .disp_prot_chk_valid(disp_prot_chk_valid),
		.disp_prot_chk_pa(disp_prot_chk_pa), .disp_prot_chk_ready(disp_prot_chk_ready),
		.disp_prot_chk_hit(disp_prot_chk_hit)
	);

	/* Hardware MMU walker read-only bypass mux into L2/AXI */
	localparam [LINE_BITS-1:0] MMU_ZERO_LINE = {LINE_BITS{1'b0}};
	localparam [LINE_BYTES-1:0] MMU_ZERO_BE = {LINE_BYTES{1'b0}};
	reg mmu_walk_busy_r;
	reg [LINE_SHIFT-4:0] mmu_walk_off_r;
	wire mmu_walk_busy_c = (HAS_MMU_WALK != 0) ? mmu_walk_busy_r : 1'b0;
	wire mmu_walk_sel = (HAS_MMU_WALK != 0) && mmu_walk_req_valid && !mmu_walk_busy_c;
	wire [UW-1:0] mmu_walk_user = { 1'b0, {(RW){1'b0}}, MMU_WALK_KEY, 8'd0 } | ( {{(UW-1){1'b0}}, 1'b1} << 16 );
	assign mmu_walk_req_ready = (HAS_MMU_WALK != 0) && !mmu_walk_busy_c && g_ready;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			mmu_walk_busy_r <= 1'b0;
			mmu_walk_off_r <= {(LINE_SHIFT-3){1'b0}};
			mmu_walk_rsp_valid <= 1'b0;
			mmu_walk_rsp_data <= 64'd0;
			mmu_walk_rsp_error <= 1'b0;
		end else if (HAS_MMU_WALK != 0) begin
			mmu_walk_rsp_valid <= 1'b0;
			if (mmu_walk_req_valid && mmu_walk_req_ready) begin
				mmu_walk_busy_r <= 1'b1;
				mmu_walk_off_r <= mmu_walk_req_addr[LINE_SHIFT-1:3];
			end else if (l2_rsp_valid && l2_mmu_walk) begin
				mmu_walk_busy_r <= 1'b0;
				mmu_walk_rsp_valid <= 1'b1;
				mmu_walk_rsp_data <= l2_rsp_rdata[{mmu_walk_off_r, 6'd0} +: 64];
				mmu_walk_rsp_error <= l2_rsp_error;
			end
		end else begin
			mmu_walk_busy_r <= 1'b0;
			mmu_walk_off_r <= {(LINE_SHIFT-3){1'b0}};
			mmu_walk_rsp_valid <= 1'b0;
			mmu_walk_rsp_data <= 64'd0;
			mmu_walk_rsp_error <= 1'b0;
		end
	end

	assign pg_ready = mmu_walk_sel ? 1'b0 : g_ready;
	assign g_valid = mmu_walk_sel ? 1'b1 : pg_valid;
	assign g_write = mmu_walk_sel ? 1'b0 : pg_write;
	assign g_line  = mmu_walk_sel ? mmu_walk_req_addr[ADDR_W-1:LINE_SHIFT] : pg_line;
	assign g_be    = mmu_walk_sel ? MMU_ZERO_BE : pg_be;
	assign g_wdata = mmu_walk_sel ? MMU_ZERO_LINE : pg_wdata;
	assign g_nc    = mmu_walk_sel ? 1'b0 : pg_nc;
	assign g_user  = mmu_walk_sel ? mmu_walk_user : {pg_nc, pg_user};

	assign a_take = a_take_raw;
	assign t_req_ready = t_req_ready_raw;

	/*
	 * Responses: the L2/AXI subsystem's first (a walk's goes to atg_mc_prot), then
	 * a refused request's.  Route bit 0 = 0 with HAS_DC is the DC's own
	 * entry.  The tree always takes a response (its leaves always do, and a
	 * hop has room whenever the next one has), which the AXI master's
	 * responses need: they cannot wait.
	 */
	wire m_out = m_out_q2[19];
	wire err_out = err_v && !m_out && t_rsp_ready;
	wire [RW-1:0] rsp_route = m_out_q2[17] ? l2_rsp_user[16 +: RW] : err_route;
	wire rsp_dc = HAS_DC != 0 && !rsp_route[0];
`ifdef MUT_PROT_DATA
	wire [LINE_BITS-1:0] rsp_line = l2_rsp_rdata;
	wire [RFW-1:0] rsp_flit = {m_out ? l2_rsp_user[16+RW] : 1'b0, rsp_line, rsp_route,
		m_out ? l2_rsp_user[7:0] : err_tag,
		m_out ? l2_rsp_error : 1'b1, m_out ? l2_rsp_write : err_write};
`else
	localparam RSP_NSLICE = LINE_BITS / 16;
	wire [LINE_BITS-1:0] rsp_line;
	genvar grs;
	generate
		for (grs = 0; grs < RSP_NSLICE; grs = grs + 1) begin : g_mout_buf
			assign rsp_line[grs*16 +: 16] = m_out_q2[grs % 16] ? l2_rsp_rdata[grs*16 +: 16] : 16'd0;
		end
	endgenerate
	wire [7:0] rsp_tag_w = m_out_q2[16] ? l2_rsp_user[7:0] : err_tag;
	wire rsp_err_w = m_out_q2[18] ? l2_rsp_error : 1'b1;
	wire rsp_wr_w  = m_out_q2[18] ? l2_rsp_write : err_write;
	wire rsp_nc_w  = m_out_q2[18] ? l2_rsp_user[16+RW] : 1'b0;
	wire [RFW-1:0] rsp_flit = {rsp_nc_w, rsp_line, rsp_route, rsp_tag_w, rsp_err_w, rsp_wr_w};
`endif

	assign t_rsp_valid = (m_out || err_out) && !rsp_dc;
	assign t_rsp_data = rsp_flit;
	assign s_rsp_valid = (m_out || err_out) && rsp_dc;
	assign s_rsp_data = rsp_flit;

	/* The requests in the tree and the root (pend), with chk, of the units. */
	wire pend_zero;

	/*
	 * ROOT_KEEP: the root client's grants (route bit 0 = 0, not a walk),
	 * responses and refusals, left out of axi_idle.
	 */
	wire g_dc_walk = HAS_KEEP != 0 && g_user[15:8] == 8'hFF && g_user[0];
	wire pg_dc_walk = HAS_KEEP != 0 && pg_user[15:8] == 8'hFF && pg_user[0];
	wire l2_dc_walk = HAS_KEEP != 0 && l2_walk && l2_rsp_user[0];
	wire g_keep = (HAS_KEEP != 0 && g_user[15:8] != 8'hFF && !(HAS_MMU_WALK != 0 && g_user[15:8] == MMU_WALK_KEY) && !g_user[16]) || g_dc_walk;
	wire pg_keep = (HAS_KEEP != 0 && pg_user[15:8] != 8'hFF && !pg_user[16]) || pg_dc_walk;
	wire l2_keep = (HAS_KEEP != 0 && !l2_walk && !l2_mmu_walk && !l2_rsp_user[16]) || l2_dc_walk;
	wire bad_keep = HAS_KEEP != 0 && !bad_head[20];
	wire err_keep = HAS_KEEP != 0 && !err_route[0];
	wire ax_zero;

	atg_mc_cnt #(.NCLIENT(NCLIENT), .UNIT_MASK(UNIT_MASK), .KEEP_MASK(KEEP_MASK)) cnt (
		.clk(clk), .rst_n(rst_n), .flush(flush_cnt), .take(c_req_valid & c_req_ready_raw),
		.take_chk(HAS_PROT != 0 ? c_req_chk : {NCLIENT{1'b0}}), .rsp(rsp_valid), .done(done),
		.done_chk(done_chk), .done_keep(pg_valid && pg_ready ? pg_keep : bad && bad_keep),
		.ax_inc(g_valid && g_ready && !g_keep), .ax_dec(l2_rsp_valid && !l2_keep),
		.pend_zero(pend_zero), .chk_idle(chk_idle), .unit_idle(unit_idle), .ax_zero(ax_zero)
	);

	assign axi_idle = (HAS_KEEP != 0 ? ax_zero && l2_idle && !(err_v && !err_keep) :
		(m_idle_fsm && l2_idle) && !err_v) && axi_pipe_idle && t_rsp_idle && pend_zero;

	/*
	 * A granted request's AXI error (SLVERR/DECERR at the root's response,
	 * walks excluded: a table walk's error is a refusal with fault_mem): the
	 * client already gets rsp_error; one pending entry gives it a fault pulse
	 * with the client, the line and the direction, after a refusal's pulse
	 * of the same cycle.  AXE_SELF_MASK's clients report their own.
	 */
	function axe_self_of;
		input [7:0] key;
		integer ki;
		begin
			axe_self_of = 1'b0;
			for (ki = 0; ki < NCLIENT; ki = ki + 1)
				if (key == ki[7:0])
					axe_self_of = AXE_SELF_MASK[ki];
		end
	endfunction
	wire [7:0] axe_key = l2_rsp_user[15:8];
	wire axe_self = axe_self_of(axe_key);
	wire axe_hit = l2_rsp_valid && l2_rsp_error && !l2_walk && !l2_mmu_walk && !axe_self;
	reg axe_v, axe_write;
	reg [7:0] axe_client, axe_tag;
	reg [LA_W-1:0] axe_line;
	reg bad_nofault_r;
	wire axe_go = axe_v && !(bad_r && !bad_nofault_r);
	wire axe_ld = axe_hit && (!axe_v || axe_go);
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			axe_v <= 1'b0;
		else if (axe_ld)
			axe_v <= 1'b1;
		else if (axe_go)
			axe_v <= 1'b0;
	end
	always @(posedge clk) begin
		if (axe_ld) begin
			axe_client <= axe_key;
			axe_tag <= l2_rsp_user[7:0];
			axe_write <= l2_rsp_write;
			axe_line <= l2_rsp_line;
		end
	end

	/* flush drops a refusal's response, but not the root client's (ROOT_KEEP). */
	reg [HPW-1:0] bad_head_r;
	reg [LA_W-1:0] bad_line_r;
	reg bad_prot_r, bad_mem_r;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			bad_r  <= 1'b0;
			bad_rq <= 7'd0;
			bad_head_r <= {HPW{1'b0}};
			bad_line_r <= {LA_W{1'b0}};
			bad_prot_r <= 1'b0;
			bad_mem_r <= 1'b0;
			bad_nofault_r <= 1'b0;
		end else begin
			bad_r  <= bad && (!flush_cnt || bad_keep);
			bad_rq <= {7{bad && (!flush_cnt || bad_keep)}};
			bad_head_r <= bad_head;
			bad_line_r <= bad_line;
			bad_prot_r <= bad_prot;
			bad_mem_r <= bad_mem;
			bad_nofault_r <= bad_nofault;
		end
	end

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			err_v <= 1'b0;
			err_route <= {RW{1'b0}};
			err_tag <= 8'd0;
			err_write <= 1'b0;
			fault <= 1'b0;
			fault_client <= 8'd0;
			fault_addr <= {ADDR_W{1'b0}};
			fault_write <= 1'b0;
			fault_prot <= 1'b0;
			fault_slot <= 6'd0;
			fault_mem <= 1'b0;
			fault_tag <= 8'd0;
		end else begin
			fault <= 1'b0;
			if (bad_rq[0]) begin
				err_v <= 1'b1;
				err_tag <= bad_head_r[11:4];
				err_write <= bad_head_r[1];
			end else if (err_out || flush_cnt && !err_keep) begin
				err_v <= 1'b0;
			end
			if (bad_rq[6]) begin
				err_route <= bad_head_r[20 +: RW];
			end
			if (bad_rq[1] && !bad_nofault_r) begin
				fault <= 1'b1;
				fault_client <= bad_head_r[19:12];
				fault_write <= bad_head_r[1];
				fault_prot <= bad_prot_r;
			end else if (axe_go) begin
				fault <= 1'b1;
				fault_client <= axe_client;
				fault_write <= axe_write;
				fault_prot <= 1'b0;
			end
			if (bad_rq[2] && !bad_nofault_r) begin
				fault_addr[15:LINE_SHIFT] <= bad_line_r[15-LINE_SHIFT:0];
			end else if (axe_go) begin
				fault_addr[15:LINE_SHIFT] <= axe_line[15-LINE_SHIFT:0];
			end
			if (bad_rq[3] && !bad_nofault_r) begin
				fault_addr[ADDR_W-1:16] <= bad_line_r[LA_W-1:16-LINE_SHIFT];
			end else if (axe_go) begin
				fault_addr[ADDR_W-1:16] <= axe_line[LA_W-1:16-LINE_SHIFT];
			end
			if (bad_rq[4] && !bad_nofault_r) begin
				fault_slot <= bad_head_r[HW+1 +: 6];
				fault_mem  <= bad_mem_r;
				fault_tag  <= bad_head_r[11:4];
			end else if (axe_go) begin
				fault_slot <= 6'd0;
				fault_mem  <= 1'b0;
				fault_tag  <= axe_tag;
			end
			if (bad_rq[5] && !bad_nofault_r) begin
				fault_addr[LINE_SHIFT-1:0] <= {LINE_SHIFT{1'b0}};
			end
		end
	end
	wire unused_bad_r_asic = &{1'b0, bad_r};

	/* The destination: local (ID 0) or host (ID 1). */
	wire [ADDR_W:0] g_addr = {1'b0, g_line, {LINE_SHIFT{1'b0}}};
	wire g_host;
	generate
	if (HAS_LOCAL == 0) begin : g_host_off
		assign g_host = 1'b0;
		wire unused_g_addr = &{1'b0, g_addr, LOCAL_END};
	end else if (LOCAL_BASE == {ADDR_W{1'b0}}) begin : g_host_base0
		assign g_host = !(g_addr < LOCAL_END);
	end else begin : g_host_range
		assign g_host = !(g_addr >= {1'b0, LOCAL_BASE} && g_addr < LOCAL_END);
	end
	endgenerate

	/* Downstream AXI request/response wires */
	wire axi_req_valid, axi_req_ready, axi_req_write, axi_req_id;
	wire [LA_W-1:0] axi_req_line;
	wire [LINE_BYTES-1:0] axi_req_be;
	wire [LINE_BITS-1:0] axi_req_wdata;
	wire [AX_UW-1:0] axi_req_user;
	wire [7:0] axi_req_key;

	wire ax_rsp_valid, ax_rsp_write, ax_rsp_error;
	wire [AX_UW-1:0] ax_rsp_user;
	wire [LINE_BITS-1:0] ax_rsp_rdata;

	generate
	if (HAS_L2 != 0) begin : g_l2
		/* DC bypasses atg_mc_l2 completely so active scanout never stalls l2_idle or drops on flush */
		wire s_high = (HAS_DC != 0 && (g_user[15:8] != 8'hFF) &&
			!(HAS_MMU_WALK != 0 && g_user[15:8] == MMU_WALK_KEY) && !g_user[16]) || g_dc_walk;
		wire g_l2_nc = g_host || g_nc || s_high;
		wire l2_ctrl_inv_done;
		wire [3:0] l2_fsm;

		localparam SKID_W = 1 + LA_W + LINE_BYTES + LINE_BITS + UW + 3;
		wire l2_s_in_ready, l2_s_req_valid, l2_s_req_ready;
		wire [SKID_W-1:0] l2_s_req_data;
		wire [SKID_W-1:0] l2_s_in_vec = {g_write, g_line, g_be, g_wdata, g_user, g_host, g_l2_nc, 1'b0};
		atg_mc_skid #(.WIDTH(SKID_W), .RST_DATA(0)) u_l2_skid (
			.clk(clk), .rst_n(rst_n), .flush(flush_l2),
			.in_valid(g_valid && !s_high), .in_ready(l2_s_in_ready), .in_ready_b(), .in_ready_c(),
			.in_data(l2_s_in_vec),
			.out_valid(l2_s_req_valid), .out_valid_b(), .out_ready(l2_s_req_ready),
			.out_data(l2_s_req_data)
		);

		wire l2_req_write = l2_s_req_data[SKID_W-1];
		wire [LA_W-1:0] l2_req_line = l2_s_req_data[SKID_W-2 -: LA_W];
		wire [LINE_BYTES-1:0] l2_req_be = l2_s_req_data[SKID_W-2-LA_W -: LINE_BYTES];
		wire [LINE_BITS-1:0] l2_req_wdata = l2_s_req_data[UW+3 +: LINE_BITS];
		wire [UW-1:0] l2_req_user = l2_s_req_data[3 +: UW];
		wire l2_req_id = l2_s_req_data[2];
		wire l2_req_nc = l2_s_req_data[1];
		wire l2_req_high = l2_s_req_data[0];

		/* Dedicated DC bypass skid split across 10 parallel skids (FO <= 14 for M_SKID_W mux) */
		localparam DC_SKID_W = 1 + LA_W + LINE_BYTES + LINE_BITS + UW + 1;
		localparam integer N_DCS = 10;
		localparam integer DC_SW = (DC_SKID_W + N_DCS - 1) / N_DCS;
		wire [N_DCS-1:0] dc_byp_in_rdy_v, dc_byp_out_v, dc_byp_out_vb;
		wire dc_byp_out_ready;
		wire [DC_SKID_W-1:0] dc_byp_out_data;
		wire [DC_SKID_W-1:0] dc_byp_in_vec = {g_write, g_line, g_be, g_wdata, g_user, g_host};
		genvar g_dcs;
		for (g_dcs = 0; g_dcs < N_DCS; g_dcs = g_dcs + 1) begin : g_dc_skid
			localparam integer D0 = g_dcs * DC_SW;
			localparam integer DW = (D0 + DC_SW <= DC_SKID_W) ? DC_SW : (DC_SKID_W - D0);
			atg_mc_skid #(.WIDTH(DW), .RST_DATA(0)) u_dc_byp_skid (
				.clk(clk), .rst_n(rst_n), .flush(flush_l2 && HAS_KEEP == 0),
				.in_valid(g_valid && s_high), .in_ready(dc_byp_in_rdy_v[g_dcs]),
				.in_ready_b(), .in_ready_c(),
				.in_data(dc_byp_in_vec[D0 +: DW]),
				.out_valid(dc_byp_out_v[g_dcs]), .out_valid_b(dc_byp_out_vb[g_dcs]),
				.out_ready(dc_byp_out_ready),
				.out_data(dc_byp_out_data[D0 +: DW])
			);
		end
		wire dc_byp_in_ready  = dc_byp_in_rdy_v[0];
		wire dc_byp_out_valid = dc_byp_out_v[0];
		assign g_ready = s_high ? dc_byp_in_ready : l2_s_in_ready;

		wire dc_req_write = dc_byp_out_data[DC_SKID_W-1];
		wire [LA_W-1:0] dc_req_line = dc_byp_out_data[DC_SKID_W-2 -: LA_W];
		wire [LINE_BYTES-1:0] dc_req_be = dc_byp_out_data[DC_SKID_W-2-LA_W -: LINE_BYTES];
		wire [LINE_BITS-1:0] dc_req_wdata = dc_byp_out_data[UW+1 +: LINE_BITS];
		wire [UW-1:0] dc_req_user = dc_byp_out_data[1 +: UW];
		wire dc_req_id = dc_byp_out_data[0];

		/* Lossless DC bypass response FIFO (sized 2^(OUTSTANDING_LOG2+1) with credit bound) */
		localparam DC_RFIFO_LOG2 = OUTSTANDING_LOG2 + 1;
		localparam DC_RFIFO_W = 1 + 1 + UW + LINE_BITS;
		wire ax_rsp_is_dc = ax_rsp_user[UW];
		wire l2_s_rsp_valid, l2_s_rsp_write, l2_s_rsp_error;
		wire [UW-1:0] l2_s_rsp_user;
		wire [LINE_BITS-1:0] l2_s_rsp_rdata;

		wire dc_rf_in_rdy_unused, dc_rf_out_v;
		wire [DC_RFIFO_W-1:0] dc_rf_out_d;
		wire [DC_RFIFO_LOG2:0] dc_rf_cnt_unused;
		wire dc_rf_pop = dc_rf_out_v && !l2_s_rsp_valid;

		am_fifo #(.W(DC_RFIFO_W), .DEPTH_LOG2(DC_RFIFO_LOG2)) u_dc_rsp_fifo (
			.clk(clk), .rst_n(rst_n),
			.in_valid(ax_rsp_valid && ax_rsp_is_dc), .in_ready(dc_rf_in_rdy_unused),
			.in_data({ax_rsp_write, ax_rsp_error, ax_rsp_user[UW-1:0], ax_rsp_rdata}),
			.out_valid(dc_rf_out_v), .out_ready(dc_rf_pop), .out_data(dc_rf_out_d),
			.count(dc_rf_cnt_unused)
		);

		reg [DC_RFIFO_LOG2:0] dc_out_cnt;
		(* keep = "true", dont_touch = "true" *) reg [N_DCS-1:0] dc_full_q;
		wire [DC_RFIFO_LOG2:0] dc_out_inc, dc_out_dec;
		wire dc_inc_co_unused, dc_dec_bo_unused;
		am_add #(.W(DC_RFIFO_LOG2+1)) u_dc_cnt_inc (
			.a(dc_out_cnt), .b({(DC_RFIFO_LOG2+1){1'b0}}), .ci(1'b1),
			.s(dc_out_inc), .co(dc_inc_co_unused)
		);
		am_sub #(.W(DC_RFIFO_LOG2+1)) u_dc_cnt_dec (
			.a(dc_out_cnt), .b({(DC_RFIFO_LOG2+1){1'b0}}), .bi(1'b1),
			.d(dc_out_dec), .bo(dc_dec_bo_unused)
		);
		wire dc_out_full = dc_out_cnt[DC_RFIFO_LOG2];
		wire dc_byp_go = dc_byp_out_valid && !dc_out_full;
		wire dc_byp_fire = dc_byp_go && dc_byp_out_ready;
		wire [DC_RFIFO_LOG2:0] next_dc_out_cnt =
			(dc_byp_fire && !dc_rf_pop) ? dc_out_inc :
			((!dc_byp_fire && dc_rf_pop) ? dc_out_dec : dc_out_cnt);
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n) begin
				dc_out_cnt <= {(DC_RFIFO_LOG2+1){1'b0}};
				dc_full_q  <= {N_DCS{1'b0}};
			end else begin
				dc_out_cnt <= next_dc_out_cnt;
				dc_full_q  <= {N_DCS{next_dc_out_cnt[DC_RFIFO_LOG2]}};
			end
		end

		localparam M_SKID_W = 1 + LA_W + LINE_BYTES + LINE_BITS + AX_UW + 1 + 8;
		wire l2_m_req_valid, l2_m_req_ready, l2_m_req_write;
		wire [LA_W-1:0] l2_m_req_line;
		wire [LINE_BYTES-1:0] l2_m_req_be;
		wire [LINE_BITS-1:0] l2_m_req_wdata;
		wire [UW-1:0] l2_m_req_user;
		wire l2_m_req_id;
		wire [7:0] l2_m_req_key;
		wire [M_SKID_W-1:0] l2_m_req_data;
		wire l2_idle_raw;

		atg_mc_l2 #(
			.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
			.UW(UW), .WAYS(L2_WAYS), .SET_W(L2_SET_W)
		) l2 (
			.clk(clk), .rst_n(rst_n), .flush(flush_l2), .quiesce(quiesce),
			.s_req_valid(l2_s_req_valid), .s_req_ready(l2_s_req_ready), .s_req_write(l2_req_write),
			.s_req_line(l2_req_line), .s_req_be(l2_req_be), .s_req_wdata(l2_req_wdata),
			.s_req_user(l2_req_user), .s_req_id(l2_req_id), .s_req_nc(l2_req_nc),
			.s_req_high(l2_req_high),
			.s_rsp_valid(l2_s_rsp_valid), .s_rsp_write(l2_s_rsp_write), .s_rsp_user(l2_s_rsp_user),
			.s_rsp_rdata(l2_s_rsp_rdata), .s_rsp_error(l2_s_rsp_error),
			.m_req_valid(l2_m_req_valid), .m_req_ready(l2_m_req_ready), .m_req_write(l2_m_req_write),
			.m_req_line(l2_m_req_line), .m_req_be(l2_m_req_be), .m_req_wdata(l2_m_req_wdata),
			.m_req_user(l2_m_req_user), .m_req_id(l2_m_req_id), .m_req_key(l2_m_req_key),
			.m_rsp_valid(ax_rsp_valid && !ax_rsp_is_dc), .m_rsp_write(ax_rsp_write), .m_rsp_user(ax_rsp_user[UW-1:0]),
			.m_rsp_rdata(ax_rsp_rdata), .m_rsp_error(ax_rsp_error),
			.ctrl_inv_valid(l2_flush), .ctrl_inv_clean(1'b1), .ctrl_inv_range(1'b0),
			.ctrl_inv_base({LA_W{1'b0}}), .ctrl_inv_limit({LA_W{1'b0}}),
			.ctrl_inv_done(l2_ctrl_inv_done),
			.idle(l2_idle_raw), .fsm(l2_fsm)
		);

		wire [M_SKID_W-1:0] l2_m_in_vec = {l2_m_req_write, l2_m_req_line, l2_m_req_be, l2_m_req_wdata,
			{1'b0, l2_m_req_user}, l2_m_req_id, l2_m_req_key};
		wire [M_SKID_W-1:0] dc_m_in_vec = {dc_req_write, dc_req_line, dc_req_be, dc_req_wdata,
			{1'b1, dc_req_user}, dc_req_id, dc_req_user[15:8]};
		wire l2_m_skid_in_ready, l2_m_out_vb;
		assign dc_byp_out_ready = !dc_out_full && l2_m_skid_in_ready;
		assign l2_m_req_ready   = !dc_byp_go && l2_m_skid_in_ready;

		/* C(5,2) x C(5,2) = 100 distinct 4-subsets of dc_go_g[9:0] for FO <= 14 M_SKID_W mux */
		wire [N_DCS-1:0] dc_go_g = dc_byp_out_vb & ~dc_full_q;
		wire [9:0] dg_lp, dg_rp;
		assign dg_lp[0] = dc_go_g[0] && dc_go_g[1];
		assign dg_lp[1] = dc_go_g[0] && dc_go_g[2];
		assign dg_lp[2] = dc_go_g[0] && dc_go_g[3];
		assign dg_lp[3] = dc_go_g[0] && dc_go_g[4];
		assign dg_lp[4] = dc_go_g[1] && dc_go_g[2];
		assign dg_lp[5] = dc_go_g[1] && dc_go_g[3];
		assign dg_lp[6] = dc_go_g[1] && dc_go_g[4];
		assign dg_lp[7] = dc_go_g[2] && dc_go_g[3];
		assign dg_lp[8] = dc_go_g[2] && dc_go_g[4];
		assign dg_lp[9] = dc_go_g[3] && dc_go_g[4];
		assign dg_rp[0] = dc_go_g[5] && dc_go_g[6];
		assign dg_rp[1] = dc_go_g[5] && dc_go_g[7];
		assign dg_rp[2] = dc_go_g[5] && dc_go_g[8];
		assign dg_rp[3] = dc_go_g[5] && dc_go_g[9];
		assign dg_rp[4] = dc_go_g[6] && dc_go_g[7];
		assign dg_rp[5] = dc_go_g[6] && dc_go_g[8];
		assign dg_rp[6] = dc_go_g[6] && dc_go_g[9];
		assign dg_rp[7] = dc_go_g[7] && dc_go_g[8];
		assign dg_rp[8] = dc_go_g[7] && dc_go_g[9];
		assign dg_rp[9] = dc_go_g[8] && dc_go_g[9];
		wire [99:0] dg_q4;
		genvar g_dli, g_dlj, g_dms;
		for (g_dli = 0; g_dli < 10; g_dli = g_dli + 1) begin : g_dgl
			for (g_dlj = 0; g_dlj < 10; g_dlj = g_dlj + 1) begin : g_dgr
				assign dg_q4[g_dli*10 + g_dlj] = dg_lp[g_dli] && dg_rp[g_dlj];
			end
		end
		localparam integer MS_SLW = 7;
		localparam integer MS_NSL = (M_SKID_W + MS_SLW - 1) / MS_SLW;
		wire [M_SKID_W-1:0] l2_m_mux_vec;
		for (g_dms = 0; g_dms < MS_NSL; g_dms = g_dms + 1) begin : g_ms_mux
			localparam integer B0 = g_dms * MS_SLW;
			localparam integer BW = (B0 + MS_SLW <= M_SKID_W) ? MS_SLW : (M_SKID_W - B0);
			assign l2_m_mux_vec[B0 +: BW] = dg_q4[g_dms] ? dc_m_in_vec[B0 +: BW] : l2_m_in_vec[B0 +: BW];
		end

		atg_mc_skid #(.WIDTH(M_SKID_W), .RST_DATA(0)) u_l2_m_skid (
			.clk(clk), .rst_n(rst_n), .flush(1'b0),
			.in_valid(dc_byp_go || l2_m_req_valid), .in_ready(l2_m_skid_in_ready), .in_ready_b(), .in_ready_c(),
			.in_data(l2_m_mux_vec),
			.out_valid(axi_req_valid), .out_valid_b(l2_m_out_vb), .out_ready(axi_req_ready),
			.out_data(l2_m_req_data)
		);
		assign axi_req_write = l2_m_req_data[M_SKID_W-1];
		assign axi_req_line = l2_m_req_data[M_SKID_W-2 -: LA_W];
		assign axi_req_be = l2_m_req_data[M_SKID_W-2-LA_W -: LINE_BYTES];
		assign axi_req_wdata = l2_m_req_data[AX_UW+9 +: LINE_BITS];
		assign axi_req_user = l2_m_req_data[9 +: AX_UW];
		assign axi_req_id = l2_m_req_data[8];
		assign axi_req_key = l2_m_req_data[7:0];

		assign l2_rsp_raw_valid = l2_s_rsp_valid;
		assign l2_rsp_raw_write = l2_s_rsp_write;
		assign l2_rsp_raw_error = l2_s_rsp_error;
		assign l2_rsp_raw_user  = l2_s_rsp_user;
		assign l2_rsp_raw_rdata = l2_s_rsp_rdata;

		assign dc_rsp_raw_valid = dc_rf_out_v;
		assign dc_rsp_raw_write = dc_rf_out_d[DC_RFIFO_W-1];
		assign dc_rsp_raw_error = dc_rf_out_d[DC_RFIFO_W-2];
		assign dc_rsp_raw_user  = dc_rf_out_d[LINE_BITS +: UW];
		assign dc_rsp_raw_rdata = dc_rf_out_d[LINE_BITS-1:0];

		wire l2_m_non_dc = l2_m_out_vb && !axi_req_user[UW];
		assign l2_idle = l2_idle_raw && !l2_s_req_valid && !l2_m_non_dc &&
			(HAS_KEEP != 0 ? 1'b1 : (!dc_byp_out_valid && !dc_rf_out_v));
		assign l2_flush_done = l2_ctrl_inv_done;
		wire unused_l2 = &{1'b0, l2_fsm, dc_rf_in_rdy_unused, dc_rf_cnt_unused,
			dc_inc_co_unused, dc_dec_bo_unused, dc_byp_in_rdy_v[N_DCS-1:1],
			dc_byp_out_v[N_DCS-1:1], dg_q4};
	end else begin : g_no_l2
		/* Split read and write skids so DC/read traffic never stalls behind w_busy writes. */
		localparam integer N_NL2_WW = LA_W + LINE_BYTES + LINE_BITS + AX_UW + 1;
		localparam integer N_NL2_RW = LA_W + AX_UW + 1;
		localparam integer N_NL2_RS = 4;
		localparam integer NL2_RSW  = (N_NL2_RW + N_NL2_RS - 1) / N_NL2_RS;

		wire [N_NL2_RW-1:0] nl2_r_in_vec = {g_line, {1'b0, g_user}, g_host};
		wire [N_NL2_RW-1:0] nl2_r_out_vec;
		wire [N_NL2_RS-1:0] nl2_r_in_rdy, nl2_r_out_v, nl2_r_out_vb;
		wire                nl2_r_out_rdy = nl2_r_out_v[0] && axi_req_ready;
		genvar gr_s;
		for (gr_s = 0; gr_s < N_NL2_RS; gr_s = gr_s + 1) begin : g_nl2_rs
			localparam integer R0 = gr_s * NL2_RSW;
			localparam integer RW_S = (R0 + NL2_RSW <= N_NL2_RW) ? NL2_RSW : (N_NL2_RW - R0);
			atg_mc_skid #(.WIDTH(RW_S), .RST_DATA(0)) u_nol2_r_skid (
				.clk(clk), .rst_n(rst_n), .flush(1'b0),
				.in_valid(g_valid && !g_write), .in_ready(nl2_r_in_rdy[gr_s]), .in_ready_b(), .in_ready_c(),
				.in_data(nl2_r_in_vec[R0 +: RW_S]),
				.out_valid(nl2_r_out_v[gr_s]), .out_valid_b(nl2_r_out_vb[gr_s]), .out_ready(nl2_r_out_rdy),
				.out_data(nl2_r_out_vec[R0 +: RW_S])
			);
		end

		wire [N_NL2_WW-1:0] nl2_w_in_vec = {g_line, g_be, g_wdata, {1'b0, g_user}, g_host};
		wire [N_NL2_WW-1:0] nl2_w_out_vec;
		wire                nl2_w_in_rdy, nl2_w_out_v, nl2_w_out_vb;
		atg_mc_skid #(.WIDTH(N_NL2_WW), .RST_DATA(0)) u_nol2_w_skid (
			.clk(clk), .rst_n(rst_n), .flush(1'b0),
			.in_valid(g_valid && g_write), .in_ready(nl2_w_in_rdy), .in_ready_b(), .in_ready_c(),
			.in_data(nl2_w_in_vec),
			.out_valid(nl2_w_out_v), .out_valid_b(nl2_w_out_vb), .out_ready(!nl2_r_out_v[0] && axi_req_ready),
			.out_data(nl2_w_out_vec)
		);

		wire [LA_W-1:0]  nl2_r_line = nl2_r_out_vec[AX_UW+1 +: LA_W];
		wire [AX_UW-1:0] nl2_r_user = nl2_r_out_vec[1 +: AX_UW];
		wire             nl2_r_id   = nl2_r_out_vec[0];
		wire [LA_W-1:0]  nl2_w_line = nl2_w_out_vec[N_NL2_WW-1 -: LA_W];
		wire [AX_UW-1:0] nl2_w_user = nl2_w_out_vec[1 +: AX_UW];
		wire             nl2_w_id   = nl2_w_out_vec[0];

		assign g_ready       = g_write ? nl2_w_in_rdy : nl2_r_in_rdy[0];
		assign axi_req_valid = nl2_r_out_v[0] || nl2_w_out_v;
		assign axi_req_write = !nl2_r_out_v[0];
		assign axi_req_line  = nl2_r_out_v[1] ? nl2_r_line : nl2_w_line;
		assign axi_req_be    = nl2_w_out_vec[N_NL2_WW-1-LA_W -: LINE_BYTES];
		assign axi_req_wdata = nl2_w_out_vec[AX_UW+1 +: LINE_BITS];
		assign axi_req_user  = nl2_r_out_v[2] ? nl2_r_user : nl2_w_user;
		assign axi_req_id    = nl2_r_out_v[3] ? nl2_r_id   : nl2_w_id;
		assign axi_req_key   = nl2_r_out_vb[2] ? nl2_r_user[15:8] : nl2_w_user[15:8];
		assign l2_idle       = (HAS_KEEP != 0) ? 1'b1 : (!nl2_r_out_vb[0] && !nl2_w_out_vb);
		wire unused_nl2_r = &{1'b0, nl2_r_in_rdy[N_NL2_RS-1:1], nl2_r_out_vb, nl2_w_out_vb,
			ax_rsp_user[UW], g_nc};

		assign l2_rsp_raw_valid = ax_rsp_valid;
		assign l2_rsp_raw_write = ax_rsp_write;
		assign l2_rsp_raw_user  = ax_rsp_user[UW-1:0];
		assign l2_rsp_raw_rdata = ax_rsp_rdata;
		assign l2_rsp_raw_error = ax_rsp_error;

		assign dc_rsp_raw_valid = 1'b0;
		assign dc_rsp_raw_write = 1'b0;
		assign dc_rsp_raw_user  = {UW{1'b0}};
		assign dc_rsp_raw_rdata = {LINE_BITS{1'b0}};
		assign dc_rsp_raw_error = 1'b0;
		assign l2_flush_done = 1'b1;
	end
	endgenerate

	am_axi_master #(
		.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
		.DATA_W(DATA_W), .UW(AX_UW + LA_W), .OUTSTANDING_LOG2(OUTSTANDING_LOG2),
		.NID(HAS_LOCAL != 0 ? 2 : 1), .ID_W(1), .KEY_W(8)
	) axi (
		.clk(clk), .rst_n(rst_n), .halt(1'b0), .idle(m_idle), .req_valid(axi_req_valid),
		.req_ready(axi_req_ready), .req_write(axi_req_write), .req_line(axi_req_line), .req_be(axi_req_be),
		.req_wdata(axi_req_wdata), .req_user({axi_req_line, axi_req_user}), .req_id(axi_req_id),
		.req_key(axi_req_key), .rsp_valid(ax_rsp_valid), .rsp_write(ax_rsp_write),
		.rsp_user({ax_rsp_line, ax_rsp_user}), .rsp_rdata(ax_rsp_rdata), .rsp_error(ax_rsp_error),
		.m_awid(m_awid), .m_awaddr(m_awaddr), .m_awlen(m_awlen), .m_awsize(m_awsize),
		.m_awburst(m_awburst), .m_awcache(m_awcache), .m_awprot(m_awprot),
		.m_awvalid(m_awvalid), .m_awready(m_awready), .m_wdata(m_wdata),
		.m_wstrb(m_wstrb), .m_wlast(m_wlast), .m_wvalid(m_wvalid), .m_wready(m_wready),
		.m_bid(m_bid), .m_bresp(m_bresp), .m_bvalid(m_bvalid), .m_bready(m_bready_raw),
		.m_arid(m_arid), .m_araddr(m_araddr), .m_arlen(m_arlen), .m_arsize(m_arsize),
		.m_arburst(m_arburst), .m_arcache(m_arcache), .m_arprot(m_arprot),
		.m_arvalid(m_arvalid), .m_arready(m_arready), .m_rid(m_rid), .m_rdata(m_rdata),
		.m_rresp(m_rresp), .m_rlast(m_rlast), .m_rvalid(m_rvalid), .m_rready(m_rready)
	);

	reg mc_bus_stall_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			mc_bus_stall_r <= 1'b0;
		else
			mc_bus_stall_r <= (m_awvalid && !m_awready) || (m_wvalid && !m_wready) || (m_arvalid && !m_arready);
	end
	assign mc_bus_stall = mc_bus_stall_r;
	assign l2_idle_out = l2_idle;
	assign fsm = {!(m_idle_fsm && l2_idle), !axi_idle, !chk_idle, !unit_idle};
	wire unused_ok = &{1'b0, bad_head, s_req_valid, mmu_walk_req_addr[2:0]};
endmodule

`default_nettype wire
