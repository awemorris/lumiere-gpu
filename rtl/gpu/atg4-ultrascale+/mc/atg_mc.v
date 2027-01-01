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
 * With ATOM_IN_MC the SUs' atomics are performed at the root, between the
 * checks and the L2/AXI subsystem (atg_mc_atom_root), and axi_idle waits for
 * the one running; otherwise the atomic unit (atg_mc_atom) is a client of its
 * own.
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
 * Destinations (docs/ghci.md section 11.2): a granted request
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
	parameter [NCLIENT-1:0] SPLIT_MASK = {NCLIENT{1'b0}},	/* clients whose tag bit 6 requests */
	parameter [7:0] ALT_CLIENT = 8'd0,			/* carry this client number */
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
	parameter HAS_MMU_L1 = 0,
	parameter MMU_VA_BITS = 32,
	parameter MMU_PA_BITS = 40,
	parameter MMU_TLB_SETS = 16,
	parameter MMU_TLB_WAYS = 4,
	parameter MMU_MQ_DEPTH = 8,
	parameter USE_NOC_FABRIC = 0,	/* 0: flat crossbar (FPGA minimal), 1: Fat-Tree NoC (atg_rt2/3/4) */
	parameter SU_BASE = NCLIENT,	/* client index where SU subtree starts (used when USE_NOC_FABRIC=1) */
	parameter HAS_BLT = 1,		/* 0 when BLT client slot 1 is unused */
	parameter [NCLIENT-1:0] AXE_SELF_MASK = {NCLIENT{1'b0}},	/* clients that report their own AXI errors */
	parameter ATOM_IN_MC = 0,	/* 1: atg_mc_atom_root performs the atomics in the stream */
	parameter RFW_PORT = LINE_BYTES*8 + 11 + ((USE_NOC_FABRIC != 0) ? (((ROOT_CLIENT >= 0 && ROOT_CLIENT < NCLIENT) ? 1 : 0) + 6) : 4)
) (
	input wire clk,
	input wire rst_n,

	input wire [NCLIENT-1:0] c_take,
	input wire [NCLIENT-1:0] c_take_chk,
	input wire [NCLIENT-1:0] c_rsp_done,
	input wire t_req_valid,
	output wire t_req_ready,
	input wire [LINE_BYTES*8-1:0] t_req_data,
	input wire t_req_last,
	output wire t_rsp_valid,
	input wire t_rsp_ready,
	output wire [RFW_PORT-1:0] t_rsp_data,
	input wire s_req_valid,
	output wire s_req_ready,
	input wire [LINE_BYTES*8-1:0] s_req_data,
	input wire s_req_last,
	output wire s_rsp_valid,
	output wire [RFW_PORT-1:0] s_rsp_data,
	input wire t_rsp_idle,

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
	/* Display Controller watermark preemption signals */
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

	/* Unified L1 TLB miss/flush interface (HAS_MMU_L1=1) */
	output wire tlb_mmu_req_valid,
	output wire [3:0] tlb_mmu_req_session,
	output wire [MMU_VA_BITS-1:0] tlb_mmu_req_va,
	output wire [1:0] tlb_mmu_req_type,
	output wire [7:0] tlb_mmu_req_client,
	output wire tlb_mmu_req_perm_viol,
	input wire tlb_mmu_req_ready,
	input wire tlb_mmu_rsp_valid,
	input wire [MMU_PA_BITS-13:0] tlb_mmu_rsp_ppn,
	input wire [5:0] tlb_mmu_rsp_flags,
	input wire tlb_mmu_rsp_coherent,
	input wire tlb_mmu_rsp_fault,
	input wire tlb_flush_valid,
	input wire tlb_flush_all,
	input wire [3:0] tlb_flush_session,
	output wire tlb_flush_done,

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
`ifdef CFG_HAS_STG
	, output reg mc_inv_valid,
	output reg [ADDR_W-LINE_SHIFT-1:0] mc_inv_line
`endif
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

	wire m_bready_raw;

`ifdef SYNTH_KINTEX7
	wire mc_rst_sync, mc_rst_sync1, mc_rst_sync2;
	LUT1 #(.INIT(2'h1)) u_mc_rst0 (.I0(rst_n), .O(mc_rst_sync));
	LUT1 #(.INIT(2'h1)) u_mc_rst1 (.I0(rst_n), .O(mc_rst_sync1));
	LUT1 #(.INIT(2'h1)) u_mc_rst2 (.I0(rst_n), .O(mc_rst_sync2));

	assign m_bready = m_bready_raw;
`elsif SYNTH_KINTEX_ULTRASCALE
	wire mc_rst_sync, mc_rst_sync1, mc_rst_sync2;
	assign mc_rst_sync = |(((2'h1) >> (rst_n)) & 1'b1);
	assign mc_rst_sync1 = mc_rst_sync;
	assign mc_rst_sync2 = mc_rst_sync;

	assign m_bready = m_bready_raw;
`else
	assign m_bready = m_bready_raw;
`endif

	/* Split flush fanout across independent replicated CP registers or LUT1 buffers */
`ifdef SYNTH_KINTEX7
	wire flush_asm_raw, flush_cnt_raw, flush_l2_raw, flush_prot;
	generate
		if (USE_FLUSH_REP) begin : g_frep
			assign flush_asm_raw  = flush_rep[1];
			assign flush_cnt_raw  = flush_rep[2];
			assign flush_l2_raw   = flush_rep[3];
			LUT1 #(.INIT(2'h2)) u_flp (.I0(flush_rep[1]), .O(flush_prot));
		end else begin : g_fbuf
			LUT1 #(.INIT(2'h2)) u_fla (.I0(flush), .O(flush_asm_raw));
			LUT1 #(.INIT(2'h2)) u_flc (.I0(flush), .O(flush_cnt_raw));
			LUT1 #(.INIT(2'h2)) u_fll (.I0(flush), .O(flush_l2_raw));
			LUT1 #(.INIT(2'h2)) u_flp (.I0(flush), .O(flush_prot));
		end
	endgenerate
	wire flush_asm  = flush_asm_raw;
	wire flush_cnt  = flush_cnt_raw;
	wire flush_l2   = flush_l2_raw;
`elsif SYNTH_KINTEX_ULTRASCALE
	wire flush_asm_raw, flush_cnt_raw, flush_l2_raw, flush_prot;
	generate
		if (USE_FLUSH_REP) begin : g_frep
			assign flush_asm_raw  = flush_rep[1];
			assign flush_cnt_raw  = flush_rep[2];
			assign flush_l2_raw   = flush_rep[3];
			assign flush_prot = flush_rep[1];
		end else begin : g_fbuf
			assign flush_asm_raw = flush;
			assign flush_cnt_raw = flush;
			assign flush_l2_raw = flush;
			assign flush_prot = flush;
		end
	endgenerate
	wire flush_asm  = flush_asm_raw;
	wire flush_cnt  = flush_cnt_raw;
	wire flush_l2   = flush_l2_raw;
`else
	reg [4:0] flush_mc_q;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) flush_mc_q <= 5'd0;
		else if (USE_FLUSH_REP) flush_mc_q <= {flush_rep[1], flush_rep[1], flush_rep[3], flush_rep[2], flush_rep[1]};
		else flush_mc_q <= {5{flush}};
	end
	wire flush_asm  = flush_mc_q[0];
	wire flush_cnt  = flush_mc_q[1];
	wire flush_l2   = flush_mc_q[2];
	wire flush_prot = flush_mc_q[3];
	wire flush_asmb = flush_mc_q[4];
`endif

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
	wire tlb_o_valid, tlb_o_ap, tlb_o_tlb_fault, tlb_o_take, tlb_idle, tlb_a_take, tlb_skid_busy;
	wire [LINE_BITS-1:0] tlb_o_head, tlb_o_data;

	atg_mc_asm #(.LINE_BYTES(LINE_BYTES)) asm_a (
		.clk(clk), .rst_n(rst_n), .flush(flush_asm), .t_valid(t_req_valid), .t_ready(t_req_ready_raw),
		.t_data(t_req_data), .t_last(t_req_last), .t_ap(t_req_ap), .full(a_full), .head(a_head),
		.data(a_data), .ap_ok(a_ap), .take(a_take)
	);

	generate
	if (HAS_MMU_L1 != 0) begin : g_mmu_l1
		localparam TLB_SKID_W = 2 + LINE_BITS + LINE_BITS;
		wire tlb_raw_valid, tlb_raw_ap, tlb_raw_fault, tlb_raw_take;
		wire [LINE_BITS-1:0] tlb_raw_head, tlb_raw_data;
		wire [TLB_SKID_W-1:0] tlb_skid_out;
		atg_mc_tlb #(
			.ADDR_W(ADDR_W), .VA_BITS(MMU_VA_BITS), .PA_BITS(MMU_PA_BITS),
			.LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT),
			.VRAM_AW(VRAM_AW), .RW(RW),
			.SETS(MMU_TLB_SETS), .WAYS(MMU_TLB_WAYS), .MQ_DEPTH(MMU_MQ_DEPTH)
		) u_tlb (
			.clk(clk), .rst_n(rst_n), .flush(flush_asm),
			.a_full(a_full), .a_head(a_head), .a_data(a_data), .a_ap(a_ap),
			.a_take(tlb_a_take),
			.aperture_base(aperture_base), .aperture_limit(aperture_limit),
			.o_valid(tlb_raw_valid), .o_head(tlb_raw_head), .o_data(tlb_raw_data),
			.o_ap(tlb_raw_ap), .o_tlb_fault(tlb_raw_fault), .o_take(tlb_raw_take),
			.mmu_req_valid(tlb_mmu_req_valid), .mmu_req_session(tlb_mmu_req_session),
			.mmu_req_va(tlb_mmu_req_va), .mmu_req_type(tlb_mmu_req_type),
			.mmu_req_client(tlb_mmu_req_client), .mmu_req_perm_viol(tlb_mmu_req_perm_viol),
			.mmu_req_ready(tlb_mmu_req_ready),
			.mmu_rsp_valid(tlb_mmu_rsp_valid), .mmu_rsp_ppn(tlb_mmu_rsp_ppn),
			.mmu_rsp_flags(tlb_mmu_rsp_flags), .mmu_rsp_coherent(tlb_mmu_rsp_coherent),
			.mmu_rsp_fault(tlb_mmu_rsp_fault),
			.tlb_flush_valid(tlb_flush_valid), .tlb_flush_all(tlb_flush_all),
			.tlb_flush_session(tlb_flush_session), .tlb_flush_done(tlb_flush_done),
			.tlb_idle(tlb_idle)
		);
		atg_mc_skid #(.WIDTH(TLB_SKID_W), .RST_DATA(0)) u_tlb_skid (
			.clk(clk), .rst_n(rst_n), .flush(flush_asm),
			.in_valid(tlb_raw_valid), .in_ready(tlb_raw_take), .in_ready_b(), .in_ready_c(),
			.in_data({tlb_raw_ap, tlb_raw_fault, tlb_raw_head, tlb_raw_data}),
			.out_valid(tlb_o_valid), .out_valid_b(), .out_ready(tlb_o_take),
			.out_data(tlb_skid_out)
		);
		assign tlb_o_ap        = tlb_skid_out[TLB_SKID_W-1];
		assign tlb_o_tlb_fault = tlb_skid_out[TLB_SKID_W-2];
		assign tlb_o_head      = tlb_skid_out[LINE_BITS +: LINE_BITS];
		assign tlb_o_data      = tlb_skid_out[0 +: LINE_BITS];
		assign tlb_skid_busy   = tlb_o_valid;
	end else begin : g_no_mmu_l1
		assign tlb_skid_busy = 1'b0;
		assign tlb_o_valid = a_full;
		assign tlb_o_head = a_head;
		assign tlb_o_data = a_data;
		assign tlb_o_ap = a_ap;
		assign tlb_o_tlb_fault = 1'b0;
		assign tlb_a_take = tlb_o_take;
		assign tlb_idle = 1'b1;
		assign tlb_mmu_req_valid = 1'b0;
		assign tlb_mmu_req_session = 4'd0;
		assign tlb_mmu_req_va = {MMU_VA_BITS{1'b0}};
		assign tlb_mmu_req_type = 2'd0;
		assign tlb_mmu_req_client = 8'd0;
		assign tlb_mmu_req_perm_viol = 1'b0;
		assign tlb_flush_done = 1'b0;
		wire unused_tlb = &{1'b0, tlb_mmu_req_ready, tlb_mmu_rsp_valid, tlb_mmu_rsp_ppn,
			tlb_mmu_rsp_flags, tlb_mmu_rsp_coherent, tlb_mmu_rsp_fault,
			tlb_flush_valid, tlb_flush_all, tlb_flush_session};
	end
	endgenerate
	/* DC priority class assembler (s_req_*, spec §4.1):
	 * - DC requests never wait behind other units' requests (arbitrated first in grant).
	 * - GPU reset (flush_asm) does not empty DC's class when HAS_KEEP != 0 (ROOT_KEEP=1). */
`ifdef SYNTH_KINTEX7
	atg_mc_asm #(.LINE_BYTES(LINE_BYTES)) asm_d (
		.clk(clk), .rst_n(rst_n), .flush(flush_asm && HAS_KEEP == 0), .t_valid(HAS_DC != 0 && s_req_valid),
		.t_ready(s_req_ready), .t_data(s_req_data), .t_last(s_req_last), .t_ap(s_req_ap), .full(d_full),
		.head(d_head), .data(d_data), .ap_ok(d_ap), .take(d_take)
	);
`elsif SYNTH_KINTEX_ULTRASCALE
	atg_mc_asm #(.LINE_BYTES(LINE_BYTES)) asm_d (
		.clk(clk), .rst_n(rst_n), .flush(flush_asm && HAS_KEEP == 0), .t_valid(HAS_DC != 0 && s_req_valid),
		.t_ready(s_req_ready), .t_data(s_req_data), .t_last(s_req_last), .t_ap(s_req_ap), .full(d_full),
		.head(d_head), .data(d_data), .ap_ok(d_ap), .take(d_take)
	);
`else
	atg_mc_asm #(.LINE_BYTES(LINE_BYTES)) asm_d (
		.clk(clk), .rst_n(rst_n), .flush(flush_asmb && HAS_KEEP == 0), .t_valid(HAS_DC != 0 && s_req_valid),
		.t_ready(s_req_ready), .t_data(s_req_data), .t_last(s_req_last), .t_ap(s_req_ap), .full(d_full),
		.head(d_head), .data(d_data), .ap_ok(d_ap), .take(d_take)
	);
`endif

	/* The error response of a refused request. */
	reg err_v, bad_r;
`ifndef SYNTH_KINTEX_ULTRASCALE
	
`endif
	reg [6:0] bad_rq;
	reg [RW-1:0] err_route;
	reg [7:0] err_tag;
	reg err_write;

	wire pg_valid, pg_ready, pg_write, pg_nc, pg_atom;
	wire [LA_W-1:0] pg_line;
	wire [LINE_BYTES-1:0] pg_be;
	wire [LINE_BITS-1:0] pg_wdata;
	wire [16+RW-1:0] pg_user;
	/* The checked stream (gi_*), and past the atomic unit (g_*). */
	wire gi_valid, gi_ready, gi_write, gi_nc, gi_atom;
	wire [LA_W-1:0] gi_line;
	wire [LINE_BYTES-1:0] gi_be;
	wire [LINE_BITS-1:0] gi_wdata;
	wire [UW-1:0] gi_user;
	wire g_valid, g_ready, g_write, g_nc;
	wire [LA_W-1:0] g_line;
	wire [LINE_BYTES-1:0] g_be;
	wire [LINE_BITS-1:0] g_wdata;
	wire [UW-1:0] g_user;
	wire bad, bad_prot, bad_mem, bad_nofault, done, done_chk;
	wire [HPW-1:0] bad_head;
	wire [LA_W-1:0] bad_line;

	/* Responses from L2 cache / AXI master subsystem (l2_rsp_ds_*), and past
	 * the atomic unit (l2_rsp_raw_*). */
	wire l2_rsp_ds_valid;
	wire l2_rsp_ds_write;
	wire [UW-1:0] l2_rsp_ds_user;
	wire [LINE_BITS-1:0] l2_rsp_ds_rdata;
	wire l2_rsp_ds_error;
	wire l2_rsp_raw_valid;
	wire l2_rsp_raw_write;
	wire [UW-1:0] l2_rsp_raw_user;
	wire [LINE_BITS-1:0] l2_rsp_raw_rdata;
	wire l2_rsp_raw_error;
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

`ifdef SYNTH_KINTEX7
	assign l2_rsp_valid = l2_rsp_raw_valid;
	assign l2_rsp_write = l2_rsp_raw_write;
	assign l2_rsp_user  = l2_rsp_raw_user;
	assign l2_rsp_rdata = l2_rsp_raw_rdata;
	assign l2_rsp_error = l2_rsp_raw_error;
	assign l2_rsp_line = (HAS_L2 != 0) ? {LA_W{1'b0}} : ax_rsp_line;
	assign axi_pipe_idle = 1'b1;
	wire err_busy_w = err_v || bad_r;
	wire m_idle_fsm = m_idle;
`elsif SYNTH_KINTEX_ULTRASCALE
	assign l2_rsp_valid = l2_rsp_raw_valid;
	assign l2_rsp_write = l2_rsp_raw_write;
	assign l2_rsp_user  = l2_rsp_raw_user;
	assign l2_rsp_rdata = l2_rsp_raw_rdata;
	assign l2_rsp_error = l2_rsp_raw_error;
	assign l2_rsp_line = (HAS_L2 != 0) ? {LA_W{1'b0}} : ax_rsp_line;
	assign axi_pipe_idle = 1'b1;
	wire err_busy_w = err_v || bad_r;
	wire m_idle_fsm = m_idle;
`else
	wire l2_rsp_raw_walk = l2_rsp_raw_user[15:8] == 8'hFF;
	wire l2_rsp_raw_mmu_walk = (HAS_MMU_WALK != 0) && (l2_rsp_raw_user[15:8] == MMU_WALK_KEY);
	wire m_out_d0 = l2_rsp_raw_valid && !l2_rsp_raw_walk && !l2_rsp_raw_mmu_walk;
	wire l2_rsp_nonkeep0 = m_out_d0 && (l2_rsp_raw_user[16] || (HAS_KEEP == 0));

	reg                    l2_rsp_q1_v, l2_rsp_q1_w, l2_rsp_q1_e, l2_rsp_q1_nk;
	reg [UW-1:0]           l2_rsp_q1_u;
	reg [LINE_BITS-1:0]    l2_rsp_q1_d;
	reg [1:0]  m_out_q1;
	reg                    l2_rsp_q2_v, l2_rsp_q2_w, l2_rsp_q2_e, l2_rsp_q2_nk;
	reg [UW-1:0]           l2_rsp_q2_u;
	reg [LINE_BITS-1:0]    l2_rsp_q2_d;
	reg [19:0] m_out_q2;
	reg                    m_idle_q;

	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			l2_rsp_q1_v <= 1'b0;
			l2_rsp_q1_w <= 1'b0;
			l2_rsp_q1_e <= 1'b0;
			l2_rsp_q1_nk <= 1'b0;
			l2_rsp_q1_u <= {UW{1'b0}};
			m_out_q1    <= 2'd0;
			l2_rsp_q2_v <= 1'b0;
			l2_rsp_q2_w <= 1'b0;
			l2_rsp_q2_e <= 1'b0;
			l2_rsp_q2_nk <= 1'b0;
			l2_rsp_q2_u <= {UW{1'b0}};
			m_out_q2    <= 20'd0;
			m_idle_q    <= 1'b1;
		end else begin
			l2_rsp_q1_v <= l2_rsp_raw_valid;
			l2_rsp_q1_w <= l2_rsp_raw_write;
			l2_rsp_q1_e <= l2_rsp_raw_error;
			l2_rsp_q1_nk <= l2_rsp_nonkeep0;
			l2_rsp_q1_u <= l2_rsp_raw_user;
			m_out_q1    <= {2{m_out_d0}};
			l2_rsp_q2_v <= l2_rsp_q1_v;
			l2_rsp_q2_w <= l2_rsp_q1_w;
			l2_rsp_q2_e <= l2_rsp_q1_e;
			l2_rsp_q2_nk <= l2_rsp_q1_nk;
			l2_rsp_q2_u <= l2_rsp_q1_u;
			m_out_q2[9:0]   <= {10{m_out_q1[0]}};
			m_out_q2[19:10] <= {10{m_out_q1[1]}};
			m_idle_q    <= m_idle;
		end
	end
	reg [LA_W-1:0] l2_rsp_q1_a, l2_rsp_q2_a;
	always @(posedge clk) begin
		l2_rsp_q1_d <= l2_rsp_raw_rdata;
		l2_rsp_q2_d <= l2_rsp_q1_d;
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
`endif

	atg_mc_prot #(
		.HAS_PROT(HAS_PROT), .HAS_PMEM(HAS_PMEM), .HAS_DC(HAS_DC), .NCLIENT(NCLIENT), .RMW_MASK(RMW_MASK),
		.ADDR_W(ADDR_W), .LINE_BYTES(LINE_BYTES), .LINE_SHIFT(LINE_SHIFT), .VRAM_AW(VRAM_AW),
		.VRAM_BASE(VRAM_BASE), .LOCAL_BASE(LOCAL_BASE), .LOCAL_BYTES(LOCAL_BYTES),
		.RW(RW), .PLB(PROT_PLB), .PLB_W(PROT_PLB_W),
		.NGRANT(PROT_GRANTS), .GIDX_W(PROT_GIDX_W), .ROOT_KEEP(HAS_KEEP)
	) grant (
		.clk(clk), .rst_n(rst_n), .flush(flush_prot),
		.a_valid(tlb_o_valid && !tlb_o_tlb_fault && !(HAS_DC != 0 && dc_panic && d_full)), .a_head(tlb_o_head), .a_data(tlb_o_data),
		.a_ap(tlb_o_ap), .a_atom(tlb_o_head[HW + 20]), .a_take(a_take_raw),
		.d_valid(d_full), .d_head(d_head), .d_data(d_data), .d_ap(d_ap), .d_take(d_take),
		.aperture_base(aperture_base), .aperture_limit(aperture_limit),
		.g_valid(pg_valid), .g_ready(pg_ready), .g_write(pg_write), .g_line(pg_line), .g_be(pg_be),
		.g_wdata(pg_wdata), .g_user(pg_user), .g_nc(pg_nc), .g_atom(pg_atom),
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

`ifdef CFG_HAS_STG
	reg [LA_W-1:0] stg_va_fifo [0:3];
	reg [1:0] stg_va_wp, stg_va_rp;
	wire stg_va_push = tlb_o_valid && !tlb_o_tlb_fault && a_take_raw && tlb_o_head[1] && !(HAS_DC != 0 && dc_panic && d_full);
	wire stg_va_pop  = (pg_valid && pg_ready && pg_write && (pg_user[15:8] != 8'hFF)) || (bad && bad_head[1]);
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			stg_va_wp    <= 2'd0;
			stg_va_rp    <= 2'd0;
			mc_inv_valid <= 1'b0;
			mc_inv_line  <= {LA_W{1'b0}};
		end else if (flush_cnt) begin
			stg_va_wp    <= 2'd0;
			stg_va_rp    <= 2'd0;
			mc_inv_valid <= 1'b0;
		end else begin
			mc_inv_valid <= 1'b0;
			if (stg_va_push) begin
				stg_va_fifo[stg_va_wp] <= a_head[20 + RW +: LAW];
				case (stg_va_wp)
				2'd0: stg_va_wp <= 2'd1;
				2'd1: stg_va_wp <= 2'd2;
				2'd2: stg_va_wp <= 2'd3;
				default: stg_va_wp <= 2'd0;
				endcase
			end
			if (stg_va_pop) begin
				case (stg_va_rp)
				2'd0: stg_va_rp <= 2'd1;
				2'd1: stg_va_rp <= 2'd2;
				2'd2: stg_va_rp <= 2'd3;
				default: stg_va_rp <= 2'd0;
				endcase
				if (pg_valid && pg_ready && pg_write && (pg_user[15:8] != 8'hFF)) begin
					mc_inv_valid <= 1'b1;
					mc_inv_line  <= (HAS_MMU_L1 != 0) ? stg_va_fifo[stg_va_rp] : pg_line;
				end
			end
		end
	end
`endif

	/* Hardware MMU walker read-only bypass mux into L2/AXI */
	localparam [LINE_BITS-1:0] MMU_ZERO_LINE = {LINE_BITS{1'b0}};
	localparam [LINE_BYTES-1:0] MMU_ZERO_BE = {LINE_BYTES{1'b0}};
	reg mmu_walk_busy_r;
	reg [LINE_SHIFT-4:0] mmu_walk_off_r;
	wire mmu_walk_busy_c = (HAS_MMU_WALK != 0) ? mmu_walk_busy_r : 1'b0;
	wire mmu_walk_sel = (HAS_MMU_WALK != 0) && mmu_walk_req_valid && !mmu_walk_busy_c;
	wire [UW-1:0] mmu_walk_user = { 1'b0, {(RW){1'b0}}, MMU_WALK_KEY, 8'd0 } | ( {{(UW-1){1'b0}}, 1'b1} << 16 );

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

	wire pg_skid_busy;
	generate
	if (HAS_MMU_L1 != 0 && HAS_L2 != 0) begin : g_pg_skid
		localparam PG_SKID_W = 1 + LA_W + LINE_BYTES + LINE_BITS + 1 + 1 + UW;
		wire pg_s_in_v = mmu_walk_sel ? 1'b1 : pg_valid;
		wire [PG_SKID_W-1:0] pg_s_in_d = {
			mmu_walk_sel ? 1'b0 : pg_write,
			mmu_walk_sel ? mmu_walk_req_addr[ADDR_W-1:LINE_SHIFT] : pg_line,
			mmu_walk_sel ? MMU_ZERO_BE : pg_be,
			mmu_walk_sel ? MMU_ZERO_LINE : pg_wdata,
			mmu_walk_sel ? 1'b0 : pg_atom,
			mmu_walk_sel ? 1'b0 : pg_nc,
			mmu_walk_sel ? mmu_walk_user : {pg_nc, pg_user}
		};
		wire pg_s_in_r, pg_s_out_v;
		wire [PG_SKID_W-1:0] pg_s_out_d;
		atg_mc_skid #(.WIDTH(PG_SKID_W), .RST_DATA(0)) u_pg_skid (
			.clk(clk), .rst_n(rst_n), .flush(flush_l2 && HAS_KEEP == 0),
			.in_valid(pg_s_in_v), .in_ready(pg_s_in_r), .in_ready_b(), .in_ready_c(),
			.in_data(pg_s_in_d),
			.out_valid(pg_s_out_v), .out_valid_b(), .out_ready(gi_ready),
			.out_data(pg_s_out_d)
		);
		assign mmu_walk_req_ready = (HAS_MMU_WALK != 0) && !mmu_walk_busy_c && pg_s_in_r;
		assign pg_ready     = mmu_walk_sel ? 1'b0 : pg_s_in_r;
		assign gi_valid     = pg_s_out_v;
		assign gi_write     = pg_s_out_d[PG_SKID_W-1];
		assign gi_line      = pg_s_out_d[PG_SKID_W-2 -: LA_W];
		assign gi_be        = pg_s_out_d[PG_SKID_W-2-LA_W -: LINE_BYTES];
		assign gi_wdata     = pg_s_out_d[2+UW +: LINE_BITS];
		assign gi_atom      = pg_s_out_d[1+UW];
		assign gi_nc        = pg_s_out_d[UW];
		assign gi_user      = pg_s_out_d[UW-1:0];
		assign pg_skid_busy = pg_s_out_v;
	end else begin : g_no_pg_skid
		assign mmu_walk_req_ready = (HAS_MMU_WALK != 0) && !mmu_walk_busy_c && gi_ready;
		assign pg_ready     = mmu_walk_sel ? 1'b0 : gi_ready;
		assign gi_valid     = mmu_walk_sel ? 1'b1 : pg_valid;
		assign gi_write     = mmu_walk_sel ? 1'b0 : pg_write;
		assign gi_line      = mmu_walk_sel ? mmu_walk_req_addr[ADDR_W-1:LINE_SHIFT] : pg_line;
		assign gi_be        = mmu_walk_sel ? MMU_ZERO_BE : pg_be;
		assign gi_wdata     = mmu_walk_sel ? MMU_ZERO_LINE : pg_wdata;
		assign gi_atom      = mmu_walk_sel ? 1'b0 : pg_atom;
		assign gi_nc        = mmu_walk_sel ? 1'b0 : pg_nc;
		assign gi_user      = mmu_walk_sel ? mmu_walk_user : {pg_nc, pg_user};
		assign pg_skid_busy = 1'b0;
	end
	endgenerate

	/*
	 * The atomic unit: in the stream, and beside the responses.  The counters
	 * below see one request and one response of an atomic.
	 */
	wire atom_busy;
	generate
	if (ATOM_IN_MC != 0) begin : g_atom_root
		wire atom_p_valid;
		wire [31:0] atom_p_rdata_lo;
		atg_mc_atom_root #(
			.LA_W(LA_W), .LINE_BYTES(LINE_BYTES), .UW(UW)
		) atom (
			.clk(clk), .rst_n(rst_n), .busy(atom_busy),
			.i_valid(gi_valid), .i_ready(gi_ready), .i_write(gi_write), .i_atom(gi_atom), .i_line(gi_line),
			.i_be(gi_be), .i_wdata(gi_wdata), .i_nc(gi_nc), .i_user(gi_user),
			.o_valid(g_valid), .o_ready(g_ready), .o_write(g_write), .o_line(g_line),
			.o_be(g_be), .o_wdata(g_wdata), .o_nc(g_nc), .o_user(g_user),
			.r_valid(l2_rsp_ds_valid), .r_write(l2_rsp_ds_write), .r_user(l2_rsp_ds_user),
			.r_rdata(l2_rsp_ds_rdata), .r_error(l2_rsp_ds_error),
			.p_valid(atom_p_valid), .p_rdata_lo(atom_p_rdata_lo)
		);
		assign l2_rsp_raw_valid = atom_p_valid;
		assign l2_rsp_raw_rdata = {l2_rsp_ds_rdata[LINE_BITS-1:32], atom_p_rdata_lo};
	end else begin : g_no_atom_root
		assign gi_ready = g_ready;
		assign g_valid = gi_valid;
		assign g_write = gi_write;
		assign g_line = gi_line;
		assign g_be = gi_be;
		assign g_wdata = gi_wdata;
		assign g_nc = gi_nc;
		assign g_user = gi_user;
		assign atom_busy = 1'b0;
		assign l2_rsp_raw_valid = l2_rsp_ds_valid;
		assign l2_rsp_raw_rdata = l2_rsp_ds_rdata;
		wire unused_atom = &{1'b0, pg_atom};
	end
	endgenerate
	assign l2_rsp_raw_write = l2_rsp_ds_write;
	assign l2_rsp_raw_user = l2_rsp_ds_user;
	assign l2_rsp_raw_error = l2_rsp_ds_error;

	wire tlb_fault_fire = (HAS_MMU_L1 != 0) && tlb_o_valid && tlb_o_tlb_fault &&
		!err_busy_w && !bad && !(HAS_DC != 0 && dc_panic && d_full);
	assign tlb_o_take = tlb_fault_fire || a_take_raw;

`ifdef SYNTH_KINTEX7
	generate
		if (HAS_PROT == 0 && HAS_PMEM == 0 && HAS_DC == 0 && HAS_MMU_WALK == 0 && HAS_MMU_L1 == 0) begin : g_fast_atake
			LUT5 #(.INIT(32'h44444404)) u_atake (
				.I0(err_v), .I1(a_full), .I2(a_ap), .I3(a_head[2]), .I4(gi_ready),
				.O(a_take)
			);
			assign t_req_ready = t_req_ready_raw;
			wire unused_at_raw = a_take_raw;
		end else begin : g_gen_atake
			assign a_take = (HAS_MMU_L1 != 0) ? tlb_a_take : a_take_raw;
			assign t_req_ready = t_req_ready_raw;
		end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	generate
		if (HAS_PROT == 0 && HAS_PMEM == 0 && HAS_DC == 0 && HAS_MMU_WALK == 0 && HAS_MMU_L1 == 0) begin : g_fast_atake
			assign a_take = a_full && !err_v && (!a_ap || a_head[2] || gi_ready);
			assign t_req_ready = t_req_ready_raw;
			wire unused_at_raw = a_take_raw;
		end else begin : g_gen_atake
			assign a_take = (HAS_MMU_L1 != 0) ? tlb_a_take : a_take_raw;
			assign t_req_ready = t_req_ready_raw;
		end
	endgenerate
`else
	assign a_take = (HAS_MMU_L1 != 0) ? tlb_a_take : a_take_raw;
	assign t_req_ready = t_req_ready_raw;
`endif

	/*
	 * Responses: the L2/AXI subsystem's first (a walk's goes to atg_mc_prot), then
	 * a refused request's.  Route bit 0 = 0 with HAS_DC is the DC's own
	 * entry.  The tree always takes a response (its leaves always do, and a
	 * hop has room whenever the next one has), which the AXI master's
	 * responses need: they cannot wait.
	 */
`ifdef SYNTH_KINTEX7
	wire m_out = l2_rsp_valid && !l2_walk && !l2_mmu_walk;
	wire err_out = err_v && !m_out && t_rsp_ready;
	wire [RW-1:0] rsp_route = m_out ? l2_rsp_user[16 +: RW] : err_route;
`elsif SYNTH_KINTEX_ULTRASCALE
	wire m_out = l2_rsp_valid && !l2_walk && !l2_mmu_walk;
	wire err_out = err_v && !m_out && t_rsp_ready;
	wire [RW-1:0] rsp_route = m_out ? l2_rsp_user[16 +: RW] : err_route;
`else
	wire m_out = m_out_q2[19];
	wire err_out = err_v && !m_out && t_rsp_ready;
	wire [RW-1:0] rsp_route = m_out_q2[17] ? l2_rsp_user[16 +: RW] : err_route;
`endif
	wire rsp_dc = HAS_DC != 0 && !rsp_route[0];
`ifdef MUT_PROT_DATA
	wire [LINE_BITS-1:0] rsp_line = l2_rsp_rdata;
	wire [RFW-1:0] rsp_flit = {m_out ? l2_rsp_user[16+RW] : 1'b0, rsp_line, rsp_route,
		m_out ? l2_rsp_user[7:0] : err_tag,
		m_out ? l2_rsp_error : 1'b1, m_out ? l2_rsp_write : err_write};
`else
`ifdef SYNTH_KINTEX7
	localparam RSP_NSLICE = LINE_BITS / 16;
	wire [RSP_NSLICE:0] m_out_b;
	wire [LINE_BITS-1:0] rsp_line;
	genvar grs;
	generate
		for (grs = 0; grs < RSP_NSLICE; grs = grs + 1) begin : g_mout_buf
			LUT1 #(.INIT(2'h2)) u_mo (
				.I0(m_out), .O(m_out_b[grs])
			);
			assign rsp_line[grs*16 +: 16] = m_out_b[grs] ? l2_rsp_rdata[grs*16 +: 16] : 16'd0;
		end
	endgenerate
	LUT1 #(.INIT(2'h2)) u_mo_hdr (
		.I0(m_out), .O(m_out_b[RSP_NSLICE])
	);
	wire [RW-1:0] rsp_route_b = m_out_b[RSP_NSLICE] ? l2_rsp_user[16 +: RW] : err_route;
	wire [RFW-1:0] rsp_flit = {m_out_b[RSP_NSLICE] ? l2_rsp_user[16+RW] : 1'b0, rsp_line, rsp_route_b,
		m_out_b[RSP_NSLICE] ? l2_rsp_user[7:0] : err_tag,
		m_out_b[RSP_NSLICE] ? l2_rsp_error : 1'b1, m_out_b[RSP_NSLICE] ? l2_rsp_write : err_write};
`elsif SYNTH_KINTEX_ULTRASCALE
	localparam RSP_NSLICE = LINE_BITS / 16;
	wire [LINE_BITS-1:0] rsp_line;
	genvar grs;
	generate
		if (HAS_L2 == 0 && HAS_PROT == 0 && HAS_PMEM == 0 && HAS_MMU_WALK == 0) begin : g_mout_direct
			/* ax_rsp_rdata_r clears synchronously to 0 when not finishing a read, so no 512b mask is needed. */
			assign rsp_line = l2_rsp_rdata;
		end else begin : g_mout_mask
			for (grs = 0; grs < RSP_NSLICE; grs = grs + 1) begin : g_mout_buf
				assign rsp_line[grs*16 +: 16] = m_out ? l2_rsp_rdata[grs*16 +: 16] : 16'd0;
			end
		end
	endgenerate
	wire [RW-1:0] rsp_route_b = m_out ? l2_rsp_user[16 +: RW] : err_route;
	wire [RFW-1:0] rsp_flit = {m_out ? l2_rsp_user[16+RW] : 1'b0, rsp_line, rsp_route_b,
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
	wire gi_dc_walk = HAS_KEEP != 0 && gi_user[15:8] == 8'hFF && gi_user[0];
	wire pg_dc_walk = HAS_KEEP != 0 && pg_user[15:8] == 8'hFF && pg_user[0];
	wire l2_dc_walk = HAS_KEEP != 0 && l2_walk && l2_rsp_user[0];
	wire gi_keep = (HAS_KEEP != 0 && gi_user[15:8] != 8'hFF && !(HAS_MMU_WALK != 0 && gi_user[15:8] == MMU_WALK_KEY) && !gi_user[16]) || gi_dc_walk;
	wire pg_keep = (HAS_KEEP != 0 && pg_user[15:8] != 8'hFF && !pg_user[16]) || pg_dc_walk;
	wire l2_keep = (HAS_KEEP != 0 && !l2_walk && !l2_mmu_walk && !l2_rsp_user[16]) || l2_dc_walk;
	wire bad_eff = bad || tlb_fault_fire;
	wire [HPW-1:0] bad_head_eff = tlb_fault_fire ? tlb_o_head[HPW-1:0] : bad_head;
	wire bad_nofault_eff = tlb_fault_fire ? 1'b1 : bad_nofault;
	wire bad_keep = HAS_KEEP != 0 && !bad_head_eff[20];
	wire err_keep = HAS_KEEP != 0 && !err_route[0];
	wire ax_zero;

	atg_mc_cnt #(.NCLIENT(NCLIENT), .UNIT_MASK(UNIT_MASK), .KEEP_MASK(KEEP_MASK)) cnt (
		.clk(clk), .rst_n(rst_n), .flush(flush_cnt), .take(c_take),
		.take_chk(c_take_chk), .rsp(c_rsp_done), .done(done || tlb_fault_fire),
		.done_chk(done_chk || (tlb_fault_fire && tlb_o_head[HW])),
		.done_keep(pg_valid && pg_ready ? pg_keep : bad_eff && bad_keep),
		.ax_inc(gi_valid && gi_ready && !gi_keep), .ax_dec(l2_rsp_valid && !l2_keep),
		.pend_zero(pend_zero), .chk_idle(chk_idle), .unit_idle(unit_idle), .ax_zero(ax_zero)
	);

`ifdef SYNTH_KINTEX_ULTRASCALE
	reg t_rsp_idle_r;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n)
			t_rsp_idle_r <= 1'b1;
		else
			t_rsp_idle_r <= t_rsp_idle;
	end
	assign axi_idle = (HAS_KEEP != 0 ? ax_zero && l2_idle && !(err_v && !err_keep) :
		(m_idle_fsm && l2_idle) && !err_v) && axi_pipe_idle && t_rsp_idle_r && pend_zero &&
		!atom_busy && !pg_skid_busy && !tlb_skid_busy && (HAS_MMU_L1 == 0 || tlb_idle);
`else
	assign axi_idle = (HAS_KEEP != 0 ? ax_zero && l2_idle && !(err_v && !err_keep) :
		(m_idle_fsm && l2_idle) && !err_v) && axi_pipe_idle && t_rsp_idle && pend_zero &&
		!atom_busy && !pg_skid_busy && !tlb_skid_busy && (HAS_MMU_L1 == 0 || tlb_idle);
`endif

	/*
	 * A granted request's AXI error (SLVERR/DECERR at the root's response,
	 * walks excluded: a table walk's error is a refusal with fault_mem): the
	 * client already gets rsp_error; one pending entry gives it a fault pulse
	 * with the client, the line and the direction, after a refusal's pulse
	 * of the same cycle.  AXE_SELF_MASK's clients report their own.
	 */
	wire [7:0] axe_key = l2_rsp_user[15:8];
	wire axe_self = (axe_key < NCLIENT) && AXE_SELF_MASK[axe_key];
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
			bad_r  <= bad_eff && (!flush_cnt || bad_keep);
			bad_rq <= {7{bad_eff && (!flush_cnt || bad_keep)}};
			bad_head_r <= bad_head_eff;
			bad_line_r <= bad_line;
			bad_prot_r <= bad_prot;
			bad_mem_r <= bad_mem;
			bad_nofault_r <= bad_nofault_eff;
		end
	end

`ifdef SYNTH_KINTEX7
	wire err_load_raw = bad_r;
	wire [3:0] err_load_b;
	LUT1 #(.INIT(2'h2)) u_el0 (.I0(err_load_raw), .O(err_load_b[0]));
	LUT1 #(.INIT(2'h2)) u_el1 (.I0(err_load_raw), .O(err_load_b[1]));
	LUT1 #(.INIT(2'h2)) u_el2 (.I0(err_load_raw), .O(err_load_b[2]));
	LUT1 #(.INIT(2'h2)) u_el3 (.I0(err_load_raw), .O(err_load_b[3]));

	always @(posedge clk or posedge mc_rst_sync) begin
		if (mc_rst_sync) begin
			err_v <= 1'b0;
			fault <= 1'b0;
		end else begin
			fault <= 1'b0;
			if (err_load_raw) begin
				err_v <= 1'b1;
				if (!bad_nofault_r || axe_go)
					fault <= 1'b1;
			end else begin
				if (axe_go)
					fault <= 1'b1;
				if (err_out || flush_cnt && !err_keep)
					err_v <= 1'b0;
			end
		end
	end
	always @(posedge clk or posedge mc_rst_sync) begin
		if (mc_rst_sync) begin
			err_route <= {RW{1'b0}};
			err_tag <= 8'd0;
			err_write <= 1'b0;
			fault_client <= 8'd0;
			fault_write <= 1'b0;
			fault_prot <= 1'b0;
			fault_slot <= 6'd0;
			fault_mem <= 1'b0;
			fault_tag <= 8'd0;
			fault_addr <= {ADDR_W{1'b0}};
		end else begin
			if (err_load_b[0]) begin
				err_route <= bad_head_r[20 +: RW];
				err_tag <= bad_head_r[11:4];
				err_write <= bad_head_r[1];
			end
			if (err_load_b[1] && !bad_nofault_r) begin
				fault_client <= bad_head_r[19:12];
				fault_write <= bad_head_r[1];
				fault_prot <= bad_prot_r;
				fault_slot <= bad_head_r[HW+1 +: 6];
				fault_mem <= bad_mem_r;
				fault_tag <= bad_head_r[11:4];
			end else if (axe_go) begin
				fault_client <= axe_client;
				fault_write <= axe_write;
				fault_prot <= 1'b0;
				fault_slot <= 6'd0;
				fault_mem <= 1'b0;
				fault_tag <= axe_tag;
			end
			if (err_load_b[2] && !bad_nofault_r) begin
				fault_addr[15:0] <= {bad_line_r[15-LINE_SHIFT:0], {LINE_SHIFT{1'b0}}};
			end else if (axe_go) begin
				fault_addr[15:0] <= {axe_line[15-LINE_SHIFT:0], {LINE_SHIFT{1'b0}}};
			end
			if (err_load_b[3] && !bad_nofault_r) begin
				fault_addr[ADDR_W-1:16] <= bad_line_r[LA_W-1:16-LINE_SHIFT];
			end else if (axe_go) begin
				fault_addr[ADDR_W-1:16] <= axe_line[LA_W-1:16-LINE_SHIFT];
			end
		end
	end
`elsif SYNTH_KINTEX_ULTRASCALE
	wire err_load_raw = bad_r;
	wire [3:0] err_load_b;
	assign err_load_b[0] = err_load_raw;
	assign err_load_b[1] = err_load_raw;
	assign err_load_b[2] = err_load_raw;
	assign err_load_b[3] = err_load_raw;

	always @(posedge clk or posedge mc_rst_sync) begin
		if (mc_rst_sync) begin
			err_v <= 1'b0;
			fault <= 1'b0;
		end else begin
			fault <= 1'b0;
			if (err_load_raw) begin
				err_v <= 1'b1;
				if (!bad_nofault_r || axe_go)
					fault <= 1'b1;
			end else begin
				if (axe_go)
					fault <= 1'b1;
				if (err_out || flush_cnt && !err_keep)
					err_v <= 1'b0;
			end
		end
	end
	always @(posedge clk or posedge mc_rst_sync) begin
		if (mc_rst_sync) begin
			err_route <= {RW{1'b0}};
			err_tag <= 8'd0;
			err_write <= 1'b0;
			fault_client <= 8'd0;
			fault_write <= 1'b0;
			fault_prot <= 1'b0;
			fault_slot <= 6'd0;
			fault_mem <= 1'b0;
			fault_tag <= 8'd0;
			fault_addr <= {ADDR_W{1'b0}};
		end else begin
			if (err_load_b[0]) begin
				err_route <= bad_head_r[20 +: RW];
				err_tag <= bad_head_r[11:4];
				err_write <= bad_head_r[1];
			end
			if (err_load_b[1] && !bad_nofault_r) begin
				fault_client <= bad_head_r[19:12];
				fault_write <= bad_head_r[1];
				fault_prot <= bad_prot_r;
				fault_slot <= bad_head_r[HW+1 +: 6];
				fault_mem <= bad_mem_r;
				fault_tag <= bad_head_r[11:4];
			end else if (axe_go) begin
				fault_client <= axe_client;
				fault_write <= axe_write;
				fault_prot <= 1'b0;
				fault_slot <= 6'd0;
				fault_mem <= 1'b0;
				fault_tag <= axe_tag;
			end
			if (err_load_b[2] && !bad_nofault_r) begin
				fault_addr[15:0] <= {bad_line_r[15-LINE_SHIFT:0], {LINE_SHIFT{1'b0}}};
			end else if (axe_go) begin
				fault_addr[15:0] <= {axe_line[15-LINE_SHIFT:0], {LINE_SHIFT{1'b0}}};
			end
			if (err_load_b[3] && !bad_nofault_r) begin
				fault_addr[ADDR_W-1:16] <= bad_line_r[LA_W-1:16-LINE_SHIFT];
			end else if (axe_go) begin
				fault_addr[ADDR_W-1:16] <= axe_line[LA_W-1:16-LINE_SHIFT];
			end
		end
	end
`else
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
`endif

	/* The destination: local (ID 0) or host (ID 1). */
	wire [ADDR_W:0] g_addr = {1'b0, g_line, {LINE_SHIFT{1'b0}}};
	wire g_host = HAS_LOCAL != 0 && !(g_addr >= {1'b0, LOCAL_BASE} && g_addr < LOCAL_END);

	/* Downstream AXI request/response wires */
	wire axi_req_valid, axi_req_ready, axi_req_write, axi_req_id;
`ifndef SYNTH_KINTEX7
`ifdef SYNTH_KINTEX_ULTRASCALE
	wire ax_rd_ok_0, ax_rd_ok_1, ax_wr_ok_0, ax_wr_ok_1;
	wire ax_q_id;
`endif
`endif
	wire [LA_W-1:0] axi_req_line;
	wire [LINE_BYTES-1:0] axi_req_be;
	wire [LINE_BITS-1:0] axi_req_wdata;
	wire [AX_UW-1:0] axi_req_user;
	wire [7:0] axi_req_key;
	wire [7:0] axi_req_key_r;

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

		/* Dedicated DC bypass skid (immune to flush when HAS_KEEP != 0) */
		localparam DC_SKID_W = 1 + LA_W + LINE_BYTES + LINE_BITS + UW + 1;
		wire dc_byp_in_ready, dc_byp_out_valid, dc_byp_out_ready;
		wire [DC_SKID_W-1:0] dc_byp_out_data;
		wire [DC_SKID_W-1:0] dc_byp_in_vec = {g_write, g_line, g_be, g_wdata, g_user, g_host};
		atg_mc_skid #(.WIDTH(DC_SKID_W), .RST_DATA(0)) u_dc_byp_skid (
			.clk(clk), .rst_n(rst_n), .flush(flush_l2 && HAS_KEEP == 0),
			.in_valid(g_valid && s_high), .in_ready(dc_byp_in_ready), .in_ready_b(), .in_ready_c(),
			.in_data(dc_byp_in_vec),
			.out_valid(dc_byp_out_valid), .out_valid_b(), .out_ready(dc_byp_out_ready),
			.out_data(dc_byp_out_data)
		);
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

		am_fifo #(.W(DC_RFIFO_W), .DEPTH_LOG2(DC_RFIFO_LOG2), .SYNC_RST(0)) u_dc_rsp_fifo (
			.clk(clk), .rst_n(rst_n),
			.in_valid(ax_rsp_valid && ax_rsp_is_dc), .in_ready(dc_rf_in_rdy_unused),
			.in_data({ax_rsp_write, ax_rsp_error, ax_rsp_user[UW-1:0], ax_rsp_rdata}),
			.out_valid(dc_rf_out_v), .out_ready(dc_rf_pop), .out_data(dc_rf_out_d),
			.count(dc_rf_cnt_unused)
		);

		reg [DC_RFIFO_LOG2:0] dc_out_cnt;
		wire dc_out_full = dc_out_cnt[DC_RFIFO_LOG2];
		wire dc_byp_go = dc_byp_out_valid && !dc_out_full;
		wire dc_byp_fire = dc_byp_go && dc_byp_out_ready;
		always @(posedge clk or negedge rst_n) begin
			if (!rst_n)
				dc_out_cnt <= {(DC_RFIFO_LOG2+1){1'b0}};
			else if (dc_byp_fire && !dc_rf_pop)
				dc_out_cnt <= dc_out_cnt + {{DC_RFIFO_LOG2{1'b0}}, 1'b1};
			else if (!dc_byp_fire && dc_rf_pop)
				dc_out_cnt <= dc_out_cnt - {{DC_RFIFO_LOG2{1'b0}}, 1'b1};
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

		atg_mc_skid #(.WIDTH(M_SKID_W), .RST_DATA(0)) u_l2_m_skid (
			.clk(clk), .rst_n(rst_n), .flush(1'b0),
			.in_valid(dc_byp_go || l2_m_req_valid), .in_ready(l2_m_skid_in_ready), .in_ready_b(), .in_ready_c(),
			.in_data(dc_byp_go ? dc_m_in_vec : l2_m_in_vec),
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
		assign axi_req_key_r = l2_m_req_data[7:0];

		assign l2_rsp_ds_valid = l2_s_rsp_valid || dc_rf_out_v;
		assign l2_rsp_ds_write = l2_s_rsp_valid ? l2_s_rsp_write : dc_rf_out_d[DC_RFIFO_W-1];
		assign l2_rsp_ds_error = l2_s_rsp_valid ? l2_s_rsp_error : dc_rf_out_d[DC_RFIFO_W-2];
		assign l2_rsp_ds_user  = l2_s_rsp_valid ? l2_s_rsp_user  : dc_rf_out_d[LINE_BITS +: UW];
		assign l2_rsp_ds_rdata = l2_s_rsp_valid ? l2_s_rsp_rdata : dc_rf_out_d[LINE_BITS-1:0];

		wire l2_m_non_dc = l2_m_out_vb && !axi_req_user[UW];
		assign l2_idle = l2_idle_raw && !l2_s_req_valid && !l2_m_non_dc &&
			(HAS_KEEP != 0 ? 1'b1 : (!dc_byp_out_valid && !dc_rf_out_v));
		assign l2_flush_done = l2_ctrl_inv_done;
		wire unused_l2 = &{1'b0, l2_fsm, dc_rf_in_rdy_unused, dc_rf_cnt_unused};
	end else begin : g_no_l2
`ifdef SYNTH_KINTEX7
		assign g_ready = axi_req_ready;
		assign axi_req_valid = g_valid;
		assign axi_req_write = g_write;
		assign axi_req_line = g_line;
		assign axi_req_be = g_be;
		assign axi_req_wdata = g_wdata;
		assign axi_req_user = {1'b0, g_user};
		assign axi_req_id = g_host;
		assign axi_req_key = g_user[15:8];
		assign axi_req_key_r = g_user[15:8];
		assign l2_idle = 1'b1;
`elsif SYNTH_KINTEX_ULTRASCALE
		localparam integer NL2_NARROW_CL = (NCLIENT <= 16 && HAS_PROT == 0 && HAS_PMEM == 0 && HAS_MMU_WALK == 0) ? 1 : 0;
		localparam integer NL2_UW = NL2_NARROW_CL ? (UW - 4) : UW;
		localparam integer NL2_IDW = (HAS_LOCAL != 0) ? 1 : 0;
		localparam integer N_NL2_W = 1 + LA_W + LINE_BYTES + LINE_BITS + NL2_UW + NL2_IDW;
		localparam integer N_NL2_S = 8;
		localparam integer NL2_SW  = (N_NL2_W + N_NL2_S - 1) / N_NL2_S;
		wire [NL2_UW-1:0] nl2_in_user;
		wire [UW-1:0] nl2_out_user;
		wire nl2_out_id;
		wire [N_NL2_W-1:0] nl2_in_vec;
		wire [N_NL2_W-1:0] nl2_out_vec;
		if (NL2_NARROW_CL != 0) begin : g_nl2_nu
			assign nl2_in_user = {g_user[UW-1:16], g_user[11:0]};
			assign nl2_out_user = {nl2_out_vec[NL2_IDW+12 +: (UW-16)], 4'd0, nl2_out_vec[NL2_IDW +: 12]};
			wire unused_nl2_clhi = &{1'b0, g_user[15:12]};
		end else begin : g_nl2_fu
			assign nl2_in_user = g_user;
			assign nl2_out_user = nl2_out_vec[NL2_IDW +: UW];
		end
		if (HAS_LOCAL != 0) begin : g_nl2_id
			assign nl2_in_vec = {g_write, g_line, g_be, g_wdata, nl2_in_user, g_host};
			assign nl2_out_id = nl2_out_vec[0];
		end else begin : g_nl2_noid
			assign nl2_in_vec = {g_write, g_line, g_be, g_wdata, nl2_in_user};
			assign nl2_out_id = 1'b0;
			wire unused_nl2_host = g_host;
		end
		wire [N_NL2_S-1:0] nl2_in_rdy, nl2_out_v;
		genvar g_nl2;
		for (g_nl2 = 0; g_nl2 < N_NL2_S; g_nl2 = g_nl2 + 1) begin : g_nl2_sk
			localparam integer B0 = g_nl2 * NL2_SW;
			localparam integer BW = (B0 + NL2_SW <= N_NL2_W) ? NL2_SW : (N_NL2_W - B0);
			if (B0 < N_NL2_W) begin : g_act
				wire nl2_out_rdy_s;
				LUT6 #(.INIT(64'hFF00F0F0CCCCAAAA)) u_nl2_rdy (
					.I0(ax_rd_ok_0), .I1(ax_rd_ok_1), .I2(ax_wr_ok_0), .I3(ax_wr_ok_1),
					.I4(ax_q_id), .I5(axi_req_write),
					.O(nl2_out_rdy_s)
				);
				am_skid_usp #(.WIDTH(BW), .RST_DATA(0)) u_nol2_skid (
					.clk(clk), .rst_n(rst_n),
					.in_valid(g_valid), .in_ready(nl2_in_rdy[g_nl2]),
					.in_data(nl2_in_vec[B0 +: BW]),
					.out_valid(nl2_out_v[g_nl2]), .out_ready(nl2_out_rdy_s),
					.out_data(nl2_out_vec[B0 +: BW])
				);
			end else begin : g_idle
				assign nl2_in_rdy[g_nl2] = 1'b1;
				assign nl2_out_v[g_nl2]  = 1'b1;
			end
		end
		assign g_ready = nl2_in_rdy[0];
		assign axi_req_valid = nl2_out_v[0];
		assign axi_req_write = nl2_out_vec[N_NL2_W-1];
		assign axi_req_line  = nl2_out_vec[N_NL2_W-2 -: LA_W];
		assign axi_req_be    = nl2_out_vec[NL2_IDW+NL2_UW+LINE_BITS +: LINE_BYTES];
		assign axi_req_wdata = nl2_out_vec[NL2_IDW+NL2_UW +: LINE_BITS];
		assign axi_req_user  = {1'b0, nl2_out_user};
		assign axi_req_id    = nl2_out_id;
		assign axi_req_key   = nl2_out_user[15:8];
		assign axi_req_key_r = nl2_out_user[15:8];
		assign l2_idle = !nl2_out_v[0];
		assign l2_flush_done = 1'b1;
		wire unused_nl2_ctl = &{1'b0, nl2_in_rdy[N_NL2_S-1:1], nl2_out_v[N_NL2_S-1:1]};
`else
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
		assign axi_req_key_r = axi_req_key;
		assign l2_idle       = !nl2_r_out_vb[0] && !nl2_w_out_vb;
		wire unused_nl2_r = &{1'b0, nl2_r_in_rdy[N_NL2_RS-1:1], nl2_r_out_vb[1], nl2_r_out_vb[3]};
`endif

		assign l2_rsp_ds_valid = ax_rsp_valid;
		assign l2_rsp_ds_write = ax_rsp_write;
		assign l2_rsp_ds_user = ax_rsp_user[UW-1:0];
		assign l2_rsp_ds_rdata = ax_rsp_rdata;
		assign l2_rsp_ds_error = ax_rsp_error;
		assign l2_flush_done = 1'b1;
		wire unused_nol2_dc = &{1'b0, ax_rsp_user[UW], g_nc};
	end
	endgenerate

`ifdef SYNTH_KINTEX7
	localparam AX_NID = HAS_LOCAL != 0 ? 2 : 1;
	localparam AX_BEATS = LINE_BITS / DATA_W;
	/* verilator lint_off WIDTHTRUNC */
	localparam [7:0] AX_AXLEN = AX_BEATS - 1;
	/* verilator lint_on WIDTHTRUNC */
	localparam [2:0] AX_AXSIZE = DATA_W == 8 ? 3'd0 : DATA_W == 16 ? 3'd1 :
		DATA_W == 32 ? 3'd2 : DATA_W == 64 ? 3'd3 : DATA_W == 128 ? 3'd4 :
		DATA_W == 256 ? 3'd5 : DATA_W == 512 ? 3'd6 : 3'd7;
	localparam AX_O = OUTSTANDING_LOG2;
	localparam AX_D = 1 << AX_O;
	localparam [AX_O:0] AX_DEPTH = AX_D;
	localparam AX_SKW = 1 + LA_W;

	assign m_awlen = AX_AXLEN;
	assign m_arlen = AX_AXLEN;
	assign m_awsize = AX_AXSIZE;
	assign m_arsize = AX_AXSIZE;
	assign m_awburst = 2'b01;
	assign m_arburst = 2'b01;
	assign m_awcache = 4'b0011;
	assign m_arcache = 4'b0011;
	assign m_awprot = 3'b000;
	assign m_arprot = 3'b000;

	wire ax_q_id = AX_NID > 1 ? axi_req_id : 1'b0;
	wire ax_b_id = AX_NID > 1 ? m_bid : 1'b0;
	wire ax_r_id = AX_NID > 1 ? m_rid : 1'b0;

	wire [AX_NID-1:0] ax_wq_rdy, ax_wq_has, ax_wq_any, ax_rq_rdy, ax_rq_has, ax_rq_any;
	wire [AX_NID*AX_UW-1:0] ax_wq_user, ax_rq_user;
	wire [AX_NID*LA_W-1:0] ax_wq_line, ax_rq_line;

	reg ax_w_busy;
	reg [7:0] ax_w_beat;
	reg [LINE_BITS-1:0] ax_w_buf;
	reg [LINE_BYTES-1:0] ax_w_be;

	wire ax_aw_in_ready, ax_aw_out_valid;
	wire [AX_SKW-1:0] ax_aw_in_data = {ax_q_id, axi_req_line};
	wire [AX_SKW-1:0] ax_aw_out_data;
	wire ax_ar_in_ready, ax_ar_out_valid;
	wire [AX_SKW-1:0] ax_ar_in_data = {ax_q_id, axi_req_line};
	wire [AX_SKW-1:0] ax_ar_out_data;

	wire [AX_NID-1:0] ax_id_one = 1'b1;
	wire [1:0] ax_wq_has_w = {1'b0, ax_wq_has};
	wire [1:0] ax_rq_has_w = {1'b0, ax_rq_has};
	wire ax_w_other = (AX_NID == 2) ? (ax_q_id ? ax_wq_has_w[0] : ax_wq_has_w[1]) :
		|(ax_wq_has & ~(ax_id_one << ax_q_id));
	wire ax_r_other = (AX_NID == 2) ? (ax_q_id ? ax_rq_has_w[0] : ax_rq_has_w[1]) :
		|(ax_rq_has & ~(ax_id_one << ax_q_id));
	wire ax_wr_can = ax_aw_in_ready && !ax_w_busy && ax_wq_rdy[ax_q_id] && !ax_w_other;
	wire ax_rd_can = ax_ar_in_ready && ax_rq_rdy[ax_q_id] && !ax_r_other;

	reg aw_sk_in_rdy, aw_sk_out_val, aw_sk_val;
	reg [AX_SKW-1:0] aw_sk_out_d, aw_sk_d;
	reg ar_sk_in_rdy, ar_sk_out_val, ar_sk_val;
	reg [AX_SKW-1:0] ar_sk_out_d, ar_sk_d;

	wire [2:0] wv_g, wr_g, wb_g, mw_g;
	wire rv_g, rr_g;
	genvar g_wg;
	generate
		for (g_wg = 0; g_wg < 3; g_wg = g_wg + 1) begin : g_w_ctrl_grp
			if (HAS_PROT == 0 && HAS_PMEM == 0 && HAS_DC == 0 && HAS_L2 == 0 && HAS_MMU_WALK == 0) begin : g_wv_direct
				LUT5 #(.INIT(32'h00400000)) u_wv (
					.I0(err_v), .I1(a_full), .I2(a_ap), .I3(a_head[2]), .I4(a_head[1]),
					.O(wv_g[g_wg])
				);
			end else begin : g_wv_gen
				LUT2 #(.INIT(4'h8)) u_wv (
					.I0(axi_req_valid), .I1(axi_req_write), .O(wv_g[g_wg])
				);
			end
			if (AX_NID == 1) begin : g_wr_direct
				LUT4 #(.INIT(16'h4000)) u_wr (
					.I0(ax_w_busy), .I1(aw_sk_in_rdy), .I2(ax_wq_rdy[0]), .I3(rst_n),
					.O(wr_g[g_wg])
				);
			end else begin : g_wr_gen
				LUT2 #(.INIT(4'h8)) u_wr (
					.I0(ax_wr_can), .I1(rst_n), .O(wr_g[g_wg])
				);
			end
			LUT1 #(.INIT(2'h2)) u_wb (.I0(ax_w_busy), .O(wb_g[g_wg]));
			LUT1 #(.INIT(2'h2)) u_mw (.I0(m_wready),  .O(mw_g[g_wg]));
		end
		if (HAS_PROT == 0 && HAS_PMEM == 0 && HAS_DC == 0 && HAS_L2 == 0 && HAS_MMU_WALK == 0) begin : g_rv_direct
			LUT5 #(.INIT(32'h00000040)) u_rv (
				.I0(err_v), .I1(a_full), .I2(a_ap), .I3(a_head[2]), .I4(a_head[1]),
				.O(rv_g)
			);
		end else begin : g_rv_gen
			LUT2 #(.INIT(4'h2)) u_rv (
				.I0(axi_req_valid), .I1(axi_req_write), .O(rv_g)
			);
		end
		if (AX_NID == 1) begin : g_rr_direct
			LUT3 #(.INIT(8'h80)) u_rr (
				.I0(ar_sk_in_rdy), .I1(ax_rq_rdy[0]), .I2(rst_n),
				.O(rr_g)
			);
		end else begin : g_rr_gen
			LUT2 #(.INIT(4'h8)) u_rr (
				.I0(ax_rd_can), .I1(rst_n), .O(rr_g)
			);
		end
	endgenerate

	wire ax_wr_take, ax_rd_take;
	LUT2 #(.INIT(4'h8)) u_ax_wt (.I0(wv_g[0]), .I1(wr_g[0]), .O(ax_wr_take));
	LUT2 #(.INIT(4'h8)) u_ax_rt (.I0(rv_g),    .I1(rr_g),    .O(ax_rd_take));
	generate
		if (AX_NID == 1) begin : g_rdy_direct
			LUT6 #(.INIT(64'h40404040FF000000)) u_ax_rdy (
				.I0(ax_w_busy), .I1(aw_sk_in_rdy), .I2(ax_wq_rdy[0]),
				.I3(ar_sk_in_rdy), .I4(ax_rq_rdy[0]), .I5(axi_req_write),
				.O(axi_req_ready)
			);
		end else begin : g_rdy_gen
			LUT3 #(.INIT(8'hCA)) u_ax_rdy (
				.I0(rr_g), .I1(wr_g[0]), .I2(axi_req_write), .O(axi_req_ready)
			);
		end
	endgenerate

	/* 2-slice buffered AW skid (14 bits per slice -> fanout <= 14) */
	assign ax_aw_in_ready = aw_sk_in_rdy;
	assign ax_aw_out_valid = aw_sk_out_val;
	assign ax_aw_out_data = aw_sk_out_d;
	always @(posedge clk or posedge mc_rst_sync1) begin
		if (mc_rst_sync1) begin
			aw_sk_in_rdy <= 1'b1;
			aw_sk_out_val <= 1'b0;
			aw_sk_val <= 1'b0;
		end else begin
			if (aw_sk_val) begin
				if (m_awready) begin
					aw_sk_out_val <= 1'b1;
					aw_sk_val <= 1'b0;
					aw_sk_in_rdy <= 1'b1;
				end
			end else begin
				if (m_awready || !aw_sk_out_val)
					aw_sk_out_val <= ax_wr_take;
				else if (ax_wr_take && aw_sk_in_rdy) begin
					aw_sk_val <= 1'b1;
					aw_sk_in_rdy <= 1'b0;
				end
			end
		end
	end
	localparam AX_SKS = (AX_SKW + 13) / 14;
	wire [AX_SKS-1:0] aw_lo_b, aw_ls_b, aw_ss_b;
	genvar g_aws, g_awb;
	generate
		for (g_aws = 0; g_aws < AX_SKS; g_aws = g_aws + 1) begin : g_aw_skid_s
			localparam B0 = g_aws * 14;
			localparam BW = (B0 + 14 <= AX_SKW) ? 14 : (AX_SKW - B0);
			LUT4 #(.INIT(16'hCCD0)) u_lo (
				.I0(aw_sk_out_val), .I1(m_awready), .I2(ax_wr_take), .I3(aw_sk_val),
				.O(aw_lo_b[g_aws])
			);
			LUT2 #(.INIT(4'h8)) u_ls (
				.I0(ax_wr_take), .I1(aw_sk_in_rdy), .O(aw_ls_b[g_aws])
			);
			LUT1 #(.INIT(2'h2)) u_ss (
				.I0(aw_sk_val), .O(aw_ss_b[g_aws])
			);
			wire [BW-1:0] aw_nxt;
			for (g_awb = 0; g_awb < BW; g_awb = g_awb + 1) begin : g_aw_bit
				LUT3 #(.INIT(8'hCA)) u_mx (
					.I0(ax_aw_in_data[B0 + g_awb]), .I1(aw_sk_d[B0 + g_awb]), .I2(aw_ss_b[g_aws]),
					.O(aw_nxt[g_awb])
				);
			end
			always @(posedge clk) begin
				if (aw_lo_b[g_aws])
					aw_sk_out_d[B0 +: BW] <= aw_nxt;
				if (aw_ls_b[g_aws])
					aw_sk_d[B0 +: BW] <= ax_aw_in_data[B0 +: BW];
			end
		end
	endgenerate

	/* 2-slice buffered AR skid (14 bits per slice -> fanout <= 14) */
	assign ax_ar_in_ready = ar_sk_in_rdy;
	assign ax_ar_out_valid = ar_sk_out_val;
	assign ax_ar_out_data = ar_sk_out_d;
	always @(posedge clk or posedge mc_rst_sync1) begin
		if (mc_rst_sync1) begin
			ar_sk_in_rdy <= 1'b1;
			ar_sk_out_val <= 1'b0;
			ar_sk_val <= 1'b0;
		end else begin
			if (ar_sk_val) begin
				if (m_arready) begin
					ar_sk_out_val <= 1'b1;
					ar_sk_val <= 1'b0;
					ar_sk_in_rdy <= 1'b1;
				end
			end else begin
				if (m_arready || !ar_sk_out_val)
					ar_sk_out_val <= ax_rd_take;
				else if (ax_rd_take && ar_sk_in_rdy) begin
					ar_sk_val <= 1'b1;
					ar_sk_in_rdy <= 1'b0;
				end
			end
		end
	end
	wire [AX_SKS-1:0] ar_lo_b, ar_ls_b, ar_ss_b;
	genvar g_ars, g_arb;
	generate
		for (g_ars = 0; g_ars < AX_SKS; g_ars = g_ars + 1) begin : g_ar_skid_s
			localparam B0 = g_ars * 14;
			localparam BW = (B0 + 14 <= AX_SKW) ? 14 : (AX_SKW - B0);
			LUT4 #(.INIT(16'hCCD0)) u_lo (
				.I0(ar_sk_out_val), .I1(m_arready), .I2(ax_rd_take), .I3(ar_sk_val),
				.O(ar_lo_b[g_ars])
			);
			LUT2 #(.INIT(4'h8)) u_ls (
				.I0(ax_rd_take), .I1(ar_sk_in_rdy), .O(ar_ls_b[g_ars])
			);
			LUT1 #(.INIT(2'h2)) u_ss (
				.I0(ar_sk_val), .O(ar_ss_b[g_ars])
			);
			wire [BW-1:0] ar_nxt;
			for (g_arb = 0; g_arb < BW; g_arb = g_arb + 1) begin : g_ar_bit
				LUT3 #(.INIT(8'hCA)) u_mx (
					.I0(ax_ar_in_data[B0 + g_arb]), .I1(ar_sk_d[B0 + g_arb]), .I2(ar_ss_b[g_ars]),
					.O(ar_nxt[g_arb])
				);
			end
			always @(posedge clk) begin
				if (ar_lo_b[g_ars])
					ar_sk_out_d[B0 +: BW] <= ar_nxt;
				if (ar_ls_b[g_ars])
					ar_sk_d[B0 +: BW] <= ax_ar_in_data[B0 +: BW];
			end
		end
	endgenerate

	reg ax_rsp_valid_r, ax_rsp_write_r, ax_rsp_error_r;
	reg [AX_UW-1:0] ax_rsp_user_r;
	reg [LINE_BITS-1:0] ax_rsp_rdata_r;
	assign ax_rsp_valid = ax_rsp_valid_r;
	assign ax_rsp_write = ax_rsp_write_r;
	assign ax_rsp_user = ax_rsp_user_r;
	assign ax_rsp_rdata = ax_rsp_rdata_r;
	assign ax_rsp_error = ax_rsp_error_r;

	assign m_idle = !ax_aw_out_valid && !ax_w_busy && !ax_ar_out_valid &&
		!(|ax_wq_any) && !(|ax_rq_any) && !ax_rsp_valid_r;

	assign m_awid = ax_aw_out_data[LA_W];
	assign m_awaddr = {ax_aw_out_data[LA_W-1:0], {LINE_SHIFT{1'b0}}};
	assign m_awvalid = ax_aw_out_valid;
	assign m_wdata = ax_w_buf[DATA_W-1:0];
	assign m_wstrb = ax_w_be[DATA_W/8-1:0];
	assign m_wlast = ax_w_beat == AX_AXLEN;
	assign m_wvalid = ax_w_busy;

	assign m_arid = ax_ar_out_data[LA_W];
	assign m_araddr = {ax_ar_out_data[LA_W-1:0], {LINE_SHIFT{1'b0}}};
	assign m_arvalid = ax_ar_out_valid;
	assign m_rready = 1'b1;

	wire m_rv_g0;
	LUT1 #(.INIT(2'h2)) u_mrv0 (.I0(m_rvalid), .O(m_rv_g0));
	wire ax_r_done, ax_r_done_u;
	LUT2 #(.INIT(4'h8)) u_rdone  (.I0(m_rvalid), .I1(m_rlast), .O(ax_r_done));
	LUT2 #(.INIT(4'h8)) u_rdoneu (.I0(m_rvalid), .I1(m_rlast), .O(ax_r_done_u));
	assign m_bready_raw = !ax_r_done;
	wire ax_b_fire = m_bvalid && m_bready_raw;

	wire [AX_NID*LINE_BITS-1:0] ax_r_lines;
	wire [AX_NID-1:0] ax_r_errs;

	genvar g_id, g_fe, g_rs;
	generate
		for (g_id = 0; g_id < AX_NID; g_id = g_id + 1) begin : g_ax_ids
			localparam GID = g_id[0];

			/* WQ FIFO (register-based, buffered per-entry enables -> fanout <= 16) */
			(* ram_style = "registers" *) reg [AX_UW-1:0] wq_mem [0:AX_D-1];
			(* ram_style = "registers" *) reg [LA_W-1:0] wq_line_mem [0:AX_D-1];
			reg [AX_D*8-1:0] wq_keys;
			reg [AX_D-1:0] wq_full;
			reg [AX_O:0] wq_wp, wq_rp;
			wire [AX_O:0] wq_wp_nxt, wq_rp_nxt;
			wire wq_wco, wq_rco;
			am_add #(.W(AX_O + 1)) u_wq_w (.a(wq_wp), .b({(AX_O+1){1'b0}}), .ci(1'b1), .s(wq_wp_nxt), .co(wq_wco));
			am_add #(.W(AX_O + 1)) u_wq_r (.a(wq_rp), .b({(AX_O+1){1'b0}}), .ci(1'b1), .s(wq_rp_nxt), .co(wq_rco));
			assign ax_wq_rdy[g_id] = !((wq_wp[AX_O] != wq_rp[AX_O]) && (wq_wp[AX_O-1:0] == wq_rp[AX_O-1:0]));
			wire wq_oval = wq_wp != wq_rp;
			assign ax_wq_any[g_id] = wq_oval;
			wire wq_push = (ax_wr_take && ax_q_id == GID) && ax_wq_rdy[g_id];
			wire wq_pop = wq_oval && (ax_b_fire && ax_b_id == GID);
			wire [AX_O-1:0] wq_rp_b;
			for (g_fe = 0; g_fe < AX_O; g_fe = g_fe + 1) begin : g_wq_rpb
				LUT1 #(.INIT(2'h2)) u_rpb (.I0(wq_rp[g_fe]), .O(wq_rp_b[g_fe]));
			end
			assign ax_wq_user[g_id*AX_UW +: AX_UW] = wq_mem[wq_rp_b];
			assign ax_wq_line[g_id*LA_W +: LA_W] = wq_line_mem[wq_rp_b];
			wire [AX_D-1:0] wq_entry_match;
			for (g_fe = 0; g_fe < AX_D; g_fe = g_fe + 1) begin : g_wq_m
				wire wq_m0 = (wq_keys[g_fe*8 +: 3] == axi_req_key[2:0]);
				wire wq_m1 = (wq_keys[g_fe*8+3 +: 3] == axi_req_key[5:3]);
				wire wq_m2 = wq_full[g_fe] && (wq_keys[g_fe*8+6 +: 2] == axi_req_key[7:6]);
				assign wq_entry_match[g_fe] = wq_m0 && wq_m1 && wq_m2;
			end
			assign ax_wq_has[g_id] = |wq_entry_match;
			always @(posedge clk or posedge mc_rst_sync2) begin
				if (mc_rst_sync2) begin
					wq_wp <= {(AX_O + 1){1'b0}};
					wq_rp <= {(AX_O + 1){1'b0}};
				end else begin
					if (wq_push)
						wq_wp <= wq_wp_nxt;
					if (wq_pop)
						wq_rp <= wq_rp_nxt;
				end
			end
			for (g_fe = 0; g_fe < AX_D; g_fe = g_fe + 1) begin : g_wq_ent
				wire wq_hit_w = wq_push && (wq_wp[AX_O-1:0] == g_fe[AX_O-1:0]);
				wire wq_hit_r = wq_pop && (wq_rp[AX_O-1:0] == g_fe[AX_O-1:0]);
				wire wq_we_m, wq_we_k;
				if (AX_NID == 1 && AX_O == 2) begin : g_wq_we_fast
					localparam [15:0] WQ_HIT_INIT = (16'h0008 << (g_fe * 4));
					LUT4 #(.INIT(WQ_HIT_INIT)) u_wm (
						.I0(wv_g[0]), .I1(wr_g[0]), .I2(wq_wp[0]), .I3(wq_wp[1]),
						.O(wq_we_m)
					);
					LUT4 #(.INIT(WQ_HIT_INIT)) u_wk (
						.I0(wv_g[0]), .I1(wr_g[0]), .I2(wq_wp[0]), .I3(wq_wp[1]),
						.O(wq_we_k)
					);
					wire unused_wq_hw = wq_hit_w;
				end else if (AX_NID == 2 && AX_O == 2) begin : g_wq_we_fast2
					localparam [31:0] WQ_HIT_INIT = (32'h00000001 << {g_fe[1:0], GID, 2'b11});
					LUT5 #(.INIT(WQ_HIT_INIT)) u_wm (
						.I0(wv_g[0]), .I1(wr_g[0]), .I2(ax_q_id), .I3(wq_wp[0]), .I4(wq_wp[1]),
						.O(wq_we_m)
					);
					LUT5 #(.INIT(WQ_HIT_INIT)) u_wk (
						.I0(wv_g[0]), .I1(wr_g[0]), .I2(ax_q_id), .I3(wq_wp[0]), .I4(wq_wp[1]),
						.O(wq_we_k)
					);
					wire unused_wq_hw = wq_hit_w;
				end else begin : g_wq_we_gen
					LUT1 #(.INIT(2'h2)) u_wm (.I0(wq_hit_w), .O(wq_we_m));
					LUT1 #(.INIT(2'h2)) u_wk (.I0(wq_hit_w), .O(wq_we_k));
				end
				always @(posedge clk or posedge mc_rst_sync2) begin
					if (mc_rst_sync2) begin
						wq_full[g_fe] <= 1'b0;
					end else begin
						if (wq_hit_r)
							wq_full[g_fe] <= 1'b0;
						if (wq_we_k)
							wq_full[g_fe] <= 1'b1;
					end
				end
				always @(posedge clk) begin
					if (wq_we_k) begin
						wq_keys[g_fe*8 +: 8] <= axi_req_key;
						wq_mem[g_fe][AX_UW-1:16] <= axi_req_user[AX_UW-1:16];
					end
					if (wq_we_m) begin
						wq_mem[g_fe][15:0] <= axi_req_user[15:0];
						wq_line_mem[g_fe] <= axi_req_line;
					end
				end
			end

			/* RQ FIFO (register-based, buffered per-entry enables -> fanout <= 16) */
			(* ram_style = "registers" *) reg [AX_UW-1:0] rq_mem [0:AX_D-1];
			(* ram_style = "registers" *) reg [LA_W-1:0] rq_line_mem [0:AX_D-1];
			reg [AX_D*8-1:0] rq_keys;
			reg [AX_D-1:0] rq_full;
			reg [AX_O:0] rq_wp, rq_rp;
			wire [AX_O:0] rq_wp_nxt, rq_rp_nxt;
			wire rq_wco, rq_rco;
			am_add #(.W(AX_O + 1)) u_rq_w (.a(rq_wp), .b({(AX_O+1){1'b0}}), .ci(1'b1), .s(rq_wp_nxt), .co(rq_wco));
			am_add #(.W(AX_O + 1)) u_rq_r (.a(rq_rp), .b({(AX_O+1){1'b0}}), .ci(1'b1), .s(rq_rp_nxt), .co(rq_rco));
			assign ax_rq_rdy[g_id] = !((rq_wp[AX_O] != rq_rp[AX_O]) && (rq_wp[AX_O-1:0] == rq_rp[AX_O-1:0]));
			wire rq_oval = rq_wp != rq_rp;
			assign ax_rq_any[g_id] = rq_oval;
			wire rq_push = (ax_rd_take && ax_q_id == GID) && ax_rq_rdy[g_id];
			wire rq_pop = rq_oval && (ax_r_done && ax_r_id == GID);
			wire [AX_O-1:0] rq_rp_b;
			for (g_fe = 0; g_fe < AX_O; g_fe = g_fe + 1) begin : g_rq_rpb
				LUT1 #(.INIT(2'h2)) u_rpb (.I0(rq_rp[g_fe]), .O(rq_rp_b[g_fe]));
			end
			assign ax_rq_user[g_id*AX_UW +: AX_UW] = rq_mem[rq_rp_b];
			assign ax_rq_line[g_id*LA_W +: LA_W] = rq_line_mem[rq_rp_b];
			wire [AX_D-1:0] rq_entry_match;
			for (g_fe = 0; g_fe < AX_D; g_fe = g_fe + 1) begin : g_rq_m
				wire rq_m0 = (rq_keys[g_fe*8 +: 3] == axi_req_key_r[2:0]);
				wire rq_m1 = (rq_keys[g_fe*8+3 +: 3] == axi_req_key_r[5:3]);
				wire rq_m2 = rq_full[g_fe] && (rq_keys[g_fe*8+6 +: 2] == axi_req_key_r[7:6]);
				assign rq_entry_match[g_fe] = rq_m0 && rq_m1 && rq_m2;
			end
			assign ax_rq_has[g_id] = |rq_entry_match;
			always @(posedge clk or posedge mc_rst_sync2) begin
				if (mc_rst_sync2) begin
					rq_wp <= {(AX_O + 1){1'b0}};
					rq_rp <= {(AX_O + 1){1'b0}};
				end else begin
					if (rq_push)
						rq_wp <= rq_wp_nxt;
					if (rq_pop)
						rq_rp <= rq_rp_nxt;
				end
			end
			for (g_fe = 0; g_fe < AX_D; g_fe = g_fe + 1) begin : g_rq_ent
				wire rq_hit_w = rq_push && (rq_wp[AX_O-1:0] == g_fe[AX_O-1:0]);
				wire rq_hit_r = rq_pop && (rq_rp[AX_O-1:0] == g_fe[AX_O-1:0]);
				wire rq_we_m, rq_we_k;
				if (AX_NID == 1 && AX_O == 2) begin : g_rq_we_fast
					localparam [15:0] RQ_HIT_INIT = (16'h0008 << (g_fe * 4));
					LUT4 #(.INIT(RQ_HIT_INIT)) u_wm (
						.I0(rv_g), .I1(rr_g), .I2(rq_wp[0]), .I3(rq_wp[1]),
						.O(rq_we_m)
					);
					LUT4 #(.INIT(RQ_HIT_INIT)) u_wk (
						.I0(rv_g), .I1(rr_g), .I2(rq_wp[0]), .I3(rq_wp[1]),
						.O(rq_we_k)
					);
					wire unused_rq_hw = rq_hit_w;
				end else if (AX_NID == 2 && AX_O == 2) begin : g_rq_we_fast2
					localparam [31:0] RQ_HIT_INIT = (32'h00000001 << {g_fe[1:0], GID, 2'b11});
					LUT5 #(.INIT(RQ_HIT_INIT)) u_wm (
						.I0(rv_g), .I1(rr_g), .I2(ax_q_id), .I3(rq_wp[0]), .I4(rq_wp[1]),
						.O(rq_we_m)
					);
					LUT5 #(.INIT(RQ_HIT_INIT)) u_wk (
						.I0(rv_g), .I1(rr_g), .I2(ax_q_id), .I3(rq_wp[0]), .I4(rq_wp[1]),
						.O(rq_we_k)
					);
					wire unused_rq_hw = rq_hit_w;
				end else begin : g_rq_we_gen
					LUT1 #(.INIT(2'h2)) u_wm (.I0(rq_hit_w), .O(rq_we_m));
					LUT1 #(.INIT(2'h2)) u_wk (.I0(rq_hit_w), .O(rq_we_k));
				end
				always @(posedge clk or posedge mc_rst_sync2) begin
					if (mc_rst_sync2) begin
						rq_full[g_fe] <= 1'b0;
					end else begin
						if (rq_hit_r)
							rq_full[g_fe] <= 1'b0;
						if (rq_we_k)
							rq_full[g_fe] <= 1'b1;
					end
				end
				always @(posedge clk) begin
					if (rq_we_k) begin
						rq_keys[g_fe*8 +: 8] <= axi_req_key;
						rq_mem[g_fe][AX_UW-1:16] <= axi_req_user[AX_UW-1:16];
					end
					if (rq_we_m) begin
						rq_mem[g_fe][15:0] <= axi_req_user[15:0];
						rq_line_mem[g_fe] <= axi_req_line;
					end
				end
			end

			wire me_r = m_rv_g0 && ax_r_id == GID;
			reg r_err;
			if (AX_BEATS == 1) begin : g_one_beat
				assign ax_r_lines[g_id*LINE_BITS +: LINE_BITS] = m_rdata;
			end else begin : g_multi_beats
				localparam RBUF_W = LINE_BITS - DATA_W;
				localparam RBUF_S = RBUF_W / 16;
				reg [RBUF_W-1:0] r_buf;
				wire [RBUF_S-1:0] me_r_b;
				assign ax_r_lines[g_id*LINE_BITS +: LINE_BITS] = {m_rdata, r_buf};
				for (g_rs = 0; g_rs < RBUF_S; g_rs = g_rs + 1) begin : g_rbuf_s
					LUT1 #(.INIT(2'h2)) u_mer (
						.I0(me_r), .O(me_r_b[g_rs])
					);
					always @(posedge clk) begin
						if (me_r_b[g_rs])
							r_buf[g_rs*16 +: 16] <= ax_r_lines[g_id*LINE_BITS + DATA_W + g_rs*16 +: 16];
					end
				end
			end
			always @(posedge clk or posedge mc_rst_sync2) begin
				if (mc_rst_sync2)
					r_err <= 1'b0;
				else if (me_r)
					r_err <= m_rlast ? 1'b0 : r_err | m_rresp[1];
			end
			assign ax_r_errs[g_id] = r_err;
			wire unused_ax_id = &{1'b0, wq_wco, wq_rco, rq_wco, rq_rco};
		end
	endgenerate

	wire [7:0] ax_w_beat_n;
	wire unused_ax_wb_co;
	am_add #(.W(8)) u_ax_w_beat (
		.a(ax_w_beat), .b(8'd1), .ci(1'b0), .s(ax_w_beat_n), .co(unused_ax_wb_co)
	);

	/* 18-slice buffered w_buf (256 bits) + w_be (32 bits) -> <= 3 LUTs, fanout <= 16 */

	wire [LINE_BITS-1:0] w_buf_shifted = ax_w_buf >> DATA_W;
	wire [LINE_BYTES-1:0] w_be_shifted = ax_w_be >> (DATA_W / 8);
	localparam N_W16 = LINE_BITS / 16;
	localparam N_B16 = LINE_BYTES / 16;
	wire [N_W16+N_B16-1:0] w_en_b, w_sel_b;
	genvar g_ws, g_wb;
	generate
		for (g_ws = 0; g_ws < N_W16; g_ws = g_ws + 1) begin : g_wbuf_s
			localparam GRP = (g_ws >= (N_W16 * 3 / 4)) ? 2 : ((g_ws >= (N_W16 * 3 / 8)) ? 1 : 0);
			LUT4 #(.INIT(16'hF888)) u_we (
				.I0(wv_g[GRP]), .I1(wr_g[GRP]), .I2(wb_g[GRP]), .I3(mw_g[GRP]),
				.O(w_en_b[g_ws])
			);
			LUT2 #(.INIT(4'h8)) u_ws (
				.I0(wv_g[GRP]), .I1(wr_g[GRP]), .O(w_sel_b[g_ws])
			);
			wire [15:0] wbuf_nxt;
			for (g_wb = 0; g_wb < 16; g_wb = g_wb + 1) begin : g_wbuf_b
				LUT3 #(.INIT(8'hCA)) u_mx (
					.I0(w_buf_shifted[g_ws*16 + g_wb]),
					.I1(axi_req_wdata[g_ws*16 + g_wb]),
					.I2(w_sel_b[g_ws]),
					.O(wbuf_nxt[g_wb])
				);
			end
			always @(posedge clk) begin
				if (w_en_b[g_ws])
					ax_w_buf[g_ws*16 +: 16] <= wbuf_nxt;
			end
		end
		for (g_ws = 0; g_ws < N_B16; g_ws = g_ws + 1) begin : g_wbe_s
			LUT4 #(.INIT(16'hF888)) u_we (
				.I0(wv_g[2]), .I1(wr_g[2]), .I2(wb_g[2]), .I3(mw_g[2]),
				.O(w_en_b[N_W16 + g_ws])
			);
			LUT2 #(.INIT(4'h8)) u_ws (
				.I0(wv_g[2]), .I1(wr_g[2]), .O(w_sel_b[N_W16 + g_ws])
			);
			wire [15:0] wbe_nxt;
			for (g_wb = 0; g_wb < 16; g_wb = g_wb + 1) begin : g_wbe_b
				LUT3 #(.INIT(8'hCA)) u_mx (
					.I0(w_be_shifted[g_ws*16 + g_wb]),
					.I1(axi_req_be[g_ws*16 + g_wb]),
					.I2(w_sel_b[N_W16 + g_ws]),
					.O(wbe_nxt[g_wb])
				);
			end
			always @(posedge clk) begin
				if (w_en_b[N_W16 + g_ws])
					ax_w_be[g_ws*16 +: 16] <= wbe_nxt;
			end
		end
	endgenerate

	wire [7:0] ax_w_beat_mux;
	generate
		for (g_wb = 0; g_wb < 8; g_wb = g_wb + 1) begin : g_wbeat_mx
			LUT2 #(.INIT(4'h2)) u_bm (
				.I0(ax_w_beat_n[g_wb]), .I1(w_sel_b[0]), .O(ax_w_beat_mux[g_wb])
			);
		end
	endgenerate

	always @(posedge clk or posedge mc_rst_sync1) begin
		if (mc_rst_sync1) begin
			ax_w_busy <= 1'b0;
			ax_w_beat <= 8'd0;
		end else begin
			if (w_en_b[0])
				ax_w_beat <= ax_w_beat_mux;
			if (ax_wr_take) begin
				ax_w_busy <= 1'b1;
			end else if (ax_w_busy && m_wready && m_wlast) begin
				ax_w_busy <= 1'b0;
			end
		end
	end

	/* 16-slice buffered rsp_rdata (256 bits) -> fanout <= 16 */
	wire [1:0] r_done_g;
	LUT2 #(.INIT(4'h8)) u_rdg0 (.I0(m_rvalid), .I1(m_rlast), .O(r_done_g[0]));
	LUT2 #(.INIT(4'h8)) u_rdg1 (.I0(m_rvalid), .I1(m_rlast), .O(r_done_g[1]));
	wire [N_W16-1:0] r_done_b;
	wire [LINE_BITS-1:0] r_line_sel = ax_r_lines[ax_r_id*LINE_BITS +: LINE_BITS];
	generate
		for (g_ws = 0; g_ws < N_W16; g_ws = g_ws + 1) begin : g_rsp_d_s
			LUT1 #(.INIT(2'h2)) u_rd (
				.I0(r_done_g[g_ws >= (N_W16 / 2) ? 1 : 0]), .O(r_done_b[g_ws])
			);
			always @(posedge clk) begin
				if (r_done_b[g_ws])
					ax_rsp_rdata_r[g_ws*16 +: 16] <= r_line_sel[g_ws*16 +: 16];
			end
		end
	endgenerate

	always @(posedge clk or posedge mc_rst_sync) begin
		if (mc_rst_sync) begin
			ax_rsp_valid_r <= 1'b0;
			ax_rsp_write_r <= 1'b0;
			ax_rsp_user_r <= {AX_UW{1'b0}};
			ax_rsp_error_r <= 1'b0;
		end else begin
			ax_rsp_valid_r <= ax_r_done || ax_b_fire;
			ax_rsp_write_r <= !ax_r_done;
			ax_rsp_user_r <= ax_r_done_u ? ax_rq_user[ax_r_id*AX_UW +: AX_UW] : ax_wq_user[ax_b_id*AX_UW +: AX_UW];
			ax_rsp_error_r <= ax_r_done ? (ax_r_errs[ax_r_id] | m_rresp[1]) : m_bresp[1];
		end
	end
	reg [LA_W-1:0] ax_rsp_line_r;
	always @(posedge clk)
		ax_rsp_line_r <= ax_r_done_u ? ax_rq_line[ax_r_id*LA_W +: LA_W] : ax_wq_line[ax_b_id*LA_W +: LA_W];
	assign ax_rsp_line = ax_rsp_line_r;
	wire unused_ax_ok = &{1'b0, unused_ax_wb_co, m_bresp[0], m_rresp[0]};
`elsif SYNTH_KINTEX_ULTRASCALE
	localparam AX_NID = HAS_LOCAL != 0 ? 2 : 1;
	localparam AX_BEATS = LINE_BITS / DATA_W;
	/* verilator lint_off WIDTHTRUNC */
	localparam [7:0] AX_AXLEN = AX_BEATS - 1;
	/* verilator lint_on WIDTHTRUNC */
	localparam [2:0] AX_AXSIZE = DATA_W == 8 ? 3'd0 : DATA_W == 16 ? 3'd1 :
		DATA_W == 32 ? 3'd2 : DATA_W == 64 ? 3'd3 : DATA_W == 128 ? 3'd4 :
		DATA_W == 256 ? 3'd5 : DATA_W == 512 ? 3'd6 : 3'd7;
	localparam AX_O = OUTSTANDING_LOG2;
	localparam AX_D = 1 << AX_O;
	localparam [AX_O:0] AX_DEPTH = AX_D;
	localparam AX_SKW = 1 + LA_W;

	assign m_awlen = AX_AXLEN;
	assign m_arlen = AX_AXLEN;
	assign m_awsize = AX_AXSIZE;
	assign m_arsize = AX_AXSIZE;
	assign m_awburst = 2'b01;
	assign m_arburst = 2'b01;
	assign m_awcache = 4'b0011;
	assign m_arcache = 4'b0011;
	assign m_awprot = 3'b000;
	assign m_arprot = 3'b000;

	assign ax_q_id = AX_NID > 1 ? axi_req_id : 1'b0;
	wire ax_b_id = AX_NID > 1 ? m_bid : 1'b0;
	wire ax_r_id = AX_NID > 1 ? m_rid : 1'b0;

	wire [AX_NID-1:0] ax_wq_rdy, ax_wq_has, ax_wq_any, ax_rq_rdy, ax_rq_has, ax_rq_any;
	wire [AX_NID*AX_UW-1:0] ax_wq_user, ax_rq_user;
	wire [AX_NID*LA_W-1:0] ax_wq_line, ax_rq_line;

	reg ax_w_busy;
	reg [7:0] ax_w_beat;
	reg [LINE_BITS-1:0] ax_w_buf;
	reg [LINE_BYTES-1:0] ax_w_be;

	wire ax_aw_in_ready, ax_aw_out_valid;
	wire [AX_SKW-1:0] ax_aw_in_data = {ax_q_id, axi_req_line};
	wire [AX_SKW-1:0] ax_aw_out_data;
	wire ax_ar_in_ready, ax_ar_out_valid;
	wire [AX_SKW-1:0] ax_ar_in_data = {ax_q_id, axi_req_line};
	wire [AX_SKW-1:0] ax_ar_out_data;

	wire [1:0] ax_wq_has_w = {1'b0, ax_wq_has};
	wire [1:0] ax_rq_has_w = {1'b0, ax_rq_has};
	wire [1:0] ax_wq_rdy_w = {1'b0, ax_wq_rdy};
	wire [1:0] ax_rq_rdy_w = {1'b0, ax_rq_rdy};
	assign ax_rd_ok_0 = (AX_NID == 1) ?
		(ax_ar_in_ready && ax_rq_rdy_w[0] && rst_n) :
		(ax_ar_in_ready && ax_rq_rdy_w[0] && !ax_rq_has_w[1] && rst_n);
	assign ax_rd_ok_1 = (AX_NID == 2) ?
		(ax_ar_in_ready && ax_rq_rdy_w[1] && !ax_rq_has_w[0] && rst_n) :
		1'b0;
	assign ax_wr_ok_0 = (AX_NID == 1) ?
		(ax_aw_in_ready && !ax_w_busy && ax_wq_rdy_w[0] && rst_n) :
		(ax_aw_in_ready && !ax_w_busy && ax_wq_rdy_w[0] && !ax_wq_has_w[1] && rst_n);
	assign ax_wr_ok_1 = (AX_NID == 2) ?
		(ax_aw_in_ready && !ax_w_busy && ax_wq_rdy_w[1] && !ax_wq_has_w[0] && rst_n) :
		1'b0;

	reg aw_sk_in_rdy, aw_sk_out_val, aw_sk_val;
	reg [AX_SKW-1:0] aw_sk_out_d, aw_sk_d;
	reg ar_sk_in_rdy, ar_sk_out_val, ar_sk_val;
	reg [AX_SKW-1:0] ar_sk_out_d, ar_sk_d;
	initial begin : init_ku_ax_skid
		aw_sk_d = {AX_SKW{1'b0}};
		ar_sk_d = {AX_SKW{1'b0}};
	end

	wire [2:0] wv_g, wr_g, wb_g, mw_g;
	wire rv_g, rr_g;
	genvar g_wg;
	generate
		for (g_wg = 0; g_wg < 3; g_wg = g_wg + 1) begin : g_w_ctrl_grp
			assign wv_g[g_wg] = axi_req_valid && axi_req_write;
			assign wr_g[g_wg] = (AX_NID == 1) ? ax_wr_ok_0 : (ax_q_id ? ax_wr_ok_1 : ax_wr_ok_0);
			assign wb_g[g_wg] = ax_w_busy;
			assign mw_g[g_wg] = m_wready;
		end
		assign rv_g = axi_req_valid && !axi_req_write;
		assign rr_g = (AX_NID == 1) ? ax_rd_ok_0 : (ax_q_id ? ax_rd_ok_1 : ax_rd_ok_0);
	endgenerate

	wire ax_wr_take = wv_g[0] && wr_g[0];
	wire ax_rd_take = rv_g && rr_g;
	assign axi_req_ready = axi_req_write ? wr_g[0] : rr_g;

	/* 2-slice buffered AW skid (14 bits per slice -> fanout <= 14) */
	assign ax_aw_in_ready = aw_sk_in_rdy;
	assign ax_aw_out_valid = aw_sk_out_val;
	assign ax_aw_out_data = aw_sk_out_d;
	always @(posedge clk or posedge mc_rst_sync1) begin
		if (mc_rst_sync1) begin
			aw_sk_in_rdy <= 1'b1;
			aw_sk_out_val <= 1'b0;
			aw_sk_val <= 1'b0;
		end else begin
			if (aw_sk_val) begin
				if (m_awready) begin
					aw_sk_out_val <= 1'b1;
					aw_sk_val <= 1'b0;
					aw_sk_in_rdy <= 1'b1;
				end
			end else begin
				if (m_awready || !aw_sk_out_val)
					aw_sk_out_val <= ax_wr_take;
				else if (ax_wr_take && aw_sk_in_rdy) begin
					aw_sk_val <= 1'b1;
					aw_sk_in_rdy <= 1'b0;
				end
			end
		end
	end
	localparam AX_SKS = (AX_SKW + 13) / 14;
	wire [AX_SKS-1:0] aw_lo_b, aw_ls_b, aw_ss_b;
	genvar g_aws, g_awb;
	generate
		for (g_aws = 0; g_aws < AX_SKS; g_aws = g_aws + 1) begin : g_aw_skid_s
			localparam B0 = g_aws * 14;
			localparam BW = (B0 + 14 <= AX_SKW) ? 14 : (AX_SKW - B0);
			assign aw_lo_b[g_aws] = |(((16'hCCD0) >> ({aw_sk_val, ax_wr_take, m_awready, aw_sk_out_val})) & 1'b1);
			assign aw_ls_b[g_aws] = |(((4'h8) >> ({aw_sk_in_rdy, ax_wr_take})) & 1'b1);
			assign aw_ss_b[g_aws] = aw_sk_val;
			wire [BW-1:0] aw_nxt;
			for (g_awb = 0; g_awb < BW; g_awb = g_awb + 1) begin : g_aw_bit
				assign aw_nxt[g_awb] = |(((8'hCA) >> ({aw_ss_b[g_aws], aw_sk_d[B0 + g_awb], ax_aw_in_data[B0 + g_awb]})) & 1'b1);
			end
			always @(posedge clk) begin
				if (aw_lo_b[g_aws])
					aw_sk_out_d[B0 +: BW] <= aw_nxt;
				if (aw_ls_b[g_aws])
					aw_sk_d[B0 +: BW] <= ax_aw_in_data[B0 +: BW];
			end
		end
	endgenerate

	/* 2-slice buffered AR skid (14 bits per slice -> fanout <= 14) */
	assign ax_ar_in_ready = ar_sk_in_rdy;
	assign ax_ar_out_valid = ar_sk_out_val;
	assign ax_ar_out_data = ar_sk_out_d;
	always @(posedge clk or posedge mc_rst_sync1) begin
		if (mc_rst_sync1) begin
			ar_sk_in_rdy <= 1'b1;
			ar_sk_out_val <= 1'b0;
			ar_sk_val <= 1'b0;
		end else begin
			if (ar_sk_val) begin
				if (m_arready) begin
					ar_sk_out_val <= 1'b1;
					ar_sk_val <= 1'b0;
					ar_sk_in_rdy <= 1'b1;
				end
			end else begin
				if (m_arready || !ar_sk_out_val)
					ar_sk_out_val <= ax_rd_take;
				else if (ax_rd_take && ar_sk_in_rdy) begin
					ar_sk_val <= 1'b1;
					ar_sk_in_rdy <= 1'b0;
				end
			end
		end
	end
	wire [AX_SKS-1:0] ar_lo_b, ar_ls_b, ar_ss_b;
	genvar g_ars, g_arb;
	generate
		for (g_ars = 0; g_ars < AX_SKS; g_ars = g_ars + 1) begin : g_ar_skid_s
			localparam B0 = g_ars * 14;
			localparam BW = (B0 + 14 <= AX_SKW) ? 14 : (AX_SKW - B0);
			assign ar_lo_b[g_ars] = |(((16'hCCD0) >> ({ar_sk_val, ax_rd_take, m_arready, ar_sk_out_val})) & 1'b1);
			assign ar_ls_b[g_ars] = |(((4'h8) >> ({ar_sk_in_rdy, ax_rd_take})) & 1'b1);
			assign ar_ss_b[g_ars] = ar_sk_val;
			wire [BW-1:0] ar_nxt;
			for (g_arb = 0; g_arb < BW; g_arb = g_arb + 1) begin : g_ar_bit
				assign ar_nxt[g_arb] = |(((8'hCA) >> ({ar_ss_b[g_ars], ar_sk_d[B0 + g_arb], ax_ar_in_data[B0 + g_arb]})) & 1'b1);
			end
			always @(posedge clk) begin
				if (ar_lo_b[g_ars])
					ar_sk_out_d[B0 +: BW] <= ar_nxt;
				if (ar_ls_b[g_ars])
					ar_sk_d[B0 +: BW] <= ax_ar_in_data[B0 +: BW];
			end
		end
	endgenerate

	reg ax_rsp_valid_r, ax_rsp_write_r, ax_rsp_error_r;
	reg [AX_UW-1:0] ax_rsp_user_r;
	reg [LINE_BITS-1:0] ax_rsp_rdata_r;
	assign ax_rsp_valid = ax_rsp_valid_r;
	assign ax_rsp_write = ax_rsp_write_r;
	assign ax_rsp_user = ax_rsp_user_r;
	assign ax_rsp_rdata = ax_rsp_rdata_r;
	assign ax_rsp_error = ax_rsp_error_r;

	assign m_idle = !ax_aw_out_valid && !ax_w_busy && !ax_ar_out_valid &&
		!(|ax_wq_any) && !(|ax_rq_any) && !ax_rsp_valid_r;

	assign m_awid = ax_aw_out_data[LA_W];
	assign m_awaddr = {ax_aw_out_data[LA_W-1:0], {LINE_SHIFT{1'b0}}};
	assign m_awvalid = ax_aw_out_valid;
	assign m_wdata = ax_w_buf[DATA_W-1:0];
	assign m_wstrb = ax_w_be[DATA_W/8-1:0];
	assign m_wlast = ax_w_beat == AX_AXLEN;
	assign m_wvalid = ax_w_busy;

	assign m_arid = ax_ar_out_data[LA_W];
	assign m_araddr = {ax_ar_out_data[LA_W-1:0], {LINE_SHIFT{1'b0}}};
	assign m_arvalid = ax_ar_out_valid;
	assign m_rready = 1'b1;

	wire m_rv_g0;
	assign m_rv_g0 = m_rvalid;
	wire ax_r_done, ax_r_done_u;
	assign ax_r_done = |(((4'h8) >> ({m_rlast, m_rvalid})) & 1'b1);
	assign ax_r_done_u = |(((4'h8) >> ({m_rlast, m_rvalid})) & 1'b1);
	assign m_bready_raw = !ax_r_done;
	wire ax_b_fire = m_bvalid && m_bready_raw;

	wire [AX_NID*LINE_BITS-1:0] ax_r_lines;
	wire [AX_NID-1:0] ax_r_errs;

	genvar g_id, g_fe, g_rs;
	generate
		for (g_id = 0; g_id < AX_NID; g_id = g_id + 1) begin : g_ax_ids
			localparam GID = g_id[0];
			localparam integer Q_NO_L2 = (HAS_L2 == 0) ? 1 : 0;
			localparam integer Q_NARROW_K = (HAS_L2 == 0 && HAS_PROT == 0 && HAS_PMEM == 0 && HAS_MMU_WALK == 0 && NCLIENT <= 16) ? 1 : 0;
			localparam integer Q_KW = Q_NARROW_K ? 4 : 8;
			localparam integer Q_DW = Q_NO_L2 ? (LA_W + UW - 8) : (LA_W + AX_UW);

			/* WQ FIFO: non-CAM payload in distributed RAM, CAM keys in FFs without duplication. */
			(* ram_style = "distributed" *) reg [Q_DW-1:0] wq_data_mem [0:AX_D-1];
			reg [Q_KW-1:0] wq_keys [0:AX_D-1];
			reg [AX_D-1:0] wq_full;
			reg [AX_O:0] wq_wp, wq_rp;
			wire [AX_O:0] wq_wp_nxt, wq_rp_nxt;
			wire wq_wco, wq_rco;
			am_add #(.W(AX_O + 1)) u_wq_w (.a(wq_wp), .b({(AX_O+1){1'b0}}), .ci(1'b1), .s(wq_wp_nxt), .co(wq_wco));
			am_add #(.W(AX_O + 1)) u_wq_r (.a(wq_rp), .b({(AX_O+1){1'b0}}), .ci(1'b1), .s(wq_rp_nxt), .co(wq_rco));
			assign ax_wq_rdy[g_id] = !((wq_wp[AX_O] != wq_rp[AX_O]) && (wq_wp[AX_O-1:0] == wq_rp[AX_O-1:0]));
			wire wq_oval = wq_wp != wq_rp;
			assign ax_wq_any[g_id] = wq_oval;
			wire wq_push = (ax_wr_take && ax_q_id == GID) && ax_wq_rdy[g_id];
			wire wq_pop = wq_oval && (ax_b_fire && ax_b_id == GID);
			wire [AX_O-1:0] wq_rp_idx = wq_rp[AX_O-1:0];
			wire [Q_DW-1:0] wq_din;
			wire [Q_DW-1:0] wq_dout = wq_data_mem[wq_rp_idx];
			wire [Q_KW-1:0] wq_rkey = wq_keys[wq_rp_idx];
			wire [7:0] wq_rkey8;
			if (Q_NARROW_K != 0) begin : g_wq_rk4
				assign wq_rkey8 = {4'd0, wq_rkey};
			end else begin : g_wq_rk8
				assign wq_rkey8 = wq_rkey;
			end
			if (Q_NO_L2 != 0) begin : g_wq_nol2
				assign wq_din = {axi_req_line, axi_req_user[UW-1:16], axi_req_user[7:0]};
				assign ax_wq_line[g_id*LA_W +: LA_W] = wq_dout[Q_DW-1 -: LA_W];
				assign ax_wq_user[g_id*AX_UW +: AX_UW] = {1'b0, wq_dout[8 +: (UW-16)], wq_rkey8, wq_dout[7:0]};
			end else begin : g_wq_l2
				assign wq_din = {axi_req_line, axi_req_user};
				assign ax_wq_line[g_id*LA_W +: LA_W] = wq_dout[Q_DW-1 -: LA_W];
				assign ax_wq_user[g_id*AX_UW +: AX_UW] = wq_dout[AX_UW-1:0];
				wire unused_wq_rk8 = &{1'b0, wq_rkey8};
			end
			always @(posedge clk) begin
				if (wq_push)
					wq_data_mem[wq_wp[AX_O-1:0]] <= wq_din;
			end
			wire [AX_D-1:0] wq_entry_match;
			for (g_fe = 0; g_fe < AX_D; g_fe = g_fe + 1) begin : g_wq_m
				assign wq_entry_match[g_fe] = wq_full[g_fe] && (wq_keys[g_fe] == axi_req_key[Q_KW-1:0]);
			end
			assign ax_wq_has[g_id] = |wq_entry_match;
			always @(posedge clk or posedge mc_rst_sync2) begin
				if (mc_rst_sync2) begin
					wq_wp <= {(AX_O + 1){1'b0}};
					wq_rp <= {(AX_O + 1){1'b0}};
				end else begin
					if (wq_push)
						wq_wp <= wq_wp_nxt;
					if (wq_pop)
						wq_rp <= wq_rp_nxt;
				end
			end
			for (g_fe = 0; g_fe < AX_D; g_fe = g_fe + 1) begin : g_wq_ent
				wire wq_hit_w = wq_push && (wq_wp[AX_O-1:0] == g_fe[AX_O-1:0]);
				wire wq_hit_r = wq_pop && (wq_rp[AX_O-1:0] == g_fe[AX_O-1:0]);
				wire wq_we_k;
				if (AX_NID == 1 && AX_O == 2) begin : g_wq_we_fast
					localparam [15:0] WQ_HIT_INIT = (16'h0008 << (g_fe * 4));
					assign wq_we_k = |(((WQ_HIT_INIT) >> ({wq_wp[1], wq_wp[0], wr_g[0], wv_g[0]})) & 1'b1);
					wire unused_wq_hw = wq_hit_w;
				end else if (AX_NID == 2 && AX_O == 2) begin : g_wq_we_fast2
					localparam [31:0] WQ_HIT_INIT = (32'h00000001 << {g_fe[1:0], GID, 2'b11});
					assign wq_we_k = |(((WQ_HIT_INIT) >> ({wq_wp[1], wq_wp[0], ax_q_id, wr_g[0], wv_g[0]})) & 1'b1);
					wire unused_wq_hw = wq_hit_w;
				end else begin : g_wq_we_gen
					assign wq_we_k = wq_hit_w;
				end
				always @(posedge clk or posedge mc_rst_sync2) begin
					if (mc_rst_sync2) begin
						wq_full[g_fe] <= 1'b0;
					end else begin
						if (wq_hit_r)
							wq_full[g_fe] <= 1'b0;
						if (wq_we_k)
							wq_full[g_fe] <= 1'b1;
					end
				end
				always @(posedge clk) begin
					if (wq_we_k)
						wq_keys[g_fe] <= axi_req_key[Q_KW-1:0];
				end
			end

			/* RQ FIFO: non-CAM payload in distributed RAM, CAM keys in FFs without duplication. */
			(* ram_style = "distributed" *) reg [Q_DW-1:0] rq_data_mem [0:AX_D-1];
			reg [Q_KW-1:0] rq_keys [0:AX_D-1];
			reg [AX_D-1:0] rq_full;
			reg [AX_O:0] rq_wp, rq_rp;
			wire [AX_O:0] rq_wp_nxt, rq_rp_nxt;
			wire rq_wco, rq_rco;
			am_add #(.W(AX_O + 1)) u_rq_w (.a(rq_wp), .b({(AX_O+1){1'b0}}), .ci(1'b1), .s(rq_wp_nxt), .co(rq_wco));
			am_add #(.W(AX_O + 1)) u_rq_r (.a(rq_rp), .b({(AX_O+1){1'b0}}), .ci(1'b1), .s(rq_rp_nxt), .co(rq_rco));
			assign ax_rq_rdy[g_id] = !((rq_wp[AX_O] != rq_rp[AX_O]) && (rq_wp[AX_O-1:0] == rq_rp[AX_O-1:0]));
			wire rq_oval = rq_wp != rq_rp;
			assign ax_rq_any[g_id] = rq_oval;
			wire rq_push = (ax_rd_take && ax_q_id == GID) && ax_rq_rdy[g_id];
			wire rq_pop = rq_oval && (ax_r_done && ax_r_id == GID);
			wire [AX_O-1:0] rq_rp_idx = rq_rp[AX_O-1:0];
			wire [Q_DW-1:0] rq_din;
			wire [Q_DW-1:0] rq_dout = rq_data_mem[rq_rp_idx];
			wire [Q_KW-1:0] rq_rkey = rq_keys[rq_rp_idx];
			wire [7:0] rq_rkey8;
			if (Q_NARROW_K != 0) begin : g_rq_rk4
				assign rq_rkey8 = {4'd0, rq_rkey};
			end else begin : g_rq_rk8
				assign rq_rkey8 = rq_rkey;
			end
			if (Q_NO_L2 != 0) begin : g_rq_nol2
				assign rq_din = {axi_req_line, axi_req_user[UW-1:16], axi_req_user[7:0]};
				assign ax_rq_line[g_id*LA_W +: LA_W] = rq_dout[Q_DW-1 -: LA_W];
				assign ax_rq_user[g_id*AX_UW +: AX_UW] = {1'b0, rq_dout[8 +: (UW-16)], rq_rkey8, rq_dout[7:0]};
			end else begin : g_rq_l2
				assign rq_din = {axi_req_line, axi_req_user};
				assign ax_rq_line[g_id*LA_W +: LA_W] = rq_dout[Q_DW-1 -: LA_W];
				assign ax_rq_user[g_id*AX_UW +: AX_UW] = rq_dout[AX_UW-1:0];
				wire unused_rq_rk8 = &{1'b0, rq_rkey8};
			end
			always @(posedge clk) begin
				if (rq_push)
					rq_data_mem[rq_wp[AX_O-1:0]] <= rq_din;
			end
			wire [AX_D-1:0] rq_entry_match;
			for (g_fe = 0; g_fe < AX_D; g_fe = g_fe + 1) begin : g_rq_m
				assign rq_entry_match[g_fe] = rq_full[g_fe] && (rq_keys[g_fe] == axi_req_key_r[Q_KW-1:0]);
			end
			assign ax_rq_has[g_id] = |rq_entry_match;
			always @(posedge clk or posedge mc_rst_sync2) begin
				if (mc_rst_sync2) begin
					rq_wp <= {(AX_O + 1){1'b0}};
					rq_rp <= {(AX_O + 1){1'b0}};
				end else begin
					if (rq_push)
						rq_wp <= rq_wp_nxt;
					if (rq_pop)
						rq_rp <= rq_rp_nxt;
				end
			end
			for (g_fe = 0; g_fe < AX_D; g_fe = g_fe + 1) begin : g_rq_ent
				wire rq_hit_w = rq_push && (rq_wp[AX_O-1:0] == g_fe[AX_O-1:0]);
				wire rq_hit_r = rq_pop && (rq_rp[AX_O-1:0] == g_fe[AX_O-1:0]);
				wire rq_we_k;
				if (AX_NID == 1 && AX_O == 2) begin : g_rq_we_fast
					localparam [15:0] RQ_HIT_INIT = (16'h0008 << (g_fe * 4));
					assign rq_we_k = |(((RQ_HIT_INIT) >> ({rq_wp[1], rq_wp[0], rr_g, rv_g})) & 1'b1);
					wire unused_rq_hw = rq_hit_w;
				end else if (AX_NID == 2 && AX_O == 2) begin : g_rq_we_fast2
					localparam [31:0] RQ_HIT_INIT = (32'h00000001 << {g_fe[1:0], GID, 2'b11});
					assign rq_we_k = |(((RQ_HIT_INIT) >> ({rq_wp[1], rq_wp[0], ax_q_id, rr_g, rv_g})) & 1'b1);
					wire unused_rq_hw = rq_hit_w;
				end else begin : g_rq_we_gen
					assign rq_we_k = rq_hit_w;
				end
				always @(posedge clk or posedge mc_rst_sync2) begin
					if (mc_rst_sync2) begin
						rq_full[g_fe] <= 1'b0;
					end else begin
						if (rq_hit_r)
							rq_full[g_fe] <= 1'b0;
						if (rq_we_k)
							rq_full[g_fe] <= 1'b1;
					end
				end
				always @(posedge clk) begin
					if (rq_we_k)
						rq_keys[g_fe] <= axi_req_key[Q_KW-1:0];
				end
			end

			wire me_r = m_rv_g0 && ax_r_id == GID;
			reg r_err;
			if (AX_BEATS == 1) begin : g_one_beat
				assign ax_r_lines[g_id*LINE_BITS +: LINE_BITS] = m_rdata;
			end else begin : g_multi_beats
				localparam RBUF_W = LINE_BITS - DATA_W;
				localparam RBUF_S = RBUF_W / 16;
				reg [RBUF_W-1:0] r_buf;
				wire [RBUF_S-1:0] me_r_b;
				assign ax_r_lines[g_id*LINE_BITS +: LINE_BITS] = {m_rdata, r_buf};
				for (g_rs = 0; g_rs < RBUF_S; g_rs = g_rs + 1) begin : g_rbuf_s
					assign me_r_b[g_rs] = me_r;
					always @(posedge clk) begin
						if (me_r_b[g_rs])
							r_buf[g_rs*16 +: 16] <= ax_r_lines[g_id*LINE_BITS + DATA_W + g_rs*16 +: 16];
					end
				end
			end
			always @(posedge clk or posedge mc_rst_sync2) begin
				if (mc_rst_sync2)
					r_err <= 1'b0;
				else if (me_r)
					r_err <= m_rlast ? 1'b0 : r_err | m_rresp[1];
			end
			assign ax_r_errs[g_id] = r_err;
			wire unused_ax_id = &{1'b0, wq_wco, wq_rco, rq_wco, rq_rco};
		end
	endgenerate

	wire [7:0] ax_w_beat_n;
	wire unused_ax_wb_co;
	am_add #(.W(8)) u_ax_w_beat (
		.a(ax_w_beat), .b(8'd1), .ci(1'b0), .s(ax_w_beat_n), .co(unused_ax_wb_co)
	);

	/* 18-slice buffered w_buf (256 bits) + w_be (32 bits) -> <= 3 LUTs, fanout <= 16 */

	wire [LINE_BITS-1:0] w_buf_shifted = ax_w_buf >> DATA_W;
	wire [LINE_BYTES-1:0] w_be_shifted = ax_w_be >> (DATA_W / 8);
	localparam N_W16 = LINE_BITS / 16;
	localparam N_B16 = LINE_BYTES / 16;
	localparam integer N_WSEL_K = 8;
	/* Keep 8 replicated write-load enables so CE fanout stays <= 80 across 512b+64b. */
	(* keep = "true" *) wire [N_WSEL_K-1:0] w_sel_k;
	wire [N_W16+N_B16-1:0] w_en_b;
	genvar g_wk, g_ws, g_wb;
	generate
		for (g_wk = 0; g_wk < N_WSEL_K; g_wk = g_wk + 1) begin : g_wsel_rep
			localparam GRP_K = (g_wk >= 6) ? 2 : ((g_wk >= 3) ? 1 : 0);
			assign w_sel_k[g_wk] = wr_g[GRP_K] && wv_g[GRP_K];
		end
		for (g_ws = 0; g_ws < N_W16; g_ws = g_ws + 1) begin : g_wbuf_s
			localparam GRP = (g_ws >= (N_W16 * 3 / 4)) ? 2 : ((g_ws >= (N_W16 * 3 / 8)) ? 1 : 0);
			localparam integer WK = (g_ws * N_WSEL_K) / N_W16;
			if (AX_BEATS == 1) begin : g_wbuf_1b
				assign w_en_b[g_ws] = 1'b0;
				always @(posedge clk) begin
					if (w_sel_k[WK])
						ax_w_buf[g_ws*16 +: 16] <= axi_req_wdata[g_ws*16 +: 16];
				end
			end else begin : g_wbuf_mb
				assign w_en_b[g_ws] = |(((16'hF888) >> ({mw_g[GRP], wb_g[GRP], wr_g[GRP], wv_g[GRP]})) & 1'b1);
				wire [15:0] wbuf_nxt;
				for (g_wb = 0; g_wb < 16; g_wb = g_wb + 1) begin : g_wbuf_b
					assign wbuf_nxt[g_wb] = w_sel_k[WK] ? axi_req_wdata[g_ws*16 + g_wb] : w_buf_shifted[g_ws*16 + g_wb];
				end
				always @(posedge clk) begin
					if (w_en_b[g_ws])
						ax_w_buf[g_ws*16 +: 16] <= wbuf_nxt;
				end
			end
		end
		for (g_ws = 0; g_ws < N_B16; g_ws = g_ws + 1) begin : g_wbe_s
			localparam integer WK = (g_ws * N_WSEL_K) / N_B16;
			if (AX_BEATS == 1) begin : g_wbe_1b
				assign w_en_b[N_W16 + g_ws] = 1'b0;
				always @(posedge clk) begin
					if (w_sel_k[WK])
						ax_w_be[g_ws*16 +: 16] <= axi_req_be[g_ws*16 +: 16];
				end
			end else begin : g_wbe_mb
				assign w_en_b[N_W16 + g_ws] = |(((16'hF888) >> ({mw_g[2], wb_g[2], wr_g[2], wv_g[2]})) & 1'b1);
				wire [15:0] wbe_nxt;
				for (g_wb = 0; g_wb < 16; g_wb = g_wb + 1) begin : g_wbe_b
					assign wbe_nxt[g_wb] = w_sel_k[WK] ? axi_req_be[g_ws*16 + g_wb] : w_be_shifted[g_ws*16 + g_wb];
				end
				always @(posedge clk) begin
					if (w_en_b[N_W16 + g_ws])
						ax_w_be[g_ws*16 +: 16] <= wbe_nxt;
				end
			end
		end
	endgenerate

	wire [7:0] ax_w_beat_mux;
	generate
		for (g_wb = 0; g_wb < 8; g_wb = g_wb + 1) begin : g_wbeat_mx
			assign ax_w_beat_mux[g_wb] = |(((4'h2) >> ({w_sel_k[0], ax_w_beat_n[g_wb]})) & 1'b1);
		end
	endgenerate

	always @(posedge clk or posedge mc_rst_sync1) begin
		if (mc_rst_sync1) begin
			ax_w_busy <= 1'b0;
			ax_w_beat <= 8'd0;
		end else begin
			if (w_en_b[0])
				ax_w_beat <= ax_w_beat_mux;
			if (ax_wr_take) begin
				ax_w_busy <= 1'b1;
			end else if (ax_w_busy && m_wready && m_wlast) begin
				ax_w_busy <= 1'b0;
			end
		end
	end

	wire [LINE_BITS-1:0] r_line_sel = ax_r_lines[ax_r_id*LINE_BITS +: LINE_BITS];
	generate
		if (HAS_L2 == 0 && HAS_PROT == 0 && HAS_PMEM == 0 && HAS_MMU_WALK == 0) begin : g_rsp_d_clr
			(* max_fanout = 64 *) wire r_clr_ku = !(m_rvalid && m_rlast);
			always @(posedge clk) begin
				if (r_clr_ku)
					ax_rsp_rdata_r <= {LINE_BITS{1'b0}};
				else
					ax_rsp_rdata_r <= r_line_sel;
			end
		end else begin : g_rsp_d_en
			wire [1:0] r_done_g;
			assign r_done_g[0] = |(((4'h8) >> ({m_rlast, m_rvalid})) & 1'b1);
			assign r_done_g[1] = |(((4'h8) >> ({m_rlast, m_rvalid})) & 1'b1);
			wire [N_W16-1:0] r_done_b;
			for (g_ws = 0; g_ws < N_W16; g_ws = g_ws + 1) begin : g_rsp_d_s
				assign r_done_b[g_ws] = r_done_g[g_ws >= (N_W16 / 2) ? 1 : 0];
				always @(posedge clk) begin
					if (r_done_b[g_ws])
						ax_rsp_rdata_r[g_ws*16 +: 16] <= r_line_sel[g_ws*16 +: 16];
				end
			end
		end
	endgenerate

	always @(posedge clk or posedge mc_rst_sync) begin
		if (mc_rst_sync) begin
			ax_rsp_valid_r <= 1'b0;
			ax_rsp_write_r <= 1'b0;
			ax_rsp_user_r <= {AX_UW{1'b0}};
			ax_rsp_error_r <= 1'b0;
		end else begin
			ax_rsp_valid_r <= ax_r_done || ax_b_fire;
			ax_rsp_write_r <= !ax_r_done;
			ax_rsp_user_r <= ax_r_done_u ? ax_rq_user[ax_r_id*AX_UW +: AX_UW] : ax_wq_user[ax_b_id*AX_UW +: AX_UW];
			ax_rsp_error_r <= ax_r_done ? (ax_r_errs[ax_r_id] | m_rresp[1]) : m_bresp[1];
		end
	end
	reg [LA_W-1:0] ax_rsp_line_r;
	always @(posedge clk)
		ax_rsp_line_r <= ax_r_done_u ? ax_rq_line[ax_r_id*LA_W +: LA_W] : ax_wq_line[ax_b_id*LA_W +: LA_W];
	assign ax_rsp_line = ax_rsp_line_r;
	wire unused_ax_ok = &{1'b0, unused_ax_wb_co, m_bresp[0], m_rresp[0]};
`else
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
`endif

	assign l2_idle_out = l2_idle;
	assign mc_bus_stall = (m_awvalid && !m_awready) || (m_wvalid && !m_wready) || (m_arvalid && !m_arready);
	assign fsm = {!(m_idle_fsm && l2_idle), !axi_idle, !chk_idle, !unit_idle};
	wire unused_ok = &{1'b0, bad_head, s_req_valid, mmu_walk_req_addr[2:0],
		HIGH_MASK, SPLIT_MASK, ALT_CLIENT, QUIESCE_EXEMPT, (SU_BASE != 0), (HAS_BLT != 0), dc_urgent};
endmodule

`default_nettype wire
