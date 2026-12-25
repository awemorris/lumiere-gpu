/*
 * Moonphaser SoC — Lightweight PCIe Gen3 x4 Root Port
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * mp_pcie_rp_ecam: Outbound PCIe ECAM Bridge (AXI4-Lite 32-bit, 28-bit offset)
 *                  + Local Root Port (Bus 0, Dev 0, Fn 0) Type 1 Config Space.
 *
 * ECAM Address Decoding (256 MiB window):
 *   addr[27:20] = Bus  (8-bit)
 *   addr[19:15] = Dev  (5-bit)
 *   addr[14:12] = Fn   (3-bit)
 *   addr[11:2]  = Register DW offset (4 KiB extended config space)
 *
 * Routing Rules:
 *   1. bus == pri_bus, dev == 0, fn == 0:
 *      Served locally as a standard PCIe Type 1 Root Port Configuration Header
 *      (Class Code 0x060400, Header Type 0x01, Primary/Secondary/Subordinate Bus,
 *       Memory Base/Limit, Prefetchable Base/Limit 64-bit, PCIe Cap at 0x40).
 *   2. bus == pri_bus, (dev != 0 || fn != 0):
 *      Returns 0xFFFFFFFF on reads (OKAY), drops writes (OKAY).
 *   3. Downstream (bus != pri_bus):
 *      - If !user_lnk_up || !ecam_en || sec_bus == 0 || bus < sec_bus || bus > sub_bus:
 *        Returns 0xFFFFFFFF on reads (OKAY), drops writes (OKAY), pulses UR error.
 *      - If bus == sec_bus: emits CfgRd0 (4'b1000) / CfgWr0 (4'b1010) on RQ (Tag 0x00).
 *      - If sec_bus < bus <= sub_bus: emits CfgRd1 (4'b1001) / CfgWr1 (4'b1011) on RQ.
 *      - Waits for RC completion (Tag 0x00) with programmable timeout.
 *      - On UR / CA / CRS / RC error / timeout: returns 0xFFFFFFFF (OKAY) per PCIe spec
 *        so OS PCIe bus enumeration never hangs or faults.
 */

`timescale 1ns / 1ps
`default_nettype none

module mp_pcie_rp_ecam #(
	parameter [15:0] RP_VENDOR_ID = 16'h10EE,
	parameter [15:0] RP_DEVICE_ID = 16'h9134
) (
	input  wire         clk,
	input  wire         rst_n,

	/* AXI4-Lite 32-bit slave (28-bit ECAM offset) */
	input  wire [27:0]  s_ecam_awaddr,
	input  wire [2:0]   s_ecam_awprot,
	input  wire         s_ecam_awvalid,
	output wire         s_ecam_awready,
	input  wire [31:0]  s_ecam_wdata,
	input  wire [3:0]   s_ecam_wstrb,
	input  wire         s_ecam_wvalid,
	output wire         s_ecam_wready,
	output reg  [1:0]   s_ecam_bresp,
	output reg          s_ecam_bvalid,
	input  wire         s_ecam_bready,
	input  wire [27:0]  s_ecam_araddr,
	input  wire [2:0]   s_ecam_arprot,
	input  wire         s_ecam_arvalid,
	output wire         s_ecam_arready,
	output reg  [31:0]  s_ecam_rdata,
	output reg  [1:0]   s_ecam_rresp,
	output reg          s_ecam_rvalid,
	input  wire         s_ecam_rready,

	/* Control & link status */
	input  wire         user_lnk_up_i,
	input  wire [1:0]   cfg_current_speed_i,
	input  wire [2:0]   cfg_negotiated_width_i,
	input  wire         ecam_en_i,
	input  wire [23:0]  cpl_timeout_cycles_i,

	/* Exported Type 1 header fields */
	output reg  [7:0]   cfg_pri_bus_o,
	output reg  [7:0]   cfg_sec_bus_o,
	output reg  [7:0]   cfg_sub_bus_o,
	output wire         cfg_bme_o,
	output wire         cfg_mse_o,

	/* Error event pulses */
	output reg          err_ecam_to_o,
	output reg          err_ecam_ur_o,
	output reg          err_ecam_ca_o,

	/* RQ output (to arbiter port 0) */
	output reg  [127:0] rq_tdata,
	output reg  [3:0]   rq_tkeep,
	output reg  [61:0]  rq_tuser,
	output reg          rq_tlast,
	output reg          rq_tvalid,
	input  wire         rq_tready,

	/* RC input (from demux port 0, Tag == 8'h00) */
	input  wire [127:0] rc_tdata,
	input  wire [3:0]   rc_tkeep,
	input  wire [74:0]  rc_tuser,
	input  wire         rc_tlast,
	input  wire         rc_tvalid,
	output wire         rc_tready
);

	localparam [2:0] ST_IDLE     = 3'd0;
	localparam [2:0] ST_RQ_HDR   = 3'd1;
	localparam [2:0] ST_RQ_DATA  = 3'd2;
	localparam [2:0] ST_WAIT_RC  = 3'd3;
	localparam [2:0] ST_DRAIN_RC = 3'd4;
	localparam [2:0] ST_RESP     = 3'd5;

	/* Local Root Port Type 1 Config Registers */
	reg [15:0] cfg_cmd_r;        /* 0x04 [15:0]  */
	reg [7:0]  cfg_cls_r;        /* 0x0C [7:0]   */
	reg [11:0] cfg_mem_base_r;   /* 0x20 [15:4]  */
	reg [11:0] cfg_mem_limit_r;  /* 0x20 [31:20] */
	reg [11:0] cfg_pmem_base_r;  /* 0x24 [15:4]  */
	reg [11:0] cfg_pmem_limit_r; /* 0x24 [31:20] */
	reg [31:0] cfg_pmem_bu_r;    /* 0x28         */
	reg [31:0] cfg_pmem_lu_r;    /* 0x2C         */
	reg [7:0]  cfg_int_line_r;   /* 0x3C [7:0]   */
	reg [15:0] cfg_br_ctrl_r;    /* 0x3C [31:16] */
	reg [15:0] cfg_dev_ctrl_r;   /* 0x48 [15:0]  */
	reg [15:0] cfg_lnk_ctrl_r;   /* 0x50 [15:0]  */
	reg [15:0] cfg_root_ctrl_r;  /* 0x58 [15:0]  */

	assign cfg_mse_o = cfg_cmd_r[1];
	assign cfg_bme_o = cfg_cmd_r[2];

	/* Decode negotiated link width (PG213 encoding -> PCIe Link Status width field) */
	reg [5:0] lnk_width_dec;
	always @(*) begin
		case (cfg_negotiated_width_i)
			3'd0:    lnk_width_dec = 6'd1;
			3'd1:    lnk_width_dec = 6'd2;
			3'd2:    lnk_width_dec = 6'd4;
			3'd3:    lnk_width_dec = 6'd8;
			3'd4:    lnk_width_dec = 6'd16;
			default: lnk_width_dec = 6'd0;
		endcase
	end

	wire [15:0] cfg_lnk_status_w = {
		2'b00,
		user_lnk_up_i,         /* [13] Data Link Layer Link Active */
		1'b1,                  /* [12] Slot Clock Configuration */
		2'b00,
		lnk_width_dec,         /* [9:4] Negotiated Link Width */
		2'b00,
		cfg_current_speed_i    /* [3:0] Current Link Speed */
	};

	/* AXI4-Lite AW/W hold registers */
	reg        aw_hold_r;
	reg [27:0] aw_addr_r;
	reg        w_hold_r;
	reg [31:0] w_data_r;
	reg [3:0]  w_strb_r;

	reg [2:0]  state_r;
	reg        req_is_wr_r;
	reg [27:0] req_addr_r;
	reg [31:0] req_wdata_r;
	reg [3:0]  req_wstrb_r;
	reg        req_is_type1_r;
	reg [31:0] resp_rdata_r;
	reg [23:0] to_cnt_r;

	wire idle_w      = (state_r == ST_IDLE);
	wire wr_ready_w  = idle_w && (aw_hold_r || s_ecam_awvalid) && (w_hold_r || s_ecam_wvalid);
	wire rd_ready_w  = idle_w && !wr_ready_w && s_ecam_arvalid;

	wire [27:0] eff_waddr = aw_hold_r ? aw_addr_r : s_ecam_awaddr;
	wire [31:0] eff_wdata = w_hold_r  ? w_data_r  : s_ecam_wdata;
	wire [3:0]  eff_wstrb = w_hold_r  ? w_strb_r  : s_ecam_wstrb;

	assign s_ecam_awready = idle_w && !aw_hold_r;
	assign s_ecam_wready  = idle_w && !w_hold_r;
	assign s_ecam_arready = rd_ready_w;

	/* Always ready on RC when idle (drain stale/late completions) or waiting/draining */
	assign rc_tready = (state_r == ST_IDLE) || (state_r == ST_WAIT_RC) || (state_r == ST_DRAIN_RC);

	/* Local Type 1 read mux (addressed by eff_addr[11:2]) */
	wire [25:0] dec_addr_dw = wr_ready_w ? eff_waddr[27:2] : s_ecam_araddr[27:2];
	wire [7:0]  dec_bus     = dec_addr_dw[25:18];
	wire [4:0]  dec_dev     = dec_addr_dw[17:13];
	wire [2:0]  dec_fn      = dec_addr_dw[12:10];
	wire [9:0]  dec_dw      = dec_addr_dw[9:0];

	wire dec_is_local_bus = (dec_bus == cfg_pri_bus_o);
	wire dec_is_rp_fn0    = dec_is_local_bus && (dec_dev == 5'd0) && (dec_fn == 3'd0);
	wire dec_is_sec_bus   = (dec_bus == cfg_sec_bus_o);
	wire dec_is_ds_ok     = !dec_is_local_bus && user_lnk_up_i && ecam_en_i &&
	                        (cfg_sec_bus_o != 8'h00) &&
	                        (dec_bus >= cfg_sec_bus_o) && (dec_bus <= cfg_sub_bus_o);

	reg [31:0] local_rd_val;
	always @(*) begin
		case (dec_dw)
			10'h000: local_rd_val = {RP_DEVICE_ID, RP_VENDOR_ID};
			10'h001: local_rd_val = {16'h0010, cfg_cmd_r};           /* Status[4]=CapList */
			10'h002: local_rd_val = 32'h0604_0001;                   /* PCI-to-PCI Bridge */
			10'h003: local_rd_val = {8'h00, 8'h01, 8'h00, cfg_cls_r};/* Header Type 1 */
			10'h006: local_rd_val = {8'h00, cfg_sub_bus_o, cfg_sec_bus_o, cfg_pri_bus_o};
			10'h008: local_rd_val = {cfg_mem_limit_r, 4'h0, cfg_mem_base_r, 4'h0};
			10'h009: local_rd_val = {cfg_pmem_limit_r, 4'h1, cfg_pmem_base_r, 4'h1};
			10'h00A: local_rd_val = cfg_pmem_bu_r;
			10'h00B: local_rd_val = cfg_pmem_lu_r;
			10'h00D: local_rd_val = 32'h0000_0040;                   /* Cap Ptr -> 0x40 */
			10'h00F: local_rd_val = {cfg_br_ctrl_r, 8'h01, cfg_int_line_r};
			/* PCIe Capability Structure at 0x40 (DW 0x10..0x1A) */
			10'h010: local_rd_val = 32'h0042_0010;                   /* CapID=0x10, v2, RP=4 */
			10'h011: local_rd_val = 32'h0000_0000;                   /* DevCap: MPS=128B */
			10'h012: local_rd_val = {16'h0000, cfg_dev_ctrl_r};
			10'h013: local_rd_val = 32'h0100_0043;                   /* LnkCap: Port1, x4, Gen3 */
			10'h014: local_rd_val = {cfg_lnk_status_w, cfg_lnk_ctrl_r};
			10'h016: local_rd_val = {16'h0000, cfg_root_ctrl_r};
			default: local_rd_val = 32'h0000_0000;
		endcase
	end

	/* PG213 128-bit Config Request Descriptor builder */
	wire [3:0] rq_type_w = req_is_wr_r ?
	                       (req_is_type1_r ? 4'b1011 : 4'b1010) :
	                       (req_is_type1_r ? 4'b1001 : 4'b1000);
	wire [15:0] rp_req_id_w    = {cfg_pri_bus_o, 5'd0, 3'd0};
	wire [15:0] tgt_bdf_w      = req_addr_r[27:12];
	wire [127:0] cfg_rq_desc_w = {
		1'b0,                 /* [127]     Force ECRC */
		3'b000,               /* [126:124] Attr */
		3'b000,               /* [123:121] TC */
		1'b1,                 /* [120]     Requester ID Enable */
		tgt_bdf_w,            /* [119:104] Target Bus/Dev/Fn */
		8'h00,                /* [103:96]  Tag (dedicated ECAM Tag 0x00) */
		rp_req_id_w,          /* [95:80]   Requester ID */
		1'b0,                 /* [79]      Poisoned */
		rq_type_w,            /* [78:75]   CfgRd0/1 or CfgWr0/1 */
		11'd1,                /* [74:64]   Dword Count = 1 */
		52'd0,                /* [63:12]   Reserved */
		req_addr_r[11:8],     /* [11:8]    Extended Reg Number */
		req_addr_r[7:2],      /* [7:2]     Reg Number */
		2'b00                 /* [1:0]     Reserved */
	};
	wire [61:0] cfg_rq_tuser_w = {
		54'd0,
		4'b0000,              /* [7:4] last_be = 0 for 1-DW request */
		req_is_wr_r ? req_wstrb_r : 4'b1111 /* [3:0] first_be */
	};

	always @(posedge clk) begin
		if (!rst_n) begin
			state_r          <= ST_IDLE;
			aw_hold_r        <= 1'b0;
			aw_addr_r        <= 28'd0;
			w_hold_r         <= 1'b0;
			w_data_r         <= 32'd0;
			w_strb_r         <= 4'd0;
			req_is_wr_r      <= 1'b0;
			req_addr_r       <= 28'd0;
			req_wdata_r      <= 32'd0;
			req_wstrb_r      <= 4'd0;
			req_is_type1_r   <= 1'b0;
			resp_rdata_r     <= 32'd0;
			to_cnt_r         <= 24'd0;

			s_ecam_bvalid    <= 1'b0;
			s_ecam_bresp     <= 2'b00;
			s_ecam_rvalid    <= 1'b0;
			s_ecam_rdata     <= 32'd0;
			s_ecam_rresp     <= 2'b00;

			rq_tvalid        <= 1'b0;
			rq_tdata         <= 128'd0;
			rq_tkeep         <= 4'd0;
			rq_tuser         <= 62'd0;
			rq_tlast         <= 1'b0;

			err_ecam_to_o    <= 1'b0;
			err_ecam_ur_o    <= 1'b0;
			err_ecam_ca_o    <= 1'b0;

			/* Type 1 Config Space reset values */
			cfg_cmd_r        <= 16'h0000;
			cfg_cls_r        <= 8'h00;
			cfg_pri_bus_o    <= 8'h00;
			cfg_sec_bus_o    <= 8'h00;
			cfg_sub_bus_o    <= 8'h00;
			cfg_mem_base_r   <= 12'h000;
			cfg_mem_limit_r  <= 12'h000;
			cfg_pmem_base_r  <= 12'h000;
			cfg_pmem_limit_r <= 12'h000;
			cfg_pmem_bu_r    <= 32'h0000_0000;
			cfg_pmem_lu_r    <= 32'h0000_0000;
			cfg_int_line_r   <= 8'h00;
			cfg_br_ctrl_r    <= 16'h0000;
			cfg_dev_ctrl_r   <= 16'h0000;
			cfg_lnk_ctrl_r   <= 16'h0000;
			cfg_root_ctrl_r  <= 16'h0000;
		end else begin
			err_ecam_to_o <= 1'b0;
			err_ecam_ur_o <= 1'b0;
			err_ecam_ca_o <= 1'b0;

			case (state_r)
				ST_IDLE: begin
					if (wr_ready_w) begin
						aw_hold_r   <= 1'b0;
						w_hold_r    <= 1'b0;
						req_is_wr_r <= 1'b1;
						req_addr_r  <= eff_waddr;
						req_wdata_r <= eff_wdata;
						req_wstrb_r <= eff_wstrb;

						if (dec_is_rp_fn0) begin
							/* Local Type 1 Config Write (per-byte WSTRB) */
							case (dec_dw)
								10'h001: begin /* Command */
									if (eff_wstrb[0]) cfg_cmd_r[7:0]  <= eff_wdata[7:0]  & 8'h47;
									if (eff_wstrb[1]) cfg_cmd_r[15:8] <= eff_wdata[15:8] & 8'h05;
								end
								10'h003: begin /* Cache Line Size */
									if (eff_wstrb[0]) cfg_cls_r <= eff_wdata[7:0];
								end
								10'h006: begin /* Primary / Secondary / Subordinate Bus */
									if (eff_wstrb[0]) cfg_pri_bus_o <= eff_wdata[7:0];
									if (eff_wstrb[1]) cfg_sec_bus_o <= eff_wdata[15:8];
									if (eff_wstrb[2]) cfg_sub_bus_o <= eff_wdata[23:16];
								end
								10'h008: begin /* Memory Base / Limit */
									if (eff_wstrb[0]) cfg_mem_base_r[3:0]   <= eff_wdata[7:4];
									if (eff_wstrb[1]) cfg_mem_base_r[11:4]  <= eff_wdata[15:8];
									if (eff_wstrb[2]) cfg_mem_limit_r[3:0]  <= eff_wdata[23:20];
									if (eff_wstrb[3]) cfg_mem_limit_r[11:4] <= eff_wdata[31:24];
								end
								10'h009: begin /* Prefetchable Base / Limit */
									if (eff_wstrb[0]) cfg_pmem_base_r[3:0]   <= eff_wdata[7:4];
									if (eff_wstrb[1]) cfg_pmem_base_r[11:4]  <= eff_wdata[15:8];
									if (eff_wstrb[2]) cfg_pmem_limit_r[3:0]  <= eff_wdata[23:20];
									if (eff_wstrb[3]) cfg_pmem_limit_r[11:4] <= eff_wdata[31:24];
								end
								10'h00A: begin /* Prefetchable Base Upper 32 */
									if (eff_wstrb[0]) cfg_pmem_bu_r[7:0]   <= eff_wdata[7:0];
									if (eff_wstrb[1]) cfg_pmem_bu_r[15:8]  <= eff_wdata[15:8];
									if (eff_wstrb[2]) cfg_pmem_bu_r[23:16] <= eff_wdata[23:16];
									if (eff_wstrb[3]) cfg_pmem_bu_r[31:24] <= eff_wdata[31:24];
								end
								10'h00B: begin /* Prefetchable Limit Upper 32 */
									if (eff_wstrb[0]) cfg_pmem_lu_r[7:0]   <= eff_wdata[7:0];
									if (eff_wstrb[1]) cfg_pmem_lu_r[15:8]  <= eff_wdata[15:8];
									if (eff_wstrb[2]) cfg_pmem_lu_r[23:16] <= eff_wdata[23:16];
									if (eff_wstrb[3]) cfg_pmem_lu_r[31:24] <= eff_wdata[31:24];
								end
								10'h00F: begin /* Interrupt Line / Bridge Control */
									if (eff_wstrb[0]) cfg_int_line_r      <= eff_wdata[7:0];
									if (eff_wstrb[2]) cfg_br_ctrl_r[7:0]  <= eff_wdata[23:16];
									if (eff_wstrb[3]) cfg_br_ctrl_r[15:8] <= eff_wdata[31:24];
								end
								10'h012: begin /* PCIe Device Control */
									if (eff_wstrb[0]) cfg_dev_ctrl_r[7:0]  <= eff_wdata[7:0];
									if (eff_wstrb[1]) cfg_dev_ctrl_r[15:8] <= eff_wdata[15:8];
								end
								10'h014: begin /* PCIe Link Control */
									if (eff_wstrb[0]) cfg_lnk_ctrl_r[7:0]  <= eff_wdata[7:0];
									if (eff_wstrb[1]) cfg_lnk_ctrl_r[15:8] <= eff_wdata[15:8];
								end
								10'h016: begin /* PCIe Root Control */
									if (eff_wstrb[0]) cfg_root_ctrl_r[7:0]  <= eff_wdata[7:0];
									if (eff_wstrb[1]) cfg_root_ctrl_r[15:8] <= eff_wdata[15:8];
								end
								default: begin
									/* RO / unimplemented */
								end
							endcase
							s_ecam_bvalid <= 1'b1;
							s_ecam_bresp  <= 2'b00;
							state_r       <= ST_RESP;
						end else if (dec_is_local_bus) begin
							/* Non-existent device/function on primary bus */
							s_ecam_bvalid <= 1'b1;
							s_ecam_bresp  <= 2'b00;
							state_r       <= ST_RESP;
						end else if (!dec_is_ds_ok) begin
							/* Out of configured downstream bus range or link down */
							err_ecam_ur_o <= 1'b1;
							s_ecam_bvalid <= 1'b1;
							s_ecam_bresp  <= 2'b00;
							state_r       <= ST_RESP;
						end else begin
							req_is_type1_r <= !dec_is_sec_bus;
							state_r        <= ST_RQ_HDR;
						end
					end else begin
						/* Hold partial AW or W if only one arrived */
						if (s_ecam_awvalid && !aw_hold_r) begin
							aw_hold_r <= 1'b1;
							aw_addr_r <= s_ecam_awaddr;
						end
						if (s_ecam_wvalid && !w_hold_r) begin
							w_hold_r <= 1'b1;
							w_data_r <= s_ecam_wdata;
							w_strb_r <= s_ecam_wstrb;
						end

						if (rd_ready_w) begin
							req_is_wr_r <= 1'b0;
							req_addr_r  <= s_ecam_araddr;
							if (dec_is_rp_fn0) begin
								s_ecam_rvalid <= 1'b1;
								s_ecam_rdata  <= local_rd_val;
								s_ecam_rresp  <= 2'b00;
								state_r       <= ST_RESP;
							end else if (dec_is_local_bus) begin
								s_ecam_rvalid <= 1'b1;
								s_ecam_rdata  <= 32'hFFFF_FFFF;
								s_ecam_rresp  <= 2'b00;
								state_r       <= ST_RESP;
							end else if (!dec_is_ds_ok) begin
								err_ecam_ur_o <= 1'b1;
								s_ecam_rvalid <= 1'b1;
								s_ecam_rdata  <= 32'hFFFF_FFFF;
								s_ecam_rresp  <= 2'b00;
								state_r       <= ST_RESP;
							end else begin
								req_is_type1_r <= !dec_is_sec_bus;
								state_r        <= ST_RQ_HDR;
							end
						end
					end
				end

				ST_RQ_HDR: begin
					if (!rq_tvalid) begin
						rq_tvalid <= 1'b1;
						rq_tdata  <= cfg_rq_desc_w;
						rq_tkeep  <= 4'b1111;
						rq_tuser  <= cfg_rq_tuser_w;
						rq_tlast  <= !req_is_wr_r;
					end else if (rq_tready) begin
						if (req_is_wr_r) begin
							rq_tvalid <= 1'b1;
							rq_tdata  <= {96'd0, req_wdata_r};
							rq_tkeep  <= 4'b0001;
							rq_tuser  <= 62'd0;
							rq_tlast  <= 1'b1;
							state_r   <= ST_RQ_DATA;
						end else begin
							rq_tvalid <= 1'b0;
							to_cnt_r  <= 24'd0;
							state_r   <= ST_WAIT_RC;
						end
					end
				end

				ST_RQ_DATA: begin
					if (rq_tvalid && rq_tready) begin
						rq_tvalid <= 1'b0;
						to_cnt_r  <= 24'd0;
						state_r   <= ST_WAIT_RC;
					end
				end

				ST_WAIT_RC: begin
					if (rc_tvalid) begin
						/* Check Completion Status [45:43], Error Code [15:12], Discontinue [42] */
						if ((rc_tdata[45:43] == 3'b000) && (rc_tdata[15:12] == 4'd0) && !rc_tuser[42]) begin
							resp_rdata_r <= rc_tdata[127:96];
						end else if (rc_tdata[45:43] == 3'b001) begin
							err_ecam_ur_o <= 1'b1;
							resp_rdata_r  <= 32'hFFFF_FFFF;
						end else begin
							err_ecam_ca_o <= 1'b1;
							resp_rdata_r  <= 32'hFFFF_FFFF;
						end

						if (rc_tlast) begin
							if (req_is_wr_r) begin
								s_ecam_bvalid <= 1'b1;
								s_ecam_bresp  <= 2'b00;
							end else begin
								s_ecam_rvalid <= 1'b1;
								s_ecam_rdata  <= ((rc_tdata[45:43] == 3'b000) &&
								                  (rc_tdata[15:12] == 4'd0) && !rc_tuser[42]) ?
								                 rc_tdata[127:96] : 32'hFFFF_FFFF;
								s_ecam_rresp  <= 2'b00;
							end
							state_r <= ST_RESP;
						end else begin
							state_r <= ST_DRAIN_RC;
						end
					end else if (to_cnt_r >= cpl_timeout_cycles_i) begin
						err_ecam_to_o <= 1'b1;
						if (req_is_wr_r) begin
							s_ecam_bvalid <= 1'b1;
							s_ecam_bresp  <= 2'b00;
						end else begin
							s_ecam_rvalid <= 1'b1;
							s_ecam_rdata  <= 32'hFFFF_FFFF;
							s_ecam_rresp  <= 2'b00;
						end
						state_r <= ST_RESP;
					end else begin
						to_cnt_r <= to_cnt_r + 24'd1;
					end
				end

				ST_DRAIN_RC: begin
					if (rc_tvalid && rc_tlast) begin
						if (req_is_wr_r) begin
							s_ecam_bvalid <= 1'b1;
							s_ecam_bresp  <= 2'b00;
						end else begin
							s_ecam_rvalid <= 1'b1;
							s_ecam_rdata  <= resp_rdata_r;
							s_ecam_rresp  <= 2'b00;
						end
						state_r <= ST_RESP;
					end
				end

				ST_RESP: begin
					if (s_ecam_bvalid && s_ecam_bready) begin
						s_ecam_bvalid <= 1'b0;
						state_r       <= ST_IDLE;
					end else if (s_ecam_rvalid && s_ecam_rready) begin
						s_ecam_rvalid <= 1'b0;
						state_r       <= ST_IDLE;
					end
				end

				default: state_r <= ST_IDLE;
			endcase
		end
	end

	wire unused_ok = &{1'b0, s_ecam_awprot, s_ecam_arprot, s_ecam_awaddr[1:0], s_ecam_araddr[1:0],
	                   req_addr_r[1:0], rc_tkeep, rc_tuser[74:43], rc_tuser[41:0],
	                   rc_tdata[95:46], rc_tdata[42:16], rc_tdata[11:0]};

endmodule

`default_nettype wire
