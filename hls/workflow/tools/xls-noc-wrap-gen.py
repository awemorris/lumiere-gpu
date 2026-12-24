#!/usr/bin/env python3
"""
xls-noc-wrap-gen.py: Generates AMBA/NoC client wrapper (<prefix>_amb_wrap.v)
for an XLS proc using chan<AmbReq> and chan<AmbRsp>.
- Exact MSB-first struct / LSB-first array bit unpacking (AmbReq 325b, AmbRsp 266b)
- No-backpressure RTL rsp_valid protection via {lib_prefix}fifo + {lib_prefix}add/{lib_prefix}sub credit counter
- Supports LINE_BYTES=32 (native) and LINE_BYTES=64 (half-line adapter)
- Verilog-2005, arith-lint = 0
"""
import argparse
import os

WRAP_TPL = """/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * {wrap_name}: XLS chan<AmbReq>/chan<AmbRsp> <-> Lumiere AMB Client Bridge.
 *   - Unpacks XLS MSB-first struct / LSB-first array packing
 *   - Protects no-backpressure RTL rsp_valid via am_fifo + credit counter
 *   - Supports LINE_BYTES=32 (native) and LINE_BYTES=64 (half-line adapter)
 */

`timescale 1ns / 1ps
`default_nettype none

module {wrap_name} #(
\tparameter integer LINE_BYTES       = {line_bytes},
\tparameter integer LINE_SHIFT       = {line_shift},
\tparameter integer OUTSTANDING_LOG2 = {outstanding_log2}
) (
\tinput  wire                        clk,
\tinput  wire                        rst_n,
\t/* XLS Core Streaming Channels */
\tinput  wire [324:0]                xls_amb_req_dat,
\tinput  wire                        xls_amb_req_vld,
\toutput wire                        xls_amb_req_rdy,
\toutput wire [265:0]                xls_amb_rsp_dat,
\toutput wire                        xls_amb_rsp_vld,
\tinput  wire                        xls_amb_rsp_rdy,
\t/* Lumiere Standard AMB Client Port (rsp has NO ready!) */
\toutput wire                        amb_req_valid,
\tinput  wire                        amb_req_ready,
\toutput wire                        amb_req_write,
\toutput wire [32-LINE_SHIFT-1:0]    amb_req_line,
\toutput wire [LINE_BYTES-1:0]       amb_req_be,
\toutput wire [LINE_BYTES*8-1:0]     amb_req_wdata,
\toutput wire [7:0]                  amb_req_tag,
\toutput wire                        amb_req_chk,
\tinput  wire                        amb_rsp_valid,
\tinput  wire                        amb_rsp_write,
\tinput  wire [7:0]                  amb_rsp_tag,
\tinput  wire [LINE_BYTES*8-1:0]     amb_rsp_rdata,
\tinput  wire                        amb_rsp_error
);
\tlocalparam [OUTSTANDING_LOG2:0] MAX_OUTSTANDING = (1 << OUTSTANDING_LOG2);

\t/* 1. XLS AmbReq (325b) exact bit unpack */
\twire         xls_write = xls_amb_req_dat[324];
\twire [26:0]  xls_line  = xls_amb_req_dat[323:297];
\twire [31:0]  xls_be    = xls_amb_req_dat[296:265];
\twire [255:0] xls_wdata = xls_amb_req_dat[264:9];
\twire [7:0]   xls_tag   = xls_amb_req_dat[8:1];
\twire         xls_chk   = xls_amb_req_dat[0];

\t/* 2. Credit guard (using {lib_prefix}add/{lib_prefix}sub — NO bare +/-) */
\treg [OUTSTANDING_LOG2:0] inflight_cnt;
\twire [OUTSTANDING_LOG2:0] inc_cnt;
\twire [OUTSTANDING_LOG2:0] dec_cnt;
\twire inc_co;
\twire dec_bo;

\t{lib_prefix}add #(.W(OUTSTANDING_LOG2 + 1)) u_cnt_inc (
\t\t.a(inflight_cnt),
\t\t.b({{{{OUTSTANDING_LOG2{{1'b0}}}}, 1'b1}}),
\t\t.ci(1'b0),
\t\t.s(inc_cnt),
\t\t.co(inc_co)
\t);
\t{lib_prefix}sub #(.W(OUTSTANDING_LOG2 + 1)) u_cnt_dec (
\t\t.a(inflight_cnt),
\t\t.b({{{{OUTSTANDING_LOG2{{1'b0}}}}, 1'b1}}),
\t\t.bi(1'b0),
\t\t.d(dec_cnt),
\t\t.bo(dec_bo)
\t);

\twire credit_ok = (inflight_cnt < MAX_OUTSTANDING);
\tassign amb_req_valid   = xls_amb_req_vld && credit_ok;
\tassign xls_amb_req_rdy = amb_req_ready && credit_ok;
\tassign amb_req_write   = xls_write;
\tassign amb_req_tag     = xls_tag;
\tassign amb_req_chk     = xls_chk;

\twire req_fire = amb_req_valid && amb_req_ready;
\twire rsp_pop  = xls_amb_rsp_vld && xls_amb_rsp_rdy;

\talways @(posedge clk) begin
\t\tif (!rst_n) begin
\t\t\tinflight_cnt <= {{(OUTSTANDING_LOG2 + 1){{1'b0}}}};
\t\tend else begin
\t\t\tif (req_fire && !rsp_pop)
\t\t\t\tinflight_cnt <= inc_cnt;
\t\t\telse if (!req_fire && rsp_pop)
\t\t\t\tinflight_cnt <= dec_cnt;
\t\tend
\tend

\t/* 3. LINE_BYTES adaptation (32B native vs 64B half-line) */
\twire [255:0] rsp_rdata_256;
\tgenerate
\t\tif (LINE_BYTES == 64) begin : g_64b
\t\t\treg [255:0] half_sel_tbl;
\t\t\twire        req_half = xls_line[0];
\t\t\twire        rsp_half = half_sel_tbl[amb_rsp_tag];

\t\t\tassign amb_req_line  = xls_line[26:1];
\t\t\tassign amb_req_be    = req_half ? {{xls_be, 32'd0}} : {{32'd0, xls_be}};
\t\t\tassign amb_req_wdata = req_half ? {{xls_wdata, 256'd0}} : {{256'd0, xls_wdata}};
\t\t\tassign rsp_rdata_256 = rsp_half ? amb_rsp_rdata[511:256] : amb_rsp_rdata[255:0];

\t\t\talways @(posedge clk) begin
\t\t\t\tif (!rst_n) begin
\t\t\t\t\thalf_sel_tbl <= 256'd0;
\t\t\t\tend else if (req_fire) begin
\t\t\t\t\thalf_sel_tbl[xls_tag] <= req_half;
\t\t\t\tend
\t\t\tend
\t\tend else begin : g_32b
\t\t\tassign amb_req_line  = xls_line[32-LINE_SHIFT-1:0];
\t\t\tassign amb_req_be    = xls_be;
\t\t\tassign amb_req_wdata = xls_wdata;
\t\t\tassign rsp_rdata_256 = amb_rsp_rdata[255:0];
\t\tend
\tendgenerate

\t/* 4. No-backpressure response absorption FIFO */
\twire fifo_in_ready;
\twire [OUTSTANDING_LOG2:0] fifo_count;
\twire [265:0] fifo_in_data = {{amb_rsp_write, amb_rsp_tag, rsp_rdata_256, amb_rsp_error}};

\t{lib_prefix}fifo #(
\t\t.W(266),
\t\t.DEPTH_LOG2(OUTSTANDING_LOG2),
\t\t.SYNC_RST(1)
\t) u_rsp_fifo (
\t\t.clk(clk),
\t\t.rst_n(rst_n),
\t\t.in_valid(amb_rsp_valid),
\t\t.in_ready(fifo_in_ready),
\t\t.in_data(fifo_in_data),
\t\t.out_valid(xls_amb_rsp_vld),
\t\t.out_ready(xls_amb_rsp_rdy),
\t\t.out_data(xls_amb_rsp_dat),
\t\t.count(fifo_count)
\t);

\twire unused_ok = &{{1'b0, inc_co, dec_bo, fifo_in_ready, fifo_count}};
endmodule

`default_nettype wire
"""


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("module_prefix", help="e.g. atg_blt_noc")
    ap.add_argument("-o", "--out-dir", default=".")
    ap.add_argument("--line-bytes", type=int, default=64)
    ap.add_argument("--line-shift", type=int, default=6)
    ap.add_argument("--outstanding-log2", type=int, default=4)
    ap.add_argument("--prefix", default="hw_", help="Library module prefix (default: hw_, or am_)")
    args = ap.parse_args()

    wrap_name = f"{args.module_prefix}_amb_wrap"
    os.makedirs(args.out_dir, exist_ok=True)
    out_path = os.path.join(args.out_dir, f"{wrap_name}.v")
    with open(out_path, "w", encoding="utf-8") as f:
        f.write(
            WRAP_TPL.format(
                wrap_name=wrap_name,
                line_bytes=args.line_bytes,
                line_shift=args.line_shift,
                outstanding_log2=args.outstanding_log2,
                lib_prefix=args.prefix,
            )
        )
    print(f"xls-noc-wrap-gen: wrote {out_path}")


if __name__ == "__main__":
    main()
