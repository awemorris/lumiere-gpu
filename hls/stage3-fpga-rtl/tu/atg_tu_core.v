/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_tu_core: Texture Unit core (Stage 2 Base RTL, Verilog-2005, arith-lint = 0).
 *
 * Interface Contract: Class E (valid/ready on all channels, 1-deep skid buffers).
 *
 * Boundary Struct Bit-Maps (MSB-first):
 *   _ctrl_r      [51:0]  StatePipe  : {we[51], idx[50:41], wdata[40:9], ctrl[8:1], core_rst_n[0]}
 *   _abort_r     [0:0]   bool       : {abort[0]}
 *   _req_r       [438:0] TexReq     : {warp[438:437], mask[436:405], set_id[404:402],
 *                                      idx[401:389], vs[388], u3[387:356], u2[355:324],
 *                                      u1[323:292], u0[291:260], v3[259:228], v2[227:196],
 *                                      v1[195:164], v0[163:132], lod3[131:100], lod2[99:68],
 *                                      lod1[67:36], lod0[35:4], op[3:0]}
 *   _desc_r      [81:0]  TexDesc    : {base_addr[81:42], width[41:26], height[25:10],
 *                                      fmt[9:2], is_null[1], is_int_fmt[0]}
 *   _mul_req_s   [31:0]  TuMulReq   : {a[31:16], b[15:0]}
 *   _mul_rsp_r   [31:0]  u32        : {product[31:0]}
 *   _cache_req_s [517:0] TuCacheReq : {write[517], idx[516:512], wdata[511:0]}
 *   _cache_rsp_r [511:0] bits[512]  : {rdata[511:0]}
 *   _amb_req_s   [619:0] AmbReq     : {write[619], line[618:585], be[584:521], wdata[520:9],
 *                                      tag[8:1], nocache[0]}
 *   _amb_rsp_r   [522:0] AmbRsp     : {write[522], tag[521:514], rdata[513:2], error[1],
 *                                      nocache[0]}
 *   _rsp_s       [514:0] TexRsp     : {warp[514:513], rgba3[512:385], rgba2[384:257],
 *                                      rgba1[256:129], rgba0[128:1], fault[0]}
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_tu_core (
	input  wire         clk,
	input  wire         rst_n,
	input  wire [51:0]  _ctrl_r,
	input  wire         _ctrl_r_vld,
	output wire         _ctrl_r_rdy,
	input  wire         _abort_r,
	input  wire         _abort_r_vld,
	output wire         _abort_r_rdy,
	input  wire [438:0] _req_r,
	input  wire         _req_r_vld,
	output wire         _req_r_rdy,
	input  wire [81:0]  _desc_r,
	input  wire         _desc_r_vld,
	output wire         _desc_r_rdy,
	output wire [31:0]  _mul_req_s,
	output wire         _mul_req_s_vld,
	input  wire         _mul_req_s_rdy,
	input  wire [31:0]  _mul_rsp_r,
	input  wire         _mul_rsp_r_vld,
	output wire         _mul_rsp_r_rdy,
	output wire [517:0] _cache_req_s,
	output wire         _cache_req_s_vld,
	input  wire         _cache_req_s_rdy,
	input  wire [511:0] _cache_rsp_r,
	input  wire         _cache_rsp_r_vld,
	output wire         _cache_rsp_r_rdy,
	output wire [619:0] _amb_req_s,
	output wire         _amb_req_s_vld,
	input  wire         _amb_req_s_rdy,
	input  wire [522:0] _amb_rsp_r,
	input  wire         _amb_rsp_r_vld,
	output wire         _amb_rsp_r_rdy,
	output wire [514:0] _rsp_s,
	output wire         _rsp_s_vld,
	input  wire         _rsp_s_rdy
);

	/* ========================================================================
	 * Localparams
	 * ======================================================================== */

	localparam [3:0] TEX_OP_TEXL    = 4'd0;
	localparam [3:0] TEX_OP_TEXF    = 4'd1;
	localparam [3:0] TEX_OP_TEXQLOD = 4'd2;
	localparam [3:0] TEX_OP_TEXSZ   = 4'd3;

	localparam [2:0] ST_IDLE        = 3'd0;
	localparam [2:0] ST_MUL_REQ     = 3'd1;
	localparam [2:0] ST_MUL_RSP     = 3'd2;
	localparam [2:0] ST_L1_REQ      = 3'd3;
	localparam [2:0] ST_L1_RSP      = 3'd4;
	localparam [2:0] ST_AMB_REQ     = 3'd5;
	localparam [2:0] ST_AMB_RSP     = 3'd6;
	localparam [2:0] ST_ABORT_DRAIN = 3'd7;

	localparam [7:0] FMT_R8_UNORM           = 8'h10;
	localparam [7:0] FMT_R8G8_UNORM         = 8'h18;
	localparam [7:0] FMT_R8G8B8A8_SRGB      = 8'h24;
	localparam [7:0] FMT_B8G8R8A8_UNORM     = 8'h28;
	localparam [7:0] FMT_B8G8R8A8_SRGB      = 8'h2C;
	localparam [7:0] FMT_R16G16B16A16_FLOAT = 8'h44;
	localparam [7:0] FMT_R32G32B32A32_FLOAT = 8'h6C;

	localparam [127:0] TEXEL_ZERO_ONE_F32 = 128'h3F80_0000_0000_0000_0000_0000_0000_0000;
	localparam [127:0] TEXEL_ZERO_ONE_U32 = 128'h0000_0001_0000_0000_0000_0000_0000_0000;

	/* ========================================================================
	 * Pure Combinational LUT Functions (UNORM8->FP32, sRGB8->Linear8)
	 * ======================================================================== */

	function automatic [31:0] unorm8_to_f32;
		input [7:0] v;
		begin
			case (v)
				8'h00: unorm8_to_f32 = 32'h00000000; 8'h01: unorm8_to_f32 = 32'h3b808081;
				8'h02: unorm8_to_f32 = 32'h3c008081; 8'h03: unorm8_to_f32 = 32'h3c40c0c1;
				8'h04: unorm8_to_f32 = 32'h3c808081; 8'h05: unorm8_to_f32 = 32'h3ca0a0a1;
				8'h06: unorm8_to_f32 = 32'h3cc0c0c1; 8'h07: unorm8_to_f32 = 32'h3ce0e0e1;
				8'h08: unorm8_to_f32 = 32'h3d008081; 8'h09: unorm8_to_f32 = 32'h3d109091;
				8'h0a: unorm8_to_f32 = 32'h3d20a0a1; 8'h0b: unorm8_to_f32 = 32'h3d30b0b1;
				8'h0c: unorm8_to_f32 = 32'h3d40c0c1; 8'h0d: unorm8_to_f32 = 32'h3d50d0d1;
				8'h0e: unorm8_to_f32 = 32'h3d60e0e1; 8'h0f: unorm8_to_f32 = 32'h3d70f0f1;
				8'h10: unorm8_to_f32 = 32'h3d808081; 8'h11: unorm8_to_f32 = 32'h3d888889;
				8'h12: unorm8_to_f32 = 32'h3d909091; 8'h13: unorm8_to_f32 = 32'h3d989899;
				8'h14: unorm8_to_f32 = 32'h3da0a0a1; 8'h15: unorm8_to_f32 = 32'h3da8a8a9;
				8'h16: unorm8_to_f32 = 32'h3db0b0b1; 8'h17: unorm8_to_f32 = 32'h3db8b8b9;
				8'h18: unorm8_to_f32 = 32'h3dc0c0c1; 8'h19: unorm8_to_f32 = 32'h3dc8c8c9;
				8'h1a: unorm8_to_f32 = 32'h3dd0d0d1; 8'h1b: unorm8_to_f32 = 32'h3dd8d8d9;
				8'h1c: unorm8_to_f32 = 32'h3de0e0e1; 8'h1d: unorm8_to_f32 = 32'h3de8e8e9;
				8'h1e: unorm8_to_f32 = 32'h3df0f0f1; 8'h1f: unorm8_to_f32 = 32'h3df8f8f9;
				8'h20: unorm8_to_f32 = 32'h3e008081; 8'h21: unorm8_to_f32 = 32'h3e048485;
				8'h22: unorm8_to_f32 = 32'h3e088889; 8'h23: unorm8_to_f32 = 32'h3e0c8c8d;
				8'h24: unorm8_to_f32 = 32'h3e109091; 8'h25: unorm8_to_f32 = 32'h3e149495;
				8'h26: unorm8_to_f32 = 32'h3e189899; 8'h27: unorm8_to_f32 = 32'h3e1c9c9d;
				8'h28: unorm8_to_f32 = 32'h3e20a0a1; 8'h29: unorm8_to_f32 = 32'h3e24a4a5;
				8'h2a: unorm8_to_f32 = 32'h3e28a8a9; 8'h2b: unorm8_to_f32 = 32'h3e2cacad;
				8'h2c: unorm8_to_f32 = 32'h3e30b0b1; 8'h2d: unorm8_to_f32 = 32'h3e34b4b5;
				8'h2e: unorm8_to_f32 = 32'h3e38b8b9; 8'h2f: unorm8_to_f32 = 32'h3e3cbcbd;
				8'h30: unorm8_to_f32 = 32'h3e40c0c1; 8'h31: unorm8_to_f32 = 32'h3e44c4c5;
				8'h32: unorm8_to_f32 = 32'h3e48c8c9; 8'h33: unorm8_to_f32 = 32'h3e4ccccd;
				8'h34: unorm8_to_f32 = 32'h3e50d0d1; 8'h35: unorm8_to_f32 = 32'h3e54d4d5;
				8'h36: unorm8_to_f32 = 32'h3e58d8d9; 8'h37: unorm8_to_f32 = 32'h3e5cdcdd;
				8'h38: unorm8_to_f32 = 32'h3e60e0e1; 8'h39: unorm8_to_f32 = 32'h3e64e4e5;
				8'h3a: unorm8_to_f32 = 32'h3e68e8e9; 8'h3b: unorm8_to_f32 = 32'h3e6ceced;
				8'h3c: unorm8_to_f32 = 32'h3e70f0f1; 8'h3d: unorm8_to_f32 = 32'h3e74f4f5;
				8'h3e: unorm8_to_f32 = 32'h3e78f8f9; 8'h3f: unorm8_to_f32 = 32'h3e7cfcfd;
				8'h40: unorm8_to_f32 = 32'h3e808081; 8'h41: unorm8_to_f32 = 32'h3e828283;
				8'h42: unorm8_to_f32 = 32'h3e848485; 8'h43: unorm8_to_f32 = 32'h3e868687;
				8'h44: unorm8_to_f32 = 32'h3e888889; 8'h45: unorm8_to_f32 = 32'h3e8a8a8b;
				8'h46: unorm8_to_f32 = 32'h3e8c8c8d; 8'h47: unorm8_to_f32 = 32'h3e8e8e8f;
				8'h48: unorm8_to_f32 = 32'h3e909091; 8'h49: unorm8_to_f32 = 32'h3e929293;
				8'h4a: unorm8_to_f32 = 32'h3e949495; 8'h4b: unorm8_to_f32 = 32'h3e969697;
				8'h4c: unorm8_to_f32 = 32'h3e989899; 8'h4d: unorm8_to_f32 = 32'h3e9a9a9b;
				8'h4e: unorm8_to_f32 = 32'h3e9c9c9d; 8'h4f: unorm8_to_f32 = 32'h3e9e9e9f;
				8'h50: unorm8_to_f32 = 32'h3ea0a0a1; 8'h51: unorm8_to_f32 = 32'h3ea2a2a3;
				8'h52: unorm8_to_f32 = 32'h3ea4a4a5; 8'h53: unorm8_to_f32 = 32'h3ea6a6a7;
				8'h54: unorm8_to_f32 = 32'h3ea8a8a9; 8'h55: unorm8_to_f32 = 32'h3eaaaaab;
				8'h56: unorm8_to_f32 = 32'h3eacacad; 8'h57: unorm8_to_f32 = 32'h3eaeaeaf;
				8'h58: unorm8_to_f32 = 32'h3eb0b0b1; 8'h59: unorm8_to_f32 = 32'h3eb2b2b3;
				8'h5a: unorm8_to_f32 = 32'h3eb4b4b5; 8'h5b: unorm8_to_f32 = 32'h3eb6b6b7;
				8'h5c: unorm8_to_f32 = 32'h3eb8b8b9; 8'h5d: unorm8_to_f32 = 32'h3ebababb;
				8'h5e: unorm8_to_f32 = 32'h3ebcbcbd; 8'h5f: unorm8_to_f32 = 32'h3ebebebf;
				8'h60: unorm8_to_f32 = 32'h3ec0c0c1; 8'h61: unorm8_to_f32 = 32'h3ec2c2c3;
				8'h62: unorm8_to_f32 = 32'h3ec4c4c5; 8'h63: unorm8_to_f32 = 32'h3ec6c6c7;
				8'h64: unorm8_to_f32 = 32'h3ec8c8c9; 8'h65: unorm8_to_f32 = 32'h3ecacacb;
				8'h66: unorm8_to_f32 = 32'h3ecccccd; 8'h67: unorm8_to_f32 = 32'h3ecececf;
				8'h68: unorm8_to_f32 = 32'h3ed0d0d1; 8'h69: unorm8_to_f32 = 32'h3ed2d2d3;
				8'h6a: unorm8_to_f32 = 32'h3ed4d4d5; 8'h6b: unorm8_to_f32 = 32'h3ed6d6d7;
				8'h6c: unorm8_to_f32 = 32'h3ed8d8d9; 8'h6d: unorm8_to_f32 = 32'h3edadadb;
				8'h6e: unorm8_to_f32 = 32'h3edcdcdd; 8'h6f: unorm8_to_f32 = 32'h3edededf;
				8'h70: unorm8_to_f32 = 32'h3ee0e0e1; 8'h71: unorm8_to_f32 = 32'h3ee2e2e3;
				8'h72: unorm8_to_f32 = 32'h3ee4e4e5; 8'h73: unorm8_to_f32 = 32'h3ee6e6e7;
				8'h74: unorm8_to_f32 = 32'h3ee8e8e9; 8'h75: unorm8_to_f32 = 32'h3eeaeaeb;
				8'h76: unorm8_to_f32 = 32'h3eececed; 8'h77: unorm8_to_f32 = 32'h3eeeeeef;
				8'h78: unorm8_to_f32 = 32'h3ef0f0f1; 8'h79: unorm8_to_f32 = 32'h3ef2f2f3;
				8'h7a: unorm8_to_f32 = 32'h3ef4f4f5; 8'h7b: unorm8_to_f32 = 32'h3ef6f6f7;
				8'h7c: unorm8_to_f32 = 32'h3ef8f8f9; 8'h7d: unorm8_to_f32 = 32'h3efafafb;
				8'h7e: unorm8_to_f32 = 32'h3efcfcfd; 8'h7f: unorm8_to_f32 = 32'h3efefeff;
				8'h80: unorm8_to_f32 = 32'h3f008081; 8'h81: unorm8_to_f32 = 32'h3f018182;
				8'h82: unorm8_to_f32 = 32'h3f028283; 8'h83: unorm8_to_f32 = 32'h3f038384;
				8'h84: unorm8_to_f32 = 32'h3f048485; 8'h85: unorm8_to_f32 = 32'h3f058586;
				8'h86: unorm8_to_f32 = 32'h3f068687; 8'h87: unorm8_to_f32 = 32'h3f078788;
				8'h88: unorm8_to_f32 = 32'h3f088889; 8'h89: unorm8_to_f32 = 32'h3f09898a;
				8'h8a: unorm8_to_f32 = 32'h3f0a8a8b; 8'h8b: unorm8_to_f32 = 32'h3f0b8b8c;
				8'h8c: unorm8_to_f32 = 32'h3f0c8c8d; 8'h8d: unorm8_to_f32 = 32'h3f0d8d8e;
				8'h8e: unorm8_to_f32 = 32'h3f0e8e8f; 8'h8f: unorm8_to_f32 = 32'h3f0f8f90;
				8'h90: unorm8_to_f32 = 32'h3f109091; 8'h91: unorm8_to_f32 = 32'h3f119192;
				8'h92: unorm8_to_f32 = 32'h3f129293; 8'h93: unorm8_to_f32 = 32'h3f139394;
				8'h94: unorm8_to_f32 = 32'h3f149495; 8'h95: unorm8_to_f32 = 32'h3f159596;
				8'h96: unorm8_to_f32 = 32'h3f169697; 8'h97: unorm8_to_f32 = 32'h3f179798;
				8'h98: unorm8_to_f32 = 32'h3f189899; 8'h99: unorm8_to_f32 = 32'h3f19999a;
				8'h9a: unorm8_to_f32 = 32'h3f1a9a9b; 8'h9b: unorm8_to_f32 = 32'h3f1b9b9c;
				8'h9c: unorm8_to_f32 = 32'h3f1c9c9d; 8'h9d: unorm8_to_f32 = 32'h3f1d9d9e;
				8'h9e: unorm8_to_f32 = 32'h3f1e9e9f; 8'h9f: unorm8_to_f32 = 32'h3f1f9fa0;
				8'ha0: unorm8_to_f32 = 32'h3f20a0a1; 8'ha1: unorm8_to_f32 = 32'h3f21a1a2;
				8'ha2: unorm8_to_f32 = 32'h3f22a2a3; 8'ha3: unorm8_to_f32 = 32'h3f23a3a4;
				8'ha4: unorm8_to_f32 = 32'h3f24a4a5; 8'ha5: unorm8_to_f32 = 32'h3f25a5a6;
				8'ha6: unorm8_to_f32 = 32'h3f26a6a7; 8'ha7: unorm8_to_f32 = 32'h3f27a7a8;
				8'ha8: unorm8_to_f32 = 32'h3f28a8a9; 8'ha9: unorm8_to_f32 = 32'h3f29a9aa;
				8'haa: unorm8_to_f32 = 32'h3f2aaaab; 8'hab: unorm8_to_f32 = 32'h3f2babac;
				8'hac: unorm8_to_f32 = 32'h3f2cacad; 8'had: unorm8_to_f32 = 32'h3f2dadae;
				8'hae: unorm8_to_f32 = 32'h3f2eaeaf; 8'haf: unorm8_to_f32 = 32'h3f2fafb0;
				8'hb0: unorm8_to_f32 = 32'h3f30b0b1; 8'hb1: unorm8_to_f32 = 32'h3f31b1b2;
				8'hb2: unorm8_to_f32 = 32'h3f32b2b3; 8'hb3: unorm8_to_f32 = 32'h3f33b3b4;
				8'hb4: unorm8_to_f32 = 32'h3f34b4b5; 8'hb5: unorm8_to_f32 = 32'h3f35b5b6;
				8'hb6: unorm8_to_f32 = 32'h3f36b6b7; 8'hb7: unorm8_to_f32 = 32'h3f37b7b8;
				8'hb8: unorm8_to_f32 = 32'h3f38b8b9; 8'hb9: unorm8_to_f32 = 32'h3f39b9ba;
				8'hba: unorm8_to_f32 = 32'h3f3ababb; 8'hbb: unorm8_to_f32 = 32'h3f3bbbbc;
				8'hbc: unorm8_to_f32 = 32'h3f3cbcbd; 8'hbd: unorm8_to_f32 = 32'h3f3dbdbe;
				8'hbe: unorm8_to_f32 = 32'h3f3ebebf; 8'hbf: unorm8_to_f32 = 32'h3f3fbfc0;
				8'hc0: unorm8_to_f32 = 32'h3f40c0c1; 8'hc1: unorm8_to_f32 = 32'h3f41c1c2;
				8'hc2: unorm8_to_f32 = 32'h3f42c2c3; 8'hc3: unorm8_to_f32 = 32'h3f43c3c4;
				8'hc4: unorm8_to_f32 = 32'h3f44c4c5; 8'hc5: unorm8_to_f32 = 32'h3f45c5c6;
				8'hc6: unorm8_to_f32 = 32'h3f46c6c7; 8'hc7: unorm8_to_f32 = 32'h3f47c7c8;
				8'hc8: unorm8_to_f32 = 32'h3f48c8c9; 8'hc9: unorm8_to_f32 = 32'h3f49c9ca;
				8'hca: unorm8_to_f32 = 32'h3f4acacb; 8'hcb: unorm8_to_f32 = 32'h3f4bcbcc;
				8'hcc: unorm8_to_f32 = 32'h3f4ccccd; 8'hcd: unorm8_to_f32 = 32'h3f4dcdce;
				8'hce: unorm8_to_f32 = 32'h3f4ececf; 8'hcf: unorm8_to_f32 = 32'h3f4fcfd0;
				8'hd0: unorm8_to_f32 = 32'h3f50d0d1; 8'hd1: unorm8_to_f32 = 32'h3f51d1d2;
				8'hd2: unorm8_to_f32 = 32'h3f52d2d3; 8'hd3: unorm8_to_f32 = 32'h3f53d3d4;
				8'hd4: unorm8_to_f32 = 32'h3f54d4d5; 8'hd5: unorm8_to_f32 = 32'h3f55d5d6;
				8'hd6: unorm8_to_f32 = 32'h3f56d6d7; 8'hd7: unorm8_to_f32 = 32'h3f57d7d8;
				8'hd8: unorm8_to_f32 = 32'h3f58d8d9; 8'hd9: unorm8_to_f32 = 32'h3f59d9da;
				8'hda: unorm8_to_f32 = 32'h3f5adadb; 8'hdb: unorm8_to_f32 = 32'h3f5bdbdc;
				8'hdc: unorm8_to_f32 = 32'h3f5cdcdd; 8'hdd: unorm8_to_f32 = 32'h3f5dddde;
				8'hde: unorm8_to_f32 = 32'h3f5ededf; 8'hdf: unorm8_to_f32 = 32'h3f5fdfe0;
				8'he0: unorm8_to_f32 = 32'h3f60e0e1; 8'he1: unorm8_to_f32 = 32'h3f61e1e2;
				8'he2: unorm8_to_f32 = 32'h3f62e2e3; 8'he3: unorm8_to_f32 = 32'h3f63e3e4;
				8'he4: unorm8_to_f32 = 32'h3f64e4e5; 8'he5: unorm8_to_f32 = 32'h3f65e5e6;
				8'he6: unorm8_to_f32 = 32'h3f66e6e7; 8'he7: unorm8_to_f32 = 32'h3f67e7e8;
				8'he8: unorm8_to_f32 = 32'h3f68e8e9; 8'he9: unorm8_to_f32 = 32'h3f69e9ea;
				8'hea: unorm8_to_f32 = 32'h3f6aeaeb; 8'heb: unorm8_to_f32 = 32'h3f6bebec;
				8'hec: unorm8_to_f32 = 32'h3f6ceced; 8'hed: unorm8_to_f32 = 32'h3f6dedee;
				8'hee: unorm8_to_f32 = 32'h3f6eeeef; 8'hef: unorm8_to_f32 = 32'h3f6feff0;
				8'hf0: unorm8_to_f32 = 32'h3f70f0f1; 8'hf1: unorm8_to_f32 = 32'h3f71f1f2;
				8'hf2: unorm8_to_f32 = 32'h3f72f2f3; 8'hf3: unorm8_to_f32 = 32'h3f73f3f4;
				8'hf4: unorm8_to_f32 = 32'h3f74f4f5; 8'hf5: unorm8_to_f32 = 32'h3f75f5f6;
				8'hf6: unorm8_to_f32 = 32'h3f76f6f7; 8'hf7: unorm8_to_f32 = 32'h3f77f7f8;
				8'hf8: unorm8_to_f32 = 32'h3f78f8f9; 8'hf9: unorm8_to_f32 = 32'h3f79f9fa;
				8'hfa: unorm8_to_f32 = 32'h3f7afafb; 8'hfb: unorm8_to_f32 = 32'h3f7bfbfc;
				8'hfc: unorm8_to_f32 = 32'h3f7cfcfd; 8'hfd: unorm8_to_f32 = 32'h3f7dfdfe;
				8'hfe: unorm8_to_f32 = 32'h3f7efeff; 8'hff: unorm8_to_f32 = 32'h3f800000;
			endcase
		end
	endfunction

	function automatic [7:0] srgb8_to_linear8;
		input [7:0] v;
		begin
			case (v)
				8'h00: srgb8_to_linear8 = 8'h00; 8'h01: srgb8_to_linear8 = 8'h00;
				8'h02: srgb8_to_linear8 = 8'h00; 8'h03: srgb8_to_linear8 = 8'h00;
				8'h04: srgb8_to_linear8 = 8'h01; 8'h05: srgb8_to_linear8 = 8'h01;
				8'h06: srgb8_to_linear8 = 8'h01; 8'h07: srgb8_to_linear8 = 8'h01;
				8'h08: srgb8_to_linear8 = 8'h01; 8'h09: srgb8_to_linear8 = 8'h01;
				8'h0a: srgb8_to_linear8 = 8'h01; 8'h0b: srgb8_to_linear8 = 8'h01;
				8'h0c: srgb8_to_linear8 = 8'h01; 8'h0d: srgb8_to_linear8 = 8'h01;
				8'h0e: srgb8_to_linear8 = 8'h01; 8'h0f: srgb8_to_linear8 = 8'h01;
				8'h10: srgb8_to_linear8 = 8'h01; 8'h11: srgb8_to_linear8 = 8'h01;
				8'h12: srgb8_to_linear8 = 8'h01; 8'h13: srgb8_to_linear8 = 8'h01;
				8'h14: srgb8_to_linear8 = 8'h02; 8'h15: srgb8_to_linear8 = 8'h02;
				8'h16: srgb8_to_linear8 = 8'h02; 8'h17: srgb8_to_linear8 = 8'h02;
				8'h18: srgb8_to_linear8 = 8'h02; 8'h19: srgb8_to_linear8 = 8'h02;
				8'h1a: srgb8_to_linear8 = 8'h03; 8'h1b: srgb8_to_linear8 = 8'h03;
				8'h1c: srgb8_to_linear8 = 8'h03; 8'h1d: srgb8_to_linear8 = 8'h03;
				8'h1e: srgb8_to_linear8 = 8'h04; 8'h1f: srgb8_to_linear8 = 8'h04;
				8'h20: srgb8_to_linear8 = 8'h04; 8'h21: srgb8_to_linear8 = 8'h04;
				8'h22: srgb8_to_linear8 = 8'h04; 8'h23: srgb8_to_linear8 = 8'h04;
				8'h24: srgb8_to_linear8 = 8'h05; 8'h25: srgb8_to_linear8 = 8'h05;
				8'h26: srgb8_to_linear8 = 8'h05; 8'h27: srgb8_to_linear8 = 8'h05;
				8'h28: srgb8_to_linear8 = 8'h05; 8'h29: srgb8_to_linear8 = 8'h05;
				8'h2a: srgb8_to_linear8 = 8'h06; 8'h2b: srgb8_to_linear8 = 8'h06;
				8'h2c: srgb8_to_linear8 = 8'h07; 8'h2d: srgb8_to_linear8 = 8'h07;
				8'h2e: srgb8_to_linear8 = 8'h07; 8'h2f: srgb8_to_linear8 = 8'h08;
				8'h30: srgb8_to_linear8 = 8'h08; 8'h31: srgb8_to_linear8 = 8'h08;
				8'h32: srgb8_to_linear8 = 8'h09; 8'h33: srgb8_to_linear8 = 8'h09;
				8'h34: srgb8_to_linear8 = 8'h09; 8'h35: srgb8_to_linear8 = 8'h09;
				8'h36: srgb8_to_linear8 = 8'h0a; 8'h37: srgb8_to_linear8 = 8'h0a;
				8'h38: srgb8_to_linear8 = 8'h0a; 8'h39: srgb8_to_linear8 = 8'h0a;
				8'h3a: srgb8_to_linear8 = 8'h0b; 8'h3b: srgb8_to_linear8 = 8'h0b;
				8'h3c: srgb8_to_linear8 = 8'h0c; 8'h3d: srgb8_to_linear8 = 8'h0c;
				8'h3e: srgb8_to_linear8 = 8'h0c; 8'h3f: srgb8_to_linear8 = 8'h0d;
				8'h40: srgb8_to_linear8 = 8'h0d; 8'h41: srgb8_to_linear8 = 8'h0e;
				8'h42: srgb8_to_linear8 = 8'h0e; 8'h43: srgb8_to_linear8 = 8'h0f;
				8'h44: srgb8_to_linear8 = 8'h0f; 8'h45: srgb8_to_linear8 = 8'h10;
				8'h46: srgb8_to_linear8 = 8'h10; 8'h47: srgb8_to_linear8 = 8'h11;
				8'h48: srgb8_to_linear8 = 8'h11; 8'h49: srgb8_to_linear8 = 8'h11;
				8'h4a: srgb8_to_linear8 = 8'h12; 8'h4b: srgb8_to_linear8 = 8'h12;
				8'h4c: srgb8_to_linear8 = 8'h13; 8'h4d: srgb8_to_linear8 = 8'h13;
				8'h4e: srgb8_to_linear8 = 8'h13; 8'h4f: srgb8_to_linear8 = 8'h14;
				8'h50: srgb8_to_linear8 = 8'h14; 8'h51: srgb8_to_linear8 = 8'h15;
				8'h52: srgb8_to_linear8 = 8'h15; 8'h53: srgb8_to_linear8 = 8'h16;
				8'h54: srgb8_to_linear8 = 8'h17; 8'h55: srgb8_to_linear8 = 8'h17;
				8'h56: srgb8_to_linear8 = 8'h18; 8'h57: srgb8_to_linear8 = 8'h18;
				8'h58: srgb8_to_linear8 = 8'h19; 8'h59: srgb8_to_linear8 = 8'h1a;
				8'h5a: srgb8_to_linear8 = 8'h1a; 8'h5b: srgb8_to_linear8 = 8'h1b;
				8'h5c: srgb8_to_linear8 = 8'h1c; 8'h5d: srgb8_to_linear8 = 8'h1c;
				8'h5e: srgb8_to_linear8 = 8'h1d; 8'h5f: srgb8_to_linear8 = 8'h1d;
				8'h60: srgb8_to_linear8 = 8'h1e; 8'h61: srgb8_to_linear8 = 8'h1f;
				8'h62: srgb8_to_linear8 = 8'h1f; 8'h63: srgb8_to_linear8 = 8'h20;
				8'h64: srgb8_to_linear8 = 8'h21; 8'h65: srgb8_to_linear8 = 8'h21;
				8'h66: srgb8_to_linear8 = 8'h22; 8'h67: srgb8_to_linear8 = 8'h22;
				8'h68: srgb8_to_linear8 = 8'h23; 8'h69: srgb8_to_linear8 = 8'h24;
				8'h6a: srgb8_to_linear8 = 8'h25; 8'h6b: srgb8_to_linear8 = 8'h25;
				8'h6c: srgb8_to_linear8 = 8'h26; 8'h6d: srgb8_to_linear8 = 8'h27;
				8'h6e: srgb8_to_linear8 = 8'h28; 8'h6f: srgb8_to_linear8 = 8'h28;
				8'h70: srgb8_to_linear8 = 8'h29; 8'h71: srgb8_to_linear8 = 8'h2a;
				8'h72: srgb8_to_linear8 = 8'h2b; 8'h73: srgb8_to_linear8 = 8'h2c;
				8'h74: srgb8_to_linear8 = 8'h2d; 8'h75: srgb8_to_linear8 = 8'h2d;
				8'h76: srgb8_to_linear8 = 8'h2e; 8'h77: srgb8_to_linear8 = 8'h2f;
				8'h78: srgb8_to_linear8 = 8'h30; 8'h79: srgb8_to_linear8 = 8'h31;
				8'h7a: srgb8_to_linear8 = 8'h32; 8'h7b: srgb8_to_linear8 = 8'h33;
				8'h7c: srgb8_to_linear8 = 8'h34; 8'h7d: srgb8_to_linear8 = 8'h34;
				8'h7e: srgb8_to_linear8 = 8'h35; 8'h7f: srgb8_to_linear8 = 8'h36;
				8'h80: srgb8_to_linear8 = 8'h37; 8'h81: srgb8_to_linear8 = 8'h38;
				8'h82: srgb8_to_linear8 = 8'h39; 8'h83: srgb8_to_linear8 = 8'h3a;
				8'h84: srgb8_to_linear8 = 8'h3b; 8'h85: srgb8_to_linear8 = 8'h3c;
				8'h86: srgb8_to_linear8 = 8'h3d; 8'h87: srgb8_to_linear8 = 8'h3e;
				8'h88: srgb8_to_linear8 = 8'h3f; 8'h89: srgb8_to_linear8 = 8'h40;
				8'h8a: srgb8_to_linear8 = 8'h41; 8'h8b: srgb8_to_linear8 = 8'h42;
				8'h8c: srgb8_to_linear8 = 8'h43; 8'h8d: srgb8_to_linear8 = 8'h44;
				8'h8e: srgb8_to_linear8 = 8'h45; 8'h8f: srgb8_to_linear8 = 8'h46;
				8'h90: srgb8_to_linear8 = 8'h47; 8'h91: srgb8_to_linear8 = 8'h48;
				8'h92: srgb8_to_linear8 = 8'h49; 8'h93: srgb8_to_linear8 = 8'h4a;
				8'h94: srgb8_to_linear8 = 8'h4c; 8'h95: srgb8_to_linear8 = 8'h4d;
				8'h96: srgb8_to_linear8 = 8'h4e; 8'h97: srgb8_to_linear8 = 8'h4f;
				8'h98: srgb8_to_linear8 = 8'h50; 8'h99: srgb8_to_linear8 = 8'h51;
				8'h9a: srgb8_to_linear8 = 8'h53; 8'h9b: srgb8_to_linear8 = 8'h54;
				8'h9c: srgb8_to_linear8 = 8'h55; 8'h9d: srgb8_to_linear8 = 8'h56;
				8'h9e: srgb8_to_linear8 = 8'h58; 8'h9f: srgb8_to_linear8 = 8'h59;
				8'ha0: srgb8_to_linear8 = 8'h5a; 8'ha1: srgb8_to_linear8 = 8'h5b;
				8'ha2: srgb8_to_linear8 = 8'h5d; 8'ha3: srgb8_to_linear8 = 8'h5e;
				8'ha4: srgb8_to_linear8 = 8'h5f; 8'ha5: srgb8_to_linear8 = 8'h60;
				8'ha6: srgb8_to_linear8 = 8'h62; 8'ha7: srgb8_to_linear8 = 8'h63;
				8'ha8: srgb8_to_linear8 = 8'h64; 8'ha9: srgb8_to_linear8 = 8'h65;
				8'haa: srgb8_to_linear8 = 8'h67; 8'hab: srgb8_to_linear8 = 8'h68;
				8'hac: srgb8_to_linear8 = 8'h6a; 8'had: srgb8_to_linear8 = 8'h6b;
				8'hae: srgb8_to_linear8 = 8'h6c; 8'haf: srgb8_to_linear8 = 8'h6e;
				8'hb0: srgb8_to_linear8 = 8'h6f; 8'hb1: srgb8_to_linear8 = 8'h70;
				8'hb2: srgb8_to_linear8 = 8'h72; 8'hb3: srgb8_to_linear8 = 8'h73;
				8'hb4: srgb8_to_linear8 = 8'h75; 8'hb5: srgb8_to_linear8 = 8'h76;
				8'hb6: srgb8_to_linear8 = 8'h77; 8'hb7: srgb8_to_linear8 = 8'h79;
				8'hb8: srgb8_to_linear8 = 8'h7a; 8'hb9: srgb8_to_linear8 = 8'h7c;
				8'hba: srgb8_to_linear8 = 8'h7d; 8'hbb: srgb8_to_linear8 = 8'h7f;
				8'hbc: srgb8_to_linear8 = 8'h80; 8'hbd: srgb8_to_linear8 = 8'h82;
				8'hbe: srgb8_to_linear8 = 8'h83; 8'hbf: srgb8_to_linear8 = 8'h85;
				8'hc0: srgb8_to_linear8 = 8'h86; 8'hc1: srgb8_to_linear8 = 8'h88;
				8'hc2: srgb8_to_linear8 = 8'h89; 8'hc3: srgb8_to_linear8 = 8'h8b;
				8'hc4: srgb8_to_linear8 = 8'h8d; 8'hc5: srgb8_to_linear8 = 8'h8e;
				8'hc6: srgb8_to_linear8 = 8'h90; 8'hc7: srgb8_to_linear8 = 8'h91;
				8'hc8: srgb8_to_linear8 = 8'h93; 8'hc9: srgb8_to_linear8 = 8'h95;
				8'hca: srgb8_to_linear8 = 8'h97; 8'hcb: srgb8_to_linear8 = 8'h98;
				8'hcc: srgb8_to_linear8 = 8'h9a; 8'hcd: srgb8_to_linear8 = 8'h9c;
				8'hce: srgb8_to_linear8 = 8'h9e; 8'hcf: srgb8_to_linear8 = 8'h9f;
				8'hd0: srgb8_to_linear8 = 8'ha1; 8'hd1: srgb8_to_linear8 = 8'ha3;
				8'hd2: srgb8_to_linear8 = 8'ha5; 8'hd3: srgb8_to_linear8 = 8'ha6;
				8'hd4: srgb8_to_linear8 = 8'ha8; 8'hd5: srgb8_to_linear8 = 8'haa;
				8'hd6: srgb8_to_linear8 = 8'hac; 8'hd7: srgb8_to_linear8 = 8'had;
				8'hd8: srgb8_to_linear8 = 8'haf; 8'hd9: srgb8_to_linear8 = 8'hb1;
				8'hda: srgb8_to_linear8 = 8'hb3; 8'hdb: srgb8_to_linear8 = 8'hb5;
				8'hdc: srgb8_to_linear8 = 8'hb7; 8'hdd: srgb8_to_linear8 = 8'hb8;
				8'hde: srgb8_to_linear8 = 8'hba; 8'hdf: srgb8_to_linear8 = 8'hbc;
				8'he0: srgb8_to_linear8 = 8'hbe; 8'he1: srgb8_to_linear8 = 8'hc0;
				8'he2: srgb8_to_linear8 = 8'hc2; 8'he3: srgb8_to_linear8 = 8'hc4;
				8'he4: srgb8_to_linear8 = 8'hc6; 8'he5: srgb8_to_linear8 = 8'hc8;
				8'he6: srgb8_to_linear8 = 8'hca; 8'he7: srgb8_to_linear8 = 8'hcc;
				8'he8: srgb8_to_linear8 = 8'hce; 8'he9: srgb8_to_linear8 = 8'hd0;
				8'hea: srgb8_to_linear8 = 8'hd2; 8'heb: srgb8_to_linear8 = 8'hd4;
				8'hec: srgb8_to_linear8 = 8'hd6; 8'hed: srgb8_to_linear8 = 8'hd8;
				8'hee: srgb8_to_linear8 = 8'hda; 8'hef: srgb8_to_linear8 = 8'hdc;
				8'hf0: srgb8_to_linear8 = 8'hde; 8'hf1: srgb8_to_linear8 = 8'he0;
				8'hf2: srgb8_to_linear8 = 8'he2; 8'hf3: srgb8_to_linear8 = 8'he4;
				8'hf4: srgb8_to_linear8 = 8'he7; 8'hf5: srgb8_to_linear8 = 8'he9;
				8'hf6: srgb8_to_linear8 = 8'heb; 8'hf7: srgb8_to_linear8 = 8'hed;
				8'hf8: srgb8_to_linear8 = 8'hef; 8'hf9: srgb8_to_linear8 = 8'hf1;
				8'hfa: srgb8_to_linear8 = 8'hf4; 8'hfb: srgb8_to_linear8 = 8'hf6;
				8'hfc: srgb8_to_linear8 = 8'hf8; 8'hfd: srgb8_to_linear8 = 8'hfa;
				8'hfe: srgb8_to_linear8 = 8'hfd; 8'hff: srgb8_to_linear8 = 8'hff;
			endcase
		end
	endfunction
	/* ========================================================================
	 * Pipeline & Skid Buffer Registers
	 * ======================================================================== */

	reg          p1_inputs_vld_q;
	reg          p1_send_rsp_q;
	reg    [1:0] p1_rsp_warp_q;
	reg          p1_rsp_fault_q;
	reg          p1_use_const_rgba_q;
	reg  [127:0] p1_const_rgba_q;
	reg          p1_is_int_q;
	reg    [7:0] p1_fmt_q;
	reg   [31:0] p1_word_q;

	reg          p2_inputs_vld_q;
	reg          p2_send_rsp_q;
	reg    [1:0] p2_rsp_warp_q;
	reg          p2_rsp_fault_q;
	reg          p2_use_const_rgba_q;
	reg  [127:0] p2_const_rgba_q;
	reg          p2_is_int_q;
	reg    [7:0] p2_r8_q;
	reg    [7:0] p2_g8_q;
	reg    [7:0] p2_b8_q;
	reg    [7:0] p2_a8_q;

	reg          ctrl_not_latched_q;
	reg          abort_not_latched_q;
	reg          req_not_latched_q;
	reg          desc_not_latched_q;
	reg          mul_rsp_not_latched_q;
	reg          cache_rsp_not_latched_q;
	reg          amb_rsp_not_latched_q;

	reg   [51:0] ctrl_dat_q;
	reg          ctrl_vld_q;
	reg   [51:0] ctrl_skid_dat_q;
	reg          ctrl_skid_vld_q;

	reg          abort_dat_q;
	reg          abort_vld_q;
	reg          abort_skid_dat_q;
	reg          abort_skid_vld_q;

	reg  [438:0] req_dat_q;
	reg          req_vld_q;
	reg  [438:0] req_skid_dat_q;
	reg          req_skid_vld_q;

	reg   [81:0] desc_dat_q;
	reg          desc_vld_q;
	reg   [81:0] desc_skid_dat_q;
	reg          desc_skid_vld_q;

	reg   [31:0] mul_rsp_dat_q;
	reg          mul_rsp_vld_q;
	reg   [31:0] mul_rsp_skid_dat_q;
	reg          mul_rsp_skid_vld_q;

	reg  [511:0] cache_rsp_dat_q;
	reg          cache_rsp_vld_q;
	reg  [511:0] cache_rsp_skid_dat_q;
	reg          cache_rsp_skid_vld_q;

	reg  [522:0] amb_rsp_dat_q;
	reg          amb_rsp_vld_q;
	reg  [522:0] amb_rsp_skid_dat_q;
	reg          amb_rsp_skid_vld_q;

	reg   [31:0] mul_req_dat_q;
	reg          mul_req_vld_q;
	reg   [31:0] mul_req_skid_dat_q;
	reg          mul_req_skid_vld_q;
	reg          mul_req_already_done_q;

	reg  [517:0] cache_req_dat_q;
	reg          cache_req_vld_q;
	reg  [517:0] cache_req_skid_dat_q;
	reg          cache_req_skid_vld_q;
	reg          cache_req_already_done_q;

	reg  [619:0] amb_req_dat_q;
	reg          amb_req_vld_q;
	reg  [619:0] amb_req_skid_dat_q;
	reg          amb_req_skid_vld_q;
	reg          amb_req_already_done_q;

	reg  [514:0] rsp_dat_q;
	reg          rsp_vld_q;
	reg  [514:0] rsp_skid_dat_q;
	reg          rsp_skid_vld_q;

	/* ========================================================================
	 * Architectural FSM State Registers
	 * ======================================================================== */

	reg    [2:0] fsm_q;
	reg    [1:0] req_warp_q;
	reg   [31:0] req_u0_q;
	reg   [31:0] req_v0_q;
	reg    [3:0] req_op_q;
	reg   [39:0] desc_base_addr_q;
	reg   [15:0] desc_width_q;
	reg   [15:0] desc_height_q;
	reg    [7:0] desc_fmt_q;
	reg          desc_is_null_q;
	reg          desc_is_int_fmt_q;
	reg          has_req_q;
	reg          has_desc_q;
	reg          checking_size_q;
	reg   [39:0] texel_pa_q;
	reg   [31:0] l1_valid_q;
	reg   [33:0] l1_tags_q [0:31];
	reg          pending_mul_q;
	reg          pending_cache_q;
	reg          pending_amb_q;

	reg    [2:0] fsm_d;
	reg    [1:0] req_warp_d;
	reg   [31:0] req_u0_d;
	reg   [31:0] req_v0_d;
	reg    [3:0] req_op_d;
	reg   [39:0] desc_base_addr_d;
	reg   [15:0] desc_width_d;
	reg   [15:0] desc_height_d;
	reg    [7:0] desc_fmt_d;
	reg          desc_is_null_d;
	reg          desc_is_int_fmt_d;
	reg          has_req_d;
	reg          has_desc_d;
	reg          checking_size_d;
	reg   [39:0] texel_pa_d;
	reg   [31:0] l1_valid_d;
	reg          l1_tag_wr_en;
	reg   [33:0] l1_tag_wr_val;
	reg          l1_tags_clr;
	reg          pending_mul_d;
	reg          pending_cache_d;
	reg          pending_amb_d;

	/* ========================================================================
	 * Combinational Pipeline & Skid Control
	 * ======================================================================== */

	reg          p0_send_rsp;
	reg    [1:0] p0_rsp_warp;
	reg          p0_rsp_fault;
	reg          p0_use_const_rgba;
	reg  [127:0] p0_const_rgba;
	reg          mul_req_fire;
	reg          cache_req_fire;
	reg          cache_req_write;
	reg  [511:0] cache_req_wdata;
	reg          amb_req_fire;

	wire         p2_stage_done;
	wire         p1_stage_done;
	wire         p0_stage_done;

	/* Channel valid/select after 1-deep input skid buffers */
	wire         ctrl_vld_or      = ctrl_vld_q | ctrl_skid_vld_q;
	wire  [51:0] ctrl_select      = ctrl_skid_vld_q ? ctrl_skid_dat_q : ctrl_dat_q;
	wire         ctrl_v           = ctrl_vld_or & ctrl_not_latched_q;
	wire         ctrl_core_rst_n  = ctrl_v ? ctrl_select[0] : 1'b0;

	wire         abort_vld_or     = abort_vld_q | abort_skid_vld_q;
	wire         abort_select     = abort_skid_vld_q ? abort_skid_dat_q : abort_dat_q;
	wire         abort_v          = abort_vld_or & abort_not_latched_q;
	wire         abort_flag       = abort_v ? abort_select : 1'b0;

	wire         reset_ctrl       = ctrl_v & ~ctrl_core_rst_n;
	wire         abort_active     = abort_v & abort_flag;

	wire         req_vld_or       = req_vld_q | req_skid_vld_q;
	wire [438:0] req_select       = req_skid_vld_q ? req_skid_dat_q : req_dat_q;
	wire         req_want_recv    = ~reset_ctrl & ~abort_active & (fsm_q == ST_IDLE) & ~has_req_q;
	wire         req_pop_en       = req_want_recv & req_not_latched_q;
	wire         req_v            = req_pop_en & req_vld_or;

	wire         desc_vld_or      = desc_vld_q | desc_skid_vld_q;
	wire  [81:0] desc_select      = desc_skid_vld_q ? desc_skid_dat_q : desc_dat_q;
	wire         desc_want_recv   = ~reset_ctrl & ~abort_active & (fsm_q == ST_IDLE) & ~has_desc_q;
	wire         desc_pop_en      = desc_want_recv & desc_not_latched_q;
	wire         desc_v           = desc_pop_en & desc_vld_or;

	wire         mul_rsp_vld_or   = mul_rsp_vld_q | mul_rsp_skid_vld_q;
	wire  [31:0] mul_rsp_select   = mul_rsp_skid_vld_q ? mul_rsp_skid_dat_q : mul_rsp_dat_q;
	wire         mul_rsp_v        = mul_rsp_vld_or & mul_rsp_not_latched_q;
	wire  [31:0] mul_res          = mul_rsp_v ? mul_rsp_select : 32'd0;

	wire         cache_rsp_vld_or = cache_rsp_vld_q | cache_rsp_skid_vld_q;
	wire [511:0] cache_rsp_select = cache_rsp_skid_vld_q ? cache_rsp_skid_dat_q : cache_rsp_dat_q;
	wire         cache_rsp_v      = cache_rsp_vld_or & cache_rsp_not_latched_q;
	wire [511:0] cache_line_in    = cache_rsp_v ? cache_rsp_select : 512'd0;

	wire         amb_rsp_vld_or   = amb_rsp_vld_q | amb_rsp_skid_vld_q;
	wire [522:0] amb_rsp_select   = amb_rsp_skid_vld_q ? amb_rsp_skid_dat_q : amb_rsp_dat_q;
	wire         amb_rsp_v        = amb_rsp_vld_or & amb_rsp_not_latched_q;
	wire [522:0] amb_rsp_in       = amb_rsp_v ? amb_rsp_select : 523'd0;
	wire [511:0] amb_rsp_rdata    = amb_rsp_in[513:2];
	wire         amb_rsp_error    = amb_rsp_in[1];

	/* Input skid handshake */
	wire         ctrl_to_rdy      = p0_stage_done & ctrl_not_latched_q;
	wire         abort_to_rdy     = p0_stage_done & abort_not_latched_q;
	wire         req_to_rdy       = p0_stage_done & req_pop_en;
	wire         desc_to_rdy      = p0_stage_done & desc_pop_en;
	wire         mul_rsp_to_rdy   = p0_stage_done & mul_rsp_not_latched_q;
	wire         cache_rsp_to_rdy = p0_stage_done & cache_rsp_not_latched_q;
	wire         amb_rsp_to_rdy   = p0_stage_done & amb_rsp_not_latched_q;

	wire         ctrl_from_skid_rdy      = ~ctrl_skid_vld_q;
	wire         ctrl_flop_rdy           = ctrl_from_skid_rdy | ~ctrl_vld_q;
	wire         ctrl_load_en            = _ctrl_r_vld & ctrl_flop_rdy;
	wire         ctrl_skid_data_load_en  = ctrl_vld_q & ctrl_from_skid_rdy & ~ctrl_to_rdy;
	wire         ctrl_skid_vld_load_en   = ctrl_skid_data_load_en | (ctrl_skid_vld_q & ctrl_to_rdy);
	wire         ctrl_not_latched_en     = ~ctrl_vld_or | p0_stage_done;

	wire         abort_from_skid_rdy     = ~abort_skid_vld_q;
	wire         abort_flop_rdy          = abort_from_skid_rdy | ~abort_vld_q;
	wire         abort_load_en           = _abort_r_vld & abort_flop_rdy;
	wire         abort_skid_data_load_en = abort_vld_q & abort_from_skid_rdy & ~abort_to_rdy;
	wire         abort_skid_vld_load_en  = abort_skid_data_load_en | (abort_skid_vld_q & abort_to_rdy);
	wire         abort_not_latched_en    = ~abort_vld_or | p0_stage_done;

	wire         req_from_skid_rdy       = ~req_skid_vld_q;
	wire         req_flop_rdy            = req_from_skid_rdy | ~req_vld_q;
	wire         req_load_en             = _req_r_vld & req_flop_rdy;
	wire         req_skid_data_load_en   = req_vld_q & req_from_skid_rdy & ~req_to_rdy;
	wire         req_skid_vld_load_en    = req_skid_data_load_en | (req_skid_vld_q & req_to_rdy);
	wire         req_not_latched_en      = (~req_vld_or & req_want_recv) | p0_stage_done;

	wire         desc_from_skid_rdy      = ~desc_skid_vld_q;
	wire         desc_flop_rdy           = desc_from_skid_rdy | ~desc_vld_q;
	wire         desc_load_en            = _desc_r_vld & desc_flop_rdy;
	wire         desc_skid_data_load_en  = desc_vld_q & desc_from_skid_rdy & ~desc_to_rdy;
	wire         desc_skid_vld_load_en   = desc_skid_data_load_en | (desc_skid_vld_q & desc_to_rdy);
	wire         desc_not_latched_en     = (~desc_vld_or & desc_want_recv) | p0_stage_done;

	wire         mul_rsp_from_skid_rdy     = ~mul_rsp_skid_vld_q;
	wire         mul_rsp_flop_rdy          = mul_rsp_from_skid_rdy | ~mul_rsp_vld_q;
	wire         mul_rsp_load_en           = _mul_rsp_r_vld & mul_rsp_flop_rdy;
	wire         mul_rsp_skid_data_load_en = mul_rsp_vld_q & mul_rsp_from_skid_rdy & ~mul_rsp_to_rdy;
	wire         mul_rsp_skid_vld_load_en  = mul_rsp_skid_data_load_en | (mul_rsp_skid_vld_q & mul_rsp_to_rdy);
	wire         mul_rsp_not_latched_en    = ~mul_rsp_vld_or | p0_stage_done;

	wire         cache_rsp_from_skid_rdy     = ~cache_rsp_skid_vld_q;
	wire         cache_rsp_flop_rdy          = cache_rsp_from_skid_rdy | ~cache_rsp_vld_q;
	wire         cache_rsp_load_en           = _cache_rsp_r_vld & cache_rsp_flop_rdy;
	wire         cache_rsp_skid_data_load_en = cache_rsp_vld_q & cache_rsp_from_skid_rdy & ~cache_rsp_to_rdy;
	wire         cache_rsp_skid_vld_load_en  = cache_rsp_skid_data_load_en | (cache_rsp_skid_vld_q & cache_rsp_to_rdy);
	wire         cache_rsp_not_latched_en    = ~cache_rsp_vld_or | p0_stage_done;

	wire         amb_rsp_from_skid_rdy     = ~amb_rsp_skid_vld_q;
	wire         amb_rsp_flop_rdy          = amb_rsp_from_skid_rdy | ~amb_rsp_vld_q;
	wire         amb_rsp_load_en           = _amb_rsp_r_vld & amb_rsp_flop_rdy;
	wire         amb_rsp_skid_data_load_en = amb_rsp_vld_q & amb_rsp_from_skid_rdy & ~amb_rsp_to_rdy;
	wire         amb_rsp_skid_vld_load_en  = amb_rsp_skid_data_load_en | (amb_rsp_skid_vld_q & amb_rsp_to_rdy);
	wire         amb_rsp_not_latched_en    = ~amb_rsp_vld_or | p0_stage_done;

	/* Output skid handshake */
	wire         mul_req_from_skid_rdy     = ~mul_req_skid_vld_q;
	wire         mul_req_flop_rdy          = mul_req_from_skid_rdy | ~mul_req_vld_q;
	wire         mul_req_vld_buf           = mul_req_fire & ~mul_req_already_done_q;
	wire         mul_req_load_en           = mul_req_vld_buf & mul_req_flop_rdy;
	wire         mul_req_skid_data_load_en = mul_req_vld_q & mul_req_from_skid_rdy & ~_mul_req_s_rdy;
	wire         mul_req_skid_vld_load_en  = mul_req_skid_data_load_en | (mul_req_skid_vld_q & _mul_req_s_rdy);
	wire         mul_req_done_this_cycle   = mul_req_fire & p0_stage_done;
	wire         mul_req_already_done_en   = mul_req_load_en | mul_req_done_this_cycle;

	wire         cache_req_from_skid_rdy     = ~cache_req_skid_vld_q;
	wire         cache_req_flop_rdy          = cache_req_from_skid_rdy | ~cache_req_vld_q;
	wire         cache_req_vld_buf           = cache_req_fire & ~cache_req_already_done_q;
	wire         cache_req_load_en           = cache_req_vld_buf & cache_req_flop_rdy;
	wire         cache_req_skid_data_load_en = cache_req_vld_q & cache_req_from_skid_rdy & ~_cache_req_s_rdy;
	wire         cache_req_skid_vld_load_en  = cache_req_skid_data_load_en | (cache_req_skid_vld_q & _cache_req_s_rdy);
	wire         cache_req_done_this_cycle   = cache_req_fire & p0_stage_done;
	wire         cache_req_already_done_en   = cache_req_load_en | cache_req_done_this_cycle;

	wire         amb_req_from_skid_rdy     = ~amb_req_skid_vld_q;
	wire         amb_req_flop_rdy          = amb_req_from_skid_rdy | ~amb_req_vld_q;
	wire         amb_req_vld_buf           = amb_req_fire & ~amb_req_already_done_q;
	wire         amb_req_load_en           = amb_req_vld_buf & amb_req_flop_rdy;
	wire         amb_req_skid_data_load_en = amb_req_vld_q & amb_req_from_skid_rdy & ~_amb_req_s_rdy;
	wire         amb_req_skid_vld_load_en  = amb_req_skid_data_load_en | (amb_req_skid_vld_q & _amb_req_s_rdy);
	wire         amb_req_done_this_cycle   = amb_req_fire & p0_stage_done;
	wire         amb_req_already_done_en   = amb_req_load_en | amb_req_done_this_cycle;

	wire         rsp_from_skid_rdy         = ~rsp_skid_vld_q;
	wire         rsp_flop_rdy              = rsp_from_skid_rdy | ~rsp_vld_q;
	wire         rsp_vld_buf               = p2_inputs_vld_q & p2_send_rsp_q;
	wire         rsp_load_en               = rsp_vld_buf & rsp_flop_rdy;
	wire         rsp_skid_data_load_en     = rsp_vld_q & rsp_from_skid_rdy & ~_rsp_s_rdy;
	wire         rsp_skid_vld_load_en      = rsp_skid_data_load_en | (rsp_skid_vld_q & _rsp_s_rdy);

	wire         active_outputs_ready_2    = rsp_flop_rdy | ~p2_send_rsp_q;
	assign        p2_stage_done             = p2_inputs_vld_q & active_outputs_ready_2;
	wire         stage_outputs_ready_1     = ~p2_inputs_vld_q | p2_stage_done;
	assign        p1_stage_done             = p1_inputs_vld_q & stage_outputs_ready_1;
	wire         stage_outputs_ready_0     = ~p1_inputs_vld_q | p1_stage_done;
	wire         active_outputs_ready_0    =
		(amb_req_flop_rdy | amb_req_already_done_q | ~amb_req_fire) &
		(cache_req_flop_rdy | cache_req_already_done_q | ~cache_req_fire) &
		(mul_req_flop_rdy | mul_req_already_done_q | ~mul_req_fire);
	assign        p0_stage_done             = stage_outputs_ready_0 & active_outputs_ready_0;

	/* ========================================================================
	 * Datapath Helpers (Hardware Arith/Shift Units)
	 * ======================================================================== */

	reg    [2:0] bpp_log2;
	always @(*) begin
		case (desc_fmt_q)
			FMT_R8_UNORM:           bpp_log2 = 3'd0;
			FMT_R8G8_UNORM:         bpp_log2 = 3'd1;
			FMT_R16G16B16A16_FLOAT: bpp_log2 = 3'd3;
			FMT_R32G32B32A32_FLOAT: bpp_log2 = 3'd4;
			default:                bpp_log2 = 3'd2;
		endcase
	end

	wire   [4:0] cache_idx   = texel_pa_q[10:6];
	wire  [33:0] cache_tag   = texel_pa_q[39:6];
	wire  [33:0] cur_l1_tag  = l1_tags_q[cache_idx];

	wire  [35:0] total_bytes;
	wire  [31:0] texel_idx;
	wire  [35:0] texel_byte_off;
	wire  [39:0] texel_pa_next;
	wire  [31:0] l1_valid_shifted;
	wire  [31:0] l1_valid_mask;
	wire [511:0] p0_line_src = (fsm_q == ST_L1_RSP) ? cache_line_in : amb_rsp_rdata;
	wire [511:0] line_shifted;

	hw_shift #(.W(36), .SW(3), .DIR(2)) u_total_bytes_shl (
		.a({4'd0, mul_res}), .amt(bpp_log2), .left(1'b1), .arith(1'b0), .y(total_bytes)
	);

	/* verilator lint_off PINCONNECTEMPTY */
	hw_add #(.W(32)) u_texel_idx_add (
		.a(mul_res), .b({16'd0, req_u0_q[15:0]}), .ci(1'b0), .s(texel_idx), .co()
	);
	/* verilator lint_on PINCONNECTEMPTY */

	hw_shift #(.W(36), .SW(3), .DIR(2)) u_texel_byte_shl (
		.a({4'd0, texel_idx}), .amt(bpp_log2), .left(1'b1), .arith(1'b0), .y(texel_byte_off)
	);

	/* verilator lint_off PINCONNECTEMPTY */
	hw_add #(.W(40)) u_texel_pa_add (
		.a(desc_base_addr_q), .b({4'd0, texel_byte_off}), .ci(1'b0), .s(texel_pa_next), .co()
	);
	/* verilator lint_on PINCONNECTEMPTY */

	hw_shift #(.W(32), .SW(5), .DIR(1)) u_l1_valid_shr (
		.a(l1_valid_q), .amt(cache_idx), .left(1'b0), .arith(1'b0), .y(l1_valid_shifted)
	);

	hw_shift #(.W(32), .SW(5), .DIR(2)) u_l1_valid_set_shl (
		.a(32'd1), .amt(cache_idx), .left(1'b1), .arith(1'b0), .y(l1_valid_mask)
	);

	hw_shift #(.W(512), .SW(9), .DIR(1)) u_texel_word_shr (
		.a(p0_line_src), .amt({texel_pa_q[5:0], 3'b000}), .left(1'b0), .arith(1'b0), .y(line_shifted)
	);

	/* Stage p0 word extract */
	wire  [31:0] p0_word    = line_shifted[31:0];

	/* Stage p1 pixel unpack & sRGB8->Linear8 */
	wire   [7:0] p1_c0      = p1_word_q[7:0];
	wire   [7:0] p1_c1      = p1_word_q[15:8];
	wire   [7:0] p1_c2      = p1_word_q[23:16];
	wire   [7:0] p1_c3      = p1_word_q[31:24];
	wire         p1_is_bgra = (p1_fmt_q == FMT_B8G8R8A8_UNORM) ||
	                          (p1_fmt_q == FMT_B8G8R8A8_SRGB);
	wire         p1_is_rg   = (p1_fmt_q == FMT_R8_UNORM) || (p1_fmt_q == FMT_R8G8_UNORM);
	wire         p1_is_srgb = (p1_fmt_q == FMT_R8G8B8A8_SRGB) ||
	                          (p1_fmt_q == FMT_B8G8R8A8_SRGB);

	wire   [7:0] p1_px_r    = p1_is_bgra ? p1_c2 : p1_c0;
	wire   [7:0] p1_px_g    = (p1_fmt_q == FMT_R8_UNORM) ? 8'h00 : p1_c1;
	wire   [7:0] p1_px_b    = p1_is_rg ? 8'h00 : (p1_is_bgra ? p1_c0 : p1_c2);
	wire   [7:0] p1_px_a    = p1_is_rg ? 8'hFF : p1_c3;

	wire   [7:0] p1_r8      = (p1_is_srgb && !p1_is_int_q) ? srgb8_to_linear8(p1_px_r) : p1_px_r;
	wire   [7:0] p1_g8      = (p1_is_srgb && !p1_is_int_q) ? srgb8_to_linear8(p1_px_g) : p1_px_g;
	wire   [7:0] p1_b8      = (p1_is_srgb && !p1_is_int_q) ? srgb8_to_linear8(p1_px_b) : p1_px_b;
	wire   [7:0] p1_a8      = p1_px_a;

	/* ========================================================================
	 * Stage p0 FSM & Next-State Logic
	 * ======================================================================== */

	wire         next_pmul   = pending_mul_q & ~mul_rsp_v;
	wire         next_pcache = pending_cache_q & ~cache_rsp_v;
	wire         next_pamb   = pending_amb_q & ~amb_rsp_v;
	wire         any_pending = next_pmul | next_pcache | next_pamb;

	wire   [1:0] cur_req_warp     = has_req_q ? req_warp_q : req_select[438:437];
	wire   [3:0] cur_req_op       = has_req_q ? req_op_q   : req_select[3:0];
	wire  [15:0] cur_desc_width   = has_desc_q ? desc_width_q   : desc_select[41:26];
	wire  [15:0] cur_desc_height  = has_desc_q ? desc_height_q  : desc_select[25:10];
	wire         cur_desc_is_null = has_desc_q ? desc_is_null_q : desc_select[1];

	wire         req_ok           = has_req_q | req_v;
	wire         desc_ok          = has_desc_q | desc_v;
	wire         is_null_cur      = cur_desc_is_null |
	                                (cur_desc_width == 16'd0) |
	                                (cur_desc_height == 16'd0);
	wire         is_oversized     = total_bytes > 36'h1_0000_0000;
	wire         oob_u            = req_u0_q >= {16'd0, desc_width_q};
	wire         oob_v            = req_v0_q >= {16'd0, desc_height_q};
	wire         l1_hit           = l1_valid_shifted[0] & (cur_l1_tag == cache_tag);

	always @(*) begin
		fsm_d             = fsm_q;
		req_warp_d        = req_warp_q;
		req_u0_d          = req_u0_q;
		req_v0_d          = req_v0_q;
		req_op_d          = req_op_q;
		desc_base_addr_d  = desc_base_addr_q;
		desc_width_d      = desc_width_q;
		desc_height_d     = desc_height_q;
		desc_fmt_d        = desc_fmt_q;
		desc_is_null_d    = desc_is_null_q;
		desc_is_int_fmt_d = desc_is_int_fmt_q;
		has_req_d         = has_req_q;
		has_desc_d        = has_desc_q;
		checking_size_d   = checking_size_q;
		texel_pa_d        = texel_pa_q;
		l1_valid_d        = l1_valid_q;
		l1_tag_wr_en      = 1'b0;
		l1_tag_wr_val     = 34'd0;
		l1_tags_clr       = 1'b0;
		pending_mul_d     = pending_mul_q;
		pending_cache_d   = pending_cache_q;
		pending_amb_d     = pending_amb_q;

		p0_send_rsp       = 1'b0;
		p0_rsp_warp       = req_warp_q;
		p0_rsp_fault      = 1'b0;
		p0_use_const_rgba = 1'b1;
		p0_const_rgba     = 128'd0;

		mul_req_fire      = 1'b0;
		cache_req_fire    = 1'b0;
		cache_req_write   = 1'b0;
		cache_req_wdata   = 512'd0;
		amb_req_fire      = 1'b0;

		if (reset_ctrl) begin
			fsm_d             = ST_IDLE;
			req_warp_d        = 2'd0;
			req_u0_d          = 32'd0;
			req_v0_d          = 32'd0;
			req_op_d          = 4'd0;
			desc_base_addr_d  = 40'd0;
			desc_width_d      = 16'd0;
			desc_height_d     = 16'd0;
			desc_fmt_d        = 8'd0;
			desc_is_null_d    = 1'b0;
			desc_is_int_fmt_d = 1'b0;
			has_req_d         = 1'b0;
			has_desc_d        = 1'b0;
			checking_size_d   = 1'b0;
			texel_pa_d        = 40'd0;
			l1_valid_d        = 32'd0;
			l1_tags_clr       = 1'b1;
			pending_mul_d     = 1'b0;
			pending_cache_d   = 1'b0;
			pending_amb_d     = 1'b0;
		end else if (abort_active || (fsm_q == ST_ABORT_DRAIN)) begin
			fsm_d             = any_pending ? ST_ABORT_DRAIN : ST_IDLE;
			req_warp_d        = 2'd0;
			req_u0_d          = 32'd0;
			req_v0_d          = 32'd0;
			req_op_d          = 4'd0;
			desc_base_addr_d  = 40'd0;
			desc_width_d      = 16'd0;
			desc_height_d     = 16'd0;
			desc_fmt_d        = 8'd0;
			desc_is_null_d    = 1'b0;
			desc_is_int_fmt_d = 1'b0;
			has_req_d         = 1'b0;
			has_desc_d        = 1'b0;
			checking_size_d   = 1'b0;
			texel_pa_d        = 40'd0;
			pending_mul_d     = next_pmul;
			pending_cache_d   = next_pcache;
			pending_amb_d     = next_pamb;
		end else begin
			case (fsm_q)
				ST_IDLE: begin
					if (req_ok && desc_ok) begin
						if (is_null_cur) begin
							p0_send_rsp   = 1'b1;
							p0_rsp_warp   = cur_req_warp;
							p0_const_rgba = ((cur_req_op == TEX_OP_TEXQLOD) ||
							                 (cur_req_op == TEX_OP_TEXSZ)) ?
							                128'd0 : TEXEL_ZERO_ONE_F32;
							has_req_d     = 1'b0;
							has_desc_d    = 1'b0;
						end else if (cur_req_op == TEX_OP_TEXSZ) begin
							p0_send_rsp   = 1'b1;
							p0_rsp_warp   = cur_req_warp;
							p0_const_rgba = {96'd0, cur_desc_height, cur_desc_width};
							has_req_d     = 1'b0;
							has_desc_d    = 1'b0;
						end else if (cur_req_op == TEX_OP_TEXQLOD) begin
							p0_send_rsp   = 1'b1;
							p0_rsp_warp   = cur_req_warp;
							p0_const_rgba = 128'd0;
							has_req_d     = 1'b0;
							has_desc_d    = 1'b0;
						end else begin
							if (!has_req_q && req_v) begin
								req_warp_d = req_select[438:437];
								req_u0_d   = req_select[291:260];
								req_v0_d   = req_select[163:132];
								req_op_d   = req_select[3:0];
							end
							if (!has_desc_q && desc_v) begin
								desc_base_addr_d  = desc_select[81:42];
								desc_width_d      = desc_select[41:26];
								desc_height_d     = desc_select[25:10];
								desc_fmt_d        = desc_select[9:2];
								desc_is_null_d    = desc_select[1];
								desc_is_int_fmt_d = desc_select[0];
							end
							fsm_d           = ST_MUL_REQ;
							has_req_d       = 1'b0;
							has_desc_d      = 1'b0;
							checking_size_d = 1'b1;
						end
					end else begin
						if (!has_req_q && req_v) begin
							req_warp_d = req_select[438:437];
							req_u0_d   = req_select[291:260];
							req_v0_d   = req_select[163:132];
							req_op_d   = req_select[3:0];
						end
						if (!has_desc_q && desc_v) begin
							desc_base_addr_d  = desc_select[81:42];
							desc_width_d      = desc_select[41:26];
							desc_height_d     = desc_select[25:10];
							desc_fmt_d        = desc_select[9:2];
							desc_is_null_d    = desc_select[1];
							desc_is_int_fmt_d = desc_select[0];
						end
						has_req_d  = req_ok;
						has_desc_d = desc_ok;
					end
				end
				ST_MUL_REQ: begin
					mul_req_fire  = 1'b1;
					fsm_d         = ST_MUL_RSP;
					pending_mul_d = 1'b1;
				end
				ST_MUL_RSP: begin
					if (mul_rsp_v) begin
						pending_mul_d = 1'b0;
						if (checking_size_q) begin
							checking_size_d = 1'b0;
							if (is_oversized) begin
								p0_send_rsp   = 1'b1;
								p0_rsp_fault  = 1'b1;
								p0_const_rgba = 128'd0;
								fsm_d         = ST_IDLE;
							end else if (oob_u || oob_v) begin
								p0_send_rsp   = 1'b1;
								p0_const_rgba = (req_op_q == TEX_OP_TEXF) ?
								                (desc_is_int_fmt_q ? TEXEL_ZERO_ONE_U32 :
								                                     TEXEL_ZERO_ONE_F32) :
								                128'd0;
								fsm_d         = ST_IDLE;
							end else begin
								fsm_d = ST_MUL_REQ;
							end
						end else begin
							texel_pa_d = texel_pa_next;
							fsm_d      = ST_L1_REQ;
						end
					end
				end
				ST_L1_REQ: begin
					cache_req_fire  = 1'b1;
					cache_req_write = 1'b0;
					cache_req_wdata = 512'd0;
					fsm_d           = ST_L1_RSP;
					pending_cache_d = 1'b1;
				end
				ST_L1_RSP: begin
					if (cache_rsp_v) begin
						pending_cache_d = 1'b0;
						if (l1_hit) begin
							p0_send_rsp       = 1'b1;
							p0_use_const_rgba = 1'b0;
							fsm_d             = ST_IDLE;
						end else begin
							fsm_d = ST_AMB_REQ;
						end
					end
				end
				ST_AMB_REQ: begin
					amb_req_fire  = 1'b1;
					fsm_d         = ST_AMB_RSP;
					pending_amb_d = 1'b1;
				end
				default: begin
					/* ST_AMB_RSP */
					if (amb_rsp_v) begin
						pending_amb_d     = 1'b0;
						if (!amb_rsp_error) begin
							cache_req_fire  = 1'b1;
							cache_req_write = 1'b1;
							cache_req_wdata = amb_rsp_rdata;
							l1_valid_d      = l1_valid_q | l1_valid_mask;
							l1_tag_wr_en    = 1'b1;
							l1_tag_wr_val   = cache_tag;
						end
						p0_send_rsp       = 1'b1;
						p0_rsp_fault      = amb_rsp_error;
						p0_use_const_rgba = 1'b0;
						fsm_d             = ST_IDLE;
					end
				end
			endcase
		end
	end

	/* ========================================================================
	 * Stage p2: UNORM8 -> FP32 LUT & Output Packing
	 * ======================================================================== */

	wire [127:0] p2_texel_rgba = p2_is_int_q ?
		{24'd0, p2_a8_q, 24'd0, p2_b8_q, 24'd0, p2_g8_q, 24'd0, p2_r8_q} :
		{unorm8_to_f32(p2_a8_q), unorm8_to_f32(p2_b8_q),
		 unorm8_to_f32(p2_g8_q), unorm8_to_f32(p2_r8_q)};
	wire [127:0] p2_rgba     = p2_use_const_rgba_q ? p2_const_rgba_q : p2_texel_rgba;
	wire [514:0] rsp_s_buf   = {p2_rsp_warp_q, {4{p2_rgba}}, p2_rsp_fault_q};

	wire  [31:0] mul_req_s_buf   = {checking_size_q ? desc_height_q : req_v0_q[15:0], desc_width_q};
	wire [517:0] cache_req_s_buf = {cache_req_write, cache_idx, cache_req_wdata};
	wire [619:0] amb_req_s_buf   = {1'b0, cache_tag, 64'd0, 512'd0, {6'd0, req_warp_q}, 1'b0};

	/* ========================================================================
	 * Sequential Registers
	 * ======================================================================== */

	integer ti;
	always @(posedge clk) begin
		if (!rst_n) begin
			fsm_q             <= ST_IDLE;
			req_warp_q        <= 2'd0;
			req_u0_q          <= 32'd0;
			req_v0_q          <= 32'd0;
			req_op_q          <= 4'd0;
			desc_base_addr_q  <= 40'd0;
			desc_width_q      <= 16'd0;
			desc_height_q     <= 16'd0;
			desc_fmt_q        <= 8'd0;
			desc_is_null_q    <= 1'b0;
			desc_is_int_fmt_q <= 1'b0;
			has_req_q         <= 1'b0;
			has_desc_q        <= 1'b0;
			checking_size_q   <= 1'b0;
			texel_pa_q        <= 40'd0;
			l1_valid_q        <= 32'd0;
			for (ti = 0; ti < 32; ti = ti + 1) begin
				l1_tags_q[ti] <= 34'd0;
			end
			pending_mul_q     <= 1'b0;
			pending_cache_q   <= 1'b0;
			pending_amb_q     <= 1'b0;

			p1_inputs_vld_q     <= 1'b0;
			p1_send_rsp_q       <= 1'b0;
			p1_rsp_warp_q       <= 2'd0;
			p1_rsp_fault_q      <= 1'b0;
			p1_use_const_rgba_q <= 1'b0;
			p1_const_rgba_q     <= 128'd0;
			p1_is_int_q         <= 1'b0;
			p1_fmt_q            <= 8'd0;
			p1_word_q           <= 32'd0;

			p2_inputs_vld_q     <= 1'b0;
			p2_send_rsp_q       <= 1'b0;
			p2_rsp_warp_q       <= 2'd0;
			p2_rsp_fault_q      <= 1'b0;
			p2_use_const_rgba_q <= 1'b0;
			p2_const_rgba_q     <= 128'd0;
			p2_is_int_q         <= 1'b0;
			p2_r8_q             <= 8'd0;
			p2_g8_q             <= 8'd0;
			p2_b8_q             <= 8'd0;
			p2_a8_q             <= 8'd0;

			ctrl_not_latched_q      <= 1'b1;
			abort_not_latched_q     <= 1'b1;
			req_not_latched_q       <= 1'b1;
			desc_not_latched_q      <= 1'b1;
			mul_rsp_not_latched_q   <= 1'b1;
			cache_rsp_not_latched_q <= 1'b1;
			amb_rsp_not_latched_q   <= 1'b1;

			ctrl_dat_q      <= 52'd0;
			ctrl_vld_q      <= 1'b0;
			ctrl_skid_dat_q <= 52'd0;
			ctrl_skid_vld_q <= 1'b0;

			abort_dat_q      <= 1'b0;
			abort_vld_q      <= 1'b0;
			abort_skid_dat_q <= 1'b0;
			abort_skid_vld_q <= 1'b0;

			req_dat_q      <= 439'd0;
			req_vld_q      <= 1'b0;
			req_skid_dat_q <= 439'd0;
			req_skid_vld_q <= 1'b0;

			desc_dat_q      <= 82'd0;
			desc_vld_q      <= 1'b0;
			desc_skid_dat_q <= 82'd0;
			desc_skid_vld_q <= 1'b0;

			mul_rsp_dat_q      <= 32'd0;
			mul_rsp_vld_q      <= 1'b0;
			mul_rsp_skid_dat_q <= 32'd0;
			mul_rsp_skid_vld_q <= 1'b0;

			cache_rsp_dat_q      <= 512'd0;
			cache_rsp_vld_q      <= 1'b0;
			cache_rsp_skid_dat_q <= 512'd0;
			cache_rsp_skid_vld_q <= 1'b0;

			amb_rsp_dat_q      <= 523'd0;
			amb_rsp_vld_q      <= 1'b0;
			amb_rsp_skid_dat_q <= 523'd0;
			amb_rsp_skid_vld_q <= 1'b0;

			mul_req_dat_q          <= 32'd0;
			mul_req_vld_q          <= 1'b0;
			mul_req_skid_dat_q     <= 32'd0;
			mul_req_skid_vld_q     <= 1'b0;
			mul_req_already_done_q <= 1'b0;

			cache_req_dat_q          <= 518'd0;
			cache_req_vld_q          <= 1'b0;
			cache_req_skid_dat_q     <= 518'd0;
			cache_req_skid_vld_q     <= 1'b0;
			cache_req_already_done_q <= 1'b0;

			amb_req_dat_q          <= 620'd0;
			amb_req_vld_q          <= 1'b0;
			amb_req_skid_dat_q     <= 620'd0;
			amb_req_skid_vld_q     <= 1'b0;
			amb_req_already_done_q <= 1'b0;

			rsp_dat_q      <= 515'd0;
			rsp_vld_q      <= 1'b0;
			rsp_skid_dat_q <= 515'd0;
			rsp_skid_vld_q <= 1'b0;
		end else begin
			if (p0_stage_done) begin
				fsm_q             <= fsm_d;
				req_warp_q        <= req_warp_d;
				req_u0_q          <= req_u0_d;
				req_v0_q          <= req_v0_d;
				req_op_q          <= req_op_d;
				desc_base_addr_q  <= desc_base_addr_d;
				desc_width_q      <= desc_width_d;
				desc_height_q     <= desc_height_d;
				desc_fmt_q        <= desc_fmt_d;
				desc_is_null_q    <= desc_is_null_d;
				desc_is_int_fmt_q <= desc_is_int_fmt_d;
				has_req_q         <= has_req_d;
				has_desc_q        <= has_desc_d;
				checking_size_q   <= checking_size_d;
				texel_pa_q        <= texel_pa_d;
				l1_valid_q        <= l1_valid_d;
				if (l1_tags_clr) begin
					for (ti = 0; ti < 32; ti = ti + 1) begin
						l1_tags_q[ti] <= 34'd0;
					end
				end else if (l1_tag_wr_en) begin
					l1_tags_q[cache_idx] <= l1_tag_wr_val;
				end
				pending_mul_q     <= pending_mul_d;
				pending_cache_q   <= pending_cache_d;
				pending_amb_q     <= pending_amb_d;

				p1_send_rsp_q       <= p0_send_rsp;
				p1_rsp_warp_q       <= p0_rsp_warp;
				p1_rsp_fault_q      <= p0_rsp_fault;
				p1_use_const_rgba_q <= p0_use_const_rgba;
				p1_const_rgba_q     <= p0_const_rgba;
				p1_is_int_q         <= desc_is_int_fmt_q;
				p1_fmt_q            <= desc_fmt_q;
				p1_word_q           <= p0_word;
			end

			if (p1_stage_done) begin
				p2_send_rsp_q       <= p1_send_rsp_q;
				p2_rsp_warp_q       <= p1_rsp_warp_q;
				p2_rsp_fault_q      <= p1_rsp_fault_q;
				p2_use_const_rgba_q <= p1_use_const_rgba_q;
				p2_const_rgba_q     <= p1_const_rgba_q;
				p2_is_int_q         <= p1_is_int_q;
				p2_r8_q             <= p1_r8;
				p2_g8_q             <= p1_g8;
				p2_b8_q             <= p1_b8;
				p2_a8_q             <= p1_a8;
			end

			if (p0_stage_done || p1_stage_done) begin
				p1_inputs_vld_q <= p0_stage_done;
			end

			if (p1_stage_done || p2_stage_done) begin
				p2_inputs_vld_q <= p1_stage_done;
			end

			if (ctrl_not_latched_en)      ctrl_not_latched_q      <= p0_stage_done;
			if (abort_not_latched_en)     abort_not_latched_q     <= p0_stage_done;
			if (req_not_latched_en)       req_not_latched_q       <= p0_stage_done;
			if (desc_not_latched_en)      desc_not_latched_q      <= p0_stage_done;
			if (mul_rsp_not_latched_en)   mul_rsp_not_latched_q   <= p0_stage_done;
			if (cache_rsp_not_latched_en) cache_rsp_not_latched_q <= p0_stage_done;
			if (amb_rsp_not_latched_en)   amb_rsp_not_latched_q   <= p0_stage_done;

			if (ctrl_load_en)             ctrl_dat_q      <= _ctrl_r;
			if (ctrl_flop_rdy)            ctrl_vld_q      <= _ctrl_r_vld;
			if (ctrl_skid_data_load_en)   ctrl_skid_dat_q <= ctrl_dat_q;
			if (ctrl_skid_vld_load_en)    ctrl_skid_vld_q <= ctrl_from_skid_rdy;

			if (abort_load_en)            abort_dat_q      <= _abort_r;
			if (abort_flop_rdy)           abort_vld_q      <= _abort_r_vld;
			if (abort_skid_data_load_en)  abort_skid_dat_q <= abort_dat_q;
			if (abort_skid_vld_load_en)   abort_skid_vld_q <= abort_from_skid_rdy;

			if (req_load_en)              req_dat_q      <= _req_r;
			if (req_flop_rdy)             req_vld_q      <= _req_r_vld;
			if (req_skid_data_load_en)    req_skid_dat_q <= req_dat_q;
			if (req_skid_vld_load_en)     req_skid_vld_q <= req_from_skid_rdy;

			if (desc_load_en)             desc_dat_q      <= _desc_r;
			if (desc_flop_rdy)            desc_vld_q      <= _desc_r_vld;
			if (desc_skid_data_load_en)   desc_skid_dat_q <= desc_dat_q;
			if (desc_skid_vld_load_en)    desc_skid_vld_q <= desc_from_skid_rdy;

			if (mul_rsp_load_en)          mul_rsp_dat_q      <= _mul_rsp_r;
			if (mul_rsp_flop_rdy)         mul_rsp_vld_q      <= _mul_rsp_r_vld;
			if (mul_rsp_skid_data_load_en) mul_rsp_skid_dat_q <= mul_rsp_dat_q;
			if (mul_rsp_skid_vld_load_en)  mul_rsp_skid_vld_q <= mul_rsp_from_skid_rdy;

			if (cache_rsp_load_en)          cache_rsp_dat_q      <= _cache_rsp_r;
			if (cache_rsp_flop_rdy)         cache_rsp_vld_q      <= _cache_rsp_r_vld;
			if (cache_rsp_skid_data_load_en) cache_rsp_skid_dat_q <= cache_rsp_dat_q;
			if (cache_rsp_skid_vld_load_en)  cache_rsp_skid_vld_q <= cache_rsp_from_skid_rdy;

			if (amb_rsp_load_en)          amb_rsp_dat_q      <= _amb_rsp_r;
			if (amb_rsp_flop_rdy)         amb_rsp_vld_q      <= _amb_rsp_r_vld;
			if (amb_rsp_skid_data_load_en) amb_rsp_skid_dat_q <= amb_rsp_dat_q;
			if (amb_rsp_skid_vld_load_en)  amb_rsp_skid_vld_q <= amb_rsp_from_skid_rdy;

			if (mul_req_load_en)           mul_req_dat_q          <= mul_req_s_buf;
			if (mul_req_flop_rdy)          mul_req_vld_q          <= mul_req_vld_buf;
			if (mul_req_skid_data_load_en) mul_req_skid_dat_q     <= mul_req_dat_q;
			if (mul_req_skid_vld_load_en)  mul_req_skid_vld_q     <= mul_req_from_skid_rdy;
			if (mul_req_already_done_en)   mul_req_already_done_q <= mul_req_load_en & ~mul_req_done_this_cycle;

			if (cache_req_load_en)           cache_req_dat_q          <= cache_req_s_buf;
			if (cache_req_flop_rdy)          cache_req_vld_q          <= cache_req_vld_buf;
			if (cache_req_skid_data_load_en) cache_req_skid_dat_q     <= cache_req_dat_q;
			if (cache_req_skid_vld_load_en)  cache_req_skid_vld_q     <= cache_req_from_skid_rdy;
			if (cache_req_already_done_en)   cache_req_already_done_q <= cache_req_load_en & ~cache_req_done_this_cycle;

			if (amb_req_load_en)           amb_req_dat_q          <= amb_req_s_buf;
			if (amb_req_flop_rdy)          amb_req_vld_q          <= amb_req_vld_buf;
			if (amb_req_skid_data_load_en) amb_req_skid_dat_q     <= amb_req_dat_q;
			if (amb_req_skid_vld_load_en)  amb_req_skid_vld_q     <= amb_req_from_skid_rdy;
			if (amb_req_already_done_en)   amb_req_already_done_q <= amb_req_load_en & ~amb_req_done_this_cycle;

			if (rsp_load_en)           rsp_dat_q      <= rsp_s_buf;
			if (rsp_flop_rdy)          rsp_vld_q      <= rsp_vld_buf;
			if (rsp_skid_data_load_en) rsp_skid_dat_q <= rsp_dat_q;
			if (rsp_skid_vld_load_en)  rsp_skid_vld_q <= rsp_from_skid_rdy;
		end
	end

	/* ========================================================================
	 * Output Assignments & Unused-Signal Tie-Off
	 * ======================================================================== */

	assign _ctrl_r_rdy      = ctrl_flop_rdy;
	assign _abort_r_rdy     = abort_flop_rdy;
	assign _req_r_rdy       = req_flop_rdy;
	assign _desc_r_rdy      = desc_flop_rdy;
	assign _mul_req_s       = mul_req_skid_vld_q ? mul_req_skid_dat_q : mul_req_dat_q;
	assign _mul_req_s_vld   = mul_req_vld_q | mul_req_skid_vld_q;
	assign _mul_rsp_r_rdy   = mul_rsp_flop_rdy;
	assign _cache_req_s     = cache_req_skid_vld_q ? cache_req_skid_dat_q : cache_req_dat_q;
	assign _cache_req_s_vld = cache_req_vld_q | cache_req_skid_vld_q;
	assign _cache_rsp_r_rdy = cache_rsp_flop_rdy;
	assign _amb_req_s       = amb_req_skid_vld_q ? amb_req_skid_dat_q : amb_req_dat_q;
	assign _amb_req_s_vld   = amb_req_vld_q | amb_req_skid_vld_q;
	assign _amb_rsp_r_rdy   = amb_rsp_flop_rdy;
	assign _rsp_s           = rsp_skid_vld_q ? rsp_skid_dat_q : rsp_dat_q;
	assign _rsp_s_vld       = rsp_vld_q | rsp_skid_vld_q;

	wire unused_ok = &{1'b0,
		ctrl_select[51:1],
		req_select[436:292],
		req_select[259:164],
		req_select[131:4],
		amb_rsp_in[522:514],
		amb_rsp_in[0],
		l1_valid_shifted[31:1],
		line_shifted[511:32],
		req_v0_q[31:16],
		req_u0_q[31:16]
	};

endmodule

`default_nettype wire
