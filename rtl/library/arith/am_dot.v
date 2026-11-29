/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * am_dot: 2-term dot-product / multiply-accumulate engine.
 * Computes:
 *   p = a0 * b0 + (SUB1 ? -a1 * b1 : a1 * b1) + c
 *
 * Supports signed (SIGNED = 1) or unsigned operands.
 * Pipeline latency LAT (0 to 4 cycles).
 *
 * Under SYNTH_KINTEX7:
 *   Mapped directly to DSP48E1 slices using DSP cascade.
 * Under ASIC / generic simulation:
 *   Standard behavioral arithmetic expressions for synthesis by ASIC PDKs.
 */

`timescale 1ns / 1ps
`default_nettype none

module am_dot #(
	parameter AW = 24,
	parameter BW = 24,
	parameter CW = 48,
	parameter PW = 48,
	parameter SIGNED = 1,
	parameter LAT = 3,
	parameter SUB1 = 0
) (
	input wire clk,
	input wire en,
	input wire [AW-1:0] a0,
	input wire [BW-1:0] b0,
	input wire [AW-1:0] a1,
	input wire [BW-1:0] b1,
	input wire [CW-1:0] c,
	output wire [PW-1:0] p
);
	localparam MW = AW + BW;
	localparam SUM_W = (CW > MW ? CW : MW) + 2;

`ifdef SYNTH_KINTEX7
	/* Kintex-7 DSP48E1 implementation */
	generate
	if (LAT == 0) begin : g_lat0
		if (SIGNED != 0) begin : g_signed
			wire signed [MW-1:0] p0_s = $signed(a0) * $signed(b0);
			wire signed [MW-1:0] p1_s = $signed(a1) * $signed(b1);
			(* use_dsp = "yes" *) wire signed [SUM_W-1:0] prod0 = {{(SUM_W-MW){p0_s[MW-1]}}, p0_s};
			(* use_dsp = "yes" *) wire signed [SUM_W-1:0] prod1 = {{(SUM_W-MW){p1_s[MW-1]}}, p1_s};
			wire signed [SUM_W-1:0] c_ext = {{(SUM_W-CW){c[CW-1]}}, c};
			(* use_dsp = "yes" *) wire signed [SUM_W-1:0] sum = SUB1 ?
				(prod0 - prod1 + c_ext) :
				(prod0 + prod1 + c_ext);
			assign p = sum[PW-1:0];
		end else begin : g_unsigned
			wire [MW-1:0] p0_u = a0 * b0;
			wire [MW-1:0] p1_u = a1 * b1;
			(* use_dsp = "yes" *) wire [SUM_W-1:0] prod0 = {{(SUM_W-MW){1'b0}}, p0_u};
			(* use_dsp = "yes" *) wire [SUM_W-1:0] prod1 = {{(SUM_W-MW){1'b0}}, p1_u};
			wire [SUM_W-1:0] c_ext = {{(SUM_W-CW){1'b0}}, c};
			(* use_dsp = "yes" *) wire [SUM_W-1:0] sum = SUB1 ?
				(prod0 - prod1 + c_ext) :
				(prod0 + prod1 + c_ext);
			assign p = sum[PW-1:0];
		end
		wire unused_clk = &{1'b0, clk, en};
	end else if (LAT == 1) begin : g_lat1
		reg [PW-1:0] r_p;
		if (SIGNED != 0) begin : g_signed
			wire signed [MW-1:0] p0_s = $signed(a0) * $signed(b0);
			wire signed [MW-1:0] p1_s = $signed(a1) * $signed(b1);
			(* use_dsp = "yes" *) wire signed [SUM_W-1:0] prod0 = {{(SUM_W-MW){p0_s[MW-1]}}, p0_s};
			(* use_dsp = "yes" *) wire signed [SUM_W-1:0] prod1 = {{(SUM_W-MW){p1_s[MW-1]}}, p1_s};
			wire signed [SUM_W-1:0] c_ext = {{(SUM_W-CW){c[CW-1]}}, c};
			(* use_dsp = "yes" *) wire signed [SUM_W-1:0] sum = SUB1 ?
				(prod0 - prod1 + c_ext) :
				(prod0 + prod1 + c_ext);
			always @(posedge clk) begin
				if (en) r_p <= sum[PW-1:0];
			end
		end else begin : g_unsigned
			wire [MW-1:0] p0_u = a0 * b0;
			wire [MW-1:0] p1_u = a1 * b1;
			(* use_dsp = "yes" *) wire [SUM_W-1:0] prod0 = {{(SUM_W-MW){1'b0}}, p0_u};
			(* use_dsp = "yes" *) wire [SUM_W-1:0] prod1 = {{(SUM_W-MW){1'b0}}, p1_u};
			wire [SUM_W-1:0] c_ext = {{(SUM_W-CW){1'b0}}, c};
			(* use_dsp = "yes" *) wire [SUM_W-1:0] sum = SUB1 ?
				(prod0 - prod1 + c_ext) :
				(prod0 + prod1 + c_ext);
			always @(posedge clk) begin
				if (en) r_p <= sum[PW-1:0];
			end
		end
		assign p = r_p;
	end else if (LAT == 2) begin : g_lat2
		/* LAT=2: Input registers + registered DSP output */
		if (SIGNED != 0) begin : g_signed
			(* extract_reset = "no" *) reg signed [AW-1:0] r_a0, r_a1;
			(* extract_reset = "no" *) reg signed [BW-1:0] r_b0, r_b1;
			(* extract_reset = "no" *) reg signed [CW-1:0] r_c;
			reg signed [PW-1:0] r_p;
			always @(posedge clk) begin
				if (en) begin
					r_a0 <= a0;
					r_b0 <= b0;
					r_a1 <= a1;
					r_b1 <= b1;
					r_c  <= c;
				end
			end
			wire signed [MW-1:0] p0_s = r_a0 * r_b0;
			wire signed [MW-1:0] p1_s = r_a1 * r_b1;
			(* use_dsp = "yes" *) wire signed [SUM_W-1:0] prod0 = {{(SUM_W-MW){p0_s[MW-1]}}, p0_s};
			(* use_dsp = "yes" *) wire signed [SUM_W-1:0] prod1 = {{(SUM_W-MW){p1_s[MW-1]}}, p1_s};
			wire signed [SUM_W-1:0] c_ext = {{(SUM_W-CW){r_c[CW-1]}}, r_c};
			(* use_dsp = "yes" *) wire signed [SUM_W-1:0] sum = SUB1 ?
				(prod0 - prod1 + c_ext) :
				(prod0 + prod1 + c_ext);
			always @(posedge clk) begin
				if (en) r_p <= sum[PW-1:0];
			end
			assign p = r_p;
		end else begin : g_unsigned
			(* extract_reset = "no" *) reg [AW-1:0] r_a0, r_a1;
			(* extract_reset = "no" *) reg [BW-1:0] r_b0, r_b1;
			(* extract_reset = "no" *) reg [CW-1:0] r_c;
			reg [PW-1:0] r_p;
			always @(posedge clk) begin
				if (en) begin
					r_a0 <= a0;
					r_b0 <= b0;
					r_a1 <= a1;
					r_b1 <= b1;
					r_c  <= c;
				end
			end
			wire [MW-1:0] p0_u = r_a0 * r_b0;
			wire [MW-1:0] p1_u = r_a1 * r_b1;
			(* use_dsp = "yes" *) wire [SUM_W-1:0] prod0 = {{(SUM_W-MW){1'b0}}, p0_u};
			(* use_dsp = "yes" *) wire [SUM_W-1:0] prod1 = {{(SUM_W-MW){1'b0}}, p1_u};
			wire [SUM_W-1:0] c_ext = {{(SUM_W-CW){1'b0}}, r_c};
			(* use_dsp = "yes" *) wire [SUM_W-1:0] sum = SUB1 ?
				(prod0 - prod1 + c_ext) :
				(prod0 + prod1 + c_ext);
			always @(posedge clk) begin
				if (en) r_p <= sum[PW-1:0];
			end
			assign p = r_p;
		end
	end else begin : g_lat3
		/* LAT>=3: Input registers + Multiplier registers (MREG) + Accumulator (PREG) + pipeline */
		if (SIGNED != 0) begin : g_signed
			(* extract_reset = "no" *) reg signed [AW-1:0] r_a0, r_a1;
			(* extract_reset = "no" *) reg signed [BW-1:0] r_b0, r_b1;
			(* extract_reset = "no" *) reg signed [CW-1:0] r_c, r_c_pipe;
			(* use_dsp = "yes", extract_reset = "no" *) reg signed [MW-1:0] r_m0, r_m1;
			(* use_dsp = "yes" *) reg signed [PW-1:0] r_p;

			wire signed [SUM_W-1:0] prod0 = {{(SUM_W-MW){r_m0[MW-1]}}, r_m0};
			wire signed [SUM_W-1:0] prod1 = {{(SUM_W-MW){r_m1[MW-1]}}, r_m1};
			wire signed [SUM_W-1:0] c_ext = {{(SUM_W-CW){r_c_pipe[CW-1]}}, r_c_pipe};

			always @(posedge clk) begin
				if (en) begin
					r_a0 <= a0;
					r_b0 <= b0;
					r_a1 <= a1;
					r_b1 <= b1;
					r_c  <= c;
					r_m0 <= $signed(r_a0) * $signed(r_b0);
					r_m1 <= $signed(r_a1) * $signed(r_b1);
					r_c_pipe <= r_c;
					r_p  <= SUB1 ? (prod0 - prod1 + c_ext) : (prod0 + prod1 + c_ext);
				end
			end

			if (LAT == 3) begin : g_l3
				assign p = r_p;
			end else begin : g_l_more
				reg signed [PW-1:0] p_pipe [0:LAT-4];
				integer i;
				always @(posedge clk) begin
					if (en) begin
						p_pipe[0] <= r_p;
						for (i = 1; i <= LAT-4; i = i + 1)
							p_pipe[i] <= p_pipe[i-1];
					end
				end
				assign p = p_pipe[LAT-4];
			end
		end else begin : g_unsigned
			(* extract_reset = "no" *) reg [AW-1:0] r_a0, r_a1;
			(* extract_reset = "no" *) reg [BW-1:0] r_b0, r_b1;
			(* extract_reset = "no" *) reg [CW-1:0] r_c, r_c_pipe;
			(* use_dsp = "yes", extract_reset = "no" *) reg [MW-1:0] r_m0, r_m1;
			(* use_dsp = "yes" *) reg [PW-1:0] r_p;

			wire [SUM_W-1:0] prod0 = {{(SUM_W-MW){1'b0}}, r_m0};
			wire [SUM_W-1:0] prod1 = {{(SUM_W-MW){1'b0}}, r_m1};
			wire [SUM_W-1:0] c_ext = {{(SUM_W-CW){1'b0}}, r_c_pipe};

			always @(posedge clk) begin
				if (en) begin
					r_a0 <= a0;
					r_b0 <= b0;
					r_a1 <= a1;
					r_b1 <= b1;
					r_c  <= c;
					r_m0 <= r_a0 * r_b0;
					r_m1 <= r_a1 * r_b1;
					r_c_pipe <= r_c;
					r_p  <= SUB1 ? (prod0 - prod1 + c_ext) : (prod0 + prod1 + c_ext);
				end
			end

			if (LAT == 3) begin : g_l3
				assign p = r_p;
			end else begin : g_l_more
				reg [PW-1:0] p_pipe [0:LAT-4];
				integer i;
				always @(posedge clk) begin
					if (en) begin
						p_pipe[0] <= r_p;
						for (i = 1; i <= LAT-4; i = i + 1)
							p_pipe[i] <= p_pipe[i-1];
					end
				end
				assign p = p_pipe[LAT-4];
			end
		end
	end
	endgenerate
`elsif SYNTH_KINTEX_ULTRASCALE
	/* Kintex-7 DSP48E1 implementation */
	generate
	if (LAT == 0) begin : g_lat0
		if (SIGNED != 0) begin : g_signed
			wire signed [MW-1:0] p0_s = $signed(a0) * $signed(b0);
			wire signed [MW-1:0] p1_s = $signed(a1) * $signed(b1);
			(* use_dsp = "yes" *) wire signed [SUM_W-1:0] prod0 = {{(SUM_W-MW){p0_s[MW-1]}}, p0_s};
			(* use_dsp = "yes" *) wire signed [SUM_W-1:0] prod1 = {{(SUM_W-MW){p1_s[MW-1]}}, p1_s};
			wire signed [SUM_W-1:0] c_ext = {{(SUM_W-CW){c[CW-1]}}, c};
			(* use_dsp = "yes" *) wire signed [SUM_W-1:0] sum = SUB1 ?
				(prod0 - prod1 + c_ext) :
				(prod0 + prod1 + c_ext);
			assign p = sum[PW-1:0];
		end else begin : g_unsigned
			wire [MW-1:0] p0_u = a0 * b0;
			wire [MW-1:0] p1_u = a1 * b1;
			(* use_dsp = "yes" *) wire [SUM_W-1:0] prod0 = {{(SUM_W-MW){1'b0}}, p0_u};
			(* use_dsp = "yes" *) wire [SUM_W-1:0] prod1 = {{(SUM_W-MW){1'b0}}, p1_u};
			wire [SUM_W-1:0] c_ext = {{(SUM_W-CW){1'b0}}, c};
			(* use_dsp = "yes" *) wire [SUM_W-1:0] sum = SUB1 ?
				(prod0 - prod1 + c_ext) :
				(prod0 + prod1 + c_ext);
			assign p = sum[PW-1:0];
		end
		wire unused_clk = &{1'b0, clk, en};
	end else if (LAT == 1) begin : g_lat1
		reg [PW-1:0] r_p;
		if (SIGNED != 0) begin : g_signed
			wire signed [MW-1:0] p0_s = $signed(a0) * $signed(b0);
			wire signed [MW-1:0] p1_s = $signed(a1) * $signed(b1);
			(* use_dsp = "yes" *) wire signed [SUM_W-1:0] prod0 = {{(SUM_W-MW){p0_s[MW-1]}}, p0_s};
			(* use_dsp = "yes" *) wire signed [SUM_W-1:0] prod1 = {{(SUM_W-MW){p1_s[MW-1]}}, p1_s};
			wire signed [SUM_W-1:0] c_ext = {{(SUM_W-CW){c[CW-1]}}, c};
			(* use_dsp = "yes" *) wire signed [SUM_W-1:0] sum = SUB1 ?
				(prod0 - prod1 + c_ext) :
				(prod0 + prod1 + c_ext);
			always @(posedge clk) begin
				if (en) r_p <= sum[PW-1:0];
			end
		end else begin : g_unsigned
			wire [MW-1:0] p0_u = a0 * b0;
			wire [MW-1:0] p1_u = a1 * b1;
			(* use_dsp = "yes" *) wire [SUM_W-1:0] prod0 = {{(SUM_W-MW){1'b0}}, p0_u};
			(* use_dsp = "yes" *) wire [SUM_W-1:0] prod1 = {{(SUM_W-MW){1'b0}}, p1_u};
			wire [SUM_W-1:0] c_ext = {{(SUM_W-CW){1'b0}}, c};
			(* use_dsp = "yes" *) wire [SUM_W-1:0] sum = SUB1 ?
				(prod0 - prod1 + c_ext) :
				(prod0 + prod1 + c_ext);
			always @(posedge clk) begin
				if (en) r_p <= sum[PW-1:0];
			end
		end
		assign p = r_p;
	end else if (LAT == 2) begin : g_lat2
		/* LAT=2: Input registers + registered DSP output */
		if (SIGNED != 0) begin : g_signed
			(* extract_reset = "no" *) reg signed [AW-1:0] r_a0, r_a1;
			(* extract_reset = "no" *) reg signed [BW-1:0] r_b0, r_b1;
			(* extract_reset = "no" *) reg signed [CW-1:0] r_c;
			reg signed [PW-1:0] r_p;
			always @(posedge clk) begin
				if (en) begin
					r_a0 <= a0;
					r_b0 <= b0;
					r_a1 <= a1;
					r_b1 <= b1;
					r_c  <= c;
				end
			end
			wire signed [MW-1:0] p0_s = r_a0 * r_b0;
			wire signed [MW-1:0] p1_s = r_a1 * r_b1;
			(* use_dsp = "yes" *) wire signed [SUM_W-1:0] prod0 = {{(SUM_W-MW){p0_s[MW-1]}}, p0_s};
			(* use_dsp = "yes" *) wire signed [SUM_W-1:0] prod1 = {{(SUM_W-MW){p1_s[MW-1]}}, p1_s};
			wire signed [SUM_W-1:0] c_ext = {{(SUM_W-CW){r_c[CW-1]}}, r_c};
			(* use_dsp = "yes" *) wire signed [SUM_W-1:0] sum = SUB1 ?
				(prod0 - prod1 + c_ext) :
				(prod0 + prod1 + c_ext);
			always @(posedge clk) begin
				if (en) r_p <= sum[PW-1:0];
			end
			assign p = r_p;
		end else begin : g_unsigned
			(* extract_reset = "no" *) reg [AW-1:0] r_a0, r_a1;
			(* extract_reset = "no" *) reg [BW-1:0] r_b0, r_b1;
			(* extract_reset = "no" *) reg [CW-1:0] r_c;
			reg [PW-1:0] r_p;
			always @(posedge clk) begin
				if (en) begin
					r_a0 <= a0;
					r_b0 <= b0;
					r_a1 <= a1;
					r_b1 <= b1;
					r_c  <= c;
				end
			end
			wire [MW-1:0] p0_u = r_a0 * r_b0;
			wire [MW-1:0] p1_u = r_a1 * r_b1;
			(* use_dsp = "yes" *) wire [SUM_W-1:0] prod0 = {{(SUM_W-MW){1'b0}}, p0_u};
			(* use_dsp = "yes" *) wire [SUM_W-1:0] prod1 = {{(SUM_W-MW){1'b0}}, p1_u};
			wire [SUM_W-1:0] c_ext = {{(SUM_W-CW){1'b0}}, r_c};
			(* use_dsp = "yes" *) wire [SUM_W-1:0] sum = SUB1 ?
				(prod0 - prod1 + c_ext) :
				(prod0 + prod1 + c_ext);
			always @(posedge clk) begin
				if (en) r_p <= sum[PW-1:0];
			end
			assign p = r_p;
		end
	end else begin : g_lat3
		/* LAT>=3: Input registers + Multiplier registers (MREG) + Accumulator (PREG) + pipeline */
		if (SIGNED != 0) begin : g_signed
			(* extract_reset = "no" *) reg signed [AW-1:0] r_a0, r_a1;
			(* extract_reset = "no" *) reg signed [BW-1:0] r_b0, r_b1;
			(* extract_reset = "no" *) reg signed [CW-1:0] r_c, r_c_pipe;
			(* use_dsp = "yes", extract_reset = "no" *) reg signed [MW-1:0] r_m0, r_m1;
			(* use_dsp = "yes" *) reg signed [PW-1:0] r_p;

			wire signed [SUM_W-1:0] prod0 = {{(SUM_W-MW){r_m0[MW-1]}}, r_m0};
			wire signed [SUM_W-1:0] prod1 = {{(SUM_W-MW){r_m1[MW-1]}}, r_m1};
			wire signed [SUM_W-1:0] c_ext = {{(SUM_W-CW){r_c_pipe[CW-1]}}, r_c_pipe};

			always @(posedge clk) begin
				if (en) begin
					r_a0 <= a0;
					r_b0 <= b0;
					r_a1 <= a1;
					r_b1 <= b1;
					r_c  <= c;
					r_m0 <= $signed(r_a0) * $signed(r_b0);
					r_m1 <= $signed(r_a1) * $signed(r_b1);
					r_c_pipe <= r_c;
					r_p  <= SUB1 ? (prod0 - prod1 + c_ext) : (prod0 + prod1 + c_ext);
				end
			end

			if (LAT == 3) begin : g_l3
				assign p = r_p;
			end else begin : g_l_more
				reg signed [PW-1:0] p_pipe [0:LAT-4];
				integer i;
				always @(posedge clk) begin
					if (en) begin
						p_pipe[0] <= r_p;
						for (i = 1; i <= LAT-4; i = i + 1)
							p_pipe[i] <= p_pipe[i-1];
					end
				end
				assign p = p_pipe[LAT-4];
			end
		end else begin : g_unsigned
			(* extract_reset = "no" *) reg [AW-1:0] r_a0, r_a1;
			(* extract_reset = "no" *) reg [BW-1:0] r_b0, r_b1;
			(* extract_reset = "no" *) reg [CW-1:0] r_c, r_c_pipe;
			(* use_dsp = "yes", extract_reset = "no" *) reg [MW-1:0] r_m0, r_m1;
			(* use_dsp = "yes" *) reg [PW-1:0] r_p;

			wire [SUM_W-1:0] prod0 = {{(SUM_W-MW){1'b0}}, r_m0};
			wire [SUM_W-1:0] prod1 = {{(SUM_W-MW){1'b0}}, r_m1};
			wire [SUM_W-1:0] c_ext = {{(SUM_W-CW){1'b0}}, r_c_pipe};

			always @(posedge clk) begin
				if (en) begin
					r_a0 <= a0;
					r_b0 <= b0;
					r_a1 <= a1;
					r_b1 <= b1;
					r_c  <= c;
					r_m0 <= r_a0 * r_b0;
					r_m1 <= r_a1 * r_b1;
					r_c_pipe <= r_c;
					r_p  <= SUB1 ? (prod0 - prod1 + c_ext) : (prod0 + prod1 + c_ext);
				end
			end

			if (LAT == 3) begin : g_l3
				assign p = r_p;
			end else begin : g_l_more
				reg [PW-1:0] p_pipe [0:LAT-4];
				integer i;
				always @(posedge clk) begin
					if (en) begin
						p_pipe[0] <= r_p;
						for (i = 1; i <= LAT-4; i = i + 1)
							p_pipe[i] <= p_pipe[i-1];
					end
				end
				assign p = p_pipe[LAT-4];
			end
		end
	end
	endgenerate
`else
	/* Generic / ASIC behavioral implementation for standard PDK synthesis */
	generate
	if (LAT == 0) begin : g_asic_lat0
		if (SIGNED != 0) begin : g_s
			wire signed [MW-1:0] p0_s = $signed(a0) * $signed(b0);
			wire signed [MW-1:0] p1_s = $signed(a1) * $signed(b1);
			wire signed [SUM_W-1:0] prod0 = {{(SUM_W-MW){p0_s[MW-1]}}, p0_s};
			wire signed [SUM_W-1:0] prod1 = {{(SUM_W-MW){p1_s[MW-1]}}, p1_s};
			wire signed [SUM_W-1:0] c_ext = {{(SUM_W-CW){c[CW-1]}}, c};
			wire signed [SUM_W-1:0] sum = SUB1 ?
				(prod0 - prod1 + c_ext) :
				(prod0 + prod1 + c_ext);
			assign p = sum[PW-1:0];
		end else begin : g_u
			wire [MW-1:0] p0_u = a0 * b0;
			wire [MW-1:0] p1_u = a1 * b1;
			wire [SUM_W-1:0] prod0 = {{(SUM_W-MW){1'b0}}, p0_u};
			wire [SUM_W-1:0] prod1 = {{(SUM_W-MW){1'b0}}, p1_u};
			wire [SUM_W-1:0] c_ext = {{(SUM_W-CW){1'b0}}, c};
			wire [SUM_W-1:0] sum = SUB1 ?
				(prod0 - prod1 + c_ext) :
				(prod0 + prod1 + c_ext);
			assign p = sum[PW-1:0];
		end
		wire unused_clk = &{1'b0, clk, en};
	end else if (LAT >= 3) begin : g_asic_lat3
		/*
		 * Radix-4 Booth + 4:2/3:2 CSA pipelined across LAT >= 3 cycles:
		 *   Stage 0: Booth PPs + 4:2 + 3:2 -> <= 10 rows -> reg st1_r
		 *   Stage 1: 4:2 + 4:2 -> <= 3 rows (or 2 rows) -> reg st2_r
		 *   Stage 2: (optional 3:2 if 3 rows) + Kogge-Stone am_add -> reg r_p
		 */
		localparam integer DO_BOOTH = (BW >= 2) ? 1 : 0;
		localparam integer BW_E = (SIGNED != 0) ? BW : (BW + 1);
		localparam integer NROW_B = DO_BOOTH ? ((BW_E + 1) / 2) : BW;
		localparam integer NROW_TOT = DO_BOOTH ? (2 * NROW_B + 2) : (2 * BW + 1);

		wire [NROW_TOT*SUM_W-1:0] pp_all;
		genvar gj, gk;

		if (DO_BOOTH != 0) begin : g_booth
			wire [SUM_W-1:0] a0_ext = {{(SUM_W-AW){SIGNED ? a0[AW-1] : 1'b0}}, a0};
			wire [SUM_W-1:0] a1_ext = {{(SUM_W-AW){SIGNED ? a1[AW-1] : 1'b0}}, a1};
			wire [SUM_W-1:0] a0_x2  = {a0_ext[SUM_W-2:0], 1'b0};
			wire [SUM_W-1:0] a1_x2  = {a1_ext[SUM_W-2:0], 1'b0};
			wire [NROW_B*2:0] b0_pad = {{(NROW_B*2 + 1 - BW){SIGNED ? b0[BW-1] : 1'b0}}, b0};
			wire [NROW_B*2:0] b1_pad = {{(NROW_B*2 + 1 - BW){SIGNED ? b1[BW-1] : 1'b0}}, b1};
			wire [NROW_B-1:0] neg0_v, neg1_v;

			for (gj = 0; gj < NROW_B; gj = gj + 1) begin : g_br
				wire b0_m1 = (gj == 0) ? 1'b0 : b0_pad[2*gj - 1];
				wire b0_0  = b0_pad[2*gj];
				wire b0_p1 = b0_pad[2*gj + 1];
				wire y0_one = b0_m1 ^ b0_0;
				wire y0_two = (b0_p1 && !b0_0 && !b0_m1) || (!b0_p1 && b0_0 && b0_m1);
				wire y0_neg = b0_p1;
				wire [SUM_W-1:0] m0 = y0_one ? a0_ext : (y0_two ? a0_x2 : {SUM_W{1'b0}});
				wire [SUM_W-1:0] i0 = y0_neg ? ~m0 : m0;
				assign neg0_v[gj] = y0_neg;

				wire b1_m1 = (gj == 0) ? 1'b0 : b1_pad[2*gj - 1];
				wire b1_0  = b1_pad[2*gj];
				wire b1_p1 = b1_pad[2*gj + 1];
				wire y1_one = b1_m1 ^ b1_0;
				wire y1_two = (b1_p1 && !b1_0 && !b1_m1) || (!b1_p1 && b1_0 && b1_m1);
				wire y1_neg = (SUB1 != 0) ? !b1_p1 : b1_p1;
				wire [SUM_W-1:0] m1 = y1_one ? a1_ext : (y1_two ? a1_x2 : {SUM_W{1'b0}});
				wire [SUM_W-1:0] i1 = y1_neg ? ~m1 : m1;
				assign neg1_v[gj] = y1_neg;

				if (2 * gj < SUM_W) begin : g_sh
					assign pp_all[(2*gj+0)*SUM_W +: SUM_W] = i0 << (2 * gj);
					assign pp_all[(2*gj+1)*SUM_W +: SUM_W] = i1 << (2 * gj);
				end else begin : g_z
					assign pp_all[(2*gj+0)*SUM_W +: SUM_W] = {SUM_W{1'b0}};
					assign pp_all[(2*gj+1)*SUM_W +: SUM_W] = {SUM_W{1'b0}};
				end
			end

			wire [SUM_W-1:0] neg_sum_row;
			for (gk = 0; gk < SUM_W; gk = gk + 1) begin : g_negsum
				if ((gk / 2) < NROW_B) begin : g_ns
					if (gk % 2 == 0) begin : g_ev
						assign neg_sum_row[gk] = neg0_v[gk / 2] ^ neg1_v[gk / 2];
					end else begin : g_od
						assign neg_sum_row[gk] = neg0_v[gk / 2] & neg1_v[gk / 2];
					end
				end else begin : g_nz
					assign neg_sum_row[gk] = 1'b0;
				end
			end
			assign pp_all[(2*NROW_B)*SUM_W +: SUM_W]   = neg_sum_row;
			assign pp_all[(2*NROW_B+1)*SUM_W +: SUM_W] = {{(SUM_W-CW){SIGNED ? c[CW-1] : 1'b0}}, c};
		end else begin : g_nobooth
			for (gj = 0; gj < BW; gj = gj + 1) begin : g_nb
				wire [SUM_W-1:0] p0 = {{(SUM_W-AW){1'b0}}, (b0[gj] ? a0 : {AW{1'b0}})} << gj;
				wire [SUM_W-1:0] p1 = {{(SUM_W-AW){1'b0}}, (b1[gj] ? a1 : {AW{1'b0}})} << gj;
				assign pp_all[(2*gj+0)*SUM_W +: SUM_W] = p0;
				assign pp_all[(2*gj+1)*SUM_W +: SUM_W] = (SUB1 != 0) ? ~p1 : p1;
			end
			assign pp_all[(2*BW)*SUM_W +: SUM_W] = (SUB1 != 0) ?
				({{(SUM_W-CW){SIGNED ? c[CW-1] : 1'b0}}, c} + BW[SUM_W-1:0]) :
				{{(SUM_W-CW){SIGNED ? c[CW-1] : 1'b0}}, c};
		end

		/* Stage 0 reduction: parallel 4:2 compressors (24 -> 12, total <= 14) + optional 3:2 */
		localparam integer N_42_S0 = NROW_TOT / 4;
		localparam integer REM_S0  = NROW_TOT % 4;
		localparam integer M_S0    = N_42_S0 * 2 + REM_S0;
		wire [M_S0*SUM_W-1:0] s0_l1;
		for (gk = 0; gk < N_42_S0; gk = gk + 1) begin : g_s0_42
			wire [SUM_W-1:0] x0 = pp_all[(4*gk+0)*SUM_W +: SUM_W];
			wire [SUM_W-1:0] x1 = pp_all[(4*gk+1)*SUM_W +: SUM_W];
			wire [SUM_W-1:0] x2 = pp_all[(4*gk+2)*SUM_W +: SUM_W];
			wire [SUM_W-1:0] x3 = pp_all[(4*gk+3)*SUM_W +: SUM_W];
			wire [SUM_W-1:0] t = x0 ^ x1;
			wire [SUM_W-1:0] u = x2 ^ x3;
			wire [SUM_W-1:0] co_v = (x0 & x1) | (t & x2);
			wire [SUM_W-1:0] cin_v = {co_v[SUM_W-2:0], 1'b0};
			wire [SUM_W-1:0] sp = t ^ u;
			wire [SUM_W-1:0] c_v = (sp & cin_v) | (~sp & x3);
			assign s0_l1[(2*gk+0)*SUM_W +: SUM_W] = sp ^ cin_v;
			assign s0_l1[(2*gk+1)*SUM_W +: SUM_W] = {c_v[SUM_W-2:0], 1'b0};
		end
		if (REM_S0 > 0) begin : g_s0_rem
			assign s0_l1[(2*N_42_S0)*SUM_W +: REM_S0*SUM_W] = pp_all[(4*N_42_S0)*SUM_W +: REM_S0*SUM_W];
		end

		reg [M_S0*SUM_W-1:0] st1_r;
		always @(posedge clk)
			if (en)
				st1_r <= s0_l1;

		/* Stage 1 reduction: M_S0 (<= 16) -> L1 (<= 8) -> L2 (<= 4) using two 4:2 levels */
		localparam integer N_42_S1A = M_S0 / 4;
		localparam integer REM_S1A  = M_S0 % 4;
		localparam integer M_S1A    = N_42_S1A * 2 + REM_S1A;
		wire [M_S1A*SUM_W-1:0] s1_l1;
		for (gk = 0; gk < N_42_S1A; gk = gk + 1) begin : g_s1a_42
			wire [SUM_W-1:0] x0 = st1_r[(4*gk+0)*SUM_W +: SUM_W];
			wire [SUM_W-1:0] x1 = st1_r[(4*gk+1)*SUM_W +: SUM_W];
			wire [SUM_W-1:0] x2 = st1_r[(4*gk+2)*SUM_W +: SUM_W];
			wire [SUM_W-1:0] x3 = st1_r[(4*gk+3)*SUM_W +: SUM_W];
			wire [SUM_W-1:0] t = x0 ^ x1;
			wire [SUM_W-1:0] u = x2 ^ x3;
			wire [SUM_W-1:0] co_v = (x0 & x1) | (t & x2);
			wire [SUM_W-1:0] cin_v = {co_v[SUM_W-2:0], 1'b0};
			wire [SUM_W-1:0] sp = t ^ u;
			wire [SUM_W-1:0] c_v = (sp & cin_v) | (~sp & x3);
			assign s1_l1[(2*gk+0)*SUM_W +: SUM_W] = sp ^ cin_v;
			assign s1_l1[(2*gk+1)*SUM_W +: SUM_W] = {c_v[SUM_W-2:0], 1'b0};
		end
		if (REM_S1A > 0) begin : g_s1a_rem
			assign s1_l1[(2*N_42_S1A)*SUM_W +: REM_S1A*SUM_W] = st1_r[(4*N_42_S1A)*SUM_W +: REM_S1A*SUM_W];
		end

		localparam integer N_42_S1B = M_S1A / 4;
		localparam integer REM_S1B  = M_S1A % 4;
		localparam integer M_S1B    = (N_42_S1B * 2) + ((REM_S1B == 3) ? 2 : REM_S1B);
		wire [M_S1B*SUM_W-1:0] s1_l2;
		for (gk = 0; gk < N_42_S1B; gk = gk + 1) begin : g_s1b_42
			wire [SUM_W-1:0] x0 = s1_l1[(4*gk+0)*SUM_W +: SUM_W];
			wire [SUM_W-1:0] x1 = s1_l1[(4*gk+1)*SUM_W +: SUM_W];
			wire [SUM_W-1:0] x2 = s1_l1[(4*gk+2)*SUM_W +: SUM_W];
			wire [SUM_W-1:0] x3 = s1_l1[(4*gk+3)*SUM_W +: SUM_W];
			wire [SUM_W-1:0] t = x0 ^ x1;
			wire [SUM_W-1:0] u = x2 ^ x3;
			wire [SUM_W-1:0] co_v = (x0 & x1) | (t & x2);
			wire [SUM_W-1:0] cin_v = {co_v[SUM_W-2:0], 1'b0};
			wire [SUM_W-1:0] sp = t ^ u;
			wire [SUM_W-1:0] c_v = (sp & cin_v) | (~sp & x3);
			assign s1_l2[(2*gk+0)*SUM_W +: SUM_W] = sp ^ cin_v;
			assign s1_l2[(2*gk+1)*SUM_W +: SUM_W] = {c_v[SUM_W-2:0], 1'b0};
		end
		if (REM_S1B == 3) begin : g_s1b_r3
			wire [SUM_W-1:0] r0 = s1_l1[(4*N_42_S1B+0)*SUM_W +: SUM_W];
			wire [SUM_W-1:0] r1 = s1_l1[(4*N_42_S1B+1)*SUM_W +: SUM_W];
			wire [SUM_W-1:0] r2 = s1_l1[(4*N_42_S1B+2)*SUM_W +: SUM_W];
			wire [SUM_W-1:0] rs = r0 ^ r1 ^ r2;
			wire [SUM_W-1:0] rc = (r0 & r1) | (r0 & r2) | (r1 & r2);
			assign s1_l2[(2*N_42_S1B+0)*SUM_W +: SUM_W] = rs;
			assign s1_l2[(2*N_42_S1B+1)*SUM_W +: SUM_W] = {rc[SUM_W-2:0], 1'b0};
		end else if (REM_S1B > 0) begin : g_s1b_r
			assign s1_l2[(2*N_42_S1B)*SUM_W +: REM_S1B*SUM_W] = s1_l1[(4*N_42_S1B)*SUM_W +: REM_S1B*SUM_W];
		end

		/* Stage 2: reduce M_S1B (<= 4) -> 2 -> am_add -> reg r_p */
		reg [M_S1B*SUM_W-1:0] st2_r;
		always @(posedge clk)
			if (en)
				st2_r <= s1_l2;

		wire [PW-1:0] s2_a, s2_b;
		if (M_S1B <= 2) begin : g_f2
			assign s2_a = st2_r[0 +: PW];
			assign s2_b = (M_S1B == 2) ? st2_r[SUM_W +: PW] : {PW{1'b0}};
		end else if (M_S1B == 3) begin : g_f3
			wire [PW-1:0] f0 = st2_r[0*SUM_W +: PW];
			wire [PW-1:0] f1 = st2_r[1*SUM_W +: PW];
			wire [PW-1:0] f2 = st2_r[2*SUM_W +: PW];
			wire [PW-1:0] fs = f0 ^ f1 ^ f2;
			wire [PW-1:0] fc = (f0 & f1) | (f0 & f2) | (f1 & f2);
			assign s2_a = fs;
			assign s2_b = {fc[PW-2:0], 1'b0};
		end else begin : g_f4
			wire [PW-1:0] f0 = st2_r[0*SUM_W +: PW];
			wire [PW-1:0] f1 = st2_r[1*SUM_W +: PW];
			wire [PW-1:0] f2 = st2_r[2*SUM_W +: PW];
			wire [PW-1:0] f3 = st2_r[3*SUM_W +: PW];
			wire [PW-1:0] t = f0 ^ f1;
			wire [PW-1:0] u = f2 ^ f3;
			wire [PW-1:0] co_v = (f0 & f1) | (t & f2);
			wire [PW-1:0] cin_v = {co_v[PW-2:0], 1'b0};
			wire [PW-1:0] sp = t ^ u;
			wire [PW-1:0] c_v = (sp & cin_v) | (~sp & f3);
			assign s2_a = sp ^ cin_v;
			assign s2_b = {c_v[PW-2:0], 1'b0};
		end

		wire [PW-1:0] fin_sum;
		wire unused_fin_co;
		am_add #(.W(PW)) u_dot_fin (.a(s2_a), .b(s2_b), .ci(1'b0), .s(fin_sum), .co(unused_fin_co));

		reg [PW-1:0] r_pipe [2:LAT-1];
		integer i;
		always @(posedge clk) begin
			if (en) begin
				r_pipe[2] <= fin_sum;
				for (i = 3; i < LAT; i = i + 1)
					r_pipe[i] <= r_pipe[i-1];
			end
		end
		assign p = r_pipe[LAT-1];
	end else begin : g_asic_lat_reg
		reg [PW-1:0] r_pipe [0:LAT-1];
		integer i;
		if (SIGNED != 0) begin : g_s
			wire signed [MW-1:0] p0_s = $signed(a0) * $signed(b0);
			wire signed [MW-1:0] p1_s = $signed(a1) * $signed(b1);
			wire signed [SUM_W-1:0] prod0 = {{(SUM_W-MW){p0_s[MW-1]}}, p0_s};
			wire signed [SUM_W-1:0] prod1 = {{(SUM_W-MW){p1_s[MW-1]}}, p1_s};
			wire signed [SUM_W-1:0] c_ext = {{(SUM_W-CW){c[CW-1]}}, c};
			wire signed [SUM_W-1:0] sum = SUB1 ?
				(prod0 - prod1 + c_ext) :
				(prod0 + prod1 + c_ext);
			always @(posedge clk) begin
				if (en) begin
					r_pipe[0] <= sum[PW-1:0];
					for (i = 1; i < LAT; i = i + 1)
						r_pipe[i] <= r_pipe[i-1];
				end
			end
		end else begin : g_u
			wire [MW-1:0] p0_u = a0 * b0;
			wire [MW-1:0] p1_u = a1 * b1;
			wire [SUM_W-1:0] prod0 = {{(SUM_W-MW){1'b0}}, p0_u};
			wire [SUM_W-1:0] prod1 = {{(SUM_W-MW){1'b0}}, p1_u};
			wire [SUM_W-1:0] c_ext = {{(SUM_W-CW){1'b0}}, c};
			wire [SUM_W-1:0] sum = SUB1 ?
				(prod0 - prod1 + c_ext) :
				(prod0 + prod1 + c_ext);
			always @(posedge clk) begin
				if (en) begin
					r_pipe[0] <= sum[PW-1:0];
					for (i = 1; i < LAT; i = i + 1)
						r_pipe[i] <= r_pipe[i-1];
				end
			end
		end
		assign p = r_pipe[LAT-1];
	end
	endgenerate
`endif
endmodule

`default_nettype wire
