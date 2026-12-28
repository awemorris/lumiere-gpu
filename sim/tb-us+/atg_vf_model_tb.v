/*
 * Amaterrace GPU
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * atg_vf_model_tb: atg_vf against the functional model of the vertex fetcher.
 * sim/vec/vf_model.txt (made by sim/model/atg_vf_model.py, which describes the
 * file) has draws as STATE writes, and for each draw the primitives in order
 * and the registers of every vertex.  Compared here: the number, kind, order,
 * vertices, instance and id of the primitives, prim_last, the registers that
 * the VF writes for each vertex that a primitive uses (no more and no fewer),
 * and that only memory lines are read that hold bytes the draw needs.  Not
 * compared: how vertices are packed into warps, and any timing.
 *
 * Also checked: every lane of a primitive is in vl_mask, its warp was
 * launched, and each post-transform entry is given back exactly once.  Every
 * third draw first runs once with an abort at a random time: the VF must become
 * idle with no read open, and the draw must then run as if nothing had been.
 *
 * The memory answers after a random delay in order; vl_gnt and prim_ready
 * are random.
 */

`timescale 1ns / 1ps
`default_nettype none

module atg_vf_model_tb;
	localparam ADDR_W = 48, LB = 64, LS = 6;
	localparam MAXW = 2000000;
	localparam [47:0] INDEX_VA = 48'h2FFFFE000;
	localparam [31:0] ERROR_VA = 32'h0E000000;

	reg clk = 1'b0;
	reg rst_n = 1'b0;
	always #5 clk = !clk;

	reg st_we = 1'b0;
	reg [8:0] st_idx = 9'd0;
	reg [31:0] st_wdata = 32'd0;
	reg draw_kick = 1'b0;
	wire busy;
	wire [3:0] fsm;
	wire vl_req, vl_go, vl_we;
	reg vl_gnt = 1'b0;
	reg [7:0] vl_ptbase = 8'd0;
	wire [31:0] vl_mask, vl_data;
	wire [5:0] vl_reg;
	wire [4:0] vl_lane;
	wire prim_valid, prim_last;
	reg prim_ready = 1'b0;
	wire [25:0] prim_vtx;
	wire [2:0] prim_free;
	wire [31:0] prim_id;
	wire req_valid, req_write;
	reg req_ready = 1'b0;
	wire [ADDR_W-LS-1:0] req_line;
	wire [LB-1:0] req_be;
	wire [LB*8-1:0] req_wdata;
	wire [7:0] req_tag;
	reg rsp_valid = 1'b0;
	reg [7:0] rsp_tag = 8'd0;
	reg [LB*8-1:0] rsp_rdata = {LB*8{1'b0}};
	reg rsp_error = 1'b0;
	reg sess_abort = 1'b0;
	reg aborting = 1'b0;

	atg_vf #(.ADDR_W(ADDR_W), .LINE_BYTES(LB), .LINE_SHIFT(LS)) dut (
		.clk(clk), .rst_n(rst_n), .st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.draw_kick(draw_kick), .sess_abort(sess_abort), .busy(busy), .fsm(fsm),
		.vl_req(vl_req), .vl_gnt(vl_gnt), .vl_ptbase(vl_ptbase), .vl_go(vl_go),
		.vl_mask(vl_mask), .vl_we(vl_we), .vl_reg(vl_reg), .vl_lane(vl_lane),
		.vl_data(vl_data),
		.prim_valid(prim_valid), .prim_ready(prim_ready), .prim_vtx(prim_vtx),
		.prim_free(prim_free), .prim_last(prim_last), .prim_id(prim_id),
		.req_valid(req_valid), .req_ready(req_ready), .req_write(req_write),
		.req_line(req_line), .req_be(req_be), .req_wdata(req_wdata), .req_tag(req_tag),
		.rsp_valid(rsp_valid), .rsp_write(1'b0), .rsp_tag(rsp_tag), .rsp_rdata(rsp_rdata),
		.rsp_error(rsp_error));

	/* The vectors. */
	reg [31:0] v [0:MAXW-1];
	reg [31:0] n_index;
	integer seed, errors, d_errors, bad_draws, draw;
	integer at_prim, n_prim, at_vert, n_vert, at_line, n_line, got_prim;

	task fail;
		begin
			errors = errors + 1;
			d_errors = d_errors + 1;
		end
	endtask

	/* ---- Memory ---- */
	function [31:0] mem_word;
		input [47:0] a;
		reg [31:0] w;
		begin
			w = a[33:2];
			if (a >= INDEX_VA && a < INDEX_VA + {14'd0, n_index, 2'b00})
				mem_word = v[1 + ((a - INDEX_VA) >> 2)];
			else
				mem_word = ((w * 32'h9E3779B1) ^ (w >> 7) ^ {18'd0, a[47:34]}) + draw;
		end
	endfunction

	reg [ADDR_W-LS-1:0] q_line [0:255];
	reg [7:0] q_tag [0:255];
	integer q_w, q_r, li, wi, lo, hi, mid;
	reg found;
	always @(posedge clk) begin
		if (req_valid && req_ready) begin
			q_line[q_w % 256] = req_line;
			q_tag[q_w % 256] = req_tag;
			q_w = q_w + 1;
			if (req_write) begin
				$display("FAIL atg_vf_model: draw %0d writes memory", draw);
				fail;
			end
			lo = 0;
			hi = n_line - 1;
			found = 1'b0;
			while (lo <= hi && !found) begin
				mid = (lo + hi) / 2;
				if (v[at_line + mid] == req_line[31:0])
					found = 1'b1;
				else if (v[at_line + mid] < req_line[31:0])
					lo = mid + 1;
				else
					hi = mid - 1;
			end
			if (!found) begin
				if (d_errors < 4)
					$display("FAIL atg_vf_model: draw %0d reads line %h without need",
						draw, req_line);
				fail;
			end
		end
		req_ready <= ($random(seed) & 3) != 0;
		rsp_valid <= 1'b0;
		if (q_r != q_w && ($random(seed) & 3) == 0) begin
			for (wi = 0; wi < LB / 4; wi = wi + 1)
				rsp_rdata[32 * wi +: 32] <= mem_word({q_line[q_r % 256], 6'd0} + 4 * wi);
			rsp_error <= q_line[q_r % 256][ADDR_W-LS-1:26] == 0 && q_line[q_r % 256][25:18] == ERROR_VA[31:24] &&
				q_line[q_r % 256][1:0] == 2'd3;
			rsp_tag <= q_tag[q_r % 256];
			rsp_valid <= 1'b1;
			q_r = q_r + 1;
		end
	end

	/* ---- The shader unit: 8 blocks of 32 post-transform entries ---- */
	reg [255:0] taken, ready;
	reg [31:0] e_vertex [0:255];
	reg [31:0] e_inst [0:255];
	reg [63:0] e_wmask [0:255];
	reg [31:0] e_reg [0:16383];
	reg [2:0] blk, cur;
	integer k;
	always @(posedge clk) begin
		vl_gnt <= 1'b0;
		if (vl_go)
			/* Registers 60 and 61 come for every lane, before the launch. */
			for (k = 0; k < 32; k = k + 1)
				if (e_wmask[{cur, 5'd0} + k][61:60] != 2'b11) begin
					$display("FAIL atg_vf_model: draw %0d launches without the numbers of lane %0d",
						draw, k);
					fail;
				end
		if (vl_go)
			for (k = 0; k < 32; k = k + 1)
				if (vl_mask[k])
					ready[{cur, 5'd0} + k] = 1'b1;
				else
					taken[{cur, 5'd0} + k] = 1'b0;
		if (vl_we) begin
			if (e_wmask[{cur, vl_lane}][vl_reg]) begin
				$display("FAIL atg_vf_model: draw %0d writes r%0d of lane %0d twice", draw,
					vl_reg, vl_lane);
				fail;
			end
			e_wmask[{cur, vl_lane}][vl_reg] = 1'b1;
			e_reg[{cur, vl_lane, vl_reg}] = vl_data;
			if (vl_reg == 6'd60)
				e_vertex[{cur, vl_lane}] = vl_data;
			if (vl_reg == 6'd61)
				e_inst[{cur, vl_lane}] = vl_data;
		end
		if (vl_req && !vl_gnt && !aborting && taken[{blk, 5'd0} +: 32] == 32'd0 &&
			($random(seed) & 3) == 0) begin
			cur = blk;
			taken[{blk, 5'd0} +: 32] = 32'hFFFFFFFF;
			ready[{blk, 5'd0} +: 32] = 32'd0;
			for (k = 0; k < 32; k = k + 1)
				e_wmask[{blk, 5'd0} + k] = 64'd0;
			vl_gnt <= 1'b1;
			vl_ptbase <= {blk, 5'd0};
			blk = blk + 3'd1;
		end
	end

	/* ---- The rasterizer: compares ---- */
	task check_vertex;
		input [7:0] e;
		input [31:0] vertex, inst;
		integer p, n, j, c;
		reg hit;
		reg [63:0] want;
		begin
			if (!taken[e] || !ready[e]) begin
				$display("FAIL atg_vf_model: draw %0d prim %0d names entry %0d, which is not ready",
					draw, got_prim, e);
				fail;
			end else if (e_vertex[e] !== vertex || e_inst[e] !== inst) begin
				if (d_errors < 4)
					$display("FAIL atg_vf_model: draw %0d prim %0d vertex %h instance %h, want %h %h",
						draw, got_prim, e_vertex[e], e_inst[e], vertex, inst);
				fail;
			end else begin
				p = at_vert;
				hit = 1'b0;
				for (n = 0; n < n_vert && !hit; n = n + 1)
					if (v[p] == vertex && v[p + 1] == inst)
						hit = 1'b1;
					else
						p = p + 3 + 2 * v[p + 2];
				/* The vertex and the instance number are registers 60 and 61. */
				want = 64'h3000000000000000;
				c = v[p + 2];
				for (j = 0; j < c; j = j + 1) begin
					want[v[p + 3 + 2 * j]] = 1'b1;
					if (e_wmask[e][v[p + 3 + 2 * j]] &&
						e_reg[{e, v[p + 3 + 2 * j][5:0]}] !== v[p + 4 + 2 * j]) begin
						if (d_errors < 4)
							$display("FAIL atg_vf_model: draw %0d vertex %h r%0d = %h, want %h",
								draw, vertex, v[p + 3 + 2 * j],
								e_reg[{e, v[p + 3 + 2 * j][5:0]}], v[p + 4 + 2 * j]);
						fail;
					end
				end
				if (want != e_wmask[e]) begin
					if (d_errors < 4)
						$display("FAIL atg_vf_model: draw %0d vertex %h writes registers %h, want %h",
							draw, vertex, e_wmask[e], want);
					fail;
				end
			end
		end
	endtask

	integer pp, s;
	reg [7:0] en;
	always @(posedge clk) begin
		if (prim_valid && prim_ready && !aborting) begin
			if (got_prim >= n_prim) begin
				if (d_errors < 4)
					$display("FAIL atg_vf_model: draw %0d has more than %0d primitives", draw, n_prim);
				fail;
			end else begin
				pp = at_prim + 6 * got_prim;
				if ({30'd0, prim_vtx[25:24]} != v[pp] || prim_id != v[pp + 5] ||
					prim_last != (got_prim == n_prim - 1)) begin
					if (d_errors < 4)
						$display("FAIL atg_vf_model: draw %0d prim %0d kind %0d id %0d last %b, want %0d %0d %b",
							draw, got_prim, prim_vtx[25:24], prim_id, prim_last, v[pp],
							v[pp + 5], got_prim == n_prim - 1);
					fail;
				end
				for (s = 0; s <= v[pp]; s = s + 1)
					check_vertex(prim_vtx[8 * s +: 8], v[pp + 1 + s], v[pp + 4]);
			end
			for (s = 0; s < 3; s = s + 1)
				if (prim_free[s]) begin
					en = prim_vtx[8 * s +: 8];
					if (!taken[en]) begin
						$display("FAIL atg_vf_model: draw %0d prim %0d returns entry %0d twice",
							draw, got_prim, en);
						fail;
					end
					taken[en] = 1'b0;
				end
			got_prim = got_prim + 1;
		end
		prim_ready <= ($random(seed) & 3) != 0;
	end

	integer pos, n_draw, n_state, i, j, tmo, total, aborts;

	/* Starts the draw, and ends it with an abort at a random time. */
	task abort_draw;
		integer n;
		begin
			draw_kick = 1'b1;
			@(negedge clk);
			draw_kick = 1'b0;
			n = 1 + ($random(seed) & 1023) % (1 << ($random(seed) & 7) + 3);
			repeat (n) @(negedge clk);
			if (busy)
				aborts = aborts + 1;
			aborting = 1'b1;
			sess_abort = 1'b1;
			n = 0;
			repeat (4) @(negedge clk);
			while (busy && n < 20000) begin
				@(negedge clk);
				n = n + 1;
			end
			if (busy) begin
				$display("FAIL atg_vf_model: draw %0d stays busy after an abort", draw);
				errors = errors + 1;
				$finish;
			end
			if (q_r != q_w) begin
				$display("FAIL atg_vf_model: draw %0d is idle with %0d reads open", draw,
					q_w - q_r);
				fail;
				while (q_r != q_w)
					@(negedge clk);
			end
			repeat (4) @(negedge clk);
			sess_abort = 1'b0;
			aborting = 1'b0;
			taken = 256'd0;
			ready = 256'd0;
			got_prim = 0;
			repeat (4) @(negedge clk);
		end
	endtask

	initial begin
		if (!$value$plusargs("seed=%d", seed))
			seed = 1;
		$readmemh("sim/vec/vf_model.txt", v);
		errors = 0;
		bad_draws = 0;
		total = 0;
		aborts = 0;
		taken = 256'd0;
		ready = 256'd0;
		blk = 3'd0;
		cur = 3'd0;
		q_w = 0;
		q_r = 0;
		draw = 0;
		got_prim = 0;
		n_prim = 0;
		n_index = v[0];
		pos = 1 + n_index;
		n_draw = v[pos];
		at_line = 0;
		n_line = 0;
		pos = pos + 1;
		repeat (4) @(negedge clk);
		rst_n = 1'b1;
		repeat (4) @(negedge clk);
		for (draw = 0; draw < n_draw; draw = draw + 1) begin
			d_errors = 0;
			got_prim = 0;
			n_state = v[pos];
			for (i = 0; i < n_state; i = i + 1) begin
				st_we = 1'b1;
				st_idx = v[pos + 1 + 2 * i][8:0];
				st_wdata = v[pos + 2 + 2 * i];
				@(negedge clk);
			end
			st_we = 1'b0;
			pos = pos + 1 + 2 * n_state;
			n_prim = v[pos];
			at_prim = pos + 1;
			pos = pos + 1 + 6 * n_prim;
			n_vert = v[pos];
			at_vert = pos + 1;
			pos = pos + 1;
			for (j = 0; j < n_vert; j = j + 1)
				pos = pos + 3 + 2 * v[pos + 2];
			n_line = v[pos];
			at_line = pos + 1;
			pos = pos + 1 + n_line;
			@(negedge clk);
			if (draw % 3 == 1)
				abort_draw;
			draw_kick = 1'b1;
			@(negedge clk);
			draw_kick = 1'b0;
			repeat (4) @(negedge clk);
			tmo = 0;
			while (busy && tmo < 400000) begin
				@(negedge clk);
				tmo = tmo + 1;
			end
			repeat (8) @(negedge clk);
			if (busy) begin
				$display("FAIL atg_vf_model: draw %0d does not end", draw);
				errors = errors + 1;
				$finish;
			end
			if (got_prim != n_prim) begin
				$display("FAIL atg_vf_model: draw %0d has %0d primitives, want %0d", draw,
					got_prim, n_prim);
				fail;
			end
			if (taken != 256'd0) begin
				$display("FAIL atg_vf_model: draw %0d leaves entries %h", draw, taken);
				fail;
				taken = 256'd0;
			end
			total = total + got_prim;
			if (d_errors != 0)
				bad_draws = bad_draws + 1;
		end
		$display("atg_vf_model: %0d draws, %0d primitives, %0d aborts, %0d draws differ (%0d errors)",
			n_draw, total, aborts, bad_draws, errors);
		if (errors == 0)
			$display("PASS atg_vf_model");
		$finish;
	end

	wire unused_ok = &{1'b0, fsm, req_be, req_wdata};
endmodule

`default_nettype wire
