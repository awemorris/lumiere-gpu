`timescale 1ns/1ps
`default_nettype none

module atg_su_sched_dual_init_tb;
`include "atg_su_uop.vh"

	localparam NPHYS = 4;
	localparam NWARPS = 4;
	localparam WARP_W = 2;
	localparam GRP_W = 3;
	localparam SBE_W = 2;
	localparam UOP_W = ATG_UOP_W;
	localparam DW = NPHYS * 32;

	reg clk = 1'b0;
	reg rst_n = 1'b0;
	reg sess_abort = 1'b0;
	always #5 clk = !clk;

	reg st_we = 1'b0;
	reg [8:0] st_idx = 9'd0;
	reg [31:0] st_wdata = 32'd0;
	reg cs_kick = 1'b0;
	reg cs_mesh = 1'b0;
	wire cs_is_mesh_act;

	reg vl_req = 1'b0, vl_go = 1'b0;
	reg [31:0] vl_mask = 32'd0;
	wire vl_gnt;
	wire [WARP_W-1:0] vl_slot;

	reg fl_req = 1'b0, fl_go = 1'b0;
	reg [31:0] fl_mask = 32'd0;
	reg [95:0] fl_info = 96'd0;
	wire fl_gnt;
	wire [WARP_W-1:0] fl_slot;

	reg wc_valid = 1'b0;
	reg [WARP_W-1:0] wc_warp = 2'd0;
	reg [1:0] wc_op = 2'd0;
	reg [15:0] wc_pc = 16'd0;
	reg xr_valid = 1'b0;
	reg [WARP_W-1:0] xr_warp = 2'd0;

	wire init_valid, fl_init_valid;
	wire [WARP_W-1:0] init_warp, fl_init_warp;
	wire [31:0] init_mask, fl_init_mask;

	reg [WARP_W-1:0] q_warp = 2'd0;
	wire [31:0] q_exec, q_killed;
	wire [NWARPS-1:0] exec_pend;

	/* Mirror atg_su warp_stage update */
	reg [1:0] warp_stage [0:NWARPS-1];
	integer wsi;
	always @(posedge clk or negedge rst_n) begin
		if (!rst_n) begin
			for (wsi = 0; wsi < NWARPS; wsi = wsi + 1)
				warp_stage[wsi] <= 2'd0;
		end else begin
			if (init_valid)
				warp_stage[init_warp] <= vl_go ? 2'd0 : (cs_is_mesh_act ? 2'd3 : 2'd2);
			if (fl_init_valid)
				warp_stage[fl_init_warp] <= 2'd1;
		end
	end

	atg_su_sched #(
		.NPHYS(NPHYS), .NWARPS(NWARPS), .WARP_W(WARP_W),
		.NSU(1), .SU_INDEX(0), .FRAG_RESERVE(1), .GTO(1)
	) u_sched (
		.clk(clk), .rst_n(rst_n), .sess_abort(sess_abort),
		.abort_drain_busy(1'b0), .lds_scrub_busy(1'b0),
		.st_we(st_we), .st_idx(st_idx), .st_wdata(st_wdata),
		.cs_kick(cs_kick), .cs_mesh(cs_mesh), .cs_is_mesh_act(cs_is_mesh_act),
		.vl_req(vl_req), .vl_gnt(vl_gnt), .vl_slot(vl_slot),
		.vl_go(vl_go), .vl_mask(vl_mask),
		.fl_req(fl_req), .fl_gnt(fl_gnt), .fl_slot(fl_slot),
		.fl_go(fl_go), .fl_mask(fl_mask), .fl_info(fl_info),
		.f_valid(), .f_ready(1'b0), .f_warp(), .f_pc(), .f_addr(),
		.fb_valid(1'b0), .fb_warp(2'd0), .fb_kind(2'd0),
		.wake(4'd0), .warp_ready(4'b1111),
		.wc_valid(wc_valid), .wc_warp(wc_warp), .wc_op(wc_op), .wc_pc(wc_pc),
		.q_warp(q_warp), .q_warp_rep({4{q_warp}}), .q_info(),
		.init_valid(init_valid), .init_warp(init_warp), .init_mask(init_mask),
		.fl_init_valid(fl_init_valid), .fl_init_warp(fl_init_warp), .fl_init_mask(fl_init_mask),
		.pt_ok(1'b1), .xr_valid(xr_valid), .xr_warp(xr_warp), .busy()
	);

	reg x_valid = 1'b0;
	reg [WARP_W-1:0] x_warp = 2'd0;
	reg [GRP_W-1:0] x_grp = 3'd0;
	reg x_last = 1'b0;
	reg [UOP_W-1:0] x_uop = {UOP_W{1'b0}};
	reg [DW-1:0] x_a = {DW{1'b0}};

	atg_su_exec #(
		.NPHYS(NPHYS), .NWARPS(NWARPS), .WARP_W(WARP_W), .GRP_W(GRP_W),
		.SBE_W(SBE_W), .UOP_W(UOP_W), .SHORT_LAT(6)
	) u_exec (
		.clk(clk), .rst_n(rst_n), .sess_abort(sess_abort),
		.x_valid(x_valid), .x_warp(x_warp), .x_grp(x_grp), .x_last(x_last), .x_sbe(3'd7),
		.x_pc(16'd0), .x_uop(x_uop), .x_a(x_a), .x_b({DW{1'b0}}), .x_c({DW{1'b0}}),
		.x_mask({(2*NPHYS){1'b0}}), .x_info(32'd0), .x_ready(),
		.s_valid(), .s_valid_rep(), .s_warp(), .s_grp(), .s_rd(), .s_data(), .s_lanes(),
		.wc_valid(), .wc_warp(), .wc_op(), .wc_pc(),
		.q_warp(q_warp), .q_exec(q_exec), .q_killed(q_killed),
		.exec_last_grp(), .exec_pend(exec_pend),
		.init_valid(init_valid), .init_warp(init_warp), .init_mask(init_mask),
		.fl_init_valid(fl_init_valid), .fl_init_warp(fl_init_warp), .fl_init_mask(fl_init_mask)
	);

	integer errors = 0;

	task fail;
		input [8*64-1:0] msg;
		begin
			$display("FAIL atg_su_sched_dual_init.%0s", msg);
			errors = errors + 1;
		end
	endtask

	task write_st;
		input [8:0] idx;
		input [31:0] val;
		begin
			@(negedge clk);
			st_we = 1'b1; st_idx = idx; st_wdata = val;
			@(negedge clk);
			st_we = 1'b0;
		end
	endtask

	task clear_all_warps;
		begin
			@(negedge clk);
			sess_abort = 1'b1;
			@(negedge clk);
			sess_abort = 1'b0;
			repeat (2) @(negedge clk);
		end
	endtask

	task kill_lane0;
		input [WARP_W-1:0] w;
		begin
			@(negedge clk);
			x_valid = 1'b1; x_warp = w; x_grp = 3'd0; x_last = 1'b1;
			x_uop = {UOP_W{1'b0}};
			x_uop[ATG_UOP_UNIT +: 4] = ATG_UNIT_EXEC;
			x_uop[ATG_UOP_OP +: 8] = ATG_EXEC_KILL;
			x_a = {DW{1'b0}};
			x_a[31:0] = 32'd1;
			@(negedge clk);
			x_valid = 1'b0;
			repeat (3) @(negedge clk);
		end
	endtask

	reg [WARP_W-1:0] vs_w, fs_w, cs_w;
	reg [NWARPS-1:0] pend_snap;

	initial begin
		repeat (3) @(negedge clk);
		rst_n = 1'b1;
		repeat (2) @(negedge clk);

		/* Case 1: Simultaneous vl_go and fl_go */
		vl_req = 1'b1;
		while (!vl_gnt) @(negedge clk);
		vs_w = vl_slot;
		vl_req = 1'b0;
		@(negedge clk);

		fl_req = 1'b1;
		while (!fl_gnt) @(negedge clk);
		fs_w = fl_slot;
		fl_req = 1'b0;
		@(negedge clk);

		if (vs_w == fs_w)
			fail("same_slot_allocated");

		vl_go = 1'b1; vl_mask = 32'h0000_7FFF;
		fl_go = 1'b1; fl_mask = 32'hA5A5_000F;
		fl_info = {16'd0, 1'b1, 16'h0042, 32'hFFFF_FFFF};
		#1;
		if (!init_valid || init_warp !== vs_w || init_mask !== 32'h0000_7FFF)
			fail("dual_init_vs_port");
		if (!fl_init_valid || fl_init_warp !== fs_w || fl_init_mask !== 32'hA5A5_000F)
			fail("dual_init_fs_port");
		@(negedge clk);
		vl_go = 1'b0; fl_go = 1'b0;
		#1;
		pend_snap = exec_pend;
		if (!pend_snap[vs_w] || !pend_snap[fs_w])
			fail("dual_exec_pend");

		q_warp = vs_w; #1;
		if (q_exec !== 32'h0000_7FFF || q_killed !== 32'd0 || warp_stage[vs_w] !== 2'd0)
			fail("dual_vs_state");
		q_warp = fs_w; #1;
		if (q_exec !== 32'hA5A5_000F || q_killed !== 32'd0 || warp_stage[fs_w] !== 2'd1)
			fail("dual_fs_state");

		/* Dirty kill_r on fs_w, release both warps, and re-test simultaneous vl_go && fl_go */
		kill_lane0(fs_w);
		q_warp = fs_w; #1;
		if (q_killed[0] !== 1'b1)
			fail("kill_setup");

		clear_all_warps();

		/* Case 2: Re-init with reversed allocation order (fl_req first, then vl_req) */
		fl_req = 1'b1;
		while (!fl_gnt) @(negedge clk);
		fs_w = fl_slot;
		fl_req = 1'b0;
		@(negedge clk);

		vl_req = 1'b1;
		while (!vl_gnt) @(negedge clk);
		vs_w = vl_slot;
		vl_req = 1'b0;
		@(negedge clk);

		vl_go = 1'b1; vl_mask = 32'h1234_5678;
		fl_go = 1'b1; fl_mask = 32'hFFFF_FF01;
		@(negedge clk);
		vl_go = 1'b0; fl_go = 1'b0;

		q_warp = vs_w; #1;
		if (q_exec !== 32'h1234_5678 || q_killed !== 32'd0 || warp_stage[vs_w] !== 2'd0)
			fail("reinit_vs_state");
		q_warp = fs_w; #1;
		if (q_exec !== 32'hFFFF_FF01 || q_killed !== 32'd0 || warp_stage[fs_w] !== 2'd1)
			fail("reinit_fs_state");

		clear_all_warps();

		/* Case 3: sess_abort suppresses simultaneous vl_go && fl_go */
		vl_req = 1'b1;
		while (!vl_gnt) @(negedge clk);
		vs_w = vl_slot;
		vl_req = 1'b0;
		@(negedge clk);

		fl_req = 1'b1;
		while (!fl_gnt) @(negedge clk);
		fs_w = fl_slot;
		fl_req = 1'b0;
		@(negedge clk);

		sess_abort = 1'b1;
		@(negedge clk);
		vl_go = 1'b1; vl_mask = 32'hFFFF_FFFF;
		fl_go = 1'b1; fl_mask = 32'hFFFF_FFFF;
		#1;
		if (init_valid || fl_init_valid)
			fail("abort_suppress");
		@(negedge clk);
		sess_abort = 1'b0; vl_go = 1'b0; fl_go = 1'b0;
		@(negedge clk);
		q_warp = vs_w; #1;
		if (q_exec !== 32'd0)
			fail("abort_vs_clear");
		q_warp = fs_w; #1;
		if (q_exec !== 32'd0)
			fail("abort_fs_clear");
		repeat (3) @(negedge clk);

		/* Case 4: Compute launch (warp_stage=2) and Mesh launch (warp_stage=3) */
		write_st(9'h194, 32'h1000);
		write_st(9'h198, 32'd0); /* GHCI_S_LDS_BYTES = 0 */
		write_st(9'h199, 32'h010110); /* 16 lanes */
		write_st(9'h1E9, 32'd1);
		write_st(9'h1EA, 32'd1);
		write_st(9'h1EB, 32'd1);

		@(negedge clk);
		cs_kick = 1'b1; cs_mesh = 1'b0;
		@(negedge clk);
		cs_kick = 1'b0;
		while (!init_valid) @(negedge clk);
		cs_w = init_warp;
		@(negedge clk);
		q_warp = cs_w; #1;
		if (q_exec !== 32'h0000_FFFF || warp_stage[cs_w] !== 2'd2)
			fail("compute_launch");
		clear_all_warps();

		@(negedge clk);
		cs_kick = 1'b1; cs_mesh = 1'b1;
		@(negedge clk);
		cs_kick = 1'b0; cs_mesh = 1'b0;
		while (!init_valid) @(negedge clk);
		cs_w = init_warp;
		@(negedge clk);
		q_warp = cs_w; #1;
		if (q_exec !== 32'h0000_FFFF || warp_stage[cs_w] !== 2'd3)
			fail("mesh_launch");
		clear_all_warps();

		if (errors == 0) begin
			$display("PASS atg_su_sched_dual_init");
			$finish;
		end else begin
			$display("FAIL atg_su_sched_dual_init errors=%0d", errors);
			$fatal(1);
		end
	end

	initial begin
		#200000;
		$display("FAIL atg_su_sched_dual_init timeout");
		$fatal(1);
	end
endmodule

`default_nettype wire
