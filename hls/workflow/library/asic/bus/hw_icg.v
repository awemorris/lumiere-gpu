/*
 * hw_icg: Integrated Clock Gating (ICG) wrapper (Verilog-2005).
 *
 * Provides a glitch-free latch-based clock gate with a DFT test-enable
 * bypass port (`te`, typically wired to `dft_cg_en`).
 * Under SYNTH_ASIC, replace or map to the target PDK ICG standard cell
 * (e.g., ICGxN / CKGTPLT) via synthesis attributes or cell instantiation.
 */
module hw_icg (
	input  wire clk,
	input  wire en,
	input  wire te,
	output wire gclk
);
	reg en_latch;

	/* verilator lint_off LATCH */
	always @(clk or en or te) begin
		if (!clk) begin
			en_latch <= en | te;
		end
	end
	/* verilator lint_on LATCH */

	assign gclk = clk & en_latch;
endmodule
