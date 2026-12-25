/*
 * Moonphaser SoC v1 — Active-Low Cooling Fan PWM Output Stage
 * Copyright (C) 2026 Awe Morris
 *
 * SPDX-License-Identifier: Zlib
 */

/*
 * mp_fan_pwm_out:
 *   Shared board-top output stage for active-low fan PWM on HamGeek XCKU5P
 *   (0 = full speed, 1 = stopped/min). Forces 0 whenever !periph_rst_n
 *   (covers reset and unlocked MMCM). Instantiated identically by both
 *   moonphaser_xcku5p_top and mp_fan_pwm_tb.
 */

`timescale 1ns / 1ps
`default_nettype none

module mp_fan_pwm_out (
	input  wire periph_rst_n,
	input  wire sys_fan_pwm_i,
	output wire fan_pwm_o
);
	assign fan_pwm_o = periph_rst_n ? ~sys_fan_pwm_i : 1'b0;
endmodule

`default_nettype wire
