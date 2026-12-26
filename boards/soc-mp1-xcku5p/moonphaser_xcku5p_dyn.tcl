## Moonphaser SoC v1 — HamGeek XCKU5P Dynamic/Conditional Constraints (Unmanaged Tcl)
## Copyright (C) 2026 Awe Morris
## SPDX-License-Identifier: Zlib
##
## Must be loaded with: read_xdc -unmanaged moonphaser_xcku5p_dyn.tcl
## Handles all optional blocks (ENABLE_GPU, ENABLE_PCIERP, ENABLE_JTAG_DEBUG,
## MP1_NO_PCIERP_PORTS) with zero empty-object warnings across all combinations.

## ============================================================================
## Conditional Clocks
## ============================================================================
## JTAG BSCANE2 TCK (30 MHz max: USER2 GPU debug + USER3 SoC debug when enabled)
set _tck_pin [get_pins -quiet -hier -filter {NAME =~ *u_jtag/bscan/TCK}]
if {[llength $_tck_pin] > 0} {
	create_clock -name tck -period 33.333 $_tck_pin
}
set _tck_dbg_pin [get_pins -quiet -hier -filter {NAME =~ *u_jtag_dbg/bscan_dbg/TCK}]
if {[llength $_tck_dbg_pin] > 0} {
	create_clock -name tck_dbg -period 33.333 $_tck_dbg_pin
}

## PCIe Gen3 x4 100 MHz differential reference clock (GTY Quad X0Y15 / PCIE4 X0Y0)
if {[llength [get_ports -quiet pcie_refclk_p]] > 0} {
	create_clock -name pcie_refclk -period 10.000 [get_ports pcie_refclk_p]
	set_property PACKAGE_PIN AB7 [get_ports pcie_refclk_p]
}

## ============================================================================
## Bounded CDC Constraints (set_max_delay -datapath_only + 27 Gray set_bus_skew)
## ============================================================================
## Active CDC pairs are constrained with clock-to-clock set_max_delay -datapath_only
## instead of set_clock_groups -asynchronous (which would silently override
## set_max_delay in Vivado). Gray-coded pointer/counter crossings additionally
## enforce set_bus_skew strictly below one period of the faster clock.

set _per_clk      [get_clocks -quiet -of_objects [get_pins -quiet -hier -filter {NAME =~ *u_clk/mmcm_soc/CLKOUT2}]]
set _cpu_clk      [get_clocks -quiet -of_objects [get_pins -quiet -hier -filter {NAME =~ *u_clk/mmcm_soc/CLKOUT1}]]
set _gpu_clk      [get_clocks -quiet -of_objects [get_pins -quiet -hier -filter {NAME =~ *u_clk/mmcm_soc/CLKOUT0}]]
set _ui_clk       [get_clocks -quiet mmcm_clkout0]
set _gtx_clk      [get_clocks -quiet -of_objects [get_pins -quiet -hier -filter {NAME =~ *u_clk/mmcm_px_eth/CLKOUT2}]]
set _eth_rx_clk   [get_clocks -quiet eth_rx_clk]
set _pclk_clk     [get_clocks -quiet -of_objects [get_pins -quiet -hier -filter {NAME =~ *u_clk/mmcm_px_eth/CLKOUT1}]]
set _pclk5_clk    [get_clocks -quiet -of_objects [get_pins -quiet -hier -filter {NAME =~ *u_clk/mmcm_px_eth/CLKOUT3}]]
set _tck_clk      [get_clocks -quiet tck]
set _tck_dbg_clk  [get_clocks -quiet tck_dbg]
set _pcie_ref_clk [get_clocks -quiet pcie_refclk]
set _pcie_usr_clk [get_clocks -quiet -of_objects [get_pins -quiet -hier -filter {NAME =~ *u_pcie_rp/*user_clk*}]]

## Read required MMCM clock periods; abort build if any clock period cannot be resolved
proc _mp1_req_period {clk_obj name} {
	if {[llength $clk_obj] == 0} {
		error "moonphaser_xcku5p_dyn.tcl: failed to resolve clock '$name' (get_clocks returned empty)"
	}
	set _p [get_property -quiet PERIOD [lindex $clk_obj 0]]
	if {$_p eq "" || ![string is double -strict $_p] || $_p <= 0.0} {
		error "moonphaser_xcku5p_dyn.tcl: failed to read valid PERIOD for clock '$name' (got '$_p')"
	}
	return [format "%.3f" $_p]
}

set _cpu_period [_mp1_req_period $_cpu_clk "cpu_clk"]
set _per_period [_mp1_req_period $_per_clk "periph_clk"]

## Scale per->cpu max_delay and u_cpu_cdc Gray bus_skew from $_cpu_period
## (_cpu_cdc_skew = min($_cpu_period, 5.000): 5.000 ns @ 200 MHz, 3.333 ns @ 300 MHz, 2.500 ns @ 400 MHz)
set _per_to_cpu_max [expr {$_cpu_period <= 3.0 ? 4.000 : 5.000}]
set _cpu_cdc_skew   [format "%.3f" [expr {$_cpu_period < 5.000 ? $_cpu_period : 5.000}]]

puts "INFO: \[moonphaser_xcku5p_dyn.tcl\] cpu_clk=${_cpu_period} ns, periph_clk=${_per_period} ns, per_to_cpu_max=${_per_to_cpu_max} ns, cpu_cdc_skew=${_cpu_cdc_skew} ns"

proc _mp1_max_delay {src dst val} {
	if {[llength $src] > 0 && [llength $dst] > 0} {
		set_max_delay -datapath_only -from $src -to $dst $val
	}
}

proc _mp1_bus_skew {src_pat dst_pat val} {
	set _s [get_cells -quiet -hier -filter "NAME =~ $src_pat"]
	set _d [get_cells -quiet -hier -filter "NAME =~ $dst_pat"]
	if {[llength $_s] > 0 && [llength $_d] > 0} {
		set_bus_skew -from $_s -to $_d $val
	}
}

## Core active CDC clock pairs
_mp1_max_delay $_per_clk     $_cpu_clk     $_per_to_cpu_max
_mp1_max_delay $_cpu_clk     $_per_clk     $_per_period
_mp1_max_delay $_per_clk     $_ui_clk       5.000
_mp1_max_delay $_ui_clk      $_per_clk     $_per_period
_mp1_max_delay $_per_clk     $_gtx_clk      8.000
_mp1_max_delay $_gtx_clk     $_per_clk      8.000
_mp1_max_delay $_per_clk     $_eth_rx_clk   8.000
_mp1_max_delay $_eth_rx_clk  $_per_clk      8.000
_mp1_max_delay $_tck_dbg_clk $_per_clk     $_per_period
_mp1_max_delay $_per_clk     $_tck_dbg_clk 10.000

## GPU clock pairs (when ENABLE_GPU=1) or false paths on unused GPU/HDMI clocks (when ENABLE_GPU=0)
set _has_gpu [expr {[llength [get_cells -quiet -hier -filter {NAME =~ *g_gpu.u_gpu*}]] > 0}]
if {$_has_gpu} {
	_mp1_max_delay $_per_clk  $_gpu_clk  5.000
	_mp1_max_delay $_gpu_clk  $_per_clk $_per_period
	_mp1_max_delay $_gpu_clk  $_pclk_clk 10.000
	_mp1_max_delay $_pclk_clk $_gpu_clk   5.000
	_mp1_max_delay $_gpu_clk  $_tck_clk  10.000
	_mp1_max_delay $_tck_clk  $_gpu_clk  10.000
} else {
	if {[llength $_gpu_clk] > 0} {
		set_false_path -from $_gpu_clk
		set_false_path -to   $_gpu_clk
	}
	if {[llength $_pclk_clk] > 0 && [llength $_per_clk] > 0} {
		set_false_path -from $_pclk_clk -to $_per_clk
		set_false_path -from $_per_clk  -to $_pclk_clk
	}
	if {[llength $_pclk5_clk] > 0 && [llength $_per_clk] > 0} {
		set_false_path -from $_pclk5_clk -to $_per_clk
		set_false_path -from $_per_clk   -to $_pclk5_clk
	}
}

## PCIe RP clock pairs (when ENABLE_PCIERP=1) or isolated pcie_refclk group (when unused)
if {[llength $_pcie_usr_clk] > 0} {
	_mp1_max_delay $_per_clk      $_pcie_usr_clk  4.000
	_mp1_max_delay $_pcie_usr_clk $_per_clk      $_per_period
	_mp1_max_delay $_pcie_usr_clk $_cpu_clk      $_per_to_cpu_max
} elseif {[llength $_pcie_ref_clk] > 0} {
	set_clock_groups -asynchronous -group $_pcie_ref_clk
}

## 27 Gray-code CDC bus skew constraints
## 1..10: u_cpu_cdc (5 AXI4 channels x 2 directions, 4-bit Gray; min(cpu_period, 5.000) ns)
foreach _ch {aw ar b g_dist.w g_dist.r} {
	_mp1_bus_skew "u_cpu_cdc/${_ch}/w_gray_reg\[*\]" "u_cpu_cdc/${_ch}/r_wgray1_reg\[*\]" $_cpu_cdc_skew
	_mp1_bus_skew "u_cpu_cdc/${_ch}/r_gray_reg\[*\]" "u_cpu_cdc/${_ch}/w_rgray1_reg\[*\]" $_cpu_cdc_skew
}

## 11..20: u_mig/u_cdc (5 AXI4 channels x 2 directions, 5-bit Gray; 3.0 ns)
foreach _ch {aw ar b g_dist.w g_dist.r} {
	_mp1_bus_skew "u_mig/u_cdc/${_ch}/w_gray_reg\[*\]" "u_mig/u_cdc/${_ch}/r_wgray1_reg\[*\]" 3.000
	_mp1_bus_skew "u_mig/u_cdc/${_ch}/r_gray_reg\[*\]" "u_mig/u_cdc/${_ch}/w_rgray1_reg\[*\]" 3.000
}

## 21..24: u_eth TX & RX async FIFOs (12-bit / 11-bit Gray; 8.0 ns)
_mp1_bus_skew {u_eth/u_tx_cdc/g_w_srst.w_gray_reg[*]} {u_eth/u_tx_cdc/r_wgray1_reg[*]}          8.000
_mp1_bus_skew {u_eth/u_tx_cdc/r_gray_reg[*]}          {u_eth/u_tx_cdc/g_w_srst.w_rgray1_reg[*]} 8.000
_mp1_bus_skew {u_eth/u_rx_cdc/g_w_arst.w_gray_reg[*]} {u_eth/u_rx_cdc/r_wgray1_reg[*]}          8.000
_mp1_bus_skew {u_eth/u_rx_cdc/r_gray_reg[*]}          {u_eth/u_rx_cdc/g_w_arst.w_rgray1_reg[*]} 8.000

## 25..27: u_eth TX EOF, TX wire-done, and RX speed Gray counters (12-bit / 14-bit; 8.0 ns)
_mp1_bus_skew {u_eth/tx_eof_gray_q_reg[*]}       {u_eth/tx_eof_g1_reg[*]}       8.000
_mp1_bus_skew {u_eth/tx_wire_done_gray_q_reg[*]} {u_eth/tx_wire_done_g1_reg[*]} 8.000
_mp1_bus_skew {u_eth/rx_spd_gray_q_reg[*]}       {u_eth/rx_spd_g1_reg[*]}       8.000

## ============================================================================
## HDMI0 TMDS 10:1 DDR Serializer Multicycle Handoff (pclk 25 MHz -> pclk_5x 125 MHz)
## ============================================================================
set _tmds_sh [get_cells -quiet -hier -filter {NAME =~ *tmds_sh_reg*}]
if {[llength $_pclk_clk] > 0 && [llength $_tmds_sh] > 0} {
	set_multicycle_path -setup 2 -end -from $_pclk_clk -to $_tmds_sh
	set_multicycle_path -hold  1 -end -from $_pclk_clk -to $_tmds_sh
}

## ============================================================================
## PCIe Gen3 x4 Root Port Physical Pins (only when PCIe ports are present)
## ============================================================================
if {[llength [get_ports -quiet pcie_perst_n]] > 0} {
	set_property -dict { PACKAGE_PIN F22 IOSTANDARD LVCMOS18 PULLUP true } [get_ports pcie_perst_n]
	set_false_path -from [get_ports pcie_perst_n]
}
if {[llength [get_ports -quiet {pcie_txp[0]}]] > 0} {
	set_property PACKAGE_PIN AC5 [get_ports {pcie_txp[0]}]
	set_property PACKAGE_PIN AD7 [get_ports {pcie_txp[1]}]
	set_property PACKAGE_PIN AE9 [get_ports {pcie_txp[2]}]
	set_property PACKAGE_PIN AF7 [get_ports {pcie_txp[3]}]
	set_property PACKAGE_PIN AB2 [get_ports {pcie_rxp[0]}]
	set_property PACKAGE_PIN AD2 [get_ports {pcie_rxp[1]}]
	set_property PACKAGE_PIN AE4 [get_ports {pcie_rxp[2]}]
	set_property PACKAGE_PIN AF2 [get_ports {pcie_rxp[3]}]
}

## ============================================================================
## GPU-Only Reset & Diagnostic False Paths (only when ENABLE_GPU=1)
## ============================================================================
set _gpu_crst [get_cells -quiet -hier -filter {NAME =~ *st_crst_n_r_reg*}]
if {[llength $_gpu_crst] > 0} {
	set_false_path -from $_gpu_crst
}
set _gpu_diag1 [get_cells -quiet -hier -filter {NAME =~ *diag_pipe_fsm_r_reg* && IS_SEQUENTIAL}]
if {[llength $_gpu_diag1] > 0} {
	set_false_path -to $_gpu_diag1
}
set _gpu_diag2 [get_cells -quiet -hier -filter {NAME =~ *diag_pfsm_p_reg* && IS_SEQUENTIAL}]
if {[llength $_gpu_diag2] > 0} {
	set_false_path -to $_gpu_diag2
}
