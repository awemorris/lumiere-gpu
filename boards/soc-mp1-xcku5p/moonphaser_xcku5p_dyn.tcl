## Moonphaser SoC v1 — HamGeek XCKU5P Dynamic/Conditional Constraints (Unmanaged Tcl)
## Copyright (C) 2026 Awe Morris
## SPDX-License-Identifier: Zlib
##
## Must be loaded with: read_xdc -unmanaged moonphaser_xcku5p_dyn.tcl
## Handles all optional blocks (ENABLE_GPU, ENABLE_PCIERP, ENABLE_JTAG_DEBUG,
## MP1_NO_PCIERP_PORTS) with zero empty-object warnings across all 8 combinations.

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

## Asynchronous clock domain groups (built dynamically from active clocks only;
## uses list expansion {*} so Vivado clock collections are never stringified)
set _cg_args {}
foreach _grp [list \
	[get_clocks -quiet -include_generated_clocks ddr4_clk] \
	[get_clocks -quiet -include_generated_clocks pcie_refclk] \
	[get_clocks -quiet -of_objects [get_pins -quiet -hier -filter {NAME =~ *u_clk/mmcm_soc/CLKOUT0}]] \
	[get_clocks -quiet -of_objects [get_pins -quiet -hier -filter {NAME =~ *u_clk/mmcm_soc/CLKOUT1}]] \
	[get_clocks -quiet -of_objects [get_pins -quiet -hier -filter {NAME =~ *u_clk/mmcm_soc/CLKOUT2}]] \
	[get_clocks -quiet -include_generated_clocks -of_objects [get_pins -quiet -hier -filter {NAME =~ *u_clk/mmcm_px_eth/CLKOUT1 || NAME =~ *u_clk/mmcm_px_eth/CLKOUT3}]] \
	[get_clocks -quiet -of_objects [get_pins -quiet -hier -filter {NAME =~ *u_clk/mmcm_px_eth/CLKOUT2}]] \
	[get_clocks -quiet eth_rx_clk] \
	[get_clocks -quiet tck] \
	[get_clocks -quiet tck_dbg] \
] {
	if {[llength $_grp] > 0} {
		lappend _cg_args -group $_grp
	}
}
if {[llength $_cg_args] >= 4} {
	set_clock_groups -asynchronous {*}$_cg_args
}

## HDMI0 TMDS 10:1 DDR serializer multicycle handoff (pclk 25 MHz -> pclk_5x 125 MHz)
set _pclk_clk [get_clocks -quiet -of_objects [get_pins -quiet -hier -filter {NAME =~ *u_clk/mmcm_px_eth/CLKOUT1}]]
set _tmds_sh  [get_cells -quiet -hier -filter {NAME =~ *tmds_sh_reg*}]
if {[llength $_pclk_clk] > 0 && [llength $_tmds_sh] > 0} {
	set_multicycle_path -setup 2 -end -from $_pclk_clk -to $_tmds_sh
	set_multicycle_path -hold  1 -end -from $_pclk_clk -to $_tmds_sh
}

## PCIe Gen3 x4 Root Port physical pins (only when PCIe ports are present)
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

## GPU-only reset & diagnostic false paths (only when ENABLE_GPU=1)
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
