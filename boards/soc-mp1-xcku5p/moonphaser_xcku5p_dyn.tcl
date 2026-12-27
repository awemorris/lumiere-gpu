## Moonphaser SoC v1 — HamGeek XCKU5P Dynamic/Conditional Constraints (Unmanaged Tcl)
## Copyright (C) 2026 Awe Morris
## SPDX-License-Identifier: Zlib
##
## Must be loaded with: read_xdc -unmanaged moonphaser_xcku5p_dyn.tcl
## Handles all optional blocks (ENABLE_GPU, ENABLE_ETH, ENABLE_PCIERP,
## ENABLE_JTAG_DEBUG, MP1_NO_PCIERP_PORTS) with zero empty-object warnings
## across all combinations.

## ============================================================================
## Conditional Clocks & Ethernet GMII I/O Timing
## ============================================================================
## RTL8211EG GMII clocks & I/O delays (only when ENABLE_ETH=1)
set _has_eth [expr {[llength [get_cells -quiet -hier -filter {NAME =~ *g_eth.u_eth*}]] > 0}]
if {$_has_eth} {
	## RTL8211EG GMII RX Clock (125 MHz @ 1000BASE-T, HDGC pin D14, Bank 87, VCCO_87 = +3.3V)
	create_clock -name eth_rx_clk -period 8.000 [get_ports eth_rx_clk]
	## GMII 1000BASE-T I/O timing constraints (Realtek RTL8211E(G) Datasheet Rev 1.6,
	## Section 10.6.4 Table 64, p. 62: RX tGSUT>=2.5ns -> max_in=8.0-2.5=5.5ns,
	## RX tGHTT>=0.5ns -> min_in=0.5ns; TX tGSUR>=2.0ns, tGHTR>=0.0ns)
	create_generated_clock -name eth_gtx_clk_out -divide_by 1 -invert \
		-source [get_pins -quiet -hier -filter {NAME =~ *u_clk/mmcm_px_eth/CLKOUT2}] \
		[get_ports eth_gtx_clk]
	set_output_delay -clock eth_gtx_clk_out -max 2.000 [get_ports {eth_tx_en eth_tx_er eth_txd[*]}]
	set_output_delay -clock eth_gtx_clk_out -min 0.000 [get_ports {eth_tx_en eth_tx_er eth_txd[*]}]
	set_input_delay  -clock eth_rx_clk -max 5.500 [get_ports {eth_rx_dv eth_rx_er eth_rxd[*]}]
	set_input_delay  -clock eth_rx_clk -min 0.500 [get_ports {eth_rx_dv eth_rx_er eth_rxd[*]}]
	set_false_path -to   [get_ports eth_rst_n]
	## eth_tx_clk (25 MHz MII) is synchronized via 2-FF ASYNC_REG in eth_gtx_clk (125 MHz)
	set_false_path -from [get_ports eth_tx_clk]
}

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
set _ddr4_cells [get_cells -quiet -hier -filter {NAME =~ *u_mig/u_ddr4}]
if {[llength $_ddr4_cells] != 1} {
	error "moonphaser_xcku5p_dyn.tcl: expected exactly 1 DDR4 IP cell (*u_mig/u_ddr4), found [llength $_ddr4_cells]"
}
set _ddr4_is_bb [expr {[llength $_ui_clk] == 0 && [get_property -quiet IS_BLACKBOX [lindex $_ddr4_cells 0]] eq "1"}]
if {$_ddr4_is_bb} {
	puts "INFO: \[moonphaser_xcku5p_dyn.tcl\] DDR4 IP cell [lindex $_ddr4_cells 0] is a blackbox; deferring ddr4_ui_clk constraints until IP link"
	set _ui_period $_per_period
} else {
	set _ui_period [_mp1_req_period $_ui_clk "ddr4_ui_clk"]
}

## Continuously scale CDC max_delay (0.9x bound, strictly < bound) and Gray bus_skew
## (0.75x faster clock period, strictly < fast_clk_period):
##   _cpu_cdc_skew   = min(5.000, min(cpu_period, per_period) * 0.75)
##                     -> 3.750 ns @ 200 MHz, 2.500 ns @ 300 MHz, 1.875 ns @ 400 MHz
##   _mig_cdc_skew   = min(ui_period, per_period) * 0.75 -> 2.250 ns @ 333.33 MHz ui_clk
##   _eth_cdc_skew   = min(8.000, per_period) * 0.75     -> 6.000 ns @ 125 MHz GMII
##   _per_to_cpu_max = min(min(cpu_period, per_period) * 0.9, 4.500)
##                     -> 4.500 ns @ 200 MHz, 3.000 ns @ 300 MHz, 2.250 ns @ 400 MHz
##   _to_per_max     = per_period * 0.9                  -> 9.000 ns @ 100 MHz
##   _per_to_ui_max  = min(per_period, ui_period) * 0.9  -> 2.700 ns @ 333.33 MHz ui_clk
##   _eth_max_delay  = min(per_period, 8.000) * 0.9      -> 7.200 ns @ 125 MHz GMII
##   _per_to_tck_max = min(per_period, 33.333) * 0.9     -> 9.000 ns @ 100 MHz
set _fast_cpu_per   [expr {$_cpu_period < $_per_period ? $_cpu_period : $_per_period}]
set _fast_ui_per    [expr {$_ui_period  < $_per_period ? $_ui_period  : $_per_period}]
set _fast_eth_per   [expr {8.000        < $_per_period ? 8.000        : $_per_period}]
set _fast_tck_per   [expr {33.333       < $_per_period ? 33.333       : $_per_period}]

set _cpu_cdc_skew   [format "%.3f" [expr {($_fast_cpu_per * 0.75) < 5.000 ? ($_fast_cpu_per * 0.75) : 5.000}]]
set _mig_cdc_skew   [format "%.3f" [expr {$_fast_ui_per  * 0.75}]]
set _eth_cdc_skew   [format "%.3f" [expr {$_fast_eth_per * 0.75}]]

set _per_to_cpu_max [format "%.3f" [expr {($_fast_cpu_per * 0.90) < 4.500 ? ($_fast_cpu_per * 0.90) : 4.500}]]
set _to_per_max     [format "%.3f" [expr {$_per_period   * 0.90}]]
set _per_to_ui_max  [format "%.3f" [expr {$_fast_ui_per  * 0.90}]]
set _eth_max_delay  [format "%.3f" [expr {$_fast_eth_per * 0.90}]]
set _per_to_tck_max [format "%.3f" [expr {$_fast_tck_per * 0.90}]]

puts "INFO: \[moonphaser_xcku5p_dyn.tcl\] has_eth=${_has_eth}, cpu=${_cpu_period}ns, per=${_per_period}ns, ui=${_ui_period}ns, per_to_cpu=${_per_to_cpu_max}ns, to_per=${_to_per_max}ns, per_to_ui=${_per_to_ui_max}ns, cpu_skew=${_cpu_cdc_skew}ns, mig_skew=${_mig_cdc_skew}ns, eth_skew=${_eth_cdc_skew}ns"

proc _mp1_max_delay {src dst val} {
	if {[llength $src] > 0 && [llength $dst] > 0} {
		set_max_delay -datapath_only -from $src -to $dst $val
	}
}

proc _mp1_get_cells_by_sub {sub} {
	## Strip bracketed indices for the Vivado -filter wildcard (Vivado 2026.1
	## -filter treats [0] literally and rejects \[0\]), then match exact
	## literal substring in Tcl.
	regsub -all {\[[^\]]*\]} $sub {*} filt_pat
	set cands [get_cells -quiet -hier -filter "NAME =~ *${filt_pat}*"]
	set matched [list]
	foreach c $cands {
		set cn [get_property -quiet NAME $c]
		if {$cn eq ""} { set cn $c }
		if {[string first $sub $cn] >= 0} {
			lappend matched $c
		}
	}
	return $matched
}

proc _mp1_bus_skew {src_pat dst_pat val} {
	set _s [get_cells -quiet -hier -filter "NAME =~ $src_pat"]
	set _d [get_cells -quiet -hier -filter "NAME =~ $dst_pat"]
	if {[llength $_s] > 0 && [llength $_d] > 0} {
		set_bus_skew -from $_s -to $_d $val
	}
}

proc _mp1_bus_skew_sub {src_sub dst_sub val} {
	set _s [_mp1_get_cells_by_sub $src_sub]
	set _d [_mp1_get_cells_by_sub $dst_sub]
	if {[llength $_s] == 0 || [llength $_d] == 0} {
		error "moonphaser_xcku5p_dyn.tcl: bus_skew endpoints missing (src '$src_sub'=[llength $_s], dst '$dst_sub'=[llength $_d])"
	}
	set_bus_skew -from $_s -to $_d $val
}

## Core active CDC clock pairs (strictly < domain period bound)
_mp1_max_delay $_per_clk     $_cpu_clk     $_per_to_cpu_max
_mp1_max_delay $_cpu_clk     $_per_clk     $_to_per_max
_mp1_max_delay $_per_clk     $_ui_clk      $_per_to_ui_max
_mp1_max_delay $_ui_clk      $_per_clk     $_to_per_max
_mp1_max_delay $_tck_dbg_clk $_per_clk     $_to_per_max
_mp1_max_delay $_per_clk     $_tck_dbg_clk $_per_to_tck_max

## Ethernet CDC clock pairs (when ENABLE_ETH=1) or false path on unused gtx_clk (when ENABLE_ETH=0)
if {$_has_eth} {
	_mp1_max_delay $_per_clk     $_gtx_clk      $_eth_max_delay
	_mp1_max_delay $_gtx_clk     $_per_clk      $_eth_max_delay
	_mp1_max_delay $_per_clk     $_eth_rx_clk   $_eth_max_delay
	_mp1_max_delay $_eth_rx_clk  $_per_clk      $_eth_max_delay
} else {
	if {[llength $_gtx_clk] > 0} {
		set_false_path -from $_gtx_clk
		set_false_path -to   $_gtx_clk
	}
}

## GPU clock pairs (when ENABLE_GPU=1) or false paths on unused GPU/HDMI clocks (when ENABLE_GPU=0)
set _has_gpu [expr {[llength [get_cells -quiet -hier -filter {NAME =~ *g_gpu.u_gpu*}]] > 0}]
if {$_has_gpu} {
	set _gpu_period  [_mp1_req_period $_gpu_clk  "gpu_clk"]
	set _pclk_period [_mp1_req_period $_pclk_clk "pclk"]
	set _tck_period  [_mp1_req_period $_tck_clk  "tck"]

	set _fast_gpu_per  [expr {$_gpu_period < $_per_period  ? $_gpu_period : $_per_period}]
	set _fast_gpu_pclk [expr {$_gpu_period < $_pclk_period ? $_gpu_period : $_pclk_period}]
	set _fast_gpu_tck  [expr {$_gpu_period < $_tck_period  ? $_gpu_period : $_tck_period}]
	set _fast_ui_gpu   [expr {$_ui_period  < $_gpu_period  ? $_ui_period  : $_gpu_period}]

	set _gpu_cdc_skew   [format "%.3f" [expr {$_fast_gpu_per  * 0.75}]]
	set _dc_cdc_skew    [format "%.3f" [expr {$_fast_gpu_pclk * 0.75}]]
	set _per_to_gpu_max [format "%.3f" [expr {$_fast_gpu_per  * 0.90}]]
	set _gpu_pclk_max   [format "%.3f" [expr {$_fast_gpu_pclk * 0.90}]]
	set _gpu_tck_max    [format "%.3f" [expr {$_fast_gpu_tck  * 0.90}]]
	set _ui_to_gpu_max  [format "%.3f" [expr {$_fast_ui_gpu   * 0.90}]]

	puts "INFO: \[moonphaser_xcku5p_dyn.tcl\] has_gpu=1, gpu=${_gpu_period}ns, pclk=${_pclk_period}ns, tck=${_tck_period}ns, per_to_gpu=${_per_to_gpu_max}ns, gpu_to_per=${_to_per_max}ns, gpu_pclk=${_gpu_pclk_max}ns, gpu_tck=${_gpu_tck_max}ns, ui_to_gpu=${_ui_to_gpu_max}ns, gpu_skew=${_gpu_cdc_skew}ns, dc_skew=${_dc_cdc_skew}ns"

	_mp1_max_delay $_per_clk  $_gpu_clk  $_per_to_gpu_max
	_mp1_max_delay $_gpu_clk  $_per_clk  $_to_per_max
	_mp1_max_delay $_gpu_clk  $_pclk_clk $_gpu_pclk_max
	_mp1_max_delay $_pclk_clk $_gpu_clk  $_gpu_pclk_max
	_mp1_max_delay $_gpu_clk  $_tck_clk  $_gpu_tck_max
	_mp1_max_delay $_tck_clk  $_gpu_clk  $_gpu_tck_max
	_mp1_max_delay $_ui_clk   $_gpu_clk  $_ui_to_gpu_max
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

## Gray-code CDC bus skew constraints (20 core + 7 ETH when ENABLE_ETH=1; all 0.75x fast clock period)
## 1..10: u_cpu_cdc (5 AXI4 channels x 2 directions, 4-bit Gray; _cpu_cdc_skew = min(5.0, fast_cpu_per*0.75))
foreach _ch {aw ar b g_dist.w g_dist.r} {
	_mp1_bus_skew "u_cpu_cdc/${_ch}/w_gray_reg\[*\]" "u_cpu_cdc/${_ch}/r_wgray1_reg\[*\]" $_cpu_cdc_skew
	_mp1_bus_skew "u_cpu_cdc/${_ch}/r_gray_reg\[*\]" "u_cpu_cdc/${_ch}/w_rgray1_reg\[*\]" $_cpu_cdc_skew
}

## 11..20: u_mig/u_cdc (5 AXI4 channels x 2 directions, 5-bit Gray; _mig_cdc_skew = fast_ui_per*0.75 = 2.250 ns)
if {!$_ddr4_is_bb} {
	foreach _ch {aw ar b g_dist.w g_dist.r} {
		_mp1_bus_skew "u_mig/u_cdc/${_ch}/w_gray_reg\[*\]" "u_mig/u_cdc/${_ch}/r_wgray1_reg\[*\]" $_mig_cdc_skew
		_mp1_bus_skew "u_mig/u_cdc/${_ch}/r_gray_reg\[*\]" "u_mig/u_cdc/${_ch}/w_rgray1_reg\[*\]" $_mig_cdc_skew
	}
}

if {$_has_eth} {
	## 21..24: g_eth.u_eth TX & RX async FIFOs (12-bit / 11-bit Gray; _eth_cdc_skew = fast_eth_per*0.75 = 6.000 ns)
	_mp1_bus_skew {g_eth.u_eth/u_tx_cdc/g_w_srst.w_gray_reg[*]} {g_eth.u_eth/u_tx_cdc/r_wgray1_reg[*]}          $_eth_cdc_skew
	_mp1_bus_skew {g_eth.u_eth/u_tx_cdc/r_gray_reg[*]}          {g_eth.u_eth/u_tx_cdc/g_w_srst.w_rgray1_reg[*]} $_eth_cdc_skew
	_mp1_bus_skew {g_eth.u_eth/u_rx_cdc/g_w_arst.w_gray_reg[*]} {g_eth.u_eth/u_rx_cdc/r_wgray1_reg[*]}          $_eth_cdc_skew
	_mp1_bus_skew {g_eth.u_eth/u_rx_cdc/r_gray_reg[*]}          {g_eth.u_eth/u_rx_cdc/g_w_arst.w_rgray1_reg[*]} $_eth_cdc_skew

	## 25..27: g_eth.u_eth TX EOF, TX wire-done, and RX speed Gray counters (12-bit / 14-bit; _eth_cdc_skew = 6.000 ns)
	_mp1_bus_skew {g_eth.u_eth/tx_eof_gray_q_reg[*]}       {g_eth.u_eth/tx_eof_g1_reg[*]}       $_eth_cdc_skew
	_mp1_bus_skew {g_eth.u_eth/tx_wire_done_gray_q_reg[*]} {g_eth.u_eth/tx_wire_done_g1_reg[*]} $_eth_cdc_skew
	_mp1_bus_skew {g_eth.u_eth/rx_spd_gray_q_reg[*]}       {g_eth.u_eth/rx_spd_g1_reg[*]}       $_eth_cdc_skew
}

if {$_has_gpu} {
	## GPU Gray-code CDC bus skew constraints (22 pairs: 10 BAR0 + 10 MEM + 2 DC pixel FIFO; all 0.75x fast clock period)
	foreach _ch {aw w b ar r} {
		_mp1_bus_skew "g_gpu.u_gpu_bar0_cdc/${_ch}/w_gray_reg\[*\]" "g_gpu.u_gpu_bar0_cdc/${_ch}/r_wgray1_reg\[*\]" $_gpu_cdc_skew
		_mp1_bus_skew "g_gpu.u_gpu_bar0_cdc/${_ch}/r_gray_reg\[*\]" "g_gpu.u_gpu_bar0_cdc/${_ch}/w_rgray1_reg\[*\]" $_gpu_cdc_skew
	}
	foreach _ch {aw ar b g_dist.w g_dist.r} {
		_mp1_bus_skew "g_gpu.u_gpu_mem_cdc/${_ch}/w_gray_reg\[*\]" "g_gpu.u_gpu_mem_cdc/${_ch}/r_wgray1_reg\[*\]" $_gpu_cdc_skew
		_mp1_bus_skew "g_gpu.u_gpu_mem_cdc/${_ch}/r_gray_reg\[*\]" "g_gpu.u_gpu_mem_cdc/${_ch}/w_rgray1_reg\[*\]" $_gpu_cdc_skew
	}
	set _has_dc_block [expr {[llength [get_cells -quiet -hier -filter {NAME =~ *g_gpu.u_gpu/g_dc*}]] > 0}]
	if {$_has_dc_block} {
		set _dc_px_cells [_mp1_get_cells_by_sub {g_gpu.u_gpu/g_dc.g_dc_inst[0].dc/pixels}]
		if {[llength $_dc_px_cells] == 0} {
			error "moonphaser_xcku5p_dyn.tcl: display controller (*g_gpu.u_gpu/g_dc*) present but pixel FIFO (g_gpu.u_gpu/g_dc.g_dc_inst\[0\].dc/pixels) not found"
		}
		_mp1_bus_skew_sub {g_gpu.u_gpu/g_dc.g_dc_inst[0].dc/pixels/w_gray_reg} {g_gpu.u_gpu/g_dc.g_dc_inst[0].dc/pixels/r_wgray1_reg} $_dc_cdc_skew
		_mp1_bus_skew_sub {g_gpu.u_gpu/g_dc.g_dc_inst[0].dc/pixels/r_gray_reg} {g_gpu.u_gpu/g_dc.g_dc_inst[0].dc/pixels/w_rgray1_reg} $_dc_cdc_skew
	}
}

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
if {$_has_gpu} {
	puts "INFO: \[moonphaser_xcku5p_dyn.tcl\] gpu_fp_cells st_crst_n_r=[llength $_gpu_crst] diag_pipe_fsm_r=[llength $_gpu_diag1] diag_pfsm_p=[llength $_gpu_diag2]"
}
