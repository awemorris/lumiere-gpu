## Moonphaser SoC v1 — HamGeek XCKU5P (xcku5p-ffvb676-2-i) Constraints
## Copyright (C) 2026 Awe Morris
## SPDX-License-Identifier: Zlib
##
## Every PACKAGE_PIN and IOSTANDARD below is verified directly against:
##   - /home/awe/101069/XCKU5P售后资料/0-原理图/XCKU5P原理图.pdf (Date 11/10/2025)
##   - boards/xcku5p/atg_xcku5p_top.xdc & atg_xcku5p_top.BOARD_LOCAL_DRAM.xdc
##   - 8.SD卡读写测试/XCKU5P_sd.zip (pins.xdc)

## ============================================================================
## Primary Clocks
## ============================================================================
## 50 MHz single-ended oscillator (CLK_50M, U1, Bank 67, VCCO_67 = +ADJ = +1.8V)
create_clock -name sysclk -period 20.000 [get_ports sys_clk]
set_property -dict { PACKAGE_PIN E18 IOSTANDARD LVCMOS18 } [get_ports sys_clk]

## 100 MHz differential DDR4 reference clock (USER1_CLK_P/N, X1, Bank 65, VCCO_65 = +1.2V)
create_clock -name ddr4_clk -period 10.000 [get_ports ddr4_clk_p]
set_property PACKAGE_PIN T24 [get_ports ddr4_clk_p]
set_property IOSTANDARD DIFF_SSTL12 [get_ports ddr4_clk_p]
set_property IOSTANDARD DIFF_SSTL12 [get_ports ddr4_clk_n]

## RTL8211EG GMII RX Clock (125 MHz @ 1000BASE-T, HDGC pin D14, Bank 87, VCCO_87 = +3.3V)
create_clock -name eth_rx_clk -period 8.000 [get_ports eth_rx_clk]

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

## Asynchronous clock domain groups (built dynamically from active clocks only)
set _cg_cmd [list set_clock_groups -asynchronous]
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
		lappend _cg_cmd -group $_grp
	}
}
if {[llength $_cg_cmd] > 4} {
	eval $_cg_cmd
}

## HDMI0 TMDS 10:1 DDR serializer multicycle handoff (pclk 25 MHz -> pclk_5x 125 MHz)
set _pclk_clk [get_clocks -quiet -of_objects [get_pins -quiet -hier -filter {NAME =~ *u_clk/mmcm_px_eth/CLKOUT1}]]
set _tmds_sh  [get_cells -quiet -hier -filter {NAME =~ *tmds_sh_reg*}]
if {[llength $_pclk_clk] > 0 && [llength $_tmds_sh] > 0} {
	set_multicycle_path -setup 2 -end -from $_pclk_clk -to $_tmds_sh
	set_multicycle_path -hold  1 -end -from $_pclk_clk -to $_tmds_sh
}

## ============================================================================
## Reset Button, Status LEDs & Cooling Fan PWM
## ============================================================================
## K4 reset button (KEY_PL3, Bank 65, VCCO_65 = +1.2V, active-high)
set_property -dict { PACKAGE_PIN P19 IOSTANDARD LVCMOS12 } [get_ports cpu_reset]
set_false_path -from [get_ports cpu_reset]

## Status LEDs LED0..LED7 (Bank 67, VCCO_67 = +1.8V, active-high via SI2300 NFET)
set_property -dict { PACKAGE_PIN E16 IOSTANDARD LVCMOS18 } [get_ports {led[0]}]
set_property -dict { PACKAGE_PIN E17 IOSTANDARD LVCMOS18 } [get_ports {led[1]}]
set_property -dict { PACKAGE_PIN F15 IOSTANDARD LVCMOS18 } [get_ports {led[2]}]
set_property -dict { PACKAGE_PIN D15 IOSTANDARD LVCMOS18 } [get_ports {led[3]}]
set_property -dict { PACKAGE_PIN B16 IOSTANDARD LVCMOS18 } [get_ports {led[4]}]
set_property -dict { PACKAGE_PIN D18 IOSTANDARD LVCMOS18 } [get_ports {led[5]}]
set_property -dict { PACKAGE_PIN G15 IOSTANDARD LVCMOS18 } [get_ports {led[6]}]
set_property -dict { PACKAGE_PIN E22 IOSTANDARD LVCMOS18 } [get_ports {led[7]}]
set_false_path -to [get_ports {led[*]}]

## Cooling Fan PWM (Bank 67, VCCO_67 = +1.8V, active-low: 0 = full speed, 1 = stopped;
## XDC PULLDOWN applies post-config; pre-config safety is board HW PUDC_B 2K/+1.8V & R249 20K/GND)
set_property -dict { PACKAGE_PIN E15 IOSTANDARD LVCMOS18 PULLDOWN TRUE } [get_ports fan_pwm]
set_false_path -to [get_ports fan_pwm]

## ============================================================================
## UART0 (Board UART1 via CP2105 U10 VIO=+1.8V, Bank 67, VCCO_67 = +1.8V)
## ============================================================================
set_property -dict { PACKAGE_PIN G16 IOSTANDARD LVCMOS18 } [get_ports uart_tx]
set_property -dict { PACKAGE_PIN H16 IOSTANDARD LVCMOS18 } [get_ports uart_rx]
set_false_path -to   [get_ports uart_tx]
set_false_path -from [get_ports uart_rx]

## ============================================================================
## 4-bit SDIO MicroSD Card Slot J8 (Bank 84, VCCO_84 = +3.3V, 4.7K pull-ups)
## Note: Bank 84 physical rail is +3.3V (shared with hdmi_oe Y16 LVCMOS33).
## ============================================================================
set_property -dict { PACKAGE_PIN AE15 IOSTANDARD LVCMOS33 SLEW FAST } [get_ports sd_clk]
set_property -dict { PACKAGE_PIN AD15 IOSTANDARD LVCMOS33 SLEW FAST PULLUP true } [get_ports sd_cmd]
set_property -dict { PACKAGE_PIN AF13 IOSTANDARD LVCMOS33 SLEW FAST PULLUP true } [get_ports {sd_dat[0]}]
set_property -dict { PACKAGE_PIN AE13 IOSTANDARD LVCMOS33 SLEW FAST PULLUP true } [get_ports {sd_dat[1]}]
set_property -dict { PACKAGE_PIN AF15 IOSTANDARD LVCMOS33 SLEW FAST PULLUP true } [get_ports {sd_dat[2]}]
set_property -dict { PACKAGE_PIN AF14 IOSTANDARD LVCMOS33 SLEW FAST PULLUP true } [get_ports {sd_dat[3]}]
## SDIO 25 MHz Default Speed timing constraints (SD Physical Layer Spec v3.01 Table 6-5:
## card output tODLY = 0..14 ns from falling edge; host output tISU = 5 ns, tIH = 5 ns).
## Valid up to 25 MHz max (CLKDIV >= 1, Default Speed); 50 MHz High Speed (CLKDIV = 0)
## is not covered by these multicycle constraints.
create_generated_clock -name sd_clk_out -divide_by 4 \
	-source [get_pins -quiet -hier -filter {NAME =~ *u_clk/mmcm_soc/CLKOUT2}] \
	[get_ports sd_clk]
set_output_delay -clock sd_clk_out -max  5.000 [get_ports {sd_cmd sd_dat[*]}]
set_output_delay -clock sd_clk_out -min -5.000 [get_ports {sd_cmd sd_dat[*]}]
set_input_delay  -clock sd_clk_out -clock_fall -max 14.000 [get_ports {sd_cmd sd_dat[*]}]
set_input_delay  -clock sd_clk_out -clock_fall -min  0.000 [get_ports {sd_cmd sd_dat[*]}]
## Bidirectional multicycle paths for 25 MHz SDIO (per_raw = 100 MHz / 10 ns, sd_clk_out = 25 MHz / 40 ns):
##   Input  (sd_clk_out -> per_raw, fast dest): -end moves setup capture from 30ns to 40ns (20ns window)
##                                              and hold capture from 30ns to 20ns (0ns req).
##   Output (per_raw -> sd_clk_out, fast src):  -start moves setup launch from 30ns to 20ns (sd_fall, 20ns window)
##                                              and hold launch to 60ns (next sd_fall, -20ns req).
set_multicycle_path -setup 2 -end \
	-from [get_clocks sd_clk_out] \
	-to   [get_clocks -of_objects [get_pins -hier -filter {NAME =~ *u_clk/mmcm_soc/CLKOUT2}]]
set_multicycle_path -hold 1 -end \
	-from [get_clocks sd_clk_out] \
	-to   [get_clocks -of_objects [get_pins -hier -filter {NAME =~ *u_clk/mmcm_soc/CLKOUT2}]]
set_multicycle_path -setup 2 -start \
	-from [get_clocks -of_objects [get_pins -hier -filter {NAME =~ *u_clk/mmcm_soc/CLKOUT2}]] \
	-to   [get_clocks sd_clk_out]
set_multicycle_path -hold 3 -start \
	-from [get_clocks -of_objects [get_pins -hier -filter {NAME =~ *u_clk/mmcm_soc/CLKOUT2}]] \
	-to   [get_clocks sd_clk_out]

## ============================================================================
## Realtek RTL8211EG 1000/100M GMII Ethernet (Bank 87, VCCO_87 = +3.3V)
## All 24 pins of Bank 87 are mapped below.
## Schematic note: ETHPL_MDC (U30 pin 53) & ETHPL_MDIO (U30 pin 54) are pulled
## up to +3.3V (R137/R138) and NOT routed to any FPGA pin on HamGeek XCKU5P;
## RTL8211EG operates in hardware-strapped GMII auto-negotiation mode.
## ============================================================================
set_property -dict { PACKAGE_PIN E13 IOSTANDARD LVCMOS33 SLEW FAST } [get_ports eth_gtx_clk]
set_property -dict { PACKAGE_PIN C13 IOSTANDARD LVCMOS33 }           [get_ports eth_tx_clk]
set_property -dict { PACKAGE_PIN F14 IOSTANDARD LVCMOS33 SLEW FAST } [get_ports eth_tx_en]
set_property -dict { PACKAGE_PIN A14 IOSTANDARD LVCMOS33 SLEW FAST } [get_ports eth_tx_er]
set_property -dict { PACKAGE_PIN E12 IOSTANDARD LVCMOS33 SLEW FAST } [get_ports {eth_txd[0]}]
set_property -dict { PACKAGE_PIN F13 IOSTANDARD LVCMOS33 SLEW FAST } [get_ports {eth_txd[1]}]
set_property -dict { PACKAGE_PIN C14 IOSTANDARD LVCMOS33 SLEW FAST } [get_ports {eth_txd[2]}]
set_property -dict { PACKAGE_PIN C12 IOSTANDARD LVCMOS33 SLEW FAST } [get_ports {eth_txd[3]}]
set_property -dict { PACKAGE_PIN B12 IOSTANDARD LVCMOS33 SLEW FAST } [get_ports {eth_txd[4]}]
set_property -dict { PACKAGE_PIN A12 IOSTANDARD LVCMOS33 SLEW FAST } [get_ports {eth_txd[5]}]
set_property -dict { PACKAGE_PIN A13 IOSTANDARD LVCMOS33 SLEW FAST } [get_ports {eth_txd[6]}]
set_property -dict { PACKAGE_PIN B14 IOSTANDARD LVCMOS33 SLEW FAST } [get_ports {eth_txd[7]}]

set_property -dict { PACKAGE_PIN D14 IOSTANDARD LVCMOS33 }           [get_ports eth_rx_clk]
set_property -dict { PACKAGE_PIN H12 IOSTANDARD LVCMOS33 }           [get_ports eth_rx_dv]
set_property -dict { PACKAGE_PIN J12 IOSTANDARD LVCMOS33 }           [get_ports eth_rx_er]
set_property -dict { PACKAGE_PIN F12 IOSTANDARD LVCMOS33 }           [get_ports {eth_rxd[0]}]
set_property -dict { PACKAGE_PIN G14 IOSTANDARD LVCMOS33 }           [get_ports {eth_rxd[1]}]
set_property -dict { PACKAGE_PIN G12 IOSTANDARD LVCMOS33 }           [get_ports {eth_rxd[2]}]
set_property -dict { PACKAGE_PIN H14 IOSTANDARD LVCMOS33 }           [get_ports {eth_rxd[3]}]
set_property -dict { PACKAGE_PIN J15 IOSTANDARD LVCMOS33 }           [get_ports {eth_rxd[4]}]
set_property -dict { PACKAGE_PIN J14 IOSTANDARD LVCMOS33 }           [get_ports {eth_rxd[5]}]
set_property -dict { PACKAGE_PIN H13 IOSTANDARD LVCMOS33 }           [get_ports {eth_rxd[6]}]
set_property -dict { PACKAGE_PIN J13 IOSTANDARD LVCMOS33 }           [get_ports {eth_rxd[7]}]

set_property -dict { PACKAGE_PIN D13 IOSTANDARD LVCMOS33 }           [get_ports eth_rst_n]
set_false_path -to   [get_ports eth_rst_n]
## eth_tx_clk (25 MHz MII) is synchronized via 2-FF ASYNC_REG in eth_gtx_clk (125 MHz)
set_false_path -from [get_ports eth_tx_clk]
## GMII 1000BASE-T I/O timing constraints (RTL8211EG: RX tSU>=2.0ns/tHD>=0.5ns, TX tSU=2.0ns/tHD=0.0ns)
create_generated_clock -name eth_gtx_clk_out -divide_by 1 \
	-source [get_pins -quiet -hier -filter {NAME =~ *u_clk/mmcm_px_eth/CLKOUT2}] \
	[get_ports eth_gtx_clk]
set_output_delay -clock eth_gtx_clk_out -max 2.000 [get_ports {eth_tx_en eth_tx_er eth_txd[*]}]
set_output_delay -clock eth_gtx_clk_out -min 0.000 [get_ports {eth_tx_en eth_tx_er eth_txd[*]}]
set_input_delay  -clock eth_rx_clk -max 5.500 [get_ports {eth_rx_dv eth_rx_er eth_rxd[*]}]
set_input_delay  -clock eth_rx_clk -min 0.500 [get_ports {eth_rx_dv eth_rx_er eth_rxd[*]}]

## ============================================================================
## HDMI0 Direct TMDS Output (Bank 65 DIFF_SSTL12 @ 1.2V + Bank 84 LVCMOS33 OE)
## ============================================================================
set_property PACKAGE_PIN T25 [get_ports hdmi_tmds_clk_p]
set_property IOSTANDARD DIFF_SSTL12 [get_ports {hdmi_tmds_clk_p hdmi_tmds_clk_n}]
set_property PACKAGE_PIN N24 [get_ports {hdmi_tmds_p[0]}]
set_property PACKAGE_PIN V24 [get_ports {hdmi_tmds_p[1]}]
set_property PACKAGE_PIN V23 [get_ports {hdmi_tmds_p[2]}]
set_property IOSTANDARD DIFF_SSTL12 [get_ports {hdmi_tmds_p[*] hdmi_tmds_n[*]}]
set_property -dict { PACKAGE_PIN Y16 IOSTANDARD LVCMOS33 } [get_ports hdmi_oe]
set_false_path -to [get_ports {hdmi_tmds_p[*] hdmi_tmds_n[*] hdmi_tmds_clk_p hdmi_tmds_clk_n hdmi_oe}]

## ============================================================================
## PCIe Gen3 x4 Root Port (GTY Quad X0Y15 / PCIE4 X0Y0, HamGeek XCKU5P)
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
## DDR4 SDRAM (2x MT40A256M16GE-075E, 32-bit DQ, 1 GiB, Banks 64 & 65 @ 1.2V)
## ============================================================================
set_property PACKAGE_PIN AD24 [get_ports {ddr4_dq[0]}]
set_property PACKAGE_PIN AF24 [get_ports {ddr4_dq[1]}]
set_property PACKAGE_PIN AB26 [get_ports {ddr4_dq[2]}]
set_property PACKAGE_PIN AB24 [get_ports {ddr4_dq[3]}]
set_property PACKAGE_PIN AC24 [get_ports {ddr4_dq[4]}]
set_property PACKAGE_PIN AB25 [get_ports {ddr4_dq[5]}]
set_property PACKAGE_PIN AF25 [get_ports {ddr4_dq[6]}]
set_property PACKAGE_PIN AD25 [get_ports {ddr4_dq[7]}]
set_property PACKAGE_PIN AD23 [get_ports {ddr4_dq[8]}]
set_property PACKAGE_PIN AE23 [get_ports {ddr4_dq[9]}]
set_property PACKAGE_PIN AD21 [get_ports {ddr4_dq[10]}]
set_property PACKAGE_PIN AC23 [get_ports {ddr4_dq[11]}]
set_property PACKAGE_PIN AC22 [get_ports {ddr4_dq[12]}]
set_property PACKAGE_PIN AE21 [get_ports {ddr4_dq[13]}]
set_property PACKAGE_PIN AB21 [get_ports {ddr4_dq[14]}]
set_property PACKAGE_PIN AC21 [get_ports {ddr4_dq[15]}]
set_property PACKAGE_PIN AF17 [get_ports {ddr4_dq[16]}]
set_property PACKAGE_PIN AE17 [get_ports {ddr4_dq[17]}]
set_property PACKAGE_PIN AC19 [get_ports {ddr4_dq[18]}]
set_property PACKAGE_PIN AF18 [get_ports {ddr4_dq[19]}]
set_property PACKAGE_PIN AF19 [get_ports {ddr4_dq[20]}]
set_property PACKAGE_PIN AD19 [get_ports {ddr4_dq[21]}]
set_property PACKAGE_PIN AE16 [get_ports {ddr4_dq[22]}]
set_property PACKAGE_PIN AD16 [get_ports {ddr4_dq[23]}]
set_property PACKAGE_PIN AB20 [get_ports {ddr4_dq[24]}]
set_property PACKAGE_PIN AB19 [get_ports {ddr4_dq[25]}]
set_property PACKAGE_PIN AA19 [get_ports {ddr4_dq[26]}]
set_property PACKAGE_PIN AA20 [get_ports {ddr4_dq[27]}]
set_property PACKAGE_PIN Y17  [get_ports {ddr4_dq[28]}]
set_property PACKAGE_PIN AA17 [get_ports {ddr4_dq[29]}]
set_property PACKAGE_PIN Y18  [get_ports {ddr4_dq[30]}]
set_property PACKAGE_PIN AA18 [get_ports {ddr4_dq[31]}]

set_property PACKAGE_PIN AC26 [get_ports {ddr4_dqs_p[0]}]
set_property PACKAGE_PIN AA22 [get_ports {ddr4_dqs_p[1]}]
set_property PACKAGE_PIN AC18 [get_ports {ddr4_dqs_p[2]}]
set_property PACKAGE_PIN AB17 [get_ports {ddr4_dqs_p[3]}]

set_property PACKAGE_PIN AE25 [get_ports {ddr4_dm_n[0]}]
set_property PACKAGE_PIN AE22 [get_ports {ddr4_dm_n[1]}]
set_property PACKAGE_PIN AD20 [get_ports {ddr4_dm_n[2]}]
set_property PACKAGE_PIN Y20  [get_ports {ddr4_dm_n[3]}]

set_property PACKAGE_PIN P26  [get_ports {ddr4_addr[0]}]
set_property PACKAGE_PIN P25  [get_ports {ddr4_addr[1]}]
set_property PACKAGE_PIN R22  [get_ports {ddr4_addr[2]}]
set_property PACKAGE_PIN AA24 [get_ports {ddr4_addr[3]}]
set_property PACKAGE_PIN T23  [get_ports {ddr4_addr[4]}]
set_property PACKAGE_PIN W20  [get_ports {ddr4_addr[5]}]
set_property PACKAGE_PIN T22  [get_ports {ddr4_addr[6]}]
set_property PACKAGE_PIN W19  [get_ports {ddr4_addr[7]}]
set_property PACKAGE_PIN U21  [get_ports {ddr4_addr[8]}]
set_property PACKAGE_PIN P21  [get_ports {ddr4_addr[9]}]
set_property PACKAGE_PIN V22  [get_ports {ddr4_addr[10]}]
set_property PACKAGE_PIN U19  [get_ports {ddr4_addr[11]}]
set_property PACKAGE_PIN Y25  [get_ports {ddr4_addr[12]}]
set_property PACKAGE_PIN P20  [get_ports {ddr4_addr[13]}]
set_property PACKAGE_PIN Y23  [get_ports {ddr4_addr[14]}]
set_property PACKAGE_PIN U26  [get_ports {ddr4_addr[15]}]
set_property PACKAGE_PIN V26  [get_ports {ddr4_addr[16]}]

set_property PACKAGE_PIN U22  [get_ports {ddr4_ba[0]}]
set_property PACKAGE_PIN R26  [get_ports {ddr4_ba[1]}]
set_property PACKAGE_PIN V21  [get_ports {ddr4_bg[0]}]
set_property PACKAGE_PIN V19  [get_ports ddr4_act_n]
set_property PACKAGE_PIN P23  [get_ports ddr4_reset_n]
set_property PACKAGE_PIN W25  [get_ports {ddr4_ck_p[0]}]
set_property IOSTANDARD DIFF_SSTL12_DCI [get_ports {ddr4_ck_p[0]}]
set_property PACKAGE_PIN Y22  [get_ports {ddr4_cke[0]}]
set_property PACKAGE_PIN Y26  [get_ports {ddr4_cs_n[0]}]
set_property PACKAGE_PIN AA25 [get_ports {ddr4_odt[0]}]

## ============================================================================
## QSPIx4 Configuration Flash (MT25QU256) & GPU Reset False Paths
## ============================================================================
set_property CONFIG_VOLTAGE 1.8 [current_design]
set_property BITSTREAM.CONFIG.SPI_BUSWIDTH 4 [current_design]
set_property CONFIG_MODE SPIx4 [current_design]
set_property BITSTREAM.CONFIG.CONFIGRATE 51.0 [current_design]
set_property BITSTREAM.GENERAL.COMPRESS TRUE [current_design]
set_property BITSTREAM.CONFIG.UNUSEDPIN Pullup [current_design]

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
