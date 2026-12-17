## Amaterrace GPU
## Copyright (C) 2026 Awe Morris
##
## SPDX-License-Identifier: Zlib
##
## HamGeek XCKU5P (xcku5p-ffvb676-2-i) timing and IO constraints,
## verified against HamGeek XCKU5P schematic and reference projects.

## Primary 50 MHz single-ended oscillator (20.000 ns period)
create_clock -name sysclk -period 20.000 [get_ports sys_clk]
set_property -dict { PACKAGE_PIN E18 IOSTANDARD LVCMOS18 } [get_ports sys_clk]

## DDR4 100 MHz differential reference clock (10.000 ns period)
create_clock -name ddr4_clk -period 10.000 [get_ports ddr4_clk_p]
set_property PACKAGE_PIN T24 [get_ports ddr4_clk_p]
set_property IOSTANDARD DIFF_SSTL12 [get_ports ddr4_clk_p]
set_property IOSTANDARD DIFF_SSTL12 [get_ports ddr4_clk_n]

## PCIe Gen3 x4 100 MHz differential reference clock (10.000 ns period).
## Named sys_clk: the PCIe core's own constraints (TIMING-54 waivers) look the
## clock up by that name.
create_clock -name sys_clk -period 10.000 [get_ports pcie_refclk_p]
set_property PACKAGE_PIN AB7 [get_ports pcie_refclk_p]

## JTAG BSCANE2 TCK (30 MHz max)
create_clock -name tck -period 33.333 [get_pins -hier -filter {NAME =~ *jtag/bscan/TCK}]

## Asynchronous clock domain groups
set_clock_groups -asynchronous \
	-group [get_clocks -of_objects [get_pins -hier -filter {NAME =~ *clocks/mmcm_g/CLKOUT0}]] \
	-group [get_clocks -include_generated_clocks -of_objects [get_pins -hier -filter {NAME =~ *clocks/mmcm_g/CLKOUT1}]] \
	-group [get_clocks -of_objects [get_pins -hier -filter {NAME =~ *clocks/mmcm_g/CLKOUT2}]] \
	-group [get_clocks -of_objects [get_pins -hier -filter {NAME =~ *clocks/mmcm_g/CLKOUT3}]] \
	-group [get_clocks -of_objects [get_pins -hier -filter {NAME =~ *clocks/mmcm_g/CLKOUT4}]] \
	-group [get_clocks -include_generated_clocks ddr4_clk] \
	-group [get_clocks -include_generated_clocks sys_clk] \
	-group [get_clocks tck]

## System reset button (active-high to DDR4/MMCM, LVCMOS12)
set_property -dict { PACKAGE_PIN P19 IOSTANDARD LVCMOS12 } [get_ports cpu_reset]
set_false_path -from [get_ports cpu_reset]

## Status LEDs (LVCMOS18)
set_property -dict { PACKAGE_PIN E16 IOSTANDARD LVCMOS18 } [get_ports {led[0]}]
set_property -dict { PACKAGE_PIN E17 IOSTANDARD LVCMOS18 } [get_ports {led[1]}]
set_property -dict { PACKAGE_PIN F15 IOSTANDARD LVCMOS18 } [get_ports {led[2]}]
set_property -dict { PACKAGE_PIN D15 IOSTANDARD LVCMOS18 } [get_ports {led[3]}]
set_property -dict { PACKAGE_PIN B16 IOSTANDARD LVCMOS18 } [get_ports {led[4]}]
set_property -dict { PACKAGE_PIN D18 IOSTANDARD LVCMOS18 } [get_ports {led[5]}]
set_property -dict { PACKAGE_PIN G15 IOSTANDARD LVCMOS18 } [get_ports {led[6]}]
set_property -dict { PACKAGE_PIN E22 IOSTANDARD LVCMOS18 } [get_ports {led[7]}]
set_false_path -to [get_ports {led[*]}]

## Cooling fan PWM (LVCMOS18)
set_property -dict { PACKAGE_PIN E15 IOSTANDARD LVCMOS18 } [get_ports fan_pwm]
set_false_path -to [get_ports fan_pwm]

## HDMI0 direct TMDS output (Bank 65 shares VCCO=1.2V with DDR4)
set_property PACKAGE_PIN T25 [get_ports hdmi_tmds_clk_p]
set_property IOSTANDARD DIFF_SSTL12 [get_ports hdmi_tmds_clk_p]
set_property IOSTANDARD DIFF_SSTL12 [get_ports hdmi_tmds_clk_n]
set_property PACKAGE_PIN N24 [get_ports {hdmi_tmds_p[0]}]
set_property PACKAGE_PIN V24 [get_ports {hdmi_tmds_p[1]}]
set_property PACKAGE_PIN V23 [get_ports {hdmi_tmds_p[2]}]
set_property IOSTANDARD DIFF_SSTL12 [get_ports {hdmi_tmds_p[*]}]
set_property IOSTANDARD DIFF_SSTL12 [get_ports {hdmi_tmds_n[*]}]
set_property -dict { PACKAGE_PIN Y16 IOSTANDARD LVCMOS33 } [get_ports hdmi_oe]
set_false_path -to [get_ports {hdmi_tmds_p[*] hdmi_tmds_n[*] hdmi_tmds_clk_p hdmi_tmds_clk_n hdmi_oe}]

## PCIe Gen3 x4 (GTY Quad X0Y15 / PCIE4 X0Y0)
set_property -dict { PACKAGE_PIN F22 IOSTANDARD LVCMOS18 PULLUP true } [get_ports pcie_perst_n]
set_false_path -from [get_ports pcie_perst_n]
set_property PACKAGE_PIN AC5 [get_ports {pcie_txp[0]}]
set_property PACKAGE_PIN AD7 [get_ports {pcie_txp[1]}]
set_property PACKAGE_PIN AE9 [get_ports {pcie_txp[2]}]
set_property PACKAGE_PIN AF7 [get_ports {pcie_txp[3]}]
set_property PACKAGE_PIN AB2 [get_ports {pcie_rxp[0]}]
set_property PACKAGE_PIN AD2 [get_ports {pcie_rxp[1]}]
set_property PACKAGE_PIN AE4 [get_ports {pcie_rxp[2]}]
set_property PACKAGE_PIN AF2 [get_ports {pcie_rxp[3]}]


## QSPIx4 configuration flash (MT25QU256)
set_property CONFIG_VOLTAGE 1.8 [current_design]
set_property BITSTREAM.CONFIG.SPI_BUSWIDTH 4 [current_design]
set_property CONFIG_MODE SPIx4 [current_design]
set_property BITSTREAM.CONFIG.CONFIGRATE 51.0 [current_design]
set_property BITSTREAM.GENERAL.COMPRESS TRUE [current_design]
set_property BITSTREAM.CONFIG.UNUSEDPIN Pullup [current_design]

## Software-controlled core reset (BUFGCE fanout > 30k; async recovery > 1 cycle at 400 MHz)
set_false_path -from [get_cells -quiet -hier -filter {NAME =~ *st_crst_n_r_reg*}]

## Debug status word (read statically by the host): no timing path into its registers
set_false_path -to [get_cells -quiet -hier -filter {NAME =~ *diag_pipe_fsm_r_reg* && IS_SEQUENTIAL}]
set_false_path -to [get_cells -quiet -hier -filter {NAME =~ *diag_pfsm_p_reg* && IS_SEQUENTIAL}]
