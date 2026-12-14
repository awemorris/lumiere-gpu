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

## PCIe Gen3 x4 100 MHz differential reference clock (10.000 ns period)
create_clock -name pcie_refclk -period 10.000 [get_ports pcie_refclk_p]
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
	-group [get_clocks -include_generated_clocks pcie_refclk] \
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

## DDR4 SDRAM (2x MT40A256M16GE-075E, 32-bit DQ)
set_property PACKAGE_PIN AD24 [get_ports {ddr4_dq[0]}]
set_property PACKAGE_PIN AF24 [get_ports {ddr4_dq[1]}]
set_property PACKAGE_PIN AB26 [get_ports {ddr4_dq[2]}]
set_property PACKAGE_PIN AB24 [get_ports {ddr4_dq[3]}]
set_property PACKAGE_PIN AC24 [get_ports {ddr4_dq[4]}]
set_property PACKAGE_PIN ab25 [get_ports {ddr4_dq[5]}]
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

set_property PACKAGE_PIN P26 [get_ports {ddr4_addr[0]}]
set_property PACKAGE_PIN P25 [get_ports {ddr4_addr[1]}]
set_property PACKAGE_PIN R22 [get_ports {ddr4_addr[2]}]
set_property PACKAGE_PIN AA24 [get_ports {ddr4_addr[3]}]
set_property PACKAGE_PIN T23 [get_ports {ddr4_addr[4]}]
set_property PACKAGE_PIN W20 [get_ports {ddr4_addr[5]}]
set_property PACKAGE_PIN T22 [get_ports {ddr4_addr[6]}]
set_property PACKAGE_PIN W19 [get_ports {ddr4_addr[7]}]
set_property PACKAGE_PIN U21 [get_ports {ddr4_addr[8]}]
set_property PACKAGE_PIN P21 [get_ports {ddr4_addr[9]}]
set_property PACKAGE_PIN V22 [get_ports {ddr4_addr[10]}]
set_property PACKAGE_PIN U19 [get_ports {ddr4_addr[11]}]
set_property PACKAGE_PIN Y25 [get_ports {ddr4_addr[12]}]
set_property PACKAGE_PIN P20 [get_ports {ddr4_addr[13]}]
set_property PACKAGE_PIN Y23 [get_ports {ddr4_addr[14]}]
set_property PACKAGE_PIN U26 [get_ports {ddr4_addr[15]}]
set_property PACKAGE_PIN V26 [get_ports {ddr4_addr[16]}]

set_property PACKAGE_PIN U22 [get_ports {ddr4_ba[0]}]
set_property PACKAGE_PIN R26 [get_ports {ddr4_ba[1]}]
set_property PACKAGE_PIN V21 [get_ports {ddr4_bg[0]}]
set_property PACKAGE_PIN V19 [get_ports ddr4_act_n]
set_property PACKAGE_PIN P23 [get_ports ddr4_reset_n]
set_property PACKAGE_PIN W25 [get_ports {ddr4_ck_p[0]}]
set_property IOSTANDARD DIFF_SSTL12_DCI [get_ports {ddr4_ck_p[0]}]
set_property PACKAGE_PIN Y22 [get_ports {ddr4_cke[0]}]
set_property PACKAGE_PIN Y26 [get_ports {ddr4_cs_n[0]}]
set_property PACKAGE_PIN AA25 [get_ports {ddr4_odt[0]}]

## QSPIx4 configuration flash (MT25QU256)
set_property CONFIG_VOLTAGE 1.8 [current_design]
set_property BITSTREAM.CONFIG.SPI_BUSWIDTH 4 [current_design]
set_property CONFIG_MODE SPIx4 [current_design]
set_property BITSTREAM.CONFIG.CONFIGRATE 51.0 [current_design]
set_property BITSTREAM.GENERAL.COMPRESS TRUE [current_design]
set_property BITSTREAM.CONFIG.UNUSEDPIN Pullup [current_design]

## Software-controlled core reset (BUFGCE fanout > 30k; async recovery > 1 cycle at 400 MHz)
set_false_path -from [get_cells -quiet -hier -filter {NAME =~ *st_crst_n_r_reg*}]
