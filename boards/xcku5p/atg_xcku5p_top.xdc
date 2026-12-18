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

## The DDR4 reference clock (T24/U24, Bank 65) is in
## atg_xcku5p_top.BOARD_LOCAL_DRAM.xdc: its port exists only with the DDR4.

## PCIe Gen3 x4 100 MHz differential reference clock (10.000 ns period)
create_clock -name pcie_refclk -period 10.000 [get_ports pcie_refclk_p]
set_property PACKAGE_PIN AB7 [get_ports pcie_refclk_p]

## JTAG BSCANE2 TCK (30 MHz max)
create_clock -name tck -period 33.333 [get_pins -hier -filter {NAME =~ *jtag/bscan/TCK}]

## Asynchronous clock domain groups
set_clock_groups -asynchronous \
	-group [get_clocks -of_objects [get_pins -hier -filter {NAME =~ *clocks/mmcm_g/CLKOUT0}]] \
	-group [get_clocks -include_generated_clocks -of_objects [get_pins -hier -filter {NAME =~ *clocks/mmcm_g/CLKOUT1 || NAME =~ *clocks/mmcm_g/CLKOUT3}]] \
	-group [get_clocks -include_generated_clocks -of_objects [get_pins -hier -filter {NAME =~ *clocks/mmcm_g/CLKOUT2 || NAME =~ *clocks/mmcm_g/CLKOUT4}]] \
	-group [get_clocks -include_generated_clocks pcie_refclk] \
	-group [get_clocks tck]

## Serializer handoff (pclk -> pclk_5x).  The 640x480 pair (CLKOUT1 25 MHz,
## CLKOUT3 125 MHz) and the 720p pair (CLKOUT2 75 MHz, CLKOUT4 375 MHz) come
## from one MMCM with aligned edges, so each pair is one timed group: the
## toggle into tmds_tog_s[0] is checked as a single-cycle path, and the encoder
## word is taken by tmds_sh at least two pclk_5x cycles after it changes.
## -quiet keeps builds without the display controller free of empty-match
## warnings.
set_multicycle_path -quiet -setup 2 -end \
	-from [get_clocks -quiet -of_objects [get_pins -hier -filter {NAME =~ *clocks/mmcm_g/CLKOUT1 || NAME =~ *clocks/mmcm_g/CLKOUT2}]] \
	-to [get_cells -quiet -hier -filter {NAME =~ *tmds_sh_reg*}]
set_multicycle_path -quiet -hold 1 -end \
	-from [get_clocks -quiet -of_objects [get_pins -hier -filter {NAME =~ *clocks/mmcm_g/CLKOUT1 || NAME =~ *clocks/mmcm_g/CLKOUT2}]] \
	-to [get_cells -quiet -hier -filter {NAME =~ *tmds_sh_reg*}]

## System reset button K4 (KEY_PL3, P19 in Bank 65; active-high to the MMCM
## and the resets).  The button pulls the pin to +1.2 V through 1 kohm and a
## 20 kohm resistor holds it at GND when released.  LVCMOS18 here because the
## LVDS HDMI outputs make Vivado take Bank 65 as 1.8 V (the vendor's HDMI
## example has its reset input, R20 in the same bank, as LVCMOS18 too); the
## pin then idles low (no reset) and a pressed button gives about 1.2 V, at
## the edge of LVCMOS18's VIH at 1.8 V (0.65 * VCCO), so the button may not
## reset; the board's VCCO_65 is still 1.2 V.  With the DDR4
## (CFG_BOARD_LOCAL_DRAM) atg_xcku5p_top.BOARD_LOCAL_DRAM.xdc sets LVCMOS12.
set_property -dict { PACKAGE_PIN P19 IOSTANDARD LVCMOS18 } [get_ports cpu_reset]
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

## HDMI0 direct TMDS output (Bank 65; the schematic's HDMI1): 100 nF AC
## coupling to the connector, 51 ohm bias there.  LVDS (current drive), as in
## the board vendor's HDMI example; Vivado takes the bank as 1.8 V for the
## LVDS outputs (the board's VCCO_65 is 1.2 V).  The DDR4 (T24/U24 and the
## rest of the bank) is constrained only with the DDR4
## (atg_xcku5p_top.BOARD_LOCAL_DRAM.xdc, which also tells how its 1.2 V
## standards share the bank with these outputs); without it the reset button
## (P19) is LVCMOS18 (see above).
set_property PACKAGE_PIN T25 [get_ports hdmi_tmds_clk_p]
set_property IOSTANDARD LVDS [get_ports hdmi_tmds_clk_p]
set_property IOSTANDARD LVDS [get_ports hdmi_tmds_clk_n]
set_property PACKAGE_PIN N24 [get_ports {hdmi_tmds_p[0]}]
set_property PACKAGE_PIN V24 [get_ports {hdmi_tmds_p[1]}]
set_property PACKAGE_PIN V23 [get_ports {hdmi_tmds_p[2]}]
set_property IOSTANDARD LVDS [get_ports {hdmi_tmds_p[*]}]
set_property IOSTANDARD LVDS [get_ports {hdmi_tmds_n[*]}]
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
