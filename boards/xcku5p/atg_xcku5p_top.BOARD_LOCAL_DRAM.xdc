## Read by mk/vivado-build.tcl only when include/atg_config.vh defines
## CFG_BOARD_LOCAL_DRAM (the DDR4 ports exist only then).

## Bank 65 with the DDR4: the board's VCCO_65 is 1.2 V (the DDR4's rail) and
## the HDMI0 outputs of atg_xcku5p_top.xdc stay LVDS, the standard they are
## known to work with on this board at that 1.2 V (without the DDR4 Vivado
## merely assumes 1.8 V for the bank; the pins and their drivers are the
## same).  LVDS outputs ask for VCCO 1.8 V, so the DDR4's 1.2 V standards in
## the same bank raise the bank voltage check (DRC BIVC-1); waive.tcl lowers
## it to a warning for this configuration, and nothing else of the bank's
## rules.

## DDR4 100 MHz differential reference clock (10.000 ns period), Bank 65.
create_clock -name ddr4_clk -period 10.000 [get_ports ddr4_clk_p]
set_property PACKAGE_PIN T24 [get_ports ddr4_clk_p]
set_property IOSTANDARD DIFF_SSTL12 [get_ports ddr4_clk_p]
set_property IOSTANDARD DIFF_SSTL12 [get_ports ddr4_clk_n]
## The reset button (P19, Bank 65) as the DDR4 example of the board vendor
## has it: LVCMOS12, the bank's real 1.2 V (atg_xcku5p_top.xdc sets LVCMOS18
## for the configuration without the DDR4; this file is read after it and
## overrides).
set_property IOSTANDARD LVCMOS12 [get_ports cpu_reset]
set_clock_groups -asynchronous \
	-group [get_clocks -include_generated_clocks ddr4_clk] \
	-group [get_clocks -of_objects [get_pins -hier -filter {NAME =~ *clocks/mmcm_g/CLKOUT0}]] \
	-group [get_clocks -include_generated_clocks -of_objects [get_pins -hier -filter {NAME =~ *clocks/mmcm_g/CLKOUT1 || NAME =~ *clocks/mmcm_g/CLKOUT3}]] \
	-group [get_clocks -include_generated_clocks -of_objects [get_pins -hier -filter {NAME =~ *clocks/mmcm_g/CLKOUT2 || NAME =~ *clocks/mmcm_g/CLKOUT4}]] \
	-group [get_clocks -include_generated_clocks pcie_refclk] \
	-group [get_clocks tck]
## The serializer pairs are grouped as in atg_xcku5p_top.xdc (groups add up,
## so a split pair here would make the handoff asynchronous again).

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
