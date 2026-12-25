## Read by mk/vivado-build.tcl only when include/atg_config.vh defines
## CFG_BOARD_LOCAL_DRAM (atg_kc705_mig / atg_kc705_ddr3 exist only then).

## MIG ui_clk (200 MHz, from MIG's own MMCM on sys_cc/ref_clk) is asynchronous
## to gclk, the pixel clocks, the PCIe user clock, and TCK.
set_clock_groups -asynchronous \
	-group [get_clocks -of_objects [get_pins -of_objects [get_cells -hier -filter {REF_NAME == atg_kc705_ddr3}] -filter {REF_PIN_NAME == ui_clk}]] \
	-group [get_clocks -of_objects [get_pins -hier -filter {NAME =~ *clocks/mmcm_g/CLKOUT0}]] \
	-group [get_clocks -of_objects [get_pins -hier -filter {NAME =~ *clocks/pll_a/CLKOUT0}]] \
	-group [get_clocks -of_objects [get_pins -hier -filter {NAME =~ *clocks/mmcm_b/CLKOUT0}]] \
	-group [get_clocks -of_objects [get_pins pcie/bridge/axi_aclk_out]] \
	-group [get_clocks tck]

## DCI (ws288 p024): the DDR3's DQ/DQS in banks 32 and 34 use DCI
## (SSTL15_T_DCI, the MIG's pins), and the MIG project has dci_cascade 1:
## the reference resistors are on bank 33's VRN/VRP, cascaded to banks 32
## and 34, so that bank 34's VR pin AB7 can be CPU_RESET.
set_property DCI_CASCADE {32 34} [get_iobanks 33]

## The MIG's reset hold (atg_kc705_mig CTRL[0], ws288 p024) crosses from
## gclk into ref_clk through am_sync: a static control bit.
set_false_path -to [get_pins -hier -filter {NAME =~ mig/sync_hold/s1_reg*/D}]
