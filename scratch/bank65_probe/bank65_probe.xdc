## Bank 65 of the XCKU5P board as atg_xcku5p_top has it with the DDR4:
## LVDS HDMI0 outputs next to 1.2 V standards (pins of atg_xcku5p_top.xdc and
## atg_xcku5p_top.BOARD_LOCAL_DRAM.xdc).
create_clock -name sysclk -period 20.000 [get_ports sys_clk]
set_property -dict { PACKAGE_PIN E18 IOSTANDARD LVCMOS18 } [get_ports sys_clk]
create_clock -name ddr4_clk -period 10.000 [get_ports ddr4_clk_p]
set_property PACKAGE_PIN T24 [get_ports ddr4_clk_p]
set_property IOSTANDARD DIFF_SSTL12 [get_ports {ddr4_clk_p ddr4_clk_n}]
set_property -dict { PACKAGE_PIN P19 IOSTANDARD LVCMOS12 } [get_ports cpu_reset]
set_property -dict { PACKAGE_PIN P26 IOSTANDARD SSTL12_DCI } [get_ports {ddr4_addr[0]}]
set_property -dict { PACKAGE_PIN P25 IOSTANDARD SSTL12_DCI } [get_ports {ddr4_addr[1]}]
set_property PACKAGE_PIN T25 [get_ports hdmi_tmds_clk_p]
set_property PACKAGE_PIN N24 [get_ports {hdmi_tmds_p[0]}]
set_property PACKAGE_PIN V24 [get_ports {hdmi_tmds_p[1]}]
set_property PACKAGE_PIN V23 [get_ports {hdmi_tmds_p[2]}]
set_property IOSTANDARD LVDS [get_ports {hdmi_tmds_clk_p hdmi_tmds_clk_n hdmi_tmds_p[*] hdmi_tmds_n[*]}]
set_property CONFIG_VOLTAGE 1.8 [current_design]
