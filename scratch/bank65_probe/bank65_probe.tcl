# Which Vivado checks do LVDS outputs and 1.2 V standards in Bank 65 raise,
# and does lowering DRC BIVC-1 to a warning let the flow through?
#   mk/vivado-cmd.sh -mode batch -nojournal -log OUT/probe.log \
#     -source scratch/bank65_probe/bank65_probe.tcl -tclargs OUT [IOSTANDARD]
# IOSTANDARD (default LVDS) replaces the HDMI outputs' standard (e.g.
# DIFF_SSTL12 or DIFF_POD12 to see a 1.2 V alternative pass).  Prints lines
# that start with "bank65_probe:"; the last one is PASS or FAIL.  The
# bitstream is only written to see write_bitstream's own checks.
# Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib
set here [file dirname [file normalize [info script]]]
set out [file normalize [lindex $argv 0]]
set std [expr {[llength $argv] > 1 ? [lindex $argv 1] : "LVDS"}]
file mkdir $out
set_param general.maxThreads 4
set_part xcku5p-ffvb676-2-i
read_verilog [file join $here bank65_probe.v]
read_xdc [file join $here bank65_probe.xdc]
synth_design -top bank65_probe -part xcku5p-ffvb676-2-i
set_property IOSTANDARD $std [get_ports {hdmi_tmds_clk_p hdmi_tmds_clk_n hdmi_tmds_p[*] hdmi_tmds_n[*]}]
puts "bank65_probe: HDMI outputs as $std"
report_drc -file [file join $out drc_before.rpt]
foreach v [get_drc_violations -quiet] {
	puts "bank65_probe: before: [get_property -quiet SEVERITY $v] $v"
}
if {[catch {set_property SEVERITY {Warning} [get_drc_checks BIVC-1]} err]} {
	puts "bank65_probe: BIVC-1 cannot be lowered: $err"
} else {
	puts "bank65_probe: BIVC-1 lowered to a warning"
}
foreach step {opt_design place_design route_design} {
	if {[catch {$step} err]} {
		puts "bank65_probe: $step failed: $err"
		puts "bank65_probe: FAIL at $step"
		exit 1
	}
	puts "bank65_probe: $step done"
}
report_drc -file [file join $out drc_after.rpt]
foreach v [get_drc_violations -quiet] {
	puts "bank65_probe: after: [get_property -quiet SEVERITY $v] $v"
}
foreach p [get_ports {hdmi_tmds_clk_p hdmi_tmds_p[0] ddr4_addr[0] cpu_reset}] {
	puts "bank65_probe: $p [get_property IOSTANDARD $p] bank [get_property IOBANK [get_package_pins -of_objects $p]]"
}
if {[catch {write_bitstream -force [file join $out bank65_probe.bit]} err]} {
	puts "bank65_probe: write_bitstream failed: $err"
	puts "bank65_probe: FAIL at write_bitstream"
	exit 1
}
puts "bank65_probe: PASS ($std with the 1.2 V standards in Bank 65)"
