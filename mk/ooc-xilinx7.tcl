# Vivado non-project OOC synth + opt_design + place_design for Xilinx 7-Series (KC705)
# Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib

if {[llength $argv] < 7} {
	error "usage: ooc-xilinx7.tcl ROOT OUT PART TOP PERIOD PCLK_PERIOD GPU_RTL_DIR [PARAM=VALUE ...]"
}

set t_start [clock seconds]
set root        [lindex $argv 0]
set out         [lindex $argv 1]
set part        [lindex $argv 2]
set top         [lindex $argv 3]
set period      [lindex $argv 4]
set pclk_period [lindex $argv 5]
set gpu_rtl_dir [lindex $argv 6]
set generics    [lrange $argv 7 end]

proc env_or {name def} {
	if {[info exists ::env($name)] && $::env($name) ne ""} {
		return $::env($name)
	}
	return $def
}

set_part $part
set_param general.maxThreads 4
catch {set_param synth.maxThreads 1}

proc rtl_files {dir} {
	set files [glob -nocomplain -directory $dir *.v]
	foreach sub [glob -nocomplain -type d -directory $dir *] {
		set files [concat $files [rtl_files $sub]]
	}
	return [lsort $files]
}

set bsp_files {}
foreach f [rtl_files [file join $root boards bsp]] {
	if {[string match "*/boards/bsp/generic/*" $f] && [file tail $f] eq "am_jtag_bscan.v"} continue
	if {[file tail $f] eq "am_jtag_bscan.v"} continue
	lappend bsp_files $f
}
set lib_sub [expr {[string match *asic* [file tail $gpu_rtl_dir]] ? "lib/asic" : "lib"}]
set lib_rtl_dir [env_or LIB_RTL_DIR [file join $gpu_rtl_dir $lib_sub]]
set lib_files [rtl_files [file join $root $lib_rtl_dir]]
set gpu_files {}
foreach f [rtl_files [file join $root $gpu_rtl_dir]] {
	if {[string match [file join $root $gpu_rtl_dir lib *] $f]} continue
	lappend gpu_files $f
}
set all_files [concat $bsp_files $lib_files $gpu_files]
if {[llength $all_files] == 0} {
	error "ooc-xilinx7: no RTL files found"
}
read_verilog $all_files

foreach hex [glob -nocomplain -directory [file join $root fw cp images] *.hex] {
	file copy -force $hex [file join $out [file tail $hex]]
}

set flatten   [env_or OOC_FLATTEN "rebuilt"]
set d_synth   [env_or OOC_SYNTH_DIRECTIVE "Default"]
set d_opt     [env_or OOC_OPT_DIRECTIVE "Default"]
set d_place   [env_or OOC_PLACE_DIRECTIVE "Default"]
set cs_thresh [env_or OOC_CONTROL_SET_OPT_THRESHOLD "16"]
set save_dcp  [env_or OOC_SAVE_DCP "0"]
set synth_only [env_or OOC_SYNTH_ONLY "0"]

set inc_dirs [list [file join $root $gpu_rtl_dir rop] [file join $root include]]
set synth_cmd [list synth_design -top $top -part $part -mode out_of_context \
	-verilog_define SYNTH_KINTEX7 -include_dirs $inc_dirs \
	-flatten_hierarchy $flatten]
set extra_defs [env_or OOC_DEFINES ""]
foreach d $extra_defs {
	lappend synth_cmd -verilog_define $d
}
if {$d_synth ne "Default"} {
	lappend synth_cmd -directive $d_synth
}
if {$cs_thresh ne "" && $cs_thresh ne "Default"} {
	lappend synth_cmd -control_set_opt_threshold $cs_thresh
}
foreach g $generics {
	lappend synth_cmd -generic $g
}
eval $synth_cmd

if {[llength [get_ports -quiet clk]] > 0} {
	create_clock -name clk -period $period [get_ports clk]
}
if {[llength [get_ports -quiet pclk]] > 0} {
	create_clock -name pclk -period $pclk_period [get_ports pclk]
}
if {[llength [get_ports -quiet w_clk]] > 0} {
	create_clock -name w_clk -period $period [get_ports w_clk]
}
if {[llength [get_ports -quiet r_clk]] > 0} {
	create_clock -name r_clk -period $pclk_period [get_ports r_clk]
}
if {[llength [get_clocks -quiet clk]] > 0 && [llength [get_clocks -quiet pclk]] > 0} {
	set_clock_groups -asynchronous -group [get_clocks clk] -group [get_clocks pclk]
}
if {[llength [get_clocks -quiet w_clk]] > 0 && [llength [get_clocks -quiet r_clk]] > 0} {
	set_clock_groups -asynchronous -group [get_clocks w_clk] -group [get_clocks r_clk]
}
set _crst [get_cells -quiet -hier -filter {NAME =~ *st_crst_n_r_reg*}]
if {[llength $_crst] > 0} { set_false_path -from $_crst }
set _dfsm [get_cells -quiet -hier -filter {NAME =~ *diag_pipe_fsm_r_reg* && IS_SEQUENTIAL}]
if {[llength $_dfsm] > 0} { set_false_path -to $_dfsm }
set _dpfsm [get_cells -quiet -hier -filter {NAME =~ *diag_pfsm_p_reg* && IS_SEQUENTIAL}]
if {[llength $_dpfsm] > 0} { set_false_path -to $_dpfsm }

set comb_only 0
if {[llength [all_registers]] == 0} {
	set comb_only 1
	set_max_delay $period -from [all_inputs] -to [all_outputs]
}

proc worst_slack {} {
	set p [get_timing_paths -quiet -max_paths 1 -nworst 1 -setup]
	if {[llength $p] == 0} { return "NA" }
	set s [get_property -quiet SLACK $p]
	if {$s eq ""} { return "NA" }
	return [format "%.3f" $s]
}

set synth_wns [worst_slack]

if {$d_opt ne "Default"} {
	opt_design -directive $d_opt
} else {
	opt_design
}
set opt_wns [worst_slack]
report_utilization -file [file join $out opt_utilization.rpt]
report_timing_summary -max_paths 10 -file [file join $out opt_timing_summary.rpt]

set place_wns "NA"
set worst_levels "0"
set worst_delay "NA"
set worst_logic_delay "NA"
set worst_net_delay "NA"
set worst_start "NA"
set worst_end "NA"
set worst_max_fanout "0"

if {$synth_only eq "0"} {
	if {$d_place ne "Default"} {
		place_design -directive $d_place
	} else {
		place_design
	}
	set place_p [get_timing_paths -quiet -max_paths 1 -nworst 1 -setup]
} else {
	set place_p [get_timing_paths -quiet -max_paths 1 -nworst 1 -setup]
}

if {[llength $place_p] > 0} {
	set _s [get_property -quiet SLACK $place_p]
	if {$_s ne ""} { set place_wns [format "%.3f" $_s] }
	set _l [get_property -quiet LOGIC_LEVELS $place_p]
	if {$_l ne ""} { set worst_levels $_l }
	set _d [get_property -quiet DATAPATH_DELAY $place_p]
	if {$_d ne ""} { set worst_delay [format "%.3f" $_d] }
	set _ld [get_property -quiet DATAPATH_LOGIC_DELAY $place_p]
	if {$_ld ne ""} { set worst_logic_delay [format "%.3f" $_ld] }
	set _nd [get_property -quiet DATAPATH_NET_DELAY $place_p]
	if {$_nd ne ""} { set worst_net_delay [format "%.3f" $_nd] }
	set _sp [get_property -quiet STARTPOINT_PIN $place_p]
	if {$_sp ne ""} { set worst_start $_sp }
	set _ep [get_property -quiet ENDPOINT_PIN $place_p]
	if {$_ep ne ""} { set worst_end $_ep }
	foreach net [get_nets -quiet -of_objects $place_p] {
		set fc [get_property -quiet FLAT_PIN_COUNT $net]
		if {$fc ne "" && $fc > $worst_max_fanout} {
			set worst_max_fanout $fc
		}
	}
}

set util_rpt [file join $out utilization.rpt]
report_utilization -file $util_rpt
report_utilization -hierarchical -hierarchical_depth 4 -file [file join $out utilization_hier.rpt]
report_timing_summary -file [file join $out timing_summary.rpt]
report_timing -max_paths 20 -nworst 1 -sort_by slack -input_pins -file [file join $out timing_worst20.rpt]
report_design_analysis -logic_level_distribution -max_paths 50 -file [file join $out design_analysis.rpt]
report_high_fanout_nets -max_nets 20 -timing -file [file join $out high_fanout.rpt]
report_control_sets -verbose -file [file join $out control_sets.rpt]
report_drc -file [file join $out drc.rpt]
report_methodology -file [file join $out methodology.rpt]

set dsp_fh [open [file join $out dsp_cells.rpt] w]
foreach dc [get_cells -quiet -hier -filter {REF_NAME =~ DSP48E1*}] {
	puts $dsp_fh [format "%s AREG=%s BREG=%s MREG=%s PREG=%s USE_MULT=%s" \
		$dc \
		[get_property -quiet AREG $dc] \
		[get_property -quiet BREG $dc] \
		[get_property -quiet MREG $dc] \
		[get_property -quiet PREG $dc] \
		[get_property -quiet USE_MULT $dc]]
}
close $dsp_fh

if {$save_dcp eq "1"} {
	write_checkpoint -force [file join $out ${top}_placed.dcp]
}

proc parse_util_col1 {rpt_text label} {
	set lines [split $rpt_text "\n"]
	foreach line $lines {
		if {[regexp "^\\|\\s*${label}\\s*\\|\\s*(\\d+(?:\\.\\d+)?)\\s*\\|" $line -> val]} {
			return $val
		}
	}
	return "0"
}

set uf [open $util_rpt r]
set util_text [read $uf]
close $uf

set slice_luts [parse_util_col1 $util_text "Slice LUTs\\*?"]
set lut_logic  [parse_util_col1 $util_text "LUT as Logic"]
set lut_mem    [parse_util_col1 $util_text "LUT as Memory"]
set slice_regs [parse_util_col1 $util_text "Slice Registers"]
set carry4     [parse_util_col1 $util_text "CARRY4"]
set muxf7      [parse_util_col1 $util_text "F7 Muxes"]
set muxf8      [parse_util_col1 $util_text "F8 Muxes"]
set bram       [parse_util_col1 $util_text "Block RAM Tile"]
set dsps       [parse_util_col1 $util_text "DSPs"]
set dt_cells   [llength [get_cells -quiet -hier -filter {DONT_TOUCH == 1}]]

set cs_cnt "0"
set cs_path [file join $out control_sets.rpt]
if {[file exists $cs_path]} {
	set cf [open $cs_path r]
	set cs_text [read $cf]
	close $cf
	if {[regexp {\|\s*Total control sets\s*\|\s*(\d+)\s*\|} $cs_text -> cv]} {
		set cs_cnt $cv
	} elseif {[regexp {Number of unique control sets:\s+(\d+)} $cs_text -> cv]} {
		set cs_cnt $cv
	}
}

set warn_cnt 0
set crit_cnt 0
set log_path [file join $out vivado.log]
if {[file exists $log_path]} {
	set lf [open $log_path r]
	while {[gets $lf line] >= 0} {
		if {[string match "WARNING:*" $line]} { incr warn_cnt }
		if {[string match "CRITICAL WARNING:*" $line]} { incr crit_cnt }
	}
	close $lf
}

set elapsed [expr {[clock seconds] - $t_start}]
set sf [open [file join $out summary.txt] w]
puts $sf "TOP=$top"
puts $sf "GPU_RTL_DIR=$gpu_rtl_dir"
puts $sf "LIB_RTL_DIR=$lib_rtl_dir"
puts $sf "PART=$part"
puts $sf "PERIOD=$period"
puts $sf "COMB_ONLY=$comb_only"
puts $sf "SYNTH_WNS=$synth_wns"
puts $sf "OPT_WNS=$opt_wns"
puts $sf "PLACE_WNS=$place_wns"
puts $sf "SLICE_LUTS=$slice_luts"
puts $sf "LUT_LOGIC=$lut_logic"
puts $sf "LUT_MEM=$lut_mem"
puts $sf "SLICE_REGS=$slice_regs"
puts $sf "CARRY4=$carry4"
puts $sf "MUXF7=$muxf7"
puts $sf "MUXF8=$muxf8"
puts $sf "BRAM=$bram"
puts $sf "DSPS=$dsps"
puts $sf "CONTROL_SETS=$cs_cnt"
puts $sf "DONT_TOUCH_CELLS=$dt_cells"
puts $sf "WORST_LEVELS=$worst_levels"
puts $sf "WORST_DELAY=$worst_delay"
puts $sf "WORST_LOGIC_DELAY=$worst_logic_delay"
puts $sf "WORST_NET_DELAY=$worst_net_delay"
puts $sf "WORST_MAX_FANOUT=$worst_max_fanout"
puts $sf "WORST_START=$worst_start"
puts $sf "WORST_END=$worst_end"
puts $sf "WARNINGS=$warn_cnt"
puts $sf "CRITICAL_WARNINGS=$crit_cnt"
puts $sf "ELAPSED_S=$elapsed"
close $sf
