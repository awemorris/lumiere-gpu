# Mock Vivado test suite for mk/vivado-build.tcl and board.tcl hooks.
# Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib

set script_dir [file dirname [file normalize [info script]]]
set root [file normalize [file join $script_dir ..]]
set scratch_root [file join $root build .lint-board-tcl.[pid]]
file mkdir $scratch_root

set ::test_pass 0
set ::test_fail 0

proc cleanup {} {
	global scratch_root
	catch {file delete -force $scratch_root}
}

proc pass {name} {
	incr ::test_pass
	puts "PASS: $name"
}

proc fail {name msg} {
	incr ::test_fail
	puts stderr "FAIL: $name -- $msg"
}

# Build a self-contained mock runner script that stubs Vivado commands and
# sources mk/vivado-build.tcl (or an override path).
proc write_mock_runner {path} {
	set fh [open $path w]
	puts $fh {
set mock_cmd_log [list]
set mock_scenario [expr {[info exists ::env(MOCK_SCENARIO)] ? $::env(MOCK_SCENARIO) : "valid"}]
set mock_build_tcl [lindex $argv 0]
set argv [lrange $argv 1 end]

# Default mock netlist model for soc-mp1-xcku5p checks.
array set ::mock_cell_props {
	u_cpu/u_rst_sync/s1_reg,IS_SEQUENTIAL 1
	u_cpu/u_rst_sync/s1_reg,ASYNC_REG     TRUE
	u_cpu/u_rst_sync/s1_reg,REF_NAME      FDCE
	u_cpu/u_rst_sync/s2_reg,IS_SEQUENTIAL 1
	u_cpu/u_rst_sync/s2_reg,ASYNC_REG     TRUE
	u_cpu/u_rst_sync/s2_reg,REF_NAME      FDCE
	u_cpu/core_rst_pipe_q_reg,IS_SEQUENTIAL 1
	u_cpu/core_rst_pipe_q_reg,REF_NAME      FDCE
	u_clk/sync_per/s1_reg,IS_SEQUENTIAL 1
	u_clk/sync_per/s1_reg,ASYNC_REG     TRUE
	u_clk/sync_per/s1_reg,REF_NAME      FDCE
	u_clk/sync_per/s2_reg,IS_SEQUENTIAL 1
	u_clk/sync_per/s2_reg,ASYNC_REG     TRUE
	u_clk/sync_per/s2_reg,REF_NAME      FDCE
	u_clk/per_rst_pipe_reg,IS_SEQUENTIAL 1
	u_clk/per_rst_pipe_reg,REF_NAME      FDCE
	u_fan/pwm_obuf,REF_NAME              OBUF
	u_fan/pwm_q_reg,REF_NAME             FDRE
}
set ::mock_cells {
	u_cpu/u_rst_sync/s1_reg
	u_cpu/u_rst_sync/s2_reg
	u_cpu/core_rst_pipe_q_reg
	u_clk/sync_per/s1_reg
	u_clk/sync_per/s2_reg
	u_clk/per_rst_pipe_reg
	u_fan/pwm_obuf
	u_fan/pwm_q_reg
}

array set ::mock_pin_cell {
	u_cpu/u_rst_sync/s1_reg/Q    u_cpu/u_rst_sync/s1_reg
	u_cpu/u_rst_sync/s2_reg/D    u_cpu/u_rst_sync/s2_reg
	u_cpu/u_rst_sync/s2_reg/Q    u_cpu/u_rst_sync/s2_reg
	u_cpu/u_rst_sync/s2_reg/C    u_cpu/u_rst_sync/s2_reg
	u_cpu/core_rst_pipe_q_reg/D  u_cpu/core_rst_pipe_q_reg
	u_cpu/core_rst_pipe_q_reg/Q  u_cpu/core_rst_pipe_q_reg
	u_cpu/core_rst_pipe_q_reg/C  u_cpu/core_rst_pipe_q_reg
	u_cpu/core_rst_pipe_q_reg/CLR u_cpu/core_rst_pipe_q_reg
	u_cpu/load0/CLR              u_cpu/load0
	u_clk/sync_per/s1_reg/Q      u_clk/sync_per/s1_reg
	u_clk/sync_per/s2_reg/D      u_clk/sync_per/s2_reg
	u_clk/sync_per/s2_reg/Q      u_clk/sync_per/s2_reg
	u_clk/per_rst_pipe_reg/D     u_clk/per_rst_pipe_reg
	u_clk/per_rst_pipe_reg/Q     u_clk/per_rst_pipe_reg
	u_clk/per_rst_pipe_reg/C     u_clk/per_rst_pipe_reg
	u_clk/per_rst_pipe_reg/CLR   u_clk/per_rst_pipe_reg
	u_fan/pwm_obuf/O             u_fan/pwm_obuf
	u_fan/pwm_obuf/I             u_fan/pwm_obuf
	u_fan/pwm_q_reg/Q            u_fan/pwm_q_reg
}
array set ::mock_pin_net {
	u_cpu/u_rst_sync/s1_reg/Q     net_cpu_s1_q
	u_cpu/u_rst_sync/s2_reg/D     net_cpu_s1_q
	u_cpu/u_rst_sync/s2_reg/Q     net_cpu_s2_q
	u_cpu/u_rst_sync/s2_reg/C     net_cpu_clk
	u_cpu/core_rst_pipe_q_reg/D   net_cpu_s2_q
	u_cpu/core_rst_pipe_q_reg/Q   net_cpu_pipe_q
	u_cpu/core_rst_pipe_q_reg/C   net_cpu_clk
	u_cpu/core_rst_pipe_q_reg/CLR net_cpu_clr
	u_clk/sync_per/s1_reg/Q       net_per_s1_q
	u_clk/sync_per/s2_reg/D       net_per_s1_q
	u_clk/sync_per/s2_reg/Q       net_per_s2_q
	u_clk/per_rst_pipe_reg/D      net_per_s2_q
	u_clk/per_rst_pipe_reg/Q      net_per_pipe_q
	u_clk/per_rst_pipe_reg/C      net_per_clk
	u_clk/per_rst_pipe_reg/CLR    net_per_clr
	u_fan/pwm_obuf/O              net_fan_pwm
	u_fan/pwm_obuf/I              net_fan_pwm_in
	u_fan/pwm_q_reg/Q             net_fan_pwm_in
}
array set ::mock_net_in_pins {
	net_cpu_s1_q   {u_cpu/u_rst_sync/s2_reg/D}
	net_cpu_s2_q   {u_cpu/core_rst_pipe_q_reg/D}
	net_cpu_pipe_q {u_cpu/load0/CLR}
	net_per_s1_q   {u_clk/sync_per/s2_reg/D}
	net_per_s2_q   {u_clk/per_rst_pipe_reg/D}
}
array set ::mock_net_out_pins {
	net_cpu_s1_q   {u_cpu/u_rst_sync/s1_reg/Q}
	net_cpu_s2_q   {u_cpu/u_rst_sync/s2_reg/Q}
	net_cpu_clr    {u_cpu/clr_drv/O}
	net_per_s1_q   {u_clk/sync_per/s1_reg/Q}
	net_per_s2_q   {u_clk/sync_per/s2_reg/Q}
	net_fan_pwm    {u_fan/pwm_obuf/O}
	net_fan_pwm_in {u_fan/pwm_q_reg/Q}
}
array set ::mock_port_props {
	fan_pwm,DIRECTION   OUT
	fan_pwm,PACKAGE_PIN E15
	fan_pwm,IOSTANDARD  LVCMOS18
	fan_pwm,PULLDOWN    TRUE
}
array set ::mock_port_net {
	fan_pwm net_fan_pwm
}
array set ::mock_net_type {
	net_fan_pwm_in SIGNAL
}

# Apply scenario mutations to the mock netlist.
switch -- $mock_scenario {
	valid {}
	per_bram_en {
		lappend ::mock_cells u_ocm/mem_reg
		set ::mock_cell_props(u_ocm/mem_reg,IS_SEQUENTIAL) 1
		set ::mock_cell_props(u_ocm/mem_reg,REF_NAME) RAMB36E2
		set ::mock_pin_cell(u_ocm/mem_reg/ENARDEN) u_ocm/mem_reg
		lappend ::mock_net_in_pins(net_per_s2_q) u_ocm/mem_reg/ENARDEN
	}
	per_lut_in {
		lappend ::mock_cells u_per/rst_lut
		set ::mock_cell_props(u_per/rst_lut,IS_SEQUENTIAL) 0
		set ::mock_cell_props(u_per/rst_lut,REF_NAME) LUT2
		set ::mock_pin_cell(u_per/rst_lut/I0) u_per/rst_lut
		lappend ::mock_net_in_pins(net_per_s2_q) u_per/rst_lut/I0
	}
	per_ce {
		set ::mock_pin_cell(u_clk/per_rst_pipe_reg/CE) u_clk/per_rst_pipe_reg
		lappend ::mock_net_in_pins(net_per_s2_q) u_clk/per_rst_pipe_reg/CE
	}
	per_3ffs {
		lappend ::mock_cells u_clk/sync_per/s2_reg_replica
		set ::mock_cell_props(u_clk/sync_per/s2_reg_replica,IS_SEQUENTIAL) 1
		set ::mock_cell_props(u_clk/sync_per/s2_reg_replica,ASYNC_REG) TRUE
		set ::mock_cell_props(u_clk/sync_per/s2_reg_replica,REF_NAME) FDCE
	}
	per_no_async_reg {
		set ::mock_cell_props(u_clk/sync_per/s2_reg,ASYNC_REG) FALSE
	}
	per_missing_sync {
		set new_cells [list]
		foreach c $::mock_cells {
			if {![string match "*u_clk/sync_per/*" $c]} {
				lappend new_cells $c
			}
		}
		set ::mock_cells $new_cells
	}
	per_missing_pipe {
		set new_cells [list]
		foreach c $::mock_cells {
			if {$c ne "u_clk/per_rst_pipe_reg"} {
				lappend new_cells $c
			}
		}
		set ::mock_cells $new_cells
	}
	per_post_route_bram {}
}

proc _log_cmd {args} {
	lappend ::mock_cmd_log $args
	puts "CMD: [join $args { }]"
}

proc version {args} { return "2026.1" }
proc set_param {args} { _log_cmd set_param {*}$args }
proc set_part {args} { _log_cmd set_part {*}$args }
proc set_msg_config {args} { _log_cmd set_msg_config {*}$args }
proc close_project {args} { _log_cmd close_project {*}$args }
proc open_checkpoint {args} { _log_cmd open_checkpoint {*}$args }
proc read_verilog {args} { _log_cmd read_verilog [llength [lindex $args 0]] }
proc read_xdc {args} { _log_cmd read_xdc {*}$args }
proc read_ip {args} { _log_cmd read_ip {*}$args }
proc synth_design {args} { _log_cmd synth_design {*}$args }
proc opt_design {args} { _log_cmd opt_design {*}$args }
proc place_design {args} { _log_cmd place_design {*}$args }
proc phys_opt_design {args} { _log_cmd phys_opt_design {*}$args }
proc route_design {args} {
	_log_cmd route_design {*}$args
	if {$::mock_scenario eq "per_post_route_bram"} {
		lappend ::mock_cells u_ocm/mem_reg
		set ::mock_cell_props(u_ocm/mem_reg,IS_SEQUENTIAL) 1
		set ::mock_cell_props(u_ocm/mem_reg,REF_NAME) RAMB36E2
		set ::mock_pin_cell(u_ocm/mem_reg/ENARDEN) u_ocm/mem_reg
		lappend ::mock_net_in_pins(net_per_s2_q) u_ocm/mem_reg/ENARDEN
	}
}
proc write_checkpoint {args} { _log_cmd write_checkpoint {*}$args }
proc write_bitstream {args} { _log_cmd write_bitstream {*}$args }
proc set_property {args} { _log_cmd set_property {*}$args }
proc report_utilization {args} { _log_cmd report_utilization {*}$args }
proc report_design_analysis {args} { _log_cmd report_design_analysis {*}$args }
proc report_control_sets {args} { _log_cmd report_control_sets {*}$args }
proc report_high_fanout_nets {args} { _log_cmd report_high_fanout_nets {*}$args }
proc report_clock_interaction {args} { _log_cmd report_clock_interaction {*}$args }
proc report_drc {args} { _log_cmd report_drc {*}$args }
proc report_methodology {args} { _log_cmd report_methodology {*}$args }
proc report_timing {args} { _log_cmd report_timing {*}$args }
proc report_clocks {args} { _log_cmd report_clocks {*}$args }
proc get_msg_config {args} { return 0 }

proc report_timing_summary {args} {
	_log_cmd report_timing_summary {*}$args
	if {[lsearch -exact $args -return_string] >= 0} {
		return "Design Timing Summary\nWNS(ns) TNS(ns) TNS Failing Endpoints TNS Total Endpoints WHS(ns) THS(ns) THS Failing Endpoints THS Total Endpoints WPWS(ns) TPWS(ns) TPWS Failing Endpoints TPWS Total Endpoints\n------- ------- --------------------- ------------------- ------- ------- --------------------- ------------------- -------- -------- ---------------------- --------------------\n  0.250   0.000                     0                1000   0.050   0.000                     0                1000    1.500    0.000                      0                  500\n"
	}
	return ""
}

proc get_ports {args} {
	set name [lindex $args end]
	if {[info exists ::mock_port_net($name)]} {
		return [list $name]
	}
	return [list]
}

proc get_cells {args} {
	set of_obj ""
	set filter ""
	for {set i 0} {$i < [llength $args]} {incr i} {
		set a [lindex $args $i]
		if {$a eq "-of_objects"} {
			incr i
			set of_obj [lindex $args $i]
		} elseif {$a eq "-filter"} {
			incr i
			set filter [lindex $args $i]
		}
	}
	if {$of_obj ne ""} {
		if {[info exists ::mock_pin_cell($of_obj)]} {
			return [list $::mock_pin_cell($of_obj)]
		}
		return [list]
	}
	if {[string match "*DSP48*" $filter]} {
		return [list]
	}
	if {[regexp {NAME =~ ([^ ]+)} $filter -> pat]} {
		set want_seq [string match "*IS_SEQUENTIAL*" $filter]
		set res [list]
		foreach c $::mock_cells {
			if {[string match $pat $c]} {
				if {!$want_seq || ([info exists ::mock_cell_props($c,IS_SEQUENTIAL)] && $::mock_cell_props($c,IS_SEQUENTIAL))} {
					lappend res $c
				}
			}
		}
		return $res
	}
	return [list]
}

proc get_pins {args} {
	set of_obj ""
	set filter ""
	set leaf 0
	for {set i 0} {$i < [llength $args]} {incr i} {
		set a [lindex $args $i]
		if {$a eq "-of_objects"} {
			incr i
			set of_obj [lindex $args $i]
		} elseif {$a eq "-filter"} {
			incr i
			set filter [lindex $args $i]
		} elseif {$a eq "-leaf"} {
			set leaf 1
		}
	}
	if {$leaf} {
		if {[string match "*DIRECTION == IN*" $filter]} {
			if {[info exists ::mock_net_in_pins($of_obj)]} {
				return $::mock_net_in_pins($of_obj)
			}
			return [list]
		}
		if {[string match "*DIRECTION == OUT*" $filter]} {
			if {[info exists ::mock_net_out_pins($of_obj)]} {
				return $::mock_net_out_pins($of_obj)
			}
			return [list]
		}
		return [list]
	}
	if {[regexp {NAME =~ \*/([A-Za-z0-9_]+)} $filter -> suffix]} {
		set p "${of_obj}/${suffix}"
		if {[info exists ::mock_pin_cell($p)]} {
			return [list $p]
		}
		return [list]
	}
	if {[string match "*DIRECTION == IN*" $filter]} {
		if {$of_obj eq "u_fan/pwm_obuf"} {
			return [list u_fan/pwm_obuf/I]
		}
	}
	return [list]
}

proc get_nets {args} {
	set of_obj ""
	for {set i 0} {$i < [llength $args]} {incr i} {
		if {[lindex $args $i] eq "-of_objects"} {
			incr i
			set of_obj [lindex $args $i]
		}
	}
	set res [list]
	foreach o $of_obj {
		if {[info exists ::mock_pin_net($o)]} {
			lappend res $::mock_pin_net($o)
		} elseif {[info exists ::mock_port_net($o)]} {
			lappend res $::mock_port_net($o)
		}
	}
	return $res
}

proc get_timing_paths {args} {
	set kind setup
	if {[lsearch -exact $args -hold] >= 0} {
		set kind hold
	}
	return [list "path_${kind}"]
}

proc get_property {args} {
	set idx 0
	if {[lindex $args 0] eq "-quiet"} {
		set idx 1
	}
	set prop [lindex $args $idx]
	set obj  [lindex $args [expr {$idx + 1}]]
	if {$prop eq "SLACK"} {
		if {$obj eq "path_hold"} { return "0.050" }
		return "0.250"
	}
	if {[info exists ::mock_cell_props($obj,$prop)]} {
		return $::mock_cell_props($obj,$prop)
	}
	if {[info exists ::mock_port_props($obj,$prop)]} {
		return $::mock_port_props($obj,$prop)
	}
	if {$prop eq "TYPE" && [info exists ::mock_net_type($obj)]} {
		return $::mock_net_type($obj)
	}
	return ""
}

# Stub out verify_constraints.tcl procs when sourced by vivado-build.tcl.
proc mp1_check_constraints {args} { _log_cmd mp1_check_constraints {*}$args }
proc mp1_check_sdio_iob {args} { _log_cmd mp1_check_sdio_iob {*}$args }
proc mp1_check_bus_skew_slack {args} { _log_cmd mp1_check_bus_skew_slack {*}$args }

# Override source so verify_constraints.tcl uses stubs above.
rename source _real_source
proc source {path} {
	if {[file tail $path] eq "verify_constraints.tcl"} {
		return
	}
	uplevel 1 [list _real_source $path]
}

source $mock_build_tcl
}
	close $fh
}

set runner [file join $scratch_root mock_runner.tcl]
write_mock_runner $runner

# Prepare fake IP and bootrom.hex for soc-mp1-xcku5p runs.
set mp1_ipdir [file join $scratch_root mp1_ip]
file mkdir [file join $mp1_ipdir atg_xcku5p_ddr4]
close [open [file join $mp1_ipdir atg_xcku5p_ddr4 atg_xcku5p_ddr4.xci] w]

proc run_mock {board top part env_dict {build_tcl ""}} {
	global root scratch_root runner mp1_ipdir
	if {$build_tcl eq ""} {
		set build_tcl [file join $root mk vivado-build.tcl]
	}
	set out [file join $scratch_root "out_[incr ::run_seq]"]
	file mkdir $out
	if {$board eq "soc-mp1-xcku5p"} {
		set bh [open [file join $out bootrom.hex] w]
		puts $bh "00000013"
		close $bh
		close [open [file join $out vivado.log] w]
		set ipdir $mp1_ipdir
	} else {
		set ipdir ""
	}
	set env_cmd [list env]
	foreach k {VIVADO_OPT_DIRECTIVE VIVADO_PLACE_DIRECTIVE VIVADO_PHYS_DIRECTIVE VIVADO_ROUTE_DIRECTIVE VIVADO_STRATEGY VIVADO_FROM_SYNTH VIVADO_SYNTH_ONLY VIVADO_RTL_ONLY VIVADO_NO_BITSTREAM VIVADO_FORCE_BITSTREAM VIVADO_RESET_REPLICATE VIVADO_ROUTE_MARGIN_PS MOCK_SCENARIO} {
		lappend env_cmd -u $k
	}
	dict for {k v} $env_dict {
		lappend env_cmd "${k}=${v}"
	}
	set topdir [file join $root boards $board]
	set rc [catch {exec {*}$env_cmd [info nameofexecutable] $runner $build_tcl $root $topdir $top $out $part $ipdir 2>@1} output]
	return [list $rc $output]
}

# --- Item 1 tests: opt_design default ---
# 1a. VIVADO_OPT_DIRECTIVE unset (even with non-Default VIVADO_STRATEGY)
lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create VIVADO_STRATEGY Area_Explore]] rc out
if {$rc == 0 && [string match "*strategy Area_Explore opt NoBramPowerOpt *" $out] && [string match "*CMD: opt_design -directive NoBramPowerOpt*" $out]} {
	pass "item1: VIVADO_OPT_DIRECTIVE unset defaults to NoBramPowerOpt and overrides VIVADO_STRATEGY"
} else {
	fail "item1: VIVADO_OPT_DIRECTIVE unset" "rc=$rc\n$out"
}

# 1b. VIVADO_OPT_DIRECTIVE empty string
lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create VIVADO_OPT_DIRECTIVE "" VIVADO_STRATEGY Performance_Explore]] rc out
if {$rc == 0 && [string match "*strategy Performance_Explore opt NoBramPowerOpt *" $out] && [string match "*CMD: opt_design -directive NoBramPowerOpt*" $out]} {
	pass "item1: VIVADO_OPT_DIRECTIVE empty defaults to NoBramPowerOpt"
} else {
	fail "item1: VIVADO_OPT_DIRECTIVE empty" "rc=$rc\n$out"
}

# 1c. VIVADO_OPT_DIRECTIVE caller-supplied custom value
lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create VIVADO_OPT_DIRECTIVE ExploreArea]] rc out
if {$rc == 0 && [string match "*strategy Default opt ExploreArea *" $out] && [string match "*CMD: opt_design -directive ExploreArea*" $out]} {
	pass "item1: VIVADO_OPT_DIRECTIVE custom value preserved"
} else {
	fail "item1: VIVADO_OPT_DIRECTIVE custom value" "rc=$rc\n$out"
}

# 1d. VIVADO_FROM_SYNTH uses the same NoBramPowerOpt default
set fake_dcp [file join $scratch_root fake_synth.dcp]
close [open $fake_dcp w]
lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create VIVADO_FROM_SYNTH $fake_dcp VIVADO_STRATEGY Area_Explore]] rc out
if {$rc == 0 && [string match "*strategy Area_Explore opt NoBramPowerOpt *" $out] && [string match "*CMD: open_checkpoint $fake_dcp*" $out] && [string match "*CMD: opt_design -directive NoBramPowerOpt*" $out]} {
	pass "item1: VIVADO_FROM_SYNTH uses NoBramPowerOpt default"
} else {
	fail "item1: VIVADO_FROM_SYNTH" "rc=$rc\n$out"
}

# --- Item 2 tests: peripheral reset synchronizer (u_clk/sync_per) ---
# 2a. Valid case (default VIVADO_RESET_REPLICATE=1)
lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create]] rc out
if {$rc == 0 && [string match "*per reset post_phys_opt PASS*" $out] && [string match "*per reset post_route PASS*" $out]} {
	pass "item2: valid u_clk/sync_per passes at post_phys_opt and post_route"
} else {
	fail "item2: valid u_clk/sync_per" "rc=$rc\n$out"
}

# 2b. Valid case with VIVADO_RESET_REPLICATE=0 (must still run both CPU and per checks)
lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create VIVADO_RESET_REPLICATE 0]] rc out
if {$rc == 0 && [string match "*per reset post_phys_opt PASS*" $out] && [string match "*per reset post_route PASS*" $out] && [string match "*cpu reset post_route PASS*" $out]} {
	pass "item2: VIVADO_RESET_REPLICATE=0 still runs u_clk/sync_per and CPU checks"
} else {
	fail "item2: VIVADO_RESET_REPLICATE=0" "rc=$rc\n$out"
}

# 2c. Negative cases (each must abort with its specific reason string)
foreach neg {
	{per_bram_en      "item2-neg: s2/Q drives BRAM enable"      "*per reset check (post_phys_opt): s2/Q drives non-D or unexpected pin 'u_ocm/mem_reg/ENARDEN'*"}
	{per_lut_in       "item2-neg: s2/Q drives LUT input"        "*per reset check (post_phys_opt): s2/Q drives non-D or unexpected pin 'u_per/rst_lut/I0'*"}
	{per_ce           "item2-neg: s2/Q drives CE pin"           "*per reset check (post_phys_opt): s2/Q drives non-D or unexpected pin 'u_clk/per_rst_pipe_reg/CE'*"}
	{per_3ffs         "item2-neg: 3 sync FFs"                   "*per reset check (post_phys_opt): synchronizer FF count mismatch (s1=1, s2=2, total=3; expected 1/1/2)*"}
	{per_no_async_reg "item2-neg: missing ASYNC_REG"            "*per reset check (post_phys_opt): synchronizer FF 'u_clk/sync_per/s2_reg' missing ASYNC_REG*"}
	{per_missing_sync "item2-neg: sync_per register not found"  "*per reset check (post_phys_opt): synchronizer FF count mismatch (s1=0, s2=0, total=0; expected 1/1/2)*"}
	{per_missing_pipe "item2-neg: per_rst_pipe_reg not found"   "*per reset check (post_phys_opt): no *u_clk/per_rst_pipe_reg* registers found*"}
	{per_post_route_bram "item2-neg: post_route catches BRAM enable" "*per reset check (post_route): s2/Q drives non-D or unexpected pin 'u_ocm/mem_reg/ENARDEN'*"}
} {
	lassign $neg scen label pat
	lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create MOCK_SCENARIO $scen]] rc out
	if {$rc != 0 && [string match $pat $out]} {
		pass $label
	} else {
		fail $label "rc=$rc expected=$pat\n$out"
	}
}

# --- Other 3 boards invariance check ---
set base_tcl [file join $scratch_root base_vivado_build.tcl]
if {[catch {exec git -C $root show 7d4ec0ba:mk/vivado-build.tcl > $base_tcl} err]} {
	fail "other-boards: extract 7d4ec0ba:mk/vivado-build.tcl" $err
} else {
	foreach bspec {
		{atg1-pcie-dgpu-kc705  atg_kc705_top  xc7k325tffg900-2}
		{atg1-pcie-dgpu-zcu106 atg_zcu106_top xczu7ev-ffvc1156-2-e}
		{atg1-pcie-dgpu-xcku5p atg_xcku5p_top xcku5p-ffvb676-2-i}
	} {
		lassign $bspec bname btop bpart
		lassign [run_mock $bname $btop $bpart [dict create] $base_tcl] rc0 out0
		lassign [run_mock $bname $btop $bpart [dict create]] rc1 out1
		# Normalize per-run output directory names before comparing.
		regsub -all {out_[0-9]+} $out0 {out_N} n0
		regsub -all {out_[0-9]+} $out1 {out_N} n1
		if {$rc0 == 0 && $rc1 == 0 && $n0 eq $n1} {
			pass "other-boards: $bname identical to 7d4ec0ba"
		} else {
			fail "other-boards: $bname" "rc0=$rc0 rc1=$rc1 diff detected"
		}
	}
}

cleanup
puts "SUMMARY: $::test_pass passed, $::test_fail failed"
if {$::test_fail > 0} {
	exit 1
}
exit 0
