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
array set ::mock_pin_clocks {
	u_cpu/u_rst_sync/s2_reg/C {clk_cpu_mmcm}
}
array set ::mock_base_unc {
	clk_cpu_mmcm,setup 0.065
	clk_cpu_mmcm,hold  ""
}
array set ::mock_user_unc {
	clk_cpu_mmcm,setup ""
	clk_cpu_mmcm,hold  ""
}
set ::mock_unc_history [list]
set ::mock_after_route 0
set ::mock_setup_unc_empty_post_route 0
set ::mock_user_unc_always_empty 0
set ::mock_ignore_add_unc 0
set ::mock_xdc_mode "history"
set ::mock_post_route_wns "0.250"
set ::mock_post_route_whs "0.050"
set ::mock_route_35_39 0
set ::mock_route_35_39_msg_count 0
set ::mock_hold_changes_post_remove 0
set ::mock_uunc_nonzero_only_post_remove 0
set ::mock_known_clocks {clk_cpu_mmcm clk_other}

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
	clk_two_clocks {
		set ::mock_pin_clocks(u_cpu/u_rst_sync/s2_reg/C) {clk_cpu_a clk_cpu_b}
	}
	pre_existing_unc {
		set ::mock_user_unc(clk_cpu_mmcm,setup) 0.075
	}
	unc_unreadable_post_route {
		set ::mock_setup_unc_empty_post_route 1
	}
	user_unc_empty_ok {
		set ::mock_user_unc_always_empty 1
		set ::mock_base_unc(clk_cpu_mmcm,hold) ""
	}
	unc_no_increase {
		set ::mock_ignore_add_unc 1
	}
	xdc_1line_only {
		set ::mock_xdc_mode "1line_only"
	}
	xdc_3lines {
		set ::mock_xdc_mode "3lines"
	}
	xdc_line2_nonzero {
		set ::mock_xdc_mode "line2_nonzero"
	}
	xdc_line2_diff_clk {
		set ::mock_xdc_mode "line2_diff_clk"
	}
	xdc_hold_present {
		set ::mock_xdc_mode "hold_present"
	}
	xdc_of_objects_ok {
		set ::mock_xdc_mode "of_objects_ok"
	}
	xdc_zero_margin_1line {
		set ::mock_xdc_mode "zero_margin_1line"
	}
	wns_below_margin {
		set ::mock_post_route_wns "0.100"
	}
	route_35_39 {
		set ::mock_route_35_39 1
	}
	route_35_39_msg_count_only {
		set ::mock_route_35_39_msg_count 1
	}
	route_35_39_neg_whs {
		set ::mock_route_35_39 1
		set ::mock_post_route_whs "-0.020"
	}
	hold_changes_post_remove {
		set ::mock_hold_changes_post_remove 1
	}
	uunc_nonzero_only_post_remove {
		set ::mock_uunc_nonzero_only_post_remove 1
	}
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
	set ::mock_after_route 1
	if {$::mock_route_35_39} {
		set lfh [open [file join $::out vivado.log] a]
		puts $lfh "CRITICAL WARNING: \[Route 35-39\] The Router failed to meet the timing constraints."
		close $lfh
	}
	if {$::mock_scenario eq "per_post_route_bram"} {
		lappend ::mock_cells u_ocm/mem_reg
		set ::mock_cell_props(u_ocm/mem_reg,IS_SEQUENTIAL) 1
		set ::mock_cell_props(u_ocm/mem_reg,REF_NAME) RAMB36E2
		set ::mock_pin_cell(u_ocm/mem_reg/ENARDEN) u_ocm/mem_reg
		lappend ::mock_net_in_pins(net_per_s2_q) u_ocm/mem_reg/ENARDEN
	}
}
proc get_clocks {args} {
	set of_obj ""
	set name_pat ""
	for {set i 0} {$i < [llength $args]} {incr i} {
		set a [lindex $args $i]
		if {$a eq "-of_objects"} {
			incr i
			set of_obj [lindex $args $i]
		} elseif {$a eq "-quiet"} {
			continue
		} else {
			set name_pat $a
		}
	}
	if {$of_obj ne ""} {
		set pin [lindex $of_obj 0]
		if {[info exists ::mock_pin_clocks($pin)]} {
			set res [list]
			foreach cn $::mock_pin_clocks($pin) {
				lappend res "CLKOBJ:${cn}"
			}
			return $res
		}
		return [list]
	}
	if {$name_pat ne ""} {
		set res [list]
		foreach cn $::mock_known_clocks {
			if {[string match $name_pat $cn]} {
				lappend res "CLKOBJ:${cn}"
			}
		}
		return $res
	}
	return [list]
}
proc set_clock_uncertainty {args} {
	_log_cmd set_clock_uncertainty {*}$args
	set is_setup 0
	set is_hold 0
	set positional [list]
	foreach a $args {
		if {$a eq "-setup"} {
			set is_setup 1
		} elseif {$a eq "-hold"} {
			set is_hold 1
		} else {
			lappend positional $a
		}
	}
	set val [format "%.3f" [lindex $positional 0]]
	set clk_arg [lindex $positional 1]
	if {![regexp {^CLKOBJ:(.+)$} $clk_arg -> clk]} {
		error "\[Common 17-55\] set_clock_uncertainty expected clock object from get_clocks, got plain string '$clk_arg'"
	}
	if {$::mock_ignore_add_unc && $val > 0} {
		return
	}
	if {!$is_setup && !$is_hold} {
		set ::mock_user_unc($clk,setup) $val
		set ::mock_user_unc($clk,hold) $val
		lappend ::mock_unc_history "set_clock_uncertainty $val \[get_clocks $clk\]"
	} else {
		set flags ""
		if {$is_setup} {
			set ::mock_user_unc($clk,setup) $val
			append flags " -setup"
		}
		if {$is_hold} {
			set ::mock_user_unc($clk,hold) $val
			append flags " -hold"
		}
		lappend ::mock_unc_history "set_clock_uncertainty${flags} $val \[get_clocks $clk\]"
	}
}
proc write_checkpoint {args} {
	if {$::mock_after_route} {
		puts "POST_ROUTE_UNC_AT_CMD write_checkpoint setup=$::mock_user_unc(clk_cpu_mmcm,setup) hold=$::mock_user_unc(clk_cpu_mmcm,hold)"
	}
	_log_cmd write_checkpoint {*}$args
}
proc write_bitstream {args} { _log_cmd write_bitstream {*}$args }
proc set_property {args} { _log_cmd set_property {*}$args }
proc report_utilization {args} {
	if {$::mock_after_route} {
		puts "POST_ROUTE_UNC_AT_CMD report_utilization setup=$::mock_user_unc(clk_cpu_mmcm,setup) hold=$::mock_user_unc(clk_cpu_mmcm,hold)"
	}
	_log_cmd report_utilization {*}$args
}
proc report_design_analysis {args} { _log_cmd report_design_analysis {*}$args }
proc report_control_sets {args} { _log_cmd report_control_sets {*}$args }
proc report_high_fanout_nets {args} { _log_cmd report_high_fanout_nets {*}$args }
proc report_clock_interaction {args} { _log_cmd report_clock_interaction {*}$args }
proc report_drc {args} { _log_cmd report_drc {*}$args }
proc report_methodology {args} { _log_cmd report_methodology {*}$args }
proc report_timing {args} { _log_cmd report_timing {*}$args }
proc report_clocks {args} { _log_cmd report_clocks {*}$args }
proc get_msg_config {args} {
	set id_idx [lsearch -exact $args -id]
	if {$id_idx >= 0 && ($id_idx + 1) < [llength $args]} {
		set msg_id [lindex $args [expr {$id_idx + 1}]]
		if {$msg_id eq "Route 35-39" && $::mock_after_route && ($::mock_route_35_39 || $::mock_route_35_39_msg_count)} {
			return 1
		}
	}
	return 0
}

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
		_log_cmd get_cells_dsp48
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
	if {$of_obj ne "" && [llength $of_obj] == 1} {
		set of_obj [lindex $of_obj 0]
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
	set from_clk ""
	set idx [lsearch -exact $args -from]
	if {$idx >= 0 && ($idx + 1) < [llength $args]} {
		set cand [lindex $args [expr {$idx + 1}]]
		if {[regexp {^CLKOBJ:(.+)$} $cand -> cname]} {
			set from_clk $cname
		} elseif {[lsearch -exact $::mock_known_clocks $cand] >= 0} {
			error "\[Common 17-55\] get_timing_paths -from expected clock object from get_clocks, got plain string '$cand'"
		}
	}
	set tidx [lsearch -exact $args -to]
	if {$tidx >= 0 && ($tidx + 1) < [llength $args]} {
		set tcand [lindex $args [expr {$tidx + 1}]]
		if {[lsearch -exact $::mock_known_clocks $tcand] >= 0} {
			error "\[Common 17-55\] get_timing_paths -to expected clock object from get_clocks, got plain string '$tcand'"
		}
	}
	if {$from_clk ne ""} {
		return [list "path_${from_clk}_${kind}"]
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
	if {$prop eq "NAME"} {
		if {[llength $obj] == 1} {
			set obj [lindex $obj 0]
		}
		if {[regexp {^CLKOBJ:(.+)$} $obj -> cname]} {
			return $cname
		}
		return $obj
	}
	if {$prop eq "UNCERTAINTY"} {
		if {$::mock_after_route && $::mock_setup_unc_empty_post_route && [string match "*_setup" $obj]} {
			return ""
		}
		if {$::mock_after_route && $::mock_hold_changes_post_remove && [string match "*_hold" $obj]} {
			return "0.050"
		}
		if {[regexp {^path_(.+)_(setup|hold)$} $obj -> clk kind]} {
			if {![info exists ::mock_base_unc($clk,$kind)]} {
				return ""
			}
			set base $::mock_base_unc($clk,$kind)
			set usr [expr {[info exists ::mock_user_unc($clk,$kind)] && $::mock_user_unc($clk,$kind) ne "" ? $::mock_user_unc($clk,$kind) : ""}]
			if {$base eq ""} {
				if {$usr ne "" && abs($usr) > 1e-9} {
					return [format "%.3f" $usr]
				}
				return ""
			}
			set uval [expr {$usr eq "" ? 0.0 : $usr}]
			return [format "%.3f" [expr {$base + $uval}]]
		}
		return ""
	}
	if {$prop eq "USER_UNCERTAINTY"} {
		if {$::mock_after_route && $::mock_uunc_nonzero_only_post_remove && [string match "*_setup" $obj]} {
			return "0.025"
		}
		if {$::mock_user_unc_always_empty} {
			return ""
		}
		if {[regexp {^path_(.+)_(setup|hold)$} $obj -> clk kind]} {
			if {[info exists ::mock_user_unc($clk,$kind)]} {
				return $::mock_user_unc($clk,$kind)
			}
		}
		return ""
	}
	if {$prop eq "SLACK"} {
		if {$obj eq "path_hold"} {
			if {$::mock_after_route} { return $::mock_post_route_whs }
			return "0.050"
		}
		if {$::mock_after_route} { return $::mock_post_route_wns }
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
proc mp1_check_constraints {stage outdir} {
	_log_cmd mp1_check_constraints $stage $outdir
	if {$stage eq "post_route"} {
		set xfh [open [file join $outdir post_route_constraints.xdc] w]
		puts $xfh "# mock post_route_constraints.xdc"
		switch -- $::mock_xdc_mode {
			history {
				foreach hl $::mock_unc_history {
					puts $xfh $hl
				}
			}
			1line_only {
				puts $xfh "set_clock_uncertainty -setup 0.150 \[get_clocks clk_cpu_mmcm\]"
			}
			3lines {
				puts $xfh "set_clock_uncertainty -setup 0.150 \[get_clocks clk_cpu_mmcm\]"
				puts $xfh "set_clock_uncertainty -setup 0.000 \[get_clocks clk_cpu_mmcm\]"
				puts $xfh "set_clock_uncertainty -setup 0.000 \[get_clocks clk_cpu_mmcm\]"
			}
			line2_nonzero {
				puts $xfh "set_clock_uncertainty -setup 0.150 \[get_clocks clk_cpu_mmcm\]"
				puts $xfh "set_clock_uncertainty -setup 0.050 \[get_clocks clk_cpu_mmcm\]"
			}
			line2_diff_clk {
				puts $xfh "set_clock_uncertainty -setup 0.150 \[get_clocks clk_cpu_mmcm\]"
				puts $xfh "set_clock_uncertainty -setup 0.000 \[get_clocks clk_other\]"
			}
			hold_present {
				puts $xfh "set_clock_uncertainty -setup 0.150 \[get_clocks clk_cpu_mmcm\]"
				puts $xfh "set_clock_uncertainty -setup -hold 0.000 \[get_clocks clk_cpu_mmcm\]"
			}
			of_objects_ok {
				puts $xfh "set_clock_uncertainty -setup 0.150 \[get_clocks -of_objects \[get_pins u_clk/mmcm_soc/CLKOUT1\]\]"
				puts $xfh "set_clock_uncertainty -setup 0.000 \[get_clocks -of_objects \[get_pins u_clk/mmcm_soc/CLKOUT1\]\]"
			}
			zero_margin_1line {
				puts $xfh "set_clock_uncertainty -setup 0.000 \[get_clocks clk_cpu_mmcm\]"
			}
		}
		close $xfh
	}
}
proc mp1_check_sdio_iob {args} { _log_cmd mp1_check_sdio_iob {*}$args }
proc mp1_check_bus_skew_slack {args} { _log_cmd mp1_check_bus_skew_slack {*}$args }

# Override source so verify_constraints.tcl uses stubs above, and
# MOCK_BOARD_TCL_OVERRIDE can inject a temporary mutated board.tcl.
rename source _real_source
proc source {path} {
	if {[file tail $path] eq "verify_constraints.tcl"} {
		return
	}
	if {[file tail $path] eq "board.tcl" && [info exists ::env(MOCK_BOARD_TCL_OVERRIDE)] && $::env(MOCK_BOARD_TCL_OVERRIDE) ne ""} {
		uplevel 1 [list _real_source $::env(MOCK_BOARD_TCL_OVERRIDE)]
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

proc run_mock {board top part env_dict {build_tcl ""} {root_override ""} {out_var ""}} {
	global root scratch_root runner mp1_ipdir
	if {$build_tcl eq ""} {
		set build_tcl [file join $root mk vivado-build.tcl]
	}
	set use_root [expr {$root_override ne "" ? $root_override : $root}]
	set out [file join $scratch_root "out_[incr ::run_seq]"]
	file mkdir $out
	if {$out_var ne ""} {
		upvar 1 $out_var out_dir
		set out_dir $out
	}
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
	foreach k {VIVADO_OPT_DIRECTIVE VIVADO_PLACE_DIRECTIVE VIVADO_PHYS_DIRECTIVE VIVADO_ROUTE_DIRECTIVE VIVADO_STRATEGY VIVADO_FROM_SYNTH VIVADO_SYNTH_ONLY VIVADO_RTL_ONLY VIVADO_NO_BITSTREAM VIVADO_FORCE_BITSTREAM VIVADO_RESET_REPLICATE VIVADO_ROUTE_MARGIN_PS ENABLE_GPU GPU_RTL_DIR MOCK_SCENARIO MOCK_BOARD_TCL_OVERRIDE} {
		lappend env_cmd -u $k
	}
	dict for {k v} $env_dict {
		lappend env_cmd "${k}=${v}"
	}
	set topdir [file join $use_root boards $board]
	set rc [catch {exec {*}$env_cmd [info nameofexecutable] $runner $build_tcl $use_root $topdir $top $out $part $ipdir 2>@1} output]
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

# --- Item 3 tests: place-to-route margin (VIVADO_ROUTE_MARGIN_PS) ---
# Helper to verify ordered regex/substring milestones in output.
proc check_order {text milestones} {
	set pos 0
	foreach m $milestones {
		set idx [string first $m $text $pos]
		if {$idx < 0} {
			return "missing or out-of-order milestone: '$m' (after offset $pos)"
		}
		set pos [expr {$idx + [string length $m]}]
	}
	return ""
}

# 3a. Default 150 ps: exact command order, header, WNS notes, setup-only, 3-point UNCERTAINTY + xdc verified
# Mirrors real Vivado 2026.1 values: S0=0.065/u="", S1=0.215/u=0.150, S2=0.065/u=0.000, hold="" at all 3 points.
lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create]] rc out
set ord_err [check_order $out [list \
	"VIVADO_ROUTE_MARGIN_PS=150" \
	"CMD: opt_design -directive NoBramPowerOpt" \
	"vivado-build: route margin pre_add clock='clk_cpu_mmcm' UNCERTAINTY(setup=0.065,hold=) USER_UNCERTAINTY(setup=,hold=)" \
	"CMD: set_clock_uncertainty -setup 0.150 CLKOBJ:clk_cpu_mmcm" \
	"vivado-build: route margin post_add clock='clk_cpu_mmcm' UNCERTAINTY(setup=0.215,hold=) USER_UNCERTAINTY(setup=0.150,hold=)" \
	"CMD: place_design " \
	"vivado-build: post-place WNS 0.250 ns (includes 150 ps setup margin)" \
	"CMD: phys_opt_design " \
	"vivado-build: post-phys-opt WNS 0.250 ns (includes 150 ps setup margin)" \
	"CMD: route_design " \
	"CMD: set_clock_uncertainty -setup 0 CLKOBJ:clk_cpu_mmcm" \
	"vivado-build: route margin post_remove clock='clk_cpu_mmcm' UNCERTAINTY(setup=0.065,hold=) USER_UNCERTAINTY(setup=0.000,hold=)" \
	"vivado-build: route margin removed and verified PASS (clock='clk_cpu_mmcm' S0=0.065 S2=0.065 H0='' H2='')" \
	"vivado-build: post_route_constraints.xdc set_clock_uncertainty check PASS (lines=2, setup=0.150->0.000, target=\[get_clocks clk_cpu_mmcm\])" \
	"POST_ROUTE_UNC_AT_CMD report_utilization setup=0.000 hold=" \
	"CMD: report_timing_summary " \
	"POST_ROUTE_UNC_AT_CMD write_checkpoint setup=0.000 hold=" \
	"CMD: write_checkpoint " \
	"vivado-build: moonphaser_xcku5p_top on xcku5p-ffvb676-2-i WNS "]]
if {$rc == 0 && $ord_err eq "" && ![string match "*set_clock_uncertainty*-hold*" $out] && ![string match "*reset_timing*" $out]} {
	pass "item3: default 150 ps exact order, setup-only, 3-point UNCERTAINTY (0.065->0.215->0.065), xdc 2-line check, WNS notes"
} else {
	fail "item3: default 150 ps" "rc=$rc ord_err=$ord_err\n$out"
}

# 3a1. Very next Vivado command immediately after route_design MUST be removal set_clock_uncertainty
set cmd_lines [list]
foreach ln [split $out "\n"] {
	if {[string match "CMD: *" $ln]} {
		lappend cmd_lines $ln
	}
}
set ridx [lsearch -glob $cmd_lines "CMD: route_design *"]
set next_cmd [expr {$ridx >= 0 ? [lindex $cmd_lines [expr {$ridx + 1}]] : ""}]
if {$ridx >= 0 && $next_cmd eq "CMD: set_clock_uncertainty -setup 0 CLKOBJ:clk_cpu_mmcm"} {
	pass "item3: very next Vivado command after route_design is removal set_clock_uncertainty"
} else {
	fail "item3: immediate post-route command" "ridx=$ridx next_cmd='$next_cmd'"
}

# 3a2. Positive: USER_UNCERTAINTY empty and hold UNCERTAINTY empty across all 3 points
lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create MOCK_SCENARIO user_unc_empty_ok]] rc out
if {$rc == 0 && [string match "*route margin removed and verified PASS (clock='clk_cpu_mmcm' S0=0.065 S2=0.065 H0='' H2='')*" $out]} {
	pass "item3: USER_UNCERTAINTY empty (and empty hold UNCERTAINTY) passes"
} else {
	fail "item3: USER_UNCERTAINTY empty" "rc=$rc\n$out"
}

# 3b. VIVADO_ROUTE_MARGIN_PS=0 disables add/remove, verifies S0/H0 unchanged, and checks 0 XDC lines
lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create VIVADO_ROUTE_MARGIN_PS 0]] rc out
if {$rc == 0 \
	&& [string match "*VIVADO_ROUTE_MARGIN_PS=0*" $out] \
	&& [string match "*route margin disabled (VIVADO_ROUTE_MARGIN_PS=0)*" $out] \
	&& [string match "*route margin removed and verified PASS (clock='clk_cpu_mmcm' S0=0.065 S2=0.065 H0='' H2='')*" $out] \
	&& [string match "*post_route_constraints.xdc set_clock_uncertainty check PASS (lines=0)*" $out] \
	&& ![string match "*CMD: set_clock_uncertainty*" $out] \
	&& ![string match "*includes * setup margin*" $out]} {
	pass "item3: VIVADO_ROUTE_MARGIN_PS=0 skips add/remove, verifies S0/H0 unchanged, 0 XDC lines, omits WNS note"
} else {
	fail "item3: VIVADO_ROUTE_MARGIN_PS=0" "rc=$rc\n$out"
}

# 3c. Out-of-range, non-integer, and leading-zero values
foreach bad {
	{-1   "item3-neg: VIVADO_ROUTE_MARGIN_PS=-1"   "*VIVADO_ROUTE_MARGIN_PS must be in 0..500, got '-1'*"}
	{501  "item3-neg: VIVADO_ROUTE_MARGIN_PS=501"  "*VIVADO_ROUTE_MARGIN_PS must be in 0..500, got '501'*"}
	{abc  "item3-neg: VIVADO_ROUTE_MARGIN_PS=abc"  "*VIVADO_ROUTE_MARGIN_PS must be a decimal integer without leading zeros, got 'abc'*"}
	{0150 "item3-neg: VIVADO_ROUTE_MARGIN_PS=0150" "*VIVADO_ROUTE_MARGIN_PS must be a decimal integer without leading zeros, got '0150'*"}
	{00   "item3-neg: VIVADO_ROUTE_MARGIN_PS=00"   "*VIVADO_ROUTE_MARGIN_PS must be a decimal integer without leading zeros, got '00'*"}
} {
	lassign $bad val label pat
	lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create VIVADO_ROUTE_MARGIN_PS $val]] rc out
	if {$rc != 0 && [string match $pat $out]} {
		pass $label
	} else {
		fail $label "rc=$rc expected=$pat\n$out"
	}
}

# 3d. 2 clocks found on CPU reset register C pin
lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create MOCK_SCENARIO clk_two_clocks]] rc out
if {$rc != 0 && [string match "*route margin: expected 1 clock on CPU reset register C pin 'u_cpu/u_rst_sync/s2_reg/C', found 2*" $out]} {
	pass "item3-neg: 2 clocks on CPU reset register C pin aborts"
} else {
	fail "item3-neg: 2 clocks" "rc=$rc\n$out"
}

# 3e. Pre-existing user uncertainty on CPU clock aborts without overwriting
lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create MOCK_SCENARIO pre_existing_unc]] rc out
if {$rc != 0 \
	&& [string match "*route margin (pre_add): pre-existing USER_UNCERTAINTY on clock 'clk_cpu_mmcm' (setup='0.075', hold=''); refusing to overwrite*" $out] \
	&& ![string match "*CMD: set_clock_uncertainty*" $out]} {
	pass "item3-neg: pre-existing uncertainty aborts without overwriting"
} else {
	fail "item3-neg: pre-existing uncertainty" "rc=$rc\n$out"
}

# 3e2. UNCERTAINTY does not increase after add -> aborts BEFORE place_design
lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create MOCK_SCENARIO unc_no_increase]] rc out
if {$rc != 0 \
	&& [string match "*route margin (post_add): setup UNCERTAINTY mismatch on clock 'clk_cpu_mmcm' (got 0.065 ns, expected 0.215 ns*" $out] \
	&& ![string match "*CMD: place_design*" $out]} {
	pass "item3-neg: UNCERTAINTY not increasing aborts before place_design"
} else {
	fail "item3-neg: UNCERTAINTY not increasing" "rc=$rc\n$out"
}

# 3f. Negative mutation: missing remove line in board.tcl
set orig_board_fh [open [file join $root boards soc-mp1-xcku5p board.tcl] r]
set orig_board_src [read $orig_board_fh]
close $orig_board_fh

set mut_no_remove [file join $scratch_root board_no_remove.tcl]
set mfh [open $mut_no_remove w]
puts -nonewline $mfh [string map [list "set_clock_uncertainty -setup 0 \$clk_obj" "# mutated: remove omitted"] $orig_board_src]
close $mfh
lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create MOCK_BOARD_TCL_OVERRIDE $mut_no_remove]] rc out
if {$rc != 0 && [string match "*route margin (post_remove): setup UNCERTAINTY mismatch on clock 'clk_cpu_mmcm' (got 0.215 ns, expected S0=0.065 ns*" $out]} {
	pass "item3-mut: missing remove line caught by post-route verify"
} else {
	fail "item3-mut: missing remove line" "rc=$rc\n$out"
}

# 3f2. Negative mutation: wrong-clock removal
set mut_wrong_clk [file join $scratch_root board_wrong_clk.tcl]
set mfh [open $mut_wrong_clk w]
puts -nonewline $mfh [string map [list "_mp1_remove_setup_margin \$clk_name" "_mp1_remove_setup_margin clk_other"] $orig_board_src]
close $mfh
lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create MOCK_BOARD_TCL_OVERRIDE $mut_wrong_clk]] rc out
if {$rc != 0 && [string match "*route margin (post_remove): setup UNCERTAINTY mismatch on clock 'clk_cpu_mmcm' (got 0.215 ns, expected S0=0.065 ns*" $out]} {
	pass "item3-mut: wrong-clock removal caught by post-route verify"
} else {
	fail "item3-mut: wrong-clock removal" "rc=$rc\n$out"
}

# 3g. Negative mutation: hold uncertainty also added in board.tcl
set mut_hold [file join $scratch_root board_hold_added.tcl]
set mfh [open $mut_hold w]
puts -nonewline $mfh [string map [list "set_clock_uncertainty -setup \$margin_ns \$clk_obj" "set_clock_uncertainty -setup \$margin_ns \$clk_obj\n\tset_clock_uncertainty -hold \$margin_ns \$clk_obj"] $orig_board_src]
close $mfh
lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create MOCK_BOARD_TCL_OVERRIDE $mut_hold]] rc out
if {$rc != 0 && [string match "*route margin (post_add): hold UNCERTAINTY changed on clock 'clk_cpu_mmcm' (got '0.150', expected '')*" $out]} {
	pass "item3-mut: hold uncertainty added caught by post-add verify"
} else {
	fail "item3-mut: hold uncertainty added" "rc=$rc\n$out"
}

# 3h. Negative mutation: remove moved after first post-route report in vivado-build.tcl
set orig_vb_fh [open [file join $root mk vivado-build.tcl] r]
set orig_vb_src [read $orig_vb_fh]
close $orig_vb_fh
set hook_blk "if {\[info procs board_post_route_early\] ne \"\"} {\n\tboard_post_route_early \$root \$topdir \$top \$out\n}\n"
set mut_late_rem [file join $scratch_root vb_late_remove.tcl]
set m_src [string map [list $hook_blk ""] $orig_vb_src]
set m_src [string map [list "report_utilization -file \[file join \$out utilization.rpt\]\n" "report_utilization -file \[file join \$out utilization.rpt\]\n$hook_blk"] $m_src]
set mfh [open $mut_late_rem w]
puts -nonewline $mfh $m_src
close $mfh
lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create] $mut_late_rem] rc out
if {$rc != 0 && [string match "*route margin xdc check: expected 2 set_clock_uncertainty lines in post_route_constraints.xdc, found 1*" $out]} {
	pass "item3-mut: moving remove after first report caught by post_route_constraints.xdc check"
} else {
	fail "item3-mut: moving remove after first report" "rc=$rc\n$out"
}

# 3h2. Positive XDC check with [get_clocks -of_objects [get_pins ...]] form
lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create MOCK_SCENARIO xdc_of_objects_ok]] rc out
if {$rc == 0 && [string match "*post_route_constraints.xdc set_clock_uncertainty check PASS (lines=2, setup=0.150->0.000*" $out]} {
	pass "item3: XDC check accepts \[get_clocks -of_objects \[get_pins ...\]\] form"
} else {
	fail "item3: xdc_of_objects_ok" "rc=$rc\n$out"
}

# 3h3. Negative XDC checks: 1 line, 3 lines, line2 non-zero, line2 diff clock, -hold present, margin=0 with 1 line
foreach xneg {
	{xdc_1line_only     150 "item3-neg: XDC 1 line only (forgot removal)"     "*route margin xdc check: expected 2 set_clock_uncertainty lines in post_route_constraints.xdc, found 1*"}
	{xdc_3lines         150 "item3-neg: XDC 3 lines (extra line)"             "*route margin xdc check: expected 2 set_clock_uncertainty lines in post_route_constraints.xdc, found 3*"}
	{xdc_line2_nonzero  150 "item3-neg: XDC 2nd line non-zero"                "*route margin xdc check: line 2 value (0.050 ns) is non-zero (expected 0)*"}
	{xdc_line2_diff_clk 150 "item3-neg: XDC 2nd line different clock"         "*route margin xdc check: mismatched clock targets*"}
	{xdc_hold_present   150 "item3-neg: XDC -hold present"                    "*route margin xdc check: set_clock_uncertainty lines must have -setup and no -hold*"}
	{xdc_zero_margin_1line 0 "item3-neg: XDC margin=0 with 1 line remaining"  "*route margin xdc check: expected 0 set_clock_uncertainty lines when VIVADO_ROUTE_MARGIN_PS=0, found 1*"}
} {
	lassign $xneg scen mps label pat
	lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create MOCK_SCENARIO $scen VIVADO_ROUTE_MARGIN_PS $mps]] rc out
	if {$rc != 0 && [string match $pat $out]} {
		pass $label
	} else {
		fail $label "rc=$rc expected=$pat\n$out"
	}
}

# 3i. Empty/unreadable setup UNCERTAINTY post-remove aborts (not treated as 0)
lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create MOCK_SCENARIO unc_unreadable_post_route]] rc out
if {$rc != 0 && [string match "*route margin (post_remove): empty or non-numeric setup UNCERTAINTY on clock 'clk_cpu_mmcm' (got '')*" $out]} {
	pass "item3-neg: empty setup UNCERTAINTY aborts (not treated as 0)"
} else {
	fail "item3-neg: empty setup UNCERTAINTY" "rc=$rc\n$out"
}

# 3i2. Hold UNCERTAINTY changes ONLY after removal -> aborts with hold mismatch reason
lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create MOCK_SCENARIO hold_changes_post_remove]] rc out
if {$rc != 0 && [string match "*route margin (post_remove): hold UNCERTAINTY mismatch on clock 'clk_cpu_mmcm' (got '0.050', expected H0='')*" $out]} {
	pass "item3-neg: hold UNCERTAINTY changing only post-remove aborts with hold mismatch reason"
} else {
	fail "item3-neg: hold_changes_post_remove" "rc=$rc\n$out"
}

# 3i3. Post-removal UNCERTAINTY returns to S0 while ONLY USER_UNCERTAINTY is non-zero -> aborts with USER_UNCERTAINTY reason
lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create MOCK_SCENARIO uunc_nonzero_only_post_remove]] rc out
if {$rc != 0 && [string match "*route margin (post_remove): non-zero setup USER_UNCERTAINTY ('0.025') remains on clock 'clk_cpu_mmcm'*" $out]} {
	pass "item3-neg: non-zero USER_UNCERTAINTY with restored S0 aborts with USER_UNCERTAINTY reason"
} else {
	fail "item3-neg: uunc_nonzero_only_post_remove" "rc=$rc\n$out"
}

# 3j. Aborts even under VIVADO_FORCE_BITSTREAM=1 and VIVADO_NO_BITSTREAM=1
foreach flag {VIVADO_FORCE_BITSTREAM VIVADO_NO_BITSTREAM} {
	lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create MOCK_SCENARIO unc_unreadable_post_route $flag 1]] rc out
	if {$rc != 0 \
		&& [string match "*route margin (post_remove): empty or non-numeric setup UNCERTAINTY on clock 'clk_cpu_mmcm' (got '')*" $out] \
		&& ![string match "*CMD: write_bitstream*" $out] \
		&& ![string match "*P&R completed*" $out]} {
		pass "item3-neg: empty setup UNCERTAINTY still aborts under ${flag}=1"
	} else {
		fail "item3-neg: ${flag}=1 (empty setup)" "rc=$rc\n$out"
	}

	lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create MOCK_BOARD_TCL_OVERRIDE $mut_no_remove $flag 1]] rc out
	if {$rc != 0 \
		&& [string match "*route margin (post_remove): setup UNCERTAINTY mismatch on clock 'clk_cpu_mmcm' (got 0.215 ns, expected S0=0.065 ns*" $out] \
		&& ![string match "*CMD: write_bitstream*" $out] \
		&& ![string match "*P&R completed*" $out]} {
		pass "item3-neg: missing remove still aborts under ${flag}=1"
	} else {
		fail "item3-neg: ${flag}=1 (missing remove)" "rc=$rc\n$out"
	}
}

# 3k. [Route 35-39] with WNS >= 0: reports insufficient route margin + actual WNS, keeps DCP/reports, aborts
lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create MOCK_SCENARIO route_35_39]] rc out
if {$rc != 0 \
	&& [string match "*CMD: write_checkpoint*" $out] \
	&& [string first "stopped due to insufficient route margin (\[Route 35-39\] CRITICAL WARNING); actual post-removal WNS=0.250 ns. DCP and reports kept." $out] >= 0 \
	&& ![string match "*CMD: write_bitstream*" $out]} {
	pass "item3-neg: Route 35-39 with WNS>=0 reports insufficient margin + actual WNS, keeps DCP/reports, aborts"
} else {
	fail "item3-neg: Route 35-39" "rc=$rc\n$out"
}

# 3k2. [Route 35-39] detected via get_msg_config even when vivado.log has no [Route 35-39] line yet
lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create MOCK_SCENARIO route_35_39_msg_count_only]] rc out
if {$rc != 0 \
	&& [string match "*CMD: write_checkpoint*" $out] \
	&& [string first "stopped due to insufficient route margin (\[Route 35-39\] CRITICAL WARNING); actual post-removal WNS=0.250 ns. DCP and reports kept." $out] >= 0 \
	&& ![string match "*CMD: write_bitstream*" $out]} {
	pass "item3-neg: Route 35-39 caught via get_msg_config when vivado.log is unflushed"
} else {
	fail "item3-neg: Route 35-39 msg_count_only" "rc=$rc\n$out"
}

# 3k3. WNS >= 0, WHS < 0, and [Route 35-39]: does NOT print insufficient-margin msg, stops via negative-slack path
lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create MOCK_SCENARIO route_35_39_neg_whs]] rc out
if {$rc != 0 \
	&& [string first "stopped due to insufficient route margin" $out] < 0 \
	&& [string match "*ERROR: Timing constraints not met! WNS 0.250 ns, WHS -0.020 ns*Aborting bitstream generation.*" $out] \
	&& ![string match "*CMD: write_bitstream*" $out]} {
	pass "item3-neg: WNS>=0 + WHS<0 + Route 35-39 omits insufficient-margin msg and stops via negative-slack path"
} else {
	fail "item3-neg: route_35_39_neg_whs" "rc=$rc\n$out"
}

# 3l. 0 <= WNS < 0.150 ns: stops without bitstream (keeps DCP/reports); VIVADO_FORCE_BITSTREAM=1 warns and proceeds
lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create MOCK_SCENARIO wns_below_margin]] rc out
if {$rc != 0 \
	&& [string match "*CMD: write_checkpoint*" $out] \
	&& [string match "*Post-removal WNS (0.100 ns) is below margin threshold (0.150 ns). Keeping DCP and reports; aborting bitstream generation.*" $out] \
	&& ![string match "*CMD: write_bitstream*" $out]} {
	pass "item3-neg: 0 <= WNS < 0.150 keeps DCP/reports and aborts bitstream"
} else {
	fail "item3-neg: 0 <= WNS < 0.150 stop" "rc=$rc\n$out"
}

lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create MOCK_SCENARIO wns_below_margin VIVADO_FORCE_BITSTREAM 1]] rc out
if {$rc == 0 \
	&& [string match "*WARNING: Post-removal WNS (0.100 ns) is below margin threshold (0.150 ns). Proceeding with bitstream generation (VIVADO_FORCE_BITSTREAM=1).*" $out] \
	&& [string match "*CMD: write_bitstream*" $out]} {
	pass "item3: 0 <= WNS < 0.150 with VIVADO_FORCE_BITSTREAM=1 warns and writes bitstream"
} else {
	fail "item3: 0 <= WNS < 0.150 FORCE" "rc=$rc\n$out"
}

# 3l2. 0 <= WNS < 0.150 ns with VIVADO_NO_BITSTREAM=1 emits WARNING with actual WNS before returning
lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create MOCK_SCENARIO wns_below_margin VIVADO_NO_BITSTREAM 1]] rc out
if {$rc == 0 \
	&& [string match "*WARNING: Post-removal WNS (0.100 ns) is below margin threshold (0.150 ns) (VIVADO_NO_BITSTREAM=1).*" $out] \
	&& [string match "*P&R completed (VIVADO_NO_BITSTREAM=1)*" $out] \
	&& ![string match "*CMD: write_bitstream*" $out]} {
	pass "item3: 0 <= WNS < 0.150 with VIVADO_NO_BITSTREAM=1 emits WARNING and returns"
} else {
	fail "item3: 0 <= WNS < 0.150 NO_BITSTREAM" "rc=$rc\n$out"
}

# --- CP firmware image staging tests ---
set expected_cp_hex {
	atg1-cp-kc705.imem.hex
	atg1-cp-kc705.dmem.hex
	atg1-cp-kc705.dmem.b0.hex
	atg1-cp-kc705.dmem.b1.hex
	atg1-cp-kc705.dmem.b2.hex
	atg1-cp-kc705.dmem.b3.hex
}

proc read_file_bytes {path} {
	set fh [open $path rb]
	set data [read $fh]
	close $fh
	return $data
}

proc make_fake_root {dst} {
	global root
	file mkdir $dst
	foreach sub {boards rtl include mk} {
		file link -symbolic [file join $dst $sub] [file join $root $sub]
	}
	file mkdir [file join $dst fw]
}

# 4a. soc-mp1-xcku5p with ENABLE_GPU=0: does not copy CP firmware images
lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create ENABLE_GPU 0] "" "" out_gpu0] rc out
set copied_gpu0 [lsort [glob -nocomplain -tails -directory $out_gpu0 *.hex]]
if {$rc == 0 && $copied_gpu0 eq {bootrom.hex} && ![string match "*CP firmware image*" $out]} {
	pass "cp-images: soc-mp1-xcku5p ENABLE_GPU=0 copies only bootrom.hex"
} else {
	fail "cp-images: soc-mp1-xcku5p ENABLE_GPU=0" "rc=$rc copied=$copied_gpu0\n$out"
}

# 4b. soc-mp1-xcku5p with ENABLE_GPU=1 and images present: copies all 6 gpu-v002 images
lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create ENABLE_GPU 1] "" "" out_gpu1] rc out
set cp_ok 1
set cp_err ""
if {$rc != 0} {
	set cp_ok 0
	set cp_err "rc=$rc"
} else {
	foreach fname $expected_cp_hex {
		set dst_f [file join $out_gpu1 $fname]
		set src_f [file join $root fw gpu-v002 images $fname]
		if {![file exists $dst_f]} {
			set cp_ok 0
			append cp_err "missing $fname; "
		} elseif {[read_file_bytes $dst_f] ne [read_file_bytes $src_f]} {
			set cp_ok 0
			append cp_err "content mismatch for $fname; "
		}
	}
}
if {$cp_ok} {
	pass "cp-images: soc-mp1-xcku5p ENABLE_GPU=1 copies all 6 gpu-v002 CP images"
} else {
	fail "cp-images: soc-mp1-xcku5p ENABLE_GPU=1 present" "$cp_err\n$out"
}

# 4c. soc-mp1-xcku5p with ENABLE_GPU=1 and images directory missing: aborts with expected names and path
set fake_missing_dir [file join $scratch_root fake_root_missing_dir]
make_fake_root $fake_missing_dir
set missing_path [file join $fake_missing_dir fw gpu-v002 images]
lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create ENABLE_GPU 1] "" $fake_missing_dir out_miss_dir] rc out
if {$rc != 0 \
	&& [string first $missing_path $out] >= 0 \
	&& [string first "atg1-cp-kc705.imem.hex" $out] >= 0 \
	&& ![string match "*CMD: synth_design*" $out] \
	&& ![string match "*CMD: write_bitstream*" $out]} {
	pass "cp-images: soc-mp1-xcku5p ENABLE_GPU=1 missing image dir aborts with name and path"
} else {
	fail "cp-images: soc-mp1-xcku5p ENABLE_GPU=1 missing dir" "rc=$rc\n$out"
}

# 4d. soc-mp1-xcku5p with ENABLE_GPU=1 and one expected .hex file missing: aborts naming missing file and path
set fake_partial [file join $scratch_root fake_root_partial]
make_fake_root $fake_partial
set partial_dir [file join $fake_partial fw gpu-v002 images]
file mkdir $partial_dir
foreach fname $expected_cp_hex {
	if {$fname eq "atg1-cp-kc705.dmem.b3.hex"} continue
	file copy [file join $root fw gpu-v002 images $fname] [file join $partial_dir $fname]
}
lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create ENABLE_GPU 1] "" $fake_partial out_partial] rc out
if {$rc != 0 \
	&& [string first $partial_dir $out] >= 0 \
	&& [string first "atg1-cp-kc705.dmem.b3.hex" $out] >= 0 \
	&& ![string match "*CMD: synth_design*" $out] \
	&& ![string match "*CMD: write_bitstream*" $out]} {
	pass "cp-images: soc-mp1-xcku5p ENABLE_GPU=1 partial images aborts naming missing file and path"
} else {
	fail "cp-images: soc-mp1-xcku5p ENABLE_GPU=1 partial images" "rc=$rc\n$out"
}

# 4e. Non-board.tcl board with GPU_RTL_DIR=rtl/gpu/gpu-v003-ultrascale+: copies gpu-v003 images (distinct from gpu-v002)
lassign [run_mock atg1-pcie-dgpu-kc705 atg_kc705_top xc7k325tffg900-2 [dict create GPU_RTL_DIR rtl/gpu/gpu-v003-ultrascale+] "" "" out_v3] rc out
set v3_ok 1
set v3_err ""
if {$rc != 0} {
	set v3_ok 0
	set v3_err "rc=$rc"
} else {
	foreach fname $expected_cp_hex {
		set dst_f [file join $out_v3 $fname]
		set src_f [file join $root fw gpu-v003 images $fname]
		if {![file exists $dst_f]} {
			set v3_ok 0
			append v3_err "missing $fname; "
		} elseif {[read_file_bytes $dst_f] ne [read_file_bytes $src_f]} {
			set v3_ok 0
			append v3_err "content mismatch for $fname; "
		}
	}
}
if {$v3_ok} {
	pass "cp-images: non-board.tcl board selects fw/gpu-v003/images for gpu-v003-ultrascale+"
} else {
	fail "cp-images: non-board.tcl gpu-v003" "$v3_err\n$out"
}

# 4f. Non-board.tcl board with missing images: aborts with expected names and path
set fake_kc705_miss [file join $scratch_root fake_root_kc705_miss]
make_fake_root $fake_kc705_miss
set kc705_miss_path [file join $fake_kc705_miss fw gpu-v002 images]
lassign [run_mock atg1-pcie-dgpu-kc705 atg_kc705_top xc7k325tffg900-2 [dict create GPU_RTL_DIR rtl/gpu/gpu-v002-xilinx7] "" $fake_kc705_miss out_kc_miss] rc out
if {$rc != 0 \
	&& [string first $kc705_miss_path $out] >= 0 \
	&& [string first "atg1-cp-kc705.imem.hex" $out] >= 0 \
	&& ![string match "*CMD: synth_design*" $out]} {
	pass "cp-images: non-board.tcl board missing images aborts with name and path"
} else {
	fail "cp-images: non-board.tcl missing images" "rc=$rc\n$out"
}

# 4g. Non-board.tcl board with unrecognizable GPU_RTL_DIR version (even from a gpu-v002-* cwd): aborts cleanly
set trap_cwd [file join $scratch_root gpu-v002-cwd-trap]
file mkdir $trap_cwd
set saved_cwd [pwd]
cd $trap_cwd
lassign [run_mock atg1-pcie-dgpu-xcku5p atg_xcku5p_top xcku5p-ffvb676-2-i [dict create GPU_RTL_DIR rtl/gpu-us+-1.0]] rc out
cd $saved_cwd
if {$rc != 0 \
	&& [string first "rtl/gpu-us+-1.0" $out] >= 0 \
	&& [string first "cannot determine GPU firmware version" $out] >= 0 \
	&& ![string match "*CMD: synth_design*" $out]} {
	pass "cp-images: unrecognized GPU_RTL_DIR aborts cleanly even from gpu-v002-* cwd"
} else {
	fail "cp-images: unrecognized GPU_RTL_DIR (cwd trap)" "rc=$rc\n$out"
}

# 4h. All boards invariance vs 31954779
set base_mp1_vb [file join $scratch_root base_31954779_vivado_build.tcl]
set base_mp1_bt [file join $scratch_root base_31954779_board.tcl]
if {[catch {
	exec git -C $root show 31954779:mk/vivado-build.tcl > $base_mp1_vb
	exec git -C $root show 31954779:boards/soc-mp1-xcku5p/board.tcl > $base_mp1_bt
} err]} {
	fail "cp-images: extract 31954779 scripts" $err
} else {
	lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create ENABLE_GPU 0 MOCK_BOARD_TCL_OVERRIDE $base_mp1_bt] $base_mp1_vb] rc0 out0
	lassign [run_mock soc-mp1-xcku5p moonphaser_xcku5p_top xcku5p-ffvb676-2-i [dict create ENABLE_GPU 0]] rc1 out1
	regsub -all {out_[0-9]+} $out0 {out_N} n0
	regsub -all {out_[0-9]+} $out1 {out_N} n1
	if {$rc0 == 0 && $rc1 == 0 && $n0 eq $n1} {
		pass "cp-images: soc-mp1-xcku5p ENABLE_GPU=0 identical to 31954779 (0 diff)"
	} else {
		fail "cp-images: soc-mp1-xcku5p ENABLE_GPU=0 invariance" "rc0=$rc0 rc1=$rc1 diff detected"
	}

	foreach bspec {
		{atg1-pcie-dgpu-kc705  atg_kc705_top  xc7k325tffg900-2}
		{atg1-pcie-dgpu-zcu106 atg_zcu106_top xczu7ev-ffvc1156-2-e}
		{atg1-pcie-dgpu-xcku5p atg_xcku5p_top xcku5p-ffvb676-2-i}
	} {
		lassign $bspec bname btop bpart
		lassign [run_mock $bname $btop $bpart [dict create] $base_mp1_vb] rc0 out0
		lassign [run_mock $bname $btop $bpart [dict create]] rc1 out1
		regsub -all {out_[0-9]+} $out0 {out_N} n0
		regsub -all {out_[0-9]+} $out1 {out_N} n1
		set cp_line_pat "vivado-build: copied 6 CP firmware image(s) from [file join $root fw gpu-v001 images] to "
		set has_cp_line [expr {[string first $cp_line_pat $n1] >= 0}]
		set n1_filtered [list]
		foreach line [split $n1 "\n"] {
			if {[string first $cp_line_pat $line] == 0} continue
			lappend n1_filtered $line
		}
		if {$rc0 == 0 && $rc1 == 0 && $has_cp_line && $n0 eq [join $n1_filtered "\n"]} {
			pass "cp-images: $bname identical to 31954779 except CP image copy line"
		} else {
			fail "cp-images: $bname vs 31954779" "rc0=$rc0 rc1=$rc1 has_cp_line=$has_cp_line diff detected"
		}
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
		set cp_line_pat "vivado-build: copied 6 CP firmware image(s) from [file join $root fw gpu-v001 images] to "
		set has_cp_line [expr {[string first $cp_line_pat $n1] >= 0}]
		set n1_filtered [list]
		foreach line [split $n1 "\n"] {
			if {[string first $cp_line_pat $line] == 0} continue
			lappend n1_filtered $line
		}
		set n1_stripped [join $n1_filtered "\n"]
		if {$rc0 == 0 && $rc1 == 0 && $has_cp_line && $n0 eq $n1_stripped} {
			pass "other-boards: $bname identical to 7d4ec0ba except CP image copy line"
		} else {
			fail "other-boards: $bname" "rc0=$rc0 rc1=$rc1 has_cp_line=$has_cp_line diff detected"
		}
	}
}

cleanup
puts "SUMMARY: $::test_pass passed, $::test_fail failed"
if {$::test_fail > 0} {
	exit 1
}
exit 0
