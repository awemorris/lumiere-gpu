# Mock Vivado test suite for mk/vivado-build.tcl.
# The runs on this tree read include/atg_config.vh, which must exist.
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
# sources mk/vivado-build.tcl.
proc write_mock_runner {path} {
	set fh [open $path w]
	puts $fh {
set mock_build_tcl [lindex $argv 0]
set argv [lrange $argv 1 end]

proc _log_cmd {args} {
	puts "CMD: [join $args { }]"
}

proc version {args} { return "2026.1" }
foreach cmd {
	set_param set_part set_msg_config close_project open_checkpoint read_xdc
	read_ip synth_design opt_design place_design phys_opt_design route_design
	write_checkpoint write_bitstream set_property report_utilization
	report_design_analysis report_control_sets report_high_fanout_nets
	report_clock_interaction report_drc report_methodology report_timing
	report_clocks
} {
	proc $cmd {args} [format {_log_cmd %s {*}$args} $cmd]
}
proc read_verilog {args} { _log_cmd read_verilog [llength [lindex $args 0]] }
proc get_cells {args} { return [list] }
proc get_nets {args} { return [list] }
proc get_timing_paths {args} {
	return [expr {[lsearch -exact $args -hold] >= 0 ? "path_hold" : "path_setup"}]
}
proc get_property {args} {
	return [expr {[lindex $args end] eq "path_hold" ? "0.050" : "0.250"}]
}
proc report_timing_summary {args} {
	_log_cmd report_timing_summary {*}$args
	if {[lsearch -exact $args -return_string] >= 0} {
		return "Design Timing Summary\nWNS(ns) TNS(ns) TNS Failing Endpoints TNS Total Endpoints WHS(ns) THS(ns) THS Failing Endpoints THS Total Endpoints WPWS(ns) TPWS(ns) TPWS Failing Endpoints TPWS Total Endpoints\n------- ------- --------------------- ------------------- ------- ------- --------------------- ------------------- -------- -------- ---------------------- --------------------\n  0.250   0.000                     0                1000   0.050   0.000                     0                1000    1.500    0.000                      0                  500\n"
	}
	return ""
}

source $mock_build_tcl
}
	close $fh
}

set runner [file join $scratch_root mock_runner.tcl]
write_mock_runner $runner

proc run_mock {board top part env_dict {root_override ""} {out_var ""}} {
	global root scratch_root runner
	set use_root [expr {$root_override ne "" ? $root_override : $root}]
	set out [file join $scratch_root "out_[incr ::run_seq]"]
	file mkdir $out
	if {$out_var ne ""} {
		upvar 1 $out_var out_dir
		set out_dir $out
	}
	set env_cmd [list env]
	foreach k {VIVADO_OPT_DIRECTIVE VIVADO_PLACE_DIRECTIVE VIVADO_PHYS_DIRECTIVE VIVADO_ROUTE_DIRECTIVE VIVADO_STRATEGY VIVADO_FROM_SYNTH VIVADO_SYNTH_ONLY VIVADO_RTL_ONLY VIVADO_NO_BITSTREAM VIVADO_FORCE_BITSTREAM GPU_RTL_DIR LIB_RTL_DIR} {
		lappend env_cmd -u $k
	}
	dict for {k v} $env_dict {
		lappend env_cmd "${k}=${v}"
	}
	set topdir [file join $use_root boards $board]
	set build_tcl [file join $root mk vivado-build.tcl]
	set rc [catch {exec {*}$env_cmd [info nameofexecutable] $runner $build_tcl $use_root $topdir $top $out $part "" 2>@1} output]
	return [list $rc $output]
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

proc make_fake_root {dst {cfg_vh_override ""}} {
	global root
	file mkdir $dst
	foreach sub {boards rtl mk} {
		file link -symbolic [file join $dst $sub] [file join $root $sub]
	}
	if {$cfg_vh_override eq "none"} {
		file mkdir [file join $dst include]
	} elseif {$cfg_vh_override ne ""} {
		file mkdir [file join $dst include]
		set cfh [open [file join $dst include atg_config.vh] w]
		puts $cfh $cfg_vh_override
		close $cfh
	} else {
		file link -symbolic [file join $dst include] [file join $root include]
	}
	file mkdir [file join $dst fw]
}

# 1. A board with GPU_RTL_DIR=rtl/gpu/atg4-ultrascale+: copies atg3 images
lassign [run_mock atg1-pcie-dgpu-kc705 atg_kc705_top xc7k325tffg900-2 [dict create GPU_RTL_DIR rtl/gpu/atg4-ultrascale+] "" out_v3] rc out
set v3_ok 1
set v3_err ""
if {$rc != 0} {
	set v3_ok 0
	set v3_err "rc=$rc"
} else {
	foreach fname $expected_cp_hex {
		set dst_f [file join $out_v3 $fname]
		set src_f [file join $root fw atg3 images $fname]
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
	pass "cp-images: a board selects fw/atg3/images for atg4-ultrascale+"
} else {
	fail "cp-images: atg3" "$v3_err\n$out"
}

# 2. A board with missing images: aborts with expected names and path
set fake_kc705_miss [file join $scratch_root fake_root_kc705_miss]
make_fake_root $fake_kc705_miss
set kc705_miss_path [file join $fake_kc705_miss fw atg3 images]
lassign [run_mock atg1-pcie-dgpu-kc705 atg_kc705_top xc7k325tffg900-2 [dict create GPU_RTL_DIR rtl/gpu/atg3-xilinx7] $fake_kc705_miss out_kc_miss] rc out
if {$rc != 0 \
	&& [string first $kc705_miss_path $out] >= 0 \
	&& [string first "atg1-cp-kc705.imem.hex" $out] >= 0 \
	&& ![string match "*CMD: synth_design*" $out]} {
	pass "cp-images: a board missing images aborts with name and path"
} else {
	fail "cp-images: missing images" "rc=$rc\n$out"
}

# 3. A board with unrecognizable GPU_RTL_DIR version (even from an atg3-* cwd): aborts cleanly
set trap_cwd [file join $scratch_root atg3-cwd-trap]
file mkdir $trap_cwd
set saved_cwd [pwd]
cd $trap_cwd
lassign [run_mock atg1-pcie-dgpu-xcku5p atg_xcku5p_top xcku5p-ffvb676-2-i [dict create GPU_RTL_DIR rtl/gpu-us+-1.0]] rc out
cd $saved_cwd
if {$rc != 0 \
	&& [string first "rtl/gpu-us+-1.0" $out] >= 0 \
	&& [string first "cannot determine GPU firmware version" $out] >= 0 \
	&& ![string match "*CMD: synth_design*" $out]} {
	pass "cp-images: unrecognized GPU_RTL_DIR aborts cleanly even from atg3-* cwd"
} else {
	fail "cp-images: unrecognized GPU_RTL_DIR (cwd trap)" "rc=$rc\n$out"
}

# 4. KU board (atg1-pcie-dgpu-xcku5p) defaults to rtl/gpu/atg4-ultrascale+ and fw/atg3/images
lassign [run_mock atg1-pcie-dgpu-xcku5p atg_xcku5p_top xcku5p-ffvb676-2-i [dict create] "" out_ku_def] rc out
set ku_def_ok 1
set ku_def_err ""
if {$rc != 0} {
	set ku_def_ok 0
	set ku_def_err "rc=$rc"
} else {
	if {[string first "rtl/gpu/atg4-ultrascale+" $out] < 0} {
		set ku_def_ok 0
		append ku_def_err "missing atg4-ultrascale+ in output; "
	}
	if {[string first "vivado-build: copied 6 CP firmware image(s) from [file join $root fw atg3 images] to " $out] < 0} {
		set ku_def_ok 0
		append ku_def_err "missing fw/atg3/images copy line; "
	}
	foreach fname $expected_cp_hex {
		set dst_f [file join $out_ku_def $fname]
		set src_f [file join $root fw atg3 images $fname]
		if {![file exists $dst_f] || [read_file_bytes $dst_f] ne [read_file_bytes $src_f]} {
			set ku_def_ok 0
			append ku_def_err "bad/missing $fname; "
		}
	}
}
if {$ku_def_ok} {
	pass "ku-default: atg1-pcie-dgpu-xcku5p defaults to atg4-ultrascale+ and fw/atg3/images"
} else {
	fail "ku-default: atg1-pcie-dgpu-xcku5p" "$ku_def_err\n$out"
}

# The files of boards/bsp (without xilinx7) that a board reads.
set n_bsp 0
foreach sub {pcie generic} {
	incr n_bsp [llength [glob -nocomplain -directory [file join $root boards bsp $sub] *.v]]
}

# 5. A non-KU board with no directory named takes the atg3 Xilinx 7 ones.
proc count_v {dir} {
	set n [llength [glob -nocomplain -directory $dir *.v]]
	foreach sub [glob -nocomplain -type d -directory $dir *] {
		incr n [count_v $sub]
	}
	return $n
}
# The directory holds the library under lib/: each file is read once.
set x7_gpu [file join rtl gpu atg3-xilinx7]
set x7_count [expr {$n_bsp + [count_v [file join $root $x7_gpu]] + 1 \
	+ [llength [glob -nocomplain -directory [file join $root boards atg1-pcie-dgpu-kc705 lib] *.v]]}]
lassign [run_mock atg1-pcie-dgpu-kc705 atg_kc705_top xc7k325tffg900-2 [dict create]] rc out
if {$rc == 0 \
	&& [string first "CMD: read_verilog $x7_count\n" $out] >= 0 \
	&& [string first [file join $root $x7_gpu rop] $out] >= 0 \
	&& [string first "copied 6 CP firmware image(s) from [file join $root fw atg3 images] to " $out] >= 0} {
	pass "defaults: non-KU board takes atg3-xilinx7 and its lib"
} else {
	fail "defaults: non-KU board" "rc=$rc expected read_verilog $x7_count\n$out"
}

# 6. The configuration header is required.
set nohdr_msg {include/atg_config.vh is missing: run "make include/atg_config.vh CFG=<name>" at the top of the repository, <name> being a configuration of config/}
set fake_nohdr [file join $scratch_root fake_root_nohdr]
make_fake_root $fake_nohdr none
lassign [run_mock atg1-pcie-dgpu-xcku5p atg_xcku5p_top xcku5p-ffvb676-2-i [dict create] $fake_nohdr] rc out
if {$rc != 0 && [string first $nohdr_msg $out] >= 0 && ![string match "*CMD: synth_design*" $out]} {
	pass "header: a build stops without include/atg_config.vh"
} else {
	fail "header: a build without include/atg_config.vh" "rc=$rc\n$out"
}

cleanup
puts "SUMMARY: $::test_pass passed, $::test_fail failed"
if {$::test_fail > 0} {
	exit 1
}
exit 0
