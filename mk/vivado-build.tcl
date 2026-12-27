# Vivado non-project batch build of one board top with all of rtl/:
#   vivado -mode batch -source mk/vivado-build.tcl -tclargs ROOT TOP_DIR TOP OUT PART [IPDIR]
# Reads TOP_DIR/TOP.v, TOP_DIR/lib/*.v (board helpers shared by the tops)
# and TOP_DIR/TOP.xdc, every rtl/**/*.v, include/ for `include, and with
# IPDIR the board's IP cores (TOP_DIR/ip.list + ip.NAME.list when
# include/atg_config.vh defines CFG_NAME, or all IPDIR/*/*.xci).  TOP_DIR/waive.tcl
# holds per-message waivers.  Writes OUT/TOP.bit, TOP.dcp, utilization*.rpt,
# timing_summary.rpt, timing_worst20.rpt, design_analysis.rpt, control_sets.rpt,
# high_fanout.rpt, clock_interaction.rpt, drc.rpt, methodology.rpt.  No project.
# Environment variables:
#   VIVADO_THREADS                   general.maxThreads (default 4).
#   VIVADO_SYNTH_THREADS             synth.maxThreads (default 1; do not spawn parallel synth helpers).
#   VIVADO_MSG_LIMIT                 messaging.defaultLimit per ID (unset = Vivado 100).
#   VIVADO_RTL_ONLY                  1 = run synth_design -rtl only; no checkpoint written.
#   VIVADO_SYNTH_ONLY                1 = stop after synth_design (+ reports), before P&R.
#   VIVADO_REPORT_OPT                with VIVADO_SYNTH_ONLY=1, 1 = also run opt_design (default 0).
#   VIVADO_SYNTH_DIRECTIVE           synth_design -directive (unset = Default).
#   VIVADO_CONTROL_SET_OPT_THRESHOLD synth_design -control_set_opt_threshold (unset = Default).
#   VIVADO_FROM_SYNTH                path to _synth.dcp to skip synthesis and run P&R only.
#   VIVADO_EXTRA_XDC                 extra XDC read when resuming from VIVADO_FROM_SYNTH.
#   VIVADO_STRATEGY                  named P&R strategy (Default, Performance_Explore, Performance_ExtraTimingOpt, Performance_NetDelay_high, Congestion_SpreadLogic_high).
#   VIVADO_OPT_DIRECTIVE             override opt_design -directive.
#   VIVADO_PLACE_DIRECTIVE           override place_design -directive.
#   VIVADO_PHYS_DIRECTIVE            override phys_opt_design -directive.
#   VIVADO_ROUTE_DIRECTIVE           override route_design -directive.
#   VIVADO_STRIP_DONT_TOUCH          1 = clear DONT_TOUCH on gpu/* cells/nets before opt_design (default 0).
#   VIVADO_NO_BITSTREAM              1 = stop after P&R and reports without write_bitstream (default 0).
#   VIVADO_FORCE_BITSTREAM           1 = write bitstream even if WNS < 0 or WHS < 0 (default 0).
# Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib

set_param general.maxThreads [expr {[info exists ::env(VIVADO_THREADS)] && $::env(VIVADO_THREADS) ne "" ? $::env(VIVADO_THREADS) : 4}]
catch {set_param synth.maxThreads [expr {[info exists ::env(VIVADO_SYNTH_THREADS)] && $::env(VIVADO_SYNTH_THREADS) ne "" ? $::env(VIVADO_SYNTH_THREADS) : 1}]}

if {[llength $argv] < 5} {
	puts "usage: vivado-build.tcl ROOT TOP_DIR TOP OUT PART"
	exit 2
}
lassign $argv root topdir top out part ipdir
file mkdir $out
set_part $part

proc env_or {name default} {
	if {[info exists ::env($name)] && $::env($name) ne ""} {
		return $::env($name)
	}
	return $default
}

# Apply VIVADO_MSG_LIMIT and TOP_DIR/waive.tcl; re-called after open_checkpoint
# because open_checkpoint resets the active project context.
proc apply_msg_settings {topdir} {
	# VIVADO_MSG_LIMIT (unset = Vivado's 100 per message ID) raises the number
	# of times each message ID is printed, so the log holds every warning and
	# can be counted whole (the default limit hides the rest of an ID).
	if {[info exists ::env(VIVADO_MSG_LIMIT)] && $::env(VIVADO_MSG_LIMIT) ne ""} {
		set_param messaging.defaultLimit $::env(VIVADO_MSG_LIMIT)
		puts "vivado-build: message limit $::env(VIVADO_MSG_LIMIT) per ID"
	}
	# TOP_DIR/waive.tcl, when it exists, holds the board's message waivers: one
	# set_msg_config per message, each with the reason it is safe, and none
	# for a whole message ID.
	if {[file exists [file join $topdir waive.tcl]]} {
		puts "vivado-build: sourcing [file join $topdir waive.tcl]"
		source [file join $topdir waive.tcl]
	}
}
apply_msg_settings $topdir

set ::VIVADO_CP_IMAGE_NAMES {
	atg1-cp-kc705.imem.hex
	atg1-cp-kc705.dmem.hex
	atg1-cp-kc705.dmem.b0.hex
	atg1-cp-kc705.dmem.b1.hex
	atg1-cp-kc705.dmem.b2.hex
	atg1-cp-kc705.dmem.b3.hex
}

proc vivado_cp_image_dir {root gpu_rtl_dir} {
	set norm [file normalize [file join $root $gpu_rtl_dir]]
	set base [file tail $norm]
	if {![regexp {^(gpu-v[0-9]+)(?:$|[-_])} $base -> ver]} {
		error "vivado-build: ERROR: cannot determine GPU firmware version from GPU RTL directory '$gpu_rtl_dir'"
	}
	return [file join $root fw $ver images]
}

proc vivado_copy_cp_images {root gpu_rtl_dir out {expected_names ""}} {
	if {$expected_names eq ""} {
		set expected_names $::VIVADO_CP_IMAGE_NAMES
	}
	set img_dir [vivado_cp_image_dir $root $gpu_rtl_dir]
	if {![file isdirectory $img_dir]} {
		error "vivado-build: ERROR: missing CP firmware image directory '$img_dir' (expected: [join $expected_names {, }])"
	}
	set missing [list]
	foreach name $expected_names {
		set src [file join $img_dir $name]
		if {![file isfile $src] || [file size $src] == 0} {
			lappend missing $name
		}
	}
	if {[llength $missing] > 0} {
		error "vivado-build: ERROR: missing or empty CP firmware image(s) in '$img_dir': [join $missing {, }]"
	}
	set images [lsort [glob -nocomplain -directory $img_dir *.hex]]
	if {[llength $images] == 0} {
		error "vivado-build: ERROR: no CP firmware *.hex images found in '$img_dir' (expected: [join $expected_names {, }])"
	}
	foreach image $images {
		file copy -force $image $out
	}
	puts "vivado-build: copied [llength $images] CP firmware image(s) from $img_dir to $out"
}

set has_board_tcl [file exists [file join $topdir board.tcl]]
if {$has_board_tcl} {
	set ::vivado_build_board_sourcing 1
	source [file join $topdir board.tcl]
	unset ::vivado_build_board_sourcing
}

if {[env_or VIVADO_FROM_SYNTH ""] ne "" && [env_or VIVADO_SYNTH_ONLY 0]} {
	error "vivado-build: VIVADO_FROM_SYNTH and VIVADO_SYNTH_ONLY=1 cannot be used together"
}

proc report_analysis_bundle {out} {
	report_timing -max_paths 20 -nworst 1 -sort_by slack -input_pins -file [file join $out timing_worst20.rpt]
	report_design_analysis -logic_level_distribution -max_paths 50 -file [file join $out design_analysis.rpt]
	report_control_sets -verbose -file [file join $out control_sets.rpt]
	report_high_fanout_nets -max_nets 20 -timing -file [file join $out high_fanout.rpt]
}

proc rtl_files {dir} {
	set files [glob -nocomplain -directory $dir *.v]
	foreach sub [glob -nocomplain -type d -directory $dir *] {
		set files [concat $files [rtl_files $sub]]
	}
	return [lsort $files]
}

set is_ku_board [expr {![string match "*7k*" $part] && ![string match "*kc705*" $topdir] && \
	![string match "*zu*" $part] && ![string match "*zcu106*" $topdir] && \
	([string match "*ku*" $part] || [string match "*xcku5p*" $topdir])}]
set default_gpu_rtl_dir [expr {$is_ku_board ? "rtl/gpu/gpu-v003-ultrascale+" : "rtl/gpu/gpu-v003-xilinx7"}]
set gpu_rtl_dir [env_or GPU_RTL_DIR $default_gpu_rtl_dir]
if {$is_ku_board && [regexp {^gpu-v001(?:$|[-_])} [file tail [file normalize [file join $root $gpu_rtl_dir]]]]} {
	error "vivado-build: ERROR: GPU_RTL_DIR '$gpu_rtl_dir' (gpu-v001) is not supported on Kintex UltraScale+ board '$topdir' ($part); use rtl/gpu/gpu-v003-ultrascale+"
}
set default_lib_rtl_dir [expr {$is_ku_board ? "rtl/lib/lib-v003-ultrascale+" : "rtl/lib/lib-v003-xilinx7"}]
set lib_rtl_dir [env_or LIB_RTL_DIR $default_lib_rtl_dir]
set synth [expr {![info exists ::env(VIVADO_FROM_SYNTH)] || $::env(VIVADO_FROM_SYNTH) eq ""}]
if {$synth} {
	if {$has_board_tcl} {
		set all_rtl [board_rtl_files $root $topdir $top]
		board_print_log_header $root $topdir $top $part [llength $all_rtl]
		board_prepare_init_files $root $topdir $out
		read_verilog $all_rtl
		lassign [board_xdc_files $root $topdir $top] managed_xdcs unmanaged_xdcs
		set board_ips [board_ip_files $root $topdir $out $ipdir]
		if {[board_load_order] eq "ip_before_xdc"} {
			foreach xci $board_ips {
				read_ip $xci
			}
			foreach x $managed_xdcs {
				read_xdc $x
			}
			foreach dyn $unmanaged_xdcs {
				puts "vivado-build: reading unmanaged dynamic constraints $dyn"
				read_xdc -unmanaged $dyn
			}
		} else {
			foreach x $managed_xdcs {
				read_xdc $x
			}
			foreach dyn $unmanaged_xdcs {
				puts "vivado-build: reading unmanaged dynamic constraints $dyn"
				read_xdc -unmanaged $dyn
			}
			foreach xci $board_ips {
				read_ip $xci
			}
		}
	} else {
		set lib_files [rtl_files [file join $root $lib_rtl_dir]]
		set bsp_files {}
		foreach f [rtl_files [file join $root boards bsp]] {
			if {[string match "*/boards/bsp/xilinx7/*" $f]} continue
			lappend bsp_files $f
		}
		read_verilog [concat \
			$bsp_files \
			$lib_files \
			[rtl_files [file join $root $gpu_rtl_dir]] \
			[list [file join $topdir $top.v]] \
			[lsort [glob -nocomplain -directory [file join $topdir lib] *.v]]]
		read_xdc [file join $topdir $top.xdc]
		foreach dyn [lsort [glob -nocomplain -directory $topdir *_dyn.tcl]] {
			puts "vivado-build: reading unmanaged dynamic constraints $dyn"
			read_xdc -unmanaged $dyn
		}
		# The config's `define CFG_NAME lines choose the board's optional parts:
		# TOP.NAME.xdc (e.g. the XCKU5P's DDR4 ports) and ip.NAME.list.
		set cfgvh [file join $root include atg_config.vh]
		if {![file exists $cfgvh]} {
			error "vivado-build: ERROR: include/atg_config.vh is missing: run \"make include/atg_config.vh CFG=<name>\" at the top of the repository, <name> being a configuration of config/"
		}
		set fh [open $cfgvh r]
		set cfg [read $fh]
		close $fh
		proc cfg_defined {cfg name} {
			return [regexp -line "^`define CFG_${name}( |\$)" $cfg]
		}
		foreach x [lsort [glob -nocomplain -directory $topdir $top.*.xdc]] {
			set name [lindex [split [file tail $x] .] 1]
			if {[cfg_defined $cfg $name]} {
				puts "vivado-build: reading $x"
				read_xdc $x
			}
		}
		# IPDIR holds the generated cores of the whole board.  A board with
		# TOP_DIR/ip.list reads only the cores named there (one name per line,
		# '#' starts a comment) and those of ip.NAME.list whose `define
		# CFG_NAME the config keeps: a core the design does not instantiate
		# would only leave constraints that find no cell.
		if {[info exists ipdir] && $ipdir ne ""} {
			set lists [list]
			if {[file exists [file join $topdir ip.list]]} {
				lappend lists [file join $topdir ip.list]
				foreach l [lsort [glob -nocomplain -directory $topdir ip.*.list]] {
					if {[cfg_defined $cfg [lindex [split [file tail $l] .] 1]]} {
						lappend lists $l
					}
				}
			}
			if {[llength $lists] == 0} {
				foreach xci [lsort [glob -directory $ipdir */*.xci]] {
					read_ip $xci
				}
			}
			foreach l $lists {
				puts "vivado-build: reading IP list $l"
				set fh [open $l r]
				set lines [split [read $fh] "\n"]
				close $fh
				foreach line $lines {
					set name [string trim [lindex [split $line "#"] 0]]
					if {$name eq ""} {
						continue
					}
					set xci [file join $ipdir $name $name.xci]
					if {![file exists $xci]} {
						error "vivado-build: $l names $name but $xci does not exist"
					}
					read_ip $xci
				}
			}
		}

		# The CP firmware's BRAM images ($readmemh in atg_cpu_mem): the run reads
		# them from its directory.
		vivado_copy_cp_images $root $gpu_rtl_dir $out
	}
} elseif {$has_board_tcl} {
	board_print_log_header $root $topdir $top $part 0
}

array set strategies {
	Default {Default Default Default Default}
	Area_Explore {ExploreArea AltSpreadLogic_high AggressiveExplore AlternateCLBRouting}
	Area_Default {ExploreArea Default Default Default}
	Performance_Explore {Explore Explore Explore Explore}
	Performance_ExtraTimingOpt {Default ExtraTimingOpt Explore NoTimingRelaxation}
	Performance_NetDelay_high {Default ExtraNetDelay_high AggressiveExplore NoTimingRelaxation}
	Congestion_SpreadLogic_high {Default AltSpreadLogic_high AggressiveExplore AlternateCLBRouting}
}
proc report_dsp_cells {file_path label} {
	set dsps [get_cells -hierarchical -filter {REF_NAME == DSP48E1 || REF_NAME == DSP48E2 || PRIMITIVE_TYPE =~ ADVANCED.MULT.* || PRIMITIVE_TYPE =~ ARITHMETIC.DSP.*}]
	set f [open $file_path a]
	puts $f "=== DSP48 Cells ($label) ==="
	puts $f "Total count: [llength $dsps]"
	foreach d [lsort $dsps] {
		set areg [get_property -quiet AREG $d]
		set breg [get_property -quiet BREG $d]
		set mreg [get_property -quiet MREG $d]
		set preg [get_property -quiet PREG $d]
		set use_mult [get_property -quiet USE_MULT $d]
		puts $f [format "%-60s AREG=%s BREG=%s MREG=%s PREG=%s USE_MULT=%s" $d $areg $breg $mreg $preg $use_mult]
	}
	puts $f ""
	close $f
}
set strategy [env_or VIVADO_STRATEGY Default]
if {![info exists strategies($strategy)]} {
	puts "vivado-build: unknown VIVADO_STRATEGY $strategy"
	exit 2
}
lassign $strategies($strategy) d_opt d_place d_phys d_route
set d_opt [env_or VIVADO_OPT_DIRECTIVE $d_opt]
set d_place [env_or VIVADO_PLACE_DIRECTIVE $d_place]
set d_phys [env_or VIVADO_PHYS_DIRECTIVE $d_phys]
set d_route [env_or VIVADO_ROUTE_DIRECTIVE $d_route]
puts "vivado-build: [version -short] strategy $strategy opt $d_opt place $d_place phys $d_phys route $d_route"

set from_synth [env_or VIVADO_FROM_SYNTH ""]
if {$from_synth ne ""} {
	close_project -quiet
	open_checkpoint $from_synth
	apply_msg_settings $topdir

set has_board_tcl [file exists [file join $topdir board.tcl]]
if {$has_board_tcl} {
	set ::vivado_build_board_sourcing 1
	source [file join $topdir board.tcl]
	unset ::vivado_build_board_sourcing
}
	if {[info exists ::env(VIVADO_EXTRA_XDC)] && $::env(VIVADO_EXTRA_XDC) ne ""} {
		puts "vivado-build: reading extra XDC $::env(VIVADO_EXTRA_XDC)"
		read_xdc $::env(VIVADO_EXTRA_XDC)
	}
	# VIVADO_GCLK_DIVIDE: a new CLKOUT0_DIVIDE_F for the board MMCM, to try
	# another core clock on the same netlist (GCLK_HZ in the RTL keeps the
	# synthesized value).
	if {[env_or VIVADO_GCLK_DIVIDE ""] ne ""} {
		set mmcm [get_cells -hier -filter {REF_NAME =~ MMCME4* && NAME =~ *clocks/mmcm_g}]
		puts "vivado-build: CLKOUT0_DIVIDE_F [get_property CLKOUT0_DIVIDE_F $mmcm] -> $::env(VIVADO_GCLK_DIVIDE) on $mmcm"
		set_property CLKOUT0_DIVIDE_F $::env(VIVADO_GCLK_DIVIDE) $mmcm
		report_clocks -file [file join $out clocks_after_divide.rpt]
	}
} else {
	set synth_define "SYNTH_GENERIC"
	if {[string match "*7k*" $part] || [string match "*kc705*" $topdir]} {
		set synth_define "SYNTH_KINTEX7"
	} elseif {[string match "*zu*" $part] || [string match "*zcu106*" $topdir]} {
		set synth_define "SYNTH_ZYNQ_ULTRASCALE"
	} elseif {[string match "*ku*" $part] || [string match "*xcku5p*" $topdir]} {
		set synth_define "SYNTH_KINTEX_ULTRASCALE"
	}
	if {$has_board_tcl} {
		set synth_cmd [list synth_design -top $top -part $part -verilog_define $synth_define]
		foreach arg [board_synth_extra_args $root $topdir $top $part] {
			lappend synth_cmd $arg
		}
		lappend synth_cmd -include_dirs [board_include_dirs $root $topdir]
	} else {
		set synth_cmd [list synth_design -top $top -part $part -verilog_define $synth_define -include_dirs [list [file join $root $gpu_rtl_dir rop] [file join $root include]]]
	}
	# VIVADO_GENERICS: "NAME=VALUE ..." parameters of the top module.
	foreach generic [env_or VIVADO_GENERICS ""] {
		lappend synth_cmd -generic $generic
	}
	if {[info exists ::env(VIVADO_SYNTH_DIRECTIVE)] && $::env(VIVADO_SYNTH_DIRECTIVE) ne ""} {
		lappend synth_cmd -directive $::env(VIVADO_SYNTH_DIRECTIVE)
	}
	if {[info exists ::env(VIVADO_CONTROL_SET_OPT_THRESHOLD)] && $::env(VIVADO_CONTROL_SET_OPT_THRESHOLD) ne ""} {
		lappend synth_cmd -control_set_opt_threshold $::env(VIVADO_CONTROL_SET_OPT_THRESHOLD)
	}
	if {[env_or VIVADO_RTL_ONLY 0]} {
		# Elaboration only: the RTL messages (synth_design's first step) in a
		# fraction of the synthesis's time; nothing is written.
		lappend synth_cmd -rtl
		set t0 [clock seconds]
		eval $synth_cmd
		puts "vivado-build: elaboration completed in [expr {[clock seconds] - $t0}] s (VIVADO_RTL_ONLY=1)"
		return
	}
	eval $synth_cmd
	if {[file exists [file join $topdir verify_constraints.tcl]]} {
		source [file join $topdir verify_constraints.tcl]
		if {[catch {mp1_check_constraints post_synth $out} check_error]} {
			# The netlist is kept, so that a wrong constraint costs no second synthesis.
			write_checkpoint -force [file join $out ${top}_synth.dcp]
			error $check_error
		}
	}
	write_checkpoint -force [file join $out ${top}_synth.dcp]
}
report_dsp_cells [file join $out dsp_cells.rpt] "Post-Synthesis"

if {[env_or VIVADO_SYNTH_ONLY 0]} {
	report_utilization -file [file join $out utilization.rpt]
	report_utilization -hierarchical -hierarchical_depth 4 -file [file join $out utilization_hier.rpt]
	report_timing_summary -max_paths 10 -file [file join $out timing_summary.rpt]
	report_analysis_bundle $out
	report_drc -file [file join $out drc.rpt]
	report_methodology -file [file join $out methodology.rpt]
	if {[env_or VIVADO_REPORT_OPT 0]} {
		opt_design
		report_utilization -file [file join $out opt_utilization.rpt]
		report_utilization -hierarchical -hierarchical_depth 4 -file [file join $out opt_utilization_hier.rpt]
	}
	puts "vivado-build: synthesis completed (VIVADO_SYNTH_ONLY=1)"
	return
}
if {[env_or VIVADO_STRIP_DONT_TOUCH 0]} {
	set gpu_dt_cells [get_cells -quiet -hier -filter {DONT_TOUCH == 1 && NAME =~ gpu/*}]
	if {[llength $gpu_dt_cells] > 0} {
		puts "vivado-build: stripping DONT_TOUCH on [llength $gpu_dt_cells] GPU cells"
		set_property DONT_TOUCH false $gpu_dt_cells
	}
	set gpu_dt_nets [get_nets -quiet -hier -filter {DONT_TOUCH == 1 && NAME =~ gpu/*}]
	if {[llength $gpu_dt_nets] > 0} {
		puts "vivado-build: stripping DONT_TOUCH on [llength $gpu_dt_nets] GPU nets"
		set_property DONT_TOUCH false $gpu_dt_nets
	}
}
set opt_cmd [list opt_design -directive $d_opt]
eval $opt_cmd
report_utilization -file [file join $out post_opt_util.rpt]
if {[info procs board_post_opt] ne ""} {
	board_post_opt $root $topdir $top $out
}
place_design -directive $d_place

if {[file exists [file join $topdir verify_constraints.tcl]]} {
	if {[info procs mp1_check_sdio_iob] eq ""} {
		source [file join $topdir verify_constraints.tcl]
	}
	mp1_check_sdio_iob post_place $out
}

set place_wns [get_property -quiet SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]]
set wns_note [expr {[info procs board_wns_note] ne "" ? [board_wns_note] : ""}]
puts "vivado-build: post-place WNS $place_wns ns$wns_note"
report_design_analysis -congestion -file [file join $out place_congestion.rpt]
report_timing_summary -max_paths 10 -file [file join $out place_timing_summary.rpt]
puts "vivado-build: post-place reports written"

phys_opt_design -directive $d_phys

set phys_wns [get_property -quiet SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]]
set wns_note [expr {[info procs board_wns_note] ne "" ? [board_wns_note] : ""}]
puts "vivado-build: post-phys-opt WNS $phys_wns ns$wns_note"

if {[info procs board_post_phys_opt] ne ""} {
	board_post_phys_opt $root $topdir $top $out
}

route_design -directive $d_route
if {[info procs board_post_route_early] ne ""} {
	board_post_route_early $root $topdir $top $out
}
report_dsp_cells [file join $out dsp_cells.rpt] "Post-Route"

if {[file exists [file join $topdir verify_constraints.tcl]]} {
	if {[info procs mp1_check_constraints] eq ""} {
		source [file join $topdir verify_constraints.tcl]
	}
	mp1_check_constraints post_route $out
	mp1_check_sdio_iob post_route $out
	mp1_check_bus_skew_slack $out
}
if {[info procs board_post_route_check] ne ""} {
	board_post_route_check $root $topdir $top $out
}

report_utilization -file [file join $out utilization.rpt]
report_utilization -hierarchical -hierarchical_depth 3 -file [file join $out utilization_hier.rpt]
report_timing_summary -max_paths 10 -file [file join $out timing_summary.rpt]
report_analysis_bundle $out
report_clock_interaction -file [file join $out clock_interaction.rpt]
report_drc -file [file join $out drc.rpt]
report_methodology -file [file join $out methodology.rpt]
write_checkpoint -force [file join $out $top.dcp]

proc vivado_parse_wpws {ts_str} {
	if {[regexp {WPWS\(ns\)\s+TPWS\(ns\)\s+TPWS Failing Endpoints[^\n]*\n\s*-+[^\n]*\n\s*[-0-9.]+\s+[-0-9.]+\s+[0-9]+\s+[0-9]+\s+[-0-9.]+\s+[-0-9.]+\s+[0-9]+\s+[0-9]+\s+([-0-9.]+)\s+[-0-9.]+\s+([0-9]+)} $ts_str -> wpws tpws_fe]} {
		return [list $wpws $tpws_fe]
	}
	error "vivado-build: ERROR: failed to parse WPWS / TPWS Failing Endpoints from timing summary"
}

set wns [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -setup]]
set whs [get_property SLACK [get_timing_paths -max_paths 1 -nworst 1 -hold]]
set ts_str [report_timing_summary -no_detailed_paths -return_string]
lassign [vivado_parse_wpws $ts_str] wpws tpws_fe
puts "vivado-build: $top on $part WNS $wns ns WHS $whs ns WPWS $wpws ns (TPWS_FE=$tpws_fe)"

if {[info procs board_post_timing_check] ne ""} {
	board_post_timing_check $root $topdir $top $out $wns $whs $wpws $tpws_fe
}

if {[env_or VIVADO_NO_BITSTREAM 0]} {
	puts "vivado-build: P&R completed (VIVADO_NO_BITSTREAM=1)"
	return
}
if {[expr {$wns < 0 || $whs < 0 || $wpws < 0 || $tpws_fe > 0}]} {
	if {[env_or VIVADO_FORCE_BITSTREAM 0]} {
		puts "vivado-build: WARNING: Timing constraints not met! WNS $wns ns, WHS $whs ns, WPWS $wpws ns (TPWS_FE=$tpws_fe). Proceeding with bitstream generation (VIVADO_FORCE_BITSTREAM=1)."
	} else {
		puts "vivado-build: ERROR: Timing constraints not met! WNS $wns ns, WHS $whs ns, WPWS $wpws ns (TPWS_FE=$tpws_fe). Aborting bitstream generation."
		exit 1
	}
}

if {[info procs board_pre_bitstream_check] ne ""} {
	board_pre_bitstream_check $root $topdir $top $out
}
if {$has_board_tcl} {
	flush stdout
	flush stderr
	if {[info commands get_msg_config] ne "" && [llength [board_log_allowlist]] == 0} {
		set pre_bit_err_cnt [get_msg_config -severity ERROR -count]
		set pre_bit_cw_cnt  [get_msg_config -severity {CRITICAL WARNING} -count]
		if {$pre_bit_err_cnt > 0 || $pre_bit_cw_cnt > 0} {
			puts "vivado-build: ERROR: pre-bitstream message count check failed (ERROR=$pre_bit_err_cnt, CRITICAL WARNING=$pre_bit_cw_cnt)"
			exit 1
		}
	}
	set pre_bit_log [file join $out vivado.log]
	set pre_bit_failures [board_check_log_files [list $pre_bit_log]]
	if {[llength $pre_bit_failures] > 0} {
		foreach f $pre_bit_failures {
			puts "vivado-build: ERROR: pre-bitstream strict log check failed: $f"
		}
		exit 1
	}
	write_bitstream -force [file join $out $top.unchecked.bit]
} else {
	write_bitstream -force [file join $out $top.bit]
}
