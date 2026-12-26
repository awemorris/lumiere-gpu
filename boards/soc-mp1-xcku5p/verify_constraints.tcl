## Moonphaser SoC v1 — Independent Build-Script Constraint & Timing Verification (Vivado Tcl)
## Copyright (C) 2026 Awe Morris
## SPDX-License-Identifier: Zlib
##
## Sourced directly by the Vivado build script (mk/vivado-build.tcl or standalone
## build Tcl) — NOT via read_xdc -unmanaged — so any `error` immediately aborts
## the Vivado build with a non-zero exit code.
##
## Design principle (Independent Invariant Checking):
##   This script does NOT duplicate constraint-generation formulas from
##   moonphaser_xcku5p_dyn.tcl. Instead, it resolves actual clock periods directly
##   from the synthesized/routed design (`get_clocks` / `get_property PERIOD`,
##   aborting immediately if any required clock is missing) and enforces the
##   independent hardware CDC invariants:
##     - Gray CDC bus_skew: 0 < req <= min(src_period, dst_period) (and slack > 0
##       post-route, guaranteeing actual_skew < min(src_period, dst_period))
##     - Bounded CDC max_delay -datapath_only: 0 < req <= dst/domain bound,
##       verified in BOTH write_xdc and report_clock_interaction
##       ("Max Delay Datapath Only", not overridden by false_path/clock_groups)
##     - SDIO & ETH I/O delays and SDIO multicycle: exact counts AND exact values
##     - DDR4 MIG ui_clk (`mmcm_clkout0`) and `per <-> ui` pairs are unconditionally
##       mandatory (never silently skipped if DDR clock name changes)
##     - `get_msg_config -id {Common 17-1548} -count` == 0 (errors never swallowed)
##
## Note on future GPU / PCIe builds:
##   Current verification covers CPU + DDR4 + SDIO + JTAG + optional ETH
##   (ENABLE_GPU=0, ENABLE_PCIERP=0). Before running any ENABLE_GPU=1 or
##   ENABLE_PCIERP=1 bitstream build, extend this file with GPU (per<->gpu,
##   gpu<->pclk, gpu<->tck, HDMI TMDS multicycle) and PCIe (per<->pcie_usr,
##   pcie_usr->cpu) clock-pair and bus-skew checks.

proc _mp1_clk_name_of_pin {pat} {
	set pins [get_pins -quiet -hier -filter "NAME =~ $pat"]
	if {[llength $pins] == 0} {
		return ""
	}
	set clks [get_clocks -quiet -of_objects $pins]
	if {[llength $clks] == 0} {
		return ""
	}
	return [get_property -quiet NAME [lindex $clks 0]]
}

## Resolve required clock object and its real PERIOD; abort immediately on failure.
proc _mp1_req_clk_period_by_pin {pat label} {
	set pins [get_pins -quiet -hier -filter "NAME =~ $pat"]
	if {[llength $pins] == 0} {
		error "vivado-build: ERROR: required clock pin '$label' ($pat) not found"
	}
	set clks [get_clocks -quiet -of_objects $pins]
	if {[llength $clks] == 0} {
		error "vivado-build: ERROR: no clock found on required pin '$label' ($pat)"
	}
	set clk_obj [lindex $clks 0]
	set p [get_property -quiet PERIOD $clk_obj]
	if {$p eq "" || ![string is double -strict $p] || $p <= 0.0} {
		error "vivado-build: ERROR: invalid PERIOD '$p' for required clock '$label'"
	}
	return [list [get_property -quiet NAME $clk_obj] [expr {double($p)}]]
}

proc _mp1_req_clk_period_by_name {clk_name label} {
	set clks [get_clocks -quiet $clk_name]
	if {[llength $clks] == 0} {
		error "vivado-build: ERROR: required clock '$label' ($clk_name) not found"
	}
	set clk_obj [lindex $clks 0]
	set p [get_property -quiet PERIOD $clk_obj]
	if {$p eq "" || ![string is double -strict $p] || $p <= 0.0} {
		error "vivado-build: ERROR: invalid PERIOD '$p' for required clock '$label' ($clk_name)"
	}
	return [expr {double($p)}]
}

proc _mp1_min2 {a b} {
	return [expr {$a < $b ? $a : $b}]
}

## Extract the argument following an option flag (e.g. -from / -to), preserving
## arbitrarily nested [...] or {...} expressions as emitted by Vivado write_xdc.
proc _mp1_extract_opt_arg {line opt} {
	set len [string length $line]
	set idx [string first "$opt " $line]
	if {$idx < 0} {
		return ""
	}
	set pos [expr {$idx + [string length $opt]}]
	while {$pos < $len && [string is space [string index $line $pos]]} {
		incr pos
	}
	if {$pos >= $len} {
		return ""
	}
	set ch [string index $line $pos]
	if {$ch eq "\[" || $ch eq "\{"} {
		set open_ch  $ch
		set close_ch [expr {$ch eq "\[" ? "\]" : "\}"}]
		set depth 0
		set start $pos
		while {$pos < $len} {
			set c [string index $line $pos]
			if {$c eq $open_ch} {
				incr depth
			} elseif {$c eq $close_ch} {
				incr depth -1
				if {$depth == 0} {
					return [string range $line $start $pos]
				}
			}
			incr pos
		}
		return ""
	}
	set start $pos
	while {$pos < $len && ![string is space [string index $line $pos]]} {
		incr pos
	}
	return [string range $line $start [expr {$pos - 1}]]
}

proc _mp1_arg_matches_clk {arg tokens} {
	if {$arg eq ""} {
		return 0
	}
	if {![string match "*get_clocks*" $arg]} {
		return 0
	}
	foreach tok $tokens {
		if {$tok eq ""} continue
		if {[string first "/" $tok] >= 0} {
			if {[string first $tok $arg] >= 0} {
				return 1
			}
		} else {
			set esc [string map {. \\. [ \\[ ] \\] ( \\( ) \\) + \\+ * \\*} $tok]
			if {[regexp -- "\\m${esc}\\M" $arg]} {
				return 1
			}
		}
	}
	return 0
}

## Canonical list of MP1 Gray CDC set_bus_skew specs with INDEPENDENT upper bounds:
##   {key src_sub dst_sub max_allowed_skew}
## where max_allowed_skew = min(src_clk_period, dst_clk_period).
proc _mp1_canonical_bus_skew_specs {has_eth cpu_period per_period ui_period gtx_period eth_rx_period} {
	set cpu_bound [_mp1_min2 $cpu_period $per_period]
	set mig_bound [_mp1_min2 $ui_period  $per_period]
	set specs [list]
	foreach ch {aw ar b g_dist.w g_dist.r} {
		lappend specs [list "cpu_${ch}_wr" "u_cpu_cdc/${ch}/w_gray_reg"   "u_cpu_cdc/${ch}/r_wgray1_reg" $cpu_bound]
		lappend specs [list "cpu_${ch}_rd" "u_cpu_cdc/${ch}/r_gray_reg"   "u_cpu_cdc/${ch}/w_rgray1_reg" $cpu_bound]
	}
	foreach ch {aw ar b g_dist.w g_dist.r} {
		lappend specs [list "mig_${ch}_wr" "u_mig/u_cdc/${ch}/w_gray_reg" "u_mig/u_cdc/${ch}/r_wgray1_reg" $mig_bound]
		lappend specs [list "mig_${ch}_rd" "u_mig/u_cdc/${ch}/r_gray_reg" "u_mig/u_cdc/${ch}/w_rgray1_reg" $mig_bound]
	}
	if {$has_eth} {
		set tx_bound [_mp1_min2 $gtx_period    $per_period]
		set rx_bound [_mp1_min2 $eth_rx_period $per_period]
		lappend specs [list "eth_tx_wr"    "u_eth/u_tx_cdc/g_w_srst.w_gray_reg" "u_eth/u_tx_cdc/r_wgray1_reg"          $tx_bound]
		lappend specs [list "eth_tx_rd"    "u_eth/u_tx_cdc/r_gray_reg"          "u_eth/u_tx_cdc/g_w_srst.w_rgray1_reg" $tx_bound]
		lappend specs [list "eth_rx_wr"    "u_eth/u_rx_cdc/g_w_arst.w_gray_reg" "u_eth/u_rx_cdc/r_wgray1_reg"          $rx_bound]
		lappend specs [list "eth_rx_rd"    "u_eth/u_rx_cdc/r_gray_reg"          "u_eth/u_rx_cdc/g_w_arst.w_rgray1_reg" $rx_bound]
		lappend specs [list "eth_tx_eof"   "u_eth/tx_eof_gray_q_reg"            "u_eth/tx_eof_g1_reg"                  $tx_bound]
		lappend specs [list "eth_tx_wdone" "u_eth/tx_wire_done_gray_q_reg"      "u_eth/tx_wire_done_g1_reg"            $tx_bound]
		lappend specs [list "eth_rx_spd"   "u_eth/rx_spd_gray_q_reg"            "u_eth/rx_spd_g1_reg"                  $rx_bound]
	}
	return $specs
}

## Match a set_bus_skew line or bus_skew.rpt block against canonical specs.
## Returns {key max_allowed_skew} if matched, "dbg_hub" if dbg_hub, or "" if unknown.
proc _mp1_match_bus_skew_spec {text specs} {
	foreach sp $specs {
		lassign $sp key src_sub dst_sub max_bound
		if {[string first $src_sub $text] >= 0 && [string first $dst_sub $text] >= 0} {
			return [list $key $max_bound]
		}
	}
	if {[string match "*BSCANID.u_xsdbm_id*" $text] || [string match "*dbg_hub*" $text]} {
		return "dbg_hub"
	}
	return ""
}

## Find matching set_max_delay -datapath_only in XDC and return its numeric value (or "" if missing).
proc _mp1_xdc_max_delay_val {xdc_lines src_tokens dst_tokens} {
	foreach line $xdc_lines {
		if {![regexp {^\s*set_max_delay\M} $line]} continue
		if {![regexp -- {-datapath_only\M} $line]} continue
		set from_arg [_mp1_extract_opt_arg $line "-from"]
		set to_arg   [_mp1_extract_opt_arg $line "-to"]
		if {[_mp1_arg_matches_clk $from_arg $src_tokens] &&
		    [_mp1_arg_matches_clk $to_arg   $dst_tokens]} {
			if {[regexp {([-+]?[0-9]+(?:\.[0-9]+)?)\s*$} $line -> val]} {
				return $val
			}
			return "NaN"
		}
	}
	return ""
}

## Verify report_clock_interaction table for all expected CDC clock pairs:
##   - Every pair present with Inter-Clock Constraints == "Max Delay Datapath Only"
##   - 0.0 < req <= max_allowed_req (independent clock-period bound)
##   - Endpoints > 0; at post_route: WNS >= 0.0 and failing endpoints == 0.
proc mp1_check_clock_interaction {stage out req_ci_pairs has_eth gtx_name} {
	set ci_path [file join $out "${stage}_clock_interaction.rpt"]
	set ci_txt  [report_clock_interaction -delay_type min_max -file $ci_path -return_string]
	set errs    [list]

	array set ci_rows {}
	set in_tbl 0
	foreach line [split $ci_txt "\n"] {
		if {!$in_tbl} {
			if {[regexp {^-{10,}\s+-{10,}} $line]} {
				set in_tbl 1
			}
			continue
		}
		if {[string trim $line] eq ""} continue
		if {[regexp {^\s*(\S+)\s+(\S+)\s+(.*)$} $line -> fc tc rest]} {
			set ci_rows(${fc}|${tc}) $rest
		}
	}
	if {!$in_tbl} {
		error "vivado-build: ERROR: Clock Interaction Table not found in $ci_path"
	}

	set checked 0
	foreach p $req_ci_pairs {
		lassign $p src_clk dst_clk max_req label
		set k "${src_clk}|${dst_clk}"
		if {![info exists ci_rows($k)]} {
			lappend errs "clock_interaction missing pair $label ($src_clk -> $dst_clk)"
			continue
		}
		set rest $ci_rows($k)
		if {![regexp {^\s*(?:rise|fall)\s*-\s*(?:rise|fall)\s+([-+]?[0-9]+(?:\.[0-9]+)?)\s+([-+]?[0-9]+(?:\.[0-9]+)?)\s+(\d+)\s+(\d+)\s+([-+]?[0-9]+(?:\.[0-9]+)?)\s+.*?(Max Delay Datapath Only)\s*$} $rest -> wns tns fail_ep tot_ep req ic_type]} {
			lappend errs "clock_interaction pair $label ($src_clk -> $dst_clk) is NOT 'Max Delay Datapath Only' (row: [string trim $rest])"
			continue
		}
		if {$req <= 0.0 || [expr {$req > ($max_req + 0.01)}]} {
			lappend errs "clock_interaction pair $label req=${req}ns exceeds bound ${max_req}ns"
		}
		if {$tot_ep <= 0} {
			lappend errs "clock_interaction pair $label has 0 endpoints"
		}
		if {$stage eq "post_route"} {
			if {$wns < 0.0 || $fail_ep > 0} {
				lappend errs "clock_interaction pair $label timing failed (WNS=${wns}ns fail_ep=${fail_ep})"
			}
		}
		incr checked
	}

	if {!$has_eth} {
		foreach eth_c [list "eth_rx_clk" $gtx_name] {
			if {$eth_c eq ""} continue
			foreach k [array names ci_rows] {
				lassign [split $k "|"] fc tc
				if {($fc eq $eth_c || $tc eq $eth_c) && [string match "*Max Delay Datapath Only*" $ci_rows($k)]} {
					lappend errs "unexpected ETH Max Delay Datapath Only row in clock_interaction when ENABLE_ETH=0 ($fc -> $tc)"
				}
			}
		}
	}

	if {[llength $errs] > 0} {
		error "vivado-build: ERROR: mp1_check_clock_interaction ($stage) FAILED: [join $errs {; }]"
	}
	return $checked
}

proc mp1_check_constraints {stage out} {
	set errs [list]

	## 1. Check Common 17-1548 (never swallow get_msg_config errors!)
	if {[catch {set cnt_1548 [get_msg_config -id {Common 17-1548} -count]} msg_err]} {
		error "vivado-build: ERROR: get_msg_config -id {Common 17-1548} -count failed: $msg_err"
	}
	if {![string is integer -strict $cnt_1548] || $cnt_1548 < 0} {
		error "vivado-build: ERROR: get_msg_config -id {Common 17-1548} -count returned non-integer '$cnt_1548'"
	}
	if {$cnt_1548 > 0} {
		lappend errs "Common 17-1548 count=$cnt_1548 (expected 0)"
	}

	## 2. Detect optional blocks & resolve ALL required clock periods independently (no silent fallback!)
	set has_eth      [expr {[llength [get_cells -quiet -hier -filter {NAME =~ *g_eth.u_eth* || NAME =~ u_eth}]] > 0}]
	set has_gpu      [expr {[llength [get_cells -quiet -hier -filter {NAME =~ *g_gpu.u_gpu*}]] > 0}]
	set has_jtag_dbg [expr {[llength [get_pins  -quiet -hier -filter {NAME =~ *u_jtag_dbg/bscan_dbg/TCK}]] > 0}]

	lassign [_mp1_req_clk_period_by_pin {*u_clk/mmcm_soc/CLKOUT2} "periph_clk"] per_name per_period
	lassign [_mp1_req_clk_period_by_pin {*u_clk/mmcm_soc/CLKOUT1} "cpu_clk"]    cpu_name cpu_period
	## DDR4 MIG ui_clk (`mmcm_clkout0`) is unconditionally mandatory (never silently skipped!)
	set ui_period [_mp1_req_clk_period_by_name "mmcm_clkout0" "ddr4_ui_clk"]

	set tck_dbg_period 0.0
	if {$has_jtag_dbg} {
		set tck_dbg_period [_mp1_req_clk_period_by_name "tck_dbg" "tck_dbg"]
	}
	set gtx_name      ""
	set gtx_period    0.0
	set eth_rx_period 0.0
	if {$has_eth} {
		lassign [_mp1_req_clk_period_by_pin {*u_clk/mmcm_px_eth/CLKOUT2} "eth_gtx_clk"] gtx_name gtx_period
		set eth_rx_period [_mp1_req_clk_period_by_name "eth_rx_clk" "eth_rx_clk"]
	} else {
		set gtx_name [_mp1_clk_name_of_pin {*u_clk/mmcm_px_eth/CLKOUT2}]
	}

	## 3. Dump active constraints with write_xdc and inspect them directly
	set xdc_path [file join $out "${stage}_constraints.xdc"]
	write_xdc -force $xdc_path
	set fh [open $xdc_path r]
	set xdc_text [read $fh]
	close $fh
	set xdc_lines [split $xdc_text "\n"]

	## 4. Verify all 27 (ETH=1) or 20 (ETH=0) unique MP1 Gray set_bus_skew IDs & independent bounds
	set bs_specs [_mp1_canonical_bus_skew_specs $has_eth $cpu_period $per_period $ui_period $gtx_period $eth_rx_period]
	array set bs_seen {}
	foreach sp $bs_specs {
		set bs_seen([lindex $sp 0]) 0
	}
	set cnt_bs_dbg 0
	set cnt_bs_unk 0
	foreach line $xdc_lines {
		if {![regexp {^\s*set_bus_skew\M} $line]} continue
		set m [_mp1_match_bus_skew_spec $line $bs_specs]
		if {$m eq "dbg_hub"} {
			incr cnt_bs_dbg
		} elseif {$m eq ""} {
			incr cnt_bs_unk
		} else {
			lassign $m key max_bound
			incr bs_seen($key)
			if {$bs_seen($key) > 1} {
				lappend errs "duplicate set_bus_skew '$key' (count=$bs_seen($key))"
			}
			if {![regexp {([-+]?[0-9]+(?:\.[0-9]+)?)\s*$} $line -> req_val]} {
				lappend errs "set_bus_skew '$key' missing numeric requirement"
			} elseif {$req_val <= 0.0 || [expr {$req_val > ($max_bound + 0.001)}]} {
				lappend errs "set_bus_skew '$key' req=${req_val}ns exceeds clock-period bound ${max_bound}ns"
			}
		}
	}
	set cnt_bs_mp1 0
	foreach sp $bs_specs {
		set key [lindex $sp 0]
		if {$bs_seen($key) == 1} {
			incr cnt_bs_mp1
		} elseif {$bs_seen($key) == 0} {
			lappend errs "missing set_bus_skew '$key'"
		}
	}
	set exp_bs_mp1 [llength $bs_specs]
	if {$cnt_bs_unk != 0} {
		lappend errs "unexpected non-MP1/non-dbg_hub set_bus_skew count=$cnt_bs_unk (expected 0)"
	}

	## 5. Check set_max_delay -datapath_only directed clock pairs against independent period bounds
	set per_toks    [list "u_clk/mmcm_soc/CLKOUT2"    $per_name]
	set cpu_toks    [list "u_clk/mmcm_soc/CLKOUT1"    $cpu_name]
	set gtx_toks    [list "u_clk/mmcm_px_eth/CLKOUT2" $gtx_name]
	set ui_toks     [list "mmcm_clkout0"]
	set tck_toks    [list "tck_dbg"]
	set eth_rx_toks [list "eth_rx_clk"]

	set per_to_cpu_lim [_mp1_min2 $cpu_period $per_period]
	set per_to_ui_lim  [_mp1_min2 $per_period 5.000]

	## Core + DDR4 MIG pairs are unconditionally mandatory
	set req_pairs [list \
		[list $per_toks $cpu_toks $per_to_cpu_lim "per->cpu"] \
		[list $cpu_toks $per_toks $per_period     "cpu->per"] \
		[list $per_toks $ui_toks  $per_to_ui_lim  "per->ui"] \
		[list $ui_toks  $per_toks $per_period     "ui->per"]]
	set req_ci_pairs [list \
		[list $per_name $cpu_name      $per_to_cpu_lim "per->cpu"] \
		[list $cpu_name $per_name      $per_period     "cpu->per"] \
		[list $per_name "mmcm_clkout0" $per_to_ui_lim  "per->ui"] \
		[list "mmcm_clkout0" $per_name $per_period     "ui->per"]]

	if {$has_jtag_dbg} {
		set per_to_tck_lim [_mp1_min2 $per_period $tck_dbg_period]
		lappend req_pairs \
			[list $tck_toks $per_toks $per_period     "tck_dbg->per"] \
			[list $per_toks $tck_toks $per_to_tck_lim "per->tck_dbg"]
		lappend req_ci_pairs \
			[list "tck_dbg" $per_name $per_period     "tck_dbg->per"] \
			[list $per_name "tck_dbg" $per_to_tck_lim "per->tck_dbg"]
	}
	if {$has_eth} {
		set gtx_lim [_mp1_min2 $per_period $gtx_period]
		set rx_lim  [_mp1_min2 $per_period $eth_rx_period]
		lappend req_pairs \
			[list $per_toks    $gtx_toks    $gtx_lim "per->gtx"] \
			[list $gtx_toks    $per_toks    $gtx_lim "gtx->per"] \
			[list $per_toks    $eth_rx_toks $rx_lim  "per->eth_rx"] \
			[list $eth_rx_toks $per_toks    $rx_lim  "eth_rx->per"]
		lappend req_ci_pairs \
			[list $per_name    $gtx_name    $gtx_lim "per->gtx"] \
			[list $gtx_name    $per_name    $gtx_lim "gtx->per"] \
			[list $per_name    "eth_rx_clk" $rx_lim  "per->eth_rx"] \
			[list "eth_rx_clk" $per_name    $rx_lim  "eth_rx->per"]
	}

	set matched_pairs 0
	foreach p $req_pairs {
		lassign $p s_toks d_toks max_val label
		set got_val [_mp1_xdc_max_delay_val $xdc_lines $s_toks $d_toks]
		if {$got_val eq ""} {
			lappend errs "missing set_max_delay -datapath_only pair $label"
		} elseif {![string is double -strict $got_val] || $got_val <= 0.0 || [expr {$got_val > ($max_val + 0.01)}]} {
			lappend errs "set_max_delay pair $label val=${got_val}ns exceeds bound ${max_val}ns"
		} else {
			incr matched_pairs
		}
	}
	set exp_pairs [llength $req_pairs]
	if {!$has_eth} {
		if {[_mp1_xdc_max_delay_val $xdc_lines $per_toks $gtx_toks] ne "" ||
		    [_mp1_xdc_max_delay_val $xdc_lines $gtx_toks $per_toks] ne "" ||
		    [_mp1_xdc_max_delay_val $xdc_lines $per_toks $eth_rx_toks] ne "" ||
		    [_mp1_xdc_max_delay_val $xdc_lines $eth_rx_toks $per_toks] ne ""} {
			lappend errs "unexpected ETH set_max_delay pair present when ENABLE_ETH=0"
		}
	}

	## 6. Verify set_input_delay, set_output_delay, and set_multicycle_path COUNTS AND VALUES
	set sd_in_max 0; set sd_in_min 0; set sd_in_cnt 0
	set sd_out_max 0; set sd_out_min 0; set sd_out_cnt 0
	set sd_mc_se 0; set sd_mc_he 0; set sd_mc_ss 0; set sd_mc_hs 0; set sd_mc_cnt 0
	set eth_in_max 0; set eth_in_min 0; set eth_in_cnt 0
	set eth_out_max 0; set eth_out_min 0; set eth_out_cnt 0

	foreach line $xdc_lines {
		if {[regexp {^\s*set_input_delay\M} $line]} {
			if {[regexp -- {-clock\s+\{?sd_clk_out\}?\M} $line]} {
				incr sd_in_cnt
				if {[regexp -- {-max\s+([-+]?[0-9]+(?:\.[0-9]+)?)\M} $line -> v] && [expr {abs($v - 14.000) <= 0.001}]} {
					incr sd_in_max
				} elseif {[regexp -- {-min\s+([-+]?[0-9]+(?:\.[0-9]+)?)\M} $line -> v] && [expr {abs($v - 0.000) <= 0.001}]} {
					incr sd_in_min
				} else {
					lappend errs "SDIO set_input_delay value mismatch: [string trim $line]"
				}
			} elseif {[regexp -- {-clock\s+\{?eth_rx_clk\}?\M} $line]} {
				incr eth_in_cnt
				if {[regexp -- {-max\s+([-+]?[0-9]+(?:\.[0-9]+)?)\M} $line -> v] && [expr {abs($v - 5.500) <= 0.001}]} {
					incr eth_in_max
				} elseif {[regexp -- {-min\s+([-+]?[0-9]+(?:\.[0-9]+)?)\M} $line -> v] && [expr {abs($v - 0.500) <= 0.001}]} {
					incr eth_in_min
				} else {
					lappend errs "ETH set_input_delay value mismatch: [string trim $line]"
				}
			}
		} elseif {[regexp {^\s*set_output_delay\M} $line]} {
			if {[regexp -- {-clock\s+\{?sd_clk_out\}?\M} $line]} {
				incr sd_out_cnt
				if {[regexp -- {-max\s+([-+]?[0-9]+(?:\.[0-9]+)?)\M} $line -> v] && [expr {abs($v - 5.000) <= 0.001}]} {
					incr sd_out_max
				} elseif {[regexp -- {-min\s+([-+]?[0-9]+(?:\.[0-9]+)?)\M} $line -> v] && [expr {abs($v - (-5.000)) <= 0.001}]} {
					incr sd_out_min
				} else {
					lappend errs "SDIO set_output_delay value mismatch: [string trim $line]"
				}
			} elseif {[regexp -- {-clock\s+\{?eth_gtx_clk_out\}?\M} $line]} {
				incr eth_out_cnt
				if {[regexp -- {-max\s+([-+]?[0-9]+(?:\.[0-9]+)?)\M} $line -> v] && [expr {abs($v - 2.000) <= 0.001}]} {
					incr eth_out_max
				} elseif {[regexp -- {-min\s+([-+]?[0-9]+(?:\.[0-9]+)?)\M} $line -> v] && [expr {abs($v - 0.000) <= 0.001}]} {
					incr eth_out_min
				} else {
					lappend errs "ETH set_output_delay value mismatch: [string trim $line]"
				}
			}
		} elseif {[regexp {^\s*set_multicycle_path\M} $line]} {
			if {[string match "*sd_clk_out*" $line]} {
				incr sd_mc_cnt
				set mc_val ""
				regexp {(\d+)\s*$} $line -> mc_val
				if {[regexp -- {-setup\M} $line] && [regexp -- {-end\M} $line] && $mc_val eq "2"} {
					incr sd_mc_se
				} elseif {[regexp -- {-hold\M} $line] && [regexp -- {-end\M} $line] && $mc_val eq "1"} {
					incr sd_mc_he
				} elseif {[regexp -- {-setup\M} $line] && [regexp -- {-start\M} $line] && $mc_val eq "2"} {
					incr sd_mc_ss
				} elseif {[regexp -- {-hold\M} $line] && [regexp -- {-start\M} $line] && $mc_val eq "3"} {
					incr sd_mc_hs
				} else {
					lappend errs "SDIO set_multicycle_path value mismatch: [string trim $line]"
				}
			}
		}
	}
	if {$sd_in_cnt != 2 || $sd_in_max != 1 || $sd_in_min != 1} {
		lappend errs "SDIO set_input_delay invalid (cnt=$sd_in_cnt max14=$sd_in_max min0=$sd_in_min; expected 2/1/1)"
	}
	if {$sd_out_cnt != 2 || $sd_out_max != 1 || $sd_out_min != 1} {
		lappend errs "SDIO set_output_delay invalid (cnt=$sd_out_cnt max5=$sd_out_max min-5=$sd_out_min; expected 2/1/1)"
	}
	if {$sd_mc_cnt != 4 || $sd_mc_se != 1 || $sd_mc_he != 1 || $sd_mc_ss != 1 || $sd_mc_hs != 1} {
		lappend errs "SDIO set_multicycle_path invalid (cnt=$sd_mc_cnt se2=$sd_mc_se he1=$sd_mc_he ss2=$sd_mc_ss hs3=$sd_mc_hs; expected 4/1/1/1/1)"
	}
	set exp_eth_io [expr {$has_eth ? 2 : 0}]
	set exp_eth_ea [expr {$has_eth ? 1 : 0}]
	if {$eth_in_cnt != $exp_eth_io || $eth_in_max != $exp_eth_ea || $eth_in_min != $exp_eth_ea} {
		lappend errs "ETH set_input_delay invalid (cnt=$eth_in_cnt max5.5=$eth_in_max min0.5=$eth_in_min; expected $exp_eth_io/$exp_eth_ea/$exp_eth_ea)"
	}
	if {$eth_out_cnt != $exp_eth_io || $eth_out_max != $exp_eth_ea || $eth_out_min != $exp_eth_ea} {
		lappend errs "ETH set_output_delay invalid (cnt=$eth_out_cnt max2=$eth_out_max min0=$eth_out_min; expected $exp_eth_io/$exp_eth_ea/$exp_eth_ea)"
	}

	## 7. Verify SDIO, JTAG, and ETH clock presence/absence
	if {[llength [get_clocks -quiet sd_clk_out]] != 1} {
		lappend errs "sd_clk_out clock missing"
	}
	if {$has_jtag_dbg && [llength [get_clocks -quiet tck_dbg]] != 1} {
		lappend errs "tck_dbg clock missing"
	}
	set exp_eth_clk [expr {$has_eth ? 1 : 0}]
	if {[llength [get_clocks -quiet eth_rx_clk]] != $exp_eth_clk} {
		lappend errs "eth_rx_clk clock count=[llength [get_clocks -quiet eth_rx_clk]] (expected $exp_eth_clk)"
	}
	if {[llength [get_clocks -quiet eth_gtx_clk_out]] != $exp_eth_clk} {
		lappend errs "eth_gtx_clk_out clock count=[llength [get_clocks -quiet eth_gtx_clk_out]] (expected $exp_eth_clk)"
	}
	if {!$has_eth} {
		set stray [get_cells -quiet -hier -filter {NAME =~ *u_eth_rxclk_* || NAME =~ *u_eth_gtx_oddr* || NAME =~ *g_eth.u_eth* || NAME =~ u_eth}]
		if {[llength $stray] != 0} {
			lappend errs "stray ETH cells present when ENABLE_ETH=0: [llength $stray]"
		}
	}

	if {[llength $errs] > 0} {
		error "vivado-build: ERROR: mp1_check_constraints ($stage) FAILED: [join $errs {; }]"
	}

	## 8. Verify report_clock_interaction (Max Delay Datapath Only, independent bounds, WNS >= 0 post-route)
	set ci_ok [mp1_check_clock_interaction $stage $out $req_ci_pairs $has_eth $gtx_name]

	puts [format "vivado-build: mp1_check_constraints (%s) PASSED (has_eth=%d cpu=%.3fns per=%.3fns ui=%.3fns mp1_bus_skew=%d/%d dbg_hub=%d max_delay_xdc=%d/%d ci_pairs=%d/%d sd_io=%d/%d/%d eth_io=%d/%d Common_17-1548=%d)" \
		$stage $has_eth $cpu_period $per_period $ui_period $cnt_bs_mp1 $exp_bs_mp1 $cnt_bs_dbg $matched_pairs $exp_pairs $ci_ok $exp_pairs $sd_in_cnt $sd_out_cnt $sd_mc_cnt $eth_in_cnt $eth_out_cnt $cnt_1548]
}

proc mp1_check_bus_skew_slack {out} {
	set has_eth    [expr {[llength [get_cells -quiet -hier -filter {NAME =~ *g_eth.u_eth* || NAME =~ u_eth}]] > 0}]
	lassign [_mp1_req_clk_period_by_pin {*u_clk/mmcm_soc/CLKOUT2} "periph_clk"] per_name per_period
	lassign [_mp1_req_clk_period_by_pin {*u_clk/mmcm_soc/CLKOUT1} "cpu_clk"]    cpu_name cpu_period
	set ui_period [_mp1_req_clk_period_by_name "mmcm_clkout0" "ddr4_ui_clk"]
	set gtx_period    0.0
	set eth_rx_period 0.0
	if {$has_eth} {
		lassign [_mp1_req_clk_period_by_pin {*u_clk/mmcm_px_eth/CLKOUT2} "eth_gtx_clk"] gtx_name gtx_period
		set eth_rx_period [_mp1_req_clk_period_by_name "eth_rx_clk" "eth_rx_clk"]
	}

	set bs_specs   [_mp1_canonical_bus_skew_specs $has_eth $cpu_period $per_period $ui_period $gtx_period $eth_rx_period]
	set exp_bs_mp1 [llength $bs_specs]
	set rpt_path   [file join $out bus_skew.rpt]
	set rpt_txt    [report_bus_skew -file $rpt_path -return_string]

	if {[regexp -nocase {\mVIOLATED\M} $rpt_txt]} {
		error "vivado-build: ERROR: report_bus_skew reported VIOLATED constraint(s) (see $rpt_path)"
	}

	array set bs_seen {}
	foreach sp $bs_specs {
		set bs_seen([lindex $sp 0]) 0
	}

	## Parse Section 1 ("1. Bus Skew Report Summary") anchored on table header
	set in_sec1    0
	set found_sec1 0
	set cur_id     ""
	set cur_block  ""
	set total_rows 0
	set dbg_rows   0
	set unk_rows   0
	set min_slack  1e9
	set bad_rows   [list]
	set req_errs   [list]
	set dup_errs   [list]

	foreach line [split $rpt_txt "\n"] {
		if {!$in_sec1 && [regexp {^Id\s+Position\s+From\M} $line]} {
			set in_sec1    1
			set found_sec1 1
			continue
		}
		if {$in_sec1 && [regexp {^2\.\s+Bus Skew Report Per Constraint} $line]} {
			break
		}
		if {!$in_sec1} continue

		if {[regexp {^\s*(\d+)\s+(\d+)\s+(.*)$} $line -> id pos rest]} {
			if {$cur_id ne ""} {
				error "vivado-build: ERROR: report_bus_skew Id=$cur_id missing Slack line before Id=$id (see $rpt_path)"
			}
			set cur_id    $id
			set cur_block $line
		} elseif {$cur_id ne ""} {
			append cur_block "\n" $line
		}

		if {$cur_id ne "" && [regexp {\s+(?:Slow|Fast)\s+([-+]?[0-9]+(?:\.[0-9]+)?)\s+([-+]?[0-9]+(?:\.[0-9]+)?)\s+([-+]?[0-9]+(?:\.[0-9]+)?)\s*$} $line -> req act slack_val]} {
			incr total_rows
			if {$slack_val < $min_slack} {
				set min_slack $slack_val
			}
			if {$slack_val <= 0.0} {
				lappend bad_rows "id=$cur_id slack=${slack_val}ns"
			}
			set m [_mp1_match_bus_skew_spec $cur_block $bs_specs]
			if {$m eq "dbg_hub"} {
				incr dbg_rows
			} elseif {$m eq ""} {
				incr unk_rows
			} else {
				lassign $m key max_bound
				incr bs_seen($key)
				if {$bs_seen($key) > 1} {
					lappend dup_errs "${key}(id=$cur_id)"
				}
				if {$req <= 0.0 || [expr {$req > ($max_bound + 0.001)}]} {
					lappend req_errs "${key}(id=$cur_id req=${req}ns>bound=${max_bound}ns)"
				}
			}
			set cur_id    ""
			set cur_block ""
		}
	}

	if {!$found_sec1} {
		error "vivado-build: ERROR: Section '1. Bus Skew Report Summary' not found in $rpt_path"
	}
	if {$cur_id ne ""} {
		error "vivado-build: ERROR: truncated bus_skew Id=$cur_id block in $rpt_path"
	}
	set mp1_total 0
	set miss_keys [list]
	foreach sp $bs_specs {
		set key [lindex $sp 0]
		if {$bs_seen($key) == 1} {
			incr mp1_total
		} elseif {$bs_seen($key) == 0} {
			lappend miss_keys $key
		}
	}
	if {[llength $miss_keys] > 0 || [llength $dup_errs] > 0 || [llength $req_errs] > 0} {
		error "vivado-build: ERROR: report_bus_skew integrity failed (mp1=$mp1_total/$exp_bs_mp1 missing=[join $miss_keys ,] dup=[join $dup_errs ,] req_err=[join $req_errs ,]) (see $rpt_path)"
	}
	if {$unk_rows != 0} {
		error "vivado-build: ERROR: report_bus_skew found $unk_rows unexpected non-MP1/non-dbg_hub row(s) (see $rpt_path)"
	}
	if {[llength $bad_rows] > 0} {
		error "vivado-build: ERROR: bus_skew slack <= 0.0 ns on [join $bad_rows {, }] (see $rpt_path)"
	}
	puts [format "vivado-build: mp1_check_bus_skew_slack PASSED (mp1=%d/%d dbg_hub=%d total=%d min_slack=%.3f ns > 0)" $mp1_total $exp_bs_mp1 $dbg_rows $total_rows $min_slack]
}
