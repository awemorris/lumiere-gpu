## Moonphaser SoC v1 — Independent Build-Script Constraint & Timing Verification (Vivado Tcl)
## Copyright (C) 2026 Awe Morris
## SPDX-License-Identifier: Zlib
##
## Sourced directly by the Vivado build script (mk/vivado-build.tcl or standalone
## build Tcl) — NOT via read_xdc -unmanaged — so any `error` immediately aborts
## the Vivado build with a non-zero exit code.
##
## Design principle (Strict Independent Invariant Checking):
##   Does NOT duplicate constraint-generation formulas from moonphaser_xcku5p_dyn.tcl.
##   Resolves actual clock periods directly from the design (`get_clocks` /
##   `get_property PERIOD`, aborting immediately if any required clock is missing)
##   and enforces strict hardware invariants:
##     1. GPU/PCIe guard: immediately aborts if ENABLE_GPU=1 or ENABLE_PCIERP=1
##        (extend this script before enabling GPU or PCIe builds).
##     2. Exception count & target guard: exact counts for set_clock_groups (0),
##        set_disable_timing (0), set_multicycle_path (4), and non-dbg_hub
##        set_false_path (28), plus per-target name verification of all 14
##        board/dyn false paths + 14 MIG IP false paths (catching same-count
##        substitution and forbidding any false path on SDIO or unknown targets).
##     3. Gray CDC set_bus_skew: all 27 (ETH=1) or 20 (ETH=0) unique canonical IDs,
##        strict -from/-to direction match (rejects swapped src/dst), 0 duplicates,
##        0 unknown rows (dbg_hub permitted post-route), and STRICT `< period`
##        (`0 < req < min(src_period, dst_period)`, equality `==` is an error!).
##     4. Bounded CDC set_max_delay -datapath_only: all 10 (ETH=1) or 6 (ETH=0)
##        clock pairs (DDR4 `per <-> ui` unconditionally mandatory), 0 duplicates,
##        0 stray set_max_delay outside the expected CDC pairs, STRICT `< bound`
##        (`req >= bound` is an error!) in BOTH write_xdc and report_clock_interaction
##        ("Max Delay Datapath Only", endpoints > 0, and WNS >= 0 post-route).
##     5. SDIO & ETH I/O delays and SDIO multicycle: exact counts, exact values,
##        per-port coverage (`sd_cmd` + `sd_dat[*]`), and `-clock_fall` on SDIO input.
##     6. `get_msg_config -id {Common 17-1548} -count` == 0 (never swallows errors).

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

## Extract the Nth (0-indexed) balanced [get_cells ...] expression from a multi-line block.
proc _mp1_extract_nth_bracket {text nth} {
	set len [string length $text]
	set pos 0
	set found 0
	while {$pos < $len} {
		set idx [string first "\[get_cells" $text $pos]
		if {$idx < 0} {
			return ""
		}
		set p $idx
		set depth 0
		while {$p < $len} {
			set c [string index $text $p]
			if {$c eq "\["} {
				incr depth
			} elseif {$c eq "\]"} {
				incr depth -1
				if {$depth == 0} {
					if {$found == $nth} {
						return [string range $text $idx $p]
					}
					incr found
					set pos [expr {$p + 1}]
					break
				}
			}
			incr p
		}
		if {$depth != 0} {
			return ""
		}
	}
	return ""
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

## Canonical list of MP1 Gray CDC set_bus_skew specs with STRICT upper bounds:
##   {key src_sub dst_sub strict_bound}
## Requirement must satisfy 0.0 < req < strict_bound (strict_bound = min(src_period, dst_period)).
proc _mp1_canonical_bus_skew_specs {has_eth cpu_period per_period ui_period gtx_period eth_rx_period {has_gpu 0} {has_dc 0} {gpu_period 0.0} {pclk_period 0.0}} {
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
	if {$has_gpu} {
		set gpu_bound [_mp1_min2 $gpu_period $per_period]
		foreach ch {aw w b ar r} {
			lappend specs [list "gpu_bar0_${ch}_wr" "g_gpu.u_gpu_bar0_cdc/${ch}/w_gray_reg" "g_gpu.u_gpu_bar0_cdc/${ch}/r_wgray1_reg" $gpu_bound]
			lappend specs [list "gpu_bar0_${ch}_rd" "g_gpu.u_gpu_bar0_cdc/${ch}/r_gray_reg" "g_gpu.u_gpu_bar0_cdc/${ch}/w_rgray1_reg" $gpu_bound]
		}
		foreach ch {aw ar b g_dist.w g_dist.r} {
			lappend specs [list "gpu_mem_${ch}_wr"  "g_gpu.u_gpu_mem_cdc/${ch}/w_gray_reg"  "g_gpu.u_gpu_mem_cdc/${ch}/r_wgray1_reg"  $gpu_bound]
			lappend specs [list "gpu_mem_${ch}_rd"  "g_gpu.u_gpu_mem_cdc/${ch}/r_gray_reg"  "g_gpu.u_gpu_mem_cdc/${ch}/w_rgray1_reg"  $gpu_bound]
		}
		if {$has_dc} {
			set dc_bound [_mp1_min2 $gpu_period $pclk_period]
			lappend specs [list "gpu_dc_px_wr" {g_gpu.u_gpu/g_dc.g_dc_inst[0].dc/pixels/w_gray_reg} {g_gpu.u_gpu/g_dc.g_dc_inst[0].dc/pixels/r_wgray1_reg} $dc_bound]
			lappend specs [list "gpu_dc_px_rd" {g_gpu.u_gpu/g_dc.g_dc_inst[0].dc/pixels/r_gray_reg} {g_gpu.u_gpu/g_dc.g_dc_inst[0].dc/pixels/w_rgray1_reg} $dc_bound]
		}
	}
	return $specs
}

## Match cells containing exact literal substring `sub` without passing bracketed
## indices to Vivado -filter (Vivado 2026.1 treats [0] literally and rejects \[0\]).
proc _mp1_get_cells_by_sub {sub} {
	regsub -all {\[[^\]]*\]} $sub {*} filt_pat
	set cands [get_cells -quiet -hier -filter "NAME =~ *${filt_pat}*"]
	set matched [list]
	foreach c $cands {
		set cn [get_property -quiet NAME $c]
		if {$cn eq ""} { set cn $c }
		if {[string first $sub $cn] >= 0} {
			lappend matched $c
		}
	}
	return $matched
}

## Direction-sensitive match of separate from_text and to_text against canonical specs.
## Returns {key strict_bound} if matched, "dbg_hub" if dbg_hub, or "" if unknown/reversed.
proc _mp1_match_bus_skew_dir {from_text to_text specs} {
	foreach sp $specs {
		lassign $sp key src_sub dst_sub strict_bound
		if {[string first $src_sub $from_text] >= 0 && [string first $dst_sub $to_text] >= 0} {
			return [list $key $strict_bound]
		}
	}
	if {([string match "*BSCANID.u_xsdbm_id*" $from_text] || [string match "*dbg_hub*" $from_text]) &&
	    ([string match "*BSCANID.u_xsdbm_id*" $to_text]   || [string match "*dbg_hub*" $to_text])} {
		return "dbg_hub"
	}
	return ""
}

## Helper: verify that a get_ports expression contains ONLY the exact expected
## port set (no extra ports/cells, no missing ports, no second command).
proc _mp1_exact_ports_match {arg allowed_sets} {
	if {![regexp {^\[get_ports\s+(.+)\]$} [string trim $arg] -> body]} {
		return 0
	}
	## Reject any nested command invocation (e.g., [get_cells ...] or [get_pins ...])
	if {[regexp {\[[a-zA-Z_]} $body]} {
		return 0
	}
	## Normalize braces and whitespace into a sorted list of port tokens
	set norm [string map {"\{" " " "\}" " "} $body]
	set toks [lsort [regexp -all -inline {\S+} $norm]]
	if {[llength $toks] == 0} {
		return 0
	}
	foreach exp $allowed_sets {
		if {$toks eq [lsort $exp]} {
			return 1
		}
	}
	return 0
}

## Helper: verify that a clock option arg is a single [get_clocks ...] matching
## EXACTLY one expected clock (no extra ports/cells/nets, no multi-clock list
## like [get_clocks {gpu_raw cpu_raw}], and no compound `||` pin filter).
proc _mp1_exact_clk_arg {arg tokens} {
	set s [string trim $arg]
	if {![regexp {^\[get_clocks\s+(.+)\]$} $s -> body]} {
		return 0
	}
	if {[regexp {\mget_(?:ports|cells|nets)\M} $body]} {
		return 0
	}
	if {[regexp -- {-of_objects\M} $body]} {
		## Pin-derived form: must contain a single [get_pins ...] with no `||` OR clause
		if {[string first "||" $body] >= 0} {
			return 0
		}
		if {[regexp -all {\[get_pins\M} $body] != 1} {
			return 0
		}
		return [_mp1_arg_matches_clk $s $tokens]
	}
	## Direct clock-name form: strip optional -quiet and braces; must be EXACTLY 1 token
	regsub -all -- {-quiet\M} $body "" body
	set norm [string map {"\{" " " "\}" " "} $body]
	set toks [regexp -all -inline {\S+} $norm]
	if {[llength $toks] != 1} {
		return 0
	}
	set cname [lindex $toks 0]
	foreach tok $tokens {
		if {$tok ne "" && $cname eq $tok} {
			return 1
		}
	}
	return 0
}

## Helper: verify that a [get_cells ...] expression targets ONLY cells matching
## the required substring — accepting either Vivado's preserved `-filter` form
## (`[get_cells -quiet -hier -filter {NAME =~ *<req_sub>* (&& IS_SEQUENTIAL)}]`,
## rejecting `||` OR clauses) or an expanded cell list where every token contains
## `<req_sub>`.
proc _mp1_exact_cells_match {arg req_sub} {
	if {![regexp {^\[get_cells\s+(.+)\]$} [string trim $arg] -> body]} {
		return 0
	}
	if {[regexp {\[[a-zA-Z_]} $body]} {
		return 0
	}
	set fidx [string first "-filter" $body]
	if {$fidx >= 0} {
		set rest [string trim [string range $body [expr {$fidx + 7}] end]]
		if {[string index $rest 0] ne "\{" || [string index $rest end] ne "\}"} {
			return 0
		}
		set fexpr [string trim [string range $rest 1 end-1]]
		if {[string first "||" $fexpr] >= 0} {
			return 0
		}
		if {[regexp {^NAME\s*=~\s*\*([A-Za-z0-9_./\[\]]+)\*(?:\s*&&\s*IS_SEQUENTIAL)?$} $fexpr -> pat]} {
			return [expr {$pat eq $req_sub}]
		}
		return 0
	}
	regsub -all -- {-(?:quiet|hier|hierarchical)\M} $body "" body
	set norm [string map {"\{" " " "\}" " "} $body]
	set toks [regexp -all -inline {\S+} $norm]
	if {[llength $toks] == 0} {
		return 0
	}
	foreach t $toks {
		if {[string first $req_sub $t] < 0} {
			return 0
		}
	}
	return 1
}

## Classify a top-level set_false_path line by EXACT target name & target set.
## Rejects extra targets on the same line, missing targets (e.g. led[0] instead of
## led[*]), -through clauses, or any SDIO reference.
## Returns one of the canonical board/dyn/gpu keys, "FORBIDDEN_SDIO", or "".
proc _mp1_classify_false_path {line has_eth per_toks gpu_toks pclk_toks pclk5_toks gtx_toks {has_gpu 0}} {
	if {[regexp {\m(?:sd_cmd|sd_dat|sd_clk|sd_clk_out|u_sdio)\M} $line]} {
		return "FORBIDDEN_SDIO"
	}
	if {[regexp -- {-through\M} $line]} {
		return ""
	}
	set from_arg [_mp1_extract_opt_arg $line "-from"]
	set to_arg   [_mp1_extract_opt_arg $line "-to"]

	## Reject trailing/extra tokens outside the matched -from / -to options
	set rem $line
	regsub {^\s*set_false_path\s+} $rem "" rem
	if {$from_arg ne ""} {
		set idx [string first "-from" $rem]
		if {$idx < 0} { return "" }
		set end_idx [expr {[string first $from_arg $rem $idx] + [string length $from_arg]}]
		set rem "[string range $rem 0 [expr {$idx - 1}]] [string range $rem $end_idx end]"
	}
	if {$to_arg ne ""} {
		set idx [string first "-to" $rem]
		if {$idx < 0} { return "" }
		set end_idx [expr {[string first $to_arg $rem $idx] + [string length $to_arg]}]
		set rem "[string range $rem 0 [expr {$idx - 1}]] [string range $rem $end_idx end]"
	}
	if {[string trim $rem] ne ""} {
		return ""
	}

	## 6 static board false paths (moonphaser_xcku5p.xdc)
	if {$from_arg ne "" && $to_arg eq "" && [_mp1_exact_ports_match $from_arg [list {cpu_reset}]]} {
		return "board_cpu_reset"
	}
	if {$from_arg eq "" && $to_arg ne "" && [_mp1_exact_ports_match $to_arg [list \
		{led[*]} \
		{led[0] led[1] led[2] led[3] led[4] led[5] led[6] led[7]}]]} {
		return "board_led"
	}
	if {$from_arg eq "" && $to_arg ne "" && [_mp1_exact_ports_match $to_arg [list {fan_pwm}]]} {
		return "board_fan_pwm"
	}
	if {$from_arg eq "" && $to_arg ne "" && [_mp1_exact_ports_match $to_arg [list {uart_tx}]]} {
		return "board_uart_tx"
	}
	if {$from_arg ne "" && $to_arg eq "" && [_mp1_exact_ports_match $from_arg [list {uart_rx}]]} {
		return "board_uart_rx"
	}
	if {$from_arg eq "" && $to_arg ne "" && [_mp1_exact_ports_match $to_arg [list \
		{hdmi_tmds_p[*] hdmi_tmds_n[*] hdmi_tmds_clk_p hdmi_tmds_clk_n hdmi_oe} \
		{hdmi_tmds_p[0] hdmi_tmds_p[1] hdmi_tmds_p[2] hdmi_tmds_n[0] hdmi_tmds_n[1] hdmi_tmds_n[2] hdmi_tmds_clk_p hdmi_tmds_clk_n hdmi_oe}]]} {
		return "board_hdmi"
	}

	## 6 unused GPU/HDMI clock false paths (only when ENABLE_GPU=0; forbidden when ENABLE_GPU=1)
	if {!$has_gpu} {
		if {$to_arg eq "" && [_mp1_exact_clk_arg $from_arg $gpu_toks]} {
			return "unused_gpu_from"
		}
		if {$from_arg eq "" && [_mp1_exact_clk_arg $to_arg $gpu_toks]} {
			return "unused_gpu_to"
		}
		if {[_mp1_exact_clk_arg $from_arg $pclk_toks] && [_mp1_exact_clk_arg $to_arg $per_toks]} {
			return "unused_pclk_to_per"
		}
		if {[_mp1_exact_clk_arg $from_arg $per_toks] && [_mp1_exact_clk_arg $to_arg $pclk_toks]} {
			return "unused_per_to_pclk"
		}
		if {[_mp1_exact_clk_arg $from_arg $pclk5_toks] && [_mp1_exact_clk_arg $to_arg $per_toks]} {
			return "unused_pclk5_to_per"
		}
		if {[_mp1_exact_clk_arg $from_arg $per_toks] && [_mp1_exact_clk_arg $to_arg $pclk5_toks]} {
			return "unused_per_to_pclk5"
		}
	} else {
		## GPU-only reset & diagnostic false paths (only when ENABLE_GPU=1)
		if {$from_arg ne "" && $to_arg eq "" && [_mp1_exact_cells_match $from_arg "st_crst_n_r_reg"]} {
			return "gpu_fp_crst"
		}
		if {$from_arg eq "" && $to_arg ne "" && [_mp1_exact_cells_match $to_arg "diag_pipe_fsm_r_reg"]} {
			return "gpu_fp_diag1"
		}
		if {$from_arg eq "" && $to_arg ne "" && [_mp1_exact_cells_match $to_arg "diag_pfsm_p_reg"]} {
			return "gpu_fp_diag2"
		}
	}

	## 2 ETH port (ENABLE_ETH=1) or unused gtx_clk (ENABLE_ETH=0) false paths
	if {$has_eth} {
		if {$from_arg eq "" && $to_arg ne "" && [_mp1_exact_ports_match $to_arg [list {eth_rst_n}]]} {
			return "eth_rst_n"
		}
		if {$from_arg ne "" && $to_arg eq "" && [_mp1_exact_ports_match $from_arg [list {eth_tx_clk}]]} {
			return "eth_tx_clk"
		}
	} else {
		if {$to_arg eq "" && [_mp1_exact_clk_arg $from_arg $gtx_toks]} {
			return "unused_gtx_from"
		}
		if {$from_arg eq "" && [_mp1_exact_clk_arg $to_arg $gtx_toks]} {
			return "unused_gtx_to"
		}
	}

	return ""
}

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

## Check that a get_ports expression covers sd_cmd AND sd_dat[*] (or all 4 sd_dat[0..3]).
proc _mp1_sdio_ports_complete {line} {
	set has_cmd [regexp {\msd_cmd\M} $line]
	set has_dat_wild [regexp {sd_dat\[\*\]} $line]
	set has_dat_all [expr {[regexp {sd_dat\[0\]} $line] && [regexp {sd_dat\[1\]} $line] &&
	                       [regexp {sd_dat\[2\]} $line] && [regexp {sd_dat\[3\]} $line]}]
	return [expr {$has_cmd && ($has_dat_wild || $has_dat_all)}]
}

## Verify report_clock_interaction table for all expected CDC clock pairs:
##   - Every pair present with Inter-Clock Constraints == "Max Delay Datapath Only"
##   - STRICT 0.0 < req < strict_bound (equality `==` is an error!)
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
		lassign $p src_clk dst_clk strict_bound label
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
		if {$req <= 0.0 || [expr {$req >= $strict_bound}]} {
			lappend errs "clock_interaction pair $label req=${req}ns not strictly < bound ${strict_bound}ns"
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

	## 2. Detect optional blocks; ABORT immediately if PCIe is enabled (checks not yet implemented)
	set has_gpu      [expr {[llength [get_cells -quiet -hier -filter {NAME =~ *g_gpu.u_gpu*}]] > 0}]
	set has_pcierp   [expr {[llength [get_cells -quiet -hier -filter {NAME =~ *g_pcierp.u_pcierp* || NAME =~ *u_pcie_rp*}]] > 0 || [llength [get_ports -quiet pcie_refclk_p]] > 0}]
	if {$has_pcierp} {
		error "vivado-build: ERROR: verify_constraints.tcl does not yet implement PCIe CDC checks (has_pcierp=$has_pcierp); extend verify_constraints.tcl before enabling PCIe"
	}

	set has_eth      [expr {[llength [get_cells -quiet -hier -filter {NAME =~ *g_eth.u_eth* || NAME =~ u_eth}]] > 0}]
	set has_jtag_dbg [expr {[llength [get_pins  -quiet -hier -filter {NAME =~ *u_jtag_dbg/bscan_dbg/TCK}]] > 0}]
	set has_dc_block [expr {$has_gpu && [llength [get_cells -quiet -hier -filter {NAME =~ *g_gpu.u_gpu/g_dc*}]] > 0}]
	set has_dc       [expr {$has_gpu && [llength [_mp1_get_cells_by_sub {g_gpu.u_gpu/g_dc.g_dc_inst[0].dc/pixels}]] > 0}]
	if {$has_dc_block && !$has_dc} {
		error "vivado-build: ERROR: mp1_check_constraints ($stage): display controller (*g_gpu.u_gpu/g_dc*) present but pixel FIFO (g_gpu.u_gpu/g_dc.g_dc_inst\[0\].dc/pixels) not found"
	}
	set has_tmds_sh  [expr {$has_gpu && [llength [get_cells -quiet -hier -filter {NAME =~ *tmds_sh_reg*}]] > 0}]

	lassign [_mp1_req_clk_period_by_pin {*u_clk/mmcm_soc/CLKOUT2} "periph_clk"] per_name per_period
	lassign [_mp1_req_clk_period_by_pin {*u_clk/mmcm_soc/CLKOUT1} "cpu_clk"]    cpu_name cpu_period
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

	set gpu_name    ""
	set gpu_period  0.0
	set pclk_name   ""
	set pclk_period 0.0
	set tck_period  0.0
	if {$has_gpu} {
		lassign [_mp1_req_clk_period_by_pin {*u_clk/mmcm_soc/CLKOUT0}    "gpu_clk"] gpu_name  gpu_period
		lassign [_mp1_req_clk_period_by_pin {*u_clk/mmcm_px_eth/CLKOUT1} "pclk"]    pclk_name pclk_period
		set tck_period [_mp1_req_clk_period_by_name "tck" "tck"]
	} else {
		set gpu_name  [_mp1_clk_name_of_pin {*u_clk/mmcm_soc/CLKOUT0}]
		set pclk_name [_mp1_clk_name_of_pin {*u_clk/mmcm_px_eth/CLKOUT1}]
	}
	set pclk5_name [_mp1_clk_name_of_pin {*u_clk/mmcm_px_eth/CLKOUT3}]

	set per_toks     [list "u_clk/mmcm_soc/CLKOUT2"    $per_name]
	set cpu_toks     [list "u_clk/mmcm_soc/CLKOUT1"    $cpu_name]
	set gpu_toks     [list "u_clk/mmcm_soc/CLKOUT0"    $gpu_name]
	set pclk_toks    [list "u_clk/mmcm_px_eth/CLKOUT1" $pclk_name]
	set gtx_toks     [list "u_clk/mmcm_px_eth/CLKOUT2" $gtx_name]
	set pclk5_toks   [list "u_clk/mmcm_px_eth/CLKOUT3" $pclk5_name]
	set ui_toks      [list "mmcm_clkout0"]
	set tck_toks     [list "tck_dbg"]
	set tck_gpu_toks [list "tck"]
	set eth_rx_toks  [list "eth_rx_clk"]

	## 3. Dump active constraints with write_xdc and inspect them directly
	set xdc_path [file join $out "${stage}_constraints.xdc"]
	write_xdc -force $xdc_path
	set fh [open $xdc_path r]
	set xdc_text [read $fh]
	close $fh
	set xdc_lines [split $xdc_text "\n"]

	## 4. Strict exception count & target-name checks:
	##    set_clock_groups (0), set_disable_timing (0), set_multicycle_path (4 or 6 with GPU TMDS),
	##    and non-dbg_hub set_false_path (28 for GPU=0; 14 MIG + 6 board + 2 ETH/gtx + matched GPU FPs for GPU=1).
	set expected_fp_keys [list \
		board_cpu_reset board_led board_fan_pwm board_uart_tx board_uart_rx board_hdmi]
	if {!$has_gpu} {
		lappend expected_fp_keys \
			unused_gpu_from unused_gpu_to unused_pclk_to_per unused_per_to_pclk \
			unused_pclk5_to_per unused_per_to_pclk5
	} else {
		set n_fp_crst  [llength [get_cells -quiet -hier -filter {NAME =~ *st_crst_n_r_reg*}]]
		set n_fp_diag1 [llength [get_cells -quiet -hier -filter {NAME =~ *diag_pipe_fsm_r_reg* && IS_SEQUENTIAL}]]
		set n_fp_diag2 [llength [get_cells -quiet -hier -filter {NAME =~ *diag_pfsm_p_reg* && IS_SEQUENTIAL}]]
		puts [format "vivado-build: GPU false-path netlist cells (%s): st_crst_n_r=%d diag_pipe_fsm_r=%d diag_pfsm_p=%d" \
			$stage $n_fp_crst $n_fp_diag1 $n_fp_diag2]
		if {$n_fp_crst > 0} {
			lappend expected_fp_keys gpu_fp_crst
		}
		if {$n_fp_diag1 > 0} {
			lappend expected_fp_keys gpu_fp_diag1
		}
		if {$n_fp_diag2 > 0} {
			lappend expected_fp_keys gpu_fp_diag2
		}
	}
	if {$has_eth} {
		lappend expected_fp_keys eth_rst_n eth_tx_clk
	} else {
		lappend expected_fp_keys unused_gtx_from unused_gtx_to
	}
	array set fp_seen {}
	foreach fk $expected_fp_keys {
		set fp_seen($fk) 0
	}

	set cur_inst     ""
	set cnt_cg_all   0
	set cnt_dt_all   0
	set cnt_mc_all   0
	set cnt_fp_non   0
	set cnt_fp_dbg   0
	set cnt_fp_mig   0
	set cnt_fp_unk   0
	set cnt_fp_eth_p 0
	set cnt_fp_gtx   0
	foreach line $xdc_lines {
		if {[regexp {^\s*current_instance\s+-quiet(?:\s|$)} $line]} {
			set cur_inst ""
			continue
		} elseif {[regexp {^\s*current_instance\s+(\S+)} $line -> inst_arg]} {
			set cur_inst [string trim $inst_arg "\{\}\""]
			continue
		} elseif {[regexp {^\s*current_instance\s*$} $line]} {
			set cur_inst ""
			continue
		}

		if {[regexp {^\s*set_clock_groups\M} $line]} {
			incr cnt_cg_all
		} elseif {[regexp {^\s*set_disable_timing\M} $line]} {
			incr cnt_dt_all
			lappend errs "unexpected set_disable_timing (scope='$cur_inst'): [string trim $line]"
		} elseif {[regexp {^\s*set_multicycle_path\M} $line]} {
			incr cnt_mc_all
		} elseif {[regexp {^\s*set_false_path\M} $line]} {
			if {[string match "dbg_hub*" $cur_inst] ||
			    [string match "*BSCANID.u_xsdbm_id*" $line] ||
			    [string match "*SUBCORE_FIFO.*rdfifo_inst*" $line] ||
			    [string match "*SUBCORE_FIFO.*wrfifo_inst*" $line]} {
				incr cnt_fp_dbg
			} else {
				incr cnt_fp_non
				if {[regexp {\m(?:sd_cmd|sd_dat|sd_clk|sd_clk_out|u_sdio)\M} $line]} {
					incr cnt_fp_unk
					lappend errs "forbidden SDIO set_false_path (scope='$cur_inst'): [string trim $line]"
				} elseif {[string match "u_mig/u_ddr4*" $cur_inst]} {
					incr cnt_fp_mig
				} elseif {$cur_inst eq ""} {
					if {[regexp {\m(?:eth_rst_n|eth_tx_clk)\M} $line]} {
						incr cnt_fp_eth_p
					}
					if {[string match "*u_clk/mmcm_px_eth/CLKOUT2*" $line]} {
						incr cnt_fp_gtx
					}
					set fp_cls [_mp1_classify_false_path $line $has_eth $per_toks $gpu_toks $pclk_toks $pclk5_toks $gtx_toks $has_gpu]
					if {$fp_cls eq "FORBIDDEN_SDIO"} {
						incr cnt_fp_unk
						lappend errs "forbidden SDIO set_false_path: [string trim $line]"
					} elseif {$fp_cls eq ""} {
						incr cnt_fp_unk
						lappend errs "unknown/substituted set_false_path target: [string trim $line]"
					} elseif {![info exists fp_seen($fp_cls)]} {
						incr cnt_fp_unk
						lappend errs "unexpected set_false_path '$fp_cls' (netlist cell count 0 or disallowed): [string trim $line]"
					} else {
						incr fp_seen($fp_cls)
						if {$fp_seen($fp_cls) > 1} {
							lappend errs "duplicate set_false_path '$fp_cls' (count=$fp_seen($fp_cls))"
						}
					}
				} else {
					incr cnt_fp_unk
					lappend errs "unexpected scoped set_false_path (scope='$cur_inst'): [string trim $line]"
				}
			}
		}
	}
	if {$cnt_cg_all != 0} {
		lappend errs "unexpected set_clock_groups count=$cnt_cg_all (expected 0)"
	}
	if {$cnt_dt_all != 0} {
		lappend errs "unexpected set_disable_timing count=$cnt_dt_all (expected 0)"
	}
	set exp_mc_all [expr {($has_gpu && $has_tmds_sh) ? 6 : 4}]
	if {$cnt_mc_all != $exp_mc_all} {
		lappend errs "unexpected total set_multicycle_path count=$cnt_mc_all (expected $exp_mc_all)"
	}
	## Non-dbg_hub set_false_path = 14 MIG + expected top-level FPs (28 when GPU=0)
	set exp_fp_non [expr {14 + [llength $expected_fp_keys]}]
	if {$cnt_fp_non != $exp_fp_non} {
		lappend errs "unexpected non-dbg_hub set_false_path count=$cnt_fp_non (expected $exp_fp_non)"
	}
	if {$cnt_fp_mig != 14} {
		lappend errs "unexpected MIG IP set_false_path count=$cnt_fp_mig (expected 14)"
	}
	if {$cnt_fp_unk != 0} {
		lappend errs "unexpected/unknown set_false_path count=$cnt_fp_unk (expected 0)"
	}
	foreach fk $expected_fp_keys {
		if {$fp_seen($fk) == 0} {
			lappend errs "missing expected set_false_path '$fk'"
		}
	}
	if {$stage eq "post_synth" && $cnt_fp_dbg != 0} {
		lappend errs "unexpected dbg_hub set_false_path at post_synth count=$cnt_fp_dbg (expected 0)"
	}
	set exp_fp_eth_p [expr {$has_eth ? 2 : 0}]
	set exp_fp_gtx   [expr {$has_eth ? 0 : 2}]
	if {$cnt_fp_eth_p != $exp_fp_eth_p} {
		lappend errs "ETH port set_false_path count=$cnt_fp_eth_p (expected $exp_fp_eth_p)"
	}
	if {$cnt_fp_gtx != $exp_fp_gtx} {
		lappend errs "unused gtx_clk set_false_path count=$cnt_fp_gtx (expected $exp_fp_gtx)"
	}

	## 5. Verify all unique MP1 Gray set_bus_skew IDs (27 ETH=1/GPU=0, 20 ETH=0/GPU=0, +22 when GPU=1+DC=1),
	##    STRICT -from/-to direction match, netlist cell existence, and STRICT `< period` bound
	set bs_specs [_mp1_canonical_bus_skew_specs $has_eth $cpu_period $per_period $ui_period $gtx_period $eth_rx_period $has_gpu $has_dc $gpu_period $pclk_period]
	if {$has_gpu} {
		foreach sp $bs_specs {
			lassign $sp key src_sub dst_sub _sb
			if {[string match "gpu_*" $key]} {
				set ns [llength [_mp1_get_cells_by_sub $src_sub]]
				set nd [llength [_mp1_get_cells_by_sub $dst_sub]]
				if {$ns == 0 || $nd == 0} {
					lappend errs "GPU bus_skew '$key' netlist hierarchy unmatched (src '$src_sub'=$ns, dst '$dst_sub'=$nd)"
				}
			}
		}
	}
	array set bs_seen {}
	foreach sp $bs_specs {
		set bs_seen([lindex $sp 0]) 0
	}
	set cnt_bs_dbg 0
	set cnt_bs_unk 0
	## write_xdc folds a long cell list with a backslash at the end of each line
	regsub -all {\\\n\s*} $xdc_text { } bs_text
	foreach line [split $bs_text "\n"] {
		if {![regexp {^\s*set_bus_skew\M} $line]} continue
		set from_arg [_mp1_extract_opt_arg $line "-from"]
		set to_arg   [_mp1_extract_opt_arg $line "-to"]
		set m [_mp1_match_bus_skew_dir $from_arg $to_arg $bs_specs]
		if {$m eq "dbg_hub"} {
			incr cnt_bs_dbg
		} elseif {$m eq ""} {
			incr cnt_bs_unk
		} else {
			lassign $m key strict_bound
			incr bs_seen($key)
			if {$bs_seen($key) > 1} {
				lappend errs "duplicate set_bus_skew '$key' (count=$bs_seen($key))"
			}
			if {![regexp {([-+]?[0-9]+(?:\.[0-9]+)?)\s*$} $line -> req_val]} {
				lappend errs "set_bus_skew '$key' missing numeric requirement"
			} elseif {$req_val <= 0.0 || [expr {$req_val >= $strict_bound}]} {
				lappend errs "set_bus_skew '$key' req=${req_val}ns not strictly < clock-period bound ${strict_bound}ns"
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
		lappend errs "unexpected or reversed-direction set_bus_skew count=$cnt_bs_unk (expected 0)"
	}

	## 6. Check set_max_delay -datapath_only directed clock pairs with STRICT `< bound`
	##    AND reject any stray/duplicate set_max_delay outside the expected CDC pairs.
	set per_to_cpu_lim [_mp1_min2 $cpu_period $per_period]
	set per_to_ui_lim  [_mp1_min2 $per_period $ui_period]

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
	if {$has_gpu} {
		set per_to_gpu_lim [_mp1_min2 $per_period $gpu_period]
		set gpu_pclk_lim   [_mp1_min2 $gpu_period $pclk_period]
		set gpu_tck_lim    [_mp1_min2 $gpu_period $tck_period]
		set ui_to_gpu_lim  [_mp1_min2 $ui_period  $gpu_period]
		lappend req_pairs \
			[list $per_toks     $gpu_toks     $per_to_gpu_lim "per->gpu"] \
			[list $gpu_toks     $per_toks     $per_period     "gpu->per"] \
			[list $gpu_toks     $pclk_toks    $gpu_pclk_lim   "gpu->pclk"] \
			[list $pclk_toks    $gpu_toks     $gpu_pclk_lim   "pclk->gpu"] \
			[list $gpu_toks     $tck_gpu_toks $gpu_tck_lim    "gpu->tck"] \
			[list $tck_gpu_toks $gpu_toks     $gpu_tck_lim    "tck->gpu"] \
			[list $ui_toks      $gpu_toks     $ui_to_gpu_lim  "ui->gpu"]
		lappend req_ci_pairs \
			[list $per_name      $gpu_name  $per_to_gpu_lim "per->gpu"] \
			[list $gpu_name      $per_name  $per_period     "gpu->per"] \
			[list $gpu_name      $pclk_name $gpu_pclk_lim   "gpu->pclk"] \
			[list $pclk_name     $gpu_name  $gpu_pclk_lim   "pclk->gpu"] \
			[list $gpu_name      "tck"      $gpu_tck_lim    "gpu->tck"] \
			[list "tck"          $gpu_name  $gpu_tck_lim    "tck->gpu"] \
			[list "mmcm_clkout0" $gpu_name  $ui_to_gpu_lim  "ui->gpu"]
	}

	array set md_seen {}
	foreach p $req_pairs {
		set md_seen([lindex $p 3]) 0
	}
	set cur_inst     ""
	set cnt_md_mig   0
	set cnt_md_dbg   0
	set cnt_md_stray 0
	foreach line $xdc_lines {
		if {[regexp {^\s*current_instance\s+-quiet(?:\s|$)} $line]} {
			set cur_inst ""
			continue
		} elseif {[regexp {^\s*current_instance\s+(\S+)} $line -> inst_arg]} {
			set cur_inst [string trim $inst_arg "\{\}\""]
			continue
		} elseif {[regexp {^\s*current_instance\s*$} $line]} {
			set cur_inst ""
			continue
		}

		if {![regexp {^\s*set_max_delay\M} $line]} continue
		if {![regexp -- {-datapath_only\M} $line]} {
			incr cnt_md_stray
			lappend errs "stray set_max_delay without -datapath_only (scope='$cur_inst'): [string trim $line]"
			continue
		}
		if {[string match "dbg_hub*" $cur_inst] || [string match "*BSCANID.u_xsdbm_id*" $line]} {
			incr cnt_md_dbg
			continue
		}
		if {[string match "u_mig/u_ddr4*" $cur_inst]} {
			incr cnt_md_mig
			continue
		}
		if {$cur_inst ne ""} {
			incr cnt_md_stray
			lappend errs "stray scoped set_max_delay (scope='$cur_inst'): [string trim $line]"
			continue
		}
		set from_arg [_mp1_extract_opt_arg $line "-from"]
		set to_arg   [_mp1_extract_opt_arg $line "-to"]
		set hit 0
		foreach p $req_pairs {
			lassign $p s_toks d_toks strict_bound label
			if {[_mp1_arg_matches_clk $from_arg $s_toks] &&
			    [_mp1_arg_matches_clk $to_arg   $d_toks]} {
				set hit 1
				incr md_seen($label)
				if {$md_seen($label) > 1} {
					lappend errs "duplicate set_max_delay pair $label (count=$md_seen($label))"
				}
				if {![regexp {([-+]?[0-9]+(?:\.[0-9]+)?)\s*$} $line -> got_val]} {
					lappend errs "set_max_delay pair $label missing numeric value"
				} elseif {![string is double -strict $got_val] || $got_val <= 0.0 || [expr {$got_val >= $strict_bound}]} {
					lappend errs "set_max_delay pair $label val=${got_val}ns not strictly < bound ${strict_bound}ns"
				}
				break
			}
		}
		if {!$hit} {
			incr cnt_md_stray
			lappend errs "stray set_max_delay outside expected CDC pairs: [string trim $line]"
		}
	}

	set matched_pairs 0
	foreach p $req_pairs {
		set label [lindex $p 3]
		if {$md_seen($label) == 1} {
			incr matched_pairs
		} elseif {$md_seen($label) == 0} {
			lappend errs "missing set_max_delay -datapath_only pair $label"
		}
	}
	set exp_pairs [llength $req_pairs]
	if {$cnt_md_mig != 23} {
		lappend errs "unexpected MIG IP set_max_delay count=$cnt_md_mig (expected 23)"
	}
	if {$stage eq "post_synth" && $cnt_md_dbg != 0} {
		lappend errs "unexpected dbg_hub set_max_delay at post_synth count=$cnt_md_dbg (expected 0)"
	}
	if {$cnt_md_stray != 0} {
		lappend errs "unexpected stray set_max_delay count=$cnt_md_stray (expected 0)"
	}

	## 7. Verify SDIO & ETH set_input_delay / set_output_delay / set_multicycle_path:
	##    exact counts, exact values, per-port coverage (sd_cmd + sd_dat[*]), and -clock_fall
	set sd_in_max 0; set sd_in_min 0; set sd_in_cnt 0
	set sd_out_max 0; set sd_out_min 0; set sd_out_cnt 0
	set sd_mc_se 0; set sd_mc_he 0; set sd_mc_ss 0; set sd_mc_hs 0; set sd_mc_cnt 0
	set tmds_mc_se 0; set tmds_mc_he 0; set tmds_mc_cnt 0
	set eth_in_max 0; set eth_in_min 0; set eth_in_cnt 0
	set eth_out_max 0; set eth_out_min 0; set eth_out_cnt 0

	foreach line $xdc_lines {
		if {[regexp {^\s*set_input_delay\M} $line]} {
			if {[regexp -- {-clock\s+\{?sd_clk_out\}?\M} $line]} {
				incr sd_in_cnt
				if {![regexp -- {-clock_fall\M} $line]} {
					lappend errs "SDIO set_input_delay missing -clock_fall: [string trim $line]"
				}
				if {![_mp1_sdio_ports_complete $line]} {
					lappend errs "SDIO set_input_delay missing sd_cmd or sd_dat\[*\]: [string trim $line]"
				}
				if {[regexp -- {-max\s+([-+]?[0-9]+(?:\.[0-9]+)?)\M} $line -> v] && [expr {abs($v - 15.000) <= 0.001}]} {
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
				if {![_mp1_sdio_ports_complete $line]} {
					lappend errs "SDIO set_output_delay missing sd_cmd or sd_dat\[*\]: [string trim $line]"
				}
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
			} elseif {[string match "*tmds_sh_reg*" $line]} {
				incr tmds_mc_cnt
				set mc_val ""
				regexp {(\d+)\s*$} $line -> mc_val
				if {[regexp -- {-setup\M} $line] && [regexp -- {-end\M} $line] && $mc_val eq "2"} {
					incr tmds_mc_se
				} elseif {[regexp -- {-hold\M} $line] && [regexp -- {-end\M} $line] && $mc_val eq "1"} {
					incr tmds_mc_he
				} else {
					lappend errs "HDMI TMDS set_multicycle_path value mismatch: [string trim $line]"
				}
			}
		}
	}
	if {$sd_in_cnt != 2 || $sd_in_max != 1 || $sd_in_min != 1} {
		lappend errs "SDIO set_input_delay invalid (cnt=$sd_in_cnt max15=$sd_in_max min0=$sd_in_min; expected 2/1/1)"
	}
	if {$sd_out_cnt != 2 || $sd_out_max != 1 || $sd_out_min != 1} {
		lappend errs "SDIO set_output_delay invalid (cnt=$sd_out_cnt max5=$sd_out_max min-5=$sd_out_min; expected 2/1/1)"
	}
	if {$sd_mc_cnt != 4 || $sd_mc_se != 1 || $sd_mc_he != 1 || $sd_mc_ss != 1 || $sd_mc_hs != 1} {
		lappend errs "SDIO set_multicycle_path invalid (cnt=$sd_mc_cnt se2=$sd_mc_se he1=$sd_mc_he ss2=$sd_mc_ss hs3=$sd_mc_hs; expected 4/1/1/1/1)"
	}
	set exp_tmds_mc [expr {($has_gpu && $has_tmds_sh) ? 2 : 0}]
	set exp_tmds_ea [expr {($has_gpu && $has_tmds_sh) ? 1 : 0}]
	if {$tmds_mc_cnt != $exp_tmds_mc || $tmds_mc_se != $exp_tmds_ea || $tmds_mc_he != $exp_tmds_ea} {
		lappend errs "HDMI TMDS set_multicycle_path invalid (cnt=$tmds_mc_cnt se2=$tmds_mc_se he1=$tmds_mc_he; expected $exp_tmds_mc/$exp_tmds_ea/$exp_tmds_ea)"
	}
	set exp_eth_io [expr {$has_eth ? 2 : 0}]
	set exp_eth_ea [expr {$has_eth ? 1 : 0}]
	if {$eth_in_cnt != $exp_eth_io || $eth_in_max != $exp_eth_ea || $eth_in_min != $exp_eth_ea} {
		lappend errs "ETH set_input_delay invalid (cnt=$eth_in_cnt max5.5=$eth_in_max min0.5=$eth_in_min; expected $exp_eth_io/$exp_eth_ea/$exp_eth_ea)"
	}
	if {$eth_out_cnt != $exp_eth_io || $eth_out_max != $exp_eth_ea || $eth_out_min != $exp_eth_ea} {
		lappend errs "ETH set_output_delay invalid (cnt=$eth_out_cnt max2=$eth_out_max min0=$eth_out_min; expected $exp_eth_io/$exp_eth_ea/$exp_eth_ea)"
	}

	## 8. Verify SDIO, JTAG, and ETH clock presence/absence
	if {[llength [get_clocks -quiet sd_clk_out]] != 1} {
		lappend errs "sd_clk_out clock missing"
	}
	if {$has_jtag_dbg && [llength [get_clocks -quiet tck_dbg]] != 1} {
		lappend errs "tck_dbg clock missing"
	}
	if {$has_gpu && [llength [get_clocks -quiet tck]] != 1} {
		lappend errs "tck clock missing"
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

	## 9. Verify report_clock_interaction (Max Delay Datapath Only, STRICT < bound, WNS >= 0 post-route)
	set ci_ok [mp1_check_clock_interaction $stage $out $req_ci_pairs $has_eth $gtx_name]

	puts [format "vivado-build: mp1_check_constraints (%s) PASSED (has_eth=%d cpu=%.3fns per=%.3fns ui=%.3fns mp1_bus_skew=%d/%d dbg_hub=%d max_delay_xdc=%d/%d+%dmig+%ddbg stray_md=%d ci_pairs=%d/%d fp=%d+%ddbg mc=%d cg=%d dt=%d sd_io=%d/%d/%d eth_io=%d/%d Common_17-1548=%d)" \
		$stage $has_eth $cpu_period $per_period $ui_period $cnt_bs_mp1 $exp_bs_mp1 $cnt_bs_dbg $matched_pairs $exp_pairs $cnt_md_mig $cnt_md_dbg $cnt_md_stray $ci_ok $exp_pairs $cnt_fp_non $cnt_fp_dbg $cnt_mc_all $cnt_cg_all $cnt_dt_all $sd_in_cnt $sd_out_cnt $sd_mc_cnt $eth_in_cnt $eth_out_cnt $cnt_1548]
}

proc mp1_check_bus_skew_slack {out} {
	set has_gpu    [expr {[llength [get_cells -quiet -hier -filter {NAME =~ *g_gpu.u_gpu*}]] > 0}]
	set has_pcierp [expr {[llength [get_cells -quiet -hier -filter {NAME =~ *g_pcierp.u_pcierp* || NAME =~ *u_pcie_rp*}]] > 0 || [llength [get_ports -quiet pcie_refclk_p]] > 0}]
	if {$has_pcierp} {
		error "vivado-build: ERROR: mp1_check_bus_skew_slack does not yet support PCIe (has_pcierp=$has_pcierp)"
	}

	set has_eth      [expr {[llength [get_cells -quiet -hier -filter {NAME =~ *g_eth.u_eth* || NAME =~ u_eth}]] > 0}]
	set has_dc_block [expr {$has_gpu && [llength [get_cells -quiet -hier -filter {NAME =~ *g_gpu.u_gpu/g_dc*}]] > 0}]
	set has_dc       [expr {$has_gpu && [llength [_mp1_get_cells_by_sub {g_gpu.u_gpu/g_dc.g_dc_inst[0].dc/pixels}]] > 0}]
	if {$has_dc_block && !$has_dc} {
		error "vivado-build: ERROR: mp1_check_bus_skew_slack: display controller (*g_gpu.u_gpu/g_dc*) present but pixel FIFO (g_gpu.u_gpu/g_dc.g_dc_inst\[0\].dc/pixels) not found"
	}
	lassign [_mp1_req_clk_period_by_pin {*u_clk/mmcm_soc/CLKOUT2} "periph_clk"] per_name per_period
	lassign [_mp1_req_clk_period_by_pin {*u_clk/mmcm_soc/CLKOUT1} "cpu_clk"]    cpu_name cpu_period
	set ui_period [_mp1_req_clk_period_by_name "mmcm_clkout0" "ddr4_ui_clk"]
	set gtx_period    0.0
	set eth_rx_period 0.0
	if {$has_eth} {
		lassign [_mp1_req_clk_period_by_pin {*u_clk/mmcm_px_eth/CLKOUT2} "eth_gtx_clk"] gtx_name gtx_period
		set eth_rx_period [_mp1_req_clk_period_by_name "eth_rx_clk" "eth_rx_clk"]
	}
	set gpu_period  0.0
	set pclk_period 0.0
	if {$has_gpu} {
		lassign [_mp1_req_clk_period_by_pin {*u_clk/mmcm_soc/CLKOUT0}    "gpu_clk"] _gn gpu_period
		lassign [_mp1_req_clk_period_by_pin {*u_clk/mmcm_px_eth/CLKOUT1} "pclk"]    _pn pclk_period
	}

	set bs_specs   [_mp1_canonical_bus_skew_specs $has_eth $cpu_period $per_period $ui_period $gtx_period $eth_rx_period $has_gpu $has_dc $gpu_period $pclk_period]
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
			set from_col [_mp1_extract_nth_bracket $cur_block 0]
			set to_col   [_mp1_extract_nth_bracket $cur_block 1]
			set m [_mp1_match_bus_skew_dir $from_col $to_col $bs_specs]
			if {$m eq "dbg_hub"} {
				incr dbg_rows
			} elseif {$m eq ""} {
				incr unk_rows
			} else {
				lassign $m key strict_bound
				incr bs_seen($key)
				if {$bs_seen($key) > 1} {
					lappend dup_errs "${key}(id=$cur_id)"
				}
				if {$req <= 0.0 || [expr {$req >= $strict_bound}]} {
					lappend req_errs "${key}(id=$cur_id req=${req}ns>=bound=${strict_bound}ns)"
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
		error "vivado-build: ERROR: report_bus_skew found $unk_rows unexpected or reversed-direction row(s) (see $rpt_path)"
	}
	if {[llength $bad_rows] > 0} {
		error "vivado-build: ERROR: bus_skew slack <= 0.0 ns on [join $bad_rows {, }] (see $rpt_path)"
	}
	puts [format "vivado-build: mp1_check_bus_skew_slack PASSED (mp1=%d/%d dbg_hub=%d total=%d min_slack=%.3f ns > 0)" $mp1_total $exp_bs_mp1 $dbg_rows $total_rows $min_slack]
}

## Verify post-place / post-route IOB SITE and BEL placement of the 5 SDIO input FFs:
##   u_sdio/sd_cmd_in_q_reg and u_sdio/sd_dat_in_q_reg[0..3].
## Aborts with `error` if any FF is missing, replicated, unplaced, placed outside
## `HDIOLOGIC*`, or not packed into a `*.IPFF` BEL.
proc mp1_check_sdio_iob {stage out} {
	set expected_ffs [list \
		[list {sd_cmd_in_q}    {u_sdio/sd_cmd_in_q_reg}] \
		[list {sd_dat_in_q[0]} {u_sdio/sd_dat_in_q_reg[0]}] \
		[list {sd_dat_in_q[1]} {u_sdio/sd_dat_in_q_reg[1]}] \
		[list {sd_dat_in_q[2]} {u_sdio/sd_dat_in_q_reg[2]}] \
		[list {sd_dat_in_q[3]} {u_sdio/sd_dat_in_q_reg[3]}]]

	## Query all candidate sequential cells using bracket-free wildcards (Vivado 2026.1
	## `-filter {NAME =~ ...}` treats `[0]` literally and rejects `\[0\]`), then match
	## exact target cell names in Tcl.
	set all_cand [concat \
		[get_cells -quiet -hier -filter {IS_SEQUENTIAL && NAME =~ *u_sdio/sd_cmd_in_q_reg}] \
		[get_cells -quiet -hier -filter {IS_SEQUENTIAL && NAME =~ *u_sdio/sd_dat_in_q_reg*}]]

	set errs [list]
	set rpt_lines [list "=== SDIO Input FF IOB Placement Check ($stage) ==="]
	set ok_cnt 0

	foreach spec $expected_ffs {
		lassign $spec label suffix
		set slash_suf "/$suffix"
		set slen      [string length $slash_suf]
		set cells [list]
		foreach c $all_cand {
			set cn [get_property -quiet NAME $c]
			if {$cn eq ""} { set cn $c }
			if {$cn eq $suffix || ([string length $cn] >= $slen && [string range $cn end-[expr {$slen - 1}] end] eq $slash_suf)} {
				lappend cells $c
			}
		}
		set n [llength $cells]
		if {$n == 0} {
			lappend errs "$label ($suffix) not found"
			lappend rpt_lines [format "%-16s MISSING (target=%s)" $label $suffix]
			continue
		}
		if {$n != 1} {
			lappend errs "$label ($suffix) matched $n cells (expected 1)"
			lappend rpt_lines [format "%-16s MULTIPLE (%d cells)" $label $n]
			continue
		}
		set cell  [lindex $cells 0]
		set cname [get_property -quiet NAME $cell]
		if {$cname eq ""} {
			set cname $cell
		}
		set ref  [get_property -quiet REF_NAME $cell]
		set iob  [get_property -quiet IOB $cell]
		set site [get_property -quiet SITE $cell]
		set bel  [get_property -quiet BEL $cell]

		set is_hdio_ipff [expr {
			$site ne "" &&
			[string match "HDIOLOGIC*" $site] &&
			[string match "*.IPFF"     $bel]
		}]
		if {!$is_hdio_ipff} {
			lappend errs "$label ($cname) placed at invalid SITE='$site' BEL='$bel' (expected HDIOLOGIC* / *.IPFF)"
			lappend rpt_lines [format "%-16s FAIL  cell=%-32s ref=%-6s IOB=%-5s SITE=%-20s BEL=%s" $label $cname $ref $iob $site $bel]
		} else {
			incr ok_cnt
			lappend rpt_lines [format "%-16s OK    cell=%-32s ref=%-6s IOB=%-5s SITE=%-20s BEL=%s" $label $cname $ref $iob $site $bel]
		}
	}

	if {$out ne ""} {
		set rpt_path [file join $out "${stage}_sdio_iob.rpt"]
		set fh [open $rpt_path w]
		puts $fh [join $rpt_lines "\n"]
		close $fh
	}

	if {[llength $errs] > 0} {
		error "vivado-build: ERROR: mp1_check_sdio_iob ($stage) FAILED: [join $errs {; }]"
	}
	puts [format "vivado-build: mp1_check_sdio_iob (%s) PASSED (%d/5 SDIO input FFs placed in HDIOLOGIC*/*.IPFF)" $stage $ok_cnt]
}
