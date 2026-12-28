# Moonphaser SoC v1 — HamGeek XCKU5P Board Build Definition (xcku5p-ffvb676-2-i)
# Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib
#
# Single board-specific definition file for boards/soc-mp1-xcku5p:
#   - Sourced by mk/vivado-build.tcl during Vivado batch builds.
#   - Defaults VIVADO_OPT_DIRECTIVE to NoBramPowerOpt when unset or empty
#     (overrides VIVADO_STRATEGY; a caller-supplied value is preserved).
#   - Configures place-to-route setup margin on the CPU clock via
#     VIVADO_ROUTE_MARGIN_PS (decimal integer in picoseconds, default 150,
#     range 0..500; 0 disables adding and removing clock uncertainty).
#   - Queried by mk/vivado-build.sh via:
#       tclsh boards/soc-mp1-xcku5p/board.tcl shell-config ROOT TOPDIR TOP
#       tclsh boards/soc-mp1-xcku5p/board.tcl check-log LOGFILE [LOGFILE ...]
#   - Invoked under Vivado to generate board IP via:
#       vivado -mode batch -source boards/soc-mp1-xcku5p/board.tcl -tclargs gen_ip IP_OUT

if {![info exists ::env(VIVADO_OPT_DIRECTIVE)] || $::env(VIVADO_OPT_DIRECTIVE) eq ""} {
	set ::env(VIVADO_OPT_DIRECTIVE) NoBramPowerOpt
}

# The log check needs every message of an ID, not Vivado's first 100.
if {![info exists ::env(VIVADO_MSG_LIMIT)] || $::env(VIVADO_MSG_LIMIT) eq ""} {
	set ::env(VIVADO_MSG_LIMIT) 100000
	catch {set_param messaging.defaultLimit $::env(VIVADO_MSG_LIMIT)}
}

# Fan-out limit and maximum replica count for CPU reset replication.
set ::MP1_RESET_FANOUT_LIMIT 150
set ::MP1_RESET_MAX_REPLICAS 900

# Active state and thresholds for place-to-route setup margin on the CPU clock.
set ::MP1_ROUTE_MARGIN_TOL_NS 0.002
set ::MP1_WNS_MARGIN_MIN_NS 0.150
set ::mp1_route_margin_active 0
set ::mp1_route_margin_ps 0
set ::mp1_route_margin_clk_name ""
set ::mp1_route_margin_s0 ""
set ::mp1_route_margin_h0 ""

proc _mp1_env_or {name default} {
	if {[info exists ::env($name)] && $::env($name) ne ""} {
		return $::env($name)
	}
	return $default
}

proc _mp1_require_int {name val} {
	if {![string is integer -strict $val]} {
		error "soc-mp1-xcku5p/board.tcl: $name must be an integer, got '$val'"
	}
	return $val
}

proc _mp1_get_route_margin_ps {} {
	set raw [_mp1_env_or VIVADO_ROUTE_MARGIN_PS 150]
	if {![regexp {^(0|-?[1-9][0-9]*)$} $raw]} {
		error "soc-mp1-xcku5p/board.tcl: VIVADO_ROUTE_MARGIN_PS must be a decimal integer without leading zeros, got '$raw'"
	}
	set val [scan $raw %d]
	if {$val < 0 || $val > 500} {
		error "soc-mp1-xcku5p/board.tcl: VIVADO_ROUTE_MARGIN_PS must be in 0..500, got '$raw'"
	}
	return $val
}

proc _mp1_rtl_files {dir} {
	set files [glob -nocomplain -directory $dir *.v]
	foreach sub [glob -nocomplain -type d -directory $dir *] {
		set files [concat $files [_mp1_rtl_files $sub]]
	}
	return [lsort $files]
}

# Resolve build parameters.
# Default build configuration targets Bitstream #1:
#   ENABLE_GPU=0, ENABLE_PCIERP=0, ENABLE_ETH=1, ENABLE_JTAG_DEBUG=1,
#   CPU_DIVIDE=6 (200 MHz), GPU_DIVIDE=4 (300 MHz), PER_DIVIDE=12 (100 MHz), MP1_NO_PCIERP_PORTS=1.
# All parameters can be overridden via environment variables of the same name.
proc board_get_params {} {
	set enable_gpu        [_mp1_require_int ENABLE_GPU        [_mp1_env_or ENABLE_GPU 0]]
	set enable_pcierp     [_mp1_require_int ENABLE_PCIERP     [_mp1_env_or ENABLE_PCIERP 0]]
	set enable_eth        [_mp1_require_int ENABLE_ETH        [_mp1_env_or ENABLE_ETH 1]]
	set enable_jtag_debug [_mp1_require_int ENABLE_JTAG_DEBUG [_mp1_env_or ENABLE_JTAG_DEBUG 1]]
	set cpu_divide        [_mp1_require_int CPU_DIVIDE        [_mp1_env_or CPU_DIVIDE 6]]
	set gpu_divide        [_mp1_require_int GPU_DIVIDE        [_mp1_env_or GPU_DIVIDE 4]]
	set per_divide        [_mp1_require_int PER_DIVIDE        [_mp1_env_or PER_DIVIDE 12]]
	set default_no_pcie_ports [expr {$enable_pcierp == 0 ? 1 : 0}]
	set no_pcierp_ports   [_mp1_require_int MP1_NO_PCIERP_PORTS [_mp1_env_or MP1_NO_PCIERP_PORTS $default_no_pcie_ports]]
	set reset_replicate   [_mp1_require_int VIVADO_RESET_REPLICATE [_mp1_env_or VIVADO_RESET_REPLICATE 1]]
	set route_margin_ps   [_mp1_get_route_margin_ps]
	return [dict create \
		ENABLE_GPU             $enable_gpu \
		ENABLE_PCIERP          $enable_pcierp \
		ENABLE_ETH             $enable_eth \
		ENABLE_JTAG_DEBUG      $enable_jtag_debug \
		CPU_DIVIDE             $cpu_divide \
		GPU_DIVIDE             $gpu_divide \
		PER_DIVIDE             $per_divide \
		MP1_NO_PCIERP_PORTS    $no_pcierp_ports \
		VIVADO_RESET_REPLICATE $reset_replicate \
		VIVADO_ROUTE_MARGIN_PS $route_margin_ps]
}

proc _mp1_gpu_rtl_dir {} {
	return [file join rtl gpu atg3-ultrascale+]
}

proc board_rtl_files {root topdir top} {
	set params [board_get_params]
	set gpu_dir    [file join $root [_mp1_gpu_rtl_dir]]
	set mpu_dir    [file join $root rtl soc mp1 mpu mpu-ultrascale+]
	set lib_dir    [file join $gpu_dir lib]
	set periph_dir [file join $root rtl soc mp1]

	set board_srcs [list \
		[file join $topdir lib moonphaser_clk.v] \
		[file join $topdir lib moonphaser_mig.v] \
		[file join $topdir lib moonphaser_jtag.v] \
		[file join $topdir lib moonphaser_jtag_dbg.v] \
		[file join $topdir $top.v]]

	set periph_srcs [list \
		[file join $periph_dir sdio mp_sdio_crc.v] \
		[file join $periph_dir sdio mp_sdio.v] \
		[file join $periph_dir eth mp_eth_crc32.v] \
		[file join $periph_dir eth mp_eth_mdio.v] \
		[file join $periph_dir eth mp_eth_dma.v] \
		[file join $periph_dir eth mp_eth_gmii.v] \
		[file join $periph_dir uart mp_uart16550.v] \
		[file join $periph_dir sysregs mp_sysregs.v] \
		[file join $periph_dir sysregs mp_ddr_err_rec.v] \
		[file join $periph_dir sysregs mp_fan_pwm_out.v] \
		[file join $periph_dir bootrom mp_bootrom.v] \
		[file join $periph_dir bootrom mp_ocm.v] \
		[file join $periph_dir axi mp_soc_xbar.v] \
		[file join $periph_dir jtag mp_jtag_debug.v] \
		[file join $periph_dir jtag mp_jtag_ddr_mux.v]]

	set all_rtl [concat \
		$board_srcs \
		$periph_srcs \
		[list [file join $root rtl soc mp1 mpu sukuna_top.v]] \
		[_mp1_rtl_files $mpu_dir] \
		[_mp1_rtl_files $lib_dir] \
		[list [file join $root boards bsp generic am_jtag_regs.v]]]

	if {[dict get $params ENABLE_GPU] != 0} {
		foreach f [_mp1_rtl_files $gpu_dir] {
			if {[string match [file join $lib_dir *] $f]} continue
			lappend all_rtl $f
		}
	}
	if {[dict get $params ENABLE_PCIERP] != 0} {
		set pcierp_srcs [list \
			[file join $periph_dir pcierp mp_pcie_rp_csr.v] \
			[file join $periph_dir pcierp mp_pcie_rp_ecam.v] \
			[file join $periph_dir pcierp mp_pcie_rp_out_mmio.v] \
			[file join $periph_dir pcierp mp_pcie_rp_rq_arb.v] \
			[file join $periph_dir pcierp mp_pcie_rp_rc_demux.v] \
			[file join $periph_dir pcierp mp_pcie_rp_inb_dma.v] \
			[file join $periph_dir pcierp mp_pcie_rp_core.v] \
			[file join $periph_dir pcierp mp_pcie_rp_xcku5p.v]]
		set all_rtl [concat $all_rtl $pcierp_srcs]
	}
	return $all_rtl
}

proc board_load_order {} {
	return "ip_before_xdc"
}

proc board_ip_files {root topdir out ipdir} {
	if {$ipdir eq ""} {
		error "vivado-build: ERROR: DDR4 IP directory is not set"
	}
	set ddr4_xci [file join $ipdir atg_xcku5p_ddr4 atg_xcku5p_ddr4.xci]
	if {![file exists $ddr4_xci]} {
		error "vivado-build: ERROR: DDR4 IP not found: $ddr4_xci"
	}
	return [list $ddr4_xci]
}

proc board_xdc_files {root topdir top} {
	set managed   [list [file join $topdir moonphaser_xcku5p.xdc]]
	set unmanaged [list [file join $topdir moonphaser_xcku5p_dyn.tcl]]
	return [list $managed $unmanaged]
}

proc board_include_dirs {root topdir} {
	return [list \
		[file join $root include] \
		[file join $root [_mp1_gpu_rtl_dir] rop] \
		[file join $root rtl soc mp1 mpu mpu-ultrascale+ include]]
}

proc board_synth_extra_args {root topdir top part} {
	set params [board_get_params]
	set args [list]
	if {[dict get $params MP1_NO_PCIERP_PORTS] != 0} {
		lappend args -verilog_define MP1_NO_PCIERP_PORTS
	}
	foreach k {ENABLE_GPU ENABLE_PCIERP ENABLE_ETH ENABLE_JTAG_DEBUG CPU_DIVIDE GPU_DIVIDE PER_DIVIDE} {
		lappend args -generic "${k}=[dict get $params $k]"
	}
	return $args
}

proc _mp1_read_gpu_config {root} {
	set cfg [dict create]
	set vh [file join $root include atg_config.vh]
	if {![file exists $vh]} {
		error "vivado-build: ERROR: include/atg_config.vh is missing: run \"make include/atg_config.vh CFG=<name>\" at the top of the repository, <name> being a configuration of config/"
	}
	set fh [open $vh r]
	set text [read $fh]
	close $fh
	foreach {key defname} {
		NSU              CFG_NSU
		HAS_VF           CFG_HAS_VF
		HAS_RX           CFG_HAS_RX
		HAS_TU           CFG_HAS_TU
		HAS_ROP          CFG_HAS_ROP
		HAS_BLT          CFG_HAS_BLT
		HAS_DISP         CFG_HAS_DISP
		CP_USE_RV32_CORE CFG_CP_USE_RV32_CORE
	} {
		if {[regexp -line "^\\s*`define\\s+${defname}\\s+(\[0-9\]+)" $text -> val]} {
			dict set cfg $key [expr {$val + 0}]
		} else {
			error "vivado-build: ERROR: include/atg_config.vh does not define $defname"
		}
	}
	return $cfg
}

proc board_prepare_init_files {root topdir out} {
	set bootrom [file join $out bootrom.hex]
	if {![file exists $bootrom] || [file size $bootrom] == 0} {
		error "vivado-build: ERROR: missing or empty bootrom.hex in $out"
	}
	set params [board_get_params]
	if {[dict get $params ENABLE_GPU] != 0} {
		if {[llength [info commands set_msg_config]] > 0} {
			foreach mid {{Synth 8-6014} {Synth 8-3332} {Synth 8-3333} {Synth 8-3886} {Synth 8-3848}} {
				set_msg_config -id $mid -limit 100000
			}
		}
		set gcfg [_mp1_read_gpu_config $root]
		if {[dict get $gcfg CP_USE_RV32_CORE] != 0} {
			vivado_copy_cp_images $root [_mp1_gpu_rtl_dir] $out
		} else {
			puts "vivado-build: skipping CP firmware images (CFG_CP_USE_RV32_CORE=0)"
		}
	}
}

proc board_print_log_header {root topdir top part rtl_count} {
	set params [board_get_params]
	set git_sha     [_mp1_env_or VIVADO_META_GIT_SHA "unknown"]
	set git_status  [_mp1_env_or VIVADO_META_GIT_STATUS "unknown"]
	set bootrom_sha [_mp1_env_or VIVADO_META_INIT_SHA256 "none"]
	set ip_sha      [_mp1_env_or VIVADO_META_IP_SHA256 "none"]

	puts "vivado-build: header board=soc-mp1-xcku5p top=$top part=$part"
	puts [format "vivado-build: header params ENABLE_GPU=%d ENABLE_PCIERP=%d ENABLE_ETH=%d ENABLE_JTAG_DEBUG=%d CPU_DIVIDE=%d GPU_DIVIDE=%d PER_DIVIDE=%d MP1_NO_PCIERP_PORTS=%d VIVADO_RESET_REPLICATE=%d VIVADO_ROUTE_MARGIN_PS=%d" \
		[dict get $params ENABLE_GPU] \
		[dict get $params ENABLE_PCIERP] \
		[dict get $params ENABLE_ETH] \
		[dict get $params ENABLE_JTAG_DEBUG] \
		[dict get $params CPU_DIVIDE] \
		[dict get $params GPU_DIVIDE] \
		[dict get $params PER_DIVIDE] \
		[dict get $params MP1_NO_PCIERP_PORTS] \
		[dict get $params VIVADO_RESET_REPLICATE] \
		[dict get $params VIVADO_ROUTE_MARGIN_PS]]
	if {[dict get $params ENABLE_GPU] != 0} {
		set gcfg [_mp1_read_gpu_config $root]
		puts [format "vivado-build: header gpu_units NSU=%d HAS_VF=%d HAS_RX=%d HAS_TU=%d HAS_ROP=%d HAS_BLT=%d HAS_DISP=%d CP_USE_RV32_CORE=%d" \
			[dict get $gcfg NSU] \
			[dict get $gcfg HAS_VF] \
			[dict get $gcfg HAS_RX] \
			[dict get $gcfg HAS_TU] \
			[dict get $gcfg HAS_ROP] \
			[dict get $gcfg HAS_BLT] \
			[dict get $gcfg HAS_DISP] \
			[dict get $gcfg CP_USE_RV32_CORE]]
	}
	puts "vivado-build: header git_sha=$git_sha git_status=$git_status"
	puts "vivado-build: header rtl_file_count=$rtl_count"
	puts "vivado-build: header bootrom_sha256=$bootrom_sha"
	puts "vivado-build: header ip_sha256=$ip_sha"
}

# Exact-match allowlist for strict log checking.
# Each entry is a 3-element list: {SEVERITY MESSAGE_ID FULL_MESSAGE_TEXT}
# where SEVERITY is "ERROR" or "CRITICAL WARNING", MESSAGE_ID is the bracketed
# Vivado ID (e.g. "Vivado 12-13650"), and FULL_MESSAGE_TEXT is the exact full
# log line. Never allowlist by message ID alone or by count.
# Every entry must be accompanied by an explicit harmlessness justification.
proc board_log_allowlist {} {
	return [list]
}

proc board_log_line_allowed {line allowlist} {
	if {![regexp {^(ERROR|CRITICAL WARNING): (?:\[([^\]]+)\] )?(.*)$} $line -> sev msg_id _rest]} {
		return 1
	}
	if {$msg_id eq ""} {
		return 0
	}
	foreach entry $allowlist {
		lassign $entry a_sev a_id a_full
		if {$sev eq $a_sev && $msg_id eq $a_id && $line eq $a_full} {
			return 1
		}
	}
	return 0
}

# Named allowlist for removed/constant-propagated/merged sequential elements
# and undriven nets in GPU CP core, CP memory, and ROP
# (Synth 8-3332, 8-3333, 8-3886, 8-6014, 8-3848).
# Each entry is a 4-element list: {MSG_ID SCOPE REG_NAME REASON}
#   MSG_ID   : "Synth 8-6014", "Synth 8-3332", "Synth 8-3333", "Synth 8-3886", or "Synth 8-3848"
#   SCOPE    : exact file basename for Synth 8-6014 (e.g. "atg_rop_blend.v"),
#              module name for Synth 8-3848/8-3332 (e.g. "atg_rop_wb"),
#              or "cp_core" / "cp_mem" / "rop" for Synth 8-3333/8-3886
#   REG_NAME : exact register/instance name (numeric indices normalized as [*])
#   REASON   : one-line justification of why removing/merging this register is safe
# Never allowlist by message ID alone or by count.
proc board_synth_reg_allowlist {} {
	set entries [list]
	# atg_cpu_core.v (13 named entries)
	lappend entries [list {Synth 8-6014} {atg_cpu_core.v} {alu_b_sel_imm_e_reg} {KU fanout-replicated scalar original in atg_cpu_core (duplicate regs drive loads)}]
	lappend entries [list {Synth 8-6014} {atg_cpu_core.v} {d_skid_v_reg} {KU fanout-replicated scalar original in atg_cpu_core (duplicate regs drive loads)}]
	lappend entries [list {Synth 8-6014} {atg_cpu_core.v} {d_vld_reg} {KU fanout-replicated scalar original in atg_cpu_core (duplicate regs drive loads)}]
	lappend entries [list {Synth 8-6014} {atg_cpu_core.v} {ea_r_reg} {KU fanout-replicated scalar original in atg_cpu_core (duplicate regs drive loads)}]
	lappend entries [list {Synth 8-6014} {atg_cpu_core.v} {f2_hold_v_reg} {KU fanout-replicated scalar original in atg_cpu_core (duplicate regs drive loads)}]
	lappend entries [list {Synth 8-6014} {atg_cpu_core.v} {f2_vld_reg} {KU fanout-replicated scalar original in atg_cpu_core (duplicate regs drive loads)}]
	lappend entries [list {Synth 8-6014} {atg_cpu_core.v} {has_rd_e_reg} {KU fanout-replicated scalar original in atg_cpu_core (duplicate regs drive loads)}]
	lappend entries [list {Synth 8-6014} {atg_cpu_core.v} {is_alu_wb_reg} {KU fanout-replicated scalar original in atg_cpu_core (duplicate regs drive loads)}]
	lappend entries [list {Synth 8-6014} {atg_cpu_core.v} {is_wfi_ctl_reg} {KU fanout-replicated scalar original in atg_cpu_core (duplicate regs drive loads)}]
	lappend entries [list {Synth 8-6014} {atg_cpu_core.v} {legal_ab_e_reg} {KU fanout-replicated scalar original in atg_cpu_core (duplicate regs drive loads)}]
	lappend entries [list {Synth 8-6014} {atg_cpu_core.v} {legal_cs_e_reg} {KU fanout-replicated scalar original in atg_cpu_core (duplicate regs drive loads)}]
	lappend entries [list {Synth 8-6014} {atg_cpu_core.v} {w_wen_hi_reg} {KU fanout-replicated scalar original in atg_cpu_core (duplicate regs drive loads)}]
	lappend entries [list {Synth 8-6014} {atg_cpu_core.v} {w_wen_lo_reg} {KU fanout-replicated scalar original in atg_cpu_core (duplicate regs drive loads)}]
	# atg_rop_blend.v (40 named entries)
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {fmt0_reg} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {fmts_reg} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {g_pipe11.bl_en1_vec_m_reg[*]} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {g_pipe11.fmt0_fcode_reg} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {g_pipe11.fmt2_arr_reg[*]} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {g_pipe11.fmts_fcode_reg[*]} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {g_pipe11.g_l3[*].g_c3[*].op_inv_p_s4_hi0_reg} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {g_pipe11.g_l3[*].g_c3[*].op_inv_q_s4_hi0_reg} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {g_pipe11.g_l3[*].g_c3[*].op_nosub_s4_reg} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {g_pipe11.g_l3[*].g_c3[*].op_sub_s4_reg} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {g_pipe11.g_l3[*].g_c3[*].use_dq_nosub_s4_reg} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {g_pipe11.g_l3[*].g_c3[*].use_dq_sub_s4_reg} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {g_pipe11.op1_vec_m_reg[*]} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {g_pipe11.op_cur_reg} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {g_pipe11.op_dq2_reg[*][*]} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {g_pipe11.op_inv_p2_reg[*][*]} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {g_pipe11.op_inv_q2_reg[*][*]} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {g_pipe11.op_sub2_reg[*][*]} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {g_pipe11.use_dq_en2_reg[*][*]} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {g_pipe11.wm1_m_reg[*]} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {kcf3_k_r_reg} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {st_wdata_r_reg[*]} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {w_bls03_rt_r_reg[*]} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {w_bls47_r_reg} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {w_bls47_rt_r_reg[*]} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {w_fcode0_r_reg} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {w_fcode1a_r_reg} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {w_fcode1b_r_reg} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {w_fcode2a_r_reg} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {w_fcode2b_r_reg} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {w_fmt0_r_reg} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {w_fmts_r_reg} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {w_kcf3_r_reg} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {w_lop_bc_r_reg} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {w_lop_reg_r_reg} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {w_ropc0_r_reg} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {w_ropc1_r_reg} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {w_wm1_r_reg} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {w_wm_hi_r_reg} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_blend.v} {w_wm_r_reg} {unused blend/MRT/logicop pipeline reg pruned under gfx-min (FBLEND=0, MRT=1, LOGICOP=0)}]
	# atg_rop_ds.v (32 named entries)
	lappend entries [list {Synth 8-6014} {atg_rop_ds.v} {d_valid_sm_rep_reg} {unused depth/stencil/layer/fanout-replica reg pruned under gfx-min (MSAA=0, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_ds.v} {ds_layer_stride_reg} {unused depth/stencil/layer/fanout-replica reg pruned under gfx-min (MSAA=0, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_ds.v} {e_bo_rep_reg[*]} {unused depth/stencil/layer/fanout-replica reg pruned under gfx-min (MSAA=0, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_ds.v} {r_layer_cur_reg} {unused depth/stencil/layer/fanout-replica reg pruned under gfx-min (MSAA=0, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_ds.v} {r_mask_sb_b_reg} {unused depth/stencil/layer/fanout-replica reg pruned under gfx-min (MSAA=0, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_ds.v} {r_mask_sb_reg} {unused depth/stencil/layer/fanout-replica reg pruned under gfx-min (MSAA=0, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_ds.v} {r_row_nz_rep_reg[*]} {unused depth/stencil/layer/fanout-replica reg pruned under gfx-min (MSAA=0, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_ds.v} {row_base0_rb1_reg} {unused depth/stencil/layer/fanout-replica reg pruned under gfx-min (MSAA=0, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_ds.v} {st_rep_reg[*]} {unused depth/stencil/layer/fanout-replica reg pruned under gfx-min (MSAA=0, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_ds.v} {test_bo_rep_reg[*]} {unused depth/stencil/layer/fanout-replica reg pruned under gfx-min (MSAA=0, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_ds.v} {test_mask_pm_reg} {unused depth/stencil/layer/fanout-replica reg pruned under gfx-min (MSAA=0, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_ds.v} {test_pass_rep_reg} {unused depth/stencil/layer/fanout-replica reg pruned under gfx-min (MSAA=0, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_ds.v} {test_sb3_a_reg} {unused depth/stencil/layer/fanout-replica reg pruned under gfx-min (MSAA=0, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_ds.v} {test_sb3_b_reg} {unused depth/stencil/layer/fanout-replica reg pruned under gfx-min (MSAA=0, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_ds.v} {test_sb3_c_reg} {unused depth/stencil/layer/fanout-replica reg pruned under gfx-min (MSAA=0, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_ds.v} {test_sb3_d_reg} {unused depth/stencil/layer/fanout-replica reg pruned under gfx-min (MSAA=0, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_ds.v} {test_sb_a2_reg} {unused depth/stencil/layer/fanout-replica reg pruned under gfx-min (MSAA=0, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_ds.v} {test_sb_a_reg} {unused depth/stencil/layer/fanout-replica reg pruned under gfx-min (MSAA=0, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_ds.v} {test_sb_b2_reg} {unused depth/stencil/layer/fanout-replica reg pruned under gfx-min (MSAA=0, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_ds.v} {test_sb_b_reg} {unused depth/stencil/layer/fanout-replica reg pruned under gfx-min (MSAA=0, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_ds.v} {test_sb_c2_reg} {unused depth/stencil/layer/fanout-replica reg pruned under gfx-min (MSAA=0, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_ds.v} {test_sb_c_reg} {unused depth/stencil/layer/fanout-replica reg pruned under gfx-min (MSAA=0, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_ds.v} {test_sb_d2_reg} {unused depth/stencil/layer/fanout-replica reg pruned under gfx-min (MSAA=0, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_ds.v} {test_sb_d_reg} {unused depth/stencil/layer/fanout-replica reg pruned under gfx-min (MSAA=0, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_ds.v} {test_ssign_rep_reg} {unused depth/stencil/layer/fanout-replica reg pruned under gfx-min (MSAA=0, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_ds.v} {test_stored_k_reg} {unused depth/stencil/layer/fanout-replica reg pruned under gfx-min (MSAA=0, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_ds.v} {test_wbe_rep_reg[*]} {unused depth/stencil/layer/fanout-replica reg pruned under gfx-min (MSAA=0, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_ds.v} {test_wword_rep_reg[*]} {unused depth/stencil/layer/fanout-replica reg pruned under gfx-min (MSAA=0, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_ds.v} {test_zl_k_reg} {unused depth/stencil/layer/fanout-replica reg pruned under gfx-min (MSAA=0, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_ds.v} {test_zl_p_reg} {unused depth/stencil/layer/fanout-replica reg pruned under gfx-min (MSAA=0, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_ds.v} {test_zsign_rep_reg} {unused depth/stencil/layer/fanout-replica reg pruned under gfx-min (MSAA=0, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_ds.v} {wr_any_rep_reg} {unused depth/stencil/layer/fanout-replica reg pruned under gfx-min (MSAA=0, MAX_FB_LAYERS=1)}]
	# atg_rop_fadd.v (25 named entries)
	lappend entries [list {Synth 8-6014} {atg_rop_fadd.v} {r_d1_coarse_oh_a_reg} {unused FP blend adder pipeline reg pruned under gfx-min (FBLEND=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_fadd.v} {r_d1_coarse_oh_b_reg} {unused FP blend adder pipeline reg pruned under gfx-min (FBLEND=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_fadd.v} {r_d1_e0_rep_reg} {unused FP blend adder pipeline reg pruned under gfx-min (FBLEND=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_fadd.v} {r_d1_lo_dba_a_reg} {unused FP blend adder pipeline reg pruned under gfx-min (FBLEND=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_fadd.v} {r_d1_lo_dba_b_reg} {unused FP blend adder pipeline reg pruned under gfx-min (FBLEND=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_fadd.v} {r_d1_lo_oh_a_reg} {unused FP blend adder pipeline reg pruned under gfx-min (FBLEND=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_fadd.v} {r_d1_lo_oh_b_reg} {unused FP blend adder pipeline reg pruned under gfx-min (FBLEND=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_fadd.v} {r_d1_mid_dba_a_reg} {unused FP blend adder pipeline reg pruned under gfx-min (FBLEND=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_fadd.v} {r_d1_mid_dba_b_reg} {unused FP blend adder pipeline reg pruned under gfx-min (FBLEND=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_fadd.v} {r_d1_mid_oh_a_reg} {unused FP blend adder pipeline reg pruned under gfx-min (FBLEND=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_fadd.v} {r_d1_mid_oh_b_reg} {unused FP blend adder pipeline reg pruned under gfx-min (FBLEND=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_fadd.v} {r_ealtb_lo_a_reg} {unused FP blend adder pipeline reg pruned under gfx-min (FBLEND=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_fadd.v} {r_ealtb_lo_b_reg} {unused FP blend adder pipeline reg pruned under gfx-min (FBLEND=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_fadd.v} {r_ealtb_mid_a_reg} {unused FP blend adder pipeline reg pruned under gfx-min (FBLEND=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_fadd.v} {r_ealtb_mid_b_reg} {unused FP blend adder pipeline reg pruned under gfx-min (FBLEND=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_fadd.v} {r_ex2_0_3_reg} {unused FP blend adder pipeline reg pruned under gfx-min (FBLEND=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_fadd.v} {r_sub1_e_reg} {unused FP blend adder pipeline reg pruned under gfx-min (FBLEND=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_fadd.v} {r_sub2_b_reg} {unused FP blend adder pipeline reg pruned under gfx-min (FBLEND=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_fadd.v} {r_sub2_c_reg} {unused FP blend adder pipeline reg pruned under gfx-min (FBLEND=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_fadd.v} {r_sub2_ci0_reg} {unused FP blend adder pipeline reg pruned under gfx-min (FBLEND=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_fadd.v} {r_sub2_ci1a_reg} {unused FP blend adder pipeline reg pruned under gfx-min (FBLEND=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_fadd.v} {r_sub2_ci1b_reg} {unused FP blend adder pipeline reg pruned under gfx-min (FBLEND=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_fadd.v} {r_sub2_ci2a_reg} {unused FP blend adder pipeline reg pruned under gfx-min (FBLEND=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_fadd.v} {r_sub2_ci2b_reg} {unused FP blend adder pipeline reg pruned under gfx-min (FBLEND=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_fadd.v} {r_sub2_ci3_reg} {unused FP blend adder pipeline reg pruned under gfx-min (FBLEND=0)}]
	# atg_rop_hazard.v (3 named entries)
	lappend entries [list {Synth 8-6014} {atg_rop_hazard.v} {g_ent[*].valid_s1_reg} {unused hazard-tracker/replica reg pruned under gfx-min (MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_hazard.v} {g_ent[*].valid_s2_reg} {unused hazard-tracker/replica reg pruned under gfx-min (MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_hazard.v} {r_vhit_a_n_rep_reg} {unused hazard-tracker/replica reg pruned under gfx-min (MRT=1)}]
	# atg_rop_ms.v (2 named entries)
	lappend entries [list {Synth 8-6014} {atg_rop_ms.v} {a2one_rep_reg} {unused MSAA sample-mask replica reg pruned under gfx-min (MSAA=0)}]
	lappend entries [list {Synth 8-6014} {atg_rop_ms.v} {dc1_rep_reg} {unused MSAA sample-mask replica reg pruned under gfx-min (MSAA=0)}]
	# atg_rop_wb.v (19 named entries)
	lappend entries [list {Synth 8-6014} {atg_rop_wb.v} {cached_drop_reg} {unused multi-RT/layer writeback state reg pruned under gfx-min (MRT=1, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wb.v} {cached_multi_reg} {unused multi-RT/layer writeback state reg pruned under gfx-min (MRT=1, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wb.v} {cached_np_reg} {unused multi-RT/layer writeback state reg pruned under gfx-min (MRT=1, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wb.v} {cached_path_reg} {unused multi-RT/layer writeback state reg pruned under gfx-min (MRT=1, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wb.v} {cached_read_reg} {unused multi-RT/layer writeback state reg pruned under gfx-min (MRT=1, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wb.v} {cached_row_base0_reg} {unused multi-RT/layer writeback state reg pruned under gfx-min (MRT=1, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wb.v} {cached_row_base1_reg} {unused multi-RT/layer writeback state reg pruned under gfx-min (MRT=1, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wb.v} {cached_xsh_reg} {unused multi-RT/layer writeback state reg pruned under gfx-min (MRT=1, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wb.v} {commit_v_rep_reg} {unused multi-RT/layer writeback state reg pruned under gfx-min (MRT=1, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wb.v} {is_idle_rt_reg} {unused multi-RT/layer writeback state reg pruned under gfx-min (MRT=1, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wb.v} {line_layer_reg} {unused multi-RT/layer writeback state reg pruned under gfx-min (MRT=1, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wb.v} {line_match_valid_reg} {unused multi-RT/layer writeback state reg pruned under gfx-min (MRT=1, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wb.v} {line_rt_reg} {unused multi-RT/layer writeback state reg pruned under gfx-min (MRT=1, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wb.v} {rt_blend_reg} {unused multi-RT/layer writeback state reg pruned under gfx-min (MRT=1, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wb.v} {rt_reg} {unused multi-RT/layer writeback state reg pruned under gfx-min (MRT=1, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wb.v} {rt_wpix_b_reg} {unused multi-RT/layer writeback state reg pruned under gfx-min (MRT=1, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wb.v} {rt_wpix_s_reg} {unused multi-RT/layer writeback state reg pruned under gfx-min (MRT=1, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wb.v} {s1_layer_reg} {unused multi-RT/layer writeback state reg pruned under gfx-min (MRT=1, MAX_FB_LAYERS=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wb.v} {stream_cfg_ok_reg} {unused multi-RT/layer writeback state reg pruned under gfx-min (MRT=1, MAX_FB_LAYERS=1)}]
	# atg_rop_wpix.v (61 named entries)
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {base_hi_reg[*]} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {bl_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {el_oh_r_b_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {el_oh_slot_b_reg[*]} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {el_oh_slot_reg[*]} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {el_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {eo_ln_m_reg[*]} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {eo_ln_reg[*][*]} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {f32_ps_sel_r_reg[*][*]} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {fmt0_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {g_cfg[*].r_bl_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {g_cfg[*].r_dst_en64_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {g_cfg[*].r_el_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {g_cfg[*].r_nll_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {g_cfg[*].r_vk_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {g_cfg[*].r_wm_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {g_kcv_dis.kc8_unorm_r_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {g_kcv_dis.kcv_r_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {g_res[*].g_no_pk.pk_merged_r_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {g_res[*].g_no_pk.pk_raw_r_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {g_slot[*].slot_dst128_r_reg[*]} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {g_slot[*].slot_dst_en64_hi_reg[*]} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {g_slot[*].slot_dst_en64_lo_reg[*]} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {g_slot[*].slot_dst_fb_reg[*]} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {kc8_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {kc_sel_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {layer_r_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {ms_ln_m_reg[*]} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {ms_ln_reg[*][*]} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {multi_slot_b_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {path_rep_reg[*]} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {pk_path2_en_reg[*]} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {psl_oh_o_reg[*][*]} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {psl_oh_slot_reg[*]} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {psl_om_r_reg[*]} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {psl_pk_is16_reg[*]} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {psl_pk_lo_reg[*][*]} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {psl_slot_f32_a_reg[*]} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {psl_slot_f32_b_reg[*]} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {psl_slot_pk_reg[*]} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {rt_layer_stride_reg[*]} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {rt_ls_idx_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {sel_layer_stride_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {sel_stride_b_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {sel_stride_pp8_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {vk_pack_a_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {vk_pack_b_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {vk_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {we_fmt0_r_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {we_kc8_r_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {we_kcf_r_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {we_rop_ctrl_r_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {wm_a_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {wm_b_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {yr_r_b_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {yr_r_c0_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {yr_r_c1_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {yr_r_c2_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {yr_r_d0_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {yr_r_d1_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	lappend entries [list {Synth 8-6014} {atg_rop_wpix.v} {yr_r_d2_reg} {unused pack/FP32/MRT/layer wpix reg pruned under gfx-min (PACK=0, FBLEND=0, MRT=1)}]
	return $entries
}

proc _mp1_synth_norm_hier {raw} {
	set s [string trim $raw]
	regsub -all {\\} $s "" s
	regsub -all {\s+} $s "" s
	return $s
}

proc _mp1_synth_scope_from_hier {h} {
	# Match real GPU hierarchy only (g_gpu.u_gpu/.../cpu/core, .../cpu/mem, g_rop.rop).
	# Explicitly excludes Sukuna RISC-V CPU (u_cpu/u_core).
	if {[string match "*u_cpu/*" $h]} {
		return ""
	}
	if {[string match "*g_gpu.u_gpu*/cpu/core/*" $h] || [string match "*g_cpu.cpu/core/*" $h] || [string match "*atg_cpu_core*" $h]} {
		return "cp_core"
	}
	if {[string match "*g_gpu.u_gpu*/cpu/mem/*" $h] || [string match "*g_cpu.cpu/mem/*" $h] || [string match "*atg_cpu_mem*" $h]} {
		return "cp_mem"
	}
	if {[string match "*g_gpu.u_gpu/g_rop.rop/*" $h] || [string match "*g_rop.rop/*" $h] || [string match "*atg_rop*" $h]} {
		return "rop"
	}
	return ""
}

proc _mp1_synth_reg_classify {line} {
	if {![regexp {^(?:WARNING|INFO): \[(Synth 8-(?:3332|3333|3886|6014|3848))\] (.*)$} $line -> msg_id body]} {
		return [list]
	}
	set scope ""
	set reg_name ""

	if {$msg_id eq "Synth 8-6014"} {
		if {[regexp {Unused sequential element (\S+) was removed\..*\[([^:\]]+):[0-9]+\]} $body -> rname fpath]} {
			set base [file tail $fpath]
			if {$base eq "atg_cpu_core.v" || $base eq "atg_cpu_mem.v" || [string match "atg_rop*.v" $base]} {
				set scope $base
				set reg_name $rname
			}
		}
	} elseif {$msg_id eq "Synth 8-3848"} {
		if {[regexp {Net (\S+) in module/entity ([^\s]+) does not have driver} $body -> nname mod]} {
			if {$mod eq "atg_cpu_core" || $mod eq "atg_cpu_mem" || [string match "atg_rop*" $mod]} {
				set scope $mod
				set reg_name $nname
			}
		}
	} elseif {$msg_id eq "Synth 8-3332"} {
		if {[regexp {Sequential element \(([^)]+)\) is unused and will be removed from module ([^\s.]+)} $body -> rname mod]} {
			set reg_name [_mp1_synth_norm_hier $rname]
			if {$mod eq "atg_cpu_core" || $mod eq "atg_cpu_mem" || [string match "atg_rop*" $mod]} {
				set scope $mod
			} else {
				set scope [_mp1_synth_scope_from_hier $reg_name]
			}
		}
	} elseif {$msg_id eq "Synth 8-3333"} {
		if {[regexp {propagating constant [^\s]+ across sequential element \(([^)]+)\)} $body -> rname]} {
			set reg_name [_mp1_synth_norm_hier $rname]
			set scope [_mp1_synth_scope_from_hier $reg_name]
		}
	} elseif {$msg_id eq "Synth 8-3886"} {
		if {[regexp {merging instance '([^']+)'} $body -> rname]} {
			set reg_name [_mp1_synth_norm_hier $rname]
			set scope [_mp1_synth_scope_from_hier $reg_name]
		}
	}

	if {$scope eq ""} {
		return [list]
	}
	return [list $msg_id $scope $reg_name]
}

proc board_synth_reg_match_idx {msg_id scope reg_name allowlist} {
	regsub -all {\[[0-9]+\]} $reg_name {[*]} norm_reg
	set idx 0
	foreach entry $allowlist {
		lassign $entry a_id a_scope a_reg _a_reason
		if {$msg_id eq $a_id && $scope eq $a_scope && ($reg_name eq $a_reg || $norm_reg eq $a_reg)} {
			return $idx
		}
		incr idx
	}
	return -1
}

proc board_check_log_files {logfiles {allowlist_override ""} {synth_reg_allowlist_override "__DEFAULT__"}} {
	if {$allowlist_override eq ""} {
		set allowlist [board_log_allowlist]
	} else {
		set allowlist $allowlist_override
	}
	if {$synth_reg_allowlist_override eq "__DEFAULT__"} {
		set synth_reg_allowlist [board_synth_reg_allowlist]
	} else {
		set synth_reg_allowlist $synth_reg_allowlist_override
	}
	array set allow_hits {}
	set saw_gpu_synth 0
	set failures [list]
	foreach lf $logfiles {
		if {![file exists $lf]} {
			lappend failures "${lf}:0: log file does not exist"
			continue
		}
		# The generated IP is the vendor's: only its errors count, not its registers.
		set is_ip_log [expr {[file tail $lf] eq "ip.log"}]
		set fh [open $lf r]
		set lineno 0
		while {[gets $fh line] >= 0} {
			incr lineno
			set clean_line [string trimright $line "\r"]
			if {!$is_ip_log && !$saw_gpu_synth && [regexp {(?:atg_cpu_core|atg_rop|ENABLE_GPU=1)} $clean_line]} {
				set saw_gpu_synth 1
			}
			if {[regexp {^(ERROR|CRITICAL WARNING):} $clean_line]} {
				if {![board_log_line_allowed $clean_line $allowlist]} {
					lappend failures "${lf}:${lineno}: ${clean_line}"
				}
			} elseif {!$is_ip_log} {
				if {[regexp {Common 17-14\] Message '(Synth 8-(?:6014|3848|3332))'} $clean_line -> trunc_id]} {
					lappend failures "${lf}:${lineno}: \[synth-reg-check:truncated:${trunc_id}\] ${clean_line}"
				} elseif {[regexp {Common 17-14\] Message '(Synth 8-(?:3333|3886))'} $clean_line -> trunc_id]} {
					puts stderr "vivado-build: WARNING: ${lf}:${lineno}: Common 17-14 truncated tracked message '${trunc_id}'"
				}
				set reg_hit [_mp1_synth_reg_classify $clean_line]
				if {[llength $reg_hit] == 3} {
					lassign $reg_hit r_id r_scope r_name
					set hit_idx [board_synth_reg_match_idx $r_id $r_scope $r_name $synth_reg_allowlist]
					if {$hit_idx >= 0} {
						set allow_hits($hit_idx) 1
					} else {
						lappend failures "${lf}:${lineno}: \[synth-reg-check:${r_scope}:${r_name}\] ${clean_line}"
					}
				}
			}
		}
		close $fh
	}
	if {$saw_gpu_synth || $synth_reg_allowlist_override ne "__DEFAULT__"} {
		set idx 0
		foreach entry $synth_reg_allowlist {
			if {![info exists allow_hits($idx)]} {
				lassign $entry a_id a_scope a_reg _a_reason
				puts stderr "vivado-build: WARNING: unused synth-reg allowlist entry: ${a_id} ${a_scope}:${a_reg}"
			}
			incr idx
		}
	}
	return $failures
}

# Collect Q-net leaf input load counts for CPU reset pipeline registers.
proc _mp1_reset_collect_loads {regs} {
	set total 0
	set items [list]
	foreach r $regs {
		set q_pins [get_pins -quiet -of_objects $r -filter {NAME =~ */Q}]
		if {[llength $q_pins] != 1} {
			error "vivado-build: ERROR: cpu reset: expected 1 Q pin on '$r', found [llength $q_pins]"
		}
		set q_pin [lindex $q_pins 0]
		set q_nets [get_nets -quiet -of_objects $q_pin]
		if {[llength $q_nets] != 1} {
			error "vivado-build: ERROR: cpu reset: expected 1 Q net on '$r', found [llength $q_nets]"
		}
		set q_net [lindex $q_nets 0]
		set loads [get_pins -quiet -leaf -of_objects $q_net -filter {DIRECTION == IN}]
		set cnt [llength $loads]
		incr total $cnt
		lappend items [list $cnt $q_net $r $q_pin]
	}
	return [list $total $items]
}

proc _mp1_reset_top3_str {items} {
	set sorted [lsort -integer -decreasing -index 0 $items]
	set top [lrange $sorted 0 2]
	set parts [list]
	foreach item $top {
		lassign $item cnt q_net _reg _qpin
		lappend parts "${q_net}=${cnt}"
	}
	return [join $parts ", "]
}

# Verify CPU reset synchronizer and replica tree invariants.
proc _mp1_check_cpu_reset_tree {stage expected_total_loads check_count_and_total} {
	set s1_cells [get_cells -quiet -hier -filter {NAME =~ *u_cpu/u_rst_sync/s1_reg* && IS_SEQUENTIAL}]
	set s2_cells [get_cells -quiet -hier -filter {NAME =~ *u_cpu/u_rst_sync/s2_reg* && IS_SEQUENTIAL}]
	set sync_all [get_cells -quiet -hier -filter {NAME =~ *u_cpu/u_rst_sync/* && IS_SEQUENTIAL}]
	if {[llength $s1_cells] != 1 || [llength $s2_cells] != 1 || [llength $sync_all] != 2} {
		error "vivado-build: ERROR: cpu reset check ($stage): synchronizer FF count mismatch (s1=[llength $s1_cells], s2=[llength $s2_cells], total=[llength $sync_all]; expected 1/1/2)"
	}
	set s1 [lindex $s1_cells 0]
	set s2 [lindex $s2_cells 0]
	foreach ff [list $s1 $s2] {
		set ar [string toupper [get_property -quiet ASYNC_REG $ff]]
		if {$ar ne "1" && $ar ne "TRUE"} {
			error "vivado-build: ERROR: cpu reset check ($stage): synchronizer FF '$ff' missing ASYNC_REG (got '$ar')"
		}
	}

	set s1_q_pins [get_pins -quiet -of_objects $s1 -filter {NAME =~ */Q}]
	if {[llength $s1_q_pins] != 1} {
		error "vivado-build: ERROR: cpu reset check ($stage): expected 1 Q pin on s1 '$s1', found [llength $s1_q_pins]"
	}
	set s1_q_nets [get_nets -quiet -of_objects [lindex $s1_q_pins 0]]
	if {[llength $s1_q_nets] != 1} {
		error "vivado-build: ERROR: cpu reset check ($stage): expected 1 Q net on s1 '$s1', found [llength $s1_q_nets]"
	}
	set s1_loads [get_pins -quiet -leaf -of_objects [lindex $s1_q_nets 0] -filter {DIRECTION == IN}]
	if {[llength $s1_loads] != 1} {
		error "vivado-build: ERROR: cpu reset check ($stage): s1/Q must drive only s2/D (found [llength $s1_loads] loads)"
	}
	set s1_load_pin [lindex $s1_loads 0]
	set s1_load_cell [lindex [get_cells -quiet -of_objects $s1_load_pin] 0]
	if {$s1_load_cell ne $s2 || ![string match "*/D" $s1_load_pin]} {
		error "vivado-build: ERROR: cpu reset check ($stage): s1/Q load '$s1_load_pin' (cell '$s1_load_cell') is not s2/D"
	}

	set s2_q_pins [get_pins -quiet -of_objects $s2 -filter {NAME =~ */Q}]
	if {[llength $s2_q_pins] != 1} {
		error "vivado-build: ERROR: cpu reset check ($stage): expected 1 Q pin on s2 '$s2', found [llength $s2_q_pins]"
	}
	set s2_q_pin [lindex $s2_q_pins 0]
	set s2_q_nets [get_nets -quiet -of_objects $s2_q_pin]
	if {[llength $s2_q_nets] != 1} {
		error "vivado-build: ERROR: cpu reset check ($stage): expected 1 Q net on s2 '$s2', found [llength $s2_q_nets]"
	}
	set s2_q_net [lindex $s2_q_nets 0]

	set s2_c_pins [get_pins -quiet -of_objects $s2 -filter {NAME =~ */C}]
	if {[llength $s2_c_pins] != 1} {
		error "vivado-build: ERROR: cpu reset check ($stage): expected 1 C pin on s2 '$s2', found [llength $s2_c_pins]"
	}
	set s2_c_nets [get_nets -quiet -segments -top_net_of_hierarchical_group -of_objects [lindex $s2_c_pins 0]]
	if {[llength $s2_c_nets] != 1} {
		error "vivado-build: ERROR: cpu reset check ($stage): expected 1 top clock net on s2 '$s2', found [llength $s2_c_nets]"
	}
	set common_clk [lindex $s2_c_nets 0]

	set l1_regs [get_cells -quiet -hier -filter {NAME =~ *u_cpu/core_rst_l1_q_reg* && IS_SEQUENTIAL}]
	set replicas [get_cells -quiet -hier -filter {NAME =~ *u_cpu/core_rst_pipe_q_reg* && IS_SEQUENTIAL}]
	if {[llength $replicas] == 0} {
		error "vivado-build: ERROR: cpu reset check ($stage): no *u_cpu/core_rst_pipe_q_reg* registers found"
	}
	array set rep_set {}
	set common_clr_drv ""
	if {[llength $l1_regs] > 0} {
		# Strict 2-level reset tree check: s2 -> core_rst_l1_q_reg* -> core_rst_pipe_q_reg*
		array set l1_set {}
		array set l1_q_pins_map {}
		set l1_q_pins_list [list]
		foreach l1 $l1_regs {
			set l1_set($l1) 1
			set l1_ref [get_property -quiet REF_NAME $l1]
			if {$l1_ref ne "FDCE"} {
				error "vivado-build: ERROR: cpu reset check ($stage): L1 replica '$l1' has REF_NAME='$l1_ref' (expected FDCE)"
			}
			set d_pins [get_pins -quiet -of_objects $l1 -filter {NAME =~ */D}]
			if {[llength $d_pins] != 1} {
				error "vivado-build: ERROR: cpu reset check ($stage): L1 replica '$l1' missing D pin"
			}
			set d_nets [get_nets -quiet -of_objects [lindex $d_pins 0]]
			if {[llength $d_nets] != 1} {
				error "vivado-build: ERROR: cpu reset check ($stage): L1 replica '$l1' D pin unconnected"
			}
			set d_drvs [get_pins -quiet -leaf -of_objects [lindex $d_nets 0] -filter {DIRECTION == OUT}]
			if {[llength $d_drvs] != 1} {
				error "vivado-build: ERROR: cpu reset check ($stage): L1 replica '$l1' D net has [llength $d_drvs] drivers (expected 1)"
			}
			set d_drv_pin [lindex $d_drvs 0]
			set d_drv_cell [lindex [get_cells -quiet -of_objects $d_drv_pin] 0]
			if {$d_drv_cell ne $s2 || $d_drv_pin ne $s2_q_pin} {
				error "vivado-build: ERROR: cpu reset check ($stage): L1 replica '$l1' D pin is not driven directly by s2/Q (driver='$d_drv_pin', cell='$d_drv_cell')"
			}
			set c_pins [get_pins -quiet -of_objects $l1 -filter {NAME =~ */C}]
			if {[llength $c_pins] != 1} {
				error "vivado-build: ERROR: cpu reset check ($stage): L1 replica '$l1' missing C pin"
			}
			set c_nets [get_nets -quiet -segments -top_net_of_hierarchical_group -of_objects [lindex $c_pins 0]]
			if {[llength $c_nets] != 1 || [lindex $c_nets 0] ne $common_clk} {
				error "vivado-build: ERROR: cpu reset check ($stage): L1 replica '$l1' clock mismatch (expected '$common_clk')"
			}
			set clr_pins [get_pins -quiet -of_objects $l1 -filter {NAME =~ */CLR}]
			if {[llength $clr_pins] != 1} {
				error "vivado-build: ERROR: cpu reset check ($stage): L1 replica '$l1' missing CLR pin"
			}
			set clr_nets [get_nets -quiet -of_objects [lindex $clr_pins 0]]
			if {[llength $clr_nets] != 1} {
				error "vivado-build: ERROR: cpu reset check ($stage): L1 replica '$l1' CLR pin unconnected"
			}
			set clr_drvs [get_pins -quiet -leaf -of_objects [lindex $clr_nets 0] -filter {DIRECTION == OUT}]
			if {[llength $clr_drvs] != 1} {
				error "vivado-build: ERROR: cpu reset check ($stage): L1 replica '$l1' CLR net has [llength $clr_drvs] drivers (expected 1)"
			}
			set clr_drv [lindex $clr_drvs 0]
			if {$common_clr_drv eq ""} {
				set common_clr_drv $clr_drv
			} elseif {$clr_drv ne $common_clr_drv} {
				error "vivado-build: ERROR: cpu reset check ($stage): L1 replica '$l1' has different CLR driver '$clr_drv' (expected '$common_clr_drv')"
			}
			set q_pins [get_pins -quiet -of_objects $l1 -filter {NAME =~ */Q}]
			if {[llength $q_pins] != 1} {
				error "vivado-build: ERROR: cpu reset check ($stage): L1 replica '$l1' missing Q pin"
			}
			set l1_q_pins_map([lindex $q_pins 0]) $l1
			lappend l1_q_pins_list [lindex $q_pins 0]
		}
		set s2_loads [get_pins -quiet -leaf -of_objects $s2_q_net -filter {DIRECTION == IN}]
		foreach lp $s2_loads {
			set lc [lindex [get_cells -quiet -of_objects $lp] 0]
			if {![info exists l1_set($lc)] || ![string match "*/D" $lp]} {
				set lref [get_property -quiet REF_NAME $lc]
				error "vivado-build: ERROR: cpu reset check ($stage): s2/Q has unexpected non-L1 load pin '$lp' (cell='$lc', ref='$lref')"
			}
		}
		if {[llength $s2_loads] != [llength $l1_regs]} {
			error "vivado-build: ERROR: cpu reset check ($stage): s2/Q load count [llength $s2_loads] does not match L1 replica count [llength $l1_regs]"
		}
		foreach r $replicas {
			set rep_set($r) 1
			set r_ref [get_property -quiet REF_NAME $r]
			if {$r_ref ne "FDCE"} {
				error "vivado-build: ERROR: cpu reset check ($stage): replica '$r' has REF_NAME='$r_ref' (expected FDCE)"
			}
			set d_pins [get_pins -quiet -of_objects $r -filter {NAME =~ */D}]
			if {[llength $d_pins] != 1} {
				error "vivado-build: ERROR: cpu reset check ($stage): replica '$r' missing D pin"
			}
			set d_nets [get_nets -quiet -of_objects [lindex $d_pins 0]]
			if {[llength $d_nets] != 1} {
				error "vivado-build: ERROR: cpu reset check ($stage): replica '$r' D pin unconnected"
			}
			set d_drvs [get_pins -quiet -leaf -of_objects [lindex $d_nets 0] -filter {DIRECTION == OUT}]
			if {[llength $d_drvs] != 1} {
				error "vivado-build: ERROR: cpu reset check ($stage): replica '$r' D net has [llength $d_drvs] drivers (expected 1)"
			}
			set d_drv_pin [lindex $d_drvs 0]
			if {![info exists l1_q_pins_map($d_drv_pin)]} {
				set d_drv_cell [lindex [get_cells -quiet -of_objects $d_drv_pin] 0]
				error "vivado-build: ERROR: cpu reset check ($stage): replica '$r' D pin is not driven directly by an L1 replica Q pin (driver='$d_drv_pin', cell='$d_drv_cell')"
			}
			set c_pins [get_pins -quiet -of_objects $r -filter {NAME =~ */C}]
			if {[llength $c_pins] != 1} {
				error "vivado-build: ERROR: cpu reset check ($stage): replica '$r' missing C pin"
			}
			set c_nets [get_nets -quiet -segments -top_net_of_hierarchical_group -of_objects [lindex $c_pins 0]]
			if {[llength $c_nets] != 1 || [lindex $c_nets 0] ne $common_clk} {
				error "vivado-build: ERROR: cpu reset check ($stage): replica '$r' has different clock net (expected '$common_clk')"
			}
			set clr_pins [get_pins -quiet -of_objects $r -filter {NAME =~ */CLR}]
			if {[llength $clr_pins] != 1} {
				error "vivado-build: ERROR: cpu reset check ($stage): replica '$r' missing CLR pin"
			}
			set clr_nets [get_nets -quiet -of_objects [lindex $clr_pins 0]]
			if {[llength $clr_nets] != 1} {
				error "vivado-build: ERROR: cpu reset check ($stage): replica '$r' CLR pin unconnected"
			}
			set clr_drvs [get_pins -quiet -leaf -of_objects [lindex $clr_nets 0] -filter {DIRECTION == OUT}]
			if {[llength $clr_drvs] != 1} {
				error "vivado-build: ERROR: cpu reset check ($stage): replica '$r' CLR net has [llength $clr_drvs] drivers (expected 1)"
			}
			set clr_drv [lindex $clr_drvs 0]
			if {$clr_drv ne $common_clr_drv} {
				error "vivado-build: ERROR: cpu reset check ($stage): replica '$r' has different CLR driver '$clr_drv' (expected '$common_clr_drv')"
			}
		}
		set l1_total_loads 0
		foreach q_pin $l1_q_pins_list {
			set q_net [lindex [get_nets -quiet -of_objects $q_pin] 0]
			set l1_loads [get_pins -quiet -leaf -of_objects $q_net -filter {DIRECTION == IN}]
			foreach lp $l1_loads {
				set lc [lindex [get_cells -quiet -of_objects $lp] 0]
				if {![info exists rep_set($lc)] || ![string match "*/D" $lp]} {
					error "vivado-build: ERROR: cpu reset check ($stage): L1 Q pin '$q_pin' has unexpected non-leaf load '$lp' (cell='$lc')"
				}
			}
			incr l1_total_loads [llength $l1_loads]
		}
		if {$l1_total_loads != [llength $replicas]} {
			error "vivado-build: ERROR: cpu reset check ($stage): L1 total load count $l1_total_loads does not match leaf replica count [llength $replicas]"
		}
	} else {
		foreach r $replicas {
			set rep_set($r) 1
			set r_ref [get_property -quiet REF_NAME $r]
			if {$r_ref ne "FDCE"} {
				error "vivado-build: ERROR: cpu reset check ($stage): replica '$r' has REF_NAME='$r_ref' (expected FDCE)"
			}
			set d_pins [get_pins -quiet -of_objects $r -filter {NAME =~ */D}]
			if {[llength $d_pins] != 1} {
				error "vivado-build: ERROR: cpu reset check ($stage): replica '$r' missing D pin"
			}
			set d_nets [get_nets -quiet -of_objects [lindex $d_pins 0]]
			if {[llength $d_nets] != 1} {
				error "vivado-build: ERROR: cpu reset check ($stage): replica '$r' D pin unconnected"
			}
			set d_drvs [get_pins -quiet -leaf -of_objects [lindex $d_nets 0] -filter {DIRECTION == OUT}]
			if {[llength $d_drvs] != 1} {
				error "vivado-build: ERROR: cpu reset check ($stage): replica '$r' D net has [llength $d_drvs] drivers (expected 1)"
			}
			set d_drv_pin [lindex $d_drvs 0]
			set d_drv_cell [lindex [get_cells -quiet -of_objects $d_drv_pin] 0]
			set d_drv_ref [get_property -quiet REF_NAME $d_drv_cell]
			if {$d_drv_cell ne $s2 || $d_drv_pin ne $s2_q_pin} {
				error "vivado-build: ERROR: cpu reset check ($stage): replica '$r' D pin is not driven directly by s2/Q (driver='$d_drv_pin', cell='$d_drv_cell', ref='$d_drv_ref')"
			}
			set c_pins [get_pins -quiet -of_objects $r -filter {NAME =~ */C}]
			if {[llength $c_pins] != 1} {
				error "vivado-build: ERROR: cpu reset check ($stage): replica '$r' missing C pin"
			}
			set c_nets [get_nets -quiet -segments -top_net_of_hierarchical_group -of_objects [lindex $c_pins 0]]
			if {[llength $c_nets] != 1} {
				error "vivado-build: ERROR: cpu reset check ($stage): replica '$r' C pin unconnected"
			}
			set c_net [lindex $c_nets 0]
			if {$c_net ne $common_clk} {
				error "vivado-build: ERROR: cpu reset check ($stage): replica '$r' has different clock net '$c_net' (expected '$common_clk')"
			}
			set clr_pins [get_pins -quiet -of_objects $r -filter {NAME =~ */CLR}]
			if {[llength $clr_pins] != 1} {
				error "vivado-build: ERROR: cpu reset check ($stage): replica '$r' missing CLR pin"
			}
			set clr_nets [get_nets -quiet -of_objects [lindex $clr_pins 0]]
			if {[llength $clr_nets] != 1} {
				error "vivado-build: ERROR: cpu reset check ($stage): replica '$r' CLR pin unconnected"
			}
			set clr_drvs [get_pins -quiet -leaf -of_objects [lindex $clr_nets 0] -filter {DIRECTION == OUT}]
			if {[llength $clr_drvs] != 1} {
				error "vivado-build: ERROR: cpu reset check ($stage): replica '$r' CLR net has [llength $clr_drvs] drivers (expected 1)"
			}
			set clr_drv [lindex $clr_drvs 0]
			if {$common_clr_drv eq ""} {
				set common_clr_drv $clr_drv
			} elseif {$clr_drv ne $common_clr_drv} {
				error "vivado-build: ERROR: cpu reset check ($stage): replica '$r' has different CLR driver '$clr_drv' (expected '$common_clr_drv')"
			}
		}

		set s2_loads [get_pins -quiet -leaf -of_objects $s2_q_net -filter {DIRECTION == IN}]
		foreach lp $s2_loads {
			set lc [lindex [get_cells -quiet -of_objects $lp] 0]
			if {![info exists rep_set($lc)] || ![string match "*/D" $lp]} {
				set lref [get_property -quiet REF_NAME $lc]
				error "vivado-build: ERROR: cpu reset check ($stage): s2/Q has unexpected non-replica load pin '$lp' (cell='$lc', ref='$lref')"
			}
		}
		if {[llength $s2_loads] != [llength $replicas]} {
			error "vivado-build: ERROR: cpu reset check ($stage): s2/Q load count [llength $s2_loads] does not match replica count [llength $replicas]"
		}
	}

	lassign [_mp1_reset_collect_loads $replicas] total_loads items
	if {$check_count_and_total} {
		if {[llength $replicas] > $::MP1_RESET_MAX_REPLICAS} {
			error "vivado-build: ERROR: cpu reset check ($stage): replica count [llength $replicas] exceeds limit $::MP1_RESET_MAX_REPLICAS"
		}
		if {$expected_total_loads >= 0 && $total_loads != $expected_total_loads} {
			error "vivado-build: ERROR: cpu reset check ($stage): total load count mismatch (after=$total_loads, before=$expected_total_loads)"
		}
	}
	return [list $s2 $replicas $total_loads $items]
}

# Verify peripheral reset synchronizer (u_clk/sync_per) invariants.
proc _mp1_check_per_reset_tree {stage} {
	set s1_cells [get_cells -quiet -hier -filter {NAME =~ *u_clk/sync_per/s1_reg* && IS_SEQUENTIAL}]
	set s2_cells [get_cells -quiet -hier -filter {NAME =~ *u_clk/sync_per/s2_reg* && IS_SEQUENTIAL}]
	set sync_all [get_cells -quiet -hier -filter {NAME =~ *u_clk/sync_per/* && IS_SEQUENTIAL}]
	if {[llength $s1_cells] != 1 || [llength $s2_cells] != 1 || [llength $sync_all] != 2} {
		error "vivado-build: ERROR: per reset check ($stage): synchronizer FF count mismatch (s1=[llength $s1_cells], s2=[llength $s2_cells], total=[llength $sync_all]; expected 1/1/2)"
	}
	set s1 [lindex $s1_cells 0]
	set s2 [lindex $s2_cells 0]
	foreach ff [list $s1 $s2] {
		set ar [string toupper [get_property -quiet ASYNC_REG $ff]]
		if {$ar ne "1" && $ar ne "TRUE"} {
			error "vivado-build: ERROR: per reset check ($stage): synchronizer FF '$ff' missing ASYNC_REG (got '$ar')"
		}
	}

	set s1_q_pins [get_pins -quiet -of_objects $s1 -filter {NAME =~ */Q}]
	if {[llength $s1_q_pins] != 1} {
		error "vivado-build: ERROR: per reset check ($stage): expected 1 Q pin on s1 '$s1', found [llength $s1_q_pins]"
	}
	set s1_q_nets [get_nets -quiet -of_objects [lindex $s1_q_pins 0]]
	if {[llength $s1_q_nets] != 1} {
		error "vivado-build: ERROR: per reset check ($stage): expected 1 Q net on s1 '$s1', found [llength $s1_q_nets]"
	}
	set s1_loads [get_pins -quiet -leaf -of_objects [lindex $s1_q_nets 0] -filter {DIRECTION == IN}]
	if {[llength $s1_loads] != 1} {
		error "vivado-build: ERROR: per reset check ($stage): s1/Q must drive only s2/D (found [llength $s1_loads] loads)"
	}
	set s1_load_pin [lindex $s1_loads 0]
	set s1_load_cell [lindex [get_cells -quiet -of_objects $s1_load_pin] 0]
	if {$s1_load_cell ne $s2 || ![string match "*/D" $s1_load_pin]} {
		error "vivado-build: ERROR: per reset check ($stage): s1/Q load '$s1_load_pin' (cell '$s1_load_cell') is not s2/D"
	}

	set s2_q_pins [get_pins -quiet -of_objects $s2 -filter {NAME =~ */Q}]
	if {[llength $s2_q_pins] != 1} {
		error "vivado-build: ERROR: per reset check ($stage): expected 1 Q pin on s2 '$s2', found [llength $s2_q_pins]"
	}
	set s2_q_nets [get_nets -quiet -of_objects [lindex $s2_q_pins 0]]
	if {[llength $s2_q_nets] != 1} {
		error "vivado-build: ERROR: per reset check ($stage): expected 1 Q net on s2 '$s2', found [llength $s2_q_nets]"
	}
	set s2_q_net [lindex $s2_q_nets 0]

	set pipes [get_cells -quiet -hier -filter {NAME =~ *u_clk/per_rst_pipe_reg* && IS_SEQUENTIAL}]
	if {[llength $pipes] == 0} {
		error "vivado-build: ERROR: per reset check ($stage): no *u_clk/per_rst_pipe_reg* registers found"
	}
	array set pipe_set {}
	foreach p $pipes {
		set pipe_set($p) 1
		set p_ref [get_property -quiet REF_NAME $p]
		if {$p_ref ne "FDCE"} {
			error "vivado-build: ERROR: per reset check ($stage): next-stage register '$p' has REF_NAME='$p_ref' (expected FDCE)"
		}
	}

	set s2_loads [get_pins -quiet -leaf -of_objects $s2_q_net -filter {DIRECTION == IN}]
	if {[llength $s2_loads] == 0} {
		error "vivado-build: ERROR: per reset check ($stage): s2/Q has no loads"
	}
	foreach lp $s2_loads {
		set lc [lindex [get_cells -quiet -of_objects $lp] 0]
		if {![info exists pipe_set($lc)] || ![string match "*/D" $lp]} {
			set lref [get_property -quiet REF_NAME $lc]
			error "vivado-build: ERROR: per reset check ($stage): s2/Q drives non-D or unexpected pin '$lp' (cell='$lc', ref='$lref')"
		}
	}
	if {[llength $s2_loads] != [llength $pipes]} {
		error "vivado-build: ERROR: per reset check ($stage): s2/Q load count [llength $s2_loads] does not match pipe register count [llength $pipes]"
	}
	puts "vivado-build: per reset $stage PASS sync_ffs=2 pipe_regs=[llength $pipes] s2_loads=[llength $s2_loads]"
}

# Derive the CPU clock name from the CPU reset synchronizer register's C pin.
proc _mp1_get_cpu_clock_name {} {
	set regs [get_cells -quiet -hier -filter {NAME =~ *u_cpu/u_rst_sync/s2_reg* && IS_SEQUENTIAL}]
	if {[llength $regs] != 1} {
		error "vivado-build: ERROR: route margin: expected 1 *u_cpu/u_rst_sync/s2_reg* cell, found [llength $regs]"
	}
	set c_pins [get_pins -quiet -of_objects $regs -filter {NAME =~ */C}]
	if {[llength $c_pins] != 1} {
		error "vivado-build: ERROR: route margin: expected 1 C pin on '[get_property -quiet NAME $regs]', found [llength $c_pins]"
	}
	set clks [get_clocks -quiet -of_objects $c_pins]
	if {[llength $clks] != 1} {
		error "vivado-build: ERROR: route margin: expected 1 clock on CPU reset register C pin '[get_property -quiet NAME $c_pins]', found [llength $clks]"
	}
	set clk_name [get_property -quiet NAME [lindex $clks 0]]
	if {$clk_name eq ""} {
		error "vivado-build: ERROR: route margin: empty clock NAME on CPU reset register C pin"
	}
	return $clk_name
}

# Obtain a clock object from a clock name.
proc _mp1_get_clock_obj {clk_name stage} {
	set clk_obj [get_clocks -quiet $clk_name]
	if {[llength $clk_obj] != 1} {
		error "vivado-build: ERROR: route margin ($stage): expected 1 clock object for '$clk_name', found [llength $clk_obj]"
	}
	return $clk_obj
}

# Pair of helpers for adding and removing setup-only clock uncertainty.
proc _mp1_add_setup_margin {clk_name margin_ns} {
	set clk_obj [_mp1_get_clock_obj $clk_name add]
	set_clock_uncertainty -setup $margin_ns $clk_obj
}

proc _mp1_remove_setup_margin {clk_name} {
	set clk_obj [_mp1_get_clock_obj $clk_name remove]
	set_clock_uncertainty -setup 0 $clk_obj
}

# Read UNCERTAINTY and USER_UNCERTAINTY on the worst setup or hold path of a clock.
proc _mp1_read_path_unc {clk_name kind stage} {
	set clk_obj [_mp1_get_clock_obj $clk_name $stage]
	set paths [get_timing_paths -quiet -max_paths 1 -nworst 1 -$kind -from $clk_obj -to $clk_obj]
	if {[llength $paths] < 1} {
		if {$kind eq "hold"} {
			return [list "" ""]
		}
		error "vivado-build: ERROR: route margin ($stage): no $kind timing path found on clock '$clk_name'"
	}
	set p [lindex $paths 0]
	set unc  [get_property -quiet UNCERTAINTY $p]
	set uunc [get_property -quiet USER_UNCERTAINTY $p]
	if {$kind eq "setup"} {
		if {$unc eq "" || ![string is double -strict $unc]} {
			error "vivado-build: ERROR: route margin ($stage): empty or non-numeric setup UNCERTAINTY on clock '$clk_name' (got '$unc')"
		}
	} else {
		if {$unc ne "" && ![string is double -strict $unc]} {
			error "vivado-build: ERROR: route margin ($stage): non-numeric hold UNCERTAINTY on clock '$clk_name' (got '$unc')"
		}
	}
	return [list $unc $uunc]
}

proc _mp1_hold_unc_equal {h0 h1} {
	if {$h0 eq "" && $h1 eq ""} {
		return 1
	}
	if {$h0 eq "" || $h1 eq ""} {
		return 0
	}
	return [expr {abs($h1 - $h0) <= $::MP1_ROUTE_MARGIN_TOL_NS}]
}

proc _mp1_user_unc_is_zero_or_empty {u} {
	if {$u eq ""} {
		return 1
	}
	if {![string is double -strict $u]} {
		return 0
	}
	return [expr {abs($u) <= 1e-9}]
}

# Add setup-only clock uncertainty on the CPU clock after opt_design (before place_design).
proc board_post_opt {root topdir top out} {
	set margin_ps [_mp1_get_route_margin_ps]
	set clk_name [_mp1_get_cpu_clock_name]
	lassign [_mp1_read_path_unc $clk_name setup pre_add] s0 u_s0
	lassign [_mp1_read_path_unc $clk_name hold pre_add] h0 u_h0
	set ::mp1_route_margin_clk_name $clk_name
	set ::mp1_route_margin_s0 $s0
	set ::mp1_route_margin_h0 $h0
	puts "vivado-build: route margin pre_add clock='$clk_name' UNCERTAINTY(setup=$s0,hold=$h0) USER_UNCERTAINTY(setup=$u_s0,hold=$u_h0)"

	if {$margin_ps == 0} {
		set ::mp1_route_margin_active 0
		set ::mp1_route_margin_ps 0
		puts "vivado-build: route margin disabled (VIVADO_ROUTE_MARGIN_PS=0)"
		return
	}
	if {![_mp1_user_unc_is_zero_or_empty $u_s0] || ![_mp1_user_unc_is_zero_or_empty $u_h0]} {
		error "vivado-build: ERROR: route margin (pre_add): pre-existing USER_UNCERTAINTY on clock '$clk_name' (setup='$u_s0', hold='$u_h0'); refusing to overwrite"
	}
	set margin_ns [format "%.3f" [expr {$margin_ps / 1000.0}]]
	_mp1_add_setup_margin $clk_name $margin_ns
	lassign [_mp1_read_path_unc $clk_name setup post_add] s1 u_s1
	lassign [_mp1_read_path_unc $clk_name hold post_add] h1 u_h1
	puts "vivado-build: route margin post_add clock='$clk_name' UNCERTAINTY(setup=$s1,hold=$h1) USER_UNCERTAINTY(setup=$u_s1,hold=$u_h1)"
	set exp_s1 [expr {$s0 + $margin_ns}]
	if {abs($s1 - $exp_s1) > $::MP1_ROUTE_MARGIN_TOL_NS} {
		error "vivado-build: ERROR: route margin (post_add): setup UNCERTAINTY mismatch on clock '$clk_name' (got $s1 ns, expected [format "%.3f" $exp_s1] ns, tol=$::MP1_ROUTE_MARGIN_TOL_NS)"
	}
	if {![_mp1_hold_unc_equal $h0 $h1]} {
		error "vivado-build: ERROR: route margin (post_add): hold UNCERTAINTY changed on clock '$clk_name' (got '$h1', expected '$h0')"
	}
	set ::mp1_route_margin_active 1
	set ::mp1_route_margin_ps $margin_ps
	puts "vivado-build: route margin added setup=${margin_ns} ns (${margin_ps} ps) on clock '$clk_name'"
}

# Remove setup clock uncertainty immediately after route_design and verify setup/hold match baseline.
proc board_post_route_early {root topdir top out} {
	set margin_ps [_mp1_get_route_margin_ps]
	set clk_name [_mp1_get_cpu_clock_name]
	if {$::mp1_route_margin_clk_name eq ""} {
		error "vivado-build: ERROR: route margin (post_remove): missing baseline clock name"
	}
	if {$clk_name ne $::mp1_route_margin_clk_name} {
		error "vivado-build: ERROR: route margin (post_remove): CPU clock name changed from '$::mp1_route_margin_clk_name' to '$clk_name'"
	}
	if {$margin_ps > 0} {
		_mp1_remove_setup_margin $clk_name
		set ::mp1_route_margin_active 0
	}
	lassign [_mp1_read_path_unc $clk_name setup post_remove] s2 u_s2
	lassign [_mp1_read_path_unc $clk_name hold post_remove] h2 u_h2
	puts "vivado-build: route margin post_remove clock='$clk_name' UNCERTAINTY(setup=$s2,hold=$h2) USER_UNCERTAINTY(setup=$u_s2,hold=$u_h2)"
	if {$::mp1_route_margin_s0 eq ""} {
		error "vivado-build: ERROR: route margin (post_remove): missing baseline setup UNCERTAINTY S0"
	}
	if {abs($s2 - $::mp1_route_margin_s0) > $::MP1_ROUTE_MARGIN_TOL_NS} {
		error "vivado-build: ERROR: route margin (post_remove): setup UNCERTAINTY mismatch on clock '$clk_name' (got $s2 ns, expected S0=$::mp1_route_margin_s0 ns, tol=$::MP1_ROUTE_MARGIN_TOL_NS)"
	}
	if {![_mp1_hold_unc_equal $::mp1_route_margin_h0 $h2]} {
		error "vivado-build: ERROR: route margin (post_remove): hold UNCERTAINTY mismatch on clock '$clk_name' (got '$h2', expected H0='$::mp1_route_margin_h0')"
	}
	if {$margin_ps > 0} {
		if {![_mp1_user_unc_is_zero_or_empty $u_s2]} {
			error "vivado-build: ERROR: route margin (post_remove): non-zero setup USER_UNCERTAINTY ('$u_s2') remains on clock '$clk_name'"
		}
		if {![_mp1_user_unc_is_zero_or_empty $u_h2]} {
			error "vivado-build: ERROR: route margin (post_remove): non-zero hold USER_UNCERTAINTY ('$u_h2') found on clock '$clk_name'"
		}
	}
	puts "vivado-build: route margin removed and verified PASS (clock='$clk_name' S0=$::mp1_route_margin_s0 S2=$s2 H0='$::mp1_route_margin_h0' H2='$h2')"
}

# Parse a set_clock_uncertainty line from post_route_constraints.xdc.
proc _mp1_parse_xdc_unc_line {line} {
	set target ""
	set start [string first "\[get_clocks" $line]
	if {$start >= 0} {
		set depth 0
		set end -1
		for {set i $start} {$i < [string length $line]} {incr i} {
			set ch [string index $line $i]
			if {$ch eq "\["} {
				incr depth
			} elseif {$ch eq "\]"} {
				incr depth -1
				if {$depth == 0} {
					set end $i
					break
				}
			}
		}
		if {$end > $start} {
			set target [string range $line $start $end]
		}
	}
	set clean $line
	while {[regsub -all {\[[^\[\]]*\]} $clean "" clean]} {}
	set has_setup 0
	set has_hold 0
	set val ""
	set toks [split $clean]
	for {set i 1} {$i < [llength $toks]} {incr i} {
		set t [lindex $toks $i]
		if {$t eq ""} continue
		if {$t eq "-setup"} {
			set has_setup 1
			continue
		}
		if {$t eq "-hold"} {
			set has_hold 1
			continue
		}
		if {[string index $t 0] eq "-"} {
			if {$t in {-from -to -rise_from -fall_from -rise_to -fall_to}} {
				incr i
			}
			continue
		}
		if {[string is double -strict $t]} {
			set val $t
			break
		}
	}
	return [list $has_setup $has_hold $val $target]
}

# Verify post_route_constraints.xdc set_clock_uncertainty lines match expected margin state.
proc _mp1_check_post_route_xdc_uncertainty {out} {
	set xdc_path [file join $out post_route_constraints.xdc]
	if {![file exists $xdc_path]} {
		error "vivado-build: ERROR: route margin xdc check: missing $xdc_path"
	}
	set fh [open $xdc_path r]
	set lines [split [read $fh] "\n"]
	close $fh
	set unc_lines [list]
	foreach line $lines {
		set trimmed [string trim $line]
		if {$trimmed eq "" || [string index $trimmed 0] eq "#"} {
			continue
		}
		if {[regexp {^set_clock_uncertainty\y} $trimmed]} {
			lappend unc_lines $trimmed
		}
	}
	set margin_ps [_mp1_get_route_margin_ps]
	if {$margin_ps == 0} {
		if {[llength $unc_lines] != 0} {
			error "vivado-build: ERROR: route margin xdc check: expected 0 set_clock_uncertainty lines when VIVADO_ROUTE_MARGIN_PS=0, found [llength $unc_lines]"
		}
		puts "vivado-build: post_route_constraints.xdc set_clock_uncertainty check PASS (lines=0)"
		return
	}
	if {[llength $unc_lines] != 2} {
		error "vivado-build: ERROR: route margin xdc check: expected 2 set_clock_uncertainty lines in post_route_constraints.xdc, found [llength $unc_lines]"
	}
	lassign [_mp1_parse_xdc_unc_line [lindex $unc_lines 0]] su1 hd1 val1 tgt1
	lassign [_mp1_parse_xdc_unc_line [lindex $unc_lines 1]] su2 hd2 val2 tgt2
	if {!$su1 || $hd1 || !$su2 || $hd2} {
		error "vivado-build: ERROR: route margin xdc check: set_clock_uncertainty lines must have -setup and no -hold"
	}
	if {$tgt1 eq "" || $tgt2 eq ""} {
		error "vivado-build: ERROR: route margin xdc check: missing \[get_clocks ...\] target in post_route_constraints.xdc"
	}
	if {$tgt1 ne $tgt2} {
		error "vivado-build: ERROR: route margin xdc check: mismatched clock targets ('$tgt1' vs '$tgt2')"
	}
	if {[regexp {^\[get_clocks\s+(?:-quiet\s+)?([^\s\[\]-]+)\]$} $tgt1 -> simple_clk]} {
		if {$::mp1_route_margin_clk_name ne "" && $simple_clk ne $::mp1_route_margin_clk_name} {
			error "vivado-build: ERROR: route margin xdc check: target clock '$simple_clk' does not match CPU clock '$::mp1_route_margin_clk_name'"
		}
	}
	if {$val1 eq "" || $val2 eq ""} {
		error "vivado-build: ERROR: route margin xdc check: missing numeric value in set_clock_uncertainty lines"
	}
	set exp_ns [expr {$margin_ps / 1000.0}]
	if {abs($val1 - $exp_ns) > $::MP1_ROUTE_MARGIN_TOL_NS} {
		error "vivado-build: ERROR: route margin xdc check: line 1 value ($val1 ns) does not match margin ([format "%.3f" $exp_ns] ns)"
	}
	if {abs($val2) > 1e-9} {
		error "vivado-build: ERROR: route margin xdc check: line 2 value ($val2 ns) is non-zero (expected 0)"
	}
	puts "vivado-build: post_route_constraints.xdc set_clock_uncertainty check PASS (lines=2, setup=${val1}->${val2}, target=$tgt1)"
}

# Post-timing check for [Route 35-39] and post-removal WNS margin threshold.
proc board_post_timing_check {root topdir top out wns whs wpws tpws_fe} {
	if {![string is double -strict $wns]} {
		error "vivado-build: ERROR: post-timing check: non-numeric WNS '$wns'"
	}
	if {![string is double -strict $whs] || ![string is double -strict $wpws] || ![string is integer -strict $tpws_fe]} {
		error "vivado-build: ERROR: post-timing check: non-numeric timing metric (WHS='$whs', WPWS='$wpws', TPWS_FE='$tpws_fe')"
	}
	flush stdout
	set has_route_35_39 0
	if {[info commands get_msg_config] ne "" && [get_msg_config -id {Route 35-39} -count] > 0} {
		set has_route_35_39 1
	}
	set log_path [file join $out vivado.log]
	if {!$has_route_35_39 && [file exists $log_path]} {
		set lfh [open $log_path r]
		set log_txt [read $lfh]
		close $lfh
		if {[regexp -line {^CRITICAL WARNING: \[Route 35-39\]} $log_txt]} {
			set has_route_35_39 1
		}
	}
	set timing_met [expr {$wns >= 0 && $whs >= 0 && $wpws >= 0 && $tpws_fe == 0}]
	if {$timing_met && $has_route_35_39} {
		puts "vivado-build: ERROR: stopped due to insufficient route margin (\[Route 35-39\] CRITICAL WARNING); actual post-removal WNS=$wns ns. DCP and reports kept."
		exit 1
	}
	if {$wns >= 0 && $wns < $::MP1_WNS_MARGIN_MIN_NS} {
		if {[info exists ::env(VIVADO_NO_BITSTREAM)] && $::env(VIVADO_NO_BITSTREAM) ne "" && $::env(VIVADO_NO_BITSTREAM) != 0} {
			puts "vivado-build: WARNING: Post-removal WNS ($wns ns) is below margin threshold ($::MP1_WNS_MARGIN_MIN_NS ns) (VIVADO_NO_BITSTREAM=1)."
			return
		}
		if {[info exists ::env(VIVADO_FORCE_BITSTREAM)] && $::env(VIVADO_FORCE_BITSTREAM) ne "" && $::env(VIVADO_FORCE_BITSTREAM) != 0} {
			puts "vivado-build: WARNING: Post-removal WNS ($wns ns) is below margin threshold ($::MP1_WNS_MARGIN_MIN_NS ns). Proceeding with bitstream generation (VIVADO_FORCE_BITSTREAM=1)."
		} else {
			puts "vivado-build: ERROR: Post-removal WNS ($wns ns) is below margin threshold ($::MP1_WNS_MARGIN_MIN_NS ns). Keeping DCP and reports; aborting bitstream generation."
			exit 1
		}
	}
}

# Annotation appended to intermediate post-place and post-phys-opt WNS lines while margin is active.
proc board_wns_note {} {
	if {$::mp1_route_margin_active && $::mp1_route_margin_ps > 0} {
		return " (includes ${::mp1_route_margin_ps} ps setup margin)"
	}
	return ""
}

# Replicate high-fanout CPU reset pipeline nets after phys_opt_design and verify.
proc board_post_phys_opt {root topdir top out} {
	set params [board_get_params]
	set regs_before [get_cells -quiet -hier -filter {NAME =~ *u_cpu/core_rst_pipe_q_reg* && IS_SEQUENTIAL}]
	if {[llength $regs_before] == 0} {
		error "vivado-build: ERROR: cpu reset: no *u_cpu/core_rst_pipe_q_reg* registers found"
	}
	lassign [_mp1_reset_collect_loads $regs_before] total_before items_before
	set ::mp1_reset_replicas_before [llength $regs_before]
	set ::mp1_reset_total_loads_before $total_before

	if {[dict get $params VIVADO_RESET_REPLICATE] == 0} {
		puts "vivado-build: cpu reset replication disabled (VIVADO_RESET_REPLICATE=0) replicas_before=$::mp1_reset_replicas_before total_loads=$total_before"
		_mp1_check_cpu_reset_tree post_phys_opt -1 0
		_mp1_check_per_reset_tree post_phys_opt
		return
	}

	set high_q_pins [list]
	foreach item $items_before {
		lassign $item cnt _q_net _reg q_pin
		if {$cnt > $::MP1_RESET_FANOUT_LIMIT} {
			lappend high_q_pins $q_pin
		}
	}
	if {[llength $high_q_pins] == 0} {
		puts "vivado-build: cpu reset replication: no nets exceed fanout limit $::MP1_RESET_FANOUT_LIMIT; no replication performed (replicas=$::mp1_reset_replicas_before)"
	} else {
		set high_net_objs [get_nets -quiet -of_objects $high_q_pins]
		if {[llength $high_net_objs] != [llength $high_q_pins]} {
			error "vivado-build: ERROR: cpu reset replication: resolved [llength $high_net_objs] net(s) for [llength $high_q_pins] high-fanout Q pin(s)"
		}
		puts "vivado-build: cpu reset replication: forcing replication on [llength $high_net_objs] net(s) exceeding fanout $::MP1_RESET_FANOUT_LIMIT"
		phys_opt_design -force_replication_on_nets $high_net_objs
	}

	# Replicate L1 reset pipeline nets if any exceed fanout 64 after leaf replication
	set l1_regs [get_cells -quiet -hier -filter {NAME =~ *u_cpu/core_rst_l1_q_reg* && IS_SEQUENTIAL}]
	if {[llength $l1_regs] > 0} {
		lassign [_mp1_reset_collect_loads $l1_regs] _l1_tot l1_items
		set l1_high_q [list]
		foreach item $l1_items {
			lassign $item cnt _q_net _reg q_pin
			if {$cnt > 64} {
				lappend l1_high_q $q_pin
			}
		}
		if {[llength $l1_high_q] > 0} {
			set l1_high_nets [get_nets -quiet -of_objects $l1_high_q]
			puts "vivado-build: cpu reset L1 replication: forcing replication on [llength $l1_high_nets] L1 net(s) exceeding fanout 64"
			phys_opt_design -force_replication_on_nets $l1_high_nets
		}
	}

	lassign [_mp1_check_cpu_reset_tree post_phys_opt $total_before 1] _s2 replicas_after total_after items_after
	puts "vivado-build: cpu reset post_phys_opt PASS replicas_before=$::mp1_reset_replicas_before replicas_after=[llength $replicas_after] total_loads=$total_after top3=\[[_mp1_reset_top3_str $items_after]\]"
	_mp1_check_per_reset_tree post_phys_opt
}

# Re-verify CPU and peripheral reset trees after route_design.
proc board_post_route_check {root topdir top out} {
	set params [board_get_params]
	if {[dict get $params VIVADO_RESET_REPLICATE] == 0} {
		set exp_total -1
		set check_ct 0
	} else {
		set exp_total [expr {[info exists ::mp1_reset_total_loads_before] ? $::mp1_reset_total_loads_before : -1}]
		set check_ct 1
	}
	lassign [_mp1_check_cpu_reset_tree post_route $exp_total $check_ct] _s2 replicas total_after items_after
	set s2_objs  [get_cells -quiet -hier -filter {NAME =~ *u_cpu/u_rst_sync/s2_reg* && IS_SEQUENTIAL}]
	set rep_objs [get_cells -quiet -hier -filter {NAME =~ *u_cpu/core_rst_pipe_q_reg* && IS_SEQUENTIAL}]
	set p_s2_rep [get_timing_paths -quiet -max_paths 1 -nworst 1 -setup -from $s2_objs -to $rep_objs]
	set slk_s2_rep [expr {[llength $p_s2_rep] > 0 ? [get_property -quiet SLACK [lindex $p_s2_rep 0]] : "NA"}]
	set p_rep_load [get_timing_paths -quiet -max_paths 1 -nworst 1 -setup -from $rep_objs]
	set slk_rep_load [expr {[llength $p_rep_load] > 0 ? [get_property -quiet SLACK [lindex $p_rep_load 0]] : "NA"}]
	set n_before [expr {[info exists ::mp1_reset_replicas_before] ? $::mp1_reset_replicas_before : [llength $replicas]}]
	puts "vivado-build: cpu reset post_route PASS replicas_before=$n_before replicas_after=[llength $replicas] total_loads=$total_after top3=\[[_mp1_reset_top3_str $items_after]\] slack_s2_to_rep=$slk_s2_rep slack_rep_to_load=$slk_rep_load"
	_mp1_check_per_reset_tree post_route
	_mp1_check_post_route_xdc_uncertainty $out
}

proc board_pre_bitstream_check {root topdir top out} {
	set ports [get_ports -quiet fan_pwm]
	if {[llength $ports] != 1} {
		error "vivado-build: ERROR: fan_pwm safety check failed: expected 1 fan_pwm port, found [llength $ports]"
	}
	set port [lindex $ports 0]
	set dir [get_property -quiet DIRECTION $port]
	if {$dir ne "OUT"} {
		error "vivado-build: ERROR: fan_pwm safety check failed: DIRECTION='$dir' (expected OUT)"
	}
	set pin   [get_property -quiet PACKAGE_PIN $port]
	set iostd [get_property -quiet IOSTANDARD $port]
	set pd    [string toupper [get_property -quiet PULLDOWN $port]]
	if {$pin ne "E15"} {
		error "vivado-build: ERROR: fan_pwm safety check failed: PACKAGE_PIN='$pin' (expected E15)"
	}
	if {$iostd ne "LVCMOS18"} {
		error "vivado-build: ERROR: fan_pwm safety check failed: IOSTANDARD='$iostd' (expected LVCMOS18)"
	}
	if {$pd ne "1" && $pd ne "TRUE"} {
		error "vivado-build: ERROR: fan_pwm safety check failed: PULLDOWN='$pd' (expected 1 or TRUE)"
	}
	set port_nets [get_nets -quiet -of_objects $port]
	if {[llength $port_nets] != 1} {
		error "vivado-build: ERROR: fan_pwm safety check failed: expected 1 net on fan_pwm port, found [llength $port_nets]"
	}
	set obuf_out_pins [get_pins -quiet -leaf -of_objects [lindex $port_nets 0] -filter {DIRECTION == OUT}]
	if {[llength $obuf_out_pins] != 1} {
		error "vivado-build: ERROR: fan_pwm safety check failed: expected 1 leaf driver pin on fan_pwm net, found [llength $obuf_out_pins]"
	}
	set obuf_cells [get_cells -quiet -of_objects [lindex $obuf_out_pins 0]]
	if {[llength $obuf_cells] != 1} {
		error "vivado-build: ERROR: fan_pwm safety check failed: could not resolve driver cell for fan_pwm"
	}
	set obuf_cell [lindex $obuf_cells 0]
	set obuf_ref [get_property -quiet REF_NAME $obuf_cell]
	if {$obuf_ref ne "OBUF"} {
		error "vivado-build: ERROR: fan_pwm safety check failed: driver cell '$obuf_cell' has REF_NAME='$obuf_ref' (expected OBUF)"
	}
	set obuf_in_pins [get_pins -quiet -of_objects $obuf_cell -filter {DIRECTION == IN}]
	if {[llength $obuf_in_pins] != 1} {
		error "vivado-build: ERROR: fan_pwm safety check failed: expected 1 input pin on OBUF '$obuf_cell', found [llength $obuf_in_pins]"
	}
	set in_nets [get_nets -quiet -of_objects [lindex $obuf_in_pins 0]]
	if {[llength $in_nets] != 1} {
		error "vivado-build: ERROR: fan_pwm safety check failed: OBUF '$obuf_cell' input pin is floating (nets=[llength $in_nets])"
	}
	set in_net [lindex $in_nets 0]
	set in_net_type [string toupper [get_property -quiet TYPE $in_net]]
	if {$in_net_type eq "GROUND" || $in_net_type eq "POWER"} {
		error "vivado-build: ERROR: fan_pwm safety check failed: OBUF input net '$in_net' has constant TYPE='$in_net_type'"
	}
	set drv_pins [get_pins -quiet -leaf -of_objects $in_net -filter {DIRECTION == OUT}]
	if {[llength $drv_pins] != 1} {
		error "vivado-build: ERROR: fan_pwm safety check failed: expected 1 leaf driver pin on OBUF input net '$in_net', found [llength $drv_pins]"
	}
	set drv_cells [get_cells -quiet -of_objects [lindex $drv_pins 0]]
	if {[llength $drv_cells] != 1} {
		error "vivado-build: ERROR: fan_pwm safety check failed: could not resolve leaf logic driver cell for OBUF input net '$in_net'"
	}
	set drv_cell [lindex $drv_cells 0]
	set drv_ref [string toupper [get_property -quiet REF_NAME $drv_cell]]
	if {$drv_ref eq "" || $drv_ref eq "GND" || $drv_ref eq "VCC"} {
		error "vivado-build: ERROR: fan_pwm safety check failed: OBUF input driven by constant/invalid cell '$drv_cell' (REF_NAME='$drv_ref')"
	}
	puts "vivado-build: fan_pwm pre-bitstream safety check PASS (port=fan_pwm pin=$pin iostd=$iostd pulldown=$pd obuf=$obuf_cell driver=$drv_cell ref=$drv_ref)"
}

proc board_generate_ip {ip_out} {
	set_param general.maxThreads [expr {[info exists ::env(VIVADO_THREADS)] && $::env(VIVADO_THREADS) ne "" ? $::env(VIVADO_THREADS) : 4}]
	catch {set_param synth.maxThreads [expr {[info exists ::env(VIVADO_SYNTH_THREADS)] && $::env(VIVADO_SYNTH_THREADS) ne "" ? $::env(VIVADO_SYNTH_THREADS) : 1}]}
	set out [file normalize $ip_out]
	file mkdir $out
	create_project -in_memory -part xcku5p-ffvb676-2-i
	set_property target_language Verilog [current_project]

	# DDR4 SDRAM: 2x MT40A256M16GE-075E (32-bit, 2666 MT/s, 1 GiB, 256-bit AXI4, 100 MHz refclk)
	set name atg_xcku5p_ddr4
	create_ip -vlnv xilinx.com:ip:ddr4:2.2 -module_name $name -dir $out
	set_property -dict [list \
		CONFIG.C0.DDR4_TimePeriod 750 \
		CONFIG.C0.DDR4_InputClockPeriod 10000 \
		CONFIG.C0.DDR4_PhyClockRatio 4:1 \
		CONFIG.C0.DDR4_MemoryType Components \
		CONFIG.C0.DDR4_MemoryPart MT40A256M16GE-075E \
		CONFIG.C0.DDR4_MemoryVoltage 1.2V \
		CONFIG.C0.DDR4_DataWidth 32 \
		CONFIG.C0.DDR4_AxiSelection true \
		CONFIG.C0.DDR4_AxiDataWidth 256 \
		CONFIG.C0.DDR4_AxiAddressWidth 30 \
		CONFIG.C0.DDR4_AxiIDWidth 4 \
		CONFIG.System_Clock No_Buffer \
		CONFIG.Reference_Clock No_Buffer] [get_ips $name]
	generate_target {instantiation_template synthesis} [get_ips $name]
	synth_ip [get_ips $name]
	puts "board.tcl: $name done"
}

if {![info exists ::vivado_build_board_sourcing]} {
	set subcmd [lindex $argv 0]
	switch -- $subcmd {
		shell-config {
			puts "BOARD_PART='xcku5p-ffvb676-2-i'"
			puts "BOARD_XDC='moonphaser_xcku5p.xdc'"
			puts "BOARD_TIMEOUT=7200"
			puts "BOARD_REQUIRE_EMPTY_OUT=1"
			puts "BOARD_STRICT_LOG_CHECK=1"
			puts "BOARD_GENERATE_IP=1"
			puts "BOARD_IP_NAMES='atg_xcku5p_ddr4'"
			puts "BOARD_INIT_MAKE_DIR='fw/mp1-bootrom'"
			puts "BOARD_INIT_MAKE_TARGET='bootrom.hex'"
			puts "BOARD_INIT_SRC='fw/mp1-bootrom/bootrom.hex'"
			puts "BOARD_INIT_DEST='bootrom.hex'"
		}
		gen_ip {
			if {[llength $argv] < 2} {
				error "usage: board.tcl gen_ip IP_OUT"
			}
			board_generate_ip [lindex $argv 1]
		}
		check-log {
			if {[llength $argv] < 2} {
				error "usage: board.tcl check-log LOGFILE \[LOGFILE ...\]"
			}
			set failures [board_check_log_files [lrange $argv 1 end]]
			if {[llength $failures] > 0} {
				foreach f $failures {
					puts stderr "vivado-build: STRICT LOG FAILURE: $f"
				}
				exit 1
			}
			exit 0
		}
		default {
			error "usage: board.tcl {shell-config|gen_ip|check-log} ..."
		}
	}
}
