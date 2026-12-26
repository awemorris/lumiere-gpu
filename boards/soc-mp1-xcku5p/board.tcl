# Moonphaser SoC v1 — HamGeek XCKU5P Board Build Definition (xcku5p-ffvb676-2-i)
# Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib
#
# Single board-specific definition file for boards/soc-mp1-xcku5p:
#   - Sourced by mk/vivado-build.tcl during Vivado batch builds.
#   - Queried by mk/vivado-build.sh via:
#       tclsh boards/soc-mp1-xcku5p/board.tcl shell-config ROOT TOPDIR TOP
#       tclsh boards/soc-mp1-xcku5p/board.tcl check-log LOGFILE [LOGFILE ...]
#   - Invoked under Vivado to generate board IP via:
#       vivado -mode batch -source boards/soc-mp1-xcku5p/board.tcl -tclargs gen_ip IP_OUT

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
#   CPU_DIVIDE=6 (200 MHz), PER_DIVIDE=12 (100 MHz), MP1_NO_PCIERP_PORTS=1.
# All parameters can be overridden via environment variables of the same name.
proc board_get_params {} {
	set enable_gpu        [_mp1_require_int ENABLE_GPU        [_mp1_env_or ENABLE_GPU 0]]
	set enable_pcierp     [_mp1_require_int ENABLE_PCIERP     [_mp1_env_or ENABLE_PCIERP 0]]
	set enable_eth        [_mp1_require_int ENABLE_ETH        [_mp1_env_or ENABLE_ETH 1]]
	set enable_jtag_debug [_mp1_require_int ENABLE_JTAG_DEBUG [_mp1_env_or ENABLE_JTAG_DEBUG 1]]
	set cpu_divide        [_mp1_require_int CPU_DIVIDE        [_mp1_env_or CPU_DIVIDE 6]]
	set per_divide        [_mp1_require_int PER_DIVIDE        [_mp1_env_or PER_DIVIDE 12]]
	set default_no_pcie_ports [expr {$enable_pcierp == 0 ? 1 : 0}]
	set no_pcierp_ports   [_mp1_require_int MP1_NO_PCIERP_PORTS [_mp1_env_or MP1_NO_PCIERP_PORTS $default_no_pcie_ports]]
	return [dict create \
		ENABLE_GPU          $enable_gpu \
		ENABLE_PCIERP       $enable_pcierp \
		ENABLE_ETH          $enable_eth \
		ENABLE_JTAG_DEBUG   $enable_jtag_debug \
		CPU_DIVIDE          $cpu_divide \
		PER_DIVIDE          $per_divide \
		MP1_NO_PCIERP_PORTS $no_pcierp_ports]
}

proc board_rtl_files {root topdir top} {
	set params [board_get_params]
	set gpu_dir    [file join $root rtl gpu gpu-v002-ultrascale+]
	set mpu_dir    [file join $root rtl soc mp1 mpu mpu-ultrascale+]
	set lib_dir    [file join $root rtl lib lib-v003-ultrascale+]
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
		set all_rtl [concat $all_rtl [_mp1_rtl_files $gpu_dir]]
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
		[file join $root rtl gpu gpu-v002-ultrascale+ rop] \
		[file join $root rtl soc mp1 mpu mpu-ultrascale+ include]]
}

proc board_synth_extra_args {root topdir top part} {
	set params [board_get_params]
	set args [list]
	if {[dict get $params MP1_NO_PCIERP_PORTS] != 0} {
		lappend args -verilog_define MP1_NO_PCIERP_PORTS
	}
	foreach k {ENABLE_GPU ENABLE_PCIERP ENABLE_ETH ENABLE_JTAG_DEBUG CPU_DIVIDE PER_DIVIDE} {
		lappend args -generic "${k}=[dict get $params $k]"
	}
	return $args
}

proc board_prepare_init_files {root topdir out} {
	set bootrom [file join $out bootrom.hex]
	if {![file exists $bootrom] || [file size $bootrom] == 0} {
		error "vivado-build: ERROR: missing or empty bootrom.hex in $out"
	}
	set params [board_get_params]
	if {[dict get $params ENABLE_GPU] != 0} {
		foreach image [glob -nocomplain -directory [file join $root fw cp images] *.hex] {
			file copy -force $image $out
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
	puts [format "vivado-build: header params ENABLE_GPU=%d ENABLE_PCIERP=%d ENABLE_ETH=%d ENABLE_JTAG_DEBUG=%d CPU_DIVIDE=%d PER_DIVIDE=%d MP1_NO_PCIERP_PORTS=%d" \
		[dict get $params ENABLE_GPU] \
		[dict get $params ENABLE_PCIERP] \
		[dict get $params ENABLE_ETH] \
		[dict get $params ENABLE_JTAG_DEBUG] \
		[dict get $params CPU_DIVIDE] \
		[dict get $params PER_DIVIDE] \
		[dict get $params MP1_NO_PCIERP_PORTS]]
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

proc board_check_log_files {logfiles {allowlist_override ""}} {
	if {$allowlist_override eq ""} {
		set allowlist [board_log_allowlist]
	} else {
		set allowlist $allowlist_override
	}
	set failures [list]
	foreach lf $logfiles {
		if {![file exists $lf]} {
			lappend failures "${lf}:0: log file does not exist"
			continue
		}
		set fh [open $lf r]
		set lineno 0
		while {[gets $fh line] >= 0} {
			incr lineno
			set clean_line [string trimright $line "\r"]
			if {[regexp {^(ERROR|CRITICAL WARNING):} $clean_line]} {
				if {![board_log_line_allowed $clean_line $allowlist]} {
					lappend failures "${lf}:${lineno}: ${clean_line}"
				}
			}
		}
		close $fh
	}
	return $failures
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
			puts "BOARD_GEN_CONFIG_VH=1"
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
