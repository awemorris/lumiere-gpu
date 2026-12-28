#!/bin/sh

# Amaterrace GPU
# Copyright (C) 2026 Awe Morris
#
# SPDX-License-Identifier: Zlib

# Runs the iverilog unit testbenches: sim/tb/NAME_tb.v with all of rtl/ and
# sim/models/.  A testbench prints "PASS NAME" at its end and "FAIL ..." on
# any mismatch; the run passes when PASS is printed and FAIL is not.
#   sim/run.sh [NAME[:+PLUSARG...]...]   (no NAME: every testbench)
#   sim/run.sh -q                        (the short run, below)
# NAME:+quick passes +quick to the testbench, NAME:+A:+B both plusargs
# (its log is NAME.quick.log).  Each result line ends with the run's seconds.
# Output (the vvp binary, the log) goes to build/sim/ (not in git).
# A testbench that needs files outside rtl/ (a board top) names them in a
# comment line " * sim-sources: FILE..." (paths from the repository root).
# SEED=n is passed to the testbench as +seed=n.  Timeout per run: 1500 s
# (SIM_TIMEOUT=s to change it; atg_top_core took 739 s on the host below).
#
# Every testbench (make sim) takes about 21 minutes, one after the other
# (2026-10-25, a 64-thread Linux host: atg_top_tex 382 s,
# atg_top_shade 183, atg_top_cs 138, atg_top_raster 79, atg_dc_tgen 56,
# atg_top_fw 40, atg_top 30, atg_kc705_top 25, the others about 120
# together); the default timeout leaves room for atg_top_tex (about 380 s) on a
# slower or busy host too.  Those times are of the atg_top_* testbenches
# with two harnesses each; they now run the KC705's shape only, so their
# times are lower (not yet measured).
#
# The short run (-q, make sim-quick) touches every block (528 s on the same
# host with the former shapes): every testbench except the $LONG ones, and
# those of them that $QUICK lists, shortened:
#   atg_top_tex                VF, SU, RX, TU and ROP through the ring (the
#                              KC705's shape alone took 173 s)
#   atg_top_cs                 compute through the ring
#   atg_top_fw                 the CP firmware (the KC705's shape alone: 19 s)
#   atg_dc_tgen +quick         the timing on a 64x16 mode instead of 640x480
#                              and 720p (1 s)
# atg_su_ids and atg_su_ldswg (about 10 minutes each) are left out too.
# atg_su (every GSI1 program on NPHYS 4 to 32: hours) is not in sim/tb/ at
# all: it is kept in sim/archive/ (see its README.md).
# atg_dc_fixed (two DCs over whole 640x480 frames: more than the default
# timeout under iverilog; Verilator's --binary --timing runs it in seconds)
# too.
# When GPU_RTL_DIR targets UltraScale+, -DSYNTH_KINTEX_ULTRASCALE is enabled
# by default for GPU testbenches; pass NAME:noku to run without it.
# Key unit testbenches also run as NAME:noku alongside the default KU run.
# atg_top_raster and atg_top_shade are left out: atg_top_tex runs the warp
# path through the same blocks and the RX/ROP unit testbenches the rest;
# atg_top_msaa too (about 5 minutes on that host, busy): the RX, ROP, TU
# and BLT unit testbenches run their multisampling cases; and atg_top_core
# (the Vulkan 1.0 core scene), which is split into short cases runnable via
# plusarg (atg_top_core:+case=NAME or atg_top_core:+<case>), with +fmt_only
# included in the short run and the full monolithic scene retained for
# overnight regression.
#
set -u
trap 'sync' EXIT
root=$(cd "$(dirname -- "$0")/.." && pwd)
cd "$root" || exit 1
out=$root/build/sim
mkdir -p "$out"
command -v iverilog >/dev/null || { echo "sim: no iverilog" >&2; exit 1; }
# Only the testbenches that read include/atg_config.vh need it: a build that
# fails without it says how to make it.
missing_header() {
	[ -f include/atg_config.vh ] || \
		echo 'sim: include/atg_config.vh is missing: run "make include/atg_config.vh CFG=<name>" at the top of the repository, <name> being a configuration of config/' >&2
}
GPU_RTL_DIR=${GPU_RTL_DIR:-rtl/gpu/atg3-ultrascale+}
case "${GPU_RTL_DIR##*/}" in
	*asic*) lib_default=$GPU_RTL_DIR/lib/asic ;;
	*) lib_default=$GPU_RTL_DIR/lib ;;
esac
LIB_RTL_DIR=${LIB_RTL_DIR:-$lib_default}
board_tcl=boards/soc-mp1-xcku5p/board.tcl
if [ -f "$board_tcl" ]; then
	board_gpu_rtl_dir=$(sed -n '/^proc _mp1_gpu_rtl_dir/,/^}/s/.*\[file join \([^]]*\)\].*/\1/p' "$board_tcl" | head -n 1 | tr ' ' '/')
	if [ -n "$board_gpu_rtl_dir" ] && [ "$GPU_RTL_DIR" != "$board_gpu_rtl_dir" ]; then
		echo "sim: WARNING: GPU_RTL_DIR=$GPU_RTL_DIR differs from $board_tcl ($board_gpu_rtl_dir)" >&2
	fi
fi
if [ -z "${SIM_TB_DIR:-}" ]; then
	case "$GPU_RTL_DIR" in
		*ultrascale*) SIM_TB_DIR=sim/tb-us+ ;;
		*) SIM_TB_DIR=sim/tb ;;
	esac
fi
all=$(ls "$SIM_TB_DIR"/*_tb.v | sed 's|.*/||; s|_tb\.v$||')
if [ "$SIM_TB_DIR" != "sim/tb" ]; then
	soc_tbs=$(ls sim/tb/mp_*_tb.v sim/tb/sukuna_*_tb.v 2>/dev/null | sed 's|.*/||; s|_tb\.v$||')
	all="$all $soc_tbs"
fi
LONG="atg_su_ids atg_su_ldswg atg_top_shade atg_top_cs atg_top_tex atg_top_msaa atg_top_core atg_top_raster atg_dc_tgen atg_top_fw atg_dc_fixed"
DIAG="atg_su_exp_diag"
QUICK="atg_top_tex atg_top_cs atg_top_fw atg_dc_tgen:+quick atg_top_core:+fmt_only"
is_usp=0
case "$GPU_RTL_DIR" in
	*ultrascale*) is_usp=1 ;;
esac
if [ "${1:-}" = -q ]; then
	set -- $(for n in $all; do
		case " $LONG $DIAG " in *" $n "*) ;; *)
			echo "$n"
			if [ "$is_usp" -eq 1 ]; then
				case "$n" in
					atg_rx_bary|atg_rx_frag|atg_rx_pipeline|atg_su_alu|atg_su_lsu|atg_rop_wb|atg_tu_pipeline|atg_rx_frag_vz|atg_rx_frag_eds|atg_su_opd_skip|atg_cp_lc_order|atg_su_cbank_rdy|atg_cp_barrier|atg_tu_dt|atg_tu_msaa_smp)
						echo "$n:noku" ;;
				esac
			fi
		;; esac
	done) $QUICK
elif [ $# -eq 0 ]; then
	set -- $(for n in $all; do
		case " $DIAG " in *" $n "*) ;; *)
			echo "$n"
			if [ "$is_usp" -eq 1 ]; then
				case "$n" in
					atg_su_ids|atg_rx_bary|atg_rx_frag|atg_rx_pipeline|atg_su_alu|atg_su_lsu|atg_rop_wb|atg_tu_pipeline|atg_rx_frag_vz|atg_rx_frag_eds|atg_su_opd_skip|atg_cp_lc_order|atg_su_cbank_rdy|atg_cp_barrier|atg_tu_dt|atg_tu_msaa_smp)
						echo "$n:noku" ;;
				esac
			fi
		;; esac
	done)
fi
bsp_dir=
[ -d boards/bsp ] && bsp_dir=boards/bsp
rtl=$({ find -L $bsp_dir "$GPU_RTL_DIR" -name '*.v' -not -path '*/lib/*' | sort
	find -L "$LIB_RTL_DIR" -name '*.v' | sort
	find -L sim/models -name '*.v' | sort; } | grep -v 'boards/bsp/xilinx7' | { case "$LIB_RTL_DIR" in */dw) cat ;; *) grep -v -E '/dw/' ;; esac; } | { case "$LIB_RTL_DIR" in */dw) cat ;; *) grep -v 'sim/models/dw_sim\.v' ;; esac; })
fail=0
for ent in "$@"; do
	name=${ent%%:*}
	args=
	defines=
	log=$out/$name.log
	tag=
	no_ku=0
	has_ku=0
	if [ "$name" != "$ent" ]; then
		raw_args=$(echo "${ent#*:}" | tr ':' ' ')
		for a in $raw_args; do
			case "$a" in
				asic|ASIC|SYNTH_ASIC)
					defines="$defines -DSYNTH_ASIC"
					no_ku=1
					tag="${tag:+$tag.}asic"
					;;
				ku|KU|SYNTH_KINTEX_ULTRASCALE)
					defines="$defines -DSYNTH_KINTEX_ULTRASCALE"
					has_ku=1
					tag="${tag:+$tag.}ku"
					;;
				noku|NOKU|plain|PLAIN)
					no_ku=1
					tag="${tag:+$tag.}noku"
					;;
				-D*)
					defines="$defines $a"
					[ "$a" = "-DSYNTH_KINTEX_ULTRASCALE" ] && has_ku=1
					tag="${tag:+$tag.}$(echo "${a#-D}" | tr '[:upper:]' '[:lower:]')"
					;;
				*)
					args="${args:+$args }$a"
					tag="${tag:+$tag.}$(echo "${a#+}" | tr '[:upper:]' '[:lower:]')"
					;;
			esac
		done
		log=$out/$name.${tag:-quick}.log
	fi
	case "$name" in
		mp_*|sukuna_*|atg_top_lc_order) ;;
		*)
			if [ "$is_usp" -eq 1 ] && [ "$no_ku" -eq 0 ] && [ "$has_ku" -eq 0 ]; then
				defines="-DSYNTH_KINTEX_ULTRASCALE${defines:+ $defines}"
			fi
			;;
	esac
	if [ "$name" = atg_top_lc_order ]; then
		command -v verilator >/dev/null || { echo "sim: no verilator for $name" >&2; fail=1; continue; }
		t0=$(date +%s)
		# The header is shared with the other testbenches, so one made from another
		# configuration is not replaced here.
		if ! grep -q "config/atg3-gfx-vk10-fpga-xcku5p.mk" include/atg_config.vh 2>/dev/null; then
			echo 'sim: this test needs the board configuration: run "make -B include/atg_config.vh CFG=atg3-gfx-vk10-fpga-xcku5p"' >&2
			echo "FAIL $name (include/atg_config.vh is missing or made from another configuration)"
			fail=1
			continue
		fi
		board_g=$(python3 sim/verilator/atg_xcku5p_params.py) || {
			echo "FAIL $name (board parameter check)"
			fail=1
			continue
		}
		vobj="$out/obj_${name}"
		vbin="$vobj/Vatg_top_lc_order"
		vsrcs=$({ find "$GPU_RTL_DIR" -name '*.v' -not -path '*/lib/*' | sort
			find "$LIB_RTL_DIR" -name '*.v' | sort
			find sim/models/xilinx -name '*.v' | sort; })
		if ! verilator --cc --exe --build -j 2 -O1 \
			-DSYNTH_KINTEX_ULTRASCALE -fno-dedup $defines \
			-Wno-DECLFILENAME -Wno-PINCONNECTEMPTY -Wno-PINMISSING -Wno-UNUSED \
			-Wno-UNDRIVEN -Wno-VARHIDDEN -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-SYNCASYNCNET \
			-Wno-UNOPTFLAT -Wno-TIMESCALEMOD -Wno-BLKSEQ -Wno-INITIALDLY -Wno-CASEINCOMPLETE \
			-Wno-MODDUP -Wno-WIDTH -Wno-LATCH -Wno-COMBDLY -Wno-MULTIDRIVEN -Wno-UNSIGNED -Wno-CMPCONST \
			-Iinclude -I"$GPU_RTL_DIR/rop" \
			--top-module atg_top $board_g \
			-GHAS_DISP=0 -GMS4=0 -GMRT_COUNT=1 -GHAS_HW_WALKER=0 -GHAS_PROT=0 \
			-GHAS_CPU=1 \
			-GCPU_IMEM_INIT='"fw/atg3/images/atg1-cp-kc705.imem.hex"' \
			-GCPU_DMEM_INIT='"fw/atg3/images/atg1-cp-kc705.dmem.hex"' \
			-GAPERTURE_BASE_INIT=131072 -GAPERTURE_LIMIT_INIT=1048576 \
			-Mdir "$vobj" -o "$vbin" \
			-CFLAGS "-I$(pwd)/include -O1" \
			$vsrcs sim/verilator/atg_top_lc_order.cpp >"$out/$name.build" 2>&1; then
			sync
			tail -n 40 "$out/$name.build" >&2
			echo "FAIL $name${tag:+ ($tag)} (verilator build)"
			fail=1
			continue
		fi
		rc=0
		timeout "${SIM_TIMEOUT:-3600}" "$vbin" $args >"$log" 2>&1 || rc=$?
		sync
		t=$(($(date +%s) - t0))
		if [ "$rc" -eq 0 ] && grep -Eq "^PASS ${name}($|[: ])" "$log" && ! grep -q 'FAIL\|ERROR' "$log"; then
			echo "PASS $name${tag:+ ($tag)} (${t} s)"
		else
			grep 'FAIL\|ERROR\|FATAL' "$log" | head -20
			if [ "$rc" -eq 124 ]; then
				echo "FAIL $name${tag:+ ($tag)} (TIMEOUT, rc=$rc, ${t} s, log $log)"
			else
				echo "FAIL $name${tag:+ ($tag)} (rc=$rc, ${t} s, log $log)"
			fi
			fail=1
		fi
		continue
	fi
	tb=$SIM_TB_DIR/${name}_tb.v
	[ -f "$tb" ] || tb=sim/tb/${name}_tb.v
	[ -f "$tb" ] || { echo "sim: no $tb" >&2; fail=1; continue; }
	t0=$(date +%s)
	if [ "$name" = mp_noeth_top ] || [ "$name" = mp_sdio_soc ]; then
		command -v verilator >/dev/null || { echo "sim: no verilator for $name" >&2; fail=1; continue; }
		vobj="$out/obj_${name}${tag:+_$tag}"
		mp_srcs="boards/soc-mp1-xcku5p/lib/moonphaser_clk.v boards/soc-mp1-xcku5p/lib/moonphaser_mig.v boards/soc-mp1-xcku5p/lib/moonphaser_jtag_dbg.v boards/soc-mp1-xcku5p/moonphaser_xcku5p_top.v \
			rtl/soc/mp1/sdio/mp_sdio_crc.v rtl/soc/mp1/sdio/mp_sdio.v \
			rtl/soc/mp1/uart/mp_uart16550.v rtl/soc/mp1/sysregs/mp_sysregs.v rtl/soc/mp1/sysregs/mp_ddr_err_rec.v rtl/soc/mp1/sysregs/mp_fan_pwm_out.v \
			rtl/soc/mp1/bootrom/mp_bootrom.v rtl/soc/mp1/bootrom/mp_ocm.v rtl/soc/mp1/axi/mp_soc_xbar.v \
			rtl/soc/mp1/jtag/mp_jtag_debug.v rtl/soc/mp1/jtag/mp_jtag_ddr_mux.v \
			rtl/soc/mp1/mpu/sukuna_top.v \
			$(find rtl/soc/mp1/mpu/mpu-ultrascale+ "$LIB_RTL_DIR" -name '*.v' | sort)"
		if ! verilator --binary --timing -j 1 -O2 -Mdir "$vobj" \
			-DSYNTH_KINTEX_ULTRASCALE -DMP1_NO_PCIERP_PORTS -fno-dedup $defines $args \
			-Wno-DECLFILENAME -Wno-PINCONNECTEMPTY -Wno-PINMISSING -Wno-UNUSED \
			-Wno-UNDRIVEN -Wno-VARHIDDEN -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-SYNCASYNCNET \
			-Wno-UNOPTFLAT -Wno-TIMESCALEMOD -Wno-BLKSEQ -Wno-INITIALDLY -Wno-CASEINCOMPLETE \
			-Iinclude -Irtl/soc/mp1/mpu/mpu-ultrascale+/include \
			--top-module "${name}_tb" "$tb" $mp_srcs >"$out/$name${tag:+.$tag}.build" 2>&1; then
			sync
			cat "$out/$name${tag:+.$tag}.build" >&2
			missing_header
			echo "FAIL $name${tag:+ ($tag)} (verilator build)"
			fail=1
			continue
		fi
		rc=0
		timeout "${SIM_TIMEOUT:-1500}" "$vobj/V${name}_tb" >"$log" 2>&1 || rc=$?
		sync
		t=$(($(date +%s) - t0))
		if [ "$rc" -eq 0 ] && grep -Eq "^PASS ${name}(_tb)?($|[: ])" "$log" && ! grep -q 'FAIL\|ERROR' "$log"; then
			echo "PASS $name${tag:+ ($tag)} (${t} s)"
		else
			grep 'FAIL\|ERROR\|FATAL' "$log" | head -20
			if [ "$rc" -eq 124 ]; then
				echo "FAIL $name${tag:+ ($tag)} (TIMEOUT, rc=$rc, ${t} s, log $log)"
			else
				echo "FAIL $name${tag:+ ($tag)} (rc=$rc, ${t} s, log $log)"
			fi
			fail=1
		fi
		continue
	fi
	extra=$(sed -n 's/^ \* sim-sources: //p' "$tb")
	vvp_bin="$out/$name${tag:+.$tag}.vvp"
	wflags=
	case "$name" in
		mp_*)     src_list="$extra" ;;
		sukuna_*) src_list="$extra"; wflags="-Wno-sensitivity-entire-array" ;;
		*)        src_list="$rtl $extra" ;;
	esac
	if ! iverilog -g2005 -Wall -Wno-timescale $wflags -I"$GPU_RTL_DIR/rop" -Iinclude -I"$SIM_TB_DIR" -Irtl/soc/mp1/mpu/mpu-ultrascale+/include $defines -s "${name}_tb" \
		-o "$vvp_bin" "$tb" $src_list 2>"$out/$name.build"; then
		sync
		cat "$out/$name.build" >&2
		missing_header
		echo "FAIL $name (build)"
		fail=1
		continue
	fi
	sync
	if [ -s "$out/$name.build" ]; then
		cat "$out/$name.build" >&2
		echo "FAIL $name (iverilog warnings)"
		fail=1
		continue
	fi
	# $args is split on purpose: one word per plusarg.
	rc=0
	timeout "${SIM_TIMEOUT:-1500}" vvp -n "$vvp_bin" +seed="${SEED:-1}" $args \
		>"$log" 2>&1 || rc=$?
	sync
	t=$(($(date +%s) - t0))
	disp_args="${defines:+$defines }${args}"
	disp_args=$(echo "$disp_args" | sed 's/^[ ]*//; s/[ ]*$//')
	case " $DIAG " in
		*" $name "*)
			if [ "$rc" -eq 0 ] && ! grep -q 'FAIL\|ERROR\|FATAL' "$log"; then
				echo "DIAG $name${disp_args:+ ($disp_args)} (${t} s, diagnostic only, not counted as PASS)"
			elif [ "$rc" -eq 124 ]; then
				echo "FAIL $name${disp_args:+ ($disp_args)} (TIMEOUT, rc=$rc, ${t} s, log $log)"
				fail=1
			else
				grep 'FAIL\|ERROR\|FATAL' "$log" | head -20
				echo "FAIL $name${disp_args:+ ($disp_args)} (rc=$rc, ${t} s, log $log)"
				fail=1
			fi
			continue
			;;
	esac
	if [ "$rc" -eq 0 ] && grep -Eq "^PASS ${name}(_tb)?($|[: ])" "$log" && ! grep -q 'FAIL\|ERROR' "$log"; then
		echo "PASS $name${disp_args:+ ($disp_args)} (${t} s)"
	else
		grep 'FAIL\|ERROR\|FATAL' "$log" | head -20
		if [ "$rc" -eq 124 ]; then
			echo "FAIL $name${disp_args:+ ($disp_args)} (TIMEOUT, rc=$rc, ${t} s, log $log)"
		else
			echo "FAIL $name${disp_args:+ ($disp_args)} (rc=$rc, ${t} s, log $log)"
		fi
		fail=1
	fi
done
exit $fail
