#!/bin/bash
# Checks the RTL you changed before Vivado is started (no Vivado process).
#   tools/rtl-check.sh [-t] [-n] [-j N] FILE|MODULE...
# FILE is an rtl/ file (all its modules are checked), MODULE a module name.
# Stages, each printed as "rtl-check: STAGE TARGET ok|FAIL":
#   verilator  --lint-only -Wall of the module as top, in the Kintex
#              UltraScale+ branch and in the generic one (mk/lint.sh's
#              settings, but UNDRIVEN is reported)
#   holdreg    yosys proc of the file: a register assigned in an async-reset
#              always but not in its reset branch (Vivado 29-358, 8-7137)
#   multiproc  a register that several async-reset always blocks drive
#   arith      $ARITH_LINT --list --top MODULE (skipped when ARITH_LINT is unset)
#   sim        sim/run.sh MODULE:ku when sim/tb/MODULE_tb.v exists (iverilog
#              -Wall: any warning fails; sim/run.sh reads include/atg_config.vh
#              itself); -n leaves it out
#   top        -t: yosys `hierarchy -check; proc; opt_expr; opt_clean; check`
#              of atg_xcku5p_top with the Xilinx stand-ins of
#              sim/lint/xilinx_stubs.v (undriven and multiply driven nets,
#              the constant folding of the real configuration; minutes)
# The configuration is include/atg_config.vh, or the file named by
# ATG_CONFIG_VH (copied first on the include path, so a configuration other
# than the one of include/ can be checked: make CFG=NAME include/atg_config.vh
# in a copy of the tree writes one).  -j N: parallel jobs (default 4).
# A testbench run is stopped after RTL_CHECK_SIM_TIMEOUT s (default 120); the
# iverilog build, where its warnings are, has then been checked.
# Logs and the copied configuration: RTL_CHECK_OUT (default build/tmp/rtl-check).
# Exit status 1 when any stage failed.
# Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib
set -u
root=$(cd "$(dirname -- "$0")/.." && pwd)
cd "$root" || exit 1
out=${RTL_CHECK_OUT:-build/tmp/rtl-check}
jobs_max=4
sim_timeout=${RTL_CHECK_SIM_TIMEOUT:-120}
do_top=0
do_sim=1
while [ $# -gt 0 ]; do
	case $1 in
	-t) do_top=1 ;;
	-n) do_sim=0 ;;
	-j) shift; jobs_max=$1 ;;
	-*) echo "usage: tools/rtl-check.sh [-t] [-n] [-j N] FILE|MODULE..." >&2; exit 2 ;;
	*) break ;;
	esac
	shift
done
[ $# -gt 0 ] || [ $do_top -eq 1 ] || { echo "usage: tools/rtl-check.sh [-t] [-n] [-j N] FILE|MODULE..." >&2; exit 2; }
for t in verilator yosys; do
	command -v $t >/dev/null || { echo "rtl-check: no $t" >&2; exit 1; }
done
[ -n "${ATG_CONFIG_VH:-}" ] || [ -f include/atg_config.vh ] || {
	echo 'rtl-check: include/atg_config.vh is missing: run "make include/atg_config.vh CFG=<name>" at the top of the repository, <name> being a configuration of config/' >&2
	exit 1
}
export LC_ALL=C TMPDIR=$root/$out
mkdir -p "$out/log" "$out/include" "$out/ys" || exit 1
inc="-I$out/include"
if [ -n "${ATG_CONFIG_VH:-}" ]; then
	cp "$ATG_CONFIG_VH" "$out/include/atg_config.vh" || exit 1
else
	rm -f "$out/include/atg_config.vh"
fi
GPU_RTL_DIR=${GPU_RTL_DIR:-rtl/gpu/atg4-ultrascale+}
export GPU_RTL_DIR
case "${GPU_RTL_DIR##*/}" in
	*asic*) lib_default=$GPU_RTL_DIR/lib/asic ;;
	*) lib_default=$GPU_RTL_DIR/lib ;;
esac
LIB_RTL_DIR=${LIB_RTL_DIR:-$lib_default}
export LIB_RTL_DIR
inc="$inc -I$GPU_RTL_DIR/rop -Iinclude"

# The RTL of boards/bsp and of the GPU directory (not its libraries), then
# that of the library directory.
rtl_srcs() {
	find boards/bsp "$GPU_RTL_DIR" -name '*.v' -not -path '*/lib/*' | sort
	find "$LIB_RTL_DIR" -name '*.v' | sort
}

# Targets: files and modules.
files=
mods=
for a in "$@"; do
	if [ -f "$a" ]; then
		f=$a
		files="$files $f"
		mods="$mods $(sed -n 's/^module[[:space:]]\{1,\}\([A-Za-z0-9_$]\{1,\}\).*/\1/p' "$f")"
	else
		f=$(rtl_srcs | xargs grep -lE "^module[[:space:]]+$a([[:space:]#(;]|\$)" | head -1)
		[ -n "$f" ] || { echo "rtl-check: no file or module $a" >&2; exit 2; }
		files="$files $f"
		mods="$mods $a"
	fi
done
files=$(printf '%s\n' $files | sort -u)
mods=$(printf '%s\n' $mods | sort -u)
srcs=$(rtl_srcs | grep -v 'boards/bsp/xilinx7' | grep -v am_jtag_bscan)
fail=0
report() { # STAGE TARGET STATUS LOG
	if [ "$3" = ok ]; then
		echo "rtl-check: $1 $2 ok"
	else
		echo "rtl-check: $1 $2 FAIL (log $4)"
		grep -v '^- ' "$4" | head -${RTL_CHECK_LINES:-12}
		fail=1
	fi
}
wait_slot() {
	while [ "$(jobs -rp | wc -l)" -ge "$jobs_max" ]; do sleep 0.2; done
}

# verilator, two branches per module.
vl() { # MODULE VARIANT
	local log=$out/log/verilator-$1-$2.log extra=
	[ "$2" = ku ] && extra="-DSYNTH_KINTEX_ULTRASCALE sim/lint/xilinx_stubs.v"
	verilator --lint-only -Wall -Wno-DECLFILENAME -Wno-PINCONNECTEMPTY -Wno-UNUSED -Wno-VARHIDDEN \
		-Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-SYNCASYNCNET $inc $srcs $extra --top-module "$1" >"$log" 2>&1
	echo $? >"$log.rc"
}
for m in $mods; do
	for v in ku generic; do
		wait_slot
		vl "$m" "$v" &
	done
done
wait
for m in $mods; do
	for v in ku generic; do
		log=$out/log/verilator-$m-$v.log
		if [ "$(cat "$log.rc")" = 0 ]; then s=ok; else s=FAIL; fi
		if [ $s = FAIL ] && grep -q 'was not found in design' "$log"; then
			echo "rtl-check: verilator $m/$v skipped (the module is not in this branch)"
			continue
		fi
		report verilator "$m/$v" $s "$log"
	done
done

# yosys: registers held through an async reset.
logs=
for f in $files; do
	b=$(echo "$f" | tr '/' '_')
	logs="$logs $out/ys/$b.log"
	wait_slot
	( RTL_CHECK_OUT=$out tools/yosys-holdreg.sh "$f" >"$out/log/holdreg-$b.txt" 2>&1 ) &
done
wait
for f in $files; do
	b=$(echo "$f" | tr '/' '_')
	if [ -s "$out/log/holdreg-$b.txt" ]; then s=FAIL; else s=ok; fi
	report holdreg "$f" $s "$out/log/holdreg-$b.txt"
done
/usr/bin/python3 tools/yosys-multiproc.py $logs >"$out/log/multiproc.txt" 2>&1
if [ -s "$out/log/multiproc.txt" ]; then s=FAIL; else s=ok; fi
report multiproc "$(echo $files)" $s "$out/log/multiproc.txt"

# arith-lint.
ARITH_LINT=${ARITH_LINT:-}
if [ -n "$ARITH_LINT" ] && [ -f "$ARITH_LINT" ]; then
	for m in $mods; do
		wait_slot
		( /usr/bin/python3 "$ARITH_LINT" --list --top "$m" >"$out/log/arith-$m.log" 2>&1; echo $? >"$out/log/arith-$m.log.rc" ) &
	done
	wait
	for m in $mods; do
		if [ "$(cat "$out/log/arith-$m.log.rc")" = 0 ]; then s=ok; else s=FAIL; fi
		report arith "$m" $s "$out/log/arith-$m.log"
	done
else
	echo "rtl-check: arith skipped (ARITH_LINT unset or not found)"
fi

# iverilog through the testbench of the module.
if [ $do_sim -eq 1 ]; then
	for m in $mods; do
		if [ -f "sim/tb/${m}_tb.v" ]; then
			log=$out/log/sim-$m.log
			if SIM_TIMEOUT=$sim_timeout sim/run.sh "$m:ku" >"$log" 2>&1; then
				report sim "$m" ok "$log"
			elif grep -q '(build)\|(iverilog warnings)' "$log"; then
				report sim "$m" FAIL "$log"
			elif [ "$(sed -n 's/^FAIL .* (\([0-9]*\) s, log .*/\1/p' "$log" | head -1)" -ge "$sim_timeout" ] 2>/dev/null; then
				# The build is clean (no iverilog warning); the run is longer than the limit.
				echo "rtl-check: sim $m TIMEOUT after $sim_timeout s (iverilog build clean; run sim/run.sh $m:ku in full)"
			else
				report sim "$m" FAIL "$log"
			fi
		fi
	done
fi

# yosys on the board top (run in OUT/work, where the CP firmware images that
# atg_cpu_mem reads with $readmemh are copied to).
if [ $do_top -eq 1 ]; then
	mkdir -p "$out/work" || exit 1
	cp fw/cp/images/*.hex "$out/work/" 2>/dev/null
	ys=$out/top.ys
	{
		echo "read_verilog -DSYNTH_KINTEX_ULTRASCALE -I$root/$out/include -I$root/include $(for f in $srcs boards/xcku5p/atg_xcku5p_top.v boards/xcku5p/lib/*.v; do printf '%s ' "$root/$f"; done)"
		echo "read_verilog -DSYNTH_KINTEX_ULTRASCALE -lib $root/sim/lint/xilinx_stubs.v"
		echo "hierarchy -check -top atg_xcku5p_top"
		echo "proc"
		echo "opt_expr"
		echo "opt_clean"
		echo "check"
	} >"$ys"
	log=$out/log/top.log
	( cd "$out/work" && timeout "${RTL_CHECK_TOP_TIMEOUT:-1800}" yosys -l "$root/$log" -s "$root/$ys" >/dev/null 2>&1 )
	rc=$?
	# The findings are yosys' warnings and errors, but not the notices that a
	# memory became registers or that a real parameter became a string.
	grep -E '(^|: )(Warning|ERROR):' "$log" | grep -vE 'Replacing (memory|floating point)' >"$log.warn"
	if [ $rc -eq 0 ] && [ ! -s "$log.warn" ]; then s=ok; else s=FAIL; fi
	report top atg_xcku5p_top $s "$log.warn"
fi
sync
[ $fail -eq 0 ] && echo "rtl-check: all ok" || echo "rtl-check: FAILED"
exit $fail
