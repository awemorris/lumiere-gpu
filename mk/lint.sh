#!/bin/sh
# Lints the RTL with Verilator (-Wall, zero warnings expected): every module
# of the GPU, its library and boards/bsp as its own top, and atg_top in its
# defaults (32-byte lines, 64-bit AXI) and in the KC705's shapes (64-byte
# lines, 512-bit AXI, and the block sets of design §3.6 and §7.6).  Exit
# status 1 on any warning.
#   mk/lint.sh
# Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib
set -u
root=$(cd "$(dirname -- "$0")/.." && pwd)
cd "$root" || exit 1
mkdir -p build && lint_tmp=$(mktemp -d build/lint.XXXXXX) || exit 1
trap 'rm -rf "$lint_tmp"; sync' EXIT
LC_ALL=C
export LC_ALL
command -v verilator >/dev/null || { echo "lint: no verilator" >&2; exit 1; }
[ -f include/atg_config.vh ] || {
	echo 'lint: include/atg_config.vh is missing: run "make include/atg_config.vh CFG=<name>" at the top of the repository, <name> being a configuration of config/' >&2
	exit 1
}
GPU_RTL_DIR=${GPU_RTL_DIR:-rtl/gpu/atg3-ultrascale+}
case "${GPU_RTL_DIR##*/}" in
	*asic*) lib_default=$GPU_RTL_DIR/lib/asic ;;
	*) lib_default=$GPU_RTL_DIR/lib ;;
esac
LIB_RTL_DIR=${LIB_RTL_DIR:-$lib_default}
# The RTL of boards/bsp and of the GPU directory $1 (not its libraries), then
# that of the library directory $2.
rtl_srcs() {
	find boards/bsp "$1" -name '*.v' -not -path '*/lib/*' | sort
	find "$2" -name '*.v' | sort
}
srcs=$(rtl_srcs "$GPU_RTL_DIR" "$LIB_RTL_DIR" | grep -v 'boards/bsp/xilinx7' | grep -v 'am_jtag_bscan')
stubs=sim/lint/xilinx_stubs.v
extra_stubs=
case "$LIB_RTL_DIR" in
	*xilinx7*|*ultrascale+*) extra_stubs=$stubs ;;
esac
fail=0
run() {
	name=$1
	shift
	# Avoid passing xilinx_stubs.v twice when caller already specifies it
	need_stubs=$extra_stubs
	for _a in "$@"; do
		if [ "$_a" = "$stubs" ]; then
			need_stubs=
			break
		fi
	done
	# SYNCASYNCNET disabled: am_* wrappers use sync reset while main design uses async reset per policy
	if out=$(verilator --lint-only -Wall -Wno-DECLFILENAME -Wno-PINCONNECTEMPTY -Wno-UNUSED -Wno-UNDRIVEN -Wno-VARHIDDEN -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-SYNCASYNCNET ${LINT_PRE_INC:-} -I"$GPU_RTL_DIR/rop" -Iinclude $srcs $need_stubs "$@" 2>&1); then
		sync
		echo "lint: $name clean"
	else
		sync
		echo "$out" | grep -v '^- ' >&2
		echo "lint: $name FAILED" >&2
		fail=1
	fi
}
for f in $srcs; do
	m=$(basename "$f" .v)
	case "$m" in
	*_us+)
		m="${m%_us+}_usp"
		;;
	esac
	case "$m" in
	atg_su_quadrant16|atg_su_fabric_n16|atg_su_fabric_n32|atg_su_fabric_n64|atg_su_fabric_n128)
		fab_srcs=$(printf '%s\n' $srcs | grep -v '/atg_su_tile\.v$')
		# The tile is linted in its own pass; here only its declaration is used,
		# with the width warnings on, so that a wrong connection is found.
		tile_stub=$lint_tmp/atg_su_tile.v
		{ echo '`default_nettype none'
		  sed -n '/^module atg_su_tile/,/^);/p' "$(printf '%s\n' $srcs | grep '/atg_su_tile\.v$')"
		  echo endmodule; } > "$tile_stub"
		if out=$(verilator --lint-only -Wall -Wno-DECLFILENAME -Wno-PINCONNECTEMPTY -Wno-UNUSED -Wno-UNDRIVEN -Wno-VARHIDDEN -Wno-SYNCASYNCNET -I"$GPU_RTL_DIR/rop" -Iinclude $fab_srcs "$tile_stub" $extra_stubs --top-module "$m" 2>&1); then
			sync
			echo "lint: $m clean"
		else
			sync
			echo "$out" | grep -v '^- ' >&2
			echo "lint: $m FAILED" >&2
			fail=1
		fi
		;;
	*)
		run "$m" --top-module "$m"
		;;
	esac
done
run "am_jtag_bscan (generic)" sim/lint/xilinx_stubs.v boards/bsp/generic/am_jtag_bscan.v --top-module am_jtag_bscan
run "am_jtag_bscan (xilinx7)" -DSYNTH_KINTEX7 sim/lint/xilinx_stubs.v boards/bsp/xilinx7/am_jtag_bscan.v --top-module am_jtag_bscan
run "am_mul (SYNTH_KINTEX7)" -DSYNTH_KINTEX7 sim/lint/xilinx_stubs.v --top-module am_mul
run "am_mul (SYNTH_KINTEX_ULTRASCALE)" -DSYNTH_KINTEX_ULTRASCALE sim/lint/xilinx_stubs.v --top-module am_mul
run "am_shift (SYNTH_ASIC)" -DSYNTH_ASIC --top-module am_shift
run "am_shift (SYNTH_KINTEX7)" -DSYNTH_KINTEX7 sim/lint/xilinx_stubs.v --top-module am_shift
run "am_shift (SYNTH_KINTEX_ULTRASCALE)" -DSYNTH_KINTEX_ULTRASCALE sim/lint/xilinx_stubs.v --top-module am_shift
run "am_dot (SYNTH_KINTEX_ULTRASCALE)" -DSYNTH_KINTEX_ULTRASCALE sim/lint/xilinx_stubs.v --top-module am_dot
# The format table of include/atg_fmt_info.vh for any format value, through
# a lint-only top (sim/lint/atg_fmt_lint.v).
run "atg_fmt functions (lint top)" --top-module atg_fmt_lint sim/lint/atg_fmt_lint.v
run "atg_top (defaults: 32-byte lines, 64-bit AXI)" --top-module atg_top
kc="-GLINE_BYTES=64 -GLINE_SHIFT=6 -GDATA_W=512 -GS_ID_W=4 -GS_LEN_W=8"
run "atg_top (KC705: 64-byte lines, 512-bit AXI)" --top-module atg_top $kc
kcsu="-GHAS_CPU=1 -GCPU_IMEM_WORDS=32768 -GCPU_DMEM_WORDS=16384 -GHAS_VF=1 -GHAS_RX=1 -GHAS_TU=1 -GHAS_ROP=1 -GHAS_DISP=1 -GDC_HAS_I2C=1 -GDC_PX_FMT=1 -GHAS_JTAG=1 -GMS4=1
	-GROP_STENCIL=1 -GSU_NPHYS=4 -GSU_GRP_W=3 -GSU_NREGS=64 -GSU_SB_ENTRIES=8 -GSU_SBE_W=3
	-GSU_PACKED=1 -GSU_SUBGROUP=1 -GSU_FRAG_RESERVE=2 -GSU_LDS_BYTES=16384 -GSU_VARY_WORDS=64"
run "atg_top (KC705 raster/compute, 1 SU)" --top-module atg_top $kc $kcsu -GNSU=1
run "atg_top (KC705 raster/compute, 4 SUs)" --top-module atg_top $kc $kcsu -GNSU=4
# The SU of NPHYS 8 (the ASIC's and a larger FPGA's) in the same shape.
kcsu8=$(echo "$kcsu" | sed 's/-GSU_NPHYS=4 -GSU_GRP_W=3/-GSU_NPHYS=8 -GSU_GRP_W=2/')
run "atg_top (KC705, 1 SU of NPHYS 8)" --top-module atg_top $kc $kcsu8 -GNSU=1
main_gpu=$GPU_RTL_DIR
main_srcs=$srcs
# The board tops, with lint-only stand-ins for the Xilinx primitives
# (sim/lint/xilinx_stubs.v).  PINMISSING: primitive pins left open on
# purpose; PINCONNECTEMPTY: atg_top outputs a board does not use.
# -fno-dedup: Verilator 5.032's V3Gate dedup aborts with an internal error
# ("Consumer doesn't match lhs of assign") on atg_kc705_top once the
# SU <-> TU link is live; dedup is an optimisation, the
# lint checks are the same.
for f in boards/*/*.v; do
	t=$(basename "$f" .v)
	b=$(dirname "$f")
	if [ "$t" = "moonphaser_xcku5p_top" ]; then
		mp1_srcs=$({ find rtl/gpu/atg3-ultrascale+ -name '*.v' -not -path '*/lib/*'
			find rtl/soc/mp1 rtl/gpu/atg3-ultrascale+/lib "$b"/lib -name '*.v'; } | grep -v '/mpu-asic/' | sort)
		if out=$(verilator --lint-only -Wall -Wno-DECLFILENAME -Wno-PINCONNECTEMPTY -Wno-PINMISSING -Wno-UNUSED -Wno-UNDRIVEN -Wno-VARHIDDEN -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-SYNCASYNCNET -fno-dedup \
			-DSYNTH_KINTEX_ULTRASCALE -GENABLE_GPU=0 \
			-Iinclude -Irtl/gpu/atg3-ultrascale+/rop -Irtl/soc/mp1/mpu/mpu-ultrascale+/include \
			--top-module "$t" "$f" boards/bsp/generic/am_jtag_regs.v $mp1_srcs "$stubs" 2>&1); then
			sync
			echo "lint: $t (board top) clean"
		else
			sync
			echo "$out" | grep -v '^- ' >&2
			echo "lint: $t (board top) FAILED" >&2
			fail=1
		fi
		continue
	fi
	extra_def=
	extra_inc=
	GPU_RTL_DIR=$main_gpu
	srcs=$main_srcs
	if [ "$t" = "atg_xcku5p_top" ]; then
		extra_def=-DSYNTH_KINTEX_ULTRASCALE
		sed -E \
			-e 's/^`define CFG_DC_ENABLE_CURSOR 1$/`define CFG_DC_ENABLE_CURSOR 0/' \
			-e 's/^`define CFG_FMT_ENABLE_RGB565 1$/`define CFG_FMT_ENABLE_RGB565 0/' \
			-e 's/^`define CFG_TU_ENABLE_BILINEAR 1$/`define CFG_TU_ENABLE_BILINEAR 0/' \
			-e 's/^`define CFG_ENABLE_TRILINEAR 1$/`define CFG_ENABLE_TRILINEAR 0/' \
			-e 's/^`define CFG_ENABLE_3D_CUBE 1$/`define CFG_ENABLE_3D_CUBE 0/' \
			-e 's/^`define CFG_ENABLE_BC 1$/`define CFG_ENABLE_BC 0/' \
			-e 's/^`define CFG_ENABLE_ETC2 1$/`define CFG_ENABLE_ETC2 0/' \
			-e 's/^`define CFG_TU_ENABLE_FFILT 1$/`define CFG_TU_ENABLE_FFILT 0/' \
			include/atg_config.vh > "$lint_tmp/atg_config.vh"
		extra_inc="-I$lint_tmp"
	elif [ "$t" = "atg_kc705_top" ]; then
		# The board builds the xilinx7 trees (its Makefile), so lint those.
		extra_def=-DSYNTH_KINTEX7
		GPU_RTL_DIR=rtl/gpu/atg3-xilinx7
		srcs=$(rtl_srcs "$GPU_RTL_DIR" "$GPU_RTL_DIR/lib" | grep -v 'boards/bsp/xilinx7' | grep -v 'am_jtag_bscan')
	fi
	LINT_PRE_INC=$extra_inc run "$t (board top)" $extra_def --top-module "$t" -Wno-PINMISSING -Wno-PINCONNECTEMPTY -fno-dedup \
		"$f" $(ls "$b"/lib/*.v 2>/dev/null) sim/lint/xilinx_stubs.v
done
exit $fail
