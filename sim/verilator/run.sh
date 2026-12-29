#!/bin/sh
# Builds and runs the Verilator system harness (harness.cpp around atg_top
# in the KC705's shape: 64-byte lines, 512-bit AXI, the KC705's SU) in
# seven modes: the basic one (registers, the blitter, the ring), the
# raster, shaded, textured, multisampling, compute and Vulkan 1.0 core
# scenes.  Output under build/verilator/ (not in git).
#   sim/verilator/run.sh [MODE...]   (no MODE: all; MODE basic, raster,
#                                     shade, tex, msaa, compute, core)
# Prints "PASS verilator" (basic) and "PASS verilator MODE" on success.
# Timeout: 900 s for each build, 600 s for each run.
# Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib
set -eu
trap 'sync' EXIT
root=$(cd "$(dirname -- "$0")/../.." && pwd)
cd "$root"
LC_ALL=C
export LC_ALL
out=$root/build/verilator
mkdir -p "$out"
command -v verilator >/dev/null || { echo "verilator: not installed" >&2; exit 1; }
[ -f include/atg_config.vh ] || {
	echo 'verilator: include/atg_config.vh is missing: run "make include/atg_config.vh CFG=<name>" at the top of the repository, <name> being a configuration of config/' >&2
	exit 1
}

# The KC705's shape (boards/kc705/atg_kc705_top.v), without the display
# and JTAG, which the harness does not drive.  The GHCI 1.0 scene modes
# run with the CP firmware and HW MMU walker (matching include/atg_config.vh).
KC="-GLINE_BYTES=64 -GLINE_SHIFT=6 -GDATA_W=512 -GHAS_L2=0 -GHAS_DISP=0"
SU="-GNSU=1 -GSU_NPHYS=4 -GSU_GRP_W=3 -GSU_NREGS=64 -GSU_SB_ENTRIES=8 -GSU_SBE_W=3
	-GSU_PACKED=1 -GSU_SUBGROUP=1 -GSU_FRAG_RESERVE=2 -GSU_LDS_BYTES=16384 -GSU_VARY_WORDS=64"
GFX="-GHAS_VF=1 -GHAS_RX=1 -GHAS_TU=1 -GHAS_ROP=1 -GROP_STENCIL=1"
FW='-GHAS_HW_WALKER=1 -GHAS_CPU=1 -GCPU_IMEM_WORDS=32768 -GCPU_DMEM_WORDS=16384
	-GCPU_IMEM_INIT="fw/atg3/images/atg1-cp-kc705.imem.hex"
	-GCPU_DMEM_INIT="fw/atg3/images/atg1-cp-kc705.dmem.hex"'
FW_FLAT='-GHAS_HW_WALKER=0 -GHAS_PROT=0 -GHAS_CPU=1 -GCPU_IMEM_WORDS=32768 -GCPU_DMEM_WORDS=16384
	-GCPU_IMEM_INIT="fw/atg3/images/atg1-cp-kc705.imem.hex"
	-GCPU_DMEM_INIT="fw/atg3/images/atg1-cp-kc705.dmem.hex"
	-GAPERTURE_BASE_INIT=131072 -GAPERTURE_LIMIT_INIT=1048576'

CFG_BILINEAR=1
CFG_FFILT=1
CFG_ROP_PACK=1
CFG_EARLY_Z=1
CFG_DEPTH32F=1
if [ -f "$root/config.mk" ]; then
	while IFS='=' read -r key val || [ -n "$key" ]; do
		key=$(echo "$key" | tr -d '[:space:]')
		val=$(echo "$val" | tr -d '[:space:]')
		case "$key" in
		CONFIG_TU_ENABLE_BILINEAR) CFG_BILINEAR=$val ;;
		CONFIG_TU_ENABLE_FFILT)    CFG_FFILT=$val ;;
		CONFIG_ROP_ENABLE_PACK)    CFG_ROP_PACK=$val ;;
		CONFIG_RX_ENABLE_EARLY_Z)  CFG_EARLY_Z=$val ;;
		CONFIG_FMT_ENABLE_DEPTH32F) CFG_DEPTH32F=$val ;;
		esac
	done < "$root/config.mk"
fi
CFG_CFLAGS="-DCFG_TU_ENABLE_BILINEAR=$CFG_BILINEAR -DCFG_TU_ENABLE_FFILT=$CFG_FFILT -DCFG_ROP_ENABLE_PACK=$CFG_ROP_PACK -DCFG_ENABLE_EARLY_Z=$CFG_EARLY_Z"
CFG_VFLAGS="$CFG_CFLAGS -DCFG_RX_ENABLE_CPOLY=1 -DCFG_FMT_ENABLE_DEPTH32F=$CFG_DEPTH32F -DCFG_ENABLE_ARRAY=1 -DCFG_ENABLE_3D_CUBE=1 -DCFG_ENABLE_SEAMLESS_CUBE=1 -DCFG_ENABLE_TRILINEAR=1 -DCFG_TU_ENABLE_MIPMAP=1"

# build NAME DEFINE PARAMS...: the harness as build/verilator/atg_top_NAME, then its run.
GPU_RTL_DIR=${GPU_RTL_DIR:-rtl/gpu/atg4-ultrascale+}
case "${GPU_RTL_DIR##*/}" in
	*asic*) lib_default=$GPU_RTL_DIR/lib/asic ;;
	*) lib_default=$GPU_RTL_DIR/lib ;;
esac
LIB_RTL_DIR=${LIB_RTL_DIR:-$lib_default}
VERILATOR_JOBS=${VERILATOR_JOBS:-4}
build() {
	name=$1
	def=$2
	shift 2
	timeout 900 verilator --cc --exe --build -j "$VERILATOR_JOBS" -Wall -Wno-DECLFILENAME -Wno-PINCONNECTEMPTY -Wno-UNUSED -Wno-UNDRIVEN -Wno-VARHIDDEN -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-SYNCASYNCNET -I"$GPU_RTL_DIR/rop" -Iinclude $CFG_VFLAGS \
		--top-module atg_top $KC "$@" -Mdir "$out/obj-$name" -o "$out/atg_top_$name" \
		-CFLAGS "-I$root/include -O1 $def $CFG_CFLAGS" \
		$({ find boards/bsp "$GPU_RTL_DIR" -name '*.v' -not -path '*/lib/*' | sort; find "$LIB_RTL_DIR" -name '*.v' | sort; } | grep -v 'boards/bsp/xilinx7') "$root/sim/verilator/harness.cpp" \
		>"$out/build-$name.log" 2>&1 || {
		sync
		tail -30 "$out/build-$name.log" >&2
		echo "FAIL verilator $name (build, log $out/build-$name.log)"
		exit 1
	}
	sync
	timeout 600 "$out/atg_top_$name"
	sync
}

# $SU, $GFX and $FW are split on purpose: one word per -G.
for m in ${*:-basic raster shade tex msaa compute core}; do
	case $m in
	# The registers, GHCI 1.0 FILL_BUFFER/COPY_IMAGE/BLIT/FENCE through the ring with CPFW.
	basic) build basic "" -GNSU=0 -GHAS_VF=0 -GHAS_RX=0 -GHAS_TU=0 -GHAS_ROP=0 -GHAS_BLT=1 -GBLT_BLEND=1 -GBLT_TILE=1 -GBLT_SCALE=1 $FW ;;
	# The raster scene: VF, SU, RX, ROP, CPFW, the colour buffer to a PNG.
	raster) build raster -DRASTER -GHAS_VF=1 -GHAS_RX=1 -GHAS_TU=0 -GHAS_ROP=1 $SU $FW_FLAT ;;
	# The shaded scene: VF, SU, RX, ROP, CPFW, the colour buffer to a PNG.
	shade) build shade -DSHADE -GHAS_VF=1 -GHAS_RX=1 -GHAS_TU=0 -GHAS_ROP=1 $SU $FW_FLAT ;;
	# The textured scene: VF, SU, RX, TU, ROP, CPFW, the colour buffer to a PNG.
	tex) build tex -DTEX $GFX $SU $FW_FLAT ;;
	# The multisampling scene (MS4), CPFW, the resolved image to a PNG.
	msaa) build msaa -DMSAA $GFX $SU $FW_FLAT -GMS4=1 -GRX_ENABLE_MSAA=1 -GRX_MSAA_SAMPLES=4 -GBLT_TILE=1 ;;
	# The compute scene: GSI1 programs dispatched through the ring, CPFW,
	# the memory against the reference model gsi1model, an ISA fault.
	compute) build compute -DCOMPUTE -GHAS_VF=0 -GHAS_RX=0 -GHAS_TU=0 -GHAS_ROP=0 $SU $FW_FLAT -GAPERTURE_BASE_INIT=0 -GAPERTURE_LIMIT_INIT=1048576 ;;
	# The Vulkan 1.0 core scene (CAPS[30], reference scene generator rx-core-scene).
	core) build core -DCORE $GFX $SU $FW_FLAT -GMS4=1 -GRX_ENABLE_MSAA=1 -GRX_MSAA_SAMPLES=4 -GBLT_TILE=1 -GHAS_ETC=1 -GMRT_COUNT=4 -GHAS_FFILT=1 -GHAS_ROP_PACK=1 -GHAS_ROP_FBLEND=1 -GTU_BILINEAR=1 -GHAS_FMT_RGB565=1 -GROP_ENABLE_DEPTH16=1 -GROP_ENABLE_DEPTH32F=1 ;;
	*) echo "verilator: no mode $m" >&2; exit 1 ;;
	esac
done
