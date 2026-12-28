#!/bin/sh
# Amaterrace GPU
# Copyright (C) 2026 Awe Morris
# SPDX-License-Identifier: Zlib
#
# Builds and runs the bubble count and directed sequence suite under
# directed sequences) verifier on real atg_cpu + atg_cp_state + atg_cp_caps +
# atg_cp_prot with -DSYNTH_KINTEX_ULTRASCALE.
# Optional overrides for mutation checks:
#   OUT_DIR=...  CORE_SRC=...  WIN_SRC=...  ALU_SRC=...
set -eu
trap 'sync' EXIT
root=$(cd "$(dirname -- "$0")/../.." && pwd)
cd "$root"

out="${OUT_DIR:-$root/build/rv32/directed}"
mkdir -p "$out"

GPU_RTL="$root/rtl/gpu/atg3-ultrascale+"
CORE_SRC="${CORE_SRC:-$GPU_RTL/cp/atg_cpu_core.v}"
WIN_SRC="${WIN_SRC:-$GPU_RTL/cp/atg_cpu_win.v}"
ALU_SRC="${ALU_SRC:-$GPU_RTL/cp/atg_cpu_alu.v}"

verilator --cc --exe --build -j 2 -O2 \
	-DSYNTH_KINTEX_ULTRASCALE \
	-Wno-DECLFILENAME -Wno-PINCONNECTEMPTY -Wno-PINMISSING -Wno-UNUSED \
	-Wno-UNDRIVEN -Wno-VARHIDDEN -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC \
	-Wno-SYNCASYNCNET -Wno-UNOPTFLAT -Wno-TIMESCALEMOD -Wno-UNSIGNED \
	-I"$root/include" -I"$GPU_RTL/rop" \
	--top-module rv32_directed_wrap \
	-Mdir "$out/obj" -o "$out/rv32_directed" \
	-CFLAGS "-O2 -std=c++17 -I$root/include -I$root/sim/rv32" \
	"$root/sim/rv32/rv32_directed_wrap.v" \
	"$GPU_RTL/cp/atg_cpu.v" \
	"$CORE_SRC" \
	"$GPU_RTL/cp/atg_cpu_fetch.v" \
	"$GPU_RTL/cp/atg_cpu_dec.v" \
	"$ALU_SRC" \
	"$GPU_RTL/cp/atg_cpu_muldiv.v" \
	"$GPU_RTL/cp/atg_cpu_mem.v" \
	"$WIN_SRC" \
	"$GPU_RTL/cp/atg_cpu_dma.v" \
	"$GPU_RTL/cp/atg_cpu_fw.v" \
	"$GPU_RTL/cp/atg_cp_state.v" \
	"$GPU_RTL/cp/atg_cp_caps.v" \
	"$GPU_RTL/cp/atg_cp_prot.v" \
	"$GPU_RTL/lib/arith/am_add.v" \
	"$GPU_RTL/lib/arith/am_sub.v" \
	"$GPU_RTL/lib/arith/am_addsub.v" \
	"$GPU_RTL/lib/arith/am_shift.v" \
	"$GPU_RTL/lib/arith/am_mul_us.v" \
	"$GPU_RTL/lib/arith/am_dot.v" \
	"$root/sim/rv32/rv32_directed.cpp"

"$out/rv32_directed" "$@"
