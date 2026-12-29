#!/bin/sh
# Amaterrace GPU
# Copyright (C) 2026 Awe Morris
# SPDX-License-Identifier: Zlib
#
# Builds and runs the RV32IM ISS lockstep verifier connected to the 7-stage
# atg_cpu_core (+ atg_cpu_fetch, atg_cpu_dec, atg_cpu_alu, atg_cpu_muldiv,
# atg_cpu_mem, atg_cpu_win, atg_cpu_dma, atg_cp_state).
# Optional overrides (for temporary fault-injection tests):
#   OUT_DIR=...  CORE_SRC=...  WIN_SRC=...  ALU_SRC=...
set -eu
trap 'sync' EXIT
root=$(cd "$(dirname -- "$0")/../.." && pwd)
cd "$root"

out="${OUT_DIR:-$root/build/rv32/lockstep}"
mkdir -p "$out"

GPU_RTL="$root/rtl/gpu/atg4-ultrascale+"
CORE_SRC="${CORE_SRC:-$GPU_RTL/cp/atg_cpu_core.v}"
WIN_SRC="${WIN_SRC:-$GPU_RTL/cp/atg_cpu_win.v}"
ALU_SRC="${ALU_SRC:-$GPU_RTL/cp/atg_cpu_alu.v}"

verilator --cc --exe --build -j 2 -O2 \
	-DSYNTH_KINTEX_ULTRASCALE \
	-Wno-DECLFILENAME -Wno-PINCONNECTEMPTY -Wno-PINMISSING -Wno-UNUSED \
	-Wno-UNDRIVEN -Wno-VARHIDDEN -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC \
	-Wno-SYNCASYNCNET -Wno-UNOPTFLAT -Wno-TIMESCALEMOD -Wno-UNSIGNED \
	-I"$root/include" \
	--top-module rv32_core_wrap \
	-Mdir "$out/obj" -o "$out/rv32_lockstep" \
	-CFLAGS "-O2 -std=c++17 -I$root/sim/rv32" \
	"$root/sim/rv32/rv32_core_wrap.v" \
	"$CORE_SRC" \
	"$GPU_RTL/cp/atg_cpu_fetch.v" \
	"$GPU_RTL/cp/atg_cpu_dec.v" \
	"$ALU_SRC" \
	"$GPU_RTL/cp/atg_cpu_muldiv.v" \
	"$GPU_RTL/cp/atg_cpu_mem.v" \
	"$WIN_SRC" \
	"$GPU_RTL/cp/atg_cpu_dma.v" \
	"$GPU_RTL/cp/atg_cp_state.v" \
	"$GPU_RTL/lib/arith/am_add.v" \
	"$GPU_RTL/lib/arith/am_sub.v" \
	"$GPU_RTL/lib/arith/am_addsub.v" \
	"$GPU_RTL/lib/arith/am_shift.v" \
	"$GPU_RTL/lib/arith/am_mul_us.v" \
	"$GPU_RTL/lib/arith/am_dot.v" \
	"$root/sim/rv32/rv32_iss.cpp" \
	"$root/sim/rv32/rv32_gen.cpp" \
	"$root/sim/rv32/rv32_lockstep.cpp"

"$out/rv32_lockstep" "$@"
