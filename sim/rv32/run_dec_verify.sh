#!/bin/sh
# Amaterrace GPU
# Copyright (C) 2026 Awe Morris
# SPDX-License-Identifier: Zlib
#
# Builds and runs the 3-way exhaustive decoder verifier (atg_cpu_dec vs
# atg_cpu_core vs independent C++ RV32IM table).
set -eu
trap 'sync' EXIT
root=$(cd "$(dirname -- "$0")/../.." && pwd)
cd "$root"

out="$root/build/rv32/dec_verify"
mkdir -p "$out"

GPU_RTL="$root/rtl/gpu/atg3-ultrascale+"
verilator --cc --exe --build -j 2 -O2 \
	-DSYNTH_KINTEX_ULTRASCALE \
	-Wno-DECLFILENAME -Wno-PINCONNECTEMPTY -Wno-PINMISSING -Wno-UNUSED \
	-Wno-UNDRIVEN -Wno-VARHIDDEN -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC \
	-Wno-SYNCASYNCNET -Wno-UNOPTFLAT -Wno-TIMESCALEMOD -Wno-UNSIGNED \
	-I"$root/include" \
	--top-module dec_verify_wrap \
	-Mdir "$out/obj" -o "$out/dec_verify" \
	-CFLAGS "-O2 -std=c++17" \
	"$root/sim/rv32/dec_verify_wrap.v" \
	"$GPU_RTL/cp/atg_cpu_dec.v" \
	"$GPU_RTL/cp/atg_cpu_core.v" \
	"$GPU_RTL/cp/atg_cpu_alu.v" \
	"$GPU_RTL/cp/atg_cpu_muldiv.v" \
	"$GPU_RTL/lib/arith/am_add.v" \
	"$GPU_RTL/lib/arith/am_sub.v" \
	"$GPU_RTL/lib/arith/am_addsub.v" \
	"$GPU_RTL/lib/arith/am_shift.v" \
	"$GPU_RTL/lib/arith/am_mul_us.v" \
	"$GPU_RTL/lib/arith/am_dot.v" \
	"$root/sim/rv32/dec_verify.cpp"

"$out/dec_verify" "$@"
