#!/bin/bash
# Runs Vivado Out-Of-Context (OOC) synth + opt_design + place_design on KC705
# (xc7k325tffg900-2) for a single GPU module and extracts timing / utilization /
# control-set / fanout metrics at 200 MHz (PERIOD=5.000 ns).
#   [GPU_RTL_DIR=rtl/gpu/atg3-xilinx7] [LIB_RTL_DIR=$GPU_RTL_DIR/lib] \
#   [PERIOD=5.000] [PCLK_PERIOD=40.000] [PART=xc7k325tffg900-2] \
#   [OOC_NAME=<tag>] [OOC_SAVE_DCP=0] \
#   ./mk/ooc-xilinx7.sh <TOP_MODULE> [PARAM=VALUE ...]
# Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib
set -eu
trap 'sync' EXIT

[ $# -ge 1 ] || { echo "usage: ooc-xilinx7.sh <TOP_MODULE> [PARAM=VALUE ...]" >&2; exit 2; }
top=$1
shift

root=$(cd "$(dirname -- "$0")/.." && pwd)
gpu_rtl_dir=${GPU_RTL_DIR:-rtl/gpu/atg3-xilinx7}
case "${gpu_rtl_dir##*/}" in
	*asic*) lib_default=$gpu_rtl_dir/lib/asic ;;
	*) lib_default=$gpu_rtl_dir/lib ;;
esac
export LIB_RTL_DIR=${LIB_RTL_DIR:-$lib_default}
part=${PART:-xc7k325tffg900-2}
period=${PERIOD:-5.000}
pclk_period=${PCLK_PERIOD:-40.000}
out_name=${OOC_NAME:-$top}
out=${OOC_OUT:-$root/build/vivado/ooc-xilinx7/$out_name}
mkdir -p "$out"

# Up to 3 concurrent OOC runs allowed (4 threads max per Vivado process).
export VIVADO_SLOTS=${VIVADO_SLOTS:-3}

rc=0
(cd "$out" && timeout "${VIVADO_TIMEOUT:-3600}" "$root/mk/vivado-cmd.sh" \
	-mode batch -nojournal -log "$out/vivado.log" \
	-source "$root/mk/ooc-xilinx7.tcl" \
	-tclargs "$root" "$out" "$part" "$top" "$period" "$pclk_period" "$gpu_rtl_dir" "$@" \
	</dev/null >/dev/null) || rc=$?
sync

if [ $rc -ne 0 ] || [ ! -f "$out/summary.txt" ]; then
	grep -E '^(ERROR|CRITICAL WARNING)' "$out/vivado.log" 2>/dev/null | head -20 >&2 || true
	echo "ooc-xilinx7: FAILED rc=$rc (log $out/vivado.log)" >&2
	exit 1
fi

cat "$out/summary.txt"

opt_wns=$(sed -n 's/^OPT_WNS=//p' "$out/summary.txt" | head -1)
place_wns=$(sed -n 's/^PLACE_WNS=//p' "$out/summary.txt" | head -1)
comb_only=$(sed -n 's/^COMB_ONLY=//p' "$out/summary.txt" | head -1)

if [ "$comb_only" = "1" ]; then
	echo "ooc-xilinx7: COMB_ONLY ($top)"
fi

awk -v o="$opt_wns" -v p="$place_wns" 'BEGIN {
	if (o == "" || p == "" || o == "NA" || p == "NA") exit 1;
	if ((o + 0) < 0 || (p + 0) < 0) exit 1;
	exit 0;
}' || {
	echo "ooc-xilinx7: TIMING FAIL ($top: OPT_WNS=$opt_wns PLACE_WNS=$place_wns)" >&2
	exit 1
}
