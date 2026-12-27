#!/bin/bash
# Runs Vivado Out-Of-Context (OOC) synth + opt_design + place_design on xcku5p
# for a single GPU module and extracts timing / utilization / fanout metrics.
#   [GPU_RTL_DIR=rtl/gpu/gpu-v003-ultrascale+] [PERIOD=2.500] [PCLK_PERIOD=40.000] \
#   [PART=xcku5p-ffvb676-2-i] [OOC_NAME=<tag>] [OOC_SAVE_DCP=0] \
#   ./mk/ooc-us+.sh <TOP_MODULE> [PARAM=VALUE ...]
# Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib
set -eu
trap 'sync' EXIT

[ $# -ge 1 ] || { echo "usage: ooc-us+.sh <TOP_MODULE> [PARAM=VALUE ...]" >&2; exit 2; }
top=$1
shift

root=$(cd "$(dirname -- "$0")/.." && pwd)
gpu_rtl_dir=${GPU_RTL_DIR:-rtl/gpu/gpu-v003-ultrascale+}
part=${PART:-xcku5p-ffvb676-2-i}
period=${PERIOD:-2.500}
pclk_period=${PCLK_PERIOD:-40.000}
out_name=${OOC_NAME:-$top}
out=${OOC_OUT:-$root/build/vivado/ooc-us+/$out_name}
mkdir -p "$out"

# Up to 3 concurrent OOC runs allowed (4 threads max per Vivado process).
export VIVADO_SLOTS=${VIVADO_SLOTS:-3}

rc=0
(cd "$out" && timeout "${VIVADO_TIMEOUT:-3600}" "$root/mk/vivado-cmd.sh" \
	-mode batch -nojournal -log "$out/vivado.log" \
	-source "$root/mk/ooc-us+.tcl" \
	-tclargs "$root" "$out" "$part" "$top" "$period" "$pclk_period" "$gpu_rtl_dir" "$@" \
	</dev/null >/dev/null) || rc=$?
sync

if [ $rc -ne 0 ] || [ ! -f "$out/summary.txt" ]; then
	grep -E '^(ERROR|CRITICAL WARNING)' "$out/vivado.log" 2>/dev/null | head -20 >&2 || true
	echo "ooc-us+: FAILED rc=$rc (log $out/vivado.log)" >&2
	exit 1
fi

cat "$out/summary.txt"

opt_wns=$(sed -n 's/^OPT_WNS=//p' "$out/summary.txt" | head -1)
place_wns=$(sed -n 's/^PLACE_WNS=//p' "$out/summary.txt" | head -1)
comb_only=$(sed -n 's/^COMB_ONLY=//p' "$out/summary.txt" | head -1)

if [ "$comb_only" = "1" ]; then
	echo "ooc-us+: COMB_ONLY ($top)"
fi

awk -v o="$opt_wns" -v p="$place_wns" 'BEGIN {
	if (o == "" || p == "" || o == "NA" || p == "NA") exit 1;
	if ((o + 0) < 0 || (p + 0) < 0) exit 1;
	exit 0;
}' || {
	echo "ooc-us+: TIMING FAIL ($top: OPT_WNS=$opt_wns PLACE_WNS=$place_wns)" >&2
	exit 1
}
