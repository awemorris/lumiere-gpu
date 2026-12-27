#!/usr/bin/env bash
# Synthesize atg_cp (KC705 / xc7k325tffg900-2) into a 4-pin OOC JSON for nextpnr-himbaechel.
# Usage: ./tools/openxc7-atg-cp/build.sh [out_dir]
set -euo pipefail

echo "error: there is no KC705 configuration at present; it will be added after the Xilinx 7-Series optimization" >&2
exit 1

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
TOOL_DIR="$ROOT/tools/openxc7-atg-cp"
OUT_DIR="${1:-$ROOT/build/openxc7-atg-cp}"
YOSYS="${YOSYS:-yosys}"

mkdir -p "$OUT_DIR"

if [ ! -f "$ROOT/include/atg_config.vh" ]; then
    echo "error: generate include/atg_config.vh from a KC705 configuration first" >&2
    exit 1
fi

{
    echo "verilog_defines -DSYNTH_KINTEX7=1"
    echo "verilog_defaults -add -I$ROOT/include -I$ROOT/rtl/gpu/gpu-v002-xilinx7/rop"
    for f in "$ROOT"/rtl/lib/lib-v002-xilinx7/*/*.v "$ROOT"/rtl/gpu/gpu-v002-xilinx7/*/*.v; do
        echo "read_verilog -defer $f"
    done
    echo "chparam -set HAS_CPU 1 -set HAS_DISP 1 -set LINE_BYTES 64 -set LINE_SHIFT 6 atg_cp"
    echo "synth_xilinx -family xc7 -flatten -abc9 -noiopad -top atg_cp -run begin:prepare"
    echo 'setattr -set fsm_encoding "none" */w:*r_lz2_hi*'
    echo "synth_xilinx -family xc7 -flatten -abc9 -noiopad -top atg_cp -run prepare:map_memory"
    echo 'setattr -set rom_style "registers" t:$mem_v2 a:rom_style=distributed %i'
    echo 'setattr -set ram_style "registers" t:$mem_v2 r:WR_PORTS=0 %i a:ram_style=distributed %i'
    echo "synth_xilinx -family xc7 -flatten -abc9 -noiopad -top atg_cp -run map_memory:"
    echo "write_json $OUT_DIR/atg_cp.json"
} > "$OUT_DIR/synth.ys"

"$YOSYS" -ql "$OUT_DIR/synth.log" -s "$OUT_DIR/synth.ys"

"$YOSYS" -ql "$OUT_DIR/stitch.log" -p "
    read_verilog $TOOL_DIR/atg_cp_stub.v
    read_verilog $TOOL_DIR/ooc_wrap_atg_cp.v
    synth_xilinx -family xc7 -abc9 -noclkbuf -top ooc_wrap_atg_cp
    delete =* ooc_wrap_atg_cp %d
    read_json $OUT_DIR/atg_cp.json
    techmap -map $TOOL_DIR/bufg_bypass.v atg_cp
    hierarchy -top ooc_wrap_atg_cp
    flatten
    opt_clean
    clkbufmap -buf BUFG O:I
    opt_clean
    tee -o $OUT_DIR/stat.txt stat -tech xilinx
    write_json $OUT_DIR/ooc_wrap_atg_cp.json
"

echo "Wrote $OUT_DIR/ooc_wrap_atg_cp.json (XDC: $TOOL_DIR/ooc.xdc)"
