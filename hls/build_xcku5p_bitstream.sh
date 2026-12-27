#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RTL_DIR="${ROOT}/hls/stage4-fpga-rtl-signoff"
LIB_US="${ROOT}/workflow/library/fpga/ultrascale_plus"
BOARD_DIR="${ROOT}/boards/xcku5p"
IP_DIR="${IP_DIR:-$(cd "$(dirname "$0")/.." && pwd)/build/vivado/xcku5p_ip}"
OUT_DIR="${ROOT}/build/vivado/atg_xcku5p_top"
mkdir -p "${OUT_DIR}"

TCL="${OUT_DIR}/build.tcl"

# Collect all RTL files
FILES=()
for f in "${ROOT}"/rtl/bsp/*/*.v; do
  [[ -e "${f}" ]] && FILES+=("${f}")
done
for sub in arith bus mem fp; do
  for f in "${LIB_US}/${sub}"/*.v; do
    [[ -e "${f}" ]] && FILES+=("${f}")
  done
done
for d in common blt cp cpu dc mc rop rx su tu vf top; do
  for f in "${RTL_DIR}/${d}"/atg_*.v; do
    [[ -e "${f}" ]] && FILES+=("${f}")
  done
done
FILES+=("${BOARD_DIR}/atg_xcku5p_top.v")
for f in "${BOARD_DIR}/lib"/*.v; do
  [[ -e "${f}" ]] && FILES+=("${f}")
done

cat > "${TCL}" <<EOF
set_param general.maxThreads 4
catch {set_param synth.maxThreads 1}
set_part xcku5p-ffvb676-2-i

if {[file exists "${BOARD_DIR}/waive.tcl"]} {
  source "${BOARD_DIR}/waive.tcl"
}

EOF

for f in "${FILES[@]}"; do
  echo "read_verilog \"${f}\"" >> "${TCL}"
done

cat >> "${TCL}" <<EOF
set_property include_dirs [list "${ROOT}/include"] [current_fileset]
read_xdc "${BOARD_DIR}/atg_xcku5p_top.xdc"
read_xdc "${BOARD_DIR}/atg_xcku5p_top.BOARD_LOCAL_DRAM.xdc"

foreach list_file [list "${BOARD_DIR}/ip.list" "${BOARD_DIR}/ip.BOARD_LOCAL_DRAM.list"] {
  set fh [open \$list_file r]
  set lines [split [read \$fh] "\n"]
  close \$fh
  foreach line \$lines {
    set line [string trim [regsub {#.*$} \$line ""]]
    if {\$line eq ""} continue
    set xci "${IP_DIR}/\$line/\$line.xci"
    if {[file exists \$xci]} {
      puts "Reading IP: \$xci"
      read_ip \$xci
    }
  }
}

synth_design -top atg_xcku5p_top -part xcku5p-ffvb676-2-i -include_dirs [list "${ROOT}/include"]
opt_design
place_design
phys_opt_design
route_design
phys_opt_design

report_timing_summary -file "${OUT_DIR}/timing_summary.rpt"
report_timing -max_paths 20 -nworst 1 -sort_by slack -input_pins -file "${OUT_DIR}/timing_worst20.rpt"
report_utilization -file "${OUT_DIR}/utilization.rpt"
report_drc -file "${OUT_DIR}/drc.rpt"

set wns [get_property SLACK [get_timing_paths -max_paths 1 -setup]]
set whs [get_property SLACK [get_timing_paths -max_paths 1 -hold]]
puts "=== FULL_CHIP_TIMING WNS=\$wns WHS=\$whs ==="

write_checkpoint -force "${OUT_DIR}/atg_xcku5p_top_routed.dcp"
if {\$wns >= 0.0 && \$whs >= 0.0} {
  write_bitstream -force "${OUT_DIR}/atg_xcku5p_top.bit"
  puts "=== BITSTREAM_OK ${OUT_DIR}/atg_xcku5p_top.bit ==="
} else {
  puts "=== TIMING_NOT_MET WNS=\$wns WHS=\$whs ==="
  exit 1
}
EOF

if ! command -v vivado >/dev/null 2>&1; then
  settings="${VIVADO:-$HOME/opt/amd/2026.1/Vivado/settings64.sh}"
  [[ -f "${settings}" ]] || { echo "build_xcku5p_bitstream: no vivado on PATH and no ${settings}" >&2; exit 1; }
  set +u
  . "${settings}"
  set -u
fi
VIVADO_BIN="$(command -v vivado || true)"
[[ -n "${VIVADO_BIN}" && -x "${VIVADO_BIN}" ]] || { echo "build_xcku5p_bitstream: vivado binary not found" >&2; exit 1; }
VIVADO_REAL="$(readlink -f "${VIVADO_BIN}" 2>/dev/null || echo "${VIVADO_BIN}")"
if [[ -z "${XILINX_VIVADO:-}" ]]; then
  vivado_root="$(dirname -- "$(dirname -- "${VIVADO_REAL}")")"
  if [[ -f "${vivado_root}/settings64.sh" || -d "${vivado_root}/lib/lnx64.o" ]]; then
    export XILINX_VIVADO="${vivado_root}"
  fi
fi
if [[ -n "${XILINX_VIVADO:-}" ]] && ! /sbin/ldconfig -p | grep -q 'libncurses\.so\.5 ' && [[ -d "${XILINX_VIVADO}/lib/lnx64.o/Ubuntu/24" ]]; then
  export LD_LIBRARY_PATH="${XILINX_VIVADO}/lib/lnx64.o/Ubuntu/24${LD_LIBRARY_PATH:+:${LD_LIBRARY_PATH}}"
fi
if [[ -z "${XILINXD_LICENSE_FILE:-}" && -f "$HOME/Xilinx.lic" ]]; then
  export XILINXD_LICENSE_FILE="$HOME/Xilinx.lic"
fi

(cd "${OUT_DIR}" && "${VIVADO_BIN}" -mode batch -nojournal -log "${OUT_DIR}/vivado.log" -source "${TCL}" </dev/null >/dev/null)
sync
grep -E "FULL_CHIP_TIMING|BITSTREAM_OK|TIMING_NOT_MET" "${OUT_DIR}/vivado.log" | tail -n 5
