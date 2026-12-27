#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MOD="${1:?usage: $0 <mod> [stage3|stage4]}"
STAGE="${2:-stage3}"
if [[ "${STAGE}" == "stage4" ]]; then
  RTL_DIR="${ROOT}/hls/stage4-fpga-rtl-signoff"
else
  RTL_DIR="${ROOT}/hls/stage3-fpga-rtl"
fi
LIB_US="${ROOT}/workflow/library/fpga/ultrascale_plus"
OUT_DIR="${ROOT}/build/vivado/ooc_${STAGE}_${MOD}"
mkdir -p "${OUT_DIR}"

TOP_MOD="atg_${MOD}"
if [[ "${MOD}" == "top" ]]; then
  TOP_MOD="atg_top"
fi

# Collect RTL files for the module
FILES=()
if [[ "${MOD}" == "top" ]]; then
  for d in common blt cp cpu dc mc rop rx su tu vf top; do
    for f in "${RTL_DIR}/${d}"/atg_*.v; do
      [[ -e "${f}" ]] && FILES+=("${f}")
    done
  done
else
  if [[ -f "${RTL_DIR}/common/atg_amb_wrap.v" ]]; then
    FILES+=("${RTL_DIR}/common/atg_amb_wrap.v")
  fi
  for f in "${RTL_DIR}/${MOD}"/atg_*.v; do
    [[ -e "${f}" ]] && FILES+=("${f}")
  done
fi

for sub in arith bus mem fp; do
  for f in "${LIB_US}/${sub}"/*.v; do
    [[ -e "${f}" ]] && FILES+=("${f}")
  done
done

TCL="${OUT_DIR}/ooc.tcl"
XDC="${OUT_DIR}/ooc.xdc"

cat > "${XDC}" <<'EOF'
create_clock -name clk -period 2.500 [get_ports clk]
EOF

{
  echo "set_param general.maxThreads 2"
  echo "set_param synth.maxThreads 1"
  echo "set_part xcku5p-ffvb676-2-i"
  for f in "${FILES[@]}"; do
    echo "read_verilog \"${f}\""
  done
  echo "read_xdc \"${XDC}\""
  echo "synth_design -top ${TOP_MOD} -part xcku5p-ffvb676-2-i -mode out_of_context"
  echo "opt_design"
  echo "report_timing_summary -file \"${OUT_DIR}/timing_opt.rpt\""
  echo "place_design"
  echo "report_timing_summary -file \"${OUT_DIR}/timing_place.rpt\""
  echo "report_utilization -file \"${OUT_DIR}/util_place.rpt\""
  echo "report_drc -file \"${OUT_DIR}/drc_place.rpt\""
  echo "puts \"=== OOC_DONE ${MOD} ===\""
} > "${TCL}"

if ! command -v vivado >/dev/null 2>&1; then
  settings="${VIVADO:-$HOME/opt/amd/2026.1/Vivado/settings64.sh}"
  [[ -f "${settings}" ]] || { echo "run_ooc_xcku5p: no vivado on PATH and no ${settings}" >&2; exit 1; }
  set +u
  . "${settings}"
  set -u
fi
VIVADO_BIN="$(command -v vivado || true)"
[[ -n "${VIVADO_BIN}" && -x "${VIVADO_BIN}" ]] || { echo "run_ooc_xcku5p: vivado binary not found" >&2; exit 1; }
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
"${VIVADO_BIN}" -mode batch -nojournal -nolog -source "${TCL}" > "${OUT_DIR}/vivado.log" 2>&1
sync

OPT_WNS=$(grep -A 6 "Design Timing Summary" "${OUT_DIR}/timing_opt.rpt" | tail -n 1 | awk '{print $1}')
PLACE_WNS=$(grep -A 6 "Design Timing Summary" "${OUT_DIR}/timing_place.rpt" | tail -n 1 | awk '{print $1}')
SYNTH6=$(grep -c "SYNTH-6" "${OUT_DIR}/vivado.log" || true)
echo "[OOC ${MOD}] OPT_WNS=${OPT_WNS} PLACE_WNS=${PLACE_WNS} SYNTH-6=${SYNTH6}"
