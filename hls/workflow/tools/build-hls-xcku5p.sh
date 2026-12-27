#!/usr/bin/env bash
# Build script combining:
#   - rtl/library-us+/ (LIB_RTL_DIR)
#   - hls/gpu-1.0-rtl-us+/ (GPU_RTL_DIR)
#   - rtl/bsp/
#   - boards/xcku5p/ (atg_xcku5p_top.v & .xdc)
# Modes:
#   ooc <mod> [all]   : Run 400 MHz OOC on <mod> (or all modules) with all features enabled
#   full              : Run XCKU5P full-chip synth+P&R with CFG=atg3-gfx-vk10-fpga-xcku5p
set -euo pipefail

ROOT="$(cd "$(dirname -- "$0")/../.." && pwd)"
MODE="${1:-full}"

export GPU_RTL_DIR="${GPU_RTL_DIR:-hls/gpu-1.0-rtl-us+}"
export LIB_RTL_DIR="${LIB_RTL_DIR:-rtl/library-us+}"
export VIVADO_IP="${VIVADO_IP:-${ROOT}/build/vivado/xcku5p_ip}"
export VIVADO_STRATEGY="${VIVADO_STRATEGY:-Default}"

case "${MODE}" in
  ooc)
    MOD="${2:?usage: $0 ooc <module> | full}"
    OOC_CFG="${OOC_CFG:-atg3-gfx-su1-asic}"
    if [[ ! -f "${ROOT}/config/${OOC_CFG}.mk" ]]; then
      OOC_CFG="atg3-gfx-vk10-fpga-xcku5p"
    fi
    echo "[build-hls-xcku5p] OOC 400 MHz: mod=${MOD}, cfg=${OOC_CFG}, GPU_RTL_DIR=${GPU_RTL_DIR}, LIB_RTL_DIR=${LIB_RTL_DIR}"
    make -C "${ROOT}" include/atg_config.vh CFG="${OOC_CFG}"
    PERIOD=2.500 GPU_RTL_DIR="${GPU_RTL_DIR}" LIB_RTL_DIR="${LIB_RTL_DIR}" \
      "${ROOT}/mk/ooc-us+.sh" "${MOD}"
    ;;
  full)
    FULL_CFG="${FULL_CFG:-atg3-gfx-vk10-fpga-xcku5p}"
    export VIVADO_OUT="${VIVADO_OUT:-${ROOT}/build/vivado/hls_xcku5p_top}"
    echo "[build-hls-xcku5p] Full-chip XCKU5P 400 MHz: cfg=${FULL_CFG}, GPU_RTL_DIR=${GPU_RTL_DIR}, LIB_RTL_DIR=${LIB_RTL_DIR}, out=${VIVADO_OUT}"
    make -C "${ROOT}" include/atg_config.vh CFG="${FULL_CFG}"
    "${ROOT}/mk/vivado-build.sh" xcku5p atg_xcku5p_top
    ;;
  *)
    echo "usage: $0 {ooc <module>|full}" >&2
    exit 2
    ;;
esac
