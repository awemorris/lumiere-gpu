# `hls/gpu-1.0-rtl-asic-hr/` — Human-Readable XLS-Generated RTL (WS018)

Experimental directory for **Stage 6: Human-Readable RTL Refactoring** ([WS018](../../plan/ws018/ws.md)), transforming XLS-generated Stage 2 Base RTL into idiomatic, maintainable Lumiere GPU Verilog-2005 RTL (`docs/style.md`) while preserving 100% cycle-exact functional equivalence, `arith-lint = 0`, and `Verilator -Wall` 0 warnings.

## Refactored Modules

| Block | Module(s) | XLS Archetype | Verification |
| :--- | :--- | :--- | :--- |
| `dc/` | `atg_dc_crtc_eval_core.v` | Pure `fn` 3-cycle pipeline (`eval_crtc_timing`) | `tb_dc_crtc_eval.v`: 8/8 PASS |
| `fmt/` | `atg_fmt_srgbenc_core.v` | Stateful `proc` + 256-entry ROM (`FmtSrgbEncProc`) | `tb_fmt_srgbenc.v`: 517/517 PASS |
| `blt/` | `atg_blt_noc_core.v`, `atg_blt_noc_amb_wrap.v`, `atg_blt_noc.v` | NoC `chan<AmbReq>`/`chan<AmbRsp>` `proc` + AMB wrapper (`BltNocProc`) | `tb_blt_noc.v`: 3/3 PASS |

## Quick Verification

```bash
# 1. Arithmetic operator isolation (must be 0)
GPU_RTL_DIR=hls/gpu-1.0-rtl-asic-hr LIB_RTL_DIR=rtl/library/asic \
  python3 plan/tools/arith-lint.py --list --top atg_dc_crtc_eval_core
GPU_RTL_DIR=hls/gpu-1.0-rtl-asic-hr LIB_RTL_DIR=rtl/library/asic \
  python3 plan/tools/arith-lint.py --list --top atg_fmt_srgbenc_core
GPU_RTL_DIR=hls/gpu-1.0-rtl-asic-hr LIB_RTL_DIR=rtl/library/asic \
  python3 plan/tools/arith-lint.py --list --top atg_blt_noc

# 2. Functional equivalence (iverilog -g2005 -Wall + vvp)
iverilog -g2005 -Wall -o /tmp/tb_dc.vvp \
  hls/gpu-1.0-rtl-asic-hr/tb/tb_dc_crtc_eval.v \
  hls/gpu-1.0-rtl-asic-hr/dc/atg_dc_crtc_eval_core.v \
  rtl/library/asic/arith/am_add.v && vvp /tmp/tb_dc.vvp

iverilog -g2005 -Wall -Irtl/gpu-1.0/fmt -Iinclude -o /tmp/tb_fmt.vvp \
  build/ws015_p003/sim/tb_fmt_srgbenc.v \
  hls/gpu-1.0-rtl-asic-hr/fmt/atg_fmt_srgbenc_core.v \
  rtl/library/asic/arith/am_add.v && vvp /tmp/tb_fmt.vvp

iverilog -g2005 -Wall -Iinclude -o /tmp/tb_blt.vvp \
  build/ws015_p003/sim/tb_blt_noc.v \
  hls/gpu-1.0-rtl-asic-hr/blt/*.v \
  rtl/library/asic/arith/am_add.v rtl/library/asic/arith/am_sub.v \
  rtl/library/asic/arith/am_mul.v rtl/library/asic/arith/am_shift.v \
  rtl/library/asic/bus/am_fifo.v && vvp /tmp/tb_blt.vvp
sync
```
