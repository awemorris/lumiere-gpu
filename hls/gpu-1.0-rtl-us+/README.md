# `hls/gpu-1.0-rtl-us+/` — XLS 生成 UltraScale+ (400 MHz) RTL

[hls/gpu-1.0/](../gpu-1.0/README.md) から [workflow/](../../workflow/README.md)（Stage 2 Base RTL + 演算ライブラリ呼出 + AMBA NoC ラッパー → Stage 4 FPGA LUT6 最適化）を経て生成し、XCKU5P (`xcku5p-ffvb676-2-i`, `PERIOD = 2.500 ns` / 400 MHz) で OOC 収束を確認したパイロット RTL 群。

## モジュール一覧

| モジュール | ソース (DSLX) | 生成 RTL | OOC 400 MHz (`OPT_WNS` / `PLACE_WNS`) |
| :--- | :--- | :--- | :---: |
| `atg_fmt_srgbenc_core` | `hls/gpu-1.0/fmt/fmt.x` (`FmtSrgbEncProc`) | [fmt/atg_fmt_srgbenc_core.v](fmt/atg_fmt_srgbenc_core.v) | `+0.281` / **`+0.479 ns`** (`191` LUT, `135` FF) |
| `atg_blt_noc` (+ `_core`, `_amb_wrap`) | `hls/gpu-1.0/blt/blt.x` (`BltNocProc`) | [blt/atg_blt_noc.v](blt/atg_blt_noc.v) | `-0.020` / **`+0.285 ns`** (`1,577` LUT, `3,388` FF, `10` DSP) |

詳細レポート: [xls_to_usp_pilot_report.md](../../plan/ws015/phase003/xls_to_usp_pilot_report.md)
