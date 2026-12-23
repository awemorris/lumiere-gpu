# Block Specification: `rx` — Rasterizer (`atg_rx`)

- **Top Proc**: `atg_rx_top`
- **Active Config**: `HAS_RX=1`, `RX_ENABLE_CPOLY=0` (guard-band bypass), `RX_ENABLE_MSAA=0`, `RX_MSAA_SAMPLES=1`, `RX_ENABLE_EARLY_Z=0`, `RX_COARSE_SCAN=0`.

## 1. Responsibilities & Sub-Blocks
- `atg_rx_clip`: Guard-band clip/cull (`CPOLY=0`).
- `atg_rx_setup`: Edge equations, reciprocal area (`hw_fp_div` externalized), depth slopes, wide lines (`width < 1.0` clamped to `1.0` per §5.12), point sprites.
- `atg_rx_scan` + `atg_rx_cov`: Fine 2x2 quad scan and 1x sample coverage (`MSAA=0`).
- `atg_rx_order`: Issues 16-bit sequence numbers (`ord_valid`/`ord_seq`) to `ROP`.
- `atg_rx_frag`: Reads vertex exports from `SU` PT (`pt_rd/pt_idx/pt_word/pt_rdata`), launches fragment warps (`fl_pw_*` into `atg_su_lda`, `fl_info[95:0]`).

## 2. Boundary Channels & Externalized Macros
- **From `VF`**: `PrimCmd` (`Class E`).
- **From/To `SU`**: PT read (`pt_rd` / `pt_rdata`), Fragment warp launch (`fl_*`).
- **To `ROP`**: `OrdAlloc` (`Class E`).
- **Externalized**: `hw_mul` (`LAT >= 2`), `hw_fp_div` / `hw_fp_mul` / `hw_fp_add`.
