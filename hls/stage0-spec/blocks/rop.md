# Block Specification: `rop` — Render Output Backend (`atg_rop`)

- **Top Proc**: `atg_rop_top`
- **Active Config**: `HAS_ROP=1`, `MRT_COUNT=1`, `ROP_STENCIL=1`, `FMT_SRGB=1`, `FMT_DEPTH24_S8=1`, `FBLEND=0`, `PACK=0`, `DUAL_SOURCE=0`, `LOGICOP=0`, `FAST_CLEAR=0`, `MSAA=0`.

## 1. Responsibilities & Sub-Blocks
- `atg_rop_order`: 16-bit sequence retirement (`ord_seq` from `RX`).
- `atg_rop_ds`: Depth24/Stencil8 test + depth-bounds test; **never writes depth bytes when depth test or depth write is off** (`atg1.md` §5.12).
- `atg_rop_occ`: 40-bit occlusion counter.
- `atg_rop_blend`: Fixed-point / sRGB blending for MRT 0 (`MRT_COUNT=1`).
- `atg_rop_wb` / `atg_rop_wpix` / `atg_rop_hazard_pipe`: 2-line write-combining buffer + 16-entry hazard CAM.

## 2. Boundary Channels & Externalized Macros
- **From `RX`**: `OrdAlloc` (`Class E`).
- **From `SU`**: `FragExport` (`Class E`).
- **Memory**: `AmbReq` / `AmbRsp` (Client 5).
- **Externalized**: `hw_mul` (`LAT >= 2`) in blend.
