# Block Specification: `blt` — 2D Blitter (`atg_blt`)

- **Top Proc**: `atg_blt_top`
- **Active Config**: `HAS_BLT=1` (explicitly enabled by user), `BLT_SCALE=0`, `BLT_BLEND=0`, `BLT_TILE=0`, `MS4=0` (`atg_blt_rsv` omitted).

## 1. Responsibilities & Sub-Blocks
- `atg_blt_2d`: Supports `FILL` and `COPY` of rectangles with 1-, 2-, 4-, 8-, or 16-byte pixels (`atg_blt_cfg`, `atg_blt_acc`, `atg_blt_align`, `atg_blt_seg`, `atg_blt_port`).
- Scaled/filtered/converting `CMD_BLIT` and `CMD_COPY_IMAGE` aspect copies are handled by `atg_cpu` firmware + `atg_blt_2d`.

## 2. Boundary Channels & Externalized Macros
- **From `CP`**: `blt_kick` (`Class E`), `st_pipe`, `core_rst_n`, `sess_abort`.
- **Memory**: `AmbReq` / `AmbRsp` (Client 1).
- **Externalized**: `hw_mul` (`LAT >= 2`) for pitch/offset calculation.
