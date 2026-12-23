# Block Specification: `vf` — Vertex Fetcher (`atg_vf`)

- **Top Proc**: `atg_vf_top`
- **Active Config**: `HAS_VF=1`, `CFG_VF_CACHE_LINES=2`.

## 1. Responsibilities & Sub-Blocks
- `atg_vf_index`: Walks index buffer (16-bit/32-bit, non-indexed linear), handles primitive restart.
- `atg_vf_asm`: Assembles points, lines, triangles (`TRIANGLE_LIST`, `STRIP`, `FAN` per §5.12) into `PrimCmd` (`prim_vtx[25:24]` kind, `prim_last`).
- `atg_vf_fetch`: Vertex stream fetcher with 2-line cache (`CFG_VF_CACHE_LINES=2`) per stream.
- `atg_vf_conv`: Unpacks vertex attribute formats (`atg_fmt_cvt`, `LAT=7` fixed) to 32-bit components.
- `atg_vf_vc`: Vertex reuse cache; allocates PT/warp slots on `SU 0` and streams attributes via `vl_we`/`vl_reg`/`vl_lane`/`vl_data` + `vl_go`.

## 2. Boundary Channels
- **Control**: `st_pipe` (`STATE[0..511]`), `draw_kick` from `CP`, `sess_abort` / `core_rst_n`.
- **To `SU`**: Vertex warp load (`vl_*`, `vl_go`).
- **To `RX`**: `PrimCmd` (`Class E`, gated by `pt_done[vtx[7:5]]` in `atg_top`).
- **Memory**: `AmbReq` / `AmbRsp` (Client 3).
