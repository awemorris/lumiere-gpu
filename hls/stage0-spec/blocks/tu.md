# Block Specification: `tu` — Texture Unit (`atg_tu`)

- **Top Proc**: `atg_tu_top`
- **Active Config**: `HAS_TU=1`, `TU_NEAREST_ONLY=1`, `TU_ONE_TAP=1`, `TU_L1_CACHE_KB=2`, `TU_L1_BANKS=4`, `TU_ENABLE_FFILT=0` (all BC/ETC2/ASTC/ANISO/BILINEAR/MIPMAP=0).

## 1. Responsibilities & Sub-Blocks
- `atg_tu_addr`: Reads 32B texture descriptor & 16B sampler descriptor; null descriptor (including all-zero 32B) returns `(0,0,0,0)` on `texqlod` (§5.12); image `> 2^32` bytes raises `INVALID_OP` (§5.12); `texf` OOB returns typed `(0,0,0,1)` (§5.12).
- `atg_tu_cache`: 2 KiB, 4-bank L1 texture cache (`hw_ram_block`, blocking 1-miss FSM).
- `atg_tu_filter`: Single-pass nearest-neighbor 1-tap filter (`TU_NEAREST_ONLY=1, TU_ONE_TAP=1`) supporting RGBA8/BGRA8/sRGB/R8/RG8/Depth24_S8.
- Receives `STATE[0..511]` + `STATE[0x200..0x2FF]` (`st_idx[9]=1` vertex texture slots).

## 2. Boundary Channels & Externalized Macros
- **From/To `SU`**: `TexReq` / `TexRsp` (`Class E`).
- **Memory**: `AmbReq` / `AmbRsp` (Client 4).
- **Externalized**: `hw_ram_block` (L1 cache data/tag).
