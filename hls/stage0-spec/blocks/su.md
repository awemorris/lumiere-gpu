# Block Specification: `su` — Shader Unit (`atg_su`)

- **Top Proc**: `atg_su_top`
- **Active Config**: `NSU=1`, `NPHYS=4` (8 cycles/32-thread warp), `NWARPS=2`, `NREGS=32`, `LDS=1 KiB`, `SFU=1`, `VARY_WORDS=64`, `PACKED=0`, `SUBGROUP=0`, `FRAG_RESERVE=1`.

## 1. Responsibilities & Sub-Blocks
- `atg_su_exec`: Warp scheduler & `EXEC`/`KILLED` masks (helper/killed lanes never fault per §5.12).
- `atg_su_alu` / `atg_su_fpu` / `atg_su_xu` / `atg_su_div`: Integer ALU, IEEE-754 FP32 FPU, SFU (`rcp`, `rsq`, `sin`, `cos`, `exp2`, `log2`, `fsqrt`), integer divider.
- `atg_su_lda`: Per-warp primitive table (`lda` PT words 68/69 return `LAYER`/`VIEWPORT_INDEX` per §5.12).
- `atg_su_lsu` + `atg_su_dcache` + `atg_su_lds` + `atg_su_cbank`: Load/store unit, L1 D$, 1 KiB LDS (`hw_ram_block`), constant bank.
- `atg_su_tex` / `atg_su_tex_ret`: Texture request/response to `TU`.
- `atg_su_pt` (64 entries x 64+3 words, `pt_done`) & `atg_su_exp` (fragment export to `ROP`).

## 2. Boundary Channels & Externalized Macros
- **Memory**: `C_SU_D` (Client 7), `C_SU_I` (Client 8), `C_ATOM` (`atg_mc_atom`, Client 6).
- **Externalized**: `hw_fp_add`, `hw_fp_mul`, `hw_fp_fma`, `hw_fp_div`, `hw_div`, `hw_mul`, `hw_ram_block` (RF/LDS/D$/PT).
