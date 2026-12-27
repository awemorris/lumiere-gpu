# Block Specification: `top` — GPU Top Integration (`atg_top`)

- **Top Proc**: `atg_top`
- **Active Config**: XCKU5P (`gfx-fpga-xcku5p.mk` as of commit 2b80f4f5 + `atg_xcku5p_top.v` overrides + `HAS_BLT=1`).

## 1. Responsibilities
- Instantiates `am_axi_regs` (`s_*` 64b AXI4 slave + JTAG arbiter) -> 32-bit register bus to `atg_cp`.
- Instantiates all 10 active blocks: `cp`, `cpu`, `vf`, `rx`, `su`, `tu`, `rop`, `blt`, `mc`, `dc`.
- Implements `pt_done[prim_vtx[7:5]]` gating between `VF` (`PrimCmd`), `SU` (`atg_su_pt`), and `RX`.
- Routes `atg_cp_st_pipe` state/reset pipelines to `blt`, `vf`, `rx`, `tu`, `rop`, `su`.
- Drives `irq`, `win_en`, `m_*` AXI4 master (512b), and `tmds[29:0]` / `px_*`.

## 2. Boundary Ports
- `clk` (`400 MHz`), `rst_n`, `pclk` (`25 MHz`), `prst_n`, `mem_ready`, `irq`, `win_en`.
- `s_*` (Host AXI4 Slave, `A_W=17, D_W=64, ID_W=4, LEN_W=8`), `j_*` (JTAG RegBus).
- `m_*` (Memory AXI4 Master, `A_W=64, D_W=512, ID_W=1, LEN_W=8`).
- `tmds[29:0]`, `px_rgb[23:0]`, `px_de`, `px_hs`, `px_vs`.
