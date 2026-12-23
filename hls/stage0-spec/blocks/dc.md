# Block Specification: `dc` — Display Controller (`atg_dc`)

- **Top Proc**: `atg_dc_top`
- **Active Config**: `HAS_DISP=1`, `NUM_DC=1`, `DC_FIXED_VGA=1` (640x480@60, `25 MHz` `pclk`), `DC_HAS_CURSOR=0`, `DC_HAS_I2C=0`, `DC_PX_FMT=0`, `DC_FIFO_LOG2=11`, `DC_TEST_MODE=0`.

## 1. Responsibilities & Sub-Blocks
- `atg_dc_regs`: Register interface driven by `atg_cp_disp` (scanout base, pitch, enable, urgent/panic watermarks).
- `atg_dc_dma`: Autonomous scanout DMA on `clk` (`ROOT_CLIENT` on `atg_mc`, unaffected by `quiesce` or `core_rst_n`).
- `atg_dc_fifo`: 2048-word x 64B async pixel FIFO (`hw_afifo` / `hw_ram_block`, `clk` -> `pclk`). Emits `dc_urgent` (`< 40%` = 819 words) and `dc_panic` (`< 20%` = 409 words).
- `atg_dc_tgen` + `atg_dc_tmds`: Fixed 640x480@60 timing generator (`640/16/96/48`, `480/10/2/33`) + 30-bit TMDS encoder on `pclk`.

## 2. Clock Domains & Boundary Channels
- **Clocks**: `clk` (`400 MHz` regs/DMA) and `pclk` (`25 MHz` scanout/TMDS), bridged via `hw_afifo` + `hw_sync`.
- **Memory**: `AmbReq` / `AmbRsp` (`ROOT_CLIENT`).
- **Video Out**: `tmds[29:0]`, `px_rgb[23:0]`, `px_de`, `px_hs`, `px_vs`.
