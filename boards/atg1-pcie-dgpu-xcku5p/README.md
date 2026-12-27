# HamGeek XCKU5P Board Support

Target device: `xcku5p-ffvb676-2-i` (Kintex UltraScale+ KU5P, -2 industrial).

## Hardware Spec (Verified against Schematic & Reference Projects)
- **DDR4**: 2x `MT40A256M16GE-075E` (32-bit DQ bus, 2666 MT/s, 4:1 PHY = 256-bit AXI4 UI at 333.3 MHz, 1 GiB, 100 MHz differential refclk on `T24`/`U24`).
- **PCIe**: PCIe 3.0 x4 (`xdma` in `AXI_Bridge` mode, 128-bit AXI, BAR0 128 KiB regs, BAR2 64 MiB local window, 1 MSI vector, 100 MHz refclk on `AB7`, `PERSTN` on `F22`).
- **Display**: Direct TMDS LVDS HDMI0 (`T25` clk, `N24`/`V24`/`V23` data, `Y16` `HDMI0_OE`) driven via `ODDRE1` + `OBUFDS` at 5× DDR pixel clock.
- **Clocks & Peripherals**: 50 MHz single-ended oscillator on `E18` (`MMCME4_BASE` VCO = 1500 MHz -> 400 MHz `gclk`, 25 MHz `pclk`, 125 MHz `pclk_5x`: the display has the one mode 640x480@60, `DC_FIXED_VGA`), 8 status LEDs (`LVCMOS18`), PWM fan (`E15`).

## Current Status
- Pinout, clocks, DDR4, PCIe, and HDMI0 constraints verified against HamGeek XCKU5P schematic and reference projects.
- Verilator `--lint-only` clean against `sim/lint/xilinx_stubs.v`.
- Vivado P&R for `xcku5p` requires Kintex UltraScale+ device data installed in Vivado (`make -C boards/atg1-pcie-dgpu-xcku5p ip && make -C boards/atg1-pcie-dgpu-xcku5p`; `GCLK_DIV=4` builds the 300 MHz core).
- ATG3 (Vulkan 1.0) at 300 MHz draws on the board: 640x480 on HDMI, a textured model for ten minutes without a fault, and the GPU attaches again after a restart of the host alone. To build it, from the top of the repository:

```bash
make include/atg_config.vh CFG=atg3-gfx-vk10-fpga-xcku5p
make -C boards/atg1-pcie-dgpu-xcku5p ip
make -C boards/atg1-pcie-dgpu-xcku5p GCLK_DIV=4 VIVADO_TIMEOUT=28800
```
