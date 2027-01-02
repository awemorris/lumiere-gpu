# HamGeek XCKU5P Board Support

Target device: `xcku5p-ffvb676-2-i` (Kintex UltraScale+ KU5P, -2 industrial).

**Target frequency: 400 MHz** for the GPU core clock (`gclk`, `GCLK_DIV=3`, the default).

## Hardware Spec (Verified against Schematic & Reference Projects)
- **DDR4**: 2x `MT40A256M16GE-075E` (32-bit DQ bus, 2666 MT/s, 4:1 PHY = 256-bit AXI4 UI at 333.3 MHz, 1 GiB, 100 MHz differential refclk on `T24`/`U24`).
- **PCIe**: PCIe 3.0 x4 (`xdma` in `AXI_Bridge` mode, 128-bit AXI, BAR0 128 KiB regs, BAR2 64 MiB local window, 1 MSI vector, 100 MHz refclk on `AB7`, `PERSTN` on `F22`).
- **Display**: Direct TMDS LVDS HDMI0 (`T25` clk, `N24`/`V24`/`V23` data, `Y16` `HDMI0_OE`) driven via `ODDRE1` + `OBUFDS` at 5× DDR pixel clock.
- **Clocks & Peripherals**: 50 MHz single-ended oscillator on `E18` (`MMCME4_BASE` VCO = 1500 MHz -> 400 MHz `gclk`, 25 MHz `pclk`, 125 MHz `pclk_5x`: the display has the one mode 640x480@60, `DC_FIXED_VGA`), 8 status LEDs (`LVCMOS18`), PWM fan (`E15`).

## Current Status
- Pinout, clocks, DDR4, PCIe, and HDMI0 constraints verified against HamGeek XCKU5P schematic and reference projects.
- Verilator `--lint-only` clean against `sim/lint/xilinx_stubs.v`.
- Vivado P&R for `xcku5p` requires Kintex UltraScale+ device data installed in Vivado (`make -C boards/atg1-pcie-dgpu-xcku5p ip && make -C boards/atg1-pcie-dgpu-xcku5p`; `GCLK_DIV=4` builds the 300 MHz core).
- ATG3 at 300 MHz draws on the board, in the Vulkan 1.0 and the Vulkan 1.3 configuration: 640x480 on HDMI, a textured model for ten minutes without a fault, and the GPU attaches again after a restart of the host alone.

## Build and Run

This builds the GPU as a PCIe card and runs it with zedBSD on an x86_64 PC. Vivado 2026.1 needs a license file for this part.

### 1. Clone

```sh
git clone --branch atg3-vk10-xcku5p-300mhz https://github.com/awemorris/lumiere-gpu.git
cd lumiere-gpu
```

### 2. Bitstream

```sh
make include/atg_config.vh CFG=atg3-gfx-vk10-fpga-xcku5p
make -C boards/atg1-pcie-dgpu-xcku5p ip
make -C boards/atg1-pcie-dgpu-xcku5p GCLK_DIV=4 VIVADO_TIMEOUT=28800
```

`CFG=atg3-gfx-vk13-fpga-xcku5p` builds the Vulkan 1.3 configuration of the same tag. The result is `build/vivado/atg_xcku5p_top/atg_xcku5p_top.bit`.

### 3. zedBSD

The driver of the GPU is an option of the kernel. In another directory:

```sh
git clone https://github.com/awemorris/zedBSD.git
cd zedBSD
git checkout 8532437126915c52440529005288c60559b8b6ee
cat > lumiere.mk <<'EOF'
PLATFORM := x86_64
CONFIG_DRIVER_PCI_GHCI := y
CONFIG_USERLAND_PROGRAMS += vkcompute vkstage mview
CONFIG_DRIVER_PCI_I915 := n
CONFIG_DRIVER_PCI_XE := n
CONFIG_DRIVER_PCI_NVRTX := n
CONFIG_DRIVER_PCI_AMDRDNA := n
CONFIG_DRIVER_PCI_ACE := n
CONFIG_DRIVER_PCI_INTEL_WIFI := n
CONFIG_DRIVER_USB_RTL8822BU := n
CONFIG_DRIVER_USB_BT := n
CONFIG_DRIVER_BT := n
EOF
make CONFIGMK=lumiere.mk toolchain-cached
make -j8 CONFIGMK=lumiere.mk disk
```

The lines with `n` leave out the drivers whose firmware has a license of its own. To keep one, drop its line and read and accept the license with `make CONFIGMK=lumiere.mk firmware-licenses` before the last command.

This makes the disk image `build/x86_64/hdd-image.img` for a PC with UEFI. Copy it to a USB drive or a disk of the PC, replacing `sdX` with its name:

```sh
sudo dd if=build/x86_64/hdd-image.img of=/dev/sdX bs=4M conv=fsync
```

### 4. Run

The PC must find the GPU when it starts, so write the bitstream while the PC is off and the board has its own power, then switch the PC on and start zedBSD from the disk:

```sh
make -C boards/atg1-pcie-dgpu-xcku5p prog
```

`CABLE=` names another JTAG cable of openFPGALoader. The bitstream goes into the FPGA's memory; write it again after the board was without power.

The user is `user` with the password `user`; `sudo` asks for the same password. `sudo dmesg | grep ghci` shows the driver on the device `10ee:9034`. Stop the graphical login with `sudo service stop greeter`, so that the programs have the GPU and its display. The test programs compute or draw, read the result back and compare it. Each reports `PASS`:

```sh
sudo sh -c 'vkcompute; for s in clear copy draw; do vkstage $s; done'
```

A turning model on the display connected to the board's HDMI:

```sh
sudo mview --direct --device=ghci --model=/usr/share/mview/qs40 --texture=on --spin=60
```
