# Moonphaser SoC v1 — HamGeek XCKU5P (`xcku5p-ffvb676-2-i`)

Standalone RV64G + Lumiere GPU + 1 GiB DDR4 UMA SoC for the **HamGeek XCKU5P** board (under active hardware/software co-design).

## 1. Architecture Overview

- **CPU**: `sukuna_top` (Sukuna RV64G + Sv39, `RESET_PC = 0x0000_0000_0001_0000`, internal CLINT + PLIC, `cpu_clk = 200 MHz` default [`CPU_DIVIDE = 6`])
- **GPU**: `atg_top` (`rtl/gpu/gpu-v003-ultrascale+`, Unified Memory `HOST_LIMIT = 0xC000_0000`, `gpu_clk = 300 MHz` default [`GPU_DIVIDE = 4`], HDMI0 640×480@60, JTAG `BSCANE2`)
- **Main Memory**: `moonphaser_mig` → `atg_xcku5p_ddr4` (2× MT40A256M16GE-075E, 32-bit, 2666 MT/s, **1 GiB UMA** at `0x8000_0000..0xBFFF_FFFF`, 256-bit AXI4 @ 333.33 MHz `ui_clk`, 30-bit address)
- **Interconnect**: `mp_soc_xbar` (`periph_clk = 100 MHz`)
  - 36-bit internal AXI address space (`64 GiB`) with `DECERR` guards on NULL (`0x0000_0000`), unmapped gaps, and out-of-range DDR4 master accesses
  - Reset-safe `mp_mmio_demux` (1-to-9) & `mp_cpu_axi128_split`: immediate error for peripherals held in soft reset (`HAS_SLAVE_RST_IN=1`) — `SLVERR` (`2'b10`) for non-PCIe peripherals, all-1s (`0xFFFF_FFFF`) + `OKAY` (`2'b00`) on read / `OKAY` on write for PCIe RP CSR/ECAM on reset or timeout, and all-1s + `OKAY` on read / `OKAY` on write for PCIe outbound memory windows (`0x4000_0000`, `0x4_0000_0000`) during reset (`PCIE_ERR_SLVERR=0` default; `SLVERR` when `1`) — plus `mp_mmio_demux` watchdog timeout (`4096` cycles general, `2,000,000` cycles PCIe CSR/ECAM; keep `RP_CPL_TIMEOUT <= 138,832`; note the 128-bit PCIe outbound memory windows in `mp_cpu_axi128_split` have no crossbar timeout), stale-response drain, and sticky per-slave fault latch (a faulted slave returns immediate error until reset) so BootROM/OCM/SysRegs never hang; as an explicit AXI exception, the demux drops downstream `VALID` on timeout or target reset rather than holding `VALID` until `READY`
  - 4-Master 256-bit DDR4 crossbar (`mp_mem_xbar_256`): GPU (512→256) + Sukuna CPU (128→256) + Ethernet DMA (64→256) + PCIe RP Inbound DMA (128→256) → full-width 256-bit 32B-aligned bursts (`AxSIZE=3'b101`, compatible with `C0.DDR4_AxiNarrowBurst=false`) to DDR4 MIG `addr[29:0]`; mid-flight master reset burst abort/zero-strobe padding & R-beat drain
- **PCIe Root Port (`ENABLE_PCIERP = 1`)**:
  - `mp_pcie_rp_xcku5p` (`rtl/soc/mp1/pcierp/`, lightweight PCIe Gen3 x4 Root Port soft bridge over `pcie4_uscale_plus:1.3` @ 250 MHz `user_clk`, GTY Quad X0Y15 / PCIE4 X0Y0)
  - Reset-isolating async AXI CDC bridges (`am_axi_cdc` for CSR/ECAM, `am_axi4_cdc` for 128-bit Outbound MMIO32/MMIO64 and 128-bit Inbound DMA) between `periph_clk` (100 MHz) and `pcie_user_clk` (250 MHz)
  - 8 MSI vectors (`PLIC IRQ 8..15`) + 4 virtual-wire INTx (`PLIC IRQ 16..19`) + `RESET_CTRL[3]` (`pcie_sw_rst_n`)
- **Peripherals (`periph_clk = 100 MHz`)**:
  - `mp_bootrom`: 32 KiB BRAM BootROM initialized from `fw/mp1-bootrom/bootrom.hex` (uninitialized fallback `jal x0, 0`)
  - `mp_ocm`: 32 KiB On-Chip SRAM (BootROM stack & scratchpad; top 32 bytes `0x0002_7FE0..0x0002_7FFF` are FF-backed and cleared on `!rst_n` for warm-reset-safe Hart 1 wakeup mailbox)
  - `mp_uart16550`: NS16550A-compatible UART0 (115200 8N1 default, 16B TX/RX FIFOs, IIR-read-clearing THRE IRQ latch)
  - `mp_sysregs`: SoC ID (`"MPS1"`), DDR4 calibration status, LEDs, 24 kHz Fan PWM, SW resets, uptime counter
  - `mp_sdio`: 4-bit SDIO / SDHC & SDXC controller (512B TX/RX FIFOs, HW CRC7 & 4× CRC16, clock divider 400 kHz → 25 MHz [`CLKDIV >= 1`; `sd_helper` uses `CLKDIV = 2` (16.7 MHz), BootROM uses `CLKDIV = 1` (25 MHz)], clock stretching, 32-bit `TIMEOUT` default 5,000,000 SD clocks = 300 ms @ 16.7 MHz / 200 ms @ 25 MHz)
  - `mp_eth_gmii`: Realtek RTL8211EG 1000/100M GMII/MII Ethernet MAC (TX/RX 16B ring descriptor DMA over 64-bit AXI4 Master with 4 KiB burst splitting, HW IEEE 802.3 CRC-32 FCS, dual-slot 2 KiB ping-pong RX buffer + 36-bit 4B/cycle RX CDC FIFO, 100M MII `eth_tx_clk` pacing, glitch-free 2-phase CDC `SW_RESET`, Clause 22 MDIO master)

## 2. Clock Tree (`moonphaser_clk.v`)

| Source | MMCM | VCO | Output | Freq | Consumer |
|---|---|---|---|---|---|
| `sys_clk` (50 MHz, `E18`) | `mmcm_soc` | 1200 MHz (`×24`) | `CLKOUT0 (/GPU_DIVIDE, default /4)` | **300 MHz** (default) | `gpu_clk` (`atg_top`, `1200 / GPU_DIVIDE` MHz) |
| `sys_clk` | `mmcm_soc` | 1200 MHz | `CLKOUT1 (/CPU_DIVIDE, default /6)` | **200 MHz** (default) | `cpu_clk` (`sukuna_top`, `1200 / CPU_DIVIDE` MHz) |
| `sys_clk` | `mmcm_soc` | 1200 MHz | `CLKOUT2 (/PER_DIVIDE, default /12)` | **100 MHz** (default) | `periph_clk` (`mp_soc_xbar` + all peripherals, `1200 / PER_DIVIDE` MHz) |
| `sys_clk` | `mmcm_px_eth` | 1500 MHz (`×30`) | `CLKOUT1 (/60)` | **25 MHz** | `pclk` (HDMI0 640×480@60) |
| `sys_clk` | `mmcm_px_eth` | 1500 MHz | `CLKOUT2 (/12)` | **125 MHz** | `eth_gtx_clk` (RTL8211EG GMII TX) |
| `sys_clk` | `mmcm_px_eth` | 1500 MHz | `CLKOUT3 (/12)` | **125 MHz** | `pclk_5x` (HDMI0 5× TMDS DDR) |
| `ddr4_clk_p/n` (100 MHz, `T24/U24`) | MIG PLL | — | `ui_clk` | **333.33 MHz** | `atg_xcku5p_ddr4` |
| `pcie_refclk_p/n` (100 MHz, `AB7`) | `pcie4_uscale_plus` | — | `user_clk` | **250 MHz** | `mp_pcie_rp_xcku5p` (`mp_pcie_rp_core`) |
| `eth_rx_clk` (`D14`, HDGC) | — | — | `eth_rx_clk_bufg` | **125 / 25 MHz** | `mp_eth_gmii` RX MAC |

## 3. Memory Map (36-bit Internal AXI Address Space)

| Base Address | End Address | Size | Target | Notes |
|---|---|---|---|---|
| `0x0_0000_0000` | `0x0_0000_FFFF` | 64 KiB | Unmapped / NULL Guard | Returns AXI `DECERR` (`2'b11`) |
| `0x0_0001_0000` | `0x0_0001_7FFF` | 32 KiB | **BootROM** (`mp_bootrom`) | `RESET_PC = 0x0001_0000`, RO (`SLVERR` on write) |
| `0x0_0002_0000` | `0x0_0002_7FFF` | 32 KiB | **OCM SRAM** (`mp_ocm`) | BootROM stack & scratchpad |
| `0x0_0200_0000` | `0x0_0200_FFFF` | 64 KiB | **CLINT** | Internal to `sukuna_top` |
| `0x0_0C00_0000` | `0x0_0FFF_FFFF` | 64 MiB | **PLIC** | Internal to `sukuna_top` |
| `0x0_1000_0000` | `0x0_1000_0FFF` | 4 KiB | **UART0** (`mp_uart16550`) | NS16550A (reg-shift = 2, 115200 8N1) |
| `0x0_1001_0000` | `0x0_1001_FFFF` | 64 KiB | **SoC SysRegs** (`mp_sysregs`) | SoC ID `"MPS1"`, LEDs, Fan PWM, DDR4 cal_done |
| `0x0_1002_0000` | `0x0_1002_FFFF` | 64 KiB | **SDIO Controller** (`mp_sdio`) | 4-bit SDIO / SDHC & SDXC |
| `0x0_1004_0000` | `0x0_1004_FFFF` | 64 KiB | **Ethernet MAC** (`mp_eth_gmii`) | RTL8211EG GMII + Ring DMA |
| `0x0_1005_0000` | `0x0_1005_FFFF` | 64 KiB | **PCIe RP CSRs** (`mp_pcie_rp_csr`) | `addr[11:0]` via `am_axi_cdc`, `DECERR` if `ENABLE_PCIERP=0` |
| `0x0_2000_0000` | `0x0_200F_FFFF` | 1 MiB | **Lumiere GPU BAR0** (`atg_top`) | GHCI MMIO (`addr[16:0]` via `am_axi_cdc`) |
| `0x0_3000_0000` | `0x0_3FFF_FFFF` | 256 MiB | **PCIe ECAM** (`mp_pcie_rp_ecam`) | 28-bit ECAM (`addr[27:0]` via `am_axi_cdc`, `DECERR` if `ENABLE_PCIERP=0`) |
| `0x0_4000_0000` | `0x0_5FFF_FFFF` | 512 MiB | **PCIe 32-bit MMIO** (`mp_pcie_rp_out_mmio`) | 128-bit AXI4 via `am_axi4_cdc` (3DW `MRd`/`MWr`, `DECERR` if `ENABLE_PCIERP=0`) |
| `0x0_8000_0000` | `0x0_BFFF_FFFF` | 1 GiB | **Main Memory (DDR4 UMA)** | Shared by CPU, GPU, ETH DMA, PCIe Inbound DMA (`addr[29:0]` to MIG) |
| `0x4_0000_0000` | `0x7_FFFF_FFFF` | 16 GiB | **PCIe 64-bit Prefetchable MMIO** (`mp_pcie_rp_out_mmio`) | 128-bit AXI4 via `am_axi4_cdc` (4DW `MRd`/`MWr`, `DECERR` if `ENABLE_PCIERP=0`) |
| `0x8_4000_0000` | `0x8_7FFF_FFFF` | 1 GiB | **Uncached DDR4 Alias** (CPU only) | 1:1 alias of `0x0_8000_0000..0x0_BFFF_FFFF` for CPU `AxCACHE==4'b0000` accesses (`DECERR` for `AxCACHE!=4'b0000` and non-CPU masters) |

## 4. PLIC Interrupt Map (`0x0C00_0000`)

| PLIC Source | `ext_irq_i` bit | Peripheral | Trigger |
|---|---|---|---|
| 0 | `[0]` | Reserved (tied 0) | — |
| **1** | `[1]` | **Lumiere GPU** (`atg_top.irq`) | Level high |
| **2** | `[2]` | **SDIO Controller** (`mp_sdio.irq_o`) | Level high |
| **3** | `[3]` | **Ethernet MAC** (`mp_eth_gmii.irq_o`) | Level high |
| **4** | `[4]` | **UART0** (`mp_uart16550.irq_o`) | Level high |
| 5..7 | `[7:5]` | Reserved (tied 0) | — |
| **8..15** | `[15:8]` | **PCIe RP MSI 0..7** (`mp_pcie_rp_xcku5p.irq_o[7:0]`) | Level high |
| **16..19** | `[19:16]` | **PCIe RP INTx INTA..INTD** (`mp_pcie_rp_xcku5p.intx_o[3:0]`) | Level high |
| 20..31 | `[31:20]` | Reserved (tied 0) | — |

## 5. Peripheral Register Maps

### 5.1 UART0 (`0x1000_0000`, NS16550A, 32-bit word-aligned)
- `0x00`: `RBR` (RO, DLAB=0) / `THR` (WO, DLAB=0) / `DLL` (RW, DLAB=1, default `54`)
- `0x04`: `IER` (RW, DLAB=0: `[0]` RX avail, `[1]` THRE) / `DLM` (RW, DLAB=1, default `0`)
- `0x08`: `IIR` (RO) / `FCR` (WO: `[0]` FIFO_EN, `[1]` RX_CLR, `[2]` TX_CLR)
- `0x0C`: `LCR` (RW: `[1:0]` WLS=3 8N1, `[7]` DLAB)
- `0x10`: `MCR` (RW: `[4]` LOOP digital loopback)
- `0x14`: `LSR` (RO: `[0]` DR, `[1]` OE, `[5]` THRE, `[6]` TEMT)
- `0x18`: `MSR` (RO: `0xB0`)
- `0x1C`: `SCR` (RW: 8-bit scratch)

### 5.2 SoC SysRegs (`0x1001_0000`)
- `0x00` `SOC_ID` (RO): `0x4D505331` (`"MPS1"`)
- `0x04` `VERSION` (RO): `0x00010000`
- `0x08` `STATUS` (RO): `[0]` DDR4 `cal_done`, `[1]` `mmcm_locked`, `[2]` GPU IRQ, `[3]` SDIO IRQ, `[4]` ETH IRQ, `[5]` UART IRQ, `[6]` PCIe `user_lnk_up`, `[7]` PCIe IRQ (OR of MSI/INTx)
- `0x0C` `LED_CTRL` (RW): `[7:0]` SW LED value, `[8]` SW override enable (`0`=HW status/heartbeat)
- `0x10` `FAN_PWM` (RW): `[7:0]` duty (`0..255`, default `255`), `[8]` enable (`1`)
- `0x14` `RESET_CTRL` (RW): `[0]` `gpu_rst_n`, `[1]` `sdio_rst_n`, `[2]` `eth_rst_n`, `[3]` `pcie_rst_n` (default `4'b1111`)
- `0x18` `CLK_FREQ_CPU` (RO): `1_200_000_000 / CPU_DIVIDE` (default `200000000` for `CPU_DIVIDE = 6`)
- `0x1C` `CLK_FREQ_PERIPH` (RO): `1_200_000_000 / PER_DIVIDE` (default `100000000` for `PER_DIVIDE = 12`)
- `0x20` `CLK_FREQ_GPU` (RO): `1_200_000_000 / GPU_DIVIDE` (default `300000000` for `GPU_DIVIDE = 4`)
- `0x24` `MEM_SIZE_MB` (RO): `1024`
- `0x28` `SCRATCH0` (RW), `0x2C` `SCRATCH1` (RW)
- `0x30` `UPTIME_LO` (RO), `0x34` `UPTIME_HI` (RO)
- `0x40` `CAPS` (RO): `[0]` `MMIO_FAULT` present, `[1]` `MEMERR_*` + crossbar W-drain SLVERR present (wired from `mp_soc_xbar`), `[2]` soft reset present (`0`), `[3]` PLIC IRQ 5 wired (`0`), `[4]` uncached DDR4 alias window (`0x8_4000_0000..0x8_7FFF_FFFF`) present (`1`). Value `0x00000013`.
- `0x44` `MMIO_FAULT` (RO): `[8:0]` sticky write timeout flags (`M0..M8`), `[24:16]` sticky read timeout flags (`M0..M8`). M0–M3 clear on `soc_rst_n_p`; M4–M8 clear on their `RESET_CTRL` bit or `soc_rst_n_p`.
- `0x48` `MEMERR_STAT` (W1C/RO): `[0]` `VALID` (W1C), `[1]` `MORE` (W1C), `[4]` `KIND` (RO: `0`=writeback, `1`=refill read), `[9:8]` `RESP` (RO: `2`=SLVERR, `3`=DECERR), `[31:16]` `COUNT` (RO, total recorded DDR errors, saturates at `0xFFFF`). Persists across JTAG reset-hold; cleared by `periph_rst_n` or JTAG `ERR_STAT` clear while `soc_rst_n_p=0`.
- `0x4C` `MEMERR_ADDR_LO` (RO): physical address `[31:6]` (`[5:0]=0`)
- `0x50` `MEMERR_ADDR_HI` (RO): physical address `[35:32]` in `[3:0]` (upper bits `0`)
- `0x54..0x5C`: reserved (reads `0`)

### 5.3 4-bit SDIO Controller (`0x1002_0000`)
- `0x00` `CTRL` (RW): `[0]` `CLK_EN`, `[1]` `BUS_WIDTH_4`, `[2]` `SW_RESET`(W1P; reads `1` while completing an active `sd_clk` HIGH half-period — software performing read-modify-write on `CTRL` must clear bit 2 to avoid re-triggering `SW_RESET`), `[3]` `TX_FIFO_CLR`(W1P), `[4]` `RX_FIFO_CLR`(W1P), `[5]` `INIT_CLKS`(W1P, 80 SD clocks), `[6]` `RX_SAMPLE_FALL` (`0`=sample CMD/DAT on rising edge, `1`=falling edge)
- `0x04` `CLKDIV` (RW): `[15:0]` divider (`f_sd = f_periph / (2*(DIV+1))`, default `124` = 400 kHz; `1` = 25 MHz; `2` ≈ 16.7 MHz @ 100 MHz `periph_clk`). **Minimum effective divider**: effective divider and readback are `max(1, written 16-bit)` — writing `0` is treated as `1` and reads back `1` (the raw register is not clamped on write so byte-wise AXI writes do not corrupt intermediate values). `moonphaser_xcku5p.xdc` SDIO timing constraints cover **25 MHz max (`CLKDIV >= 1`, Default Speed)**. BootROM (`fw/mp1-bootrom/bootrom.c`) uses `CLKDIV = 124` (400 kHz init) and `CLKDIV = 1` (25 MHz data transfer); `sd_helper` uses `CLKDIV = 2` (16.7 MHz).
- `0x08` `CMD` (RW): `[5:0]` index, `[7:6]` resp (`0`=none, `1`=48b, `2`=136b R2; `3` sanitized to 48b), `[8]` `CHECK_CRC`, `[9]` `CHECK_BUSY`, `[10]` `DATA_EN`, `[11]` `DATA_WRITE`, `[15]` `START` (byte-strobe merged; accepted when `CMD_BUSY==0 && DAT_BUSY==0 && INIT_BUSY==0`, or queued during pending `SW_RESET` when no `INIT_CLKS`/`START` is already queued, latching `ARG`/`BLKSIZE`/`BLKCNT` at write time without setting `STATUS[15]`; otherwise dropped with sticky `STATUS[15]=1`)
- `0x0C` `ARG` (RW): 32-bit command argument
- `0x10` `BLKSIZE` (RW): `[11:0]` block size in bytes (default `512`)
- `0x14` `BLKCNT` (RW): `[15:0]` block count (default `1`)
- `0x18` `STATUS` (RO): `[0]` `CMD_BUSY` (also `1` during pending `SW_RESET`, queued `START`, and final 8 trailing SD clocks), `[1]` `DAT_BUSY` (`1` while DAT RX/TX active or an RX FIFO push is in flight; `RX_LEVEL` never increases after `DAT_BUSY=0`), `[2]` `CARD_BUSY`, `[3]` `CMD_DONE`, `[4]` `DAT_DONE`, `[5]` `CMD_TIMEOUT`, `[6]` `CMD_CRC_ERR`, `[7]` `DAT_TIMEOUT`, `[8]` `DAT_CRC_ERR`, `[9]` `WR_CRC_NAK`, `[10]` `TX_EMPTY`, `[11]` `TX_FULL`, `[12]` `RX_EMPTY`, `[13]` `RX_FULL`, `[14]` `INIT_BUSY`, `[15]` `CMD_BUSY_DROP`, `[23:16]` `TX_LEVEL`, `[31:24]` `RX_LEVEL`
- `0x1C` `IRQ_STAT` (RW1C): `[0]` `CMD_DONE`, `[1]` `DAT_DONE`, `[2]` `ERR`
- `0x20` `IRQ_EN` (RW): `[2:0]` mask
- `0x24..0x30` `RESP0..RESP3` (RO): response words
- `0x34` `DATA` (RW): write pushes TX FIFO (requires non-zero `WSTRB`), read pops RX FIFO (little-endian 32-bit words)
- `0x38` `TIMEOUT` (RW): `[31:0]` data/busy timeout in SD clocks (default `5,000,000` = 300 ms @ 16.7 MHz / 200 ms @ 25 MHz; CMD `Ncr` response wait capped at `min(TIMEOUT, 256)` SD clocks; read DAT timeout counts from the end of CMD TX)

**SDIO Operational & Error-Recovery Contract**:
- **Clean `sd_clk` stop & `SW_RESET` escape**: Clearing `CLK_EN` or writing `SW_RESET` while `sd_clk` is HIGH finishes the active HIGH half-period cleanly before stopping LOW (never truncating HIGH/LOW widths or period). Even with simultaneous `CLK_EN=0`, active `rx_stall`/`tx_stall`, or any CMD/DAT state, within `CLKDIV + 1` plus a few `periph_clk` cycles of writing `SW_RESET`, `STATUS[0]`/`[1]`/`[14]` and `CTRL[2]` read `0` and both FIFOs are empty. `SW_RESET` releases CMD/DAT OE immediately, cancels queued `START`/`INIT_CLKS`, and overrides same-cycle completion/timeout so `STATUS` result bits and `IRQ_STAT` clear to `0`. Writing `CTRL` with bit 2=`0` while `SW_RESET` is pending does not cancel the wait or truncate clock widths.
- **Fast `Nac` parallel DAT read & `CMD_TIMEOUT` cleanup**: For read commands, DAT RX arms at the end of CMD TX so fast `Nac=2` cards are captured during response reception; both `DAT_DONE` (e.g., short 8B/64B blocks) and `DAT_TIMEOUT` may therefore assert before `CMD_DONE` while response reception continues (`CMD_BUSY=1`, with both CMD and DAT results preserved). On `CMD_TIMEOUT`, DAT RX aborts cleanly without requiring `SW_RESET`: already-pushed words remain in RX FIFO, any partial 1..3-byte word is discarded, previously latched `DAT_*` flags remain, and same-edge `STATUS[4]`/`IRQ_STAT[1]` agree. Software must clear FIFOs (`RX_FIFO_CLR`/`TX_FIFO_CLR` or `SW_RESET`) before the next data command (non-data commands like CMD12/CMD13 may be issued directly); starting a new read with a full RX FIFO stalls `sd_clk` via `rx_stall` and pauses `CMD_TIMEOUT` until drained.
- **Write response errors & trailing clocks**: On write `CMD_TIMEOUT`, DAT TX does not start (0 bits driven, `DAT_BUSY`/`DAT_DONE`/`DAT_TIMEOUT`=0, pre-loaded TX FIFO words remain and must be cleared before the next write). On write `CMD_CRC_ERR`, DAT TX still starts (if TX FIFO is empty, `tx_stall` holds `DAT_BUSY=1` until `SW_RESET`, so software should verify error-free `CMD_DONE` before pushing TX data). `WR_CRC_NAK` aborts remaining blocks and sets `DAT_DONE=1` (TX FIFO may retain remaining words). During the final 8 trailing SD clocks, `CMD_BUSY=1` and `DAT_BUSY=0`.

### 5.4 Ethernet MAC (`0x1004_0000`, RTL8211EG GMII/MII)
- `0x00` `CTRL` (RW): `[0]` `TX_EN`, `[1]` `RX_EN`, `[2]` `SPEED_100` (100M MII paced by `eth_tx_clk`, 24-nibble IFG), `[3]` `TX_CRC_EN`(1), `[4]` `TX_PAD_EN`(1), `[5]` `RX_DROP_BAD_CRC`(1), `[6]` `RX_STRIP_FCS`(1), `[7]` `PHY_RST_N`(1), `[8]` Reserved (reads `0`, writes ignored; loopback uses PHY MDIO `BMCR[14]` or external cable), `[15]` `SW_RESET`(W1P: finishes active AXI4 burst gracefully with zero strobe, stretches 2-phase CDC reset across PHY clocks, clears FIFOs & ring heads/tails)
- `0x04` `STATUS` (RO): `[0]` `TX_BUSY`, `[1]` `RX_BUSY`, `[2]` `MDIO_BUSY`, `[3]` `TX_RING_EMPTY`, `[4]` `RX_RING_EMPTY`, `[5]` `TX_HALT` (set on TX descriptor AXI read error to halt TX ring fetching; cleared by `CTRL.SW_RESET` or `CTRL.TX_EN=0`), `[6]` `TX_MAC_BUSY` (`1` while any TX frame is queued in the TX CDC FIFO or shifting out through GMII/MII preamble, payload, pad, FCS, or IFG; poll `TX_BUSY==0 && TX_MAC_BUSY==0` before `SW_RESET` or `SPEED_100` change to avoid wire truncation), `[17:16]` `RX_SPEED` (RO, glitch-free `eth_rx_clk_i` frequency measurement over a 4096-cycle / 40.96 µs `periph_clk` window via Gray-coded CDC counter, preserved across `CTRL.SW_RESET`: `2'b00` = RX clock stopped `< 1.25 MHz` [`delta < 51`, e.g. PHY reset / power-down — **NOT a reliable cable-unplugged indicator**, see Note 2], `2'b01` = 10M `~2.5 MHz` [`1.25..12.5 MHz`, `51 <= delta < 512`; **unsupported by MAC — drivers MUST NOT enable TX/RX**], `2'b10` = 100M `~25 MHz` [`12.5..75 MHz`, `512 <= delta < 3072` → set `CTRL.SPEED_100 = 1`], `2'b11` = 1000M `~125 MHz` [`>= 75 MHz`, `delta >= 3072` → set `CTRL.SPEED_100 = 0`]; to filter a single-window transient during speed transitions, drivers MUST sample `RX_SPEED` twice separated by `>= 50 µs` and adopt only matching readings), `[18]` `RX_CLK_ALIVE` (`1` when `RX_SPEED != 2'b00`), `[19]` `RX_SPEED_VALID` (`1` once the first 40.96 µs measurement window after hard reset completes)
- `0x08` `IRQ_STAT` (RW1C): `[0]` `TX_DONE`, `[1]` `RX_DONE`, `[2]` `RX_CRC_ERR`, `[3]` `MDIO_DONE`, `[4]` `DMA_ERR`
- `0x0C` `IRQ_EN` (RW): `[4:0]` mask
- `0x10` `MAC_LO` (RW, default `0x00112233`), `0x14` `MAC_HI` (RW: `[15:0]` default `0x0200` → wire/network order `02:00:00:11:22:33`, `[31]` `PROMISC` default 1)
- `0x18/0x1C` `TX_RING_BASE_LO/HI` (16B aligned), `0x20` `TX_RING_LEN`, `0x24` `TX_RING_HEAD` (RO), `0x28` `TX_RING_TAIL` (RW)
- `0x2C/0x30` `RX_RING_BASE_LO/HI` (16B aligned), `0x34` `RX_RING_LEN`, `0x38` `RX_RING_HEAD` (RO), `0x3C` `RX_RING_TAIL` (RW)
- `0x40` `MDIO_CTRL` (`[4:0]` REGAD, `[12:8]` PHYAD, `[13]` WRITE, `[15]` START ignored while busy, `[23:16]` CLKDIV latched on START, `0` clamped to `19` = 2.5 MHz), `0x44` `MDIO_WDATA`, `0x48` `MDIO_RDATA` (RO)
- `0x50` `TX_PKT_CNT`, `0x54` `RX_PKT_CNT`, `0x58` `RX_CRC_ERR_CNT` (valid `>=64B` bad-CRC frames when `RX_EN=1`), `0x5C` `RX_DROP_CNT` (ring full / FIFO overflow / runt `<64B`)

**16-byte Ring Descriptor Format (little-endian, 16-byte aligned in DDR4)**:
- Word 0 (`+0x00`, 64-bit): `buf_addr[63:0]` (8-byte aligned physical address; DMA splits bursts at 4 KiB boundaries)
- Word 1 (`+0x08`, 64-bit):
  - `[15:0]` `len`: TX payload length (`1..1536`, invalid length writes back `DONE=1, ERR=1, OWN=0` and raises `DMA_ERR`); RX input = buffer capacity in bytes (`0` defaults to `2048`), RX writeback = actual bytes written (`<= min(buf_cap, 2048)`)
  - `[30]` `INTR`: gates `TX_DONE`/`RX_DONE` IRQ assertion on completion
  - `[31]` `OWN`: `1`=MAC owned; cleared to `0` by MAC on completion
  - `[47:32]` `status`: TX: bit 32 `DONE`, bit 33 `ERR`; RX: bit 32 `OK`, bit 33 `CRC_ERR`, bit 34 `RX_ER`, bit 35 `TRUNC` (set & `OK=0` if frame exceeded buffer capacity or 2048B; `OK=0` with `CRC_ERR=0`, `RX_ER=0`, and `TRUNC=0` indicates an AXI DMA write error alongside `IRQ_STAT.DMA_ERR`)

## 6. Verified HamGeek XCKU5P Pinout Table (`XCKU5P原理图.pdf`, 11/10/2025)

| Interface | Port | Schematic Net | Pin | Bank | VCCO | IOSTANDARD |
|---|---|---|---|---|---|---|
| Clock | `sys_clk` | `CLK_50M` | `E18` | 67 | +1.8V (`+ADJ`) | `LVCMOS18` |
| Reset | `cpu_reset` | `KEY_PL3` (K4) | `P19` | 65 | +1.2V | `LVCMOS12` |
| DDR4 RefClk | `ddr4_clk_p/n` | `USER1_CLK_P/N` | `T24` / `U24` | 65 | +1.2V | `DIFF_SSTL12` |
| UART0 TX | `uart_tx` | `UART1_FPGA2PC` | `G16` | 67 | +1.8V | `LVCMOS18` |
| UART0 RX | `uart_rx` | `UART1_PC2FPGA` | `H16` | 67 | +1.8V | `LVCMOS18` |
| SDIO CLK | `sd_clk` | `SD_CLK` | `AE15` | 84 | **+3.3V** | **`LVCMOS33`** |
| SDIO CMD | `sd_cmd` | `SD_CMD` | `AD15` | 84 | **+3.3V** | **`LVCMOS33`** |
| SDIO DAT[0..3] | `sd_dat[0..3]` | `SD_DAT0..3` | `AF13`, `AE13`, `AF15`, `AF14` | 84 | **+3.3V** | **`LVCMOS33`** |
| ETH GTX_CLK | `eth_gtx_clk` | `ETHPL_GTX_CLK` | `E13` | 87 | **+3.3V** | **`LVCMOS33`** |
| ETH TXCLK | `eth_tx_clk` | `ETHPL_TXCLK` | `C13` | 87 | +3.3V | `LVCMOS33` |
| ETH TXEN / TXER | `eth_tx_en` / `eth_tx_er` | `ETHPL_TXEN` / `ETHPL_TXER` | `F14` / `A14` | 87 | +3.3V | `LVCMOS33` |
| ETH TXD[0..7] | `eth_txd[0..7]` | `ETHPL_TXD0..7` | `E12`, `F13`, `C14`, `C12`, `B12`, `A12`, `A13`, `B14` | 87 | +3.3V | `LVCMOS33` |
| ETH RXCLK | `eth_rx_clk` | `ETHPL_RXCLK` (HDGC) | `D14` | 87 | +3.3V | `LVCMOS33` |
| ETH RXDV / RXER | `eth_rx_dv` / `eth_rx_er` | `ETHPL_RXDV` / `ETHPL_RXER` | `H12` / `J12` | 87 | +3.3V | `LVCMOS33` |
| ETH RXD[0..7] | `eth_rxd[0..7]` | `ETHPL_RXD0..7` | `F12`, `G14`, `G12`, `H14`, `J15`, `J14`, `H13`, `J13` | 87 | +3.3V | `LVCMOS33` |
| ETH RSTB | `eth_rst_n` | `ETHPL_RSTB` | `D13` | 87 | +3.3V | `LVCMOS33` |
| HDMI0 TMDS | `hdmi_tmds_clk_p/n`, `hdmi_tmds_p/n[0..2]` | `HDMI1_CLK`, `HDMI1_DATA0..2` | `T25/U25`, `N24/P24`, `V24/W24`, `V23/W23` | 65 | +1.2V | `DIFF_SSTL12` |
| HDMI0 OE | `hdmi_oe` | `HDMI1_OUT_EN` | `Y16` | 84 | +3.3V | `LVCMOS33` |
| LEDs | `led[0..7]` | `LED0..LED7` | `E16`, `E17`, `F15`, `D15`, `B16`, `D18`, `G15`, `E22` | 67 | +1.8V | `LVCMOS18` |
| Fan PWM | `fan_pwm` | `FAN_PWM` | `E15` | 67 | +1.8V | `LVCMOS18` (active-low, `PULLDOWN TRUE`) |
| PCIe RefClk | `pcie_refclk_p/n` | `PCIE_REFCLK_P/N` | `AB7` / `AB6` | 225 (GTY) | MGT | `IBUFDS_GTE4` |
| PCIe PERST# | `pcie_perst_n` | `PCIE_PERST_N` | `F22` | 67 | +1.8V | `LVCMOS18` (pull-up) |
| PCIe TX[0..3] | `pcie_txp/n[0..3]` | `PCIE_TX0..3` | `AC5`, `AD7`, `AE9`, `AF7` | 225 (GTY) | MGT | GTY Quad X0Y15 |
| PCIe RX[0..3] | `pcie_rxp/n[0..3]` | `PCIE_RX0..3` | `AB2`, `AD2`, `AE4`, `AF2` | 225 (GTY) | MGT | GTY Quad X0Y15 |

### Important Hardware & Integration Notes
1. **Bank 84 SDIO Voltage (`LVCMOS33`)**: The vendor SD SPI example (`XCKU5P_sd/pins.xdc`) mistakenly marked `SD_*` as `LVCMOS18`, but `XCKU5P原理图.pdf` Page 4 (`U0H`) confirms `VCCO_84` (AC15, Y14) is **+3.3V**, MicroSD slot J8 runs at +3.3V with 4.7 kΩ pull-ups, and `HDMI1_OUT_EN` (`Y16`) shares Bank 84 as `LVCMOS33`. Using `LVCMOS33` avoids a Vivado Bank 84 VCCO conflict and matches the physical rail.
2. **RTL8211EG MDC / MDIO on HamGeek XCKU5P & MDIO-less Link Speed Detection**: All 24 I/O pins of Bank 87 (`U0G`, Page 4) are occupied by GMII (`TXD[7:0]`, `RXD[7:0]`, `GTX_CLK`, `TXCLK`, `TXEN`, `TXER`, `RXCLK`, `RXDV`, `RXER`, `RSTB`). On Page 12 (`U30`), `ETHPL_MDC` (pin 53) and `ETHPL_MDIO` (pin 54) have 10 kΩ pull-ups (`R137`/`R138`) to +3.3V and are **not routed to any FPGA pin**. RTL8211EG uses hardware bootstrap resistors (`R159 = 10 kΩ GND` → GMII mode, `PHYAD = 1`, Auto-Negotiation enabled). `mp_eth_gmii` still includes the full Clause 22 `mp_eth_mdio` master (tested in simulation); compile with `-DETH_MDIO_PINS` if fly-wired to PMOD pins. Because MDIO is not wired on the stock board, drivers determine `CTRL.SPEED_100` by polling `STATUS[19:16]` once `RX_SPEED_VALID` (`STATUS[19]`) is `1`, reading `RX_SPEED` **twice separated by `>= 50 µs` and adopting only two consecutive matching values** (to ignore any single-window 40.96 µs mid-transition value): `RX_SPEED == 2'b11` → 1000M (`SPEED_100 = 0`), `2'b10` → 100M (`SPEED_100 = 1`), `2'b00` → RX clock stopped (PHY reset / power-down), and `2'b01` (10M / 2.5 MHz) → **unsupported** (do not enable TX/RX). **Important (RTL8211EG `RXCLK` on Link Down)**: Per the Realtek `RTL8211E(G)-VB(VL)-CG` datasheet, `RXC` is a continuous output whose `PHYCR` Reg 16 bit 15 (`Disable RXC`) defaults to `0` (enabled), so `RXCLK` may keep toggling even with no cable connected; therefore `STATUS[17:16]` is strictly for selecting `CTRL.SPEED_100` and `RX_SPEED != 2'b00` (`RX_CLK_ALIVE = 1`) MUST NOT be treated as proof of physical Link Up.
3. **UART2 Availability**: Board UART2 (`CP2105` secondary channel) is routed to Bank 67 `G19` (`UART2_FPGA2PC`) and `H17` (`UART2_PC2FPGA`), `LVCMOS18`, available for future expansion.
4. **Software Reset (`RESET_CTRL`) & Timeout Contract**: `mp_soc_xbar` returns immediate `SLVERR` (`2'b10`) for MMIO accesses to non-PCIe peripherals held in reset (`gpu_sw_rst_n`, `sdio_sw_rst_n`, `eth_sw_rst_n`), returns all-1s (`0xFFFF_FFFF`) + `OKAY` (`2'b00`) on read and `OKAY` on write for PCIe RP CSR (`0x1005_0000`) and ECAM (`0x3000_0000`) on reset or timeout when `PCIE_ERR_SLVERR=0` (default; `SLVERR` when `1`), and likewise returns all-1s + `OKAY` on read and `OKAY` on write for the PCIe outbound memory windows (`0x4000_0000`, `0x4_0000_0000`) during reset (note that unlike `mp_mmio_demux`, the 128-bit PCIe outbound memory windows in `mp_cpu_axi128_split` have no crossbar watchdog timeout and rely on the RP's own completion timeout), while cleanly padding/draining any in-flight DDR4 burst if GPU, ETH, or PCIe Inbound DMA is reset mid-transfer. Any slave that times out in `mp_mmio_demux` latches a sticky fault and returns immediate error on all subsequent accesses until its reset is asserted; software must keep `RP_CPL_TIMEOUT <= 138,832` (`user_clk` cycles) so RP completion timeouts expire before the demux watchdog. As an explicit AXI exception, `mp_mmio_demux` drops downstream `AWVALID`/`WVALID`/`ARVALID` when a timeout or target reset aborts a stalled handshake (no circuit to hold `VALID` until `READY` is implemented, and the timed-out slave remains faulted until reset). As a best practice, drivers should still quiesce peripheral DMA (`ETH CTRL.SW_RESET`, `SDIO CTRL.SW_RESET`, PCIe Bus Master Enable, or GPU command queue drain) before toggling `RESET_CTRL`, and avoid issuing concurrent MMIO accesses to a block while toggling its reset bit.
5. **Secondary Hart Wakeup Mailbox (`0x0002_7FE0..0x0002_7FFF`)**: The top 32 bytes of `mp_ocm` are flip-flop-backed and asynchronously cleared to `0` on warm/cold reset (`!rst_n`). On boot, Hart 0 clears `0x27FF0`/`0x27FF8`/`0x27FE8`, issues `fence w,w`, and writes the 32-bit seal `"MPWK"` (`0x4D50574B`) to `0x0002_7FE0`. Secondary harts wait for `"MPWK"` before polling `0x0002_7FF0` (`entry_pc != 0`, arg at `0x0002_7FF8`) with a backoff loop. OS/bootloader code releasing Hart 1 writes `arg` (`0x27FF8`), executes `fence w,w`, then writes `entry_pc` (`0x27FF0`) — note `0x0002_7FE0..0x0002_7FFF` is reserved for the mailbox and Hart 0's BootROM stack starts at `0x0002_7FE0` growing downward.
6. **Sukuna CPU External Uncached MMIO (`rtl/soc/mp1/mpu/`)**: `sukuna_biu_axi4.v` emits exact 1/2/4/8-byte single-beat AXI4 transactions for uncached MMIO (`< 0x8000_0000`), matching `mp_soc_xbar`'s 32-bit MMIO demux cleanly with zero side effects on adjacent registers.
7. **Cooling Fan PWM Polarity (`fan_pwm`, Pin `E15`, Active-Low)**: On the HamGeek XCKU5P board, the fan control stage is **active-low**: `fan_pwm == 0` drives the cooling fan at **full speed**, whereas `fan_pwm == 1` stops/minimizes the fan. `mp_sysregs` outputs positive logical duty (`255 = full speed`, `fan_en == 0 = full speed` fail-safe, minimum duty floor `FAN_MIN_DUTY = 64` so `fan_en == 1, duty == 0` can never stop the fan while register readback returns the written `fan_duty`). `moonphaser_xcku5p_top` instantiates `mp_fan_pwm_out` to invert `sys_fan_pwm` and clamp `fan_pwm = 1'b0` whenever `!periph_rst_n` (reset or unlocked MMCM). The XDC `PULLDOWN TRUE` on `E15` applies post-configuration; pre-configuration full-speed safety is provided by board hardware (`PUDC_B` 2 kΩ to +1.8V, `R249` 20 kΩ to GND on `FAN_PWM`).
8. **JTAG Debug (`ENABLE_JTAG_DEBUG`, default `0`)**: When enabled (`ENABLE_JTAG_DEBUG=1`), `BSCANE2` Chain 3 (`USER3`, IR `0x22`) provides DDR4 read/write, clean CPU+CDC+XBAR reset-hold (`cpu_hold_rst`, default `1`), a zero-SD RV64 DDR4 boot trampoline (`boot_ddr`, default `1`), UART0 TX capture FIFO, and UART0 RX injection. Note that reading DDR4 after `halt` does **not** flush dirty CPU L1/L2 cache lines; bare-metal/OS test programs should execute `cbo.clean`/`cbo.flush` + `fence` before printing a completion marker on UART.
9. **Optional Ethernet MAC (`ENABLE_ETH`, default `1`)**: Setting `ENABLE_ETH = 0` omits `mp_eth_gmii`, `eth_rx_clk`'s `IBUF`/`BUFG`, and `ODDRE1 u_eth_gtx_oddr` while keeping all top-level Bank 87 ports and `PACKAGE_PIN`/`IOSTANDARD` constraints intact. Output pins are driven to safe idle/reset states (`eth_rst_n = 0` holding PHY in reset, `eth_tx_en = 0`, `eth_tx_er = 0`, `eth_txd = 8'h00`, `eth_gtx_clk = 0`), ETH DMA master valids and PLIC IRQ 3 are tied `0`, and `u_xbar.eth_in_rst_i` is tied `1` so reads/writes to `0x1004_0000..0x1004_FFFF` complete immediately without hanging (`SLVERR` `2'b10`, read data `32'hDEAD_BEEF`). Ethernet timing constraints in `moonphaser_xcku5p_dyn.tcl` are automatically omitted when `ENABLE_ETH = 0`.

## 7. Vivado Batch Build

All board-specific build definitions (RTL source list, IP generation, constraints, generics, defines, and strict log checks) are centralized in `boards/soc-mp1-xcku5p/board.tcl`.

The build reads `include/atg_config.vh` (also with `ENABLE_GPU=0`) and does not write it, so the first command below generates it.

From an empty output directory (`VIVADO_OUT`), a single command then runs DDR4 IP generation, BootROM `bootrom.hex` build, synthesis, and post-synthesis constraint verification:

```sh
make include/atg_config.vh CFG=<name>   # a configuration of config/
VIVADO_SYNTH_ONLY=1 VIVADO_OUT=build/vivado/mp1_synth \
    mk/vivado-build.sh soc-mp1-xcku5p moonphaser_xcku5p_top
```

Omit `VIVADO_SYNTH_ONLY=1` to run full place-and-route, post-route verification, and bitstream generation. Equivalent targets `make -C boards/soc-mp1-xcku5p synth` and `make -C boards/soc-mp1-xcku5p all` invoke the same command.

Typical wall time is roughly 12 minutes for synthesis-only (`VIVADO_SYNTH_ONLY=1`) and roughly 40 minutes for a full build through bitstream generation. The board default timeout is `7200` seconds (overridable via `VIVADO_TIMEOUT`).

### Build Parameters and Defaults

The RTL top (`moonphaser_xcku5p_top.v`) defaults to the full-SoC configuration with JTAG debug disabled. The default build configuration in `board.tcl` selects the Bitstream #1 bring-up profile (no GPU, no PCIe root port, JTAG debug enabled, PCIe ports omitted via `MP1_NO_PCIERP_PORTS`). Every parameter can be overridden via environment variables:

| Parameter / Define | RTL Top Default | Default Build (`board.tcl`, Bitstream #1) | Override Env Var |
|---|---|---|---|
| `ENABLE_GPU` | `1` | `0` | `ENABLE_GPU=0\|1` |
| `ENABLE_PCIERP` | `1` | `0` | `ENABLE_PCIERP=0\|1` |
| `ENABLE_ETH` | `1` | `1` | `ENABLE_ETH=0\|1` |
| `ENABLE_JTAG_DEBUG` | `0` | `1` | `ENABLE_JTAG_DEBUG=0\|1` |
| `CPU_DIVIDE` | `6` (200 MHz) | `6` (200 MHz) | `CPU_DIVIDE=<int>` |
| `GPU_DIVIDE` | `4` (300 MHz) | `4` (300 MHz) | `GPU_DIVIDE=<int>` |
| `PER_DIVIDE` | `12` (100 MHz) | `12` (100 MHz) | `PER_DIVIDE=<int>` |
| `MP1_NO_PCIERP_PORTS` | undefined | defined (`1` when `ENABLE_PCIERP=0`, `0` otherwise) | `MP1_NO_PCIERP_PORTS=0\|1` |
| `CFG` (GPU preset) | none: `include/atg_config.vh` must exist | none: `include/atg_config.vh` must exist; `boards/soc-mp1-xcku5p/disp-only.mk` for display-only GPU (`NSU=0`, `HAS_DISP=1`, `CP_USE_RV32_CORE=0`, no CP firmware images required) | `make CFG=boards/soc-mp1-xcku5p/disp-only.mk include/atg_config.vh` |

### Output Directory Protection and Stop Conditions

- **Empty output directory required**: `VIVADO_OUT` must not exist or must be empty. If existing files are present, the build aborts with a non-zero exit code without deleting any files.
- **Log header metadata**: The top of `vivado.log` records the resolved parameters, git commit SHA and working-tree status (`clean`/`dirty`), loaded RTL file count, and SHA-256 digests of `bootrom.hex` and generated IP files.
- **Strict log checking**: Any `ERROR` or `CRITICAL WARNING` in `ip.log` or `vivado.log` aborts the build with a non-zero exit code unless both the message ID and full message text match an explicit entry in `board_log_allowlist`. Tcl errors, IP generation failures, and missing or empty `bootrom.hex` also abort with a non-zero exit code.
