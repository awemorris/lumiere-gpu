# ATG1 (Lumiere GPU) — XCKU5P Top-Level Architecture (`top.md`)

> **Status**: Stage 0 Agreed Specification (2026-12-23)
> **Sources**: `ghci-1.1.md`, `atg1.md`, `config/gfx-fpga-xcku5p.mk` (as of commit 2b80f4f5), `boards/xcku5p/atg_xcku5p_top.v`

---

## 1. Project Goal & Acceptance Criteria

- **Goal**: Implement ATG1 (Lumiere GPU) from specification through Google XLS (DSLX), human-readable Verilog-2005, and Xilinx UltraScale+ FPGA optimization to achieve **400 MHz (`2.500 ns` period)** timing closure on **HamGeek XCKU5P (`xcku5p-ffvb676-2-i`)**.
- **Target Flow**: `fpga_only` (`xilinx_ultrascale_plus`, single-FPGA).
- **Acceptance Criteria**:
  1. Stage 1 DSLX `typecheck` and `test` pass with 0 failures + architectural reviewer `APPROVE`.
  2. Stage 2 Base/HR RTL passes `check_ir_equivalence_main`, `arith-lint = 0`, `Verilator -Wall` 0 warnings, and `iverilog` cycle-exact simulation.
  3. Stage 3 OOC timing passes **`OPT_WNS > 0` and `PLACE_WNS > 0` at 400 MHz (`PERIOD = 2.500 ns`)** for every module.
  4. Stage 4 full-chip `Default`-strategy Vivado build closes timing at 400 MHz (`WNS >= 0`, `WHS >= 0`) and **renders a desktop end-to-end on the XCKU5P board over PCIe**.

---

## 2. Locked XCKU5P Configuration Profile

- **GHCI Target**: `GHCI_MINOR = 0` (`GHCI_VERSION = 0x00010000`, trimmed XCKU5P preset) with **all `atg1.md` §5.12 errata/bug fixes applied unconditionally**.
- **Active Blocks (10 functional blocks + `top`)**:
  - `cp` (Command Processor + JTAG + Disp control)
  - `cpu` (RV32IM Firmware Core, unconditional `HAS_CPU = 1` with `CP = 1`, IMEM 32K words / DMEM 16K words loaded from ROM hex)
  - `vf` (Vertex Fetcher, 2 cache lines)
  - `rx` (Rasterizer, `RX_ENABLE_CPOLY = 0`, `MSAA = 0`, `EARLY_Z = 0`, `COARSE_SCAN = 0`)
  - `su` (Shader Unit, `NSU = 1`, `NPHYS = 4`, `NWARPS = 2`, `NREGS = 32`, `LDS = 1 KiB`, `SFU = 1`, `VARY_WORDS = 64`, `PACKED = 0`, `SUBGROUP = 0`)
  - `tu` (Texture Unit, `TU_NEAREST_ONLY = 1`, `TU_ONE_TAP = 1`, `L1 = 2 KiB / 4 banks`, `FFILT = 0`)
  - `rop` (Render Output, `MRT_COUNT = 1`, `ROP_STENCIL = 1`, `FMT_SRGB = 1`, `FMT_DEPTH24_S8 = 1`)
  - `blt` (2D Blitter, `HAS_BLT = 1` — explicitly enabled per user)
  - `mc` (Memory Controller, `atg_mc_ring` + `DC` `ROOT_CLIENT`, `HAS_L2 = 0`, `atg_mc_atom` enabled)
  - `dc` (Display Controller, `NUM_DC = 1`, `DC_FIXED_VGA = 1` 640x480@60 @ 25 MHz `pclk`, `DC_HAS_CURSOR = 0`, `DC_HAS_I2C = 0`, `DC_FIFO_LOG2 = 11`)
- **Omitted Blocks**: `sa` (`HAS_SA = 0`), `mmu` (`CAP_MMU = 0`, `CAP_PROT = 0`).

---

## 3. System Block Diagram & Dataflow

```
Host PCIe (xdma) ──▶ [s_* AXI4 64b] ──▶ atg_top (am_axi_regs)
                                           │
                      ┌────────────────────┼────────────────────┐
                      ▼                    ▼                    ▼
                  [atg_cp] ◀──────────▶ [atg_cpu]           [atg_dc]
                 (HCR/Ring/Seq/Disp)   (RV32IM ROM)        (clk -> pclk FIFO -> TMDS)
                      │                                         │
        ┌─────┬───────┼───────┬─────────┬─────────┐             │ (ROOT_CLIENT)
        ▼     ▼       ▼       ▼         ▼         ▼             │
     [blt]  [vf] ──▶ [su] ──▶ [rx] ──▶ [su] ──▶ [rop]           │
              │       │ ▲      │        │ ▲       │             │
              │       │ └──────┘ (PT)   ▼ │       │             │
              │       │                [tu]       │             │
              ▼       ▼                 ▼         ▼             ▼
        ══════╧═══════╧═════════════════╧═════════╧═════════════╧══════
        AMB Ring (atg_mc_ring) + ROOT_CLIENT (DC) inside [atg_mc]
                                    │
                                    ▼
                        [m_* AXI4 Master 512b]
                                    │
                  ┌─────────────────┴─────────────────┐
                  ▼                                   ▼
        Local DDR4 (1 GiB)                   Host PCIe Memory
      0x8000_0000..0xBFFF_FFFF             0x0000_0000..0x7FFF_FFFF
```

---

## 4. Clocking & Reset Semantics

| Signal | Domain | Polarity / Type | Scope |
| :--- | :--- | :--- | :--- |
| `clk` (`gclk`) | `400 MHz` (`2.500 ns`) | Core synchronous clock | `cp`, `cpu`, `vf`, `rx`, `su`, `tu`, `rop`, `blt`, `mc`, `dc` (regs/DMA) |
| `pclk` | `25 MHz` (`40.0 ns`) | Pixel clock (`DC_FIXED_VGA=1`) | `dc` pixel scanout / TMDS (`atg_dc_fifo` + `hw_sync` CDC) |
| `rst_n` | `clk` | Active-low POR | Resets `regs`, `cp_regs`, `cp_ctl`, `mc`, `dc` |
| `core_rst_n` | `clk` | 1-cycle active-low SW reset | Issued by `atg_cp_ctl` (`CTRL.RESET`) via `atg_cp_st_pipe` after `mc_quiesce && mc_idle && !disp_reset_busy`; resets `cp` exec, `cpu`, `vf`, `rx`, `su`, `tu`, `rop`, `blt`, `atg_mc_atom`, then replays `STATE[0..767]` |
| `prst_n` | `pclk` | Active-low pixel reset | Resets `dc` `pclk` domain |

---

## 5. Global Fault & Watchdog Semantics

- **Fault Sources**: CP decode (`INVALID_OP`, `BAD_REG`, `KICK_ABSENT`, `LOCKED_REG`), MC/AXI (`FAULT_AXI_ERROR=5`), SU ISA (`kind=8`, `FAULT_ADDR = PC`).
- **Watchdog (`WDT_CYCLES`)**: Pauses during bus stalls and `atg_cpu` `wdt_hold` SW transfers (`atg1.md` §1.3). On expiry, asserts `sess_abort` until all units report idle, drops active work, advances ring.
- **`atg1.md` §5.12 Mandatory Errata**:
  - `CMD_FENCE` completes only after earlier faults are reported.
  - At most 1 fault record per client session.
  - Depth bytes never written when depth test/write is off.
  - Helper/killed SU lanes never raise faults; `lda` PT words 68/69 return `LAYER`/`VIEWPORT_INDEX`.
  - Line widths `< 1.0` clamped to `1.0`.
