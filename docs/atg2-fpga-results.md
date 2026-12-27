ATG2 FPGA Synthesis & P&R Results
=================================

ATG2 is the `v002` RTL tree. See the [README](../README.md) for the GPU generations.
The configuration files named here are those of commit `d37afdb2`.

Both `v002` FPGA targets achieve **full-chip Vivado 2026.1 (`Default` strategy) timing closure and bitstream generation** with **0 Critical Warnings** and **0 DRC Errors** in UMA configuration (`CONFIG_BOARD_LOCAL_DRAM = 0`, integrating `atg_top`, PCIe bridge, Display Controller, JTAG bridge, and CDC/AXI infrastructure).

## Overview (`v002` Full-Chip Vivado 2026.1)

| Target | Device | Config | RTL Tree | Target Clock | Post-Synth LUTs / FFs | Post-Route LUTs / FFs | BRAM / DSP | P&R WNS ($F_{\max}$) | WHS / WPWS | Failing Endpoints |
| :--- | :--- | :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **KC705** (`atg_kc705_top`) | `xc7k325tffg900-2` | [`config/gfx-fpga-kc705.mk`](https://github.com/awemorris/lumiere-gpu/blob/d37afdb20619a40800c730880f4032d60ffe096a/config/gfx-fpga-kc705.mk) | `rtl/gpu/gpu-v002-xilinx7/` | **200 MHz** (`5.000 ns`) | `170,067` (83.45%) / `162,740` (39.93%) | `164,603` (80.77%) / `164,171` (40.28%) | `145.5` (32.70%) / `128` (15.24%) | **+0.043 ns** (`201.7 MHz`) | `+0.016 ns` / `0.000 ns` | **0 / 389,630** |
| **XCKU5P** (`atg_xcku5p_top`) | `xcku5p-ffvb676-2-i` | [`config/gfx-fpga-xcku5p.mk`](https://github.com/awemorris/lumiere-gpu/blob/d37afdb20619a40800c730880f4032d60ffe096a/config/gfx-fpga-xcku5p.mk) | `rtl/gpu/gpu-v002-ultrascale+/` | **400 MHz** (`2.500 ns`) | `130,305` (60.06%) / `147,663` (34.03%) | `127,956` (58.98%) / `149,848` (34.53%) | `158.0` (32.92%) / `109` (5.98%) | **+0.020 ns** (`403.2 MHz`) | `+0.010 ns` / `0.000 ns` | **0 / 371,268** |

---

## 1. Xilinx 7-Series — KC705 200 MHz (`v002`, `config/gfx-fpga-kc705.mk`)

- **Board Top / RTL:** [`boards/atg1-pcie-dgpu-kc705/atg_kc705_top.v`](../boards/atg1-pcie-dgpu-kc705/atg_kc705_top.v), `rtl/gpu/gpu-v002-xilinx7/`, `rtl/lib/lib-v002-xilinx7/`
- **Tool / Strategy:** Vivado 2026.1 (Build 6511674), `VIVADO_STRATEGY=Default`, `xc7k325tffg900-2`
- **Bitstream:** `atg_kc705_top.bit` (`11,443,817 B`, 0 Critical Warnings, 0 DRC Errors)
- **Note:** With the lightweight display controller (`CONFIG_DC_FIXED_VGA=1`), the post-route utilization of the KC705 build is **`133,508` LUTs (`65.51%`)** and `109` DSP48E1, with **WNS `+0.097 ns`** (`WHS +0.033 ns`).

**Synthesis vs. Post-Route Utilization (`xc7k325tffg900-2`):**

| Resource | Post-Synth (`opt_design`) | Post-Route (P&R) | Available | P&R Utilization |
| :--- | :---: | :---: | :---: | :---: |
| **Slice LUTs** | 170,067 (83.45%) | **164,603** (`159,478` Logic, `5,125` Memory) | 203,800 | **80.77%** |
| **Slice Registers (FF)** | 162,740 (39.93%) | **164,171** | 407,600 | **40.28%** |
| **Slice** | — | **50,370** | 50,950 | **98.86%** |
| **Block RAM Tile** | 145.5 (32.70%) | **145.5** (`130` RAMB36E1, `31` RAMB18E1) | 445 | **32.70%** |
| **DSP48E1** | 128 (15.24%) | **128** | 840 | **15.24%** |

**Post-Route Timing Summary (`atg_kc705_top`, 200 MHz Target):**

| Clock Domain | Period / Frequency | Setup Slack (WNS) | Hold Slack (WHS) | TNS / THS | Failing Setup Endpoints | Status |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **`g_out` (GPU Core `gclk`)** | **5.000 ns / 200.00 MHz** | **+0.043 ns** (`201.7 MHz`) | **+0.016 ns** | 0.000 / 0.000 ns | **0 / 301,068** | **PASS** |
| `b_px` (Display 720p `pclk`) | 13.474 ns / 74.22 MHz | +4.598 ns | +0.061 ns | 0.000 / 0.000 ns | 0 / 1,576 | PASS |
| `a_px` (Display VGA `pclk`) | 39.706 ns / 25.19 MHz | +30.852 ns | +0.061 ns | 0.000 / 0.000 ns | 0 / 1,576 | PASS |
| `pcie_refclk` | 10.000 ns / 100.00 MHz | +9.029 ns | +0.172 ns | 0.000 / 0.000 ns | 0 / 28 | PASS |
| **Full Design (Setup / Hold / PW)** | — | **+0.043 ns** | **+0.016 ns** (WPWS **0.000 ns**) | **0.000 / 0.000 ns** | **0 / 389,630** (PW **0 / 173,755**) | **PASS** |

**Post-Route Hierarchical Utilization (`atg_kc705_top`):**

| Module Instance | RTL Block | Slice LUTs | FFs | RAMB36 / RAMB18 | DSP48E1 |
| :--- | :--- | :---: | :---: | :---: | :---: |
| `gpu` | `atg_top` (Total Core) | **145,547** | **147,696** | **112 / 29** | **128** |
| ├── `g_su_legacy_xbar.g_su[0].su` | `atg_su` (Shader Unit) | 44,941 | 42,453 | 29 / 9 | 29 |
| ├── `g_rx.rx` | `atg_rx` (Rasterizer) | 32,659 | 27,667 | 0 / 0 | 16 |
| ├── `g_rop.rop` | `atg_rop` (Render Output Backend) | 18,828 | 19,257 | 0 / 0 | 36 |
| ├── `g_tu.tu` | `atg_tu` (Texture Unit) | 16,791 | 18,616 | 32 / 20 | 22 |
| ├── `cp` | `atg_cp` (Command Processor) | 12,464 | 15,169 | 1 / 0 | 0 |
| ├── `g_vf.vf` | `atg_vf` (Vertex Fetcher) | 5,525 | 9,429 | 0 / 0 | 2 |
| ├── `mc` | `atg_mc` (Memory Controller) | 5,056 | 5,604 | 0 / 0 | 0 |
| ├── `g_cpu.cpu` | `atg_cpu` (RV32IM CP Core + FW BRAM) | 4,638 | 5,243 | 48 / 0 | 4 |
| ├── `g_dc.g_dc_inst[0].dc` | `atg_dc` (Display Controller) | 3,551 | 3,147 | 2 / 0 | 19 |
| └── `g_atom.atom` | `atg_mc_atom` (Atomic Engine) | 315 | 440 | 0 / 0 | 0 |
| `pcie` | `atg_kc705_pcie` (PCIe Bridge + CDC) | 17,227 | 13,499 | 18 / 2 | 0 |
| `host_pipe` / `bar0` / `jtag` | Board AXI / JTAG Infrastructure | 1,627 | 2,887 | 0 / 0 | 0 |

---

## 2. Xilinx UltraScale+ — XCKU5P 400 MHz (`v002`, `config/gfx-fpga-xcku5p.mk`)

- **Board Top / RTL:** [`boards/atg1-pcie-dgpu-xcku5p/atg_xcku5p_top.v`](../boards/atg1-pcie-dgpu-xcku5p/atg_xcku5p_top.v), `rtl/gpu/gpu-v002-ultrascale+/`, `rtl/lib/lib-v002-ultrascale+/`
- **Tool / Strategy:** Vivado 2026.1 (Build 6511674), `VIVADO_STRATEGY=Default`, `xcku5p-ffvb676-2-i`
- **Bitstream:** `atg_xcku5p_top.bit` (`12,824,502 B`, 0 Critical Warnings, 0 DRC Errors)

**Synthesis vs. Post-Route Utilization (`xcku5p-ffvb676-2-i`):**

| Resource | Post-Synth (`opt_design`) | Post-Route (P&R) | Available | P&R Utilization |
| :--- | :---: | :---: | :---: | :---: |
| **CLB LUTs** | 130,305 (60.06%) | **127,956** (`121,732` Logic, `6,224` Memory) | 216,960 | **58.98%** |
| **CLB Registers (FF)** | 147,663 (34.03%) | **149,848** | 433,920 | **34.53%** |
| **CLB** | — | **24,563** | 27,120 | **90.57%** |
| **Block RAM Tile** | 158.0 (32.92%) | **158.0** (`145` RAMB36E2, `26` RAMB18E2) | 480 | **32.92%** |
| **DSP48E2** | 109 (5.98%) | **109** | 1,824 | **5.98%** |

**Post-Route Timing Summary (`atg_xcku5p_top`, 400 MHz Target):**

| Clock Domain | Period / Frequency | Setup Slack (WNS) | Hold Slack (WHS) | TNS / THS | Failing Setup Endpoints | Status |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **`g_out` (GPU Core `gclk`)** | **2.500 ns / 400.00 MHz** | **+0.020 ns** (`403.2 MHz`) | **+0.010 ns** | 0.000 / 0.000 ns | **0 / 283,544** | **PASS** |
| `user_clk` (PCIe AXI) | 4.000 ns / 250.00 MHz | +0.169 ns | +0.010 ns | 0.000 / 0.000 ns | 0 / 40,399 | PASS |
| `pipe_clk` (PCIe PIPE) | 4.000 ns / 250.00 MHz | +1.364 ns | +0.013 ns | 0.000 / 0.000 ns | 0 / 2,400 | PASS |
| `px_a` (Display `pclk`) | 39.706 ns / 25.19 MHz | +37.526 ns | +0.022 ns | 0.000 / 0.000 ns | 0 / 732 | PASS |
| `pcie_refclk` | 10.000 ns / 100.00 MHz | +7.804 ns | +0.012 ns | 0.000 / 0.000 ns | 0 / 3,694 | PASS |
| **Full Design (Setup / Hold / PW)** | — | **+0.020 ns** | **+0.010 ns** (WPWS **0.000 ns**) | **0.000 / 0.000 ns** | **0 / 371,268** (PW **0 / 161,615**) | **PASS** |

**Post-Route Hierarchical Utilization (`atg_xcku5p_top`):**

| Module Instance | RTL Block | CLB LUTs | FFs | RAMB36 / RAMB18 | DSP48E2 |
| :--- | :--- | :---: | :---: | :---: | :---: |
| `gpu` | `atg_top` (Total Core) | **116,563** | **132,149** | **112 / 26** | **109** |
| ├── `g_su_legacy_xbar.g_su[0].su` | `atg_su` (Shader Unit) | 37,349 | 35,750 | 29 / 9 | 29 |
| ├── `g_rx.rx` | `atg_rx` (Rasterizer) | 19,550 | 18,982 | 0 / 0 | 16 |
| ├── `g_tu.tu` | `atg_tu` (Texture Unit) | 17,851 | 19,739 | 32 / 16 | 22 |
| ├── `g_rop.rop` | `atg_rop` (Render Output Backend) | 15,093 | 18,017 | 0 / 0 | 36 |
| ├── `cp` | `atg_cp` (Command Processor) | 9,118 | 8,700 | 1 / 0 | 0 |
| ├── `g_vf.vf` | `atg_vf` (Vertex Fetcher) | 5,562 | 9,264 | 0 / 1 | 2 |
| ├── `g_cpu.cpu` | `atg_cpu` (RV32IM CP Core + FW BRAM) | 4,964 | 6,234 | 48 / 0 | 4 |
| ├── `mc` | `atg_mc` (Memory Controller) | 4,571 | 12,372 | 0 / 0 | 0 |
| ├── `g_dc.dc` | `atg_dc` (Display Controller) | 1,483 | 1,806 | 2 / 0 | 0 |
| └── `g_atom.atom` | `atg_mc_atom` (Atomic Engine) | 310 | 440 | 0 / 0 | 0 |
| `pcie` | `atg_xcku5p_pcie` (PCIe 3.0 x4 @ 250 MHz) | 10,753 | 15,354 | 33 / 0 | 0 |
| `host_pipe` / `bar0` / `jtag` | Board AXI / JTAG Infrastructure | 565 | 2,111 | 0 / 0 | 0 |
