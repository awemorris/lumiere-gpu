Lumiere GPU
===========

[![CI](https://github.com/awemorris/lumiere-gpu/actions/workflows/ci.yml/badge.svg)](https://github.com/awemorris/lumiere-gpu/actions/workflows/ci.yml)
[![License: Zlib](https://img.shields.io/badge/License-Zlib-blue.svg)](https://opensource.org/licenses/Zlib)
[![GHCI Standard: v001 / v003](https://img.shields.io/badge/GHCI-v001%20%7C%20v003-indigo.svg)](spec/ghci-v003.md)
[![Target: Xilinx KC705 / XCKU5P](https://img.shields.io/badge/Target-KC705%20200MHz%20%7C%20XCKU5P%20400MHz-emerald.svg)](boards/)

Gonna illuminate the world!

---

`Lumiere GPU` is an open-source GPU hardware implementation
(Verilog RTL), Command Processor firmware, and accompanying driver software for Linux (DRM/KMS + Mesa Vulkan), Windows (WDDM2), and **zedBSD**.
It features the core paradigms and capability sets of Vulkan,
DirectX 12, and Metal. Lumiere also proposes the `GPU Host Controller Interface`
(GHCI) with `Shader ISA (GSI1)`:
- **GHCI Specifications:** [`spec/ghci-v001.md`](spec/ghci-v001.md) (GHCI 1.0 / Vulkan 1.0) and [`spec/ghci-v003.md`](spec/ghci-v003.md) (GHCI 1.1 / Vulkan 1.3).
- **LSI Microarchitecture Specification (from v003):** [`spec/atg1-v003.md`](spec/atg1-v003.md) documents the internal LSI hardware design itself, separately from the GHCI host interface.
- **Demonstration SoC (`Moonphaser SoC v1` / `mp1`):** Alongside standalone PCIe discrete GPU targets, this repository also builds **Moonphaser SoC v1** ([`boards/soc-mp1-xcku5p/`](boards/soc-mp1-xcku5p/README.md), [`rtl/soc/mp1/`](rtl/soc/mp1/)), a single-FPGA demonstration SoC on XCKU5P combining **Lumiere GPU** with the **Sukuna RISC** (RV64GC-less RV64G + `Zicbom` + Sv39) 2-Hart CPU, 1 GiB DDR4, SDIO, Gigabit Ethernet, HDMI, and a lightweight PCIe Gen3 x4 Root Port — designed to boot and run **zedBSD**.

### RTL Versions (`v001` / `v002` / `v003`)

| Version | Date / Status | API / Spec | Directory | Description |
| :--- | :--- | :--- | :--- | :--- |
| **`v001`** | 2026-12-22 (frozen) | Vulkan 1.0 ([`spec/ghci-v001.md`](spec/ghci-v001.md)) | `rtl/gpu/gpu-v001/` | Unified single-tree RTL combining ASIC, Xilinx 7-Series, and UltraScale+ via preprocessor macro switches. |
| **`v002`** | Verified (200 / 400 MHz) | Vulkan 1.0 ([`spec/ghci-v001.md`](spec/ghci-v001.md)) | `rtl/gpu/gpu-v002-asic/`<br>`rtl/gpu/gpu-v002-xilinx7/`<br>`rtl/gpu/gpu-v002-ultrascale+/` | Target-separated RTL for ASIC, Xilinx 7-Series, and UltraScale+ with target-specific FPGA optimizations. Full-chip Vivado P&R timing closure verified at **200 MHz on KC705** (`gfx-fpga-kc705`, `65.51%` LUT after WS032 opt) and **400 MHz on XCKU5P** (`gfx-fpga-xcku5p`, `58.98%` LUT). |
| **`v003`** | Active verification & audit | Vulkan 1.3 ([`spec/ghci-v003.md`](spec/ghci-v003.md), [`spec/atg1-v003.md`](spec/atg1-v003.md)) | `rtl/gpu/gpu-v003-asic/`<br>`rtl/gpu/gpu-v003-xilinx7/`<br>`rtl/gpu/gpu-v003-ultrascale+/` | Target-separated Vulkan 1.3 RTL with per-target optimizations for ASIC, Xilinx 7-Series, and UltraScale+. KC705 full-chip **200 MHz P&R PASS** (`76.53%` LUT); ASIC 13 FO4 / `FO<=16` / `arith-lint=0` verified; undergoing block-by-block formal/adversarial audit alongside `fw/gpu-v003/` and unified GHCI 1.0+1.1 drivers. |

**Silicon & Microarchitectural Targets:**
- **5nm ASIC version**
    - Targeting at least 1.7 GHz with standard automated synthesis.
    - Designed with a 13 FO4 logic-depth budget, fanout <= 16, and SRAM latency = 2.
- **FPGA versions (`v002` verified)**
    - **Xilinx 7-Series (KC705, `xc7k325tffg900-2`):** Full-chip **200 MHz** timing closure verified (`config/gfx-fpga-kc705.mk`, Vivado 2026.1).
    - **Xilinx Kintex UltraScale+ (XCKU5P, `xcku5p-ffvb676-2-i`):** Full-chip **400 MHz** timing closure verified (`config/gfx-fpga-xcku5p.mk`, Vivado 2026.1).
- The target performance varies from:
    - From low-end SoC (19.2 GFLOPS)
    - To high-end PCIe board (13.9 TFLOPS)

| Preset Name           | SIMT Lanes   | Shader Units | FLOPS FP32             | Features                      | Description                      |
|-----------------------|--------------|--------------|------------------------|-------------------------------|----------------------------------|
| gfx-vk10-su1-half     | 16           | 1            | 19.2 GFLOPS @600MHz    | Vulkan 1.0 Baseline           | ≈ PowerVR IMG BXE-4-32 MC1      |
| gfx-vk10-su1          | 32           | 1            | 108.8 GFLOPS @1.7GHz   | Vulkan 1.0 Baseline           |                                  |
| gfx-vk10-su2          | 32           | 2            | 217.6 GFLOPS @1.7GHz   | Vulkan 1.0 Baseline           |                                  |
| gfx-vk10-su4          | 32           | 4            | 435.2 GFLOPS @1.7GHz   | Vulkan 1.0 Baseline           |                                  |
| gfx-vk10-su8          | 32           | 8            | 870.4 GFLOPS @1.7GHz   | Vulkan 1.0 Baseline           |                                  |
| gfx-vk10-su16         | 32           | 16           | 1.7 TFLOPS @1.7GHz     | Vulkan 1.0 Baseline           | ≈ Adreno X1-45, GTX 1050        |
| gfx-vk10-su32         | 32           | 32           | 3.5 TFLOPS @1.7GHz     | Vulkan 1.0 Baseline           | ≈ GTX 1650, RX 6400             |
| gfx-vk10-su64         | 32           | 64           | 7.0 TFLOPS @1.7GHz     | Vulkan 1.0 Baseline           | ≈ RTX 3050 6GB                  |
| gfx-vk10-su128        | 32           | 128          | 13.9 TFLOPS @1.7GHz    | Vulkan 1.0 Baseline           | ≈ RTX 5050 - RTX 5060           |
| compute-node-su4      | 32           | 4            | 64 GFLOPS @500MHz      | QSFP28 RDMA Compute Node      | Xilinx XCKU5P                    |
| compute-node-su16     | 32           | 16           | 1.7 TFLOPS @1.7GHz     | QSFP28 RDMA Compute Node      | 5nm ASIC                         |
| gfx-fpga-kc705        | 4            | 1            | 1.6 GFLOPS @200MHz     | Basic Rendering (UMA)         | Xilinx KC705 (XC7K325T)          |
| gfx-fpga-xcku5p       | 4            | 1            | 3.2 GFLOPS @400MHz     | Basic Rendering (UMA)         | Xilinx XCKU5P (KU5P)             |

### Scalable Compute Cluster

Lumiere GPU can also be configured as a `Scalable Compute Cluster`.

- Each node can be either an ASIC board or an FPGA board, such as the XCKU5P.
- No PCIe is required for a `Shader Node`.
- The target frequency is 1.7GHz for 5nm ASIC and 500 MHz for FPGA (at `-2` speed grade).
- The `Core Node` is optional, as the host computer can handle control and provide main memory.
- The `QSFP28 Switch` is optional, as the host computer can directly accommodate QSFP28 cards.

![Scalable Compute Cluster](docs/imgs/compute-cluster.png)

### Motivation & Scope

This project is a technical exploration of GPU microarchitecture and
is not intended to replace existing commercial GPUs due to patent
issue.

While the author hopes this repository contributes to open
technical exploration of GPU architectures within the RISC-V ecosystem
(or as a reference for parallel compute accelerators), any hardware
implementation or commercialization—if pursued by third parties—must
be undertaken solely at their own discretion and responsibility after
conducting independent patent clearance and obtaining all necessary
patent licenses.

### Patent & Legal Disclaimer

1. **No Patent License or Non-Infringement Warranty:**
   This repository is licensed under the Zlib License (copyright only).  No patent
   license—express, implied, or by estoppel—is granted by the author.  The author
   has **not** conducted any patent clearance or freedom-to-operate (FTO) search
   and makes **no representation or warranty** that the RTL (in whole or in part,
   whether in default, minimal, or optional configurations) is free from third-party
   patent claims.

2. **No Encouragement or Inducement to Synthesize:**
   The RTL, configuration presets, and build scripts are provided solely as a
   technical reference for study and simulation.  Publishing this code does **not**
   constitute an invitation, recommendation, or inducement to synthesize, manufacture,
   program into an FPGA, tape out an ASIC, sell, or use any hardware implementation.

3. **Sole Responsibility of the Synthesizing / Using Party:**
   Any individual or entity that chooses to synthesize, implement (on FPGA or ASIC),
   manufacture, distribute, or otherwise use hardware derived from this RTL does so
   **entirely at their own risk and sole responsibility**.  Before performing any
   synthesis or hardware implementation, you are solely responsible for conducting
   your own patent review and obtaining all necessary third-party patent licenses.

4. **Configurable Feature Gates (`menuconfig`):**
   Optional feature switches (`config/*.mk` / `menuconfig`) are provided solely as a
   technical mechanism to allow users who have independently evaluated their licensing
   requirements to enable or disable specific functional blocks.  Enabling or disabling
   any preset or option does not guarantee freedom from patent infringement.

![menuconfig](docs/imgs/menuconfig.png)

---

Table of Contents
-----------------

1. [Top-Level Architecture](#1-top-level-architecture)
2. [Execution Data Paths](#2-execution-data-paths)
   - [3D Graphics Pipeline](#3d-graphics-pipeline)
   - [2D Blit & Streaming Copy](#2d-blit--streaming-copy)
   - [Systolic Matrix & Tensor Accelerator](#systolic-matrix--tensor-accelerator)
   - [Display Scanout & QoS Preemption](#display-scanout--qos-preemption)
3. [GHCI 1.0 Host Interface & System Topologies](#3-ghci-10-host-interface--system-topologies)
   - [Unified Memory Architecture (UMA)](#unified-memory-architecture-uma)
   - [Discrete GPU Architecture (PCIe Binding)](#discrete-gpu-architecture-pcie-binding)
   - [MMIO & In-Memory Pipeline State Objects (PSO)](#mmio--in-memory-pipeline-state-objects-pso)
4. [Hardware Blocks & Microarchitecture](#4-hardware-blocks--microarchitecture)
   - [Core Blocks Overview](#core-blocks-overview)
   - [Shader Unit (Scalable SIMT Warp Architecture)](#shader-unit-scalable-simt-warp-architecture)
   - [Rasterizer Unit (RX)](#rasterizer-unit-rx)
   - [Render Output Backend (ROP)](#render-output-backend-rop)
   - [Texture Unit (TU)](#texture-unit-tu)
   - [Memory Hierarchy & Display Subsystem](#memory-hierarchy--display-subsystem)
5. [Moonphaser Demonstration SoC (`mp1`: Sukuna RISC + Lumiere GPU for zedBSD)](#5-moonphaser-demonstration-soc-mp1-sukuna-risc--lumiere-gpu-for-zedbsd)
6. [Building, Simulation & Toolchain](#6-building-simulation--toolchain)
   - [Verification & Linting Tools](#verification--linting-tools)
   - [FPGA Synthesis & P&R Results (`v002`: KC705 200 MHz & XCKU5P 400 MHz)](#fpga-synthesis--pr-results-v002-kc705-200-mhz--xcku5p-400-mhz)
7. [Repository Structure](#7-repository-structure)
8. [Misc & Trivia](#8-misc--trivia)

---

1. Top-Level Architecture
-------------------------

Lumiere GPU is partitioned into modular, latency-insensitive
processing blocks interconnected by a high-bandwidth internal routing
tree (`atg_rt`), converging onto a unified Shared Last-Level Cache
(LLC) and memory subsystem:

![Lumiere GPU SoC Top-Level Architecture](docs/svg/atg_top_architecture.svg)

---

2. Execution Data Paths
-----------------------

Workloads in Lumiere GPU traverse dedicated, highly optimized hardware
streaming pipelines. The diagram below illustrates the four primary
execution data paths:

![Lumiere GPU Execution Data Paths](docs/svg/atg_data_paths.svg)

### 3D Graphics Pipeline

```
Host Ring ──> CP (Draw/PSO) ──> VF (PT-VC) ──> SU (Vertex Shader) ──> RX (Setup & Coarse Raster)
                                                                            │
      ┌─────────────────────────────────────────────────────────────────────┘
      ▼
SU (Fragment Shader) <═══> TU (MSHR + L1 Cache)
      │
      ▼
ROP (Tile Buffer & Blend) ──> atg_rt Crossbar ──> Shared L2 Cache (LLC) ──> Memory Subsystem
```

### 2D Blit & Streaming Copy

```
CP (Copy Ring) ──> BLT (Dual Ping-Pong DMA) ──> atg_rt Crossbar ──> Shared L2 Cache ──> Memory Subsystem
```

### Systolic Matrix & Tensor Accelerator

```
CP (Tensor Cmd) ──> VF / Stream DMA (Weights) ──> SU (Warp Stage & LDS) <═══> SA (Systolic Array)
                                                                                     │
                                                    SU (Norm & Activation) <─────────┘
                                                            │
                                                            ▼
                                               Shared L2 Cache & MC ──> Memory Subsystem
```

### Display Scanout & QoS Preemption

```
DRAM Framebuffer ──> MC Priority Arbiter ──> Dual-Clock CDC AFIFO ──> DC (Display Controller) ──> Pixel Out
                              ▲                      │
                              └────── dc_urgent ─────┘ (Instant QoS Preemption)
```

---

3. GHCI 1.0 Host Interface & System Topologies
----------------------------------------------

Lumiere GPU implements the **GHCI (GPU Host Controller
Interface)** specification ([`spec/ghci-v001.md`](spec/ghci-v001.md) for GHCI 1.0 / Vulkan 1.0,
and [`spec/ghci-v003.md`](spec/ghci-v003.md) for GHCI 1.1 / Vulkan 1.3; internal LSI design for
v003 is documented in [`spec/atg1-v003.md`](spec/atg1-v003.md)). GHCI
defines an AHCI/xHCI-style unified programming interface for
high-efficiency graphics and parallel compute GPUs.

![GHCI 1.0 GPU Architecture](docs/svg/ghci_gpu_architecture.svg)

### Unified Memory Architecture (UMA)

On UMA platforms (integrated SoCs), the host CPU and GPU share physical system DRAM over a coherent system interconnect.

Per GHCI §11.3, unified memory is indicated by `LOCAL_SIZE = 0` (or absence of the `MEM` capability):

![GHCI UMA System Architecture](docs/svg/ghci_uma_system.svg)

- **Autonomous On-Chip Command Processor (CP):** The CP (`atg_cp`) resides strictly on the GPU front-end. It features an RV32IM microcontroller core, an autonomous 2-level hardware page table walker, and unified L1/L2 TLBs.
- **Zero-Copy Pipeline Objects:** Pipeline state structures (`GhciPipelineState`), descriptor tables, vertex arrays, and command rings are accessed directly without staging transfers.
- **Direct Display Scanout:** The display controller scans out directly from the shared framebuffer in system DRAM.

### Discrete GPU Architecture (PCIe Binding)

On discrete GPU platforms, the GPU operates as a PCIe endpoint with dedicated device memory (VRAM).

Per GHCI §11.3, discrete memory is indicated by `LOCAL_SIZE > 0`:

![GHCI Discrete System Architecture](docs/svg/ghci_discrete_system.svg)

- **Identical Programming Model:** Both UMA and Discrete configurations expose the identical Page 0 MMIO register layout (256 bytes, offsets `0x000`–`0x0FC`, 31 registers) and Extended Capabilities (`0x100`–`0x2BC`, within the first 1 KiB / 4 KiB page), command ring structures, fence/interrupt models, and GSI1 ISA.
- **Dedicated Local VRAM:** Render targets, depth/stencil buffers, pipeline state objects, and high-frequency textures reside in dedicated local VRAM.
- **Asynchronous DMA Copy Engine:** The GPU's DMA engine stages assets between host DRAM and dedicated local VRAM across PCIe using explicit copy commands (`COPY`).
- **Optional Local Window (BAR1):** An optional host aperture allows firmware (e.g., UEFI GOP or boot console) to write directly to a boot framebuffer without an active driver.

### MMIO & In-Memory Pipeline State Objects (PSO)

GHCI 1.0 eliminates dynamic hardware state registers (`STATE_*`) from MMIO, preventing kernel overhead and bus stalls:

- **Page 0 MMIO (256 Bytes, `0x000`–`0x0FC`, 31 Registers) & Extended Capabilities (`0x100`–`0x2BC`):** Identification, capabilities, ring base/size, doorbell write pointer (`RING_WPTR`), read pointer (`RING_RPTR`), fence status, interrupt mask/status, reset control, and extended capability windows all fit within the first 1 KiB / 4 KiB MMIO page.
- **In-Memory Immutable PSO:** Render states (rasterization, blend equations, depth/stencil modes, shader program pointers) are baked by the user-mode driver into compact 48-byte structs (`GhciPipelineState`). Commands bind states by passing 64-bit GPU virtual addresses (`CMD_BIND_PIPELINE`).

![GHCI Command Flow](docs/svg/ghci_command_flow.svg)

The swimlane sequence diagram below illustrates the end-to-end command lifecycle:

![GHCI Command Sequence](docs/svg/ghci_command_sequence.svg)

---

4. Hardware Blocks & Microarchitecture
--------------------------------------

### Core Blocks Overview

| Block   | RTL Module    | Role & Key Microarchitectural Features |
| :---:   | :---          | :---                                   |
| **CP**  | `atg_cp`      | Command Processor: RV32IM core, autonomous 2-level page walker, unified TLBs, lockless ring fetcher |
| **BLT** | `atg_blt`     | 2D Blitter: Dual ping-pong DMA buffers, format conversion, fast solid clear, 4-sample parallel MSAA resolve |
| **VF**  | `atg_vf`      | Vertex Fetcher: Multi-stream DMA attribute unpack, Post-Transform Vertex Cache (PT-VC) primitive assembly |
| **SU**  | `atg_su`      | Scalable SIMT Shader Unit: 32-thread warps, configurable `NPHYS` scalar PEs, FP16×2 packed arithmetic |
| **RX**  | `atg_rx`      | Rasterizer: Triangle setup, hierarchical coarse tile scan, early Z-cull, 2×2 fine quad DDA barycentrics |
| **TU**  | `atg_tu`      | Texture Unit: Non-blocking MSHR cache interface, 4-bank interleaved L1 cache, bilinear/trilinear filtering |
| **ROP** | `atg_rop`     | Render Output Backend: Multi-banked tile buffer, hazard pixel tracking, dual-source blend, logic ops |
| **MC**  | `atg_mc`      | Memory Controller: Coalescing engine, flat crossbar, strict priority display port, shared L2 cache |
| **L2C** | `atg_mc_l2`   | Shared Last-Level Cache (LLC): Multi-banked cache, write-combining buffer, hardware coherency invalidation |
| **DC**  | `atg_dc`      | Display Controller: Independent pixel clock (`pclk`), asynchronous dual-clock CDC AFIFO, tear-free scanout |

---

### Shader Unit (Scalable SIMT Warp Architecture)

The Shader Unit (`atg_su`) executes the standard GSI1 64-bit ISA. It implements a 32-thread logical SIMT warp execution model with parameterizable physical hardware width:

![Lumiere SU Architecture](docs/svg/atg_su_architecture.svg)

- **Parameterizable Physical Lanes (`NPHYS`):** The physical execution width is configurable at synthesis (`NPHYS = 1, 2, 4, 8, 16, or 32` lanes, with RTL default `NPHYS = 8`). A 32-thread logical warp executes across physical lanes in $G = 32 / \text{NPHYS}$ time cycles.
- **Scalar Processing Elements (Scalar PEs):** Each physical lane is an independent scalar PE (`atg_su_lane`), comprising:
  - **Thread Register File:** 63 general-purpose 32-bit registers (`r0..r62`, dynamically allocated via PSO dw13 `used_regs`) plus the reserved systolic array queue register `rq` (operand 63), with 32 or 64 physical 32-bit registers per thread depending on hardware configuration.
  - **Integer ALU:** 32-bit add, sub, bitwise logic, shifts, and comparisons (`atg_su_alu`).
  - **Single-Precision FP32 FMA:** Full IEEE-754 single-precision floating-point arithmetic mapped directly to FPGA DSP primitives (`atg_su_fpu`, instantiating DSP48E1 blocks).
  - **FP16×2 Packed Math Unit:** Native half-precision dual operations (`fadd2`, `fsub2`, `fmul2`, `ffma2`, `fmin2`, `fmax2`) alongside conversions (`packh`, `unpackh`, `swaph`) (`atg_su_pk`).
  - **Special Function Unit (SFU):** Reciprocal (`rcp`), reciprocal square root (`rsq`), sine (`sin`), cosine (`cos`), and float square root (`atg_su_fpu_op`).
- **Cross-Lane Operations (`atg_su_lane`):**
  - **Quad Differences (`qd`):** Computes screen-space horizontal and vertical derivatives ($ddx$, $ddy$) within 2×2 pixel quads for texture Level-of-Detail selection.
  - **Subgroup Operations:** Cross-thread data exchange without memory access (`shfl`, `vote`, `ballot`).
- **Local Data Share (LDS):** Workgroup-shared multi-banked scratchpad memory (`atg_su_lds`) enabling zero-conflict data exchange between threads.
- **Scoreboard & Scheduler:** Dependency tracking with parameterizable resident warps, maintaining high throughput across long-latency texture and memory operations.

#### Peak Shader Throughput per SU (32 lanes at 1.7 GHz)

Theoretical peak of one SU with `NPHYS = 32`, assuming every lane completes one instruction every clock (the pipeline never stalls). 1.7 GHz is an illustrative clock for comparison with other GPUs, not an FPGA target.

| Metric | Calculation | Value |
| :--- | :--- | ---: |
| FP32 (an FMA counts as 2 operations) | 32 lanes × 2 × 1.7 GHz | 108.8 GFLOPS |
| FP16 (packed `ffma2`, 2 FMAs per lane) | 32 × 2 × 2 × 1.7 GHz | 217.6 GFLOPS |
| Integer operations | 32 × 1.7 GHz | 54.4 GIOPS |
| Instruction issue | 1 warp instruction per clock | 1.7 G instructions/s (54.4 G lane-instructions/s) |

- The SU issues one lane group per clock, shared by all its units: integer, FP32, packed FP16, SFU and load/store instructions take the same issue slots, so the rows are not additive.
- The FP16 row needs the packed unit (`SU_PACKED`) with `SU_PK_SHARED = 0`. With `SU_PK_SHARED = 1` the packed operations run on the FP32 datapath over two clocks and the FP16 rate equals the FP32 rate.
- With `NPHYS` lanes, one warp instruction takes `32 / NPHYS` clocks, and every row scales by `NPHYS / 32` and by the clock (for example, 12.8 GFLOPS FP32 at 200 MHz with `NPHYS = 32`).
- SFU throughput and memory, texture and ROP rates are not covered here.

---

### Rasterizer Unit (RX)

The Rasterizer (`atg_rx`) converts geometric primitives into covered pixel quads:

![Lumiere RX Rasterizer Pipeline](docs/svg/atg_rx_rasterizer.svg)

- **Primitive Setup:** Computes triangle edge equations ($E_0, E_1, E_2$), triangle area, bounding box coordinates, and back-face culling.
- **Hierarchical Coarse Scan:** Evaluates coarse tile corners to fast-reject exterior tiles and fast-accept interior tiles.
- **Early Z-Cull Engine:** Consults hierarchical depth (Hi-Z) RAM to discard occluded geometry prior to shader unit invocation.
- **Fine 2×2 Quad Scan:** Tests sample point coverage, evaluates perspective-correct barycentric coordinates ($1/W$), and interpolates vertex attributes.
- **Warp Assembly:** Collects covered 2×2 quads into 32-thread fragment warps and dispatches them to the Shader Unit.

---

### Render Output Backend (ROP)

The Render Output Backend (`atg_rop`) processes shaded fragment quads and commits pixels to memory:

![Lumiere ROP Architecture](docs/svg/atg_rop_backend.svg)

- **On-Chip Tile Buffer:** Multi-banked fast SRAM holding active tile color, depth, and stencil data for single-cycle read-modify-write operations.
- **Late Depth & Stencil Test:** Performs per-pixel depth comparisons and stencil updates for surviving fragments.
- **Dual-Source Alpha Blending:** Conforms to Vulkan 1.3 blending factors and equations with dual color sources.
- **Lossless Tile Optimization:** Fast clear flag optimization and dirty block state tracking eliminate redundant external write bandwidth.
- **Shared L2 Cache Flush:** Flushes coalesced pixel bursts into the Shared L2 Cache (LLC).

---

### Texture Unit (TU)

The Texture Unit (`atg_tu`) services sampling instructions (`texl`, `texb`, `texf`, `texg`):

- **Non-Blocking MSHR Interface:** Miss Status Holding Registers (MSHRs) track in-flight memory reads, allowing hits under misses without stalling the pipeline.
- **Interleaved Texture L1 Cache:** Multi-banked cache providing single-cycle access to the 2×2 texel footprint needed for bilinear interpolation.
- **Filtering & Decompression:** Hardware bilinear and trilinear filtering with mipmapping, cube maps, array textures, and hardware format unpacking.

---

### Memory Hierarchy & Display Subsystem

- **Shared Last-Level Cache (LLC / `atg_mc_l2`):** Multi-banked on-chip cache shared across all GPU execution clients (VF, SU, TU, ROP, BLT), providing write-combining and hardware coherency invalidation.
- **Memory Controller (`atg_mc`):** Arbitrates client traffic using Deficit Weighted Round Robin (DWRR) and provides burst memory coalescing.
- **Display Controller (`atg_dc`):** Operates on an independent pixel clock (`pclk`) domain. Connects via an asynchronous dual-clock CDC AFIFO with strict Level 1 QoS priority on the memory arbiter (`dc_urgent` and `dc_panic` watermarks), guaranteeing glitch-free display scanout even during heavy GPU saturation or core reset.

---

5. Moonphaser Demonstration SoC (`mp1`: Sukuna RISC + Lumiere GPU for zedBSD)
-----------------------------------------------------------------------------

To demonstrate Lumiere GPU in a self-contained, full-stack open hardware system — and to boot and run **zedBSD** natively on a single FPGA — this repository includes **Moonphaser SoC v1 (`mp1`)** targeting the HamGeek XCKU5P (`xcku5p-ffvb676-2-i`) board ([`boards/soc-mp1-xcku5p/`](boards/soc-mp1-xcku5p/README.md), [`rtl/soc/mp1/`](rtl/soc/mp1/)).

### SoC Subsystems (`rtl/soc/mp1/`)

| Subsystem | Directory | Key Features & Verified Status |
| :--- | :--- | :--- |
| **Sukuna RISC CPU** | [`rtl/soc/mp1/mpu/`](rtl/soc/mp1/mpu/design.md) | 2-Hart SMT 5-stage RV64G (`IMAFD`, Sv39 MMU, M/S/U modes, CLINT + PLIC) + standard RISC-V **`Zicbom`** (64B `cbo.clean`/`flush`/`inval`, `menvcfg.CBIE=2'b11` for software-coherent DMA) + hardware IEEE-754 `FMA`/`FSQRT`. XCKU5P OOC **400.0 MHz** closed (`34,082` LUT / `15.71%`, `76` BRAM, `48` DSP, `WNS=+0.002 ns`). |
| **Lumiere GPU (UMA)** | `rtl/gpu/gpu-v003-ultrascale+/` | Integrated via AXI4 master into the shared 256-bit DDR4 crossbar (`atg_dc` HDMI scanout + GHCI 1.1 MMIO at `0x2000_0000`, PLIC IRQ 1). |
| **Custom PCIe Gen3 x4 RP** | [`rtl/soc/mp1/pcierp/`](rtl/soc/mp1/pcierp/) | Lightweight custom PCIe Root Port (`5,244` LUT / `2.42%`, `0` BRAM / `0` DSP, 250 MHz OOC `WNS=+0.559 ns`): CSR (`0x1005_0000`), ECAM (`0x3000_0000`), Outbound MMIO32/64, Inbound 256-bit DDR4 DMA, PLIC MSI (`IRQ 8..15`) & INTx (`IRQ 16..19`). |
| **Storage, Network & I/O** | `rtl/soc/mp1/{sdio,eth,uart,sysregs,bootrom,axi}/` | 4-bit SDIO controller (`LVCMOS33`), RTL8211EG GMII Gigabit/100M Ethernet MAC (with MDIO-less `RXCLK` speed detection), 16550-compatible UART, RV64I BootROM (`fw/bootrom-moonphaser/`), `mp_soc_xbar` + 4-master 256-bit `mp_mem_xbar_256` feeding 1 GiB DDR4 MIG (`0x8000_0000..0xBFFF_FFFF`). |

- **Target OS:** **zedBSD** (RISC-V 64-bit, Sv39, `Zicbom` DMA cache maintenance, native GHCI GPU driver + SDIO/Ethernet/PCIe bring-up).
- **Single-FPGA Budget (`xcku5p-ffvb676-2-i`, 216,960 LUTs):** Lumiere GPU (`~116.6k`) + Sukuna 2-Hart 400 MHz (`~34.1k`) + DDR4 MIG (`~15.1k`) + Custom PCIe RP (`~5.2k`) + SDIO/ETH/UART/Crossbar (`~6k`) ≈ **`~177k` LUTs (`~81.6%`)**.

---

6. Building, Simulation & Toolchain
-----------------------------------

Running `make` lists all supported build and simulation targets:

> **Note:** Simulation targets (`lint`, `sim`, `verilator`) are for behavioral
> verification.  Before running synthesis or generating bitstreams (`make vivado`,
> `make oxc`), ensure you have independently reviewed and obtained any required
> third-party patent licenses at your own responsibility.

```bash
make help          # Show build configuration and target list
make lint          # Run Verilator lint across every module and top-level configuration
make sim-quick     # Fast regression suite across all blocks
make sim           # Comprehensive Icarus Verilog regression suite
make verilator     # System-level cycle-accurate Verilator simulation producing raster output
make check         # Run lint, sim-quick, and verilator in sequence
make vivado        # Run Vivado batch synthesis, place & route, and bitstream generation
                   # (FPGA target config: make include/atg_config.vh CFG=gfx-fpga-test-minimal)
make oxc           # Run openXC7 (Yosys + nextpnr) open-source FPGA flow
```

### Verification & Linting Tools

- **Verilator Lint:** `mk/lint.sh` enforces strict `-Wall -lint-only` compliance with **0 warnings**.
- **Arithmetic Linter:** `plan/tools/arith-lint.py` verifies that all signal arithmetic operators (`+`, `-`, `*`, etc.) remain strictly confined to `rtl/lib/lib-v*/.../arith/`, guaranteeing DSP / ASIC primitive mapping and **0 bare operators**.
- **Diagram Verification:** `python3 docs/svg/generate_svgs.py` generates and validates all architecture SVG diagrams with 100% compliant XML parsing.

### FPGA Synthesis & P&R Results (`v002`: KC705 200 MHz & XCKU5P 400 MHz)

Both `v002` FPGA targets achieve **full-chip Vivado 2026.1 (`Default` strategy) timing closure and bitstream generation** with **0 Critical Warnings** and **0 DRC Errors** in UMA configuration (`CONFIG_BOARD_LOCAL_DRAM = 0`, integrating `atg_top`, PCIe bridge, Display Controller, JTAG bridge, and CDC/AXI infrastructure).

#### Overview Comparison (`v002` Full-Chip Vivado 2026.1)

| Target | Device | Config | RTL Tree | Target Clock | Post-Synth LUTs / FFs | Post-Route LUTs / FFs | BRAM / DSP | P&R WNS ($F_{\max}$) | WHS / WPWS | Failing Endpoints |
| :--- | :--- | :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **KC705** (`atg_kc705_top`) | `xc7k325tffg900-2` | [`config/gfx-fpga-kc705.mk`](config/gfx-fpga-kc705.mk) | `rtl/gpu/gpu-v002-xilinx7/` | **200 MHz** (`5.000 ns`) | `170,067` (83.45%) / `162,740` (39.93%) | `164,603` (80.77%) / `164,171` (40.28%) | `145.5` (32.70%) / `128` (15.24%) | **+0.043 ns** (`201.7 MHz`) | `+0.016 ns` / `0.000 ns` | **0 / 389,630** |
| **XCKU5P** (`atg_xcku5p_top`) | `xcku5p-ffvb676-2-i` | [`config/gfx-fpga-xcku5p.mk`](config/gfx-fpga-xcku5p.mk) | `rtl/gpu/gpu-v002-ultrascale+/` | **400 MHz** (`2.500 ns`) | `130,305` (60.06%) / `147,663` (34.03%) | `127,956` (58.98%) / `149,848` (34.53%) | `158.0` (32.92%) / `109` (5.98%) | **+0.020 ns** (`403.2 MHz`) | `+0.010 ns` / `0.000 ns` | **0 / 371,268** |

---

#### 1. Xilinx 7-Series — KC705 200 MHz (`v002`, `config/gfx-fpga-kc705.mk`)

- **Board Top / RTL:** [`boards/atg1-pcie-dgpu-kc705/atg_kc705_top.v`](boards/atg1-pcie-dgpu-kc705/atg_kc705_top.v), `rtl/gpu/gpu-v002-xilinx7/`, `rtl/lib/lib-v002-xilinx7/`
- **Tool / Strategy:** Vivado 2026.1 (Build 6511674), `VIVADO_STRATEGY=Default`, `xc7k325tffg900-2`
- **Bitstream:** `atg_kc705_top.bit` (`11,443,817 B`, 0 Critical Warnings, 0 DRC Errors)
- **Note (WS032 further optimization):** Backporting WS006 optimizations and lightweight DC (`CONFIG_DC_FIXED_VGA=1`) further reduced KC705 `v002` Post-Route utilization to **`133,508` LUTs (`65.51%`, `-31,095` LUT)**, `109` DSP48E1, with **WNS `+0.097 ns`** (`WHS +0.033 ns`). `v003` (`gpu-v003-xilinx7/`) also closes KC705 200 MHz P&R at **`155,959` LUTs (`76.53%`)**, **WNS `+0.043 ns`**.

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

#### 2. Xilinx UltraScale+ — XCKU5P 400 MHz (`v002`, `config/gfx-fpga-xcku5p.mk`)

- **Board Top / RTL:** [`boards/atg1-pcie-dgpu-xcku5p/atg_xcku5p_top.v`](boards/atg1-pcie-dgpu-xcku5p/atg_xcku5p_top.v), `rtl/gpu/gpu-v002-ultrascale+/`, `rtl/lib/lib-v002-ultrascale+/`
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

---

7. Repository Structure
-----------------------

```
lumiere-gpu/
├── spec/                         # Architecture & Interface Specifications
│   ├── ghci-v001.md              # GHCI 1.0 Specification & GSI1 Shader ISA (Vulkan 1.0)
│   ├── ghci-v003.md              # GHCI 1.1 Specification & GSI1 Shader ISA (Vulkan 1.3)
│   └── atg1-v003.md              # ATG1 v003 LSI Microarchitecture Design Specification
├── config/                       # Preset Build Configurations (gfx-fpga-kc705.mk, gfx-fpga-xcku5p.mk, ...)
├── rtl/                          # Synthesizable Verilog-2005 RTL
│   ├── gpu/                      # Versioned & Target-Separated GPU Core RTL
│   │   ├── gpu-v001/             # 2026-12-22 Vulkan 1.0 RTL (macro-switched ASIC/7-Series/US+)
│   │   ├── gpu-v002-{asic,xilinx7,ultrascale+}/  # Vulkan 1.0 Target-Dedicated RTL (200/400 MHz verified)
│   │   └── gpu-v003-{asic,xilinx7,ultrascale+}/  # Vulkan 1.3 Target-Dedicated RTL
│   ├── lib/                      # Versioned & Target-Separated Primitive Libraries
│   │   ├── lib-v001/             # v001 Shared Primitive Library
│   │   ├── lib-v002-{asic,xilinx7,ultrascale+}/  # v002 Target Libraries (arith, bus, fp, mem, dw)
│   │   └── lib-v003-{asic,xilinx7,ultrascale+}/  # v003 Target Libraries (also used by Sukuna RISC)
│   └── soc/mp1/                  # Moonphaser SoC v1 (Demonstration SoC for zedBSD)
│       ├── mpu/                  # Sukuna RISC RV64G + Zicbom + HW FMA/FSQRT 2-Hart CPU (400 MHz)
│       ├── pcierp/               # Lightweight Custom PCIe Gen3 x4 Root Port (250 MHz)
│       ├── axi/                  # SoC MMIO Crossbar & 256-bit DDR4 Memory Crossbar
│       ├── sdio/                 # 4-bit SDIO Host Controller
│       ├── eth/                  # RTL8211EG GMII Gigabit/100M Ethernet MAC
│       ├── uart/                 # 16550-Compatible UART
│       ├── sysregs/              # Reset, Boot, Clocks & Status Registers
│       └── bootrom/              # On-Chip BootROM Wrapper
├── boards/                       # Board Top-Level Wrappers, Constraints & BSPs
│   ├── bsp/                      # Shared Board Support Packages (generic, xilinx7, pcie)
│   ├── atg1-pcie-dgpu-kc705/     # Standalone PCIe dGPU on Xilinx KC705 (200 MHz verified)
│   ├── atg1-pcie-dgpu-xcku5p/    # Standalone PCIe dGPU on HamGeek XCKU5P (400 MHz verified)
│   ├── atg1-pcie-dgpu-zcu106/    # Standalone PCIe dGPU on Xilinx ZCU106
│   └── soc-mp1-xcku5p/           # Moonphaser SoC v1 (Sukuna RISC + Lumiere GPU) on XCKU5P
├── fw/                           # Firmware Images & Sources
│   ├── gpu-v001/, gpu-v002/      # GHCI 1.0 Command Processor Firmware (RV32IM)
│   ├── gpu-v003/                 # GHCI 1.1 / Vulkan 1.3 Command Processor Firmware (RV32IM)
│   └── bootrom-moonphaser/       # RV64I BootROM for Moonphaser SoC v1 (SDIO Boot)
├── drivers/                      # Unified GHCI 1.0 + 1.1 Software Drivers
│   ├── linux-dri/                # Linux DRM/KMS Kernel Driver
│   ├── mesa/                     # Mesa Vulkan User-Mode Driver & GSI1 Shader Compiler
│   └── wddm2/                    # Windows WDDM2 Display / Render Driver
├── docs/                         # Architectural Notes, Coding Standards & Vector Diagrams (SVGs)
├── hls/                          # Google XLS (DSLX) Functional Models & Experiments
├── include/                      # Shared RTL Verilog Headers & C Definitions
├── mk/                           # Build, Linting, Configuration, and Firmware Tools
├── sim/                          # Testbenches & Simulation Harnesses (Icarus Verilog & Verilator)
└── tools/                        # Auxiliary Verification & Regression Scripts
```

---

## 8. Misc & Trivia

Lumiere GPU is formerly known as Amaterrace GPU.
