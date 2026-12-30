Lumiere GPU
===========

[![CI](https://github.com/awemorris/lumiere-gpu/actions/workflows/ci.yml/badge.svg)](https://github.com/awemorris/lumiere-gpu/actions/workflows/ci.yml)
[![License: Zlib](https://img.shields.io/badge/License-Zlib-blue.svg)](https://opensource.org/licenses/Zlib)
[![GHCI 1.0 / 1.1](https://img.shields.io/badge/GHCI-1.0%20%7C%201.1-indigo.svg)](spec/ghci-1.1.md)
[![Target: Xilinx KC705 / XCKU5P](https://img.shields.io/badge/Target-KC705%20200MHz%20%7C%20XCKU5P%20400MHz-emerald.svg)](boards/)

Gonna illuminate the world!

---

`Lumiere GPU` is an open-source GPU: the Verilog RTL, the Command
Processor firmware, and the driver software for Linux (DRM/KMS + Mesa
Vulkan), Windows (WDDM2) and **zedBSD**. It covers the core paradigms of
Vulkan, DirectX 12 and Metal.

Lumiere also proposes the **GPU Host Controller Interface (GHCI)**, a
register-level interface between a host and a GPU, together with its shader
instruction set, **GSI1**.

### Releases for the Board

Each tag below is a revision that has run on a board. To build one and run it,
follow [the board's README](boards/atg1-pcie-dgpu-xcku5p/README.md#build-and-run).
For the GPU as part of an SoC, with a CPU on the same FPGA, take a tag of
[Moonphaser SoC](https://github.com/awemorris/moonphaser-soc#releases-for-the-board)
instead.

| Tag | Board | Configuration | GPU clock | LUTs / WNS | zedBSD | How to build |
| :--- | :--- | :--- | :---: | :--- | :--- | :--- |
| [`atg3-vk10-xcku5p-300mhz`](https://github.com/awemorris/lumiere-gpu/tree/atg3-vk10-xcku5p-300mhz) | HamGeek XCKU5P, PCIe card, HDMI output | `atg3-gfx-vk10-fpga-xcku5p` (Vulkan 1.0) | 300 MHz | 161,084 (74.25%) / +0.047 ns | [`85324371`](https://github.com/awemorris/zedBSD/tree/8532437126915c52440529005288c60559b8b6ee) | [Build and Run](boards/atg1-pcie-dgpu-xcku5p/README.md#build-and-run) |
| the same tag | the same | `atg3-gfx-vk13-fpga-xcku5p` (Vulkan 1.3) | 300 MHz | 162,275 (74.79%) / +0.035 ns | the same | the same, with this configuration |

### GPU Generations: ATG3 and ATG4

The GPU core of this repository is **ATG3**, the third generation. It
implements GHCI 1.1, a superset of GHCI 1.0, and the Vulkan 1.3 feature set.
Among other things it has ASTC and Y'CbCr texture support, which a
configuration may leave out to save area. It keeps one tree per target, each
with its own primitive library in `lib/`, and it is the GPU of the Moonphaser
SoC (see below). Its last revision is the tag
[`atg3-final`](https://github.com/awemorris/lumiere-gpu/tree/atg3-final), which
has run on the XCKU5P board as the GPU of the Moonphaser SoC at 200 MHz.

The main branch now moves to **ATG4**, which keeps the host interface and the
shader ISA and groups the units into complexes with registered boundaries:
[`spec/atg4.md`](spec/atg4.md). It changes often.

The first two generations, ATG1 and ATG2, implement GHCI 1.0 and Vulkan 1.0;
their sources are not in this tree.

"API level" is the feature set that the hardware is designed for. No
Khronos conformance is claimed.

| | ATG3 |
| :--- | :--- |
| ASIC RTL | `rtl/gpu/atg3-asic/` |
| Xilinx 7-Series RTL | `rtl/gpu/atg3-xilinx7/` |
| UltraScale+ RTL | `rtl/gpu/atg4-ultrascale+/` (ATG4; ATG3 is at the tag `atg3-final`) |
| Primitive library | `rtl/gpu/atg3-*/lib/` |
| CP firmware | `fw/atg3/` |
| API level | Vulkan 1.3 |
| Host interface | [`spec/ghci-1.1.md`](spec/ghci-1.1.md) |

The internal design is described separately from the host interface in
[`spec/atg3.md`](spec/atg3.md) for ATG3 and in [`spec/atg4.md`](spec/atg4.md)
for what ATG4 changes.

### Moonphaser SoC

The ATG3 GPU is also part of **Moonphaser SoC v1 (`mp1`)**, a single-FPGA SoC
that joins it to the **Sukuna RISC** CPU and is being co-designed with
**zedBSD**. The SoC's RTL, firmware and board files are in their own
repository, [moonphaser-soc](https://github.com/awemorris/moonphaser-soc), and
the CPU's in [sukuna-risc](https://github.com/awemorris/sukuna-risc).

### Targets and Performance

- **ASIC (5 nm):** designed for at least 1.7 GHz with standard automated
  synthesis, with a budget of 13 FO4 per stage, a fanout of 16 or less, and an
  SRAM latency of 2.
- **FPGA:** Xilinx 7-Series (KC705) at 200 MHz and Kintex UltraScale+ (XCKU5P)
  at 400 MHz. See [FPGA Results](#fpga-results).

The design scales from a low-end SoC to a high-end PCIe board. The figures
below are theoretical peaks (lanes × 2 × clock), not measurements.

| Shader Units | Lanes per SU | Clock | FP32 peak | Preset | Comparable to |
| ---: | ---: | :--- | ---: | :--- | :--- |
| 1 | 16 | 600 MHz | 19.2 GFLOPS | `atg3-gfx-su1-asic` | ≈ PowerVR IMG BXE-4-32 MC1 |
| 1 | 32 | 1.7 GHz | 108.8 GFLOPS | `atg3-gfx-su1-asic` | |
| 2 | 32 | 1.7 GHz | 217.6 GFLOPS | `atg3-gfx-su2-asic` | |
| 4 | 32 | 1.7 GHz | 435.2 GFLOPS | `atg3-gfx-su4-asic` | |
| 8 | 32 | 1.7 GHz | 870.4 GFLOPS | `atg3-gfx-su8-asic` | |
| 16 | 32 | 1.7 GHz | 1.7 TFLOPS | `atg3-gfx-su16-asic` | ≈ Adreno X1-45, GTX 1050 |
| 32 | 32 | 1.7 GHz | 3.5 TFLOPS | `atg3-gfx-su32-asic` | ≈ GTX 1650, RX 6400 |
| 64 | 32 | 1.7 GHz | 7.0 TFLOPS | `atg3-gfx-su64-asic` | ≈ RTX 3050 6GB |
| 128 | 32 | 1.7 GHz | 13.9 TFLOPS | `atg3-gfx-su128-asic` | ≈ RTX 5050 - RTX 5060 |
| 1 | 4 | 200 MHz | 1.6 GFLOPS | added after the Xilinx 7-Series optimization | |
| 1 | 4 | 400 MHz | 3.2 GFLOPS | `atg3-gfx-vk10-fpga-xcku5p` | |

The number of lanes is set by `CONFIG_SU_NPHYS`. The `atg3-gfx-suN-asic` presets
set it to 16, so set it as in the table to get these figures.

### Scalable Compute Cluster

A `Scalable Compute Cluster` built from Lumiere GPU nodes is a design study; the
RTL for its network is not in this repository yet.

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

`make menuconfig` opens a text menu of these switches.  It lists the sections
below; *Enter* opens one, where every option is a line: `[*]` on, `[ ]` off,
`<value>` for a choice.  A line that cannot be changed now is dimmed (`-*-`,
`- -` or `-value-`), and the text under the list says why.  *Space* or *Enter*
changes a line, *H* shows its help, */* searches by name, *S* saves
`config.mk` and *Q* quits.  Turning off an option that others need asks first
and turns them off with it.

| Section | Examples of the switches |
| :--- | :--- |
| Platform & Top Architecture | board, target platform, shader unit count, which blocks are present |
| Shader Unit (SU) | SIMD lanes, warp slots, registers per thread, packed FP16, subgroup operations, SFU, LDS size, mesh shaders |
| Rasterizer (RX) | multisampling, coarse tile scanning, polygon clipper, line and point polygon modes |
| Texture Unit (TU) | BC and ETC2 / EAC decompression, bilinear and trilinear filtering, mipmaps, array, 3D and cube textures |
| Render Output (ROP), Formats & Blitter | sRGB, 16-bit color, depth and stencil formats, blending, logic operations, color attachments, 2D blitter |
| Command Processor, Memory & Display | address widths, page table walker, indirect draw, L2 cache, display modes, hardware cursor, video underlay |
| GHCI 1.1 Features | Vulkan 1.3 profile, viewports, dynamic state, ASTC and Y'CbCr textures, 8 and 16-bit storage, multiview, protected memory |

The same can be done without a terminal: `mk/menuconfig.py --list` prints every
option with its value and dependencies, `--why NAME` explains one, `--set
NAME=VALUE` changes it, `--preset NAME` starts from `config/NAME.mk`,
`--save-as NAME` writes a preset and `--check` verifies a configuration.

---

Table of Contents
-----------------

1. [Top-Level Architecture](#1-top-level-architecture)
2. [Execution Data Paths](#2-execution-data-paths)
   - [3D Graphics Pipeline](#3d-graphics-pipeline)
   - [2D Blit & Streaming Copy](#2d-blit--streaming-copy)
   - [Display Scanout & QoS Preemption](#display-scanout--qos-preemption)
3. [GHCI Host Interface & System Topologies](#3-ghci-host-interface--system-topologies)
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
5. [Building, Simulation & Toolchain](#5-building-simulation--toolchain)
   - [Verification & Linting Tools](#verification--linting-tools)
   - [FPGA Results](#fpga-results)
6. [Repository Structure](#6-repository-structure)
7. [Misc & Trivia](#7-misc--trivia)

---

1. Top-Level Architecture
-------------------------

### ATG4

ATG4 groups the units into complexes. The **FPC** (Fixed Pipeline Complex)
holds the vertex fetcher, the rasterizer, and the render output unit. The
**STC** (Shader/Texture Complex) holds a shader unit and its texture unit. Four
independent links connect them, and the memory traffic goes over the Top Level
Fabric. There are three types, from the smallest to the largest:

| Type | Structure | For an SoC or a chip | For an FPGA |
| :--- | :--- | :--- | :--- |
| **A** | `CP` + FPC + STC | very low-cost SoCs | the Kintex class |
| **B** | `CP` + FPC + STG | SoCs of ordinary smartphones, integrated GPUs of low-cost PCs | the Virtex class |
| **C** | `CP` + GPCs | discrete GPUs, expensive PCs | the top of the range, such as Alveo |

#### Type A

One FPC and one STC. This is the type that the RTL has today:

![ATG4 Type A: one FPC and one STC](docs/svg/atg4_one_fpc.svg)

#### Type B

Several STCs with a shared L2 cache form an **STG** (Shader/Texture Group),
which takes the place of the STC. From outside it looks like one STC, so the FPC
stays the same. Here with two STCs:

![ATG4 Type B: one FPC and one STG](docs/svg/atg4_type_b.svg)

#### Type C

An FPC with its STG forms a **GPC** (Graphics Processor Complex), and a GPU has
two or more of them. The Primitive Network carries primitives between the GPCs,
and `CP` controls them with messages on the Top Level Fabric. Here with two GPCs
of two STCs each:

![ATG4 Type C: two GPCs](docs/svg/atg4_two_gpcs.svg)

A GPC is also the unit in which a GPU can be divided into chiplets, several
chips, or several boards:

![ATG4 Type C on one die and on chiplets](docs/svg/atg4_several_gpcs.svg)

#### Inside an STG

Types B and C have an STG of up to four STCs. The STG Fabric, a chain with one
node for each STC and one for the shared L2 cache, connects them, so that no wire
is longer than the distance between two neighbours:

![Inside an STG](docs/svg/atg4_stg_inside.svg)

#### Inside an STC

The shader unit (SU) starts its warps, issues their instructions, and sends one
group of lanes per cycle to its execution units. The texture unit (TU) takes
quads of texture coordinates from it and returns filtered texels:

![Inside an STC](docs/svg/atg4_stc_inside.svg)

#### Inside the FPC

The vertex fetcher (VF) sends vertex warps to the shaders and primitives to the
rasterizer. The rasterizer (RX) clips them, finds the pixels that they cover,
and sends fragment warps. The render output unit (ROP) takes the results in draw
order, tests depth and stencil, and blends:

![Inside the FPC](docs/svg/atg4_fpc_inside.svg)

[`spec/atg4.md`](spec/atg4.md) describes the three types, and its last section says
which parts the RTL has.

### Earlier Generations

The earlier generations are partitioned into modular, latency-insensitive
processing blocks interconnected by a high-bandwidth internal routing
tree (`atg_rt`), converging onto a unified Shared Last-Level Cache
(LLC) and memory subsystem:

![Lumiere GPU SoC Top-Level Architecture](docs/svg/atg_top_architecture.svg)

---

2. Execution Data Paths
-----------------------

Workloads in Lumiere GPU traverse dedicated, highly optimized hardware
streaming pipelines. The diagram below illustrates the three primary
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

### Display Scanout & QoS Preemption

```
DRAM Framebuffer ──> MC Priority Arbiter ──> Dual-Clock CDC AFIFO ──> DC (Display Controller) ──> Pixel Out
                              ▲                      │
                              └────── dc_urgent ─────┘ (Instant QoS Preemption)
```

---

3. GHCI Host Interface & System Topologies
------------------------------------------

Lumiere GPU implements the **GHCI (GPU Host Controller Interface)**
specification. ATG1 and ATG2 implement GHCI 1.0
([`spec/ghci-1.0.md`](spec/ghci-1.0.md)), and ATG3 implements GHCI 1.1
([`spec/ghci-1.1.md`](spec/ghci-1.1.md)). GHCI 1.2
([`spec/ghci-1.2.md`](spec/ghci-1.2.md)) is GHCI 1.1 without the physical-range
protection table. GHCI defines an AHCI/xHCI-style
unified programming interface for high-efficiency graphics and parallel
compute GPUs.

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
- **Optional Local Window (BAR2):** An optional host aperture allows firmware (e.g., UEFI GOP or boot console) to write directly to a boot framebuffer without an active driver.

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
  - **Thread Register File:** 63 general-purpose 32-bit registers (`r0..r62`, dynamically allocated via PSO dw13 `used_regs`), with 32 or 64 physical 32-bit registers per thread depending on hardware configuration.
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

5. Building, Simulation & Toolchain
-----------------------------------

Running `make` lists all supported build and simulation targets.

The RTL is configured by `include/atg_config.vh`, which no target writes from
defaults.  Generate it first from one of the configurations of `config/` (or
from your own `config.mk`, which `make menuconfig` writes); lint, simulation
and synthesis stop without it.
`<name>` is a file of `config/` without its `.mk`:

```bash
make include/atg_config.vh CFG=<name>
```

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
make oxc           # Run openXC7 (Yosys + nextpnr) open-source FPGA flow
```

### Verification & Linting Tools

- **Verilator Lint:** `mk/lint.sh` enforces strict `-Wall -lint-only` compliance with **0 warnings**.
- **Arithmetic Linter:** `mk/arith_lint.py` verifies that all signal arithmetic operators (`+`, `-`, `*`, etc.) remain strictly confined to the `lib/.../arith/` directories of the RTL, guaranteeing DSP / ASIC primitive mapping and **0 bare operators**.
- **Diagram Verification:** `python3 docs/svg/generate_svgs.py` generates the architecture SVG diagrams, except the ATG4 figures, and checks that they are valid XML.

### FPGA Results

| Generation | Board | Configuration | GPU clock | LUTs | Result |
| :--- | :--- | :--- | :---: | :---: | :--- |
| ATG2 | KC705 (`xc7k325tffg900-2`) | [`config/gfx-fpga-kc705.mk`](https://github.com/awemorris/lumiere-gpu/blob/d37afdb20619a40800c730880f4032d60ffe096a/config/gfx-fpga-kc705.mk) | 200 MHz | 164,603 (80.77%) | Routed, WNS +0.043 ns |
| ATG2 | XCKU5P (`xcku5p-ffvb676-2-i`) | [`config/gfx-fpga-xcku5p.mk`](https://github.com/awemorris/lumiere-gpu/blob/d37afdb20619a40800c730880f4032d60ffe096a/config/gfx-fpga-xcku5p.mk) | 400 MHz | 127,956 (58.98%) | Routed, WNS +0.020 ns |
| ATG3 | KC705 (`xc7k325tffg900-2`) | [`config/gfx-fpga-kc705.mk`](https://github.com/awemorris/lumiere-gpu/blob/3ee11fdc91ace5c90a1ce5fc9a02c66ba03a05f6/config/gfx-fpga-kc705.mk) | 200 MHz | 155,959 (76.53%) | Routed, WNS +0.043 ns |
| ATG3 | XCKU5P (`xcku5p-ffvb676-2-i`) | | 300 MHz | | On the board: see [Releases for the Board](#releases-for-the-board) |
| ATG3 | XCKU5P (`xcku5p-ffvb676-2-i`) | [`config/atg3-gfx-vk13-fpga-xcku5p.mk`](https://github.com/awemorris/lumiere-gpu/blob/atg3-vk13-xcku5p-400mhz/config/atg3-gfx-vk13-fpga-xcku5p.mk) | 400 MHz | 107,092 (49.36%) | GPU core routed out of context, WNS +0.016 ns, no failing endpoint: tag [`atg3-vk13-xcku5p-400mhz`](https://github.com/awemorris/lumiere-gpu/tree/atg3-vk13-xcku5p-400mhz) |

---

6. Repository Structure
-----------------------

```
lumiere-gpu/
├── spec/                         # Architecture & Interface Specifications
│   ├── ghci-1.0.md               # GHCI 1.0 Specification & GSI1 Shader ISA (Vulkan 1.0)
│   ├── ghci-1.1.md               # GHCI 1.1 Specification & GSI1 Shader ISA (Vulkan 1.3)
│   ├── ghci-1.2.md               # GHCI 1.2 Specification & GSI1 Shader ISA (Vulkan 1.3)
│   ├── atg3.md                   # Internal (Microarchitecture) Specification, ATG3
│   └── atg4.md                   # Internal (Microarchitecture) Specification, ATG4
├── config/                       # Preset Build Configurations (atg3-gfx-vk10-fpga-xcku5p.mk, atg3-gfx-suN-asic.mk, ...)
├── rtl/                          # Synthesizable Verilog-2005 RTL
│   └── gpu/                      # Target-Separated GPU Core RTL
│       └── atg3-{asic,xilinx7,ultrascale+}/  # ATG3 (one tree per target, primitive library in lib/)
├── demo/                         # Vulkan demos drawn straight to a display (VK_KHR_display)
│   ├── cube/                     # A turning cube with numbered faces
│   └── aurora/                   # An animated, skinned character
├── boards/                       # Board Top-Level Wrappers, Constraints & BSPs
│   ├── bsp/                      # Shared Board Support Packages (generic, xilinx7, pcie)
│   ├── atg1-pcie-dgpu-kc705/     # Standalone PCIe dGPU on Xilinx KC705
│   ├── atg1-pcie-dgpu-xcku5p/    # Standalone PCIe dGPU on HamGeek XCKU5P
│   └── atg1-pcie-dgpu-zcu106/    # Standalone PCIe dGPU on Xilinx ZCU106
├── fw/                           # Firmware Images & Sources
│   └── atg3/                     # ATG3 Command Processor Firmware (RV32IM)
├── drivers/                      # Unified GHCI 1.0 + 1.1 Software Drivers
│   ├── linux-dri/                # Linux DRM/KMS Kernel Driver
│   ├── mesa/                     # Mesa Vulkan User-Mode Driver & GSI1 Shader Compiler
│   └── wddm2/                    # Windows WDDM2 Display / Render Driver
├── docs/                         # Architectural Notes, Coding Standards & Vector Diagrams (SVGs)
├── include/                      # Shared RTL Verilog Headers & C Definitions
├── mk/                           # Build, Linting, Configuration, and Firmware Tools
├── sim/                          # Testbenches & Simulation Harnesses (Icarus Verilog & Verilator)
└── tools/                        # Auxiliary Verification & Regression Scripts
```

---

7. Misc & Trivia
----------------

Lumiere GPU was formerly known as Amaterrace GPU.
