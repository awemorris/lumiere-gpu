GHCI — GPU Host Controller Interface
=====================================

```
Revision: Version 1.1 Specification Preview 2
Date:     2026-12-24
Author:   Awe Morris <awe@noctvm.io>
License:  Zlib License
```

GHCI is the single, authoritative host interface specification for conforming
GPUs and their host drivers.
It defines one register layout, one command-ring model, and one set of rules for
fences, interrupts, faults and reset, so that one operating-system driver can run
every conforming GPU.

GHCI 1.1 (`GHCI_VERSION = 0x00010001`) is a strict binary-compatible superset of GHCI 1.0
(`ghci-1.0.md`, `0x00010000`) — subject to the compatibility exceptions listed
in §16.1 — that adds the hardware, command-ring, descriptor, and capability
specifications required for full Vulkan 1.3 compliance. Lumiere GPU
(`Vendor LUMI` / `Device ATG1`) serves as the reference implementation of
GHCI 1.0/1.1.

Contents
--------

1. [Introduction](#1-introduction)
2. [Conventions](#2-conventions)
3. [Host control registers](#3-host-control-registers)
4. [Control-path windows and capability discovery](#4-control-path-windows-and-capability-discovery)
5. [Command processor states](#5-command-processor-states)
6. [The command ring](#6-the-command-ring)
7. [The command set](#7-the-command-set)
8. [In-Memory Pipeline State and Descriptors](#8-in-memory-pipeline-state-and-descriptors)
9. [Fences and interrupts](#9-fences-and-interrupts)
10. [Faults, watchdog, quiesce and reset](#10-faults-watchdog-quiesce-and-reset)
11. [Memory model](#11-memory-model)
12. [The standard shader ISA (GSI1)](#12-the-standard-shader-isa-gsi1)
13. [The display subsystem (DSQ, modes, events, I2C, and boot display)](#13-the-display-subsystem-dsq-modes-events-i2c-and-boot-display)
14. [Bring-up and Timestamping](#14-bring-up-and-timestamping)
15. [Bindings](#15-bindings)
16. [Versions & Capabilities](#16-versions--capabilities)
- [Appendix A. Driver initialization (informative)](#appendix-a-driver-initialization-informative)

1. Introduction
---------------

### 1.1 Goals

- **One driver for every conforming GPU.** Identification, capabilities,
  the command ring, fences, interrupts, faults and reset behave the same
  on every implementation. Differences are reported, not assumed.
- **A small host surface.** The host only accesses registers. Every other
  memory access is made by the GPU itself, by DMA (section 11).
- **One model for unified and discrete GPUs.** A GPU with memory of its
  own and a GPU that uses only the host's memory differ only in where the
  driver allocates buffers (section 11.3).
- **A platform device first.** The interface is defined for a register
  window at a physical address with one interrupt line. The PCIe binding
  maps the same interface onto a PCIe function and adds nothing else
  (section 15).
- **Bring-up without a full driver.** Early MMIO identification (`GHCI_MAGIC`,
  `GHCI_VERSION`, `BOOT_CAPS`) and a minimal ring fence test let a board be
  verified with register and ring accesses alone (section 14).

### 1.2 Overview

![GHCI 1.0 GPU Architecture](../docs/svg/ghci_gpu_architecture.svg)

```
            Host                                       GPU
  +----------------------+                  +-------------------------------+
  | Driver               |  register window |  Host control registers       |
  |   registers ---------+----------------->|  RING_WPTR (doorbell)         |
  |   doorbell ----------+----------------->|        |                      |
  |                      |                  |        v                      |
  |                      |  local window    |  Command processor (CP)       |
  |   framebuffer -------+-----------+      |    Command Proc + HW Walker   |
  |                      |           |      |        |                      |
  | Host memory          |           |      |        v                      |
  |   ring               |<----------+------+-- DMA  BLT  VF  SU  RX  TU ROP|
  |   PSO / Descriptors  |           |      |        |                      |
  |   fences, resources  |           |      |        v                      |
  +----------------------+           |      |  Shared L2 Cache (LLC)        |
                                     |      |        v                      |
                                     +----->|  Memory Controller (MC)       |
                                            +-------------------------------+
```

The driver writes commands into a ring in memory and moves the write
pointer (the doorbell). The command processor reads the commands by DMA,
resolves in-memory Pipeline State Objects (PSO) and descriptors via its
autonomous page table walker and TLB, and starts the units. A fence command
writes a value to memory, and optionally raises an interrupt, when all
earlier work has completed.

#### Key Architecture Tenets (GHCI 1.x)

- **Host Control Registers:** Control-path MMIO occupies Page 0 offsets
  `0x000`–`0x1FF` (512 bytes; `0x200`–`0xFFF` reserved 0). All normal GPU operations
  (rendering, compute, capability queries, display control) use the command path (ring).
- **In-Memory Immutable PSO:** State is baked into compact in-memory pipeline
  state objects (`GhciPipelineState`, 128 bytes) and descriptor tables, mapped
  in user-space and fetched directly by the GPU.
- **Autonomous Address Translation:** The Command Processor incorporates a
  hardware page table walker and unified L1/L2 TLB, traversing the page tables
  that the CP itself builds and owns. The driver supplies physical addresses
  through `CMD_VM_MAP` (section 11.2); the page table format is not visible to
  the host.
- **Shared Last-Level Cache (LLC):** All execution units (VF, SU, TU, ROP, BLT)
  route through a multi-banked shared L2 cache before reaching the Memory
  Controller, providing low-latency caching and write-combining.
- **QoS Display Controller Integration:** The Display Controller operates on an
  independent pixel clock (`pclk`) domain with a dedicated high-priority port
  directly to the Memory Controller, ensuring glitch-free display scanout even
  during GPU reset or heavy compute saturation.

### 1.3 Terms

| Term | Meaning |
| --- | --- |
| Host | The CPU and its memory, where the driver runs |
| CP | The GPU's command processor |
| Unit | Logical functional unit identifier used in `FAULT_INFO.UNIT` reporting (`0` CP, `1` VF, `2` SU, `3` RX, `4` TU, `5` ROP, `6` BLT); internal hardware block partitioning is implementation-defined |
| Ring | The circular buffer of commands that the driver writes and the CP reads |
| Dword | 32 bits |
| GPU address | An address in the GPU's virtual address space (`VA_BITS`, 30..40 bits when `CAP_MMU == 1`) or flat physical address space (`max(VA_BITS, 32)`, 32..40 bits when `CAP_MMU == 0`; section 11.2) |
| Local memory | Memory attached to the GPU itself (a discrete GPU) |
| Host memory | The host's memory, reached by the GPU through DMA |
| Unified / discrete | Without / with local memory |
| Local window | An optional host mapping of part of local memory |
| Fence | A value the GPU writes to memory after all earlier work has completed |
| Session | A GPU context identified by a 16-bit session ID: `0x0000` (`GHCI_SESSION_KERNEL`) is the firmware and kernel session (Session 0); `0x0001..0xFFFE` are client sessions that the driver opens and names; `0xFFFF` (`GHCI_SESSION_ALL`) designates all sessions in `CMD_VM_MAP` / `CMD_VM_UNMAP` only. At most `MAX_SESSIONS` client sessions are open at once (§3.2.5 Word 14) |

### 1.3a Conventions

In this specification:
- The key words **MUST**, **MUST NOT**, **REQUIRED**, **SHALL**, **SHALL NOT**, **SHOULD**, **SHOULD NOT**, **RECOMMENDED**, and **MAY** are to be interpreted as normative requirements. Lower-case "must" is avoided in normative text and, where it remains in legacy prose, has the same meaning as **MUST** when applied to the named subject.
- Every normative requirement specifies its subject: **the device** (hardware + CP firmware) or **the driver** (host kernel/Vulkan driver and shader compiler).
- Statements describing how a Vulkan 1.3 driver maps API constructs onto GHCI (including §16.3 and "software/compiler ABI" notes such as `GhciBufferDescriptor` and `INLINE_CONST`) are **informative** unless explicitly placed in the normative compliance profile (§16.2) or the baseline requirements (§16.1).

### 1.4 Status of this specification

| Part | State |
| --- | --- |
| Host control registers, CP states, the ring, fences, interrupts, faults, quiesce and reset, bring-up and timestamping, the display capabilities | Approved (GHCI 1.0 / 1.1) |
| Memory model (unified and discrete, the MEM capability), platform and PCIe bindings | Approved |
| Per-session virtual memory (optional, `CAP_MMU`) | Approved: per-session page tables and fault isolation (16-bit session IDs, up to `MAX_SESSIONS` client sessions) |
| Physical-range protection table (optional, `CAP_PROT`, only when `CAP_MMU == 0` and `MEM_VRAM_SIZE == 0`) | Approved: CP-owned table programmed through `CMD_VM_MAP` / `CMD_VM_UNMAP` (section 11.6) |
| The command set | Approved: Structured native ring packet architecture (GHCI 1.1 opcodes 0x00, 0x10..0x18, 0x20..0x2F, 0x30..0x39, 0x3C, 0x40..0x46, 0x50..0x59; all other values are reserved) |
| In-memory pipeline state and descriptors | Approved: 128-byte immutable PSO (`256-byte` extended PSO), 192-byte / `256-byte` extended render pass descriptor, and flat descriptors |
| The standard shader ISA (GSI1) | Approved (section 12; mandatory `SUBGROUP_BASIC` in GHCI 1.1) |
| Vulkan 1.3 compliance profile & optional feature mapping | Approved (GHCI 1.1, section 16) |

### 1.5 Related files

- [`include/ghci_regs.h`](../include/ghci_regs.h) (C) holds the register and
  capability definitions of GHCI 1.1 (`GHCI_VERSION_MINOR == 1`, a
  backwards-compatible superset of GHCI 1.0 with `GHCI_VERSION_MINOR_1_0` /
  `GHCI_VERSION_MINOR_1_1`). [`include/ghci_regs.vh`](../include/ghci_regs.vh)
  (Verilog) remains at GHCI 1.0 (`GHCI_VERSION_MINOR = 16'd0`) for the 1.0
  RTL/simulation testbench (`sim/tb/atg_top_tb.v`).
- [`include/ghci_cmd.h`](../include/ghci_cmd.h) (C) holds the structured
  command packets, pipeline state objects, descriptors, and display
  structures of GHCI 1.1 (backwards-compatible superset of GHCI 1.0).
- [`include/ghci_layout.h`](../include/ghci_layout.h) (C) holds the
  normative linear image layout calculations for GHCI 1.x (section 8.5).
- [`include/gsi1_isa.h`](../include/gsi1_isa.h) (C) holds the GSI1 shader
  ISA encodings, operand numbers, and export targets for GHCI 1.1 (section 12).
- [`include/atg_fmt_info.vh`](../include/atg_fmt_info.vh) (Verilog) holds
  the format property and per-format capability word table (section 8.5).
- [`include/atg1_regs.h`](../include/atg1_regs.h) (C) and
  [`include/atg1_regs.vh`](../include/atg1_regs.vh) (Verilog) hold
  vendor/implementation-internal ATG1 register definitions.
- [`include/ghci_frame.h`](../include/ghci_frame.h) and
  [`include/ghci_packets.h`](../include/ghci_packets.h) are legacy pre-1.0
  / internal CP-firmware headers and are **non-normative** for GHCI 1.x.
- `mk/gsi1asm.py`, `mk/gsi1dis.py`, and the reference execution and
  arithmetic models (`gsi1model` and `gsi1fp`) cover the shader ISA. The
  arithmetic model is bit-exact except for the transcendental functions,
  where it gives one of the results that section 12.7 allows.

> [!NOTE]
> **Header Synchronization Status (GHCI 1.1)**: The C headers in `include/{ghci_regs,ghci_cmd,gsi1_isa,ghci_layout}.h` implement GHCI 1.1 (`GHCI_VERSION_MINOR == 1u`, `BLOCK_INFO == 2`, `EXT_CAP_FEATURE2`, `FMT2`, `GhciRenderPassDescExt`, `GhciYcbcrConversionDesc`, `GHCI_DYNAMIC_STATE_*` `0x05`/`0x11..0x17`, ASTC/Y'CbCr `GhciFormat` IDs) as a backwards-compatible superset of GHCI 1.0. The Verilog header `include/ghci_regs.vh` remains at GHCI 1.0 (`GHCI_VERSION_MINOR = 16'd0`) for the existing 1.0 RTL testbench (`sim/tb/atg_top_tb.v`) until Verilog/sim headers are promoted. Where any header and this specification differ, **this specification (`ghci-1.1.md`) is authoritative**.

### 1.6 Session numbering and protection model

This document incorporates two decisions of the specification owner
(2026-11-23):

- **16-bit session IDs** (review item W25): session IDs are 16 bits wide
  (`0x0000` kernel, `0x0001..0xFFFE` client, `0xFFFF` all sessions). The number
  of client sessions open at once is reported as `MAX_SESSIONS`
  (`CMD_QUERY_CAPS` Word 14). `SESSION_ACTIVE` (`0x058`) reports a count, and the
  faulting session is reported in `FAULT_SESSION` (`0x05C`) instead of
  `FAULT_INFO[15:8]`.
- **One protection mechanism per configuration** (review item W01):
  `CAP_MMU` (formerly `CAP_BOOT_HW_WALKER` / `CAP_HW_WALKER`) selects
  per-session page tables; without the MMU, `CAP_PROT` selects the CP-owned
  physical-range protection table; the driver uses the same `CMD_VM_MAP` /
  `CMD_VM_UNMAP` in every configuration (section 11.6). `CAP_PROT == 1` is
  permitted only when `CAP_MMU == 0` and `MEM_VRAM_SIZE == 0`, and `CMD_SESSION_OPEN.flags[0]` selects
  `GHCI_SESSION_FLAG_PROTECTED` when `CAP_PROTECTED_MEMORY == 1` (§7.3, §11.6).

2. Conventions
--------------

- Registers are 32 bits, little endian, at byte offsets in the device's
  register window. The device decodes 17 address bits (128 KiB, matching
  PCIe BAR0): offsets outside the defined registers read 0 and ignore writes,
  and the window does not repeat inside the 128 KiB.
  All control-path registers and fixed-offset windows (`0x000`..`0x1FF`)
  reside entirely within the first 512 bytes (`0x200`..`0xFFF` read 0 and ignore writes).
  An operating system driver or hypervisor needs to map only a single 4 KiB
  host physical page to access all control-path registers.
- The host-facing interconnect interface is fixed 64-bit AXI (`DATA_W = 64`).
  Registers are 32-bit aligned dwords. The host accesses registers via aligned
  32-bit read and write transactions. For 64-bit values (`RING_BASE_LO/HI`,
  `FAULT_ADDR_LO/HI`, `MEM_*_LO/HI`, `BOOT_DISP_FB_OFFSET_LO/HI`,
  `PROT_TABLE_LO/HI`), software reads or writes the value as
  two distinct 32-bit dwords (`_LO` followed by `_HI`, or vice versa).
  Atomic 64-bit host memory bus access across non-8-byte boundaries is not
  required.
- Reads have no side effects. Every access completes without waiting for
  the GPU's memory: the device never stalls the host bus.
- Identification values are FourCCs, with the first character in bits
  31:24 (`"GHCI"` reads `0x47484349`).
- Access types: R = read only, RW = read/write, W1C = write 1 to clear,
  W1S = write 1 to set. Reserved bits read 0; software writes them as 0.
- Bit fields are written `[high:low]`. A range [a, b) includes a and
  excludes b.

3. Host control registers
-------------------------

GHCI 1.x separates host-to-GPU interaction into two strictly distinct paths:
- **Command path (ring):** All normal operations — rendering, compute dispatches,
  memory copies, display control, MMU mapping, and capability queries (`CMD_QUERY_CAPS`).
  The command path is usable only while the Command Processor (CP) is running.
- **Control path:** Only the minimal operations required when the CP is stopped
  or before the command ring begins running — reset (`CTRL.RESET`), ring base/size/doorbell/read
  pointer, interrupt status/mask (`IRQ_STATUS`, `IRQ_ENABLE`), watchdog limit (`WDT_CYCLES`),
  minimal post-halt recovery state (`FAULT_INFO`, `FAULT_SESSION`, `FAULT_ADDR_LO/HI`, `SESSION_ACTIVE`),
  early boot identification (`GHCI_MAGIC`, `GHCI_VERSION`, `BOOT_CAPS`), and fixed-offset
  early configuration windows (`MEM`, `PROT`, `CPFW`, and — in the PCIe binding only — `BOOT_DISP`).

**Only control-path registers remain in MMIO.** Everything outside the control path
uses the command path.

**Bus dependence:** The control path is bus-dependent. On PCIe (and platform MMIO),
the control path is mapped to MMIO registers (together with PCIe Function Level Reset).
When GHCI is connected over another transport (such as USB, SCSI, or Ethernet/RDMA),
the control path maps to that bus's native control mechanism (such as USB control transfers
or SCSI/Ethernet management commands/channels). GHCI 1.x does not prescribe transport-specific
control encodings beyond this separation rule.

All control-path registers and windows reside within Page 0 offsets `0x000`–`0x1FF`
(512 bytes), mapped by the host OS into a single 4 KiB physical page. Offsets `0x200`–`0xFFF`
are reserved (read `0`, writes ignored). All pipeline state is submitted through in-memory
Pipeline State Objects (`GhciPipelineState`) and structured ring commands.

### 3.1 Control-Path MMIO Register Map (0x000 - 0x1FF)

| Offset | Category | Name | Access | Contents & Control-Path Rationale |
| --- | :--- | :--- | :---: | :--- |
| 0x000 | Identification | GHCI_MAGIC | RO | `0x47484349` (`"GHCI"`). Identifies a GHCI device before ring startup. |
| 0x004 | Identification | GHCI_VERSION | RO | `[31:16]` major (1), `[15:0]` minor (1 in GHCI 1.1 -> `0x00010001`; 0 in GHCI 1.0 -> `0x00010000`). Verifies spec version before ring startup. |
| 0x008 | Identification | BOOT_CAPS | RO | Reports CP, MMU, PROT, VA/PA widths, and control-path window presence before ring/MMU startup (§3.2.0). |
| 0x00C | Reserved | RESERVED_00C | RO | Reserved (reads 0, writes ignored). |
| 0x010 | Control & Status | STATUS | RO | Execution/quiesce/calibration status (`RUNNING`, `HALTED`, `FAULTED`, `MC_IDLE`, `RING_EMPTY`, `MEM_READY`, `AXI_STUCK`, `QUIESCE`) (§3.3). |
| 0x014 | Control & Status | CTRL | RW | `RESET`, `RUN`, `HALT`, `WDT_EN`, `IRQ_GLOBAL` (§3.3). Required before ring startup and for halt/hang recovery. |
| 0x018 | Fault | FAULT_INFO | RO/W1C | Fault classification, unit, and syndrome for device/Session 0 faults or when fault log ring is disabled; the session ID is in `FAULT_SESSION` (§3.5). |
| 0x01C | Fault | FAULT_ADDR_LO | RO | Faulting address / shader PC `[31:0]` read after CP stop or fault. |
| 0x020 | Fault | FAULT_ADDR_HI | RO | Faulting address / shader PC `[63:32]` read after CP stop or fault. |
| 0x024 | Ring | RING_BASE_LO | RW | Primary ring 64-bit host DMA PA `[31:0]` (64-byte aligned); configured before `CTRL.RUN = 1`. |
| 0x028 | Ring | RING_BASE_HI | RW | Primary ring 64-bit host DMA PA `[63:32]`. |
| 0x02C | Ring | RING_SIZE | RW | Primary ring size in bytes (power of 2, 4 KiB .. 16 MiB); configured before `CTRL.RUN = 1`. |
| 0x030 | Ring | RING_WPTR | RW | Host write pointer / doorbell (dword index from `RING_BASE`); notifies CP of new commands. |
| 0x034 | Ring | RING_RPTR | RO | GPU read pointer (dword index from `RING_BASE`); checks free space and CP progress after stop. |
| 0x038 | Interrupts | IRQ_STATUS | RO/W1C | Interrupt status (`FENCE`, `FAULT`, `WATCHDOG`, `DISPLAY`, `HALTED`) (§3.4). Identifies and clears IRQ sources including CP-stopped faults. |
| 0x03C | Interrupts | IRQ_ENABLE | RW | Interrupt delivery mask matching `IRQ_STATUS` (§3.4); configured before ring startup and while stopped. |
| 0x040..0x044 | Reserved | RESERVED_040..044 | RO | Reserved (reads 0, writes ignored). |
| 0x048 | Watchdog | WDT_CYCLES | RW | Watchdog cycle limit (reset default `0x10000000`); hang-detection control configured before/during recovery. |
| 0x04C..0x054 | Reserved | RESERVED_04C..054 | RO | Reserved (reads 0, writes ignored). |
| 0x058 | Session | SESSION_ACTIVE | RO | `[15:0]` number of currently open client sessions that have not faulted (`0..MAX_SESSIONS`), `[31:16]` reserved `0`; read during post-halt / fault recovery (§3.5, §11.6). |
| 0x05C | Fault | FAULT_SESSION | RO | `[15:0]` 16-bit session ID of the fault latched in `FAULT_INFO` (`0x0000` kernel, `0x0001..0xFFFE` client), `[31:16]` reserved `0` (§3.5). |
| 0x060..0x0FF | Reserved | RESERVED_060..0FF | RO | Reserved (reads 0, writes ignored). |
| 0x100..0x13F | MEM Window | MEM_* | RO/RW | 64-bit `VRAM_BASE/SIZE`, `FW_VRAM_BASE/SIZE`, `HOST_LIMIT`, `WINDOW_SIZE`, and `WINDOW_CTRL` (§4.1, §11.3); present when `BOOT_CAPS[3] == 1`. |
| 0x140..0x15F | BOOT_DISP Window | BOOT_DISP_* | RO | Read-only boot display status/geometry for PCIe GOP (§4.2, §13.3); present only in PCIe binding when `BOOT_CAPS[5] == 1`. |
| 0x160..0x16F | Reserved | RESERVED_160..16F | RO | Reserved (reads 0, writes ignored). |
| 0x170..0x17F | CPFW Window | CPFW (Part 1) | RW/RO | `CPFW_CTRL.RUN`, `CPFW_STATUS`, and `CPFW_VERSION` start the CP firmware and report its state (`BOOT_CAPS[4] == 1`, §4.3); the other bits and offsets are vendor-defined. |
| 0x180..0x19F | Reserved | RESERVED_180..19F | RO | Reserved (reads 0, writes ignored). |
| 0x1A0..0x1BF | CPFW Window | CPFW (Part 2) | — | Vendor-defined firmware load/mailbox registers (`BOOT_CAPS[4] == 1`); not used by standard drivers (§4.3). |
| 0x1C0..0x1CF | Reserved | RESERVED_1C0..1CF | RO | Reserved (reads 0, writes ignored). |
| 0x1D0..0x1DF | PROT Window | PROT_* | RO/RW | `PROT_CAPS`, `PROT_TABLE_BYTES`, 64-bit `PROT_TABLE_LO/HI` (§4.4, §11.6); present when `BOOT_CAPS[2] == 1`. |
| 0x1E0..0xFFF | Reserved | RESERVED_1E0..FFF | RO | Reserved (reads 0, writes ignored). |

### 3.2 Hardware Capabilities and Architecture Sizes

GHCI provides structured hardware capability discovery through early boot flags in `BOOT_CAPS` (offset `0x008`), fixed-offset control-path windows (§4), and comprehensive architecture configuration queried via `CMD_QUERY_CAPS` (§7.3).

#### 3.2.0 BOOT_CAPS (0x008) — Early Boot Capabilities

`BOOT_CAPS` exposes essential platform capabilities immediately upon reset without requiring command ring initialization:

| Bits | Name | Meaning |
|:---:|:---:|:---|
| [0] | CAP_BOOT_CP | 1 = Command Processor present and responsive; 0 = no Command Processor (not a GHCI 1.0 configuration; a driver does not attach) |
| [1] | CAP_MMU | 1 = Autonomous hardware page table walker (MMU) present: per-session page tables (§11.2, §11.6); 0 = no MMU (flat physical addresses). Formerly `CAP_BOOT_HW_WALKER` |
| [2] | CAP_PROT | 1 = Physical-range protection table (`PROT`) hardware and `PROT` window (`0x1D0..0x1DF`) present; 0 = `PROT` hardware absent. Permitted only when `CAP_MMU == 0` and `MEM_VRAM_SIZE == 0` (§11.6); same name and value as `DEVICE_CAPS[24]` |
| [3] | CAP_BOOT_MEM | 1 = `MEM` window (`0x100..0x13F`) present; 0 = absent (equivalent to UMA, unlimited `HOST_LIMIT`, and no local window) |
| [4] | CAP_BOOT_CPFW | 1 = `CPFW` window (`0x170..0x17F`, `0x1A0..0x1BF`) present: the CP runs firmware that the driver starts with `CPFW_CTRL.RUN` (§4.3); 0 = absent (no CP firmware to start) |
| [5] | CAP_BOOT_BOOT_DISP | 1 = `BOOT_DISP` window (`0x140..0x15F`) implemented (PCIe binding only, discrete VRAM + display + local window); 0 = absent (other bus bindings, UMA, or no display) |
| [7:6] | - | Reserved (reads 0) |
| [11:8] | VA_BITS_ENC | Supported GPU virtual address width offset encoding ($VA = 30 + \text{raw}$: `0x0` = 30-bit, `0x2` = 32-bit, `0xA` = 40-bit; all other encodings are reserved) |
| [15:12] | PA_BITS_ENC | Supported Host physical address / IOVA width offset encoding ($PA = 40 + \text{raw}$: `0x0` = 40-bit, `0x8` = 48-bit; all other encodings are reserved) |
| [31:16] | - | Reserved (reads 0) |

If `BOOT_CAPS` or `CMD_QUERY_CAPS` Word 3 (`EXT_CAP_FEATURE`) reports a reserved `VA_BITS_ENC` or `PA_BITS_ENC` encoding, if the encodings between `BOOT_CAPS` and `EXT_CAP_FEATURE` disagree, if `CAP_MMU == 1 && CAP_PROT == 1`, if `CAP_BOOT_MEM == 1 && MEM_VRAM_SIZE != 0 && CAP_PROT == 1` (§11.6), if `CAP_BOOT_MEM == 1 && MEM_VRAM_SIZE != 0` and `MEM_VRAM_BASE + MEM_VRAM_SIZE` overflows 64-bit unsigned arithmetic, exceeds $2^{\text{PA\_BITS}}$ (§11.3), or — when `CAP_MMU == 0` — exceeds $2^{\max(\text{VA\_BITS}, 32)}$ (§11.2), if `CAP_BOOT_MEM == 1` and `MEM_HOST_LIMIT` $> 2^{\text{PA\_BITS}}$ (§11.3), or if `CAP_BOOT_MEM == 1 && MEM_FW_VRAM_SIZE != 0` and either `MEM_VRAM_SIZE == 0`, `MEM_FW_VRAM_BASE + MEM_FW_VRAM_SIZE` overflows 64-bit unsigned arithmetic, or `[MEM_FW_VRAM_BASE, MEM_FW_VRAM_BASE + MEM_FW_VRAM_SIZE)` does not lie within `[MEM_VRAM_BASE, MEM_VRAM_BASE + MEM_VRAM_SIZE)` (§11.3), the driver MUST fail device attach (the `BOOT_CAPS` and `MEM`-window checks apply immediately from MMIO before starting the command ring; when `CAP_BOOT_MEM == 0`, `MEM_VRAM_SIZE`, `MEM_FW_VRAM_SIZE`, and `MEM_HOST_LIMIT` are treated as `0`). `MEM_VRAM_SIZE != 0` with `CAP_MMU == 0 && CAP_PROT == 0` is a valid configuration (flat physical mode with local VRAM, §11.2, §11.6) and MUST NOT by itself fail device attach (nor does `MEM_HOST_LIMIT == 0` or `MEM_VRAM_BASE < MEM_HOST_LIMIT` on a non-PCIe SoC, §11.3 rule 2). In the PCIe binding, `CAP_BOOT_MEM == 1 && MEM_VRAM_SIZE != 0` with `MEM_HOST_LIMIT == 0` or `MEM_VRAM_BASE < MEM_HOST_LIMIT` MUST also fail device attach (§11.3 rule 2, §15.2). A driver MAY also fail device attach if `CAP_BOOT_MEM == 1` and any of `MEM_VRAM_BASE`, `MEM_VRAM_SIZE`, `MEM_FW_VRAM_BASE`, `MEM_FW_VRAM_SIZE`, or a non-zero `MEM_HOST_LIMIT` is not a multiple of 4096 (§11.3).

#### 3.2.1 DEVICE_CAPS (Capability Block Word 2) — Architectural Capabilities & Topologies

Detailed execution unit topologies, optional rendering features, and stage extensions are authoritatively queried via structured command `CMD_QUERY_CAPS` (§7.2) into Capability Block Word 2 (`GHCI_CAP_WORD_DEVICE_CAPS`):

| Bits | Name | Meaning |
| :---: | :--- | :--- |
| [0] | CAP_UMA | 1 = Unified Memory Architecture (Shared DRAM), 0 = Discrete VRAM. Authoritative: when 1, MEM window `MEM_VRAM_SIZE` is 0 |
| [1] | CAP_IOMMU | 1 = System / Platform IOMMU translation active for GPU device |
| [2] | CAP_MMU | Mirrors `BOOT_CAPS[1]` (`CAP_MMU`): 1 = MMU present; 0 = no MMU (flat physical addresses) |
| [3] | CAP_INDIRECT_DRAW | 1 = Native MultiDrawIndirect and indirect dispatch supported (`CMD_DRAW_INDIRECT`, `CMD_DISPATCH_INDIRECT`) |
| [4] | CAP_SECONDARY_RING | 1 = Secondary command buffer direct execution supported (`CMD_EXECUTE_COMMANDS`) |
| [5] | CAP_DUAL_SOURCE | 1 = Dual-source color blending supported (`Src1Color` / `Src1Alpha`, mirrored in `EXT_CAP_FEATURE[8]`) |
| [6] | CAP_FP16 | 1 = Packed 16-bit float/integer arithmetic supported |
| [7] | CAP_GSI1 | 1 = Native GSI1 standard shader ISA execution |
| [15:8] | PHYS_LANES | Number of physical execution lanes per Shader Unit |
| [23:16] | NUM_SU | Number of Shader Units present (0 = blit/display only, >=1 = compute/graphics shaders) |
| [24] | CAP_PROT | Mirrors `BOOT_CAPS[2]` (`CAP_PROT`): 1 = Physical-range protection table (`PROT`) hardware present (only when `CAP_MMU == 0` and `MEM_VRAM_SIZE == 0`); 0 = `PROT` hardware absent |
| [25] | CAP_TEX_FFILT | 1 = Floating-point linear texture filtering supported; 0 = UNORM8 bilinear filter only |
| [26] | CAP_ROP_PACK | 1 = Hardware render-target format packing supported for non-blended integer and 32-bit float attachments; 0 = Unsupported |
| [27] | CAP_TASK_SHADER | Reserved (`0` in GHCI 1.0; standalone Task shaders unsupported) |
| [28] | CAP_MESH_SHADER | 1 = Mesh Shader stage supported |
| [29] | CAP_BLT | 1 = Hardware 2D blitter engine present (`CMD_COPY_*`, `CMD_BLIT`, `CMD_FILL_BUFFER`); when 0 on a CPFW device, opcodes `0x40..0x43`, `0x45..0x46` remain executable via slower CP-firmware software emulation (including Session 0 VRAM clear; CP firmware holds the watchdog during long software fills) |
| [30] | CAP_DISP | 1 = Display subsystem present (command-ring driven via opcodes `0x50..0x59`, §13) |
| [31] | CAP_MSAA | 1 = Hardware multisample anti-aliasing (2x/4x) supported |

**Capability Authority and Resolution**:
- Early boot capabilities (MMU walker, physical-range protection table, address width encodings) are read directly from `BOOT_CAPS` (`0x008`).
- Comprehensive device architecture capabilities, unit counts, and execution configurations are queried authoritatively via `CMD_QUERY_CAPS` Word 2 (`DEVICE_CAPS`).
- Capability discovery is authoritative via `CMD_QUERY_CAPS` Word 2 (`DEVICE_CAPS`) and Word 3 (`EXT_CAP_FEATURE`).
- Shader ISA architecture identification: `NATIVE_ISA_ID` is queryable via `CMD_QUERY_CAPS` (Word 6 reports `"GSI1"` = `0x47534931`). Extended architecture parameters reside in the capability block queried via `CMD_QUERY_CAPS`: L2 capacity and associativity are reported in Word 12 (`MEM_CACHE_CFG`).

#### 3.2.2 EXT_CAP_FEATURE (Capability Block Word 3) — Extended Feature & Address Width Descriptor

Extended rendering capabilities, address widths, and pipeline flags are authoritatively queried via structured command `CMD_QUERY_CAPS` (§7.2) into Capability Block Word 3 (`GHCI_CAP_WORD_EXT_CAP_FEATURE`):
- `[3:0] VA_BITS_ENC`: Supported GPU virtual address width offset encoding.
  Only the explicitly defined encodings are valid: `0x0` = 30-bit (1 GiB), `0x2` = 32-bit (4 GiB), `0xA` = 40-bit (1 TiB); all other 4-bit encodings are reserved.
  For valid encodings, $\text{VA\_BITS} = 30 + \text{raw}$.
- `[7:4] PA_BITS_ENC`: Supported Host physical address / IOVA width offset encoding.
  Only the explicitly defined encodings are valid: `0x0` = 40-bit (1 TiB), `0x8` = 48-bit (256 TiB); all other 4-bit encodings are reserved.
  For valid encodings, $\text{PA\_BITS} = 40 + \text{raw}$. (Note: PA refers strictly to physical interconnect / PCIe bus addresses).
- `[8] CAP_DUAL_SOURCE`: Dual-source color blend enabled (hardware mirror of `DEVICE_CAPS[5]`).
- `[9] CAP_COARSE_SCAN`: Coarse tile rasterizer acceleration present (speed only; no result depends on it).
- `[10] CAP_FAST_CLEAR`: Hardware fast clear metadata compression present.
- `[11] CAP_LOGIC_OP`: LogicOp blending active.
- `[12] CAP_EARLY_Z`: Hardware early depth testing and coarse Hi-Z rejection capability present (early rejection is permitted only for pipelines with `PSO.compute_lds_and_flags[20]` `fs_force_early_tests == 1`, §12.11). Early fragment tests themselves do not depend on this bit.
- `[13]`: Reserved (reads 0; hardware cursor presence is reported in `CMD_QUERY_CAPS` Word 23`[18]` `HAS_CURSOR`).
- `[14]`: Reserved (reads 0 in GHCI 1.x).
- `[15] CAP_MRT_BLEND`: Independent per-target color blending supported.
- `[19:16] MAX_MRT`: Maximum simultaneously bound color render targets (1..8).
  `EXT_CAP_FEATURE[19:16]` is the primary authoritative source for the implemented color attachment count (e.g. 8 on the full configuration and 1 on a minimal configuration, matching `EXT_CAP_FMT0[15:12]` and `FMT_LIMITS[3:0]`). Under the GHCI 1.1 Vulkan 1.3 compliance profile (`EXT_CAP_FEATURE2[0] CAP_VK13_PROFILE == 1`), `MAX_MRT` MUST be `>= 4`.
- `[27:20] CAP_LDS_SIZE_KB`: Local Data Share capacity in KiB per Shader Unit (8-bit value, 0..255; large workgroup configurations and the GHCI 1.1 Vulkan 1.3 compliance profile require `>= 16` KiB).
- `[28] CAP_FP16`: Half-precision 16-bit floating-point arithmetic supported (mirror of `DEVICE_CAPS[6]`).
- `[29] CAP_SUBGROUP`: Native extended subgroup shuffle/vote/ballot instructions (`shfl`, `vote.any`, `vote.all`, `ballot`) supported. In GHCI 1.1, `SUBGROUP_BASIC` (`VK_SUBGROUP_FEATURE_BASIC_BIT`, fixed 32-lane warp with operand `102` `lane` and `fence` barrier) is **mandatory** whenever `NUM_SU > 0`, independent of `CAP_SUBGROUP` (§12.1, §12.2, §12.5).
- `[30] CAP_CLIP_POLY`: Dedicated hardware polygon clipper present. When 1, primitives crossing clip boundaries are subdivided into polygons in hardware. When 0, the device has no polygon clipper: a line or triangle that would have to be cut is not drawn at all (§12.13).
- `[31] CAP_BLT_SCALE`: Hardware 2D blitter scaling and unaligned byte window alignment supported. When 1, `CMD_BLIT` supports arbitrary resolution scaling. When 0, hardware blitter supports 1:1 direct rectangular copies and fills only, and scaling blits are delegated to 3D pipeline draw passes.

**EXT_CAP_FEATURE2 (Capability Block Word 18, GHCI 1.1)**:
Exposes the GHCI 1.1 Vulkan 1.3 compliance profile bit and optional Vulkan 1.1–1.3 hardware feature/acceleration flags via `CMD_QUERY_CAPS` Word 18 (`GHCI_CAP_WORD_EXT_CAP_FEATURE2`; bits `[26:0]` read `0` on GHCI 1.0 devices). See §16.1 for how a GHCI 1.1 driver interprets Word 18 when attached to a GHCI 1.0 device (`GHCI_VERSION[15:0] == 0`), and §16.3 for driver/compiler emulation of mandatory Vulkan 1.3 features when hardware acceleration bits read `0`:
- `[0] CAP_VK13_PROFILE`: `1` = Device conforms to the GHCI 1.1 Vulkan 1.3 mandatory compliance profile (§16.2): guarantees `NUM_SU >= 1`, `CAP_GSI1 == 1`, `CAP_BLT == 1`, `CAP_INDIRECT_DRAW == 1`, `CAP_MSAA == 1`, `CAP_ROP_PACK == 1`, `CAP_TEX_FFILT == 1`, `CAP_SRGB == 1`, `CAP_FFILT_FP16 == 1`, `CAP_TU_BILINEAR == 1`, `CAP_BLT_TILE == 1`, `CAP_TEX_ARRAY == 1`, `CAP_TEX_3D == 1`, `CAP_TEX_CUBE == 1`, `CAP_TEX_TRILINEAR == 1`, `CAP_CLIP_POLY == 1` (`EXT_CAP_FEATURE[30]`), `CAP_SEPARATE_DS_LAYOUTS == 1` (`Word 18[7]`), `CAP_MULTIVIEW == 1` (`Word 18[20]`), at least one compressed texture family (`EXT_CAP_FMT0[6:0] == 0x7F` [`CAP_BC == 0x7F`], `CAP_ETC2 != 0`, or `CAP_ASTC != 0`) with `SAMPLED | FILTER_LINEAR`, `VA_BITS >= 32`, `MAX_MRT >= 4`, `CAP_LDS_SIZE_KB >= 16`, `RESIDENT_WARPS / NUM_SU >= 4` (`>= 128` compute invocations), `MAX_MIP_LEVELS >= 13`, `MAX_ARRAY_LAYERS_M1 >= 255`, `MAX_TEX_EXTENT >= 4096`, `MAX_TEX_DEPTH_3D >= 256`, `MAX_FB_LAYERS >= 256`, plus all GHCI 1.1 baseline features (§16.1) and §16.2 mandatory format support.
- `[1] CAP_SYNC2`: `1` = Native 64-bit stage/access mask barrier command `CMD_BARRIER2` (`0x38`, §7.3) supported. When `0`, `0x38` raises `GHCI_FAULT_KIND_KICK_ABSENT` and drivers lower Synchronization2 to `CMD_BARRIER` (`0x31`) per §7.3.
- `[2] CAP_DEPTH_BOUNDS`: `1` = Hardware depth bounds test (`depth_bounds_test_enable = 1` via `CMD_SET_DYNAMIC_STATE` `0x05`) supported. When `0`, setting `depth_bounds_test_enable = 1` raises `GHCI_FAULT_KIND_KICK_ABSENT` (setting `0` is always valid).
- `[3] CAP_DYNAMIC_RENDERING`: `1` = `rp_flags[1]` (`GHCI_RP_FLAG_DYNAMIC_RENDERING`) accepted in `GhciRenderPassDesc` (`0xA7`). When `0`, setting `rp_flags[1] == 1` raises `GHCI_FAULT_KIND_KICK_ABSENT` (Kind 2); execution semantics of `rp_flags[1] == 1` and `rp_flags[1] == 0` are otherwise identical, so drivers always support `VK_KHR_dynamic_rendering` by leaving `rp_flags[1] = 0`. (`rp_flags[1]` is independent of `rp_flags[0]` and `layers`.)
- `[4] CAP_BUFFER_DEVICE_ADDRESS`: `1` = Hardware supports 64-bit `.a64` global memory addressing (`VA_BITS > 32`); GHCI 1.1+ devices MUST report `CAP_BUFFER_DEVICE_ADDRESS == (NUM_SU > 0 && VA_BITS > 32)`. When `0` (`VA_BITS <= 32`), `.a64` raises `GHCI_FAULT_KIND_INVALID_OP` and the compiler dereferences 64-bit `PhysicalStorageBuffer` pointers via 32-bit short-form `lw`/`sw` on the low 32 bits (§12.8). Drivers always expose `bufferDeviceAddress` when `NUM_SU > 0`.
- `[5] CAP_DRAW_INDIRECT_COUNT`: `1` = Indirect draw with GPU count buffer (`CMD_DRAW_INDIRECT` `0x29` 8-dword form `header.flags[1] == 1`) supported; requires `CAP_INDIRECT_DRAW == 1`. Every GHCI 1.1+ device (`GHCI_VERSION[15:0] >= 1`) MUST report `CAP_DRAW_INDIRECT_COUNT == CAP_INDIRECT_DRAW` (§16.1; GHCI 1.0 devices report this bit as `0` while supporting the 8-dword form unconditionally). When `0`, `0x29` with `header.flags[1] == 1` raises `GHCI_FAULT_KIND_KICK_ABSENT` (Kind 2).
- `[6] CAP_MIRROR_CLAMP_TO_EDGE`: `1` = `GhciSamplerDescriptor.address_mode_* == 4` (`MirrorClampToEdge`) supported in Texture Unit. Every GHCI 1.1+ device with `NUM_SU > 0` MUST report `1` (§16.1; GHCI 1.0 devices report this bit as `0` while supporting mode `4` unconditionally). When `0`, `address_mode_* == 4` raises `GHCI_FAULT_KIND_INVALID_OP` (Kind 1).
- `[7] CAP_SEPARATE_DS_LAYOUTS`: `1` = Separate depth and stencil image aspect layouts (`VK_KHR_separate_depth_stencil_layouts`) supported: ROP guarantees at texel/aspect byte granularity that it NEVER writes the depth bytes when `depth_test_enable == 0 || depth_write_enable == 0` *(erratum: ATG1's `rop/atg_rop_dtest.v` suppresses depth writes only when `depth_write_enable == 0`, so drivers targeting ATG1 MUST clear `depth_write_enable` whenever `depth_test_enable == 0`)*, and NEVER writes the stencil byte when `stencil_test_enable == 0` or `stencil_write_mask == 0`, permitting concurrent read-only TU sampling of the disabled aspect. GHCI 1.0's `GhciTextureDescriptor.flags[2]` (`STENCIL_ASPECT`) and `0x45`/`0x46` aspect selectors remain valid regardless of this bit; every GHCI 1.1+ device with `NUM_SU > 0` MUST report `1` (§16.1).
- `[8] CAP_SHADER_TERMINATE_INVOCATION`: `1` = `VK_KHR_shader_terminate_invocation` supported (GSI1 `kill` + `EXEC` mask termination). Every GHCI 1.1 device with `NUM_SU > 0` MUST report `1` (base `kill` is mandatory in `NUM_SU > 0`, §12.2).
- `[9] CAP_SHADER_DEMOTE_HELPER`: `1` = `VK_EXT_shader_demote_to_helper_invocation` supported (GSI1 `kill` retains helper-lane derivative participation per §12.2). Every GHCI 1.1 device with `NUM_SU > 0` MUST report `1` (base `kill` is mandatory in `NUM_SU > 0`, §12.2).
- `[10] CAP_STORAGE_16BIT`: `1` = `VK_KHR_16bit_storage` supported (16-bit global/LDS load/store `lh`/`lhu`/`sh`/`ldsh`/`ldshu`/`stsh`, §12.5, §12.8). When `0`, 16-bit storage instructions raise `GHCI_FAULT_KIND_INVALID_OP`.
- `[11] CAP_STORAGE_8BIT`: `1` = `VK_KHR_8bit_storage` supported (8-bit global/LDS load/store `lb`/`lbu`/`sb`/`ldsb`/`ldsbu`/`stsb`, §12.5, §12.8). When `0`, 8-bit storage instructions raise `GHCI_FAULT_KIND_INVALID_OP`.
- `[12] CAP_SHADER_INT8`: `1` = `shaderInt8` supported (packed 4x8-bit arithmetic/min/max/cmp/pack/extend ops in `custom-2`, §12.5). When `0`, int8 packed/extend ops raise `GHCI_FAULT_KIND_INVALID_OP`.
- `[13] CAP_SHADER_INT64_ATOMIC`: `1` = `VK_KHR_shader_atomic_int64` supported (64-bit global/LDS atomics `atom64.<op>`/`atoms64.<op>`/`atom64.<op>.a64` via `custom-0` `funct3 = 2..3` with `fmt = 01`, §12.5, §12.8). When `0`, `fmt = 01` atomics raise `GHCI_FAULT_KIND_INVALID_OP`.
- `[14] CAP_SHADER_INT_DOT_PRODUCT`: `1` = `VK_KHR_shader_integer_dot_product` supported (4x8-bit and 2x16-bit integer dot-product-accumulate `sdot4`/`udot4`/`sudot4`/`sdot2`/`udot2`/`sudot2` via `custom-2` `funct3 = 3` `fmt = 01`, §12.5). When `0`, `fmt = 01` dot-product ops raise `GHCI_FAULT_KIND_INVALID_OP` and the compiler lowers integer dot products to scalar `mul`/`add` sequences.
- `[15] CAP_ASTC_HDR`: `1` = `VK_EXT_texture_compression_astc_hdr` supported (ASTC HDR `SFLOAT_BLK` `GhciFormat` IDs `0xC0..0xCD`, §8.5.1); requires `EXT_CAP_FMT0[8]` (`CAP_ASTC == 1`). When `0`, `0xC0..0xCD` report `FMT[id] == 0` and raise `GHCI_FAULT_KIND_INVALID_OP`.
- `[16] CAP_SAMPLER_MINMAX`: `1` = `VK_EXT_sampler_filter_minmax` supported (`GhciSamplerDescriptor.flags[2:1]` `reduction_mode` `1=MIN, 2=MAX` and `FMT2` `[34]`/`[46]`, §8.3, §3.2.5). When `0`, `FMT2` `[34]`/`[46]` read `0` and `reduction_mode != 0` raises `GHCI_FAULT_KIND_INVALID_OP`.
- `[17] CAP_SAMPLER_YCBCR`: `1` = `VK_KHR_sampler_ycbcr_conversion` supported (Y'CbCr formats `0xD0..0xD5`, `GhciYcbcrConversionDesc` table via `CMD_SET_DYNAMIC_STATE` `0x17`, `GhciSamplerDescriptor.flags[7:3]`, and `FMT2` `[38..41]`/`[50..53]`, §7.3, §8.3, §8.5.1). When `0`, `FMT2` `[38..41]`/`[50..53]` read `0`, `state_id = 0x17` raises `GHCI_FAULT_KIND_KICK_ABSENT`, and `ycbcr_enable == 1` or Y'CbCr formats raise `GHCI_FAULT_KIND_INVALID_OP`.
- `[18] CAP_INLINE_UNIFORM_BLOCK`: `1` = Hardware `VK_EXT_inline_uniform_block` supported (`CMD_LOAD_CONST` `flags[0]` up to 64 dwords / 256B into the constant bank, §7.3, and `GhciBufferDescriptor.flags[2]` `INLINE_CONST` software/compiler ABI, §8.3). When `0`, `CMD_LOAD_CONST` `flags[0] == 1` raises `GHCI_FAULT_KIND_KICK_ABSENT` and drivers back inline uniform blocks with ordinary UBO memory.
- `[19] CAP_ZERO_INIT_WORKGROUP_MEM`: `1` = Hardware deterministically zero-initializes compute workgroup LDS prior to workgroup launch (`VK_KHR_zero_initialize_workgroup_memory`); `0` = initial LDS contents within a session are undefined per §12.8 and the compiler emits a `sts zero` prologue loop + `bar` when zero-initialization is requested.
- `[20] CAP_MULTIVIEW`: `1` = `VK_KHR_multiview` supported (`GhciRenderPassDescExt.view_mask` up to 32 views and GSI1 operand `126` `view_idx`, §8.4, §12.3; requires `MAX_FB_LAYERS >= 6`). Mandatory `1` when `CAP_VK13_PROFILE == 1`. When `0`, non-zero `view_mask` raises `GHCI_FAULT_KIND_KICK_ABSENT`.
- `[21] CAP_PROTECTED_MEMORY`: `1` = `protectedMemory` supported (`CMD_SESSION_OPEN` `flags[0] PROTECTED`, `CMD_VM_MAP` `flags[5] PROTECTED`, and unidirectional MMU/`PROT` isolation, §7.3, §11.6; requires `CAP_MMU == 1 || CAP_PROT == 1`). When `0`, `CMD_SESSION_OPEN` `flags[0] == 1` and `CMD_VM_MAP` `flags[5] == 1` raise `GHCI_FAULT_KIND_KICK_ABSENT`.
- `[22] CAP_VULKAN_MEMORY_MODEL`: `1` = `VK_KHR_vulkan_memory_model` hardware-accelerated (`fence` scope/availability/visibility encodings `imm[7:3]` and `.acq`/`.rel`/`.acq_rel` modifiers on `LOAD`/`STORE`/`atom`/`lds`/`sts`, §12.5, §12.8). When `0`, non-zero memory model encodings raise `GHCI_FAULT_KIND_INVALID_OP` and the compiler lowers Vulkan Memory Model barriers/atomics using base `fence 1|2`/`fence 4` + `wait` + `atom*` (§16.3).
- `[23] CAP_SUBGROUP_SIZE_CONTROL`: `1` = `VK_EXT_subgroup_size_control` supported with fixed subgroup size `32` (`minSubgroupSize = maxSubgroupSize = 32`, `maxComputeWorkgroupSubgroups = min(8, floor(RESIDENT_WARPS / NUM_SU))`). Every GHCI 1.1 device with `NUM_SU > 0` MUST report `1`.
- `[24] CAP_DISP_PROTECTED`: `1` = Display Controller may scan out `PROTECTED` physical pages (`CMD_FLIP` / cursor plane, §13.2); `CAP_DISP_PROTECTED == 1` requires `CAP_DISP == 1` and `CAP_PROTECTED_MEMORY == 1`. When `0`, `CMD_FLIP` targeting a `PROTECTED` page is cancelled (`GhciFlipRecord.value[31] = 1`), emits a single `DISP_ERROR` (`5` `GHCI_DISP_ERR_PROTECTED_SCANOUT`) event, and other scanout/cursor reads of `PROTECTED` pages output black (§13.2).
- `[25] CAP_FILL_MODE_NON_SOLID`: `1` = `fillModeNonSolid` supported: a graphics pipeline may set `GhciPipelineState.raster_state[4:3]` to `LINE` or `POINT` (§8.2). When `0`, a graphics pipeline with `LINE` or `POINT` raises `GHCI_FAULT_KIND_INVALID_OP` at `CMD_BIND_PIPELINE`.
- `[26] CAP_LOAD_EXEC`: `1` = the loads and the fetch that fragment helper lanes and killed lanes make too, `lw.x`, `ld.64.x` and `texf.x`, are supported (§12.5, §12.8, §12.9). When `0`, their encodings raise `GHCI_FAULT_KIND_INVALID_OP`. Every GHCI 1.1 device with `NUM_SU > 0` MUST report `1`. A driver still checks the bit, because early GHCI 1.1 devices report `0`; there a program has only `lw`, `ld.64` and `texf`, which every lane in `EXEC` executes like a live lane (§12.8, §12.9).
- `[27] CAP_LOAD_CONST_BUFFER` (requires `NUM_SU > 0`): `1` = `CMD_LOAD_CONST_BUFFER` (`0x39`, §7.3) supported: the constant bank is loaded from GPU memory by address and count. When `0`, opcode `0x39` raises `GHCI_FAULT_KIND_INVALID_OP` like the other reserved opcodes, and drivers use `CMD_LOAD_CONST`.
- `[28] CAP_CONST_BASE` (requires `NUM_SU > 0`): `1` = every draw and dispatch command takes a constant base in `header.flags[15:8]`, and the relative form of `lwc` (`sub = 1`) is present (§8.4, §12.8). When `0`, `header.flags[15:8]` of those commands and `sub` of `lwc` are reserved and MUST be `0` (else `GHCI_FAULT_KIND_INVALID_OP`).
- `[29] CAP_DISP_UNDERLAY` (requires `CAP_DISP == 1`): `1` = a video underlay below Plane 0 is present, and `CMD_DISP_COMMIT` (`0x58`) and `CMD_DISP_QUERY_PLANES` (`0x59`) are supported (§7.3, §13.4). When `0`, opcodes `0x58` and `0x59` raise `GHCI_FAULT_KIND_INVALID_OP` like the other reserved opcodes.
- `[30] CAP_DISP_CURSOR_MONO` (requires `CAP_DISP == 1` and `HAS_CURSOR == 0`): `1` = Plane 1 is a 64x64 cursor of 2 bits per pixel (§13.5): `CMD_FLIP` with `PLANE_CURSOR == 1` takes `scanout_format == 1`, and `CMD_DISP_SET_CURSOR` is supported. When `0`, `scanout_format == 1` on Plane 1 raises `GHCI_FAULT_KIND_INVALID_OP`.
- `[31] CAP_FS_INPUT_SKIP` (requires `NUM_SU > 0`): `1` = a graphics pipeline may set `GhciPipelineState.compute_lds_and_flags[24:21]` (§8.2), which name the fragment input registers that its fragment program does not read, so that the device need not write them. When `0`, these bits are reserved.

**EXT_CAP_FMT0 (Capability Block Word 4)**:
Provides summary hardware texture and blitter capability flags via `CMD_QUERY_CAPS` (Word 4):
- `[6:0]`: `CAP_BC[1..7]` — Hardware BC1 through BC7 texture compression decoders present.
- `[7]`: `CAP_ETC2` — Hardware ETC2 / EAC texture compression decoders present.
- `[8]`: `CAP_ASTC` — Hardware ASTC LDR texture compression decoders present (`GhciFormat` IDs `0xA0..0xBB`, §8.5.1; `0` on GHCI 1.0 devices). When `0`, `0xA0..0xBB` report `FMT[id] == 0` and raise `GHCI_FAULT_KIND_INVALID_OP`.
- `[9]`: `CAP_SRGB` — Hardware sRGB format support and IEC 61966-2-1 transfer function decode/encode present.
- `[10]`: `CAP_FFILT_FP16` — Floating-point linear texture filtering for FP16 formats (`CAP_TEX_FFILT`).
- `[11]`: `CAP_FFILT_FP32` — Floating-point linear texture filtering for FP32 formats.
- `[15:12]`: `MAX_COLOR_ATTACHMENTS` — Hardware color attachment count limit (the implemented count, mirroring `EXT_CAP_FEATURE[19:16]`).
- `[16]`: `CAP_TU_BILINEAR` — Hardware bilinear texture filtering supported for normalized texture formats. When 1, bilinear filtering is enabled. When 0, texture sampling is restricted to nearest-neighbor (point) filtering.
- `[17]`: `CAP_BLT_BLEND` — 32-bit color blend-over acceleration supported in blitter. When 0, blitter performs opaque fills and copies only; blending operations are dispatched to shaders or ROP.
- `[18]`: `CAP_BLT_TILE` — Hardware optimal tiled layout conversion supported (`CMD_COPY_BUFFER_TO_IMAGE` / `CMD_COPY_IMAGE_TO_BUFFER`). When 0, blitter operates on linear memory layouts only; optimal tiling conversions are handled by shaders.
- `[19]`: `CAP_TEX_ARRAY` — 1D and 2D arrayed texture sampling supported (`ARRAY == 1`, `depth >= 1`).
- `[20]`: `CAP_TEX_3D` — 3D volumetric texture sampling supported (`dimension = 2`).
- `[21]`: `CAP_TEX_CUBE` — Cubemap texture sampling and seamless cube face edge filtering supported.
- `[22]`: `CAP_TEX_TRILINEAR` — Hardware trilinear mipmap filtering supported across LOD levels.
- `[31:23]`: Reserved (reads 0 in GHCI 1.x).

#### 3.2.3 Clocks, Timestamps and PCI Identification

- **Core Clock Frequency Discovery**:
  Exposed via `CMD_QUERY_CAPS` Capability Block Word 7 (`GCLK_HZ`) as an integer in Hertz (core cycle period is `1e9 / GCLK_HZ` ns; informative, not the unit of `TIMESTAMP`).
- **Timestamp Period Calculation**:
  $$\text{timestamp\_period\_ns} = \frac{1\,000\,000\,000}{\text{TIMESTAMP\_HZ}} \quad (\text{ns})$$
  where `TIMESTAMP_HZ` is reported in Capability Block Word 30 (`GHCI_CAP_WORD_TIMESTAMP_HZ`). `TIMESTAMP` ticks independently of `GCLK_HZ` DVFS/gating (§14).
- **Vendor & Device Identification**:
  - `VENDOR_ID`, `DEVICE_ID`, `SUBSYSTEM`, and `DEVICE_VERSION` are queried via `CMD_QUERY_CAPS` Capability Block Words 8–11 (`GHCI_CAP_WORD_VENDOR_ID` through `GHCI_CAP_WORD_DEVICE_VERSION`).

#### 3.2.4 Pipeline Stages & Limits Discovery (CMD_QUERY_CAPS Block Words 19 & 20)

In GHCI 1.x, pipeline stage capabilities and physical limits are queried authoritatively via structured command `CMD_QUERY_CAPS` rather than consuming scarce MMIO address space. The driver accesses:

1. **Word 19: `GHCI_CAP_WORD_SHADER_STAGES`**:
   - `[0]`: `CAP_TASK_SHADER` — Reserved (`0` in GHCI 1.x; mirrors `DEVICE_CAPS[27]`).
   - `[1]`: `CAP_MESH_SHADER` — 1 = Mesh Shader stage supported (mirrors `DEVICE_CAPS[28]`).
   - `[2]`: `CAP_GEOMETRY_SHADER` — 1 = Geometry Shader stage supported. Requires `CAP_LDS_SIZE_KB >= 16`.
   - `[3]`: `CAP_TESSELLATION` — 1 = Tessellation stages (TCS/TES) supported. Requires `CAP_LDS_SIZE_KB >= 16`.
   - `[4]`: `CAP_STREAM_OUT` — 1 = Geometry stream output / transform feedback supported.
   - `[31:5]`: Reserved (reads 0).

2. **Word 20: `GHCI_CAP_WORD_STAGE_LIMITS`**:
   Reports hardware configuration parameters for geometry and tessellation stage limits. Implementations with `CAP_LDS_SIZE_KB >= 16` satisfy all architectural stage bounds:
   - `[8:0]`: Max geometry output vertices per GS invocation (implementation parameter, e.g. `256`).
   - `[14:9]`: Max geometry shader invocations per primitive (implementation parameter, e.g. `32`).
   - `[20:15]`: Max tessellation patch control points for TCS/TES (implementation parameter, e.g. `32`).
   - `[27:21]`: Max tessellation generation factor level (implementation parameter, e.g. `64`).
   - `[31:28]`: Reserved (reads 0).

   > [!NOTE]
   > **LDS Capacity & Stage Limits Architecture**:
   > Per GHCI geometry stage invariants, maximum geometry output components per vertex is `64`, while maximum total geometry output components per invocation is `1024` ($1024 \times 4\text{ B} = 4\text{ KiB}$).
   > To support concurrent multi-warp execution, `CAP_GEOMETRY_SHADER` and `CAP_TESSELLATION` strictly require an on-chip LDS capacity of at least 16 KiB (`CAP_LDS_SIZE_KB >= 16`). In constrained configurations where `CAP_LDS_SIZE_KB < 16`, both capability bits MUST report 0.
   > For workloads generating primitive streams exceeding local LDS burst buffers, the driver configures an off-chip spill ring buffer in GPU virtual address space via `GhciPipelineStateExt` dw41-44 (`geom_spill_va`, `geom_spill_size_bytes`, `geom_spill_stride_bytes`). The hardware LDS Burst DMA export pipeline autonomously spills emitted primitives to this ring buffer in LLC/DRAM.
   > Additional architectural stage invariants guaranteed when these capabilities are reported: geometry input/output components per vertex = `64`, tessellation per-vertex input/output components = `64`, tessellation per-patch output components = `128`, and tessellation evaluation input components = `64`.

#### 3.2.5 Capability Block Layout (`CMD_QUERY_CAPS`, `CAP_DWORDS` Dwords)

`CMD_QUERY_CAPS` (§7.3) writes up to `CAP_DWORDS` little-endian 32-bit dwords (`4 * CAP_DWORDS` bytes) to host physical memory. In GHCI 1.0 (`BLOCK_INFO[15:0] == 1`), `FMT2_FIRST_REG == 0` and `CAP_DWORDS = 32 + FMT_COUNT`. In GHCI 1.1 (`BLOCK_INFO[15:0] >= 2`), `FMT2_FIRST_REG = 32 + ((FMT_COUNT + 1) & ~1)` (non-zero in Word 15`[31:16]`), appending the 64-bit `FMT2` table (`2` dwords per format) so `CAP_DWORDS = FMT2_FIRST_REG + 2 * FMT_COUNT` (§16.1).

**Mirrored Capability Fields Authority Rule**: Where a capability bit or limit appears in multiple capability words (e.g., `CAP_DUAL_SOURCE`, `CAP_FP16`, `CAP_PROT`, `MAX_MRT` / `MAX_COLOR_ATTACHMENTS`), the device MUST report identical values in all copies; drivers read the first-listed (lowest-word-index) copy as authoritative (`EXT_CAP_FEATURE[19:16]` for `MAX_MRT`).

| Dword (`Word`) | Symbol (`ghci_regs.h` / `ghci_cmd.h`) | Field / Format Definition |
| :---: | :--- | :--- |
| `0` | `GHCI_CAP_WORD_BLOCK_ID` | Magic FourCC `"GCAP"` (`0x50414347`) |
| `1` | `GHCI_CAP_WORD_BLOCK_INFO` | `[15:0]` Block format version (`>= 2` in GHCI 1.1; `1` in GHCI 1.0); `[31:16]` Total dwords in block (`CAP_DWORDS`) |
| `2` | `GHCI_CAP_WORD_DEVICE_CAPS` | Architectural capabilities bitmap (§3.2.1) |
| `3` | `GHCI_CAP_WORD_EXT_CAP_FEATURE` | Extended features & address width encodings (§3.2.2) |
| `4` | `GHCI_CAP_WORD_EXT_CAP_FMT0` | Format & filter summary bitmap (§3.2.2) |
| `5` | `GHCI_CAP_WORD_RESIDENT_WARPS` | `[15:0]` Total resident warp capacity across SUs; `[23:16]` registers/thread; `[31:24]` `PC_BITS` (log2 max shader program length in 64-bit instructions; `0` means effective `PC_BITS = 16` = 65,536 instructions; raw MUST be `0` or `>= 16` on every device) |
| `6` | `GHCI_CAP_WORD_NATIVE_ISA_ID` | FourCC `"GSI1"` (`0x47534931`), or `0` if `NUM_SU == 0` |
| `7` | `GHCI_CAP_WORD_GCLK_HZ` | Core clock frequency in Hz |
| `8` | `GHCI_CAP_WORD_VENDOR_ID` | `[15:0]` Vendor ID; `[31:16]` 0 |
| `9` | `GHCI_CAP_WORD_DEVICE_ID` | `[15:0]` Device ID; `[31:16]` 0 |
| `10` | `GHCI_CAP_WORD_SUBSYSTEM` | `[15:0]` Subsystem Vendor ID; `[31:16]` Subsystem Device ID |
| `11` | `GHCI_CAP_WORD_DEVICE_VERSION` | Device revision / implementation version integer |
| `12` | `GHCI_CAP_WORD_MEM_CACHE_CFG` | `[15:0]` L2 KiB; `[23:16]` L2 ways; `[27:24]` Tex L1 KiB; `[31:28]` VF cache lines (§11.5.1) |
| `13` | `GHCI_CAP_WORD_PROT_CAPS` | `[7:0]` protection slots (`<= 64`); `[15:8]` granule log2 (e.g. 12 = 4 KiB); `[31:16]` max grants; `0` if `CAP_PROT == 0` |
| `14` | `GHCI_CAP_WORD_SESSION_LIMITS` | `[15:0]` `MAX_SESSIONS`: maximum number of concurrently open client sessions (`0` when `CAP_MMU == 0 && CAP_PROT == 0`); `[31:16]` reserved (`0`) |
| `15` | `GHCI_CAP_WORD_FMT_LIMITS` | `[3:0]` `MAX_COLOR_ATTACHMENTS` (`1..8`; `>= 4` when `CAP_VK13_PROFILE == 1`); `[7:4]` `MAX_VIEWPORTS_M1` (`MAX_VIEWPORTS = raw + 1`, range `1..16`; `0` in GHCI 1.0 -> `1`); `[15:8]` reserved (`0`); `[31:16]` `FMT2_FIRST_REG` (even dword index of 64-bit `FMT2` table; `0` in GHCI 1.0) |
| `16` | `GHCI_CAP_WORD_FMT_FIRST_REG` | Starting dword index of GHCI 1.0 32-bit per-format feature table (`32`, matching `GHCI_CAP_WORD_FMT_BASE`) |
| `17` | `GHCI_CAP_WORD_FMT_COUNT` | `FMT_COUNT`: `>= 1` + the highest reported `GhciFormat` ID (`0xFF` `GHCI_FMT_INVALID` is never reported); entries for unassigned/reserved IDs (`0x9A..0x9F`, `0xBC..0xBF`, `0xCE..0xCF`, `0xD6..0xDF`) read `0`. An implementation reporting the standard GHCI 1.0 range reports `160` (`0x00..0x9F`). Minimum invariants when optional format features are enabled: `FMT_COUNT >= 188` (`0xBC`) when `CAP_ASTC == 1`, `>= 206` (`0xCE`) when `CAP_ASTC_HDR == 1`, and `>= 214` (`0xD6`) when `CAP_SAMPLER_YCBCR == 1`. |
| `18` | `GHCI_CAP_WORD_EXT_CAP_FEATURE2` | GHCI 1.1 Vulkan 1.3 profile & optional feature bitmap (§3.2.2); bits `[26:0]` read `0` in GHCI 1.0 |
| `19` | `GHCI_CAP_WORD_SHADER_STAGES` | Extended shader stage bitmap (§3.2.4); `0` if unsupported |
| `20` | `GHCI_CAP_WORD_STAGE_LIMITS` | Packed geometry & tessellation hardware limits (§3.2.4); `0` if unsupported |
| `21` | `GHCI_CAP_WORD_DISP_PCLK_MIN_KHZ` | Minimum supported pixel clock in kHz (`0` if `ARBITRARY_PCLK == 0`) |
| `22` | `GHCI_CAP_WORD_DISP_PCLK_MAX_KHZ` | Maximum supported pixel clock in kHz (`0` if `ARBITRARY_PCLK == 0`) |
| `23` | `GHCI_CAP_WORD_DISP_PCLK_INFO` | `[15:0]` max pixel clock tolerance (ppm); `[16]` `ARBITRARY_PCLK`; `[17]` `TMDS_SCRAMBLE` (`1` if hardware supports HDMI 2.0 scrambling for pixel clocks `> 340000` kHz); `[18]` `HAS_CURSOR` (BGRA8 cursor; a device with `CAP_DISP_CURSOR_MONO == 1` reports `0`); `[19]` `HAS_SENSE`; `[20]` `HAS_I2C`; `[23:21]` `DISPLAY_COUNT` (`1..7` if `CAP_DISP==1`); `[31:24]` `FIXED_MODE_COUNT` (`>= 1` if `ARBITRARY_PCLK == 0`) |
| `24` | `GHCI_CAP_WORD_DISP_LIMITS_H` | `[15:0]` `max_hactive`, `[31:16]` `max_htotal` (pixels) |
| `25` | `GHCI_CAP_WORD_DISP_LIMITS_V` | `[15:0]` `max_vactive`, `[31:16]` `max_vtotal` (lines) |
| `26` | `GHCI_CAP_WORD_DESC_LIMITS` | Descriptor limits: `[7:0]` `MAX_DESCRIPTOR_SETS` (`8`), `[15:8]` `DESC_CACHE_ENTRIES` (informational, e.g. `32`), `[19:16]` `INDEX_BITS` (`13`), `[20]` `CAP_NON_UNIFORM_TEX_IDX` (optional in GHCI 1.1: `1` = dynamically non-uniform `.idx` descriptor indexing across `EXEC` lanes supported, §12.9; `0` in GHCI 1.0), `[25:21]` `CONST_BANK_LOG2` (the constant bank holds `CONST_BANK_DWORDS = 2^CONST_BANK_LOG2` words, `9..13`; `0` = 512 words, as on every device before this field; `11` = 2048 words), `[31:26]` reserved (`0`) |
| `27` | `GHCI_CAP_WORD_TEX_LIMITS` | Texture & mip limits: `[3:0]` `MAX_MIP_LEVELS` (`1..15`, authoritative single field; `MAX_MIP_LEVELS == 1` indicates non-mipmapped hardware where `mip_levels` is restricted to `1` and image dimensions are governed directly by `MAX_TEX_EXTENT` / `MAX_TEX_DEPTH_3D` rather than `2^(MAX_MIP_LEVELS - 1)`; on a device with `GHCI_VERSION[15:0] >= 1`, `MAX_TEX_EXTENT > 0`, and `MAX_MIP_LEVELS > 1`, `MAX_MIP_LEVELS` MUST be `>= floor(log2(max(MAX_TEX_EXTENT, MAX_TEX_DEPTH_3D))) + 1` [`CAP_VK13_PROFILE` requires `MAX_MIP_LEVELS >= 13`]; when `MAX_TEX_EXTENT == 0`, `MAX_MIP_LEVELS` is `1`; on a GHCI 1.0 device with `MAX_MIP_LEVELS > 1`, the driver limits image dimensions to `2^(MAX_MIP_LEVELS - 1)`), `[15:4]` `MAX_ARRAY_LAYERS_M1` (e.g. `2047` -> `2048` layers), `[31:16]` `MAX_TEX_EXTENT` (max 1D/2D/Cube width/height, also limits `GhciRenderPassDesc.width/height` and viewport extent) |
| `28` | `GHCI_CAP_WORD_DISP_MIN_H_BLANK` | `[7:0]` `min_hfp`, `[15:8]` `min_hsync`, `[23:16]` `min_hbp`, `[31:24]` `0` |
| `29` | `GHCI_CAP_WORD_DISP_MIN_V_BLANK` | `[7:0]` `min_vfp`, `[15:8]` `min_vsync`, `[23:16]` `min_vbp`, `[31:24]` `0` |
| `30` | `GHCI_CAP_WORD_TIMESTAMP_HZ` | Constant-rate 64-bit `TIMESTAMP` counter frequency in Hz (independent of `GCLK_HZ` DVFS/gating) |
| `31` | `GHCI_CAP_WORD_TEX_LIMITS_3D` | `[15:0]` `MAX_TEX_DEPTH_3D` (`0` if `TEX_3D == 0` or `NUM_SU == 0`), `[27:16]` `MAX_FB_LAYERS_M1` (`MAX_FB_LAYERS = raw + 1`, range `1..4096`; `0` in GHCI 1.0 -> `1`; MUST be `>= 255` [256 layers] and `<= MAX_ARRAY_LAYERS_M1` when `CAP_VK13_PROFILE == 1`), `[31:28]` reserved (`0`) |
| `32 .. 32 + FMT_COUNT - 1` | `GHCI_CAP_WORD_FMT_BASE + id` | 1 dword per `GhciFormat` ID `0 <= id < FMT_COUNT` (`FMT[id]` 32-bit packed layout below; backward-compatible with GHCI 1.0) |
| `FMT2_FIRST_REG .. FMT2_FIRST_REG + 2*FMT_COUNT - 1` | `FMT2[id]` (`lo`, `hi`) | *(GHCI 1.1, `BLOCK_INFO[15:0] >= 2`)* 2 dwords (little-endian 64-bit `VkFormatFeatureFlags2`-equivalent) per `GhciFormat` ID `0 <= id < FMT_COUNT`; padding dword at `32 + FMT_COUNT` (when `FMT_COUNT` is odd) reads `0` |

*(Examples for GHCI 1.1 `BLOCK_INFO[15:0] == 2`: an implementation reporting the standard range `0x00..0x9F` reports `FMT_COUNT = 160`, `FMT2_FIRST_REG = 192`, `CAP_DWORDS = 192 + 320 = 512` (`2048` bytes, exact 64B multiple); an implementation also reporting vendor-defined formats `0xE0..0xFE` reports `FMT_COUNT = 255`, padding word `287 = 0`, `FMT2_FIRST_REG = 288`, `CAP_DWORDS = 288 + 510 = 798` (`3192` bytes; host allocates at least `roundup(4 * CAP_DWORDS, 64) = 3200` bytes). A GHCI 1.0 driver ignores words past `32 + FMT_COUNT - 1` and operates unchanged.)*

Each GHCI 1.0/1.1 32-bit per-format entry (`Word 32 + id`, 1 dword per `GhciFormat`) uses the following packed bitfield layout, where each bit is defined by the hardware unit capability it guarantees:
- `[8:0]` **OPTIMAL** tiling feature bits (`[0]` `SAMPLED`, `[1]` `FILTER_LINEAR`, `[2]` `COLOR_ATTACHMENT`, `[3]` `BLEND`, `[4]` `DEPTH_STENCIL`, `[5]` `STORAGE_IMAGE_ATOMIC`, `[6]` `BLIT_SRC`, `[7]` `BLIT_DST`, `[8]` `STORAGE_IMAGE`):
  - `SAMPLED` (`[0]`): Texture Unit (`TU`) can sample/read this format via `texl`/`texb`/`texf`/`texg`.
  - `FILTER_LINEAR` (`[1]`): `TU` supports hardware linear filtering for this format (governed by `CAP_TU_BILINEAR` for normalized formats and `CAP_TEX_FFILT` for floating-point formats).
  - `COLOR_ATTACHMENT` (`[2]`): `ROP` supports rendering to and clearing this format as a color attachment.
  - `BLEND` (`[3]`): `ROP` supports color blending on this format.
  - `DEPTH_STENCIL` (`[4]`): `ROP` supports this format as a depth/stencil attachment.
  - `STORAGE_IMAGE_ATOMIC` (`[5]`): `SU` supports coherent 32-bit atomic operations (`atom`/`atom.a64`) on storage images of this format (`R32_UINT`, `R32_SINT`; active in GHCI 1.1, `0` in GHCI 1.0). Must be paired with `LINEAR.STORAGE_IMAGE_ATOMIC == 1` per the `LINEAR >= OPTIMAL` rule below (Vulkan `VK_IMAGE_TILING_OPTIMAL` storage images are backed in GHCI linear layout `TILED == 0` so `SU` accesses texels directly via flat GPU VA while preserving full `TU`/`ROP`/`BLT` parity).
  - `BLIT_SRC` (`[6]`): Format-converting `CMD_BLIT` (executed by the `BLT` unit) can read this format as a source surface. `0` when `CAP_BLT == 0`. (Shader-based blits are governed by `SAMPLED` and `COLOR_ATTACHMENT`, not by this bit.)
  - `BLIT_DST` (`[7]`): Format-converting `CMD_BLIT` (executed by the `BLT` unit) can write this format as a destination surface. `0` when `CAP_BLT == 0`.
  - **Raw `COPY` Capability (`CMD_COPY_IMAGE`, `CMD_COPY_BUFFER_TO_IMAGE`, `CMD_COPY_IMAGE_TO_BUFFER`)**: Raw element/block copies (1, 2, 4, 8, 12, or 16 bytes per texel or `bw × bh` block, including depth/stencil and `_BLK` formats) are NOT gated by `BLIT_SRC`/`BLIT_DST`; they are supported whenever `CAP_BLT == 1` and the format supports at least one feature in the target layout (`OPTIMAL` `[8:0] != 0` or `LINEAR` `[17:9] != 0`, reflected explicitly by `FMT2` `TRANSFER_SRC`/`TRANSFER_DST` bits in GHCI 1.1).
  - `STORAGE_IMAGE` (`[8]`): `SU` can read/write individual texels on Vulkan `OPTIMAL` storage images of this format (active in GHCI 1.1; `0` in GHCI 1.0; mandatory for Vulkan 1.3 storage image formats when `CAP_VK13_PROFILE == 1`, §8.5.1). Defined exclusively for formats whose element size is `4`, `8`, or `16` bytes (excluding 12-byte `R32G32B32_*`). Because GSI1 `SU` accesses storage images via flat GPU VA (`lw`/`sw`/`ld.64`/`sd.64`/`atom`/`atom.a64`) while `TILED == 1` physical layout is opaque (§8.5.2), any format setting `OPTIMAL.STORAGE_IMAGE == 1` MUST also set `LINEAR.STORAGE_IMAGE == 1` and obey `LINEAR >= OPTIMAL` across all bits `[8:0]`; drivers back `VK_IMAGE_TILING_OPTIMAL` storage images in GHCI linear layout (`TILED == 0`) with full `TU`/`ROP`/`BLT` feature parity.
- `[17:9]` **LINEAR** tiling feature bits (same bit assignments `[0..8]` shifted left by `9`, including `[14]` `STORAGE_IMAGE_ATOMIC` and `[17]` `STORAGE_IMAGE`):
  - `LINEAR.STORAGE_IMAGE` (`[17]`) is defined exclusively for formats whose element size is `4`, `8`, or `16` bytes (excluding 12-byte `R32G32B32_*`), so `SU` loads/stores never race on adjacent texels within a 32-bit word. `LINEAR.STORAGE_IMAGE_ATOMIC` (`[14]`) is `1` when hardware 32-bit `atom`/`atom.a64` operates coherently on the 4-byte integer element (`R32_UINT`, `R32_SINT`).
  - **`LINEAR >= OPTIMAL` Rule (Normative)**: `OPTIMAL` bits describe what the driver MAY advertise for `VK_IMAGE_TILING_OPTIMAL`. Render-pass attachments, resolve targets, storage images, and scanout sources are always laid out linearly (`TILED == 0`, §8.4). Therefore, for **every** format `id`, every feature bit in `LINEAR` (`[17:9]`) MUST be greater than or equal to the corresponding bit in `OPTIMAL` (`[8:0]`), i.e. `(FMT[id] & 0x1FF) & ~((FMT[id] >> 9) & 0x1FF) == 0`, AND every extended feature bit in `FMT2` `LINEAR` (`[55:44]`) MUST be greater than or equal to the corresponding bit in `FMT2` `OPTIMAL` (`[43:32]`), i.e. `((FMT2[id] >> 32) & 0xFFF) & ~((FMT2[id] >> 44) & 0xFFF) == 0`. This guarantees that drivers can back Vulkan `VK_IMAGE_TILING_OPTIMAL` attachments and storage images in GHCI linear layout (`TILED == 0`) with zero loss of sampling, filtering, attachment, blending, blit, or atomic capability.
- `[21:18]` **BUFFER** feature bits:
  - `UNIFORM_TEXEL_BUFFER` (`[18]`): `TU` supports typed uniform texel buffer reads via `GhciTextureDescriptor.flags[6]` (`TEXEL_BUFFER`, §8.3, §12.9; active in GHCI 1.1, `0` in GHCI 1.0; mandatory for Vulkan 1.3 uniform texel buffer formats when `CAP_VK13_PROFILE == 1`, §8.5.1).
  - `STORAGE_TEXEL_BUFFER` (`[19]`): `SU` supports typed buffer loads/stores (`lw`/`sw`/`ld.64`/`sd.64`, element size `4`, `8`, or `16` bytes only, excluding 12-byte `R32G32B32_*`).
  - `STORAGE_TEXEL_BUFFER_ATOMIC` (`[20]`): `SU` supports coherent 32-bit `atom`/`atom.a64` on typed buffer elements (`R32_UINT`, `R32_SINT`).
  - `VERTEX_BUFFER` (`[21]`): `VF` can fetch vertex attributes in this format.
- `[22]` **`FMT_SCANOUT`**: Display controller supports scanning out this format via `CMD_FLIP.scanout_format` (`1` = supported, `0` = unsupported).
- `[31:23]` Reserved (reads `0`).

**64-Bit Extended Per-Format Entry (`FMT2[id]`, GHCI 1.1 `VK_KHR_format_feature_flags2`)**:
When `BLOCK_INFO[15:0] >= 2` and `FMT2_FIRST_REG != 0`, each format `0 <= id < FMT_COUNT` has an 8-byte little-endian `uint64_t` entry at `Word (FMT2_FIRST_REG + 2 * id)` (`lo` = `[31:0]`) and `Word (FMT2_FIRST_REG + 2 * id + 1)` (`hi` = `[63:32]`):
- **`[31:0]`**: Normative exact mirror of `FMT[id]` (`Word 32 + id`); hardware MUST guarantee `FMT2[id][31:0] == FMT[id]`.
- **`[43:32]` OPTIMAL extended feature bits** (corresponding to `VkFormatFeatureFlagBits2` for `VK_IMAGE_TILING_OPTIMAL`):
  - `[32]` `OPT_TRANSFER_SRC`: `VK_FORMAT_FEATURE_2_TRANSFER_SRC_BIT`
  - `[33]` `OPT_TRANSFER_DST`: `VK_FORMAT_FEATURE_2_TRANSFER_DST_BIT`
  - `[34]` `OPT_SAMPLED_FILTER_MINMAX`: `VK_FORMAT_FEATURE_2_SAMPLED_IMAGE_FILTER_MINMAX_BIT` (`0` when `CAP_SAMPLER_MINMAX == 0`)
  - `[35]` `OPT_SAMPLED_DEPTH_COMPARE`: `VK_FORMAT_FEATURE_2_SAMPLED_IMAGE_DEPTH_COMPARISON_BIT` (`1` on the formats with a depth component and `SAMPLED == 1`; `0` on `S8_UINT`. For a format with `FILTER_LINEAR == 0`, a driver uses a comparison sampler with nearest filtering only)
  - `[36]` `OPT_STORAGE_READ_WITHOUT_FORMAT`: `VK_FORMAT_FEATURE_2_STORAGE_READ_WITHOUT_FORMAT_BIT` (equal to `OPTIMAL.STORAGE_IMAGE` for the same format)
  - `[37]` `OPT_STORAGE_WRITE_WITHOUT_FORMAT`: `VK_FORMAT_FEATURE_2_STORAGE_WRITE_WITHOUT_FORMAT_BIT` (equal to `OPTIMAL.STORAGE_IMAGE` for the same format)
  - `[38]` `OPT_MIDPOINT_CHROMA_SAMPLES`: `VK_FORMAT_FEATURE_2_MIDPOINT_CHROMA_SAMPLES_BIT` (`0` when `CAP_SAMPLER_YCBCR == 0`)
  - `[39]` `OPT_COSITED_CHROMA_SAMPLES`: `VK_FORMAT_FEATURE_2_COSITED_CHROMA_SAMPLES_BIT` (`0` when `CAP_SAMPLER_YCBCR == 0`)
  - `[40]` `OPT_SAMPLED_YCBCR_LINEAR`: `VK_FORMAT_FEATURE_2_SAMPLED_IMAGE_YCBCR_CONVERSION_LINEAR_FILTER_BIT` (`0` when `CAP_SAMPLER_YCBCR == 0`)
  - `[41]` `OPT_DISJOINT`: `VK_FORMAT_FEATURE_2_DISJOINT_BIT` (`0` when `CAP_SAMPLER_YCBCR == 0`)
  - `[43:42]`: Reserved (`0`)
- **`[55:44]` LINEAR extended feature bits** (identical bit layout to `[43:32]` shifted left by `12`, for `VK_IMAGE_TILING_LINEAR`; `[55:54]` reserved `0`).
- **`[59:56]` BUFFER extended feature bits**:
  - `[56]` `BUF_STORAGE_READ_WITHOUT_FORMAT`: `VK_FORMAT_FEATURE_2_STORAGE_READ_WITHOUT_FORMAT_BIT` for storage texel buffers (equal to `BUFFER.STORAGE_TEXEL_BUFFER`)
  - `[57]` `BUF_STORAGE_WRITE_WITHOUT_FORMAT`: `VK_FORMAT_FEATURE_2_STORAGE_WRITE_WITHOUT_FORMAT_BIT` for storage texel buffers (equal to `BUFFER.STORAGE_TEXEL_BUFFER`)
  - `[59:58]`: Reserved (`0`)
- **`[63:60]`**: Reserved (reads `0`).

### 3.3 CTRL and STATUS (0x014, 0x010)

**CTRL (0x014)**:
- `[0] RESET`: 1 = Issue GPU software reset. Self-clearing; hardware resets core logic, pipeline blocks, and ring pointers. Preserves host configuration (`RING_BASE_LO/HI`, `RING_SIZE`, `IRQ_ENABLE`, `WDT_CYCLES`, `MEM_WINDOW_CTRL`, `PROT_TABLE_LO[31:12]`/`PROT_TABLE_HI`, and RO registers) while clearing `PROT_TABLE_LO.ENABLE` (`bit 0`) to `0`. Clears `CTRL` execution bits (`RUN`, `HALT`, `WDT_EN`, `IRQ_GLOBAL`) to 0 (IDLE). After issuing RESET, the host driver MUST wait for `CTRL.RESET` to self-clear and subsequently poll `STATUS.MEM_READY == 1` before reconfiguring registers or setting `CTRL.RUN = 1`.
- `[1] RUN`: 1 = Enable ring processing; 0 = CP pauses command fetch.
- `[2] HALT`: 1 = Request CP to halt execution gracefully after current packet. Clearing `HALT = 0` returns to RUNNING if `CTRL.RUN == 1`, else IDLE.
- `[4:3]`: Reserved (reads 0, writes ignored).
- `[5] WDT_EN`: 1 = Enable watchdog timer (cycle count limit in `WDT_CYCLES` 0x048).
- `[6] IRQ_GLOBAL`: 1 = Master interrupt enable (gates external interrupt line).
- `[31:7]`: Reserved (write 0).

**STATUS (0x010)**:
- `[0] RUNNING`: 1 = CP is executing or ring processing active (`CTRL.RUN == 1` and not halted).
- `[1] HALTED`: 1 = CP is in HALTED state (`CTRL.HALT == 1` and quiesced).
- `[2] FAULTED`: 1 = Global unrecoverable hardware or bus deadlock fault latched.
- `[8] MC_IDLE`: 1 = Memory Controller is idle (no in-flight memory requests).
- `[11] RING_EMPTY`: 1 = Command ring has no outstanding unparsed packets (`WPTR == RPTR`).
- `[12] MEM_READY`: 1 = Memory initialization and calibration completed successfully.
- `[13] AXI_STUCK`: 1 = AXI bus interconnect timeout or slave deadlock detected.
- `[14] QUIESCE`: 1 = Pipeline is completely quiescent (asserted in HALTING, HALTED, FAULTED).
- `[31:15]`: Reserved (reads 0).

#### Driver-Visible Lifecycle States and Register Access Rules
The driver observes lifecycle states via `STATUS` and `CTRL`:
- **IDLE**: `CTRL.RUN == 0` and `STATUS.RUNNING == 0`. `RING_BASE_LO/HI`, `RING_SIZE`, and `PROT_TABLE_LO/HI` (when 0 client sessions are open) are writable by the driver in this state.
- **RUNNING**: `STATUS.RUNNING == 1` (`CTRL.RUN == 1` and `HALT == 0`). Even when waiting for doorbell, the engine is logically in RUNNING mode and will immediately process incoming packets on doorbell write.
- **HALTING**: `CTRL.HALT == 1`, but CP is still finishing the in-flight packet/draw.
- **HALTED**: `STATUS.HALTED == 1`. Engine has fully stopped execution.
- **FAULTED**: `STATUS.FAULTED == 1`. Global execution halted due to unrecoverable fault.

#### Session Fault Isolation vs Whole-Device Fault
- **Individual Session Fault (`CAP_MMU == 1` or `CAP_PROT == 1`)**:
  When a command, memory translation, protection, or shader fault occurs within an isolated client session $i$ (`0x0001..0xFFFE`):
  - The session becomes faulted: it no longer counts in `SESSION_ACTIVE`, but keeps its session number and CP resources (page table or `PROT` ownership) until the driver issues `CMD_SESSION_CLOSE(i)`.
  - If the `0x16` fault log ring is enabled (`ENABLE == 1`), the CP writes a 32-byte `GhciFaultRecord` into the ring (without latching MMIO `FAULT_INFO`, `FAULT_SESSION`, or `FAULT_ADDR`); if the fault log ring is disabled (`ENABLE == 0`), the CP latches error details into MMIO `FAULT_INFO` (unit, kind, syndrome), the session ID into `FAULT_SESSION`, and the faulting address/PC into `FAULT_ADDR` (§3.5, §10).
  - The CP raises `IRQ_STATUS.IRQ_FAULT` (bit 1; when the fault log ring is enabled, after the 32-byte record DMA write is visible to the host).
  - **`STATUS.FAULTED` (bit 2) is NOT set.** The GPU and CP remain in `RUNNING` state without interruption.
  - **Faulted Session Execution Semantics**:
    - See §10 ("Faulted Session Execution Table (Normative)") for the normative opcode table: while the bound session is faulted, all GPU-work opcodes (`0x20..0x32`, `0x35` with `flags[0] == 0`, `0x36..0x39`, `0x3C`, `0x40..0x46`) are consumed as NOPs (header length still checked, no memory access, no further faults), while `0x33`, `0x34`, `0x35` (`flags[0] == 1`), `0x10..0x18`, and `0x50..0x59` execute normally. In-flight work of the faulting session is aborted (partial writes may have reached memory). Because `CMD_BIND_SESSION` drains all GPU units (including in-flight `ASYNC` BLT copies) before switching sessions (§7.3), at most one client session has GPU work in-flight at any instant, so aborting in-flight work on a session fault never discards or suppresses faults of any other session.
    - Subsequent `CMD_FENCE` packets execute normally after all prior work completes, guaranteeing that any fault record or MMIO fault latch caused by an earlier packet in ring order is host-visible before the fence's value is written and `IRQ_FENCE` is raised (§10).
    - Issuing `CMD_BIND_SESSION` to a closed or faulted session causes subsequent GPU-work packets to be dropped as NOPs.
  - **Single-Client Operation**: If only one client session is currently active and faults, `STATUS.FAULTED` is still NOT asserted. The engine remains operational, and the host driver simply reclaims the faulted session via `CMD_SESSION_CLOSE(i)` without requiring a full device reset. Session 0 (`0x0000`) is reserved for kernel driver operations and is not counted as an application client session.
  - **Recovery Procedure**:
    1. If the fault log ring (`0x16`) is enabled, read the 32-byte `GhciFaultRecord` from the ring; otherwise (or for Session 0 / device-wide faults) read MMIO `FAULT_INFO`, `FAULT_SESSION`, and `FAULT_ADDR` and clear `FAULT_INFO` via W1C write.
    2. Clear `IRQ_STATUS.IRQ_FAULT` via W1C write (`*GHCI_REG_IRQ_STATUS = GHCI_IRQ_FAULT`).
    3. Issue `CMD_SESSION_CLOSE(session_id)` followed by `CMD_FENCE` to reclaim the session's page table memory (`CAP_MMU == 1`) or release its `PROT` ownership (`CAP_PROT == 1`) once the fence completes (§11.6).
    4. Notify the affected application context of session failure; all other concurrent sessions continue running unaffected.
- **Whole-Device Fault**:
  - When `CAP_MMU == 0` and `CAP_PROT == 0`, there is no session isolation (Session 0 is the only context); any fault halts the entire device and asserts `STATUS.FAULTED`.
  - When `CAP_MMU == 1` or `CAP_PROT == 1`, `STATUS.FAULTED` (bit 2) is asserted ONLY upon fatal whole-device failures: bus interconnect deadlock (`AXI_STUCK`), primary command ring framing corruption, DMA bus error while writing `GhciFaultRecord` (`0x16`), illegal operations within Session 0 (kernel session), or unrecoverable hardware pipeline hang. Faults in client sessions (`0x0001..0xFFFE`) NEVER assert `STATUS.FAULTED`, even if only one client session is open or all client sessions have faulted.
  - **Primary-Ring Fault Attribution Rule (Normative, primary ring only)**:
    - For primary-ring packets only: framing errors (`GHCI_FAULT_KIND_BAD_REG`), unknown or reserved opcodes, and any fault in a privileged opcode (`0x10..0x18`, `0x33..0x34`, `0x35` with `flags[0] == 1`, `0x50..0x59`) (watchdog expiry excepted, §10) are charged to **Session 0** (`0x0000`) and are **fatal** (asserting `STATUS.FAULTED`), *except* when `CMD_BIND_SESSION` (`0x14`) implicitly closes an open render pass of an outgoing client session (`0x0001..0xFFFE`), which faults the outgoing client session and NEVER Session 0 (§7.3).
    - For primary-ring packets only: faults in GPU-work opcodes (`0x20..0x2F`, `0x30..0x32`, `0x35` with `flags[0] == 0`, `0x36..0x39`, `0x3C`, `0x40..0x46`) are charged to **the session that was bound when the faulting packet was decoded** (`CMD_BIND_SESSION`; Session 0 if `0x0000` is bound, or the client session if `0x0001..0xFFFE` is bound). `CMD_BIND_SESSION` drains all earlier work (including `ASYNC` copies) before switching sessions (§7.3). (`0x39` with `CAP_LOAD_CONST_BUFFER == 0` is a reserved opcode, not a GPU-work opcode.)
    - Every fault raised while executing a secondary command buffer (`CMD_EXECUTE_COMMANDS` — forbidden-opcode `PROT_FAULT`, nested `INVALID_OP`, framing/straddling `BAD_REG`, and secondary-buffer fetch faults) is charged to the **currently bound session**.
  - When `STATUS.FAULTED` is asserted, the CP halts all pipeline blocks and asserts `STATUS.QUIESCE`. Recovery requires a full device reset via `CTRL.RESET = 1`.

### 3.4 IRQ_STATUS and IRQ_ENABLE (0x038, 0x03C)

`IRQ_STATUS` is write-1-to-clear (RW1C). When a hardware event occurs, its bit in `IRQ_STATUS` is latched unconditionally. When the corresponding bit in `IRQ_ENABLE` is set and `CTRL.IRQ_GLOBAL` is 1, the GPU asserts its external interrupt line (`irq`):
$$\text{irq} = \text{CTRL.IRQ\_GLOBAL} \ \&\& \ ((\text{IRQ\_STATUS} \ \& \ \text{IRQ\_ENABLE}) \ne 0)$$

| Bits | Name | Meaning |
| --- | --- | --- |
| [0] | IRQ_FENCE | A `CMD_FENCE` packet completed and wrote 64-bit sequence value to memory |
| [1] | IRQ_FAULT | Hardware, translation, framing, or execution fault latched into `FAULT_INFO` or written to the `0x16` fault log ring |
| [2] | IRQ_WATCHDOG | Command execution exceeded watchdog cycle limit (`WDT_CYCLES`) |
| [3] | IRQ_DISPLAY | Display event / completion interrupt (`GHCI_IRQ_DISPLAY`) |
| [6] | IRQ_HALTED | Core execution halted following `CTRL.HALT` (section 5) |
| Others | RESERVED | Reserved (reads 0) |

- Packet framing errors and invalid headers trigger `IRQ_FAULT` (bit 1) with `FAULT_INFO.KIND = 3` (`GHCI_FAULT_KIND_BAD_REG`).

### 3.5 FAULT_INFO, FAULT_SESSION and FAULT_ADDR (0x018, 0x05C, 0x01C/0x020)

`FAULT_INFO` latches the error classification of the first device-wide fault, Session 0 fault, or client fault when the `0x16` fault log ring is disabled, and `FAULT_SESSION` latches its session ID at the same time. Subsequent latched faults while `FAULT_INFO != 0` are dropped. `FAULT_INFO` is per-bit write-1-to-clear (W1C): each `1` bit written clears that bit; when `FAULT_INFO` becomes `0`, `FAULT_SESSION` and `FAULT_ADDR` clear and the latch re-arms (writing back the read value is the recommended sequence):

**FAULT_INFO (0x018)**:
- `[3:0] KIND` (Strict 1:1 Architectural Classification):
  - `0`: `GHCI_FAULT_KIND_NONE` (No fault)
  - `1`: `GHCI_FAULT_KIND_INVALID_OP` (Unrecognized packet opcode, illegal operation, invalid argument, nested secondary buffer call, or shader ISA illegal instruction / undefined funct)
  - `2`: `GHCI_FAULT_KIND_KICK_ABSENT` (Command dispatched to absent hardware block or unsupported optional feature, or command ring out-of-bounds; name is historical)
  - `3`: `GHCI_FAULT_KIND_BAD_REG` (Malformed packet header, packet length mismatch, or framing error; name is historical)
  - `4`: `GHCI_FAULT_KIND_WATCHDOG` (Command execution watchdog timer expired)
  - `5`: `GHCI_FAULT_KIND_AXI_ERROR` (Physical interconnect / bus error, AXI DECERR/SLVERR, fence write failure, or `0x16` fault log DMA write error)
  - `6`: `GHCI_FAULT_KIND_PROT_FAULT` (Session isolation violation, or forbidden privileged command executed inside secondary command buffer)
  - `7`: `GHCI_FAULT_KIND_LOCKED_REG` (Attempt to write locked MMIO register; write is dropped, latches `FAULT_INFO{KIND=7, UNIT=CP}`, `FAULT_SESSION=0`, raises `IRQ_FAULT`, and does **NOT** set `STATUS.FAULTED`)
  - `8`: Reserved in GHCI 1.0
  - `9`: `GHCI_FAULT_KIND_PAGE_FAULT` (Unmapped GPU virtual address in shader or DMA; read vs write indicated by `FAULT_INFO[20]` / `SYNDROME[0]`)
  - `10`: `GHCI_FAULT_KIND_PERM_FAULT` (Virtual memory page protection violation [READ/WRITE/EXEC flags], or unaligned global memory access; read vs write indicated by `FAULT_INFO[20]` / `SYNDROME[0]`)
- `[7:4] UNIT`:
  - `0`: `GHCI_UNIT_CP` (Command Processor)
  - `1`: `GHCI_UNIT_VF` (Vertex Fetcher)
  - `2`: `GHCI_UNIT_SU` (Shader Unit)
  - `3`: `GHCI_UNIT_RX` (Rasterizer)
  - `4`: `GHCI_UNIT_TU` (Texture Unit)
  - `5`: `GHCI_UNIT_ROP` (Render Output / Pixel Packer)
  - `6`: `GHCI_UNIT_BLT` (2D Blitter)
- `[15:8]`: Reserved (reads `0`). The session ID of the latched fault is reported in `FAULT_SESSION` (`0x05C`). (Earlier drafts placed an 8-bit `SESSION_ID` here; a driver written for that encoding reads `0` and must use `FAULT_SESSION`.)
- `[19:16] SHADER_STAGE`: For Shader Unit faults (`UNIT = 2`), identifies the active shader pipeline stage:
  - `0`: Vertex Shader (`VS`)
  - `1`: Fragment Shader (`FS`)
  - `2`: Compute Shader (`CS`)
  - `3`: Mesh Shader (`MS`)
  - `4`: Reserved in GHCI 1.0 (formerly Task Shader `TS`)
  - `5`: Tessellation Control Shader (`TCS`)
  - `6`: Tessellation Evaluation Shader (`TES`)
  - `7`: Geometry Shader (`GS`)
- `[31:20] SYNDROME`: Unit-specific 12-bit syndrome details whose meaning depends on the kind. For kinds 9 and 10 only `SYNDROME[0]` (`FAULT_INFO[20]`) is defined: `1` = write, `0` = read. For other kinds they are a diagnostic hint, such as `0x001` (invalid argument, bounds error or nested secondary), `0x020` (duplicate session open) or the offset of the bad packet word; a driver does not depend on them.

**FAULT_SESSION (0x05C)**:
32-bit read-only register latched together with `FAULT_INFO` (and cleared with it by the W1C write or `CTRL.RESET`): `[15:0]` 16-bit session ID of the latched fault (`0x0000` for Session 0 and device-wide faults, `0x0001..0xFFFE` for a client session fault latched while the fault log ring is disabled), `[31:16]` reserved (`0`).

**SESSION_ACTIVE (0x058)**:
32-bit read-only register: `[15:0]` number of currently open client sessions that have not faulted (`0..MAX_SESSIONS`), `[31:16]` reserved (`0`). Session 0 is not counted. The register does not say which session numbers are open: the driver keeps its own record of the numbers it opened, and during post-halt / fault recovery compares that record against this count (a difference means a session faulted; its number is in the fault log ring or `FAULT_SESSION`).

**FAULT_ADDR_LO / HI (0x01C, 0x020)**:
64-bit GPU virtual address (for MMU faults, including `KIND` 9 `PAGE_FAULT` and `KIND` 10 `PERM_FAULT` raised by `UNIT = 2` Shader Unit loads/stores/atomics; for kinds 9 and 10 the instruction index is not reported) or physical bus address where the fault occurred. For non-MMU Shader Unit ISA faults (`UNIT = 2`, `KIND = 1` `INVALID_OP`), `FAULT_ADDR` contains the faulting shader instruction index (`PC`, 16-bit in ATG1) relative to the stage instruction entry point. For `INVALID_OP` of the Texture Unit (`UNIT = 4`) it is the address of the descriptor, and for a watchdog expiry it is `0` (§12.6).

4. Control-path windows and capability discovery
------------------------------------------------

GHCI 1.0 eliminates the linked capability list and places all early control-path
windows at fixed offsets within `0x100`–`0x1FF`, gated by `BOOT_CAPS` (`0x008`):

| Offset | Window | Presence Bit | Contents |
| :--- | :--- | :--- | :--- |
| `0x100..0x13F` | `MEM` | `BOOT_CAPS[3]` (`CAP_BOOT_MEM`) | 64-bit `VRAM_BASE/SIZE`, `FW_VRAM_BASE/SIZE`, `HOST_LIMIT`, `WINDOW_SIZE`, and `WINDOW_CTRL` (§11.3) |
| `0x140..0x15F` | `BOOT_DISP` | `BOOT_CAPS[5]` (`CAP_BOOT_BOOT_DISP`) | Read-only boot display status/geometry (PCIe binding only, §13.3, §15.2) |
| `0x160..0x16F` | — | — | Reserved (reads 0, writes ignored) |
| `0x170..0x17F`, `0x1A0..0x1BF` | `CPFW` | `BOOT_CAPS[4]` (`CAP_BOOT_CPFW`) | CP firmware start (`CPFW_CTRL.RUN`) and state (`CPFW_STATUS`, `CPFW_VERSION`); load and mailbox registers vendor-defined (§4.3) |
| `0x180..0x19F`, `0x1C0..0x1CF` | — | — | Reserved (reads 0, writes ignored) |
| `0x1D0..0x1DF` | `PROT` | `BOOT_CAPS[2]` (`CAP_PROT`) | `PROT_CAPS`, `PROT_TABLE_BYTES`, 64-bit `PROT_TABLE_LO/HI` (§11.6) |
| `0x1E0..0xFFF` | — | — | Reserved (reads 0, writes ignored) |

#### 4.1 MEM Window (`0x100..0x13F`, `BOOT_CAPS[3] == 1`)

Exposes physical VRAM base/size, firmware-reserved VRAM carveout, host physical address limit, BAR local window size, and `MEM_WINDOW_CTRL` for unified vs discrete memory discovery and boot framebuffer window management (§11.3).

#### 4.2 BOOT_DISP Window (`0x140..0x15F`, `BOOT_CAPS[5] == 1`)

Exposes read-only pre-OS GOP boot display framebuffer offset, geometry, stride, format, and `ACTIVE` and `DONE` status in the PCIe binding (§13.3, §15.2).

#### 4.3 CPFW Window (`0x170..0x17F`, `0x1A0..0x1BF`, `BOOT_CAPS[4] == 1`)

When `BOOT_CAPS[4] == 1`, part of the command processor is a firmware core that runs only after the driver starts it. The core is held stopped after power-on and after every `CTRL.RESET`, so the driver starts it at device attach and again in each recovery (§10), before it sets `CTRL.RUN`. Until the core runs, a command that the firmware executes stays at the ring's read pointer, and the watchdog reports it (`FAULT_INFO.kind` 4).

| Offset | Name | Access | Description |
|---|---|---|---|
| `0x170` | `CPFW_CTRL` | RW | `[1] RUN`: 1 = the firmware core runs; cleared to 0 by `CTRL.RESET`. The other bits are vendor-defined; a standard driver writes them as 0. |
| `0x174` | `CPFW_STATUS` | RO | `[0] READY`: 1 = a firmware image is present. `[1] FAULT`: 1 = the core has faulted. `[3] STOPPED`: 1 = the core is stopped or held in reset. `[15:8]` firmware state: 0 until the firmware has started; other values are vendor-defined. The other bits are vendor-defined. |
| `0x178` | `CPFW_VERSION` | RO | Firmware version, written by the firmware when it starts (0 before it starts); the encoding is vendor-defined. |

Starting the firmware (the driver, with `CTRL.RUN == 0`):

1. Read `CPFW_STATUS`. If `READY == 0` or `FAULT == 1`, there is no runnable image: fail device attach (in a recovery, fail the recovery).
2. Write `CPFW_CTRL` with `RUN = 1` and the other bits 0.
3. Wait until `CPFW_STATUS.STOPPED == 0` and `CPFW_STATUS[15:8] != 0`. The device reaches this within 100 ms; if it does not, or `FAULT` becomes 1, fail as in step 1.

**Protected-VRAM Post-Reset Scrub (`CAP_PROTECTED_MEMORY == 1` with `MEM_VRAM_SIZE != 0`)**:
- Whenever any local-VRAM pages retain a `PROTECTED` mark across a reset (including recovery `CTRL.RESET`, whereas cold POR only initializes the PMEM bitmap and finishes promptly), CP firmware scrubs every surviving marked page to zero before fetching ring commands, holding the hardware watchdog (`WDT_HOLD`) throughout the scrub.
- **Normative Completion Bound & Progress Visibility**: A conforming device MUST complete post-reset scrub within `<= 10 ms` per MiB of `MEM_VRAM_SIZE` (and `<= 100 ms` on POR bitmap initialization), and MUST keep progress observable to the host during scrub (either by reporting a dedicated scrub state in `CPFW_STATUS[15:8]` before entering `IDLE`, or by toggling `CPFW_STATUS.ALIVE` while scrubbing). Drivers MUST size the first post-reset fence timeout from `MEM_VRAM_SIZE` (e.g., `max(1000 ms, (MEM_VRAM_SIZE / 1 MiB) * 10 ms + 1000 ms)`).
- **Safe Re-Reset**: Issuing `CTRL.RESET` while a scrub is in progress is safe; the firmware clears each bitmap cache line only after the corresponding pages have been zeroed, so any remaining marked pages are scrubbed cleanly on the next startup.

How the image is placed in the device (on-chip ROM, the configuration bitstream, or the vendor-defined load registers at `0x1A0..0x1BF`) is implementation-defined, and standard drivers do not use those registers.

#### 4.4 PROT Window (`0x1D0..0x1DF`, `BOOT_CAPS[2] == 1`)

- `0x1D0` (`PROT_CAPS`, RO): Mirrors `CMD_QUERY_CAPS` Word 13 when `CAP_PROT == 1` (`0` otherwise).
- `0x1D4` (`PROT_TABLE_BYTES`, RO): Required byte size of the protection table (`0` when `CAP_PROT == 0`).
- `0x1D8` (`PROT_TABLE_LO`, RW): `[0] ENABLE` (`1` = protection table active, `0` = disabled and address ignored), `[11:1]` reserved `0`, `[31:12]` 4 KiB-aligned GPU physical address `[31:12]`. Writable only in `IDLE` with zero open client sessions. The table memory is allocated in host memory and zero-filled by the driver before `ENABLE = 1`; its contents are then written only by the CP (§11.6).
- `0x1DC` (`PROT_TABLE_HI`, RW): Protection table GPU physical address `[63:32]`. Writable only in `IDLE` with zero open client sessions (§11.6).
- `CAP_PROT == 1` is permitted only when `CAP_MMU == 0` and `MEM_VRAM_SIZE == 0` (the `PROT` table covers host memory only, §11.6); an implementation with an MMU or with local VRAM (`MEM_VRAM_SIZE != 0`) reports `CAP_PROT == 0` and reads `0x1D0..0x1DF` as `0`.

**Format Capability Discovery (`CMD_QUERY_CAPS`).** Format properties are queried authoritatively via structured command `CMD_QUERY_CAPS` (§7.3) into a host-allocated memory buffer:
- **Capability Block Word 4**: `EXT_CAP_FMT0` bitmap shortcut.
- **Capability Block Word 15**: `FMT_LIMITS` (`[3:0]` color attachments, `[7:4]` `MAX_VIEWPORTS_M1`, `[31:16]` `FMT2_FIRST_REG`).
- **Capability Block Word 16 & 17**: `FMT_FIRST_REG` (start word `32`) and `FMT_COUNT`.
- **Capability Block Word 18**: `EXT_CAP_FEATURE2` (GHCI 1.1 Vulkan 1.3 profile & optional feature bitmap).
- **Capability Block Words 32+ (`GHCI_CAP_WORD_FMT_BASE`)**: Packed 32-bit per-format capability table (`FMT[id]`).
- **Capability Block Words `FMT2_FIRST_REG+` (GHCI 1.1 `BLOCK_INFO[15:0] >= 2`)**: 64-bit extended per-format capability table (`FMT2[id]`, 2 dwords per format).

5. Command processor states
---------------------------

GHCI 1.0 defines the driver-visible execution lifecycle observed via `STATUS` and `CTRL`:

| State | Entered | Accepts *(informative; only Lock Table registers below are refused)* | Leaves |
| --- | --- | --- | --- |
| IDLE | After reset, or `CTRL.RUN = 0` | Control-path MMIO writes (`RING_BASE`, `RING_SIZE`, `RING_WPTR`, `WDT_CYCLES`, `IRQ_*`, `MEM_WINDOW_CTRL`, `PROT_TABLE_LO/HI` when no sessions open) | `CTRL.RUN = 1`: RUNNING |
| RUNNING | `CTRL.RUN = 1` | `RING_WPTR` (doorbell), `WDT_CYCLES`, `IRQ_*`, `MEM_WINDOW_CTRL`, `CTRL.HALT`, `CTRL.RESET` | `CTRL.HALT`: HALTING. Fatal fault: FAULTED. `CTRL.RUN = 0`: IDLE after current command |
| HALTING | `CTRL.HALT = 1` | Reads, `IRQ_STATUS`, `FAULT_INFO` | When the current command finishes and memory accesses quiesce: HALTED, with `IRQ_STATUS.IRQ_HALTED` (bit 6) or pollable via `STATUS.HALTED` |
| HALTED | After HALTING | Reads, `IRQ_STATUS`, `FAULT_INFO`, `CTRL.RESET`, `CTRL.HALT = 0` | `CTRL.HALT = 0`: back to RUNNING or IDLE. `CTRL.RESET = 1`: RESETTING |
| FAULTED | Fatal fault (Session 0 fault, AXI bus deadlock, `0x16` fault-log DMA error, or unrecoverable hang) | Reads, `IRQ_STATUS/ENABLE`, `FAULT_INFO`; quiesces automatically | `CTRL.RESET` only |
| RESETTING | `CTRL.RESET = 1`, from any state | Reads | Quiesced: core is reset, queues flushed, `CTRL.RESET` self-clears: IDLE |

**Normative Register Lock Table (`LOCKED_REG`, Kind 7)**:
A host MMIO write to a locked register is dropped, latches `FAULT_INFO{KIND=7, UNIT=CP}` and `FAULT_SESSION=0`, and raises `IRQ_FAULT`, but does **NOT** set `STATUS.FAULTED`:
- `RING_BASE_LO` (`0x024`), `RING_BASE_HI` (`0x028`), `RING_SIZE` (`0x02C`): writable in `IDLE` only; locked outside `IDLE`.
- `PROT_TABLE_LO` (`0x1D8`), `PROT_TABLE_HI` (`0x1DC`): writable in `IDLE` only when no client session is open (including faulted client sessions not yet closed); locked outside `IDLE` or while any client session is open.
- `WDT_CYCLES` (`0x048`): writable in `IDLE` and `RUNNING`.

A reset (`CTRL.RESET = 1`):
- **Preserved Across Reset**: All host RAM contents (command rings, fences, vertex/texture assets) and local VRAM contents are not cleared (see the next item for memory that the GPU was writing, and §4.3 for post-reset scrubbing of pages marked `PROTECTED`). The 64-bit `TIMESTAMP` counter is not reset and continues monotonically. MMIO registers `RING_BASE_LO/HI`, `RING_SIZE`, `WDT_CYCLES`, `IRQ_ENABLE`, `MEM_WINDOW_CTRL`, `PROT_TABLE_LO[31:12]`/`PROT_TABLE_HI`, `CPFW_STATUS.READY` (firmware image presence, cleared only on POR/FLR), and read-only identification/MEM/PROT capability registers are preserved (`BOOT_DISP_*` preservation rules are defined in §13.3).
- **Cleared By Reset**: Clears `RING_WPTR`, `RING_RPTR`, `IRQ_STATUS`, `FAULT_ADDR`, `FAULT_INFO`, `CTRL.RUN`, `CTRL.HALT`, `CTRL.WDT_EN`, `CTRL.IRQ_GLOBAL`, `STATUS.FAULTED`, `SESSION_ACTIVE`, `FAULT_SESSION`, `PROT_TABLE_LO.ENABLE` (`bit 0`), `CPFW_CTRL.RUN` with `CPFW_STATUS.FAULT`, `CPFW_STATUS[15:8]`, and `CPFW_VERSION` (the CP firmware stops while `CPFW_STATUS.READY` is preserved, §4.3), disables the `0x16` fault log ring (`ENABLE = 0`, resetting its next assigned `seq` to `1`), disables the MMU (`MMU = OFF`, causing the CP to forget all page tables for Session 0 and all client sessions and returning all previously supplied page table memory to the driver), clears internal L1/L2 TLB translation caches and unit FIFOs/pipeline states, and discards dirty GPU cache lines (never written back after reset; *erratum: on ATG1, `CTRL.RESET` pulses `mc_flush` which writes back and invalidates L2, and clears `CTRL.RESET` after `!replay_busy` without waiting for `l2_idle`, so dirty L2 writebacks may still be in flight after `CTRL.RESET` self-clears or may have been missed if L2 was busy with display scanout unless drained beforehand or synchronized post-reset; a driver targeting ATG1 completes one `HOST_FLUSH` fence after it restarts the CP and before it writes VRAM that the GPU may have written before the reset*). Memory whose last GPU write was not confirmed before `CTRL.RESET` by a completed fence with `HOST_FLUSH == 1` (or `FLUSH_L2`) is undefined, in host memory and in VRAM.
- **Step-by-Step Driver Recovery Procedure**:
  1. Poll `CTRL.RESET` until it reads 0 (hardware self-clears when quiesce and core reset pulse complete; core enters `IDLE`), and poll `STATUS.MEM_READY == 1`.
  2. Reset software ring write pointer: `RING_WPTR = 0` (matching hardware `RING_RPTR = 0`).
  3. Verify preserved MMIO registers (`RING_BASE_LO/HI`, `RING_SIZE`, `WDT_CYCLES`, `PROT_TABLE_LO[31:12]`/`PROT_TABLE_HI`).
  4. Write desired interrupt delivery mask to `IRQ_ENABLE` (`GHCI_IRQ_FENCE | GHCI_IRQ_FAULT | GHCI_IRQ_WATCHDOG | GHCI_IRQ_DISPLAY`).
  5. If `BOOT_CAPS.CAP_BOOT_CPFW == 1`, start the CP firmware again (§4.3): `CTRL.RESET` stopped it and cleared `CPFW_CTRL.RUN`.
  6. Set `CTRL.IRQ_GLOBAL = 1` and `CTRL.WDT_EN = 1`, then assert `CTRL.RUN = 1`.
  7. Re-enable the fault log ring via `CMD_FAULT_LOG_SETUP` (`0x16`) if used.
  8. If `CAP_MMU == 1`, re-initialize the MMU via `CMD_VM_QUERY_PT_MEM` (`0x17`) -> `CMD_MMU_ENABLE` (`0x18`, may reuse previous page table memory; CP re-initializes it) -> `CMD_VM_MAP` (`0x10`) for Session 0, then re-open client sessions via `CMD_SESSION_OPEN` (`0x12`) and re-establish client page mappings via `CMD_VM_MAP`. If `CAP_MMU == 0` and `CAP_PROT == 1`, `CTRL.RESET` cleared `PROT_TABLE_LO.ENABLE` and the CP forgot all client ownership, so before step 6 (while `IDLE`, with no client session open) the driver re-zeros the table memory and writes `PROT_TABLE_HI` then `PROT_TABLE_LO` with `ENABLE = 1`; it then re-opens client sessions and re-issues their `CMD_VM_MAP` ownership mappings. Outstanding pending fences for aborted sessions are completed by the driver writing the expected 64-bit monotonic sequence counter `target_seq` to memory so waiting threads unblock promptly (section 10); fence sequence numbers MUST NOT restart at `0` or decrease across `CTRL.RESET`. Host-side asset buffers in RAM require no reload.

6. The command ring
-------------------

The command ring is the primary communication channel through which the host
driver submits work to the GPU. In GHCI 1.x, the ring uses an in-memory
descriptor and pipeline-state architecture: instead of issuing hundreds of
register-write commands per draw call, the driver writes compact command packets
that reference immutable, pre-baked `GhciPipelineState` objects and flat
descriptor arrays located in shared memory.

![GHCI 1.0 Command Flow](../docs/svg/ghci_command_flow.svg)

### 6.0 Command Execution Lifecycle

The primary command ring is exclusively managed and written by privileged host kernel software.
Client software records command sequences into session-allocated secondary command
buffers (`CMD_EXECUTE_COMMANDS`).

> [!IMPORTANT]
> **Privilege Separation & Secondary Command Buffers**:
> Secondary command buffers reside in user-accessible session GPU virtual memory and are executed
> by the CP within the context of the currently bound session (`CMD_BIND_SESSION`).
> To maintain system security and context integrity, **privileged commands and direct host physical writes are strictly forbidden
> inside secondary command buffers**:
> - Forbidden session & MMU management: `CMD_VM_MAP` (0x10), `CMD_VM_UNMAP` (0x11), `CMD_SESSION_OPEN` (0x12), `CMD_SESSION_CLOSE` (0x13), `CMD_BIND_SESSION` (0x14), `CMD_QUERY_CAPS` (0x15), `CMD_FAULT_LOG_SETUP` (0x16), `CMD_VM_QUERY_PT_MEM` (0x17), `CMD_MMU_ENABLE` (0x18).
> - Forbidden host physical DMA writes: `CMD_FENCE` (0x33), `CMD_WAIT_FENCE` (0x34), and `CMD_WRITE_TIMESTAMP` with `flags[0] == 1` (direct write to host physical PA). **Note**: `CMD_WRITE_TIMESTAMP` with `flags[0] == 0` (asynchronous timestamp written to session GPU VA) IS permitted in secondary buffers.
> - Forbidden display control: `CMD_FLIP` and `CMD_DISP_*` (`0x50`..`0x59`).
> - Forbidden nesting: `CMD_EXECUTE_COMMANDS` (0x32) (nesting is strictly limited to 1 level). Encountering nested execution raises **`GHCI_FAULT_KIND_INVALID_OP` (Kind 1, syndrome 0x0001)**.
> - Encountering any forbidden command inside a secondary buffer triggers an immediate CP fault:
>   - **`kind 6` (`GHCI_FAULT_KIND_PROT_FAULT`)**: Raised for security/privilege violations (attempting `0x10`..`0x18`, `0x50`..`0x59`, or host PA writes like `CMD_FENCE`, `CMD_WAIT_FENCE`, `CMD_WRITE_TIMESTAMP` with `flags[0] == 1`).
>   - **`kind 1` (`GHCI_FAULT_KIND_INVALID_OP`)**: Raised for structural/protocol violations (nested `CMD_EXECUTE_COMMANDS` [syndrome `0x0001`], or undefined/malformed opcodes).
>   In all cases, the fault address (`FAULT_ADDR` or `GhciFaultRecord.fault_addr`) records the secondary buffer packet GPU VA.

#### Address Space Classification for Command Packets
Every memory address inside a command packet belongs to one of three strictly defined address spaces:
1. **Session GPU Virtual Address (GPU VA)**: Translated by the MMU using the currently active session (set via `CMD_BIND_SESSION`, defaulting to session 0 after reset). Applies to:
   - `pso_gpu_va` in `CMD_BIND_PIPELINE`
   - `render_pass_desc_va` in `CMD_BEGIN_RENDER_PASS`
   - Vertex and index buffer addresses (`buffer_va`) and indirect draw/dispatch argument buffers (`buffer_va`, `count_buffer_va` in `CMD_DRAW_INDIRECT` `0x29` and `CMD_DISPATCH_INDIRECT` `0x2E`)
   - Descriptor table addresses (`table_va`)
   - The source of a constant load (`src_va` in `CMD_LOAD_CONST_BUFFER` `0x39`)
   - Secondary ring addresses (`secondary_ring_va` in `CMD_EXECUTE_COMMANDS`)
   - Blitter / DMA addresses (`src_va`, `dst_va` in `CMD_COPY_*`, `CMD_BLIT`, `CMD_FILL_BUFFER`, `CMD_RESOLVE_IMAGE`): for transfers between host RAM and local VRAM, when `CAP_MMU == 1` the driver maps host IOVA and local VRAM physical pages into the session's GPU VA via `CMD_VM_MAP` and executes `CMD_COPY_BUFFER` (or other transfer commands) using those GPU VAs; when `CAP_MMU == 0`, no `CMD_VM_MAP` is required (per-session `CMD_VM_MAP` raises `GHCI_FAULT_KIND_INVALID_OP` when `CAP_PROT == 0`, §7.3), and the driver passes host and local VRAM physical addresses in the unit-reachable flat ranges directly (§11.2).
   - Occlusion and timestamp query storage (`query_pool_va` in `CMD_BEGIN/END_QUERY`, and `dst_addr` in `CMD_WRITE_TIMESTAMP` when `flags[0] == 0`), and `dst_va` in `CMD_WRITE_MEM` (`0x3C`).
   - All `*_va` fields of `CMD_SET_DYNAMIC_STATE` (`0x10` border color table, `0x17` Y'CbCr conversion table) and every address field (`base_address` / `*_va`) inside PSOs (`GhciPipelineState`/`Ext`), render-pass descriptors (`GhciRenderPassDesc`/`Ext`), and descriptor tables (`GhciTextureDescriptor`, `GhciYcbcrConversionDesc`).
   - Note: Without an MMU (`CAP_MMU == 0`), there is no translation; all address fields in this category (both in primary ring packets and in secondary command buffers via `CMD_EXECUTE_COMMANDS`) are **physical addresses** within the unit-reachable flat ranges (§11.2: host memory and, when `MEM_VRAM_SIZE != 0`, local VRAM), checked against the `PROT` table for client sessions when `CAP_PROT == 1` (§11.6).
2. **Host DMA / Physical Bus Address**:
   - Host-memory-only physical addresses: `RING_BASE_LO/HI` (primary command ring), `PROT_TABLE_LO/HI` (`CAP_PROT == 1`), `ring_pa` (`CMD_FAULT_LOG_SETUP`), `comp_pa` (`CMD_VM_MAP`, `CMD_VM_UNMAP`, `CMD_FAULT_LOG_SETUP`, `CMD_DISP_*`), `mode_pa` (`CMD_DISP_SET_MODE`), `buf_pa` (`CMD_DISP_I2C_XFER`), `event_ring_pa` (`CMD_DISP_EVENT_SETUP`), `record_pa` (`CMD_FLIP`), and `dst_pa` (`CMD_QUERY_CAPS`, `CMD_VM_QUERY_PT_MEM`, `CMD_DISP_QUERY_STATE`, `CMD_DISP_QUERY_MODES`) — 64-bit host system memory PCIe DMA address / IOVA (`< MEM_HOST_LIMIT` when `CAP_BOOT_MEM == 1 && MEM_HOST_LIMIT != 0`, else `< 2^PA_BITS`, and outside local VRAM on a non-PCIe SoC; §11.3).
   - Host-or-VRAM physical addresses: `fence_addr` in `CMD_FENCE` and `CMD_WAIT_FENCE`, `dst_addr` in `CMD_WRITE_TIMESTAMP` when `flags[0] == 1` (primary ring only), `phys` in `CMD_VM_MAP`, and (configuration-determined per §11.2, `CAP_MMU == 1` only) `pt_mem_pa` and `init_pt_pa` in VM/session/MMU commands — 64-bit physical memory address in host memory or in local VRAM $[\text{MEM\_VRAM\_BASE}, \text{MEM\_VRAM\_BASE} + \text{MEM\_VRAM\_SIZE})$ (outside permanently reserved `MEM_FW_VRAM`, §11.2, §11.3).
3. **Scanout Framebuffer Address**:
   - `base` in `CMD_FLIP` (dword 2-3 lo/hi, for both Plane 0 primary scanout and Plane 1 hardware cursor; `CMD_DISP_SET_CURSOR` sets cursor position and visibility only): 64-bit physical address (PA) in local VRAM (outside permanently reserved `MEM_FW_VRAM`, except the PCIe `BOOT_DISP` framebuffer extent strictly after display takeover completes per §13.3) or in host physical memory (`< MEM_HOST_LIMIT` when `CAP_BOOT_MEM == 1 && MEM_HOST_LIMIT != 0`, else `< 2^PA_BITS`, and outside local VRAM on a non-PCIe SoC; §11.3), 64-byte aligned, with the entire scanout or cursor surface lying within that single contiguous range. Display scanout bypasses MMU session translation (§13.2).

**Session 0 Execution Context, MMU Startup & Flat Physical Mode**:
- Session 0 is reserved for privileged kernel driver operations.
- The command ring itself is fetched by the CP from host physical DMA memory (`RING_BASE_LO/HI`).
- **MMU Bringup (`CAP_MMU == 1` only)**: At power-on and after `CTRL.RESET`, when `CAP_MMU == 1`, the MMU starts **disabled (`MMU = OFF`)** with no session (`SESSION_ACTIVE == 0`). While `MMU == OFF`, only physical-address primary-ring commands (`CMD_NOP`, `CMD_QUERY_CAPS`, `CMD_FAULT_LOG_SETUP`, `CMD_VM_QUERY_PT_MEM`, `CMD_MMU_ENABLE`, `CMD_FENCE`, `CMD_WAIT_FENCE`, `CMD_WRITE_TIMESTAMP` with `flags[0] == 1`, and display commands `0x50..0x59`) are accepted; any GPU-VA command (`0x10..0x14`, `0x20..0x2F`, `0x30..0x32`, `0x35(flags[0]==0)`, `0x36..0x39`, `0x3C`, `0x40..0x46`) raises `GHCI_FAULT_KIND_INVALID_OP` (Kind 1, Session 0 whole-device fault).
- The driver queries initial page table memory requirements with `CMD_VM_QUERY_PT_MEM` (`0x17`), allocates memory according to §11.2, and passes it to `CMD_MMU_ENABLE` (`0x18`), which initializes Session 0's page table, invalidates all TLBs, enables the MMU (`MMU = ON`), and creates Session 0 (`0x0000`).
- If the kernel driver submits render or compute operations under Session 0, any referenced PSOs, descriptors, or buffers must be mapped into Session 0's GPU VA space via `CMD_VM_MAP(session_id = 0x0000, ...)` (or for all sessions via `session_id = 0xFFFF`). Before mapping, accesses to unmapped addresses in Session 0 trigger `kind 9 PAGE_FAULT`.
- **Without an MMU (`CAP_MMU == 0`)**: Permitted both without local VRAM (`MEM_VRAM_SIZE == 0`) and, when `CAP_PROT == 0`, with local VRAM (`MEM_VRAM_SIZE != 0`). There is no `MMU == OFF` bringup phase; Session 0 exists from reset, and graphics, compute, transfer, query, `CMD_WRITE_MEM`, `CMD_WRITE_TIMESTAMP` (`flags[0] == 0`), and `CMD_EXECUTE_COMMANDS` (when `CAP_SECONDARY_RING == 1`) are accepted immediately using physical addresses in the unit-reachable flat ranges (§11.2). `CMD_WRITE_TIMESTAMP` with `flags[0] == 1` is also accepted (primary ring only), using a physical address of full `PA_BITS` width in host memory or local VRAM (§11.2, §11.3). `CMD_VM_MAP` / `CMD_VM_UNMAP` (`0x10`, `0x11`) are accepted with `gpu_va == phys` (their meaning depends on `CAP_PROT`, §7.3, §11.6). `CMD_SESSION_OPEN`, `CMD_SESSION_CLOSE`, and `CMD_FAULT_LOG_SETUP` (`0x12`, `0x13`, `0x16`) are accepted when `CAP_PROT == 1` and raise `GHCI_FAULT_KIND_KICK_ABSENT` (Kind 2) when `CAP_PROT == 0` (no client session and no session fault exists). `CMD_VM_QUERY_PT_MEM` and `CMD_MMU_ENABLE` (`0x17`, `0x18`) always raise `KICK_ABSENT`. When `CAP_PROT == 0`, `CMD_BIND_SESSION` accepts `session_id == 0x0000` only (others raise `INVALID_OP`). Secondary command buffers submitted via `CMD_EXECUTE_COMMANDS` obey the exact same nesting, forbidden-command, alignment, and fault-discard rules as with the MMU (§11.6).

![GHCI Command Execution Sequence](../docs/svg/ghci_command_sequence.svg)

1. **State Baking:** Host shader/pipeline software compiles shader binaries into GSI1 ISA and builds immutable
   `GhciPipelineState` structures (128 bytes) and descriptor tables directly
   in shared session GPU VA memory.
2. **Command Recording:** Ring-management software records high-level structured packets into the shared primary ring buffer.
3. **Doorbell:** Host software writes the new head position to
   the 32-bit `RING_WPTR` MMIO register.
4. **Autonomous Fetch & Translation:** The Command Processor (CP) detects the
   updated `RING_WPTR`, fetches packets over DMA/AXI, and resolves memory
   pointers through its internal hardware page table walker and TLB.
5. **Direct Pipeline Configuration:** The CP configures the execution pipeline
   (VF, SU, RX, TU, ROP) without generating register bus cycles.
6. **Geometry & Rasterization:** VF streams vertices to the Shader Unit
   (SU); VF feeds primitives, whose vertices SU has shaded, to the Rasterizer (RX) for triangle setup, coarse
   scan, optional hierarchical early-Z culling (only when `fs_force_early_tests == 1`, §12.10.3), and 2x2 quad generation.
7. **Shading & Output:** SU executes fragment warps, querying textures via TU,
   and streams fragment quads to ROP for tile-buffered depth/stencil tests and
   color blending, flushing results to the Shared L2 Cache (LLC).
8. **Synchronization:** A `CMD_FENCE` packet signals completion by updating
   the fence counter in memory and raising the host interrupt line.

### 6.1 Layout

- `RING_SIZE` (0x02C) holds the total ring buffer size in **bytes** (4 KiB aligned, power of 2, 4 KiB .. 16 MiB; e.g. 64 KiB = `0x00010000`).
- The ring capacity in dwords is $n = \text{RING\_SIZE} / 4$.
- `RING_WPTR` and `RING_RPTR` are **dword indices** within the range $[0, n-1]$.
- Empty condition: `WPTR == RPTR`.
- Full condition: `(WPTR + 1) % n == RPTR` (one dword slot remains unused to distinguish full from empty).
- Available driver submission space: `(RPTR - WPTR - 1 + n) % n` dwords.
- The ring resides in host memory (or shared DRAM on UMA systems).
- **Ring Validation & Pointer Semantics**:
  - Setting `CTRL.RUN = 1` with an invalid ring configuration (`RING_SIZE` not a power of 2 or outside 4 KiB..16 MiB, or `RING_BASE` not 64-byte aligned), or writing `RING_WPTR >= n`, raises a device-wide `GHCI_FAULT_KIND_KICK_ABSENT` (Kind 2) fault (`STATUS.FAULTED = 1`).
  - `RING_RPTR` is preserved across `CTRL.RUN` `1 -> 0 -> 1` toggles.
  - Writing `RING_BASE_LO`, `RING_BASE_HI`, or `RING_SIZE` (valid in `IDLE` only) resets `RING_RPTR` to `0`, and the driver must write `RING_WPTR = 0` before setting `CTRL.RUN = 1`.

### 6.2 Writing commands & Ring Wrap Rules

- **No Split Packets Across Ring Boundary**: A single command packet must NEVER wrap around or be split across the end of the ring ($n$).
- **Padding Requirement**: When the remaining space between `RING_WPTR` and the end of the ring ($n - \text{WPTR}$) is strictly less than the total dword length of the next command packet, the driver **must pad the entire remainder with `CMD_NOP` (opcode 0x00)** up to slot $n-1$, wrap `WPTR` to 0, and write the new command packet starting at dword index 0. (If `RING_RPTR == 0`, the driver cannot wrap `RING_WPTR` to `0` without colliding with the empty condition and MUST wait for `RING_RPTR != 0`.) `RING_WPTR` MAY be written while `CTRL.RUN == 0` to preload commands before setting `CTRL.RUN = 1`.
- The CP consumes any padding `CMD_NOP` packets, detects the wrap boundary at $n$, and seamlessly resumes fetching from index 0.
- The driver writes all payload dwords of a packet completely and issues memory barriers before advancing `RING_WPTR`. A packet whose specified length extends beyond the current `RING_WPTR` is detected as a fatal framing error (`GHCI_FAULT_KIND_BAD_REG`, kind 3).
- When the ring buffer is full, the driver pauses submission and waits on the completion interrupt (`IRQ_FENCE`) of its oldest outstanding fence.

### 6.3 Doorbell ordering

The command ring and all synchronization structures reside in host memory.
Their contents must be visible to the GPU before the RING_WPTR write:
the driver makes its writes visible with the operating system's DMA
synchronization (nothing on a cache-coherent platform, a cache clean on a
non-coherent platform; section 11.4), followed by a store barrier, then
the register write.

### 6.4 How the CP reads the ring

- On each doorbell the CP re-reads the line at RING_RPTR (it drops lines it
  fetched ahead). It fetches ahead only up to RING_WPTR.
- **Normal Packet Retirement**: `RING_RPTR` advances when the CP has parsed a command and copied its
  arguments to the units; the ring space before `RING_RPTR` may be reused.
- **Memory Management Retirement (`CMD_VM_UNMAP`)**: For `CMD_VM_UNMAP`, `RING_RPTR` advances ONLY after the targeted page table entries have been cleared and all internal GPU TLB invalidation acknowledgments have completed (section 11.2).
- **Physical Memory Reclaim**: Memory that commands refer to (vertices, textures, unmapped pages) is protected by fences, not by `RING_RPTR`. The host driver may safely unbind and recycle unmapped physical memory pages upon completion of a `CMD_FENCE` submitted after `CMD_VM_UNMAP`.

7. The command set
------------------

GHCI 1.x uses a structured command packet protocol. The driver records
packets into the shared primary command ring (Ring 0) in host or shared memory.

### 7.1 Packet Format

Every packet begins with a 32-bit header (`dword 0`):

| Bits | Field | Meaning |
| --- | --- | --- |
| [7:0] | `opcode` | Command opcode (section 7.2) |
| [15:8] | `dwords` | Total size of packet in dwords, including header (1..255) |
| [31:16] | `flags` | Command-specific flags (`0` when an opcode defines no header flags) |

Packets are 4-byte aligned and must not wrap across the ring boundary (the driver
pads to the end with `CMD_NOP` when the remaining space cannot hold the next
packet). Packets are processed in strict in-order sequence by the Command Processor.
For `CMD_NOP` (`0x00`), `dwords >= 1` is valid, payload dwords are ignored and may hold any value, and `CMD_NOP` is legal in both the primary ring and secondary buffers.

**Decode-Check Precedence & Fault Uniformity**: The CP applies decode checks in the following order:
1. Packet length / framing (`header.dwords == 0`, mismatch with fixed/computed length, or packet straddling ring/secondary-buffer boundary): `GHCI_FAULT_KIND_BAD_REG` (Kind 3).
2. Opcode unknown (`0x39` when `CAP_LOAD_CONST_BUFFER == 0`, `0x3A..0x3B`, `0x58..0x59` when `CAP_DISP_UNDERLAY == 0`, `>= 0x5A`, etc.) or forbidden in secondary buffer (`0x10..0x18`, `0x33..0x34`, `0x35` `flags[0]==1`, `0x50..0x59`): `INVALID_OP` (Kind 1) or `PROT_FAULT` (Kind 6) per §6.0.
3. `MMU == OFF` (when `CAP_MMU == 1`) with a GPU-VA command: `GHCI_FAULT_KIND_INVALID_OP` (Kind 1).
4. Capability absent (command or selected optional flag/feature whose capability bit is `0`): `GHCI_FAULT_KIND_KICK_ABSENT` (Kind 2). Exception: `const_base != 0` with `CAP_CONST_BASE == 0` is a reserved-bit violation of rule 5.
5. Reserved bits (`!= 0`), alignment violations, or out-of-range field values: `GHCI_FAULT_KIND_INVALID_OP` (Kind 1), unless a command's own description specifies another fault kind. Such packets and descriptors are never silently ignored. Every "MUST be `0`" or "reserved" field of a command packet, or of an in-memory structure that the device reads, is checked unless its description says "ignored".

### 7.2 Structured Command Opcodes

The canonical GHCI 1.1 structured command set is defined authoritatively by this specification (`ghci-1.1.md`), extending GHCI 1.0 (`ghci-1.0.md`) with backward compatibility. (See §1.5 regarding header synchronization status.)

| Opcode | Name | Size (dw) | Guard / Capability | Description |
|:---:|:---|:---:|:---|:---|
| `0x00` | `CMD_NOP` | 1+N | Mandatory | Padding / no-operation (used for ring boundary padding) |
| `0x10` | `CMD_VM_MAP` | 16 | Mandatory | Maps physical/IOVA pages into a session's (or all sessions') GPU VA space (with `CAP_MMU`), or records `PROT` ownership (`CAP_MMU == 0`); optional PT memory & completion record (primary ring only) |
| `0x11` | `CMD_VM_UNMAP` | 12 | Mandatory | Unmaps a virtual address range, invalidates TLB, and returns freed intermediate PT pages (with `CAP_MMU`), or clears `PROT` ownership (`CAP_MMU == 0`) (primary ring only) |
| `0x12` | `CMD_SESSION_OPEN` | 6 | `CAP_MMU` or `CAP_PROT` | Opens client session context (`0x0001..0xFFFE`) (primary ring only) |
| `0x13` | `CMD_SESSION_CLOSE` | 2 | `CAP_MMU` or `CAP_PROT` | Closes client session context and flushes TLBs (primary ring only) |
| `0x14` | `CMD_BIND_SESSION` | 2 | Mandatory | Sets active session ID (`0x0000..0xFFFE`) for subsequent commands |
| `0x15` | `CMD_QUERY_CAPS` | 5 | Mandatory | Writes capability block (including GHCI 1.1 `FMT2`) to host physical memory (primary ring only) |
| `0x16` | `CMD_FAULT_LOG_SETUP` | 7 | `CAP_MMU` or `CAP_PROT` | Configures or disables the 32B client fault log ring (primary ring only) |
| `0x17` | `CMD_VM_QUERY_PT_MEM` | 5 | `CAP_MMU` | Queries initial and intermediate page table memory sizes and alignments (primary ring only) |
| `0x18` | `CMD_MMU_ENABLE` | 6 | `CAP_MMU` | Initializes Session 0 page table and enables the MMU (primary ring only) |
| `0x20` | `CMD_BIND_PIPELINE` | 3 | `NUM_SU > 0` | Binds immutable 128-byte (or 256-byte extended) PSO via 64-bit GPU virtual address |
| `0x21` | `CMD_BIND_VERTEX_BUFFERS` | 2+4N | `NUM_SU > 0` | Binds $N$ vertex buffer arrays (`buffer_va`, `size`, `stride`) |
| `0x22` | `CMD_BIND_INDEX_BUFFER` | 4 | `NUM_SU > 0` | Binds index buffer (`buffer_va`, `index_type`) |
| `0x23` | `CMD_BIND_DESCRIPTOR_TABLE` | 4 | `NUM_SU > 0` | Binds texture (`32B`) or sampler (`16B`) descriptor table to set `0..7` (`TABLE_KIND`, `INVAL_CACHE`, `table_size_16b`) |
| `0x24` | `CMD_SET_VIEWPORT` | 1+6N (`7` for N=1) | `NUM_SU > 0` | Dynamic viewport rectangle(s) ($X, Y, W, H, \min Z, \max Z$); GHCI 1.1 multi-viewport & `SET_COUNT` via `header.flags` |
| `0x25` | `CMD_SET_SCISSOR` | 1+4N (`5` for N=1) | `NUM_SU > 0` | Dynamic scissor rectangle(s) ($X, Y, W, H$); GHCI 1.1 multi-scissor & `SET_COUNT` via `header.flags` |
| `0x26` | `CMD_SET_DYNAMIC_STATE` | 6 | `NUM_SU > 0` | Dynamic pipeline state override by `state_id` (GHCI 1.0 states + GHCI 1.1 Extended Dynamic State 1 & 2) |
| `0x27` | `CMD_DRAW` | 5 | `NUM_SU > 0` | Direct non-indexed primitive draw |
| `0x28` | `CMD_DRAW_INDEXED` | 6 | `NUM_SU > 0` | Indexed primitive draw |
| `0x29` | `CMD_DRAW_INDIRECT` | 7 or 8 | `CAP_INDIRECT_DRAW` (8 dw also `CAP_DRAW_INDIRECT_COUNT`) | MultiDrawIndirect (7 dw when `header.flags[1] == 0`; 8 dw with count buffer when `header.flags[1] == 1`) |
| `0x2A` | `CMD_DRAW_MESH_TASKS` | 4 | `CAP_MESH_SHADER` | Dispatches mesh workgroups ($X, Y, Z$) |
| `0x2B` | `CMD_BEGIN_RENDER_PASS` | 10 | `NUM_SU > 0` | Binds framebuffer via 192-byte `GhciRenderPassDesc` or 256-byte `GhciRenderPassDescExt` (D/S resolve, layered rendering) |
| `0x2C` | `CMD_END_RENDER_PASS` | 1 | `NUM_SU > 0` | Ends active render pass and executes attachment StoreOps and resolves |
| `0x2D` | `CMD_LOAD_CONST` | 3+N | `NUM_SU > 0` | Loads $N$ dwords into the constant bank |
| `0x2E` | `CMD_DISPATCH_INDIRECT` | 6 | `NUM_SU > 0 && CAP_INDIRECT_DRAW` | Indirect compute dispatch from GPU buffer |
| `0x2F` | `CMD_DISPATCH_BASE` | 7 | `NUM_SU > 0` | *(GHCI 1.1)* Direct compute workgroup dispatch with non-zero base offset (`base_group_x/y/z`, `group_count_x/y/z`) |
| `0x30` | `CMD_DISPATCH` | 4 | `NUM_SU > 0` | Direct compute workgroup dispatch ($X, Y, Z$; equivalent to `CMD_DISPATCH_BASE` with base `(0,0,0)`) |
| `0x31` | `CMD_BARRIER` | 4 | Mandatory | Pipeline stage barrier, cache flush/invalidation, drain |
| `0x32` | `CMD_EXECUTE_COMMANDS` | 4 | `CAP_SECONDARY_RING`| Direct execution of secondary command buffers (strictly 1 level) |
| `0x33` | `CMD_FENCE` | 6 | Mandatory | Monotonic 64-bit fence writeback & optional host IRQ |
| `0x34` | `CMD_WAIT_FENCE` | 5 | Mandatory | CP pauses ring until 64-bit fence condition passes |
| `0x35` | `CMD_WRITE_TIMESTAMP` | 4 | Mandatory | Writes 64-bit constant-rate `TIMESTAMP` counter to GPU VA or host memory |
| `0x36` | `CMD_BEGIN_QUERY` | 4 | `NUM_SU > 0` | Begins occlusion query sample counting (64-bit pool VA) |
| `0x37` | `CMD_END_QUERY` | 4 | `NUM_SU > 0` | Ends occlusion query sample counting (64-bit pool VA) |
| `0x38` | `CMD_BARRIER2` | 10 | `CAP_SYNC2` | *(GHCI 1.1 Optional)* Synchronization2 64-bit stage & access mask pipeline barrier |
| `0x39` | `CMD_LOAD_CONST_BUFFER` | 5 | `CAP_LOAD_CONST_BUFFER` | *(GHCI 1.1 Optional)* Loads up to the whole constant bank from GPU memory |
| `0x3C` | `CMD_WRITE_MEM` | 5 | Mandatory | Top-of-pipe or synchronous 32/64-bit write to session GPU VA |
| `0x40` | `CMD_COPY_BUFFER` | 8 | Mandatory (`CAP_BLT` HW; else CPFW SW) | 2D DMA buffer-to-buffer transfer (flags & burst align) |
| `0x41` | `CMD_COPY_IMAGE` | 11 | Mandatory (`CAP_BLT` HW; else CPFW SW) | 2D/3D image-to-image subresource slice transfer |
| `0x42` | `CMD_BLIT` | 12 | Mandatory (`CAP_BLT` HW + `CAP_BLT_SCALE` for scaling; else CPFW SW) | Image blit with scaling and format conversion |
| `0x43` | `CMD_FILL_BUFFER` | 5 | Mandatory (`CAP_BLT` HW; else CPFW SW) | Fills buffer range with 32-bit pattern (Clear; CPFW holds WDT on SW fill) |
| `0x44` | `CMD_RESOLVE_IMAGE` | 11 | `CAP_MSAA` | Resolves multisample (MSAA) attachment to 1x image |
| `0x45` | `CMD_COPY_BUFFER_TO_IMAGE`| 10 | Mandatory (`CAP_BLT` HW; else CPFW SW) | Transfers linear buffer data to optimal tiled image |
| `0x46` | `CMD_COPY_IMAGE_TO_BUFFER`| 10 | Mandatory (`CAP_BLT` HW; else CPFW SW) | Transfers optimal tiled image data to linear buffer |
| `0x50` | `CMD_DISP_SET` | 6 | `CAP_DISP` | Sets display enable/reset/test-pattern state via DSQ control queue (primary ring only) |
| `0x51` | `CMD_FLIP` | 10 | `CAP_DISP` | Queues Plane 0 (primary) or Plane 1 (cursor) scanout flip via DSQ flip queues (primary ring only) |
| `0x52` | `CMD_DISP_SET_MODE` | 8 | `CAP_DISP` | Validates or sets active display timing and pixel clock via DSQ control queue (primary ring only) |
| `0x53` | `CMD_DISP_QUERY_STATE` | 9 | `CAP_DISP` | Writes 128- or 192-byte `GhciDisplayState` snapshot via DSQ control queue (primary ring only) |
| `0x54` | `CMD_DISP_SET_CURSOR` | 4 | `CAP_DISP` | Sets hardware cursor position and visibility via DSQ cursor state queue (primary ring only) |
| `0x55` | `CMD_DISP_QUERY_MODES` | 9 | `CAP_DISP` | Queries fixed display modes (`GhciDisplayModesHeader` + `GhciDisplayModeDesc[]`, primary ring only) |
| `0x56` | `CMD_DISP_EVENT_SETUP` | 7 | `CAP_DISP` | Configures or disables the display event ring via DSQ control queue (primary ring only) |
| `0x57` | `CMD_DISP_I2C_XFER` | 10 | `CAP_DISP` | Performs DDC (EDID or sink I2C register) transfer via DSQ control queue (primary ring only) |
| `0x58` | `CMD_DISP_COMMIT` | 24 | `CAP_DISP_UNDERLAY` | Queues one atomic change of Plane 0 (primary), the underlay, or both, via DSQ primary plane queue (primary ring only) |
| `0x59` | `CMD_DISP_QUERY_PLANES` | 9 | `CAP_DISP_UNDERLAY` | Writes 64-byte `GhciDisplayPlaneCaps` via DSQ control queue (primary ring only) |

#### Command Scoping Matrix (Render Pass & Secondary Buffer Legality)

| Opcodes | Outside Render Pass | Inside Open Render Pass | Secondary Buffer (`0x32`) |
| :--- | :---: | :---: | :---: |
| `0x00` (`CMD_NOP`) | OK | OK | OK |
| `0x10..0x13`, `0x15..0x18` (VM / Session / Caps / MMU) | OK | OK (primary ring kernel ops) | `PROT_FAULT` (Kind 6) |
| `0x14` (`CMD_BIND_SESSION`) | OK | Implicitly closes RP & faults outgoing client session (§7.3) | `PROT_FAULT` (Kind 6) |
| `0x20..0x26` (Bind PSO/VB/IB/Desc, Viewport/Scissor, DynState), `0x2D` (`LOAD_CONST`), `0x39` (`LOAD_CONST_BUFFER`) | OK | OK | OK |
| `0x27..0x2A` (`CMD_DRAW*`, `CMD_DRAW_MESH_TASKS`) | `INVALID_OP` | OK | OK |
| `0x2B` (`CMD_BEGIN_RENDER_PASS`) | OK | `INVALID_OP` | OK (outside RP) |
| `0x2C` (`CMD_END_RENDER_PASS`) | No-op | OK | OK |
| `0x2E..0x30` (`CMD_DISPATCH*`) | OK | `INVALID_OP` | OK (outside RP) |
| `0x31`, `0x38` (`CMD_BARRIER`, `CMD_BARRIER2`) | OK | OK | OK |
| `0x32` (`CMD_EXECUTE_COMMANDS`) | OK | OK | `INVALID_OP` (nested) |
| `0x33..0x34` (`CMD_FENCE`, `CMD_WAIT_FENCE`) | OK | OK (`CMD_FENCE` orders prior memory writes without closing RP or materializing fast-clear metadata) | `PROT_FAULT` (Kind 6) |
| `0x35` (`CMD_WRITE_TIMESTAMP`, `flags[0]==0` GPU VA) | OK | OK | OK |
| `0x35` (`CMD_WRITE_TIMESTAMP`, `flags[0]==1` Host PA) | OK | OK | `PROT_FAULT` (Kind 6) |
| `0x36..0x37` (`CMD_BEGIN_QUERY`, `CMD_END_QUERY`), `0x3C` (`CMD_WRITE_MEM`) | OK | OK | OK |
| `0x40..0x46` (BLT / Copy / Blit / Fill / Resolve) | OK | `INVALID_OP` | OK (outside RP) |
| `0x50..0x59` (`CMD_FLIP`, `CMD_DISP_*`) | OK | OK | `PROT_FAULT` (Kind 6) |

Render-pass state, bound PSOs/buffers/descriptor tables, dynamic states, and any active occlusion query **persist** across the end of a secondary command buffer and across consecutive `CMD_EXECUTE_COMMANDS` packets of the same session.

### 7.3 Detailed Command Binary Specifications

#### `CMD_VM_MAP` (0x10)
Maps backing physical/IOVA pages into a session's GPU virtual address space, or into the address space of every session; without an MMU it records the session ownership of a physical range in the `PROT` table (16 dwords, 64 bytes, primary ring only) ([`include/ghci_cmd.h`](../include/ghci_cmd.h)):
- `dword 0`: Header (`opcode = 0x10`, `dwords = 16`, `flags = 0`)
- `dword 1`: `session_id` (`[15:0]`: `0x0000` Session 0, `0x0001..0xFFFE` client session, `0xFFFF` (`GHCI_SESSION_ALL`) all sessions; `[31:16]` reserved `0` — non-zero raises `GHCI_FAULT_KIND_INVALID_OP`)
- `dword 2`: `flags` (`[5:0]`: `GHCI_VM_FLAG_*` (`[0]` Read, `[1]` Write, `[2]` Exec, `[3]` Coherent, `[4]` WC, `[5]` Protected — requires `CAP_PROTECTED_MEMORY == 1`, else `GHCI_FAULT_KIND_KICK_ABSENT` (Kind 2); cannot be combined with `session_id == 0xFFFF`, `session_id == 0x0000`, non-protected sessions, or host-visible/PCIe memory when `MEM_VRAM_SIZE != 0`, else `GHCI_FAULT_KIND_INVALID_OP`); `[31:6]` reserved `0` — non-zero raises `GHCI_FAULT_KIND_INVALID_OP`; target memory is determined solely by `phys` per §11.3)
- `dword 3`: `reserved0` (`0`)
- `dword 4-5`: `gpu_va[63:0]` (4 KiB aligned GPU virtual address; MUST equal `phys` when `CAP_MMU == 0`; raises `GHCI_FAULT_KIND_INVALID_OP` if `gpu_va + size_bytes` overflows 64-bit unsigned arithmetic, or if: (a) `CAP_MMU == 1` and `gpu_va + size_bytes > 2^VA_BITS`; (b) `CAP_MMU == 0` and `gpu_va + size_bytes > 2^max(VA_BITS, 32)`; or (c) `CAP_MMU == 0 && CAP_PROT == 1` and `[gpu_va, gpu_va + size_bytes)` exceeds the `PROT` table's covered physical aperture — specifically, exceeds `MEM_HOST_LIMIT` when `CAP_BOOT_MEM == 1 && MEM_HOST_LIMIT != 0`, or exceeds the granule range backed by `PROT_TABLE` (`PROT_TABLE_BYTES` entries of $2^{\text{GRANULE\_LOG2}}$ bytes each, §11.6). When `CAP_MMU == 0 && CAP_PROT == 0`, the driver MUST pass only ranges lying within one contiguous unit-reachable flat range of §11.2 and outside permanently reserved `MEM_FW_VRAM`, while hardware is only required to enforce `gpu_va == phys`, alignment, and the non-overflowing `<= 2^max(VA_BITS, 32)` bound)
- `dword 6-7`: `phys[63:0]` (4 KiB aligned backing PA / IOVA / VRAM address; `phys + size_bytes` overflowing 64-bit unsigned arithmetic or exceeding $2^{\text{PA\_BITS}}$ raises `GHCI_FAULT_KIND_INVALID_OP`; the driver MUST keep `[phys, phys + size_bytes)` within one contiguous memory range of §11.3 and outside permanently reserved `MEM_FW_VRAM`)
- `dword 8-9`: `size_bytes[63:0]` (multiple of 4096 bytes, `> 0`; `0` or unaligned raises `INVALID_OP`)
- `dword 10-11`: `pt_mem_pa[63:0]` (`table_page_align`-aligned physical address of memory supplied for intermediate page tables; ignored when `pt_mem_bytes == 0`; must be `0` when `CAP_MMU == 0`)
- `dword 12`: `pt_mem_bytes` (`0`, or an integer multiple of `table_page_bytes`; non-multiples raise `GHCI_FAULT_KIND_INVALID_OP`; must be `0` when `CAP_MMU == 0`)
- `dword 13`: `reserved1` (`0`)
- `dword 14-15`: `comp_pa[63:0]` (32-byte aligned host PA / IOVA for 32-byte `GhciVmMapComp`; unaligned raises `INVALID_OP`)
- **Completion Record (`GhciVmMapComp`, 32 bytes, 32-byte aligned)**:
  - `0x00` (`u32`): `status` (`0 = OK`, `1 = NEED_PT_MEM`, `2 = COLLISION`, `3 = INVALID_SESSION`, `4 = NO_GRANT`, `5 = PROTECTED_MISMATCH`)
  - `0x04` (`u32`): `used_bytes` (bytes consumed from `pt_mem`; `0` if none needed, on non-OK status, or when `CAP_MMU == 0`)
  - `0x08` (`u32`): `required_bytes` (minimum bytes required when `status == NEED_PT_MEM`; `0` otherwise)
  - `0x0C` (`u32`): `required_align` (required alignment when `status == NEED_PT_MEM`; `0` otherwise)
  - `0x10..0x1F` (`u32[4]`): `reserved[4]` (`0`)
- **Meaning per Configuration** (the driver uses the same command in every configuration; §11.6):

  | Configuration | One session (`0x0000..0xFFFE`) | All sessions (`0xFFFF`) |
  | --- | --- | --- |
  | `CAP_MMU == 1` | Maps `[gpu_va, gpu_va + size_bytes)` to `phys` in that session's page table with `READ`, `WRITE`, `EXEC`, `COHERENT`, `WC`, and `PROTECTED` (`flags[5]`, only for protected client sessions `session.protected == 1`, in VRAM when `MEM_VRAM_SIZE != 0`) as given | Maps the range at the same `gpu_va` with the given flags in every session: Session 0, every open client session, and every client session opened later (`PROTECTED` forbidden -> `INVALID_OP`). Overlap with a mapping of any session is `COLLISION` |
  | `CAP_MMU == 0`, `CAP_PROT == 1` | `gpu_va == phys`. A client session becomes the owner of the range (`READ` only: read-only ownership (`RO`); `READ` + `WRITE`: writable ownership; under a protected client session `session.protected == 1`, taking ownership of an unowned range MUST set `flags[5] == 1` [`flags[5] == 0` raises `INVALID_OP`], while non-protected sessions MUST set `flags[5] == 0`). For Session 0 (`0x0000`) the range becomes kernel-only (no client owner; `PROTECTED` forbidden -> `INVALID_OP`). Overlaps follow the sharing rule below | `gpu_va == phys`. `READ` only: the range becomes `PUBLIC` (every session may read; only Session 0 may write). `PROTECTED` or `WRITE` -> `INVALID_OP` |
  | `CAP_MMU == 0`, `CAP_PROT == 0` | `INVALID_OP` (no protection mechanism exists, so a mapping limited to one session cannot be expressed) | `gpu_va == phys` and `flags` exactly `READ` + `WRITE`: accepted, changes nothing, and completes with `status = 0`. Anything else: `INVALID_OP` |

  - With `CAP_MMU == 0`, `gpu_va != phys`, non-zero `pt_mem_*`, any of `EXEC`, `COHERENT`, `WC`, or a map without `READ` raises `INVALID_OP` (never ignored). Without an MMU, instruction fetch cannot be blocked, so `READ` also permits instruction fetch; coherence is fixed by the configuration (§11.4). With `CAP_MMU == 1`, `READ` is NOT mandatory for all mappings: `READ` is required for secondary command buffers, PSOs, and descriptor tables, while shader code requires `EXEC` (write-only or exec-only maps are permitted for data/code respectively; `0xFFFF` collision checks apply symmetrically in both orders: per-session overlapping `0xFFFF` or `0xFFFF` overlapping per-session returns `COLLISION`). Mapping the same `phys` at multiple `gpu_va`s (aliasing) within or across non-protected sessions is permitted.
  - **Validation Ordering (`PROTECTED` vs. `INVALID_SESSION`)**: Static `flags` checks (`flags[31:6] != 0`, `flags[5]` when `CAP_PROTECTED_MEMORY == 0` -> `GHCI_FAULT_KIND_KICK_ABSENT`, `flags[5]` with `session_id == 0xFFFF` or `0x0000` -> `GHCI_FAULT_KIND_INVALID_OP`) are checked at decode per §7.1 priority order. Session state checks occur next: if `session_id` (`0x0001..0xFFFE`) is not open or has faulted, CP writes `GhciVmMapComp.status = 3 (INVALID_SESSION)` without faulting; if open, `flags[5] == 1` on a non-protected session (`session.protected == 0`) or non-VRAM `phys` (`MEM_VRAM_SIZE != 0`) raises `GHCI_FAULT_KIND_INVALID_OP`.
  - Sharing (`CAP_MMU == 0`, `CAP_PROT == 1`): a `READ`-only map of a range (or part of a range) owned by another client session consumes one grant entry (`PROT_CAPS[31:16]` `GRANTS`) that lets the mapping session read it (a non-protected session requesting read access to a `PROTECTED` range leaves mappings unchanged and writes `status = 5 (PROTECTED_MISMATCH)` without faulting); when no grant entry is free, CP changes nothing and writes `status = 4 (NO_GRANT)`. A map including `WRITE` that overlaps a range owned by another client session, or a Session 0 map that overlaps a client-owned range, is `COLLISION`. A `READ`-only map of a `PUBLIC` range needs no grant; a map including `WRITE` over a `PUBLIC` range is `COLLISION`.
- **Behavior & Non-Blocking Rules**:
  - Any unused remainder `[pt_mem_pa + used_bytes, pt_mem_pa + pt_mem_bytes)` is returned immediately to the driver (CP retains no internal pool).
  - If `pt_mem` is insufficient, CP leaves all mappings and PTEs unchanged and writes `status = 1 (NEED_PT_MEM)`, `required_bytes`, and `required_align`. CP does **not** stall the ring on `NEED_PT_MEM`; subsequent commands execute as if the mapping does not exist (accessing the VA raises `PAGE_FAULT`). `GhciVmPtMemInfo.init_pt_bytes` (reported by `CMD_VM_QUERY_PT_MEM`) is **constant from reset**; for `session_id == 0xFFFF`, the implementation must realize all-session mappings without growing per-session initial page table memory (for example via a shared all-session table, with any extra page table memory requested through `NEED_PT_MEM` on the `0xFFFF` `CMD_VM_MAP` itself).
  - `GhciVmMapComp` is visible to host memory before `CMD_VM_MAP` retires (observing completion of a subsequent `CMD_FENCE` guarantees `GhciVmMapComp` visibility; the driver MUST NOT read `GhciVmMapComp` before a subsequent fence completes, and MUST NOT reuse the same `comp_pa` for another in-flight `CMD_VM_MAP` or `CMD_VM_UNMAP` before reading and retiring the previous command's completion fence, because concurrent reuse overwrites the earlier status/used_bytes record). When `NEED_PT_MEM` or `NO_GRANT` is possible, the driver must wait for `status == OK` before submitting work that uses the mapping.
  - No upper bound on the page table memory (`NEED_PT_MEM`) or the unmap record size (`NEED_BUF`) is promised in advance; the re-issue protocol above is the only mechanism. This design assumes that the driver maps large heaps (rather than individual buffers) and sub-allocates them itself (GHCI 1.x has no vector `CMD_VM_MAP` form), so `CMD_VM_MAP` / `CMD_VM_UNMAP` occur only when a heap grows or shrinks and the extra fence round trip is not a bottleneck.
  - Virtual address / ownership collisions (`2 = COLLISION`), target sessions that are not open or have faulted (`3 = INVALID_SESSION`), grant exhaustion (`4 = NO_GRANT`), and state-dependent PA `PROTECTED` mismatches (`5 = PROTECTED_MISMATCH`, §11.6) are reported solely via `GhciVmMapComp.status` without modifying mappings or faulting the ring or session (§11.6). *(Erratum: `fw/atg3` Stage 1 raises `INVALID_OP` on PA `PROTECTED` mismatch; drivers SHOULD still track per-allocation protected state to avoid emitting conflicting maps.)*

#### `CMD_VM_UNMAP` (0x11)
Unmaps a virtual address range, drains in-flight accesses, invalidates TLBs, and returns freed intermediate page table memory via `GhciVmUnmapComp`; without an MMU it removes session ownership recorded by `CMD_VM_MAP` (12 dwords, 48 bytes, primary ring only):
- `dword 0`: Header (`opcode = 0x11`, `dwords = 12`, `flags = 0`)
- `dword 1`: `session_id` (`[15:0]`: `0x0000..0xFFFE`, or `0xFFFF` for a mapping made for all sessions; `[31:16]` reserved `0`)
- `dword 2`: `flags` (reserved, write `0`)
- `dword 3`: `reserved0` (`0`)
- `dword 4-5`: `gpu_va[63:0]` (4 KiB aligned; equal to the physical address when `CAP_MMU == 0`; enforces the same 64-bit non-overflow, `2^VA_BITS` / `2^max(VA_BITS, 32)`, and `PROT` table aperture bounds as `CMD_VM_MAP`, raising `GHCI_FAULT_KIND_INVALID_OP` on violation)
- `dword 6-7`: `size_bytes[63:0]` (multiple of 4096 bytes, `> 0`)
- `dword 8-9`: `comp_pa[63:0]` (64-byte aligned host PA / IOVA for `GhciVmUnmapComp`)
- `dword 10`: `comp_bytes` (`>= 64` and multiple of 64; violations raise `INVALID_OP`)
- `dword 11`: `reserved1` (`0`)
- **Completion Record (`GhciVmUnmapComp`, 16-byte header + 16-byte `GhciVmUnmapEntry[]`, minimum 64 bytes)**:
  - `0x00` (`u32`): `status` (`0 = OK`, `1 = NEED_BUF`, `2 = INVALID_SESSION`)
  - `0x04` (`u32`): `freed_count` (total number of freed intermediate PT units; always `0` when `CAP_MMU == 0`)
  - `0x08` (`u32`): `written_count` (entries written into `entries[]`)
  - `0x0C` (`u32`): `required_bytes` (`roundup(16 + 16 * freed_count, 64)` when `status == NEED_BUF`; `0` otherwise)
  - `entries[i]` (16 bytes): `{ uint64_t pa; uint32_t bytes; uint32_t reserved; }`
- If `(comp_bytes - 16) / 16 < freed_count`, CP leaves PTEs and TLBs unchanged (no unmap is performed) and writes `status = 1 (NEED_BUF)` with `freed_count` and `required_bytes`; the driver re-issues with a larger buffer. `GhciVmUnmapComp` is visible to host memory before `CMD_VM_UNMAP` retires (the driver MUST NOT read it before a subsequent `CMD_FENCE` completes, and MUST NOT reuse the same `comp_pa` for another in-flight `CMD_VM_MAP` or `CMD_VM_UNMAP` until the prior completion fence retires and the record has been read). Sessions that are not open or have faulted return `status = 2 (INVALID_SESSION)` without faulting (a faulted session's mappings are released only by `CMD_SESSION_CLOSE`).
- With `CAP_MMU == 1` and `session_id == 0xFFFF`, the all-session mapping is removed from every session.
- With `CAP_MMU == 0` and `CAP_PROT == 1`: for a client session, the session's ownership of the range is removed (the granules return to owner slot 0, kernel-only) and any grant the session holds for the range is released; for `0xFFFF`, `PUBLIC` is cleared; for `0x0000`, nothing changes. The change takes effect only after the earlier work of the affected session has finished; work submitted after the command retires sees the updated table.
- With `CAP_MMU == 0` and `CAP_PROT == 0`: `0xFFFF` completes with `status = 0` and changes nothing; any other `session_id` raises `INVALID_OP`.

#### `CMD_SESSION_OPEN` (0x12) & `CMD_SESSION_CLOSE` (0x13)
- `CMD_SESSION_OPEN` (6 dwords, 24 bytes, primary ring only):
  - `dword 0`: Header (`opcode = 0x12`, `dwords = 6`, `flags = 0`)
  - `dword 1`: `session_id` (`[15:0]`: `0x0001..0xFFFE`, a name chosen by the driver; `[31:16]` reserved `0`). `0x0000`, `0xFFFF`, a number that is already open (including a faulted session not yet closed; syndrome `0x0020`), or opening more than `MAX_SESSIONS` client sessions (§3.2.5 Word 14) raises `INVALID_OP`
  - `dword 2`: `flags` (`[0]` `GHCI_SESSION_FLAG_PROTECTED` — opens a protected client session, §11.6; requires `CAP_PROTECTED_MEMORY == 1`, else raises `GHCI_FAULT_KIND_KICK_ABSENT` (Kind 2); `[31:1]` reserved `0`, non-zero raises `GHCI_FAULT_KIND_INVALID_OP`)
  - `dword 3-4`: `init_pt_pa[63:0]` (`CAP_MMU == 1`: `init_pt_align`-aligned physical address for the session's initial PT, placed per §11.2, always required; `CAP_MMU == 0`: must be `0`)
  - `dword 5`: `init_pt_bytes` (`CAP_MMU == 1`: `>= info.init_pt_bytes`, always required; `CAP_MMU == 0`: must be `0`)
  - Requires `CAP_MMU == 1 || CAP_PROT == 1` (otherwise `KICK_ABSENT`); with `CAP_MMU == 1`, also `MMU == ON` (raises `INVALID_OP` if `MMU == OFF`).
  - CP maps the 16-bit session number to an internal slot (page table, `PROT` slot, fault tag); slot numbers are never visible to the host.
- `CMD_SESSION_CLOSE` (2 dwords, primary ring only):
  - `dword 0`: Header (`opcode = 0x13`, `dwords = 2`)
  - `dword 1`: `session_id` (`[15:0]`: `0x0001..0xFFFE`; `[31:16]` reserved `0`). `0x0000` and `0xFFFF` raise `INVALID_OP`; closing a number that is not open is a benign no-op (§11.6)
  - Requires `CAP_MMU == 1 || CAP_PROT == 1` (otherwise `KICK_ABSENT`). Closing the currently bound session first closes any open render pass (`StoreOp = DontCare`, no resolve, no fault report); afterwards GPU-work packets are consumed as NOPs until the next `CMD_BIND_SESSION`.

#### `CMD_BIND_SESSION` (0x14)
Sets active session context for subsequent draw/dispatch commands in ring (2 dwords, primary ring only):
- `dword 0`: Header (`opcode = 0x14`, `dwords = 2`)
- `dword 1`: `session_id` (`[15:0]`: `0x0000..0xFFFE`; `[31:16]` reserved `0`; `0xFFFF` raises `INVALID_OP`; when `CAP_MMU == 0 && CAP_PROT == 0`, only `0x0000` is valid and other values raise `INVALID_OP`)
- **State Reset, Drain & Render Pass Rule**: `CMD_BIND_SESSION` to the session already bound is a full bind. `CMD_BIND_SESSION` drains all earlier work (all units, including in-flight `ASYNC` BLT copies) and invalidates unit caches (`I$`, `L1D`, `T$`, CP descriptor and PSO prefetch buffers) before switching the active session and resetting all bound pipeline/draw state (active graphics/compute PSOs, vertex/index buffers, descriptor tables, viewport, scissor, dynamic state, `ycbcr_table_va = 0`, constant bank `= 0`, and any active query) to reset defaults; the driver re-emits state after every `CMD_BIND_SESSION`. If a render pass is open when `CMD_BIND_SESSION` executes, the CP first closes it implicitly as if `CMD_END_RENDER_PASS` had been issued with every `StoreOp = DontCare` and no resolve, then performs the bind; if the outgoing session is a client session (`0x0001..0xFFFE`), the outgoing session becomes faulted (`GHCI_FAULT_KIND_INVALID_OP`, syndrome `0x0002`, charged to the outgoing session, NEVER to Session 0); if the outgoing session is Session 0 (`0x0000`), it raises a fatal Session 0 `GHCI_FAULT_KIND_INVALID_OP`. Similarly, any session fault raised while a render pass is open implicitly closes that render pass in the same way.

#### `CMD_QUERY_CAPS` (0x15)
Writes up to `CAP_DWORDS` little-endian 32-bit capability dwords (`4 * CAP_DWORDS` bytes, where `CAP_DWORDS = FMT2_FIRST_REG + 2 * FMT_COUNT` in GHCI 1.1 Block Format Version 2, or `32 + FMT_COUNT` in GHCI 1.0 Version 1, §3.2.5) to host physical memory (5 dwords, 20 bytes, primary ring only), matching `GhciCmdQueryCaps` ([`include/ghci_cmd.h`](../include/ghci_cmd.h)):
- `dword 0`: Header (`opcode = 0x15`, `dwords = 5`, `flags = 0`)
- `dword 1`: `dst_pa_lo` (64-bit host physical address or IOVA [31:0]; strictly 64-byte aligned, `[5:0] == 0`)
- `dword 2`: `dst_pa_hi` (64-bit host physical address or IOVA [63:32])
- `dword 3`: `dst_bytes` (destination buffer size in bytes; must satisfy `dst_bytes >= 64 && (dst_bytes % 64) == 0`)
- `dword 4`: `reserved` (must be 0)
- **Privilege & Fault Rules**: Valid in the primary command ring only; executing `CMD_QUERY_CAPS` in a secondary buffer (`CMD_EXECUTE_COMMANDS`) raises `GHCI_FAULT_KIND_PROT_FAULT` (Kind 6). If `dst_pa_lo[5:0] != 0`, `dst_bytes < 64`, or `dst_bytes[5:0] != 0`, hardware raises `GHCI_FAULT_KIND_INVALID_OP` (Kind 1). Otherwise, hardware writes $\min(\text{dst\_bytes}, 4 \times \text{CAP\_DWORDS})$ bytes directly to host physical / IOVA space and does not write beyond that range. The host reads `Word 1[31:16]` (`CAP_DWORDS`) and, if `dst_bytes < 4 * CAP_DWORDS`, re-issues with a buffer of at least `roundup(4 * CAP_DWORDS, 64)` bytes.

#### `CMD_FAULT_LOG_SETUP` (0x16)
Configures or disables the 32-byte client session fault log ring (7 dwords, 28 bytes, primary ring only; requires `CAP_MMU == 1 || CAP_PROT == 1`, otherwise `KICK_ABSENT`, since without either there are no session faults) ([`include/ghci_cmd.h`](../include/ghci_cmd.h)):
- `dword 0`: Header (`opcode = 0x16`, `dwords = 7`, `flags`: `[0]` `ENABLE`, `[8]` `COMP_WRITE`, others `0`)
- `dword 1-2`: `ring_pa[63:0]` (32-byte aligned host PA / IOVA; ignored when `ENABLE == 0`)
- `dword 3`: `capacity_entries` (power of 2 `>= 2` when `ENABLE == 1`; `0` when `ENABLE == 0`)
- `dword 4`: `reserved` (`0`)
- `dword 5-6`: `comp_pa[63:0]` (8-byte aligned host PA / IOVA; ignored when `COMP_WRITE == 0`; PA `0` is valid when `COMP_WRITE == 1`)
- When `COMP_WRITE == 1`, after applying the configuration, CP writes the 64-bit `setup_next_seq` (`>= 1`) that will be assigned to the next fault record (`CTRL.RESET` disables the ring `ENABLE = 0` and resets the next assigned `seq` to `1`). Slot index is `slot = (seq - setup_next_seq) % capacity_entries`. See §10 for `GhciFaultRecord` (32 bytes; `session_id` is a 32-bit field whose `[15:0]` holds the 16-bit session ID and `[31:16]` is `0`) and bus-error handling.

#### `CMD_VM_QUERY_PT_MEM` (0x17)
Queries initial and intermediate page table memory sizes and alignments (5 dwords, 20 bytes, primary ring only; `CAP_MMU == 0` raises `KICK_ABSENT`):
- `dword 0`: Header (`opcode = 0x17`, `dwords = 5`, `flags = 0`)
- `dword 1-2`: `dst_pa[63:0]` (64-byte aligned host PA / IOVA)
- `dword 3`: `dst_bytes` (`>= 64` and multiple of 64; violations raise `INVALID_OP`)
- `dword 4`: `reserved` (`0`)
- GPU writes `min(dst_bytes, struct_bytes)` bytes of `GhciVmPtMemInfo` (64 bytes): `0x00` `struct_bytes` (`64`), `0x04` `reserved0` (`0`), `0x08` `init_pt_bytes`, `0x0C` `init_pt_align`, `0x10` `table_page_bytes`, `0x14` `table_page_align`, `0x18` `reserved1` (`0`), `0x1C` `reserved2` (`0`), `0x20..0x3F` `reserved[8]` (`0`).

#### `CMD_MMU_ENABLE` (0x18)
Initializes Session 0's initial page table and enables the MMU (6 dwords, 24 bytes, primary ring only; `CAP_MMU == 0` raises `KICK_ABSENT`; calling when `MMU == ON` raises `INVALID_OP`):
- `dword 0`: Header (`opcode = 0x18`, `dwords = 6`, `flags = 0`)
- `dword 1`: `flags` (reserved `0`)
- `dword 2-3`: `init_pt_pa[63:0]` (`init_pt_align`-aligned physical address for Session 0 initial PT, placed according to §11.2)
- `dword 4`: `init_pt_bytes` (`>= info.init_pt_bytes`)
- `dword 5`: `reserved` (`0`)
- CP initializes `[init_pt_pa, init_pt_pa + info.init_pt_bytes)` (initialized contents are implementation-defined), installs it for Session 0, invalidates all TLBs, enables the MMU (`MMU = ON`), and creates Session 0 (`0x0000`). Mappings made for all sessions (`0xFFFF`) apply to Session 0 like any other session.

#### `CMD_BIND_PIPELINE` (0x20)
Binds an immutable Pipeline State Object (`GhciPipelineState` or `GhciPipelineStateExt`, section 8.2).
The CP fetches the 128-byte (or 256-byte if `GhciPipelineState.flags[16]` `GHCI_PSO_FLAG_HAS_EXT_STAGES` is set in dw8) state structure
via DMA/AXI and configures the hardware pipeline in 1–2 cycles.

- `dword 0`: Header (`opcode = 0x20`, `dwords = 3`)
- `dword 1`: `pso_gpu_va[31:0]` (64-bit GPU VA; strictly 64-byte aligned for both standard 128-byte PSO and 256-byte GhciPipelineStateExt)
- `dword 2`: `pso_gpu_va[63:32]`
- **Independent Graphics and Compute Bind Points**:
  - The CP maintains two independent active pipeline state registers in hardware: `ACTIVE_GRAPHICS_PSO` and `ACTIVE_COMPUTE_PSO`.
  - When `CMD_BIND_PIPELINE` references a graphics PSO (requires **exactly one** of `vs_code_va != 0` or `ms_code_va != 0`, not both; and `has_ext_stages && (tcs_code_va != 0 || tes_code_va != 0 || gs_code_va != 0)` requires `vs_code_va != 0 && ms_code_va == 0`), it configures `ACTIVE_GRAPHICS_PSO`. Any other graphics stage combination (including FS-only `vs_code_va == 0 && ms_code_va == 0 && fs_code_va != 0`, both `vs_code_va` and `ms_code_va` non-zero, or GS/TCS/TES without `vs_code_va`) raises `GHCI_FAULT_KIND_INVALID_OP` (Kind 1).
  - When `CMD_BIND_PIPELINE` references a compute PSO (`cs_code_va != 0`), it configures `ACTIVE_COMPUTE_PSO`.
  - If both graphics stage VAs (including `fs_code_va`) and `cs_code_va` are non-zero, or if all code VAs are zero, the CP raises `GHCI_FAULT_KIND_INVALID_OP` (Kind 1).
  - Standalone Task shaders (`ts_code_va`) are not supported in GHCI 1.0 (`ms_code_va` addresses Mesh shaders; `SHADER_STAGES[0]` reads `0` in 1.0).
  - Binding a compute pipeline does NOT disturb, overwrite, or invalidate active graphics pipeline state, and vice versa. Subsequent `CMD_DRAW*` packets use `ACTIVE_GRAPHICS_PSO`, and `CMD_DISPATCH*` packets (`CMD_DISPATCH`, `CMD_DISPATCH_BASE`, `CMD_DISPATCH_INDIRECT`) use `ACTIVE_COMPUTE_PSO`.
- **Extended Stages Prefetch**:
  - The CP reads the first 128 bytes (two 64-byte bursts) containing core state. If `GhciPipelineState.flags[16]` (dw8, `has_ext_stages`) is 1, the CP issues an additional two 64-byte bursts to fetch dw32..63 (`GhciPipelineStateExt`), loading TCS, TES, and GS configuration registers.

#### `CMD_BIND_VERTEX_BUFFERS` (0x21)
Binds one or more contiguous vertex attribute stream buffers.

- `dword 0`: Header (`opcode = 0x21`, `dwords = 2 + 4 * binding_count`, `flags = 0`)
- `dword 1`: `[15:0] first_binding`, `[31:16] binding_count` (`first_binding + binding_count > 16` raises `GHCI_FAULT_KIND_INVALID_OP`; `binding_count == 0` is a benign no-op with `dwords == 2`)
- For each binding $i \in [0, \text{binding\_count}-1]$ (4 dwords each):
  - `dword 2 + 4*i`: `buffer_va[31:0]`
  - `dword 3 + 4*i`: `buffer_va[63:32]`
  - `dword 4 + 4*i`: `size_bytes`
  - `dword 5 + 4*i`: `stride_bytes` (32-bit dynamic stride in bytes, $0..4095$; `> 4095` and `!= 0xFFFFFFFF` raises `INVALID_OP`). Stride $0$ is explicitly valid (all vertices read the same attribute element). Setting `stride_bytes = 0xFFFFFFFF` (`GHCI_STRIDE_FROM_PSO`) makes the binding take the static default stride from the currently bound `ACTIVE_GRAPHICS_PSO.vertex_strides[first_binding + i]` for bindings $0..3$ (resolved at draw time so a subsequent graphics `CMD_BIND_PIPELINE` updates `FROM_PSO` slots); using `GHCI_STRIDE_FROM_PSO` on binding `>= 4` raises `GHCI_FAULT_KIND_INVALID_OP` (Kind 1).
- *Out-of-Bounds Vertex Fetch*: Vertex fetch operations that exceed a binding's `size_bytes` bound return `(0, 0, 0, 1)` (component 3 is `1.0f` [`0x3F800000`] for floating-point/normalized formats and `1` for integer formats; components `0..2` are `0`, matching Vulkan `robustBufferAccess`) to the shader registers without triggering a GPU MMU fault or halting execution.
  - The test covers the whole element: with `off = attribute offset + stride * n` (computed without 32-bit wrap), the element is out of bounds when `off + element_bytes > size_bytes`, even if only its last byte is outside. No byte of an out-of-bounds element is read from memory. A binding with `size_bytes == 0`, or one that was never bound, is out of bounds for every element.
  - Only the components that the format has are written (§12.10.3), so the fourth value `1` is visible only for a four-component format.
- *Element Selection*: `n` is the vertex index (operand `120`, §12.10.3) for a per-vertex attribute and the instance index including `first_instance` (operand `121`) for a per-instance attribute. A per-instance attribute advances once per instance; there is no other divisor.
- *Alignment*: `buffer_va`, the attribute offset, and the stride need no alignment; an element may start at any byte.

#### `CMD_BIND_INDEX_BUFFER` (0x22)
Binds the index buffer for indexed draw calls.

- `dword 0`: Header (`opcode = 0x22`, `dwords = 4`)
- `dword 1`: `buffer_va[31:0]` (aligned to the index element size: 2-byte aligned for `UINT16`, 4-byte aligned for `UINT32`; unaligned `buffer_va` raises `GHCI_FAULT_KIND_INVALID_OP`)
- `dword 2`: `buffer_va[63:32]`
- `dword 3`: `[15:0] index_type` (`0` = UINT16, `1` = UINT32; values `>= 2` raise `INVALID_OP`), `[31:16] reserved` (`0`)
- *Out-of-Bounds Index Fetch*: `CMD_BIND_INDEX_BUFFER` does not carry a `size_bytes` bound; out-of-bounds index fetches are undefined (no fault guarantee).
  - An index is read at `buffer_va + (first_index + n) * index_bytes`. `(first_index + index_count) * index_bytes` must not exceed `2^32`; beyond that the address that is read is undefined, but it stays a read by the bound session through its own address translation or protection.

#### `CMD_BIND_DESCRIPTOR_TABLE` (0x23)
Binds a texture (`32`-byte entries) or sampler (`16`-byte entries) descriptor table for graphics or compute draws/dispatches (4 dwords, 16 bytes) (§8.4, [`include/ghci_cmd.h`](../include/ghci_cmd.h)):

- `dword 0`: Header (`opcode = 0x23`, `dwords = 4`, `flags`: `[0]` `BIND_POINT` (`0 = Graphics`, `1 = Compute`), `[1]` `INVAL_CACHE` (`1` = invalidate CP descriptor and PSO prefetch buffers before subsequent draws/dispatches), `[2]` `TABLE_KIND` (`0` = Texture descriptor table with 32B elements, `1` = Sampler descriptor table with 16B elements), `[15:3]` reserved `0`)
- `dword 1`: `table_va[31:0]` (64-bit session GPU VA; 32B aligned when `TABLE_KIND == 0`, 16B aligned when `TABLE_KIND == 1`; `0` unbinds)
- `dword 2`: `table_va[63:32]`
- `dword 3`: `[15:0] set_index` (`0..7`; `>= 8` raises `GHCI_FAULT_KIND_INVALID_OP`), `[31:16] table_size_16b` (table size in 16-byte units; `0` when unbinding)
- **Argument Validation** (decode time, §7.1): each of the following raises `GHCI_FAULT_KIND_INVALID_OP`: `set_index >= 8`; reserved flags `flags[15:3] != 0`; `table_va` not 32-byte aligned (`table_va[4:0] != 0`) when `TABLE_KIND == 0` or not 16-byte aligned (`table_va[3:0] != 0`) when `TABLE_KIND == 1`; unbind (`table_va == 0`) with `table_size_16b != 0`.
- **Bounds, Null Descriptors & Cache Invalidation**:
  - Texture index `i` resolves to `tex_table_va[set] + i * 32`; if `tex_table_va[set] == 0` or `(i * 2 + 2) > tex_table_size_16b[set]`, it is treated as a null descriptor without faulting (`texl`/`texb`/`texf`/`texg` return `0, 0, 0, 0x3F800000`, `texsz*` returns `0`, and `texqlod` returns `0, 0, 0, 0`, §12.9).
  - Sampler index `j` resolves to `samp_table_va[set] + j * 16`; if `samp_table_va[set] == 0` or `(j + 1) > samp_table_size_16b[set]`, `texl`/`texb`/`texg`/`texqlod` treat it as a null descriptor without faulting (`texf` and `texsz*` ignore the sampler tables, §12.9).
  - CP descriptor and PSO prefetch buffers invalidation after modifying descriptor memory MUST use `CMD_BARRIER` (`0x31`) with `GHCI_BARRIER_FLAG_INVAL_DESCRIPTOR` (`flags[5] == 1`), `CMD_BARRIER2` (`0x38`, when `CAP_SYNC2 == 1`) with `cache_flags[5] == 1` or `AUTO_CACHE_OPS` + `DESCRIPTOR_READ`, or `CMD_BIND_DESCRIPTOR_TABLE` with `flags[1] INVAL_CACHE == 1` (`CMD_FENCE` has no cache-invalidation flag). `CMD_SESSION_CLOSE(s)` invalidates entries for session `s`, and `CTRL.RESET` invalidates all entries.

#### `CMD_SET_VIEWPORT` (0x24) & `CMD_SET_SCISSOR` (0x25)
Dynamic viewport and scissor state updates without pipeline recompilation. GHCI 1.1 extends `header.flags` (`hdr[31:16]`, always `0` in GHCI 1.0) to support multi-viewport / multi-scissor arrays and `vkCmdSetViewportWithCount` / `vkCmdSetScissorWithCount` (Extended Dynamic State 1), while remaining 100% bit-compatible with GHCI 1.0 single-viewport (`7` dwords) and single-scissor (`5` dwords) packets:

- **`CMD_SET_VIEWPORT` (`1 + 6 * count` dwords; `7` dwords = 28 bytes when `count == 1`)**:
  - `dword 0`: Header (`opcode = 0x24`, `dwords = 1 + 6 * count`):
    - `flags[3:0]`: `first_viewport` (`0..15`; `0` in GHCI 1.0)
    - `flags[7:4]`: `viewport_count_m1` (`0..15`, so `count = viewport_count_m1 + 1` in `1..16`; `0` in GHCI 1.0 -> `count = 1`)
    - `flags[8]`: `SET_COUNT` (`0` = preserve active viewport count [`vkCmdSetViewport`]; `1` = update `active_viewport_count = count` [`vkCmdSetViewportWithCount`], requires `first_viewport == 0`)
    - `flags[15:9]`: Reserved (`0`)
  - For each viewport $i \in [0, \text{count}-1]$ (`6` dwords per viewport, targeting slot `first_viewport + i`):
    - `dword 1 + 6*i`: `x` (float, viewport upper-left X)
    - `dword 2 + 6*i`: `y` (float, viewport upper-left Y)
    - `dword 3 + 6*i`: `width` (float, viewport width)
    - `dword 4 + 6*i`: `height` (float, viewport height; negative height flips Y per `VK_KHR_maintenance1`, §12.10.3)
    - `dword 5 + 6*i`: `min_depth` (float, minimum depth bound in [0.0, 1.0]; may be greater than `max_depth`)
    - `dword 6 + 6*i`: `max_depth` (float, maximum depth bound in [0.0, 1.0])
  - **Validation**: `header.dwords != 1 + 6 * count` raises `GHCI_FAULT_KIND_BAD_REG` (Kind 3). `first_viewport + count > MAX_VIEWPORTS` (where `MAX_VIEWPORTS = Word 15[7:4] + 1`), or `SET_COUNT == 1 && first_viewport != 0`, or a `min_depth` or `max_depth` outside `[0.0, 1.0]` (`-0.0` counts as `0.0`), raises `GHCI_FAULT_KIND_INVALID_OP` (Kind 1). `x`, `y`, `width`, and `height` are not checked (§12.13).

- **`CMD_SET_SCISSOR` (`1 + 4 * count` dwords; `5` dwords = 20 bytes when `count == 1`)**:
  - `dword 0`: Header (`opcode = 0x25`, `dwords = 1 + 4 * count`):
    - `flags[3:0]`: `first_scissor` (`0..15`; `0` in GHCI 1.0)
    - `flags[7:4]`: `scissor_count_m1` (`0..15`, so `count = scissor_count_m1 + 1` in `1..16`; `0` in GHCI 1.0 -> `count = 1`)
    - `flags[8]`: `SET_COUNT` (`0` = preserve active scissor count [`vkCmdSetScissor`]; `1` = update `active_scissor_count = count` [`vkCmdSetScissorWithCount`], requires `first_scissor == 0`)
    - `flags[15:9]`: Reserved (`0`)
  - For each scissor $i \in [0, \text{count}-1]$ (`4` dwords per scissor, targeting slot `first_scissor + i`):
    - `dword 1 + 4*i`: `x` (int32, scissor upper-left X)
    - `dword 2 + 4*i`: `y` (int32, scissor upper-left Y)
    - `dword 3 + 4*i`: `width` (uint32, scissor box width)
    - `dword 4 + 4*i`: `height` (uint32, scissor box height). The edges `x + width` and `y + height` are formed without wrapping, so a very large `width` or `height` reaches beyond every render target
  - **Validation**: `header.dwords != 1 + 4 * count` raises `GHCI_FAULT_KIND_BAD_REG` (Kind 3). `first_scissor + count > MAX_VIEWPORTS`, or `SET_COUNT == 1 && first_scissor != 0`, raises `GHCI_FAULT_KIND_INVALID_OP` (Kind 1).
  - **Multi-Viewport / Multi-Scissor Indexing**: After reset or `CMD_BIND_SESSION`, `active_viewport_count = 1`, `active_scissor_count = 1`, and every viewport and scissor slot (`0..15`) is initialized to all-zero (`0, 0, 0, 0, 0.0f, 0.0f` / `0, 0, 0, 0`). `active_viewport_count` and `active_scissor_count` are independent. Selecting a never-written slot uses the all-zero rectangle (nothing is drawn). When a primitive shader exports `VIEWPORT_INDEX` (`0x006`, §12.10.3) with value $v$, hardware selects viewport $v$ if $v < \text{active\_viewport\_count}$ (else `0`) and scissor $v$ if $v < \text{active\_scissor\_count}$ (else `0`).

#### `CMD_SET_DYNAMIC_STATE` (0x26)
Overrides fine-grained dynamic pipeline parameters using tagged state IDs (fixed 6 dwords, 24 bytes) ([`include/ghci_cmd.h`](../include/ghci_cmd.h)). GHCI 1.1 preserves all GHCI 1.0 `state_id` values (`0x01..0x04`, `0x07..0x0E`, `0x10`) verbatim and adds `0x05`, `0x11..0x16` for Vulkan 1.3 **Extended Dynamic State 1 & 2** (`VK_EXT_extended_dynamic_state{,2}`), and `0x17` (`GHCI_DYNAMIC_STATE_YCBCR_TABLE`, gated by `CAP_SAMPLER_YCBCR`):

- `dword 0`: Header (`opcode = 0x26`, `dwords = 6`, `flags = 0`)
- `dword 1`: `state_id` (`GHCI_DYNAMIC_STATE_*`)
- `dword 2..5`: Payload words according to `state_id`:
  - `0x01` (`GHCI_DYNAMIC_STATE_DEPTH_BIAS`, GHCI 1.0):
    - `dword 2`: `depth_bias_constant` (float; the formula of the bias is in §12.13)
    - `dword 3`: `depth_bias_slope` (float)
    - `dword 4`: `depth_bias_clamp` (float)
    - `dword 5`: `reserved` (0)
  - `0x02` (`GHCI_DYNAMIC_STATE_BLEND_CONSTANTS`, GHCI 1.0):
    - `dword 2..5`: `float blend_constants[4]` (R, G, B, A in IEEE fp32)
  - `0x03` (`GHCI_DYNAMIC_STATE_STENCIL_PARAMS`, GHCI 1.0):
    - `dword 2`: `[7:0] front_compare_mask`, `[15:8] front_write_mask`, `[23:16] front_reference`, `[31:24] reserved`
    - `dword 3`: `[7:0] back_compare_mask`, `[15:8] back_write_mask`, `[23:16] back_reference`, `[31:24] reserved`
    - `dword 4..5`: `reserved` (0)
  - `0x04` (`GHCI_DYNAMIC_STATE_LINE_WIDTH`, GHCI 1.0):
    - `dword 2`: `float line_width` (IEEE fp32, positive; values outside `[1.0, 15.9375]` or NaN are clamped to `[1.0, 15.9375]` [`<= 0.0f` or NaN treated as `1.0f`]; `PSO.raster_state[13:6]` has `1/16` (`0.0625`) granularity, and `0x04` rounds to Q8.8 `1/256` granularity; *erratum: ATG1 does not clamp `0x04` or `PSO.raster_state[13:6]` values `1..15` — a driver targeting ATG1 clamps `0x04` to `[1.0, 15.9375]` and `PSO.raster_state[13:6]` to `[16, 255]` except `0` which ATG1 treats as `1.0`*)
    - `dword 3..5`: `reserved` (0)
  - `0x05` (`GHCI_DYNAMIC_STATE_DEPTH_BOUNDS`, **GHCI 1.1**, EDS1 `vkCmdSetDepthBounds` / `vkCmdSetDepthBoundsTestEnable`):
    - `dword 2`: `float min_depth_bounds` (IEEE fp32; applied when `dword 4[0] == 1`)
    - `dword 3`: `float max_depth_bounds` (IEEE fp32; applied when `dword 4[0] == 1`)
    - `dword 4`: `update_mask_and_enable`:
      - `[0]`: `UPDATE_BOUNDS` (`1` = update `min_depth_bounds` and `max_depth_bounds` from `dword 2..3`)
      - `[1]`: `UPDATE_ENABLE` (`1` = update `depth_bounds_test_enable` from `dword 4[8]`)
      - `[7:2]`: Reserved (`0`)
      - `[8]`: `depth_bounds_test_enable` (`0` = disable, `1` = enable; when `UPDATE_ENABLE == 1` and `depth_bounds_test_enable == 1` with `EXT_CAP_FEATURE2[2] CAP_DEPTH_BOUNDS == 0`, raises `GHCI_FAULT_KIND_KICK_ABSENT`, Kind 2; setting `0` or leaving `UPDATE_ENABLE == 0` is always valid)
      - `[31:9]`: Reserved (`0`)
    - `dword 5`: `reserved` (0)
    - *ROP Depth Bounds Test Semantics*: When `depth_bounds_test_enable == 1`, ROP reads the currently stored depth value $z_{\text{stored}}$ from the bound depth attachment for each covered sample (prior to or alongside depth/stencil testing) and discards the sample unless $\text{min\_depth\_bounds} \le z_{\text{stored}} \le \text{max\_depth\_bounds}$ (inclusive). If $\text{min\_depth\_bounds} > \text{max\_depth\_bounds}$ or either bound is NaN, the test fails for all samples. If no depth attachment is bound in the active render pass, the depth bounds test passes unconditionally.
  - `0x07` .. `0x0E` (`GHCI_DYNAMIC_STATE_BLEND_ATTACHMENT_0` .. `_7`, GHCI 1.0):
    - `dword 2`: `uint32_t blend_state` (exact format matching `GhciPipelineState.blend_state` (dw11), applied independently to color attachment `state_id - 7` when `CAP_MRT_BLEND == 1`)
    - `dword 3..5`: `reserved` (0)
  - `0x10` (`GHCI_DYNAMIC_STATE_BORDER_COLOR_TABLE`, GHCI 1.0):
    - `dword 2`: `table_va_lo` (64-bit session GPU virtual address [31:0] of 16-entry × 16-byte = 256-byte border color table, 16-byte aligned)
    - `dword 3`: `table_va_hi` (64-bit session GPU virtual address [63:32])
    - `dword 4..5`: `reserved` (0)
  - `0x11` (`GHCI_DYNAMIC_STATE_RASTER_EXT`, **GHCI 1.1**, EDS1/EDS2 `vkCmdSetCullMode`, `vkCmdSetFrontFace`, `vkCmdSetRasterizerDiscardEnable`, `vkCmdSetDepthBiasEnable`):
    - `dword 2`: `update_mask` (`[0]` `UPDATE_CULL_MODE`, `[1]` `UPDATE_FRONT_FACE`, `[2]` `UPDATE_RASTERIZER_DISCARD_ENABLE`, `[3]` `UPDATE_DEPTH_BIAS_ENABLE`, `[31:4]` reserved `0`)
    - `dword 3`: `values` (matching `GhciPipelineState.raster_state` bit positions):
      - `[1:0]`: `cull_mode` (`0`: `NONE`, `1`: `FRONT`, `2`: `BACK`, `3`: `FRONT_AND_BACK`)
      - `[2]`: `front_face` (`0`: `CCW`, `1`: `CW`)
      - `[5]`: `depth_bias_enable` (`0`: disable, `1`: enable)
      - `[14]`: `rasterizer_discard_enable` (`0`: disable, `1`: enable)
      - All other bits (`[4:3]`, `[13:6]`, `[31:15]`): reserved (`0`)
    - `dword 4..5`: `reserved` (0)
  - `0x12` (`GHCI_DYNAMIC_STATE_PRIMITIVE_EXT`, **GHCI 1.1**, EDS1/EDS2 `vkCmdSetPrimitiveTopology`, `vkCmdSetPrimitiveRestartEnable`):
    - `dword 2`: `update_mask` (`[0]` `UPDATE_TOPOLOGY` [updates `(topology, adj_topology)` together], `[1]` `UPDATE_PRIMITIVE_RESTART_ENABLE`, `[31:2]` reserved `0`)
    - `dword 3`: `values` (matching `GhciPipelineState.flags` bit positions `[3:0]` plus optional GS adjacency selector in `[7:4]`):
      - `[2:0]`: `topology` (non-adjacency topologies when `[7:4] == 0`: `0`: `POINT`, `1`: `LINE`, `2`: `LINE_STRIP`, `3`: `TRIANGLE`, `4`: `TRIANGLE_STRIP`, `5`: `TRIANGLE_FAN`, `7`: `PATCH_LIST`; `6` raises `GHCI_FAULT_KIND_INVALID_OP`; `7` when `CAP_TESSELLATION == 0` raises `GHCI_FAULT_KIND_KICK_ABSENT`)
      - `[3]`: `primitive_restart_enable` (`0`: disable, `1`: enable)
      - `[7:4]`: `adj_topology` (`0`: hardware sets `PSO.flags[2:0] = topology`; at the draw, if the bound graphics PSO has a geometry shader and no tessellation stages, the geometry shader's input topology is `topology` (`0..5`); if it has tessellation stages, `gs_state.input_topology` of the PSO is used unchanged and `topology` MUST be `7`; `6`: `LINES_ADJ`, `7`: `LINE_STRIP_ADJ`, `8`: `TRIANGLES_ADJ`, `9`: `TRIANGLE_STRIP_ADJ`, matching `GhciPipelineStateExt.gs_state[3:0]`. When `adj_topology != 0`, a geometry shader MUST be bound and no tessellation stages may be bound at the next draw [else `INVALID_OP`], hardware sets `gs_state.input_topology = adj_topology` and leaves `flags[2:0]` unchanged; `adj_topology != 0` when `CAP_GEOMETRY_SHADER == 0` raises `GHCI_FAULT_KIND_KICK_ABSENT`; values outside `{0, 6, 7, 8, 9}`, or setting both `adj_topology != 0` and `topology[2:0] != 0`, raise `GHCI_FAULT_KIND_INVALID_OP`)
      - `[31:8]`: Reserved (`0`)
    - `dword 4..5`: `reserved` (0)
  - `0x13` (`GHCI_DYNAMIC_STATE_DEPTH_EXT`, **GHCI 1.1**, EDS1 `vkCmdSetDepthTestEnable`, `vkCmdSetDepthWriteEnable`, `vkCmdSetDepthCompareOp`):
    - `dword 2`: `update_mask` (`[0]` `UPDATE_DEPTH_TEST_ENABLE`, `[1]` `UPDATE_DEPTH_WRITE_ENABLE`, `[2]` `UPDATE_DEPTH_COMPARE_OP`, `[31:3]` reserved `0`)
    - `dword 3`: `values` (matching `GhciPipelineState.depth_stencil_state` bit positions):
      - `[0]`: `depth_test_enable` (`0`: disable, `1`: enable)
      - `[1]`: `depth_write_enable` (`0`: disable, `1`: enable)
      - `[4:2]`: `depth_compare_op` (`0`: `NEVER`, `1`: `LESS`, `2`: `EQUAL`, `3`: `LEQUAL`, `4`: `GREATER`, `5`: `NEQUAL`, `6`: `GEQUAL`, `7`: `ALWAYS`)
      - `[31:5]`: Reserved (`0`)
    - `dword 4..5`: `reserved` (0)
  - `0x14` (`GHCI_DYNAMIC_STATE_STENCIL_EXT`, **GHCI 1.1**, EDS1 `vkCmdSetStencilTestEnable`, `vkCmdSetStencilOp`):
    - `dword 2`: `update_mask` (`[0]` `UPDATE_STENCIL_TEST_ENABLE`, `[1]` `UPDATE_FRONT_OP`, `[2]` `UPDATE_BACK_OP`, `[31:3]` reserved `0`)
    - `dword 3`: `values` (matching `GhciPipelineState.depth_stencil_state` bit positions):
      - `[5]`: `stencil_test_enable` (`0`: disable, `1`: enable)
      - `[8:6]`: `front_fail_op` (`0..7`), `[11:9]`: `front_pass_op` (`0..7`), `[14:12]`: `front_depth_fail_op` (`0..7`), `[17:15]`: `front_compare_op` (`0..7`)
      - `[20:18]`: `back_fail_op` (`0..7`), `[23:21]`: `back_pass_op` (`0..7`), `[26:24]`: `back_depth_fail_op` (`0..7`), `[29:27]`: `back_compare_op` (`0..7`)
      - `[4:0]`, `[31:30]`: Reserved (`0`)
    - `dword 4..5`: `reserved` (0)
    - *Independent Front/Back Op Rule*: Upon `CMD_BIND_PIPELINE`, if `PSO.depth_stencil_state[30]` (`separate_back_stencil`) is `0`, hardware initializes internal back stencil ops equal to PSO front stencil ops; subsequent `0x14` packets with `UPDATE_FRONT_OP` or `UPDATE_BACK_OP` update only the masked face(s) and automatically enable independent front/back evaluation.
  - `0x15` (`GHCI_DYNAMIC_STATE_VERTEX_STRIDE`, **GHCI 1.1**, EDS1 `vkCmdBindVertexBuffers2` dynamic stride override):
    - `dword 2`: `[3:0]` `binding` (`0..15`), `[31:4]` reserved (`0`)
    - `dword 3`: `stride_bytes` (`0..4095`; `> 4095` raises `GHCI_FAULT_KIND_INVALID_OP`)
    - `dword 4..5`: `reserved` (0)
    - *Note*: `0x15` stores `stride_bytes` for slot `binding` whether or not a buffer is currently bound and clears any `GHCI_STRIDE_FROM_PSO` mode on that slot; a subsequent `CMD_BIND_VERTEX_BUFFERS` (`0x21`) overwrites it.
  - `0x16` (`GHCI_DYNAMIC_STATE_VIEWPORT_SCISSOR_COUNT`, **GHCI 1.1**, EDS1 dynamic count-only update):
    - `dword 2`: `update_mask` (`[0]` `UPDATE_VIEWPORT_COUNT`, `[1]` `UPDATE_SCISSOR_COUNT`, `[31:2]` reserved `0`)
    - `dword 3`: `[7:0]` `viewport_count` (`1..MAX_VIEWPORTS`), `[15:8]` `scissor_count` (`1..MAX_VIEWPORTS`), `[31:16]` reserved (`0`)
    - `dword 4..5`: `reserved` (0)
    - *Validation*: An updated count equal to `0` or `> MAX_VIEWPORTS` raises `GHCI_FAULT_KIND_INVALID_OP`.
  - `0x17` (`GHCI_DYNAMIC_STATE_YCBCR_TABLE`, **GHCI 1.1**, `CAP_SAMPLER_YCBCR`):
    - `dword 2`: `table_va_lo` (64-bit session GPU virtual address [31:0] of 16-entry × 64-byte = 1024-byte `GhciYcbcrConversionDesc` table, 64-byte aligned)
    - `dword 3`: `table_va_hi` (64-bit session GPU virtual address [63:32])
    - `dword 4..5`: `reserved` (0)
    - *Capability Gate*: Submitting `state_id = 0x17` when `CAP_SAMPLER_YCBCR == 0` raises `GHCI_FAULT_KIND_KICK_ABSENT` (Kind 2).
  - All unlisted `state_id` values (including `0x00`, `0x06`, `0x0F`, `>= 0x18`) raise `GHCI_FAULT_KIND_INVALID_OP` (Kind 1). For masked state IDs (`0x05`, `0x11..0x14`, `0x16`), `update_mask == 0` is a benign no-op; value bits whose corresponding `update_mask` bit is `0` are neither applied nor validated (no fault; software writes `0`).
- *Dynamic State Ownership, Reset Defaults & PSO Interaction (Normative Table)*:
  Within a session, all bound/dynamic state persists across ring submissions and across `CMD_EXECUTE_COMMANDS` entry/return until overridden or until `CMD_BIND_SESSION`. `CMD_BIND_SESSION` resets all state below to its Reset/Bind Default. Binding a **compute** PSO (`CMD_BIND_PIPELINE` with `cs_code_va != 0`) NEVER overwrites any graphics state. `ycbcr_table_va` applies to both Graphics and Compute bind points; modifying `GhciYcbcrConversionDesc` entries in place requires `INVAL_DESCRIPTOR` or `INVAL_TEX`.

  | State | Reset / `CMD_BIND_SESSION` Default | Overwritten by Graphics `CMD_BIND_PIPELINE`? |
  | :--- | :--- | :--- |
  | `ACTIVE_GRAPHICS_PSO` / `ACTIVE_COMPUTE_PSO` | Unbound (`0`) | Yes (Graphics or Compute respectively) |
  | `0x01` `depth_bias` | `{0.0f, 0.0f, 0.0f}` | No (preserved) |
  | `0x02` `blend_constants` | `{1.0f, 1.0f, 1.0f, 1.0f}` | No (preserved) |
  | `0x03` `stencil_params` (masks/refs) | `compare=0xFF`, `write=0xFF`, `ref=0x00` | No (preserved) |
  | `0x04` `line_width` | `1.0f` | Yes (from `PSO.dw9` `line_width`) |
  | `0x05` `depth_bounds` (`min`, `max`, `enable`) | `min=0.0f`, `max=1.0f`, `enable=0` | `min`/`max` preserved; `enable` set to `0` |
  | `0x07..0x0E` `blend_attachment[0..7]` | `0` (disabled, write mask `0`) | Yes: `PSO.dw11` is written to all eight attachments (`0..7`). With `CAP_MRT_BLEND == 1` the driver re-sends `0x08..0x0E` after a graphics bind for the attachments that differ; with `CAP_MRT_BLEND == 0`, `dw11` is the state of every attachment (§8.2) |
  | `0x10` `border_color_table` | `0` (unbound) | No (preserved) |
  | `0x11` `cull_mode`, `front_face`, `depth_bias_enable`, `rasterizer_discard` | `0` (`NONE`, `CCW`, `0`, `0`) | Yes (from `PSO.dw9`) |
  | `0x12` `topology`, `primitive_restart`, `adj_topology` | `0` (`POINT`, `0`, `0`) | Yes (from `PSO.dw8` & `PSO.dw39` `gs_state`) |
  | `0x13` `depth_test_enable`, `depth_write_enable`, `depth_compare_op` | `0` (`0`, `0`, `NEVER`) | Yes (from `PSO.dw10`) |
  | `0x14` `stencil_test_enable`, `front_op`, `back_op` | `0` | Yes (from `PSO.dw10`; copies front to back if `separate_back_stencil == 0`) |
  | `0x15` / `0x21` Vertex buffers & strides (`0..15`) | Unbound (`va=0`, `size=0`, `stride=0`) | No (preserved; `FROM_PSO` slots resolve from new `PSO.dw12` at draw) |
  | `0x22` Index buffer | Unbound (`va=0`, `type=0`) | No (preserved) |
  | `0x23` Descriptor tables (Gfx & Comp, sets `0..7`) | Unbound (`va=0`, `size=0`) | No (preserved) |
  | `0x24`/`0x25`/`0x16` Viewports/Scissors & counts | Slots `0..15` = all-zero; counts = `1` | No (preserved) |
  | `0x17` `ycbcr_table_va` | `0` (unbound) | No (preserved) |
  | `0x2D` / `0x39` Constant bank (all words) | `0` | No (preserved) |
  | `0x36`/`0x37` Active occlusion query | None active | No (preserved) |

  - **Capability Protection**: Submitting `state_id = 0x07..0x0E` when `CAP_MRT_BLEND == 0`, `state_id = 0x05` with `UPDATE_ENABLE == 1 && depth_bounds_test_enable == 1` when `CAP_DEPTH_BOUNDS == 0`, `state_id = 0x12` with `UPDATE_TOPOLOGY == 1 && topology == 7` when `CAP_TESSELLATION == 0`, or `state_id = 0x12` with `UPDATE_TOPOLOGY == 1 && adj_topology != 0` when `CAP_GEOMETRY_SHADER == 0` raises `GHCI_FAULT_KIND_KICK_ABSENT` (Kind 2).

#### `CMD_DRAW` (0x27) & `CMD_DRAW_INDEXED` (0x28)
Issues draw calls to the graphics pipeline.

- **Constant base (all draw and dispatch commands, `CAP_CONST_BASE == 1`)**: `header.flags[15:8]` = `const_base`, the first constant word of the command in units of 32 words (128 bytes), for `0x27`, `0x28`, `0x29`, `0x2A`, `0x2E`, `0x2F` and `0x30`. Inside the shaders of that draw or dispatch, `c0..c31` are the words `32 * const_base + 0..31` of the bank (§8.4). `const_base == 0` is the behavior without this field. The value belongs to the one command: it is not state, and the next command has its own. `32 * const_base >= CONST_BANK_DWORDS` raises `GHCI_FAULT_KIND_INVALID_OP` (Kind 1); the check is made at decode, also when the command draws or dispatches nothing. For `0x29` one value applies to every draw of the command. A change of `const_base` between commands never makes the device wait for earlier work.

- `CMD_DRAW`:
  - `dword 0`: Header (`opcode = 0x27`, `dwords = 5`, `flags[15:8] = const_base`, `flags[7:0] = 0`)
  - `dword 1`: `vertex_count`
  - `dword 2`: `instance_count` (1 for non-instanced)
  - `dword 3`: `first_vertex`
  - `dword 4`: `first_instance`
- `CMD_DRAW_INDEXED`:
  - `dword 0`: Header (`opcode = 0x28`, `dwords = 6`, `flags[15:8] = const_base`, `flags[7:0] = 0`)
  - `dword 1`: `index_count`
  - `dword 2`: `instance_count`
  - `dword 3`: `first_index`
  - `dword 4`: `vertex_offset` (signed 32-bit offset added to index values)
  - `dword 5`: `first_instance`
- **Vertex and Instance Numbers**: Instances are drawn in order, and inside an instance the vertices (or indices) are taken in order. `first_vertex + n`, `index + vertex_offset`, and `first_instance + i` are 32-bit sums that wrap. `UINT16` indices are zero-extended before `vertex_offset` is added.
- **Empty Draws**: `vertex_count == 0`, `index_count == 0`, or `instance_count == 0` is a no-op without a fault. A draw that has vertices but completes no primitive also ends normally and draws nothing.
- **Primitive Assembly**: §8.2 defines how the vertices form primitives and how primitive restart works.

#### `CMD_DRAW_INDIRECT` (0x29)
Executes hardware indirect draws (`CAP_INDIRECT_DRAW == 1`) with arguments read by the CP from GPU memory without host CPU intervention:

- **Standard Indirect Draw (7 dwords)**:
  - `dword 0`: Header (`opcode = 0x29`, `dwords = 7`, `flags[0]`: `0` = non-indexed `{ uint32_t vertex_count, instance_count, first_vertex, first_instance; }`, `1` = indexed `{ uint32_t index_count, instance_count, first_index, int32_t vertex_offset, first_instance; }`; `flags[1] = 0`)
  - `dword 1`: `buffer_va[31:0]` (64-bit indirect buffer GPU virtual address)
  - `dword 2`: `buffer_va[63:32]`
  - `dword 3`: `offset_bytes` (byte offset into buffer)
  - `dword 4`: `draw_count` (number of draws)
  - `dword 5`: `stride_bytes` (stride in bytes between draw parameters)
  - `dword 6`: `reserved` (must be 0)
- **Count Buffer Indirect Draw (8 dwords)**:
  - When count buffer is enabled (`header.flags[1] == 1`, requires `EXT_CAP_FEATURE2[5] CAP_DRAW_INDIRECT_COUNT == 1` on GHCI 1.1; when `CAP_DRAW_INDIRECT_COUNT == 0`, raises `GHCI_FAULT_KIND_KICK_ABSENT`):
  - `dword 0`: Header (`opcode = 0x29`, `dwords = 8`, `flags[0]`: 0 = non-indexed, 1 = indexed; `flags[1] = 1` selects 8-dword count-buffer form)
  - `dword 1-2`: `buffer_va[63:0]`
  - `dword 3`: `offset_bytes`
  - `dword 4`: `max_draw_count`
  - `dword 5`: `stride_bytes`
  - `dword 6-7`: `count_buffer_va[63:0]` (64-bit count buffer GPU VA; CP executes $\min(*\text{count\_buffer\_va}, \text{max\_draw\_count})$ draws)
- **Alignment, Stride & Edge Validation**: `offset_bytes` must be 4-byte aligned, `count_buffer_va` (when `header.flags[1] == 1`) must be 4-byte aligned, and `header.flags[7:2]` must be `0` (`header.flags[15:8]` is `const_base`). When `draw_count == 0` (or `max_draw_count == 0`, or `*count_buffer_va == 0`), the command is a no-op and `stride_bytes` is ignored. When `draw_count > 1` (or `max_draw_count > 1`), `stride_bytes` must be 4-byte aligned and `>= 16` (non-indexed) or `>= 20` (indexed); when `draw_count == 1`, `stride_bytes` is ignored (drivers substitute `0` if unaligned). Any violation raises `GHCI_FAULT_KIND_INVALID_OP` (Kind 1). The CP reads indirect arguments at the L2 point of coherence after all earlier work drained by a preceding barrier completes (not from SU L1D).
- **Note on `dword 6`**: In the 7-dword form (`flags[1] == 0`), `dword 6` is reserved (`0`); in the 8-dword form (`flags[1] == 1`), `dword 6..7` hold `count_buffer_va[63:0]`.

#### `CMD_DRAW_MESH_TASKS` (0x2A)
Dispatches mesh shader workgroups (4 dwords, 16 bytes):
- `dword 0`: Header (`opcode = 0x2A`, `dwords = 4`, `flags[15:8] = const_base`, `flags[7:0] = 0`)
- `dword 1`: `group_count_x` (`0` = no-op; `> 65535` raises `GHCI_FAULT_KIND_INVALID_OP`)
- `dword 2`: `group_count_y` (`0` = no-op; `> 65535` raises `GHCI_FAULT_KIND_INVALID_OP`)
- `dword 3`: `group_count_z` (`0` = no-op; `> 65535` raises `GHCI_FAULT_KIND_INVALID_OP`)

#### `CMD_BEGIN_RENDER_PASS` (0x2B)
Configures framebuffer attachments and hardware clear operations for a render pass (10 dwords, 40 bytes), matching `GhciCmdBeginRenderPass` ([`include/ghci_cmd.h`](../include/ghci_cmd.h)):

- `dword 0`: Header (`opcode = 0x2B`, `dwords = 10`)
- `dword 1`: `render_pass_desc_va_lo` (64-bit GPU virtual address of 192-byte `GhciRenderPassDesc` [31:0], or 256-byte `GhciRenderPassDescExt` when `rp_flags[0] == 1`, 64-byte aligned)
- `dword 2`: `render_pass_desc_va_hi` (64-bit GPU virtual address [63:32])
- `dword 3`: `render_area_offset` (`[15:0] x`, `[31:16] y`)
- `dword 4`: `render_area_extent` (`[15:0] width`, `[31:16] height`)
- `dword 5`: `color_clear_rgba` (Clear color for attachment 0 when `clear_color_table_va == 0`: packed `RGBA8` converted for the formats with `<= 8` bits/channel and for the packed formats `0x01..0x07`; raw 32-bit value for single-channel `R32_*`; every other format, i.e. `R16_*`, `RG16*`, `RGBA16*`, `RG32*`, and `RGBA32*`, requires `clear_color_table_va != 0` and raises `GHCI_FAULT_KIND_INVALID_OP` if `clear_color_table_va == 0`; conversion rules in §8.4)
- `dword 6`: `depth_clear_value` (32-bit IEEE fp32 depth clear value, converted to the depth attachment's format)
- `dword 7`: `stencil_clear_value` (`[7:0]` stencil clear value)
- `dword 8`: `flags` / `clear_flags` (Hardware clear bitmask and execution flags; `[15:10]` and `[31:17]` reserved `0`):
  - `[7:0]` `CLEAR_COLOR[0..7]`: 1 = execute hardware clear on corresponding color attachment 0..7 (within `render_area`)
  - `[8]` `CLEAR_DEPTH`: 1 = execute hardware clear on depth buffer using `depth_clear_value` (within `render_area`)
  - `[9]` `CLEAR_STENCIL`: 1 = execute hardware clear on stencil buffer using `stencil_clear_value` (within `render_area`)
  - `[16]` `FLAGS_INLINE_SECONDARY`: Advisory/legacy flag (`CMD_EXECUTE_COMMANDS` is permitted inside an open render pass regardless of bit 16)
- `dword 9`: `reserved` (must be 0)

#### `CMD_END_RENDER_PASS` (0x2C)
Ends active render pass and triggers attachment resolve and store operations (1 dword; when no render pass is open, `CMD_END_RENDER_PASS` is a benign no-op):
- `dword 0`: Header (`opcode = 0x2C`, `dwords = 1`, `flags = 0`)

#### `CMD_LOAD_CONST` (0x2D)
Loads constant dwords directly into the on-chip shader constant bank, words `0 .. CONST_BANK_DWORDS - 1` (3+N dwords):
- `dword 0`: Header (`opcode = 0x2D`, `dwords = 3 + count_dwords`, `flags`: `[0]` `INLINE_UNIFORM_BLOCK` — requires `CAP_INLINE_UNIFORM_BLOCK == 1`, else `GHCI_FAULT_KIND_KICK_ABSENT`; `[15:1]` reserved `0`). `flags[0] == 1` only extends `count_dwords` up to `64` (256 bytes); all other semantics are identical to `flags[0] == 0`.
- `dword 1`: `offset_dwords` (start index in the constant bank, `0 .. CONST_BANK_DWORDS - 1`)
- `dword 2`: `count_dwords` (number of constant dwords: `1..32` when `flags[0] == 0`, or `1..64` [up to `256` bytes] when `flags[0] == 1` and `CAP_INLINE_UNIFORM_BLOCK == 1`)
- `dword 3 .. 2 + count_dwords`: `data[count_dwords]`
- `count_dwords` outside the allowed range (`1..32`, or `1..64` with `flags[0] == 1`) or `offset_dwords + count_dwords > CONST_BANK_DWORDS` raises `GHCI_FAULT_KIND_INVALID_OP` (Kind 1); a header `dwords` field different from `3 + count_dwords` raises `GHCI_FAULT_KIND_BAD_REG` (Kind 3, §7.1).
- The constant bank is a single bank shared by the graphics and compute bind points (it is not per bind point; §8.4). `CMD_LOAD_CONST` affects only draws and dispatches submitted after it; earlier draws and dispatches, even if still executing, observe the values from before the load.

#### `CMD_DISPATCH_INDIRECT` (0x2E)
Dispatches compute workgroups using parameters read from GPU memory at the L2 point of coherence (6 dwords, 24 bytes):
- `dword 0`: Header (`opcode = 0x2E`, `dwords = 6`, `flags[15:8] = const_base` (see `CMD_DRAW`), `flags[7:0] = 0`)
- `dword 1`: `buffer_va[31:0]` (64-bit GPU VA of `{ uint32_t x, y, z; }` indirect dispatch arguments)
- `dword 2`: `buffer_va[63:32]`
- `dword 3`: `offset_bytes` (Byte offset into buffer, 4-byte aligned; unaligned raises `GHCI_FAULT_KIND_INVALID_OP`)
- `dword 4`: Reserved (0)
- `dword 5`: Reserved (0)
- If any read dimension `x, y, z` is `0`, the dispatch is a no-op; if any dimension exceeds `65535`, the CP raises `GHCI_FAULT_KIND_INVALID_OP` (Kind 1) charged to the bound session.

#### `CMD_DISPATCH_BASE` (0x2F) *(GHCI 1.1)*
Dispatches compute workgroups with non-zero starting workgroup IDs (`vkCmdDispatchBase`, Vulkan 1.1 Core; 7 dwords, 28 bytes; requires `NUM_SU > 0`, valid in primary ring and secondary command buffers):

- `dword 0`: Header (`opcode = 0x2F`, `dwords = 7`, `flags[15:8] = const_base` (see `CMD_DRAW`), `flags[7:0] = 0`)
- `dword 1`: `base_group_x` (`uint32_t`, starting workgroup ID X)
- `dword 2`: `base_group_y` (`uint32_t`, starting workgroup ID Y)
- `dword 3`: `base_group_z` (`uint32_t`, starting workgroup ID Z)
- `dword 4`: `group_count_x` (`uint32_t`, number of workgroups in X)
- `dword 5`: `group_count_y` (`uint32_t`, number of workgroups in Y)
- `dword 6`: `group_count_z` (`uint32_t`, number of workgroups in Z)
- **Execution & Built-in Operand Semantics**:
  - Launches `group_count_x × group_count_y × group_count_z` workgroups. If any `group_count_* == 0`, no workgroups are launched (benign no-op).
  - For each dispatched workgroup `(gx, gy, gz)` with $0 \le g_k < \text{group\_count}_k$, GSI1 built-in operands `106..108` (`wgx`, `wgy`, `wgz`, corresponding to SPIR-V `WorkgroupId`) deliver `(base_group_x + gx, base_group_y + gy, base_group_z + gz)`.
  - GSI1 built-in operands `115..117` (`nwgx`, `nwgy`, `nwgz`, corresponding to SPIR-V `NumWorkgroups`) deliver `(group_count_x, group_count_y, group_count_z)` (the dispatch grid extent, NOT `base + count`, matching the Vulkan specification).
  - **Bounds Validation**: Evaluated unconditionally at decode time on all three axes $k \in \{x, y, z\}$ (even when another axis has `group_count_* == 0`) using 64-bit unsigned arithmetic to prevent 32-bit wraparound: `(uint64_t)base_group_k + (uint64_t)group_count_k > 65535` raises `GHCI_FAULT_KIND_INVALID_OP` (Kind 1). `CMD_DISPATCH` (`0x30`) is strictly equivalent to `CMD_DISPATCH_BASE(0, 0, 0, group_count_x, group_count_y, group_count_z)`.

#### `CMD_DISPATCH` (0x30)
Dispatches compute workgroups (equivalent to `CMD_DISPATCH_BASE` with `base_group_x/y/z = 0`).

- `dword 0`: Header (`opcode = 0x30`, `dwords = 4`, `flags[15:8] = const_base` (see `CMD_DRAW`), `flags[7:0] = 0`)
- `dword 1`: `group_count_x`
- `dword 2`: `group_count_y`
- `dword 3`: `group_count_z`

#### `CMD_BARRIER` (0x31)
Enforces execution ordering and cache/TLB consistency between pipeline stages (4 dwords, 16 bytes).

- `dword 0`: Header (`opcode = 0x31`, `dwords = 4`, `flags = 0`)
- `dword 1`: `src_stage_mask` (GHCI pipeline stages to drain before proceeding: VF 0x1, VS 0x2, FS 0x4, CS 0x8, ROP 0x10, BLT 0x20, TCS 0x40, TES 0x80, GS 0x100, bit 9 reserved `0` [formerly TS], MS 0x400, `[31:11]` reserved `0`; `0` drains nothing)
- `dword 2`: `dst_stage_mask` (GHCI pipeline stages blocked until barrier resolves; same stage bitmask encoding, `[31:11]` reserved `0`, bit 9 reserved `0`)
- `dword 3`: `flags` (Cache flush/invalidation and execution stall operations, matching `include/ghci_cmd.h`; `[31:8]` reserved `0`; executed in order: drain `src_stage_mask` / `WAIT_IDLE`, then flush `FLUSH_L1_DATA` / `FLUSH_L2`, then invalidate `INVAL_*`):
  - `bit 0`: `GHCI_BARRIER_FLAG_WAIT_IDLE` (0x1) — Complete pipeline stall until all in-flight units are idle
  - `bit 1`: `GHCI_BARRIER_FLAG_INVAL_ICACHE` (0x2) — Invalidate shader instruction cache
  - `bit 2`: `GHCI_BARRIER_FLAG_INVAL_TEX` (0x4) — Invalidate texture cache
  - `bit 3`: `GHCI_BARRIER_FLAG_FLUSH_L1_DATA` (0x8) — Flush dirty lines in L1 data cache to memory/L2
  - `bit 4`: `GHCI_BARRIER_FLAG_INVAL_L1_DATA` (0x10) — Invalidate L1 data cache
  - `bit 5`: `GHCI_BARRIER_FLAG_INVAL_DESCRIPTOR` (0x20) — Invalidate internal CP descriptor and PSO prefetch buffers
  - `bit 6`: `GHCI_BARRIER_FLAG_FLUSH_L2` (0x40) — Flush Shared L2 Cache dirty lines to memory
  - `bit 7`: `GHCI_BARRIER_FLAG_INVAL_L2` (0x80) *(GHCI 1.1)* — Write back dirty L2 lines, then discard all L2 lines (used when host writes L2-cached memory; not needed on discrete host memory that bypasses L2, §11.5)

#### `CMD_EXECUTE_COMMANDS` (0x32)
Zero-copy secondary command buffer execution optimized for UMA and multi-threaded
command recording. Requires `DEVICE_CAPS[4]` (`CAP_SECONDARY_RING == 1`);
executing `CMD_EXECUTE_COMMANDS` when `CAP_SECONDARY_RING == 0` raises
`GHCI_FAULT_KIND_KICK_ABSENT` (Kind 2), charged to the currently bound session
per §3.3 (fatal Session 0 fault if Session 0 is bound; isolated client session
fault if a client session `0x0001..0xFFFE` is bound). The CP pauses execution
of the primary ring, traverses the secondary command buffer in memory, and
resumes when complete.

- **Strict 1-Level Nesting**: The CP supports calling secondary command buffers from the primary ring only. Calling `CMD_EXECUTE_COMMANDS` from within a secondary command buffer is strictly prohibited by hardware (trapped as `GHCI_FAULT_KIND_INVALID_OP`, syndrome `0x0001`).
- `dword 0`: Header (`opcode = 0x32`, `dwords = 4`)
- `dword 1`: `secondary_ring_va[31:0]` (64-byte aligned)
- `dword 2`: `secondary_ring_va[63:32]`
- `dword 3`: `command_dwords` (Length of secondary stream, `0..2^32 - 1` bounded per-packet by WDT; `command_dwords == 0` is a no-op)
- **Edge Cases & Coherence**:
  - The CP's fetch of the secondary buffer sees host writes made before the `RING_WPTR` doorbell when that memory is coherent by the table of §11.5.
  - The buffer `[secondary_ring_va, secondary_ring_va + command_dwords * 4)` MAY span multiple contiguous virtual mappings; any unmapped 4 KiB page reached during fetch raises `GHCI_FAULT_KIND_PAGE_FAULT` (charged to the bound session).
  - A packet whose `header.dwords` extends past the end of `command_dwords` raises `GHCI_FAULT_KIND_BAD_REG` (Kind 3), charged to the currently bound session (client fault if bound to a client session; remaining dwords are discarded).
  - A memory translation or protection fault while fetching the secondary command buffer raises `GHCI_FAULT_KIND_PAGE_FAULT` or `GHCI_FAULT_KIND_PROT_FAULT` charged to the currently bound session.

#### `CMD_FENCE` (0x33)
Emits a 64-bit sequence counter to memory upon completion of all earlier work (6 dwords, 24 bytes).

- `dword 0`: Header (`opcode = 0x33`, `dwords = 6`)
- `dword 1`: `fence_addr[31:0]` (64-bit host PCIe DMA address or local DRAM PA, 8-byte aligned)
- `dword 2`: `fence_addr[63:32]`
- `dword 3`: `fence_seq[31:0]` (64-bit sequence value)
- `dword 4`: `fence_seq[63:32]`
- `dword 5`: `flags` (matching `include/ghci_cmd.h`; `[31:3]` reserved `0`):
  - `[0]`: `GHCI_FENCE_FLAG_IRQ` (0x1) — Raise `GHCI_IRQ_FENCE` (`IRQ_STATUS[0]`) upon completion
  - `[1]`: `GHCI_FENCE_FLAG_MEM_WRITE` (0x2) — Write 64-bit sequence counter `fence_seq` to memory at `fence_addr` as a single atomic 64-bit write. If bit 1 is 0, memory write is omitted (`fence_addr` is ignored)
  - `[2]`: `GHCI_FENCE_FLAG_HOST_FLUSH` (0x4) — Flush GPU dirty caches to host/system memory before signaling fence (`0` = visible to GPU agents / L2 point of coherence; `1` = visible to host and system memory). The driver MUST set `HOST_FLUSH` on fences polled by the host.
  - A `CMD_FENCE` with both `IRQ == 0` and `MEM_WRITE == 0` still acts as a full pipeline synchronization point (draining prior work and flushing caches if `HOST_FLUSH == 1`).
- *Address Routing*: For host synchronization, `fence_addr` is a 64-bit host physical DMA address / IOVA in host memory routed to the host PCIe AXI bus across full `PA_BITS` (`40` or `48` bits per `PA_BITS_ENC`) (or constrained below `MEM_HOST_LIMIT` when non-zero). Addresses within $[\text{MEM\_VRAM\_BASE}, \text{MEM\_VRAM\_BASE} + \text{MEM\_VRAM\_SIZE})$ route to local VRAM for internal GPU-side synchronization; addresses outside that range route to host memory (§11.3). The host does not poll local VRAM fences through the BAR window.

#### `CMD_WAIT_FENCE` (0x34)
CP pauses ring execution until memory fence value satisfies condition (5 dwords, 20 bytes).

- `dword 0`: Header (`opcode = 0x34`, `dwords = 5`, `flags = 0`)
- `dword 1`: `fence_addr[31:0]` (64-bit host DMA PA or local DRAM PA, 8-byte aligned; unaligned raises `GHCI_FAULT_KIND_INVALID_OP`)
- `dword 2`: `fence_addr[63:32]`
- `dword 3`: `wait_value[31:0]` (64-bit comparison threshold)
- `dword 4`: `wait_value[63:32]`
- *Address Routing*: `fence_addr` physical routing follows the identical rules as `CMD_FENCE`: addresses within $[\text{MEM\_VRAM\_BASE}, \text{MEM\_VRAM\_BASE} + \text{MEM\_VRAM\_SIZE})$ route to local VRAM for internal GPU-side synchronization, and addresses outside that range route to host memory (§11.3).
- **Signed 64-Bit Comparison Condition**:
  $$\text{(int64\_t)}(\text{current\_seq} - \text{wait\_seq}) \ge 0$$
  This protects against 64-bit sequence number wrap-around and guarantees proper monotonically increasing synchronization ordering. The CP reads the 64-bit value in one atomic bus read.
- **Polling Interval, Scheduling & Deadlock Rules**:
  The CP re-reads the waited memory address (bypassing GPU L1/L2 caches) at a minimum interval of `64` `GCLK` cycles (implementations may back off to longer intervals to reduce bus traffic). `CMD_WAIT_FENCE` blocks **all sessions** on the ring while waiting; the host may always end a wait on host memory by writing a satisfying value to `fence_addr`. Asserting `CTRL.HALT` during `CMD_WAIT_FENCE` enters `HALTED` with the wait still pending. Drivers MUST use `CMD_WAIT_FENCE` only for bounded waits; inter-submission dependencies (Vulkan fences, binary/timeline semaphores, and host-signalled `vkCmdWaitEvents`) are scheduled by the kernel driver before placing work on the ring. Waiting on a value to be written by a subsequent packet in the same ring stalls the ring permanently; because the watchdog pauses (`wdt_hold`) during `CMD_WAIT_FENCE` (§10), the hardware watchdog will not fire, and recovery relies on host kernel driver timeout detection and `CTRL.RESET`.

#### `CMD_WRITE_TIMESTAMP` (0x35)
Latches the 64-bit constant-rate `TIMESTAMP` counter (whose frequency is reported in `CMD_QUERY_CAPS` Word 30 `TIMESTAMP_HZ`) to memory at a designated pipeline stage (4 dwords, 16 bytes), matching `GhciCmdWriteTimestamp` ([`include/ghci_cmd.h`](../include/ghci_cmd.h)):

- `dword 0`: Header (`opcode = 0x35`, `dwords = 4`, `flags[0]`: `0` = session GPU VA, `1` = host PA / IOVA or local VRAM PA [primary ring only, forbidden in secondary buffer]; `flags[15:1]` reserved `0` -> `INVALID_OP`)
- `dword 1`: `dst_addr[31:0]` (64-bit address [31:0], 8-byte aligned; misaligned raises `GHCI_FAULT_KIND_INVALID_OP`)
- `dword 2`: `dst_addr[63:32]` (64-bit address [63:32])
- `dword 3`: `pipeline_stage` (`0` = `TOP`, `1` = `POST_RASTER`, `2` = `BOTTOM`; `>= 3` raises `GHCI_FAULT_KIND_INVALID_OP`)
- *Stage Semantics & Atomicity*:
  - `0` (`TOP`): Latches and writes the 64-bit constant-rate `TIMESTAMP` immediately when dequeued from the command ring without waiting for prior rendering, compute, or display commands.
  - `1` (`POST_RASTER`): Waits for prior raster stages (`VF | RX`) to finish (does NOT wait for `FS` or `ROP`; drivers SHOULD map Vulkan fragment/compute/transfer/all-commands timestamp stages to `BOTTOM`).
  - `2` (`BOTTOM`): Waits for all prior GPU work to complete before latching and writing.
  - The 8-byte timestamp is written as a single atomic 64-bit write. When `flags[0] == 1` (physical address), the write always bypasses L2 directly to memory per §11.5 (immediately visible to host polling on host memory; if targeting L2-cached memory that Category-1 GPU work holds dirty or will later read, the bypassing-write L2 coherence rules of §11.5 apply). When `flags[0] == 0` (session GPU VA or flat Category-1 address), the write follows Category-1 L2 caching per §11.5 (written directly to memory on discrete host memory, UMA without L2, and UMA `COHERENT` pages so host polling observes it immediately, and written to L2 on L2-cached memory so later Category-1 commands observe it at L2 [dispatches after `INVAL_L1_DATA`] while host or bypassing readers observe it after `FLUSH_L2` or `CMD_FENCE` with `HOST_FLUSH == 1`). All 64 bits are valid (`timestampValidBits = 64`).
  - For Vulkan multiview (`view_mask != 0`), hardware writes one query slot per `CMD_WRITE_TIMESTAMP`; the driver writes any additional consecutive query indices via `CMD_WRITE_MEM`.
- *Non-Zero Guarantee*: The written 64-bit timestamp is guaranteed non-zero (`>= 1`) after reset and during normal operation.

#### `CMD_BEGIN_QUERY` (0x36) & `CMD_END_QUERY` (0x37)
Controls hardware occlusion query sample counting (4 dwords, 16 bytes), matching `GhciCmdQuery` ([`include/ghci_cmd.h`](../include/ghci_cmd.h)):
- `dword 0`: Header (`opcode = 0x36` or `0x37`, `dwords = 4`)
- `dword 1`: `query_pool_va_lo` (64-bit session GPU virtual address of query result pool [31:0], 8-byte aligned)
- `dword 2`: `query_pool_va_hi` (64-bit session GPU virtual address [63:32])
- `dword 3`: `[23:0] query_index`, `[24] flags[0]` (PRECISE: 1 = exact sample count, 0 = boolean pass), `[25] flags[1]` (AVAILABILITY: writes 1 to availability word), `[31:26]` reserved (`0` -> `INVALID_OP`).
- *Output Layout, Scope & Availability Word*:
  At most one query is active per session: `CMD_BEGIN_QUERY` while a query is active, `CMD_END_QUERY` with no query active, or `CMD_END_QUERY` whose `query_pool_va`, `query_index`, or flags differ from `CMD_BEGIN_QUERY` raises `GHCI_FAULT_KIND_INVALID_OP` (Kind 1). Counting covers every sample that passes depth and stencil tests between `CMD_BEGIN_QUERY` and `CMD_END_QUERY` in ring order, **across render passes and secondary buffers** (clears do not count). With `PRECISE == 0`, hardware writes either `0`/`1` or the exact sample count (any non-zero value indicates pass). On `CMD_END_QUERY`, the CP waits for all earlier draws to complete, then writes the 64-bit result and, after the result's write response, writes the 64-bit availability word (`1ULL`, if `AVAILABILITY == 1`); both writes are acknowledged before the packet retires and follow Category-1 L2 caching per §11.5 (written directly to memory on discrete host memory, UMA without L2, and UMA `COHERENT` pages, and written to L2 on L2-cached memory — visible at L2 to all later Category-1 commands in ring order, including `CMD_COPY_BUFFER`, while a dispatch that reads the slot needs `INVAL_L1_DATA`, and host or L2-bypassing readers observe them after `FLUSH_L2` or `CMD_FENCE` with `HOST_FLUSH == 1`). Query pools are reset by overwriting the slots with zero from the command stream (`CMD_FILL_BUFFER`/`CMD_WRITE_MEM`) or from the host (following the host-write coherence rules of §11.5).
  - When `flags[1] (AVAILABILITY) == 0`: Query result slot stride is 8 bytes. Hardware writes the 64-bit sample pass count to session GPU VA at $\text{query\_pool\_va} + (\text{query\_index} \times 8)$.
  - When `flags[1] (AVAILABILITY) == 1`: Query result slot stride is 16 bytes. Hardware writes the 64-bit sample pass count to session GPU VA at $\text{query\_pool\_va} + (\text{query\_index} \times 16)$, and writes the 64-bit availability flag (`1ULL`) immediately following at $\text{query\_pool\_va} + (\text{query\_index} \times 16) + 8$. For multiview render passes (`view_mask != 0`, §8.4), each consecutive slot `query_index + k` uses the same 8- or 16-byte stride and receives its own availability word when `AVAILABILITY == 1`.
- *Session Atomicity & Context-Switch Semantics*:
  1. **Same-Session Requirement**: The driver MUST ensure that `CMD_BEGIN_QUERY` and its corresponding `CMD_END_QUERY` are submitted within the same session context on the command ring without an intervening session switch (`CMD_BIND_SESSION`).
  2. **Cross-Session Reset Rule**: Any intervening `CMD_BIND_SESSION` while a query is active resets the active query state to none active (`CMD_BIND_SESSION`, above), so a subsequent `CMD_END_QUERY` without a new `CMD_BEGIN_QUERY` raises `GHCI_FAULT_KIND_INVALID_OP` (Kind 1).

#### `CMD_BARRIER2` (0x38) *(GHCI 1.1 Optional, `CAP_SYNC2`)*
Executes a Synchronization2 (`VK_KHR_synchronization2`) pipeline barrier with 64-bit source/destination stage masks and 64-bit source/destination memory access masks (10 dwords, 40 bytes; requires `EXT_CAP_FEATURE2[1] CAP_SYNC2 == 1`, otherwise raises `GHCI_FAULT_KIND_KICK_ABSENT`, Kind 2; valid in primary ring and secondary command buffers):

- `dword 0`: Header (`opcode = 0x38`, `dwords = 10`, `flags = 0`)
- `dword 1-2`: `src_stage_mask[63:0]` (64-bit little-endian `GHCI_STAGE2_*` source pipeline stage mask)
- `dword 3-4`: `dst_stage_mask[63:0]` (64-bit little-endian `GHCI_STAGE2_*` destination pipeline stage mask)
- `dword 5-6`: `src_access_mask[63:0]` (64-bit little-endian `GHCI_ACCESS2_*` source memory access mask)
- `dword 7-8`: `dst_access_mask[63:0]` (64-bit little-endian `GHCI_ACCESS2_*` destination memory access mask)
- `dword 9`: `cache_flags`:
  - `[6:0]`: Same explicit cache/stall flags as `CMD_BARRIER` (`0x31`): `[0]` `WAIT_IDLE`, `[1]` `INVAL_ICACHE`, `[2]` `INVAL_TEX`, `[3]` `FLUSH_L1_DATA`, `[4]` `INVAL_L1_DATA`, `[5]` `INVAL_DESCRIPTOR`, `[6]` `FLUSH_L2`
  - `[7]`: `GHCI_BARRIER2_FLAG_AUTO_CACHE_OPS` (`0x80`) — When `1`, hardware derives required L1/L2/texture/descriptor cache flushes and invalidations directly from `src_access_mask` and `dst_access_mask` (unioned with any explicit bits in `[6:0]` and `[8]`)
  - `[8]`: `GHCI_BARRIER2_FLAG_INVAL_L2` (`0x100`) — Write back dirty L2 lines, then discard all L2 lines
  - `[31:9]`: Reserved (`0`)
- **64-Bit Stage Mask (`GHCI_STAGE2_*`, strict superset of `CMD_BARRIER` `0x31` stage bits; `0` = `NONE`, drains/blocks nothing)**:
  - `[0]` `VF`, `[1]` `VS`, `[2]` `FS`, `[3]` `CS`, `[4]` `ROP` (Color Attachment Output), `[5]` `BLT` (All Transfer), `[6]` `TCS`, `[7]` `TES`, `[8]` `GS`, `[9]` reserved (`0`), `[10]` `MS`, `[11]` `DRAW_INDIRECT`, `[12]` `EARLY_Z`, `[13]` `LATE_Z`, `[14]` `COPY`, `[15]` `RESOLVE`, `[16]` `BLIT`, `[17]` `CLEAR`, `[18]` `INDEX_INPUT`, `[19]` `VERTEX_ATTR_INPUT`, `[20]` `PRE_RASTER_SHADERS`, `[21]` `ALL_GRAPHICS`, `[22]` `ALL_COMMANDS`, `[23]` `HOST` (`VK_PIPELINE_STAGE_2_HOST_BIT`), `[63:24]` reserved (`0`; non-zero raises `GHCI_FAULT_KIND_INVALID_OP`).
  - **Stage-to-Unit Mapping & `CMD_BARRIER` (`0x31`) Lowering**:

    | `GHCI_STAGE2_*` | Drained / Blocked Units | `CMD_BARRIER` (`0x31`) Stage Equivalent |
    | :--- | :--- | :--- |
    | `0` (`NONE`) | Nothing (pure cache op if `cache_flags != 0`) | `0` |
    | `VF`, `INDEX_INPUT`, `VERTEX_ATTR_INPUT` | `VF` | `VF` (`0x1`) |
    | `VS`, `TCS`, `TES`, `GS`, `MS`, `PRE_RASTER_SHADERS` | `SU` (respective stages) | `VS \| TCS \| TES \| GS \| MS` |
    | `FS`, `EARLY_Z`, `LATE_Z`, `ROP` | `RX`, `SU` (`FS`), `ROP` | `FS \| ROP` |
    | `CLEAR` | `RX`, `SU` (`FS`), `ROP`, `BLT` | `FS \| ROP \| BLT` |
    | `CS` | `SU` (`CS`) | `CS` (`0x8`) |
    | `BLT`, `COPY`, `BLIT`, `RESOLVE` | `BLT` (incl. `ASYNC` copies) | `BLT` (`0x20`) |
    | `DRAW_INDIRECT` | CP indirect arg reads (no-op as source) | `0` (`0x1` `VF` if draining) |
    | `ALL_GRAPHICS` | `VF`, `SU` (graphics), `RX`, `ROP` | `VF \| VS \| FS \| ROP \| TCS \| TES \| GS \| MS` |
    | `ALL_COMMANDS` | All GPU units (excluding `WAIT_IDLE` unless `cache_flags[0] == 1`) | `VF \| VS \| FS \| CS \| ROP \| BLT \| TCS \| TES \| GS \| MS` |
    | `HOST` | Nothing to drain; as `dst` implies `FLUSH_L2` under `AUTO_CACHE_OPS` | `0` (plus `FLUSH_L2` if `dst`) |

- **64-Bit Access Mask (`GHCI_ACCESS2_*`; `0` = `NONE`)**:
  - `[0]` `INDIRECT_COMMAND_READ`, `[1]` `INDEX_READ`, `[2]` `VERTEX_ATTRIBUTE_READ`, `[3]` `UNIFORM_READ`, `[4]` `SHADER_SAMPLED_READ`, `[5]` `SHADER_STORAGE_READ`, `[6]` `SHADER_STORAGE_WRITE`, `[7]` `COLOR_ATTACHMENT_READ`, `[8]` `COLOR_ATTACHMENT_WRITE`, `[9]` `DEPTH_STENCIL_READ`, `[10]` `DEPTH_STENCIL_WRITE`, `[11]` `TRANSFER_READ`, `[12]` `TRANSFER_WRITE`, `[13]` `HOST_READ`, `[14]` `HOST_WRITE`, `[15]` `MEMORY_READ`, `[16]` `MEMORY_WRITE`, `[17]` `DESCRIPTOR_READ`, `[18]` `INPUT_ATTACHMENT_READ` (treated as `SHADER_SAMPLED_READ` by `AUTO_CACHE_OPS`), `[63:19]` reserved (`0`; non-zero raises `GHCI_FAULT_KIND_INVALID_OP`).
- **Image Layout Transitions**: GHCI has no hardware image-layout state; a layout transition has no hardware action beyond the cache operations below (drivers OR in the accesses implied by the new layout when `dst_access_mask == 0`, e.g., `SHADER_SAMPLED_READ` when transitioning to `SHADER_READ_ONLY_OPTIMAL`).
- **Normative `AUTO_CACHE_OPS` (`cache_flags[7] == 1`) Derivation Rules**:
  Let `ANY_GPU_WRITE = SHADER_STORAGE_WRITE | COLOR_ATTACHMENT_WRITE | DEPTH_STENCIL_WRITE | TRANSFER_WRITE | MEMORY_WRITE`, and `ANY_WRITE = ANY_GPU_WRITE | HOST_WRITE`. When `cache_flags[7] == 1`, hardware derives the following cache operations and bitwise-ORs them with explicit `cache_flags[6:0]` and `cache_flags[8]`:
  - `FLUSH_L1_DATA` (`[3]`): derived when `(src_access_mask & (SHADER_STORAGE_WRITE | MEMORY_WRITE)) != 0`.
  - `FLUSH_L2` (`[6]`): derived when `(src_access_mask & ANY_GPU_WRITE) != 0` AND (`(dst_access_mask & HOST_READ) != 0` OR `(dst_stage_mask & HOST) != 0`).
  - `INVAL_L1_DATA` (`[4]`): derived when `(src_access_mask & ANY_WRITE) != 0` AND `(dst_access_mask & (INDIRECT_COMMAND_READ | INDEX_READ | VERTEX_ATTRIBUTE_READ | UNIFORM_READ | SHADER_STORAGE_READ | TRANSFER_READ | MEMORY_READ)) != 0`.
  - `INVAL_TEX` (`[2]`): derived when `(src_access_mask & ANY_WRITE) != 0` AND `(dst_access_mask & (SHADER_SAMPLED_READ | INPUT_ATTACHMENT_READ | MEMORY_READ)) != 0`.
  - `INVAL_DESCRIPTOR` (`[5]`): derived when `(src_access_mask & ANY_WRITE) != 0` AND `(dst_access_mask & DESCRIPTOR_READ) != 0`.
  - `INVAL_L2` (`[8]`): derived when `(src_access_mask & HOST_WRITE) != 0` (no-op on discrete host memory that bypasses L2, §11.5).
  - `INVAL_ICACHE` (`[1]`): **never** derived automatically by `AUTO_CACHE_OPS`; updating shader machine code always requires setting explicit `cache_flags[1] == 1` (identical to `CMD_BARRIER` `0x31`).
- *Lowering When `CAP_SYNC2 == 0`*: On implementations with `CAP_SYNC2 == 0`, Vulkan 1.3 drivers still support `VK_KHR_synchronization2` by mapping 64-bit Vulkan stage/access masks onto `CMD_BARRIER` (`0x31`) using the stage-mapping table above and the `AUTO_CACHE_OPS` cache-flag derivation rules.

#### `CMD_LOAD_CONST_BUFFER` (0x39) *(GHCI 1.1 Optional, `CAP_LOAD_CONST_BUFFER`)*
Loads a range of the constant bank from GPU memory (5 dwords, 20 bytes; primary ring and secondary buffers, inside and outside a render pass):
- `dword 0`: Header (`opcode = 0x39`, `dwords = 5`, `flags = 0`)
- `dword 1`: `offset_dwords` (first word written in the constant bank)
- `dword 2`: `count_dwords` (`1 .. CONST_BANK_DWORDS`)
- `dword 3-4`: `src_va[63:0]` (64-bit GPU virtual address of the first word, 4-byte aligned, `Read` permission)
- `count_dwords == 0`, `offset_dwords + count_dwords > CONST_BANK_DWORDS` (the sum is taken without a 32-bit wrap), or an unaligned `src_va` raises `GHCI_FAULT_KIND_INVALID_OP` (Kind 1). A failed read (`PAGE_FAULT`, `PERM_FAULT`, `PROT_FAULT` or `AXI_ERROR`) is reported like a failed read of the other CP inputs, with `UNIT = 0` (CP), `FAULT_INFO[20] = 0`, and an address in the word that failed; the words of the range are then undefined, and the words outside it are unchanged.
- The device reads the source at the L2 point of coherence; the read is a Category-1 access (§6.0) and uses neither `L1D` nor `T$`. After the host writes the source, the driver follows the table of §11.5 (as for an indirect buffer). Words written by earlier GPU work need a `CMD_BARRIER` before this command, as for an indirect buffer. The source MUST NOT change until a fence submitted after the command is complete.
- The effect and the order are those of `CMD_LOAD_CONST`: draws and dispatches submitted earlier observe the values from before the load, so the device finishes them before it writes the bank. A driver loads the constants of many draws at once, and then gives each draw its `const_base`.

#### Reserved Future Opcodes (`0x3A`..`0x3B`)
Opcodes `0x3A`..`0x3B` are reserved for future extensions. Executing one of them raises `GHCI_FAULT_KIND_INVALID_OP` (Kind 1).

#### `CMD_WRITE_MEM` (0x3C)
Writes a 32-bit or 64-bit immediate value to a session GPU virtual address (5 dwords, 20 bytes; valid in both the primary ring and secondary command buffers), matching `GhciCmdWriteMem` ([`include/ghci_cmd.h`](../include/ghci_cmd.h)):
- `dword 0`: Header (`opcode = 0x3C`, `dwords = 5`, `flags = hdr[31:16]`):
  - `flags[1:0]` `stage`:
    - `0` (`GHCI_WRITE_MEM_STAGE_TOP`): Executes at top of pipe, after the bus write responses for all prior CP-issued memory writes (`CMD_WRITE_TIMESTAMP`, `CMD_END_QUERY`, earlier `CMD_WRITE_MEM`, and `CMD_FENCE`) have completed.
    - `1` (`GHCI_WRITE_MEM_STAGE_BOTTOM`): Synchronous bottom-of-pipe write. Waits for all prior GPU work (VF, SU, RX, TU, ROP, BLT) to complete (and flushes dirty GPU L1/L2 caches to the point of coherence if `flags[3] == 1`) before issuing the write, and stalls subsequent packets until the write's bus response completes. Even when `FLUSH_CACHES == 0`, the `CMD_WRITE_MEM` write itself is acknowledged before the packet retires and follows Category-1 L2 caching per §11.5 (written directly to memory on discrete host memory, UMA without L2, and UMA `COHERENT` pages, and written to L2 on L2-cached memory — visible at L2 to later Category-1 commands [dispatches after `INVAL_L1_DATA`], and to host or L2-bypassing readers after `FLUSH_L2` or `CMD_FENCE` with `HOST_FLUSH == 1`).
    - `2`, `3`: Reserved; raises `GHCI_FAULT_KIND_INVALID_OP` (Kind 1).
  - `flags[2]` `WRITE_64` (`GHCI_WRITE_MEM_FLAG_64`): `0` = 32-bit write (`value_lo` written to `dst_va`; `dword 4` `value_hi` is ignored by hardware, software writes `0`); `1` = 64-bit write (`{value_hi, value_lo}` written to `dst_va`).
  - `flags[3]` `FLUSH_CACHES` (`GHCI_WRITE_MEM_FLAG_FLUSH_CACHES`): `0` = no cache flush; `1` = flushes dirty GPU L1/L2 caches to the point of coherence before issuing the write (identical guarantee to `CMD_FENCE.HOST_FLUSH`, §11.5). Specifying `stage == 0 (TOP)` with `FLUSH_CACHES == 1` is illegal and raises `GHCI_FAULT_KIND_INVALID_OP` (Kind 1).
  - `flags[15:4]`: Reserved (must be `0`; non-zero raises `GHCI_FAULT_KIND_INVALID_OP`).
- `dword 1`: `dst_va_lo` (64-bit session GPU VA `[31:0]`, immediate only)
- `dword 2`: `dst_va_hi` (64-bit session GPU VA `[63:32]`)
- `dword 3`: `value_lo` (32-bit value, or low 32 bits when `WRITE_64 == 1`)
- `dword 4`: `value_hi` (high 32 bits when `WRITE_64 == 1`; ignored when `WRITE_64 == 0`, software writes `0`)
- **Length, Alignment & Fault Rules**:
  - Packet length `header.dwords != 5` raises `GHCI_FAULT_KIND_BAD_REG` (Kind 3).
  - `dst_va` MUST be 4-byte aligned when `WRITE_64 == 0` (`dst_va[1:0] == 0`) and 8-byte aligned when `WRITE_64 == 1` (`dst_va[2:0] == 0`); misalignment raises `GHCI_FAULT_KIND_INVALID_OP` (Kind 1).
  - `dst_va` is translated and write-checked (`GHCI_VM_FLAG_WRITE`) by the active session's MMU (with `CAP_MMU == 0`, `dst_va` is a physical address in the unit-reachable flat ranges (§11.2), checked against the `PROT` table for a client session when `CAP_PROT == 1`): unmapped VA raises `GHCI_FAULT_KIND_PAGE_FAULT` (Kind 9, `FAULT_INFO[20] = 1`), and write-permission violations raise `GHCI_FAULT_KIND_PERM_FAULT` (Kind 10, `FAULT_INFO[20] = 1`) or `GHCI_FAULT_KIND_PROT_FAULT` (Kind 6).
  - In a faulted client session (`CAP_MMU == 1 || CAP_PROT == 1`), subsequent `CMD_WRITE_MEM` packets are discarded as NOPs (§3.3, §10). If a fault occurs inside a secondary command buffer (`CMD_EXECUTE_COMMANDS`), the remaining packets of that secondary buffer are discarded and execution resumes at the next packet in the primary ring.

#### `CMD_COPY_BUFFER` (0x40)
2D DMA buffer-to-buffer transfer via internal Blitter (8 dwords, 32 bytes):

- `dword 0`: Header (`opcode = 0x40`, `dwords = 8`)
- `dword 1`: `src_va[31:0]` (64-bit session GPU Virtual Address; see *Alignment & Overlap* below)
- `dword 2`: `src_va[63:32]`
- `dword 3`: `dst_va[31:0]` (64-bit session GPU Virtual Address; see *Alignment & Overlap* below)
- `dword 4`: `dst_va[63:32]`
- `dword 5`: `size_bytes` (Transfer size in bytes; see *Alignment & Overlap* below)
- `dword 6`: `flags`:
  - `[0]`: `GHCI_COPY_BUFFER_FLAG_ASYNC` (0x1) — Asynchronous copy (allows subsequent non-BLT packets to start; `CMD_FENCE`, `CMD_BARRIER` (`0x31`) with `src_stage_mask` including `BLT`, `CMD_BARRIER2` (`0x38`) with `src_stage_mask` including `BLT`, `COPY`, `BLIT`, `RESOLVE`, `CLEAR`, or `ALL_COMMANDS`, and `CMD_WRITE_TIMESTAMP`/`CMD_WRITE_MEM` `BOTTOM` always wait for `ASYNC` copies)
  - `[1]`: `GHCI_COPY_BUFFER_FLAG_FILL_PATTERN` (0x2) — Fill destination with `fill_data` pattern instead of reading `src_va`
  - `[2]`: `GHCI_COPY_BUFFER_FLAG_FLUSH_SRC` (0x4) — Flush source caches before transfer
  - `[3]`: `GHCI_COPY_BUFFER_FLAG_FLUSH_DST` (0x8) — Invalidate/flush destination caches after transfer
- `dword 7`: `fill_data` (32-bit pattern used when `flags[1] == 1`)
- *Alignment & Overlap*: `src_va`, `dst_va`, and `size_bytes` have byte granularity (unaligned ranges may be slower). The 4-byte alignment rule (`GHCI_FAULT_KIND_INVALID_OP` otherwise) applies only when `flags[1]` (`FILL_PATTERN`) is `1` (for `dst_va` and `size_bytes`) and to `CMD_FILL_BUFFER`. Overlapping source and destination ranges produce an undefined result.
- *Address Space*: When `CAP_MMU == 1`, both `src_va` and `dst_va` are session GPU virtual addresses; to transfer data between host system memory and local VRAM, the driver maps host memory pages and local VRAM pages into the session's address space via `CMD_VM_MAP` and performs the copy between those virtual addresses. When `CAP_MMU == 0`, `src_va` and `dst_va` are flat physical addresses in the unit-reachable flat ranges (§11.2), checked against the `PROT` table for client sessions when `CAP_PROT == 1` (§11.6, UMA-only, where client sessions require `CMD_VM_MAP` ownership or read grants). When `CAP_MMU == 0 && CAP_PROT == 0`, no `CMD_VM_MAP` is required (per-session `CMD_VM_MAP` raises `GHCI_FAULT_KIND_INVALID_OP`, §7.3), and to transfer between host system memory and local VRAM the driver passes a host physical address and a local VRAM physical address (`MEM_VRAM_BASE + offset`) directly, with each operand lying entirely within one contiguous range (§11.2).

#### `CMD_COPY_IMAGE` (0x41)
2D image subresource slice transfer between size-compatible surfaces (11 dwords, 44 bytes):
- `dword 0`: Header (`opcode = 0x41`, `dwords = 11`, `flags = 0`)
- `dword 1`: `src_va[31:0]` (64-bit session GPU VA pointing directly to source subresource slice base)
- `dword 2`: `src_va[63:32]`
- `dword 3`: `dst_va[31:0]` (64-bit session GPU VA pointing directly to destination subresource slice base)
- `dword 4`: `dst_va[63:32]`
- `dword 5`: `src_pitch` (Source surface row pitch in bytes; for compressed formats, bytes per block row)
- `dword 6`: `dst_pitch` (Destination surface row pitch in bytes; for compressed formats, bytes per block row)
- `dword 7`: `src_xy` (`[15:0] src_x`, `[31:16] src_y`)
- `dword 8`: `dst_xy` (`[15:0] dst_x`, `[31:16] dst_y`)
- `dword 9`: `extent` (`[15:0] width`, `[31:16] height`)
- `dword 10`: `format_and_flags` (`[7:0] format` (`GhciFormat`), `[8] src_tiled`, `[9] dst_tiled`, `[11:10] aspect` (`0` = all/full element, `1` = depth only, `2` = stencil only, `3` reserved -> `INVALID_OP`; non-zero on non-combined D/S raises `INVALID_OP`), `[13:12] samples_log2` (`0` = 1x, `1` = 2x, `2` = 4x, `3` reserved -> `INVALID_OP`), `[31:14] reserved (0)`)
- *Subresource Addressing & Scope*: The driver computes `slice_va = image_base_va + mip_offset + (layer * slice_pitch_bytes)` (or `+ z * plane_bytes_l` for 3D slices, §8.5.2) and submits `slice_va` directly; `src_xy` and `dst_xy` are 2D offsets on that slice (3D volume copies issue one `CMD_COPY_IMAGE` per Z slice).
  - `samples_log2 = n`: both surfaces hold `2^n` samples per pixel in the linear multisample layout of §12.11. `src_x`, `dst_x` and `width` are in pixels, and the BLT copies `width * 2^n` consecutive elements per row. `n != 0` requires `src_tiled == dst_tiled == 0` (else `INVALID_OP`) and `CAP_MSAA == 1` (else `KICK_ABSENT`).
  - `aspect != 0`: `format` MUST be `D24_UNORM_S8_UINT` or `D32_SFLOAT_S8_UINT` for both surfaces. Only the bytes of the selected aspect are written; the other aspect of the destination is preserved.
  - Coordinates and extents are in the units of the `format` passed: texels (multiples of the block size `bw × bh`, or `offset + extent` equal to the subresource edge `w_l` or `h_l`) for a block format, elements otherwise. For a compressed <-> uncompressed copy, the driver passes either the block format with texel coordinates, or the uncompressed format with block coordinates.
  - `tiled == 1` is valid only for non-block formats whose element size is 2 or 4 bytes (`_BLK`, 1B, 8B, and 16B formats MUST use `tiled == 0`; setting `tiled == 1` raises `INVALID_OP` in GHCI 1.1; *erratum: ATG1 firmware ignores `tiled` bits for `_BLK` and non-2/4B formats*). Whenever `src_tiled == 1`, `src_va` MUST be 64-byte aligned (`(src_va & 0x3F) == 0`); whenever `dst_tiled == 1`, `dst_va` MUST be 64-byte aligned (`(dst_va & 0x3F) == 0`); unaligned tiled slice addresses raise `GHCI_FAULT_KIND_INVALID_OP` (Kind 1). Overlapping source and destination regions are undefined.
- *Compressed & Multi-Planar Format Units*: For block-compressed formats (BC1..BC7 `4x4`, ETC2/EAC `4x4`, and ASTC `0xA0..0xCD` `bw × bh`), all 2D coordinates (`src_xy`, `dst_xy`, `image_offset_xy`) and dimensions (`width`, `height`) across image transfer packets (`CMD_COPY_IMAGE`, `CMD_COPY_BUFFER_TO_IMAGE`, `CMD_COPY_IMAGE_TO_BUFFER`) are specified in **texels** and must be integer multiples of the format's block dimensions (`bw` in X, `bh` in Y), or `offset + extent` must equal the subresource edge (`w_l` or `h_l`). Pitches for compressed formats are in bytes per block row. For multi-planar Y'CbCr formats (`0xD2..0xD5`), `CMD_COPY_IMAGE` / `0x45` / `0x46` operate per plane using single-plane `R8_UNORM` (luma / 3-plane chroma) or `R8G8_UNORM` (2-plane interleaved chroma) formats at the plane's `slice_va` and pitch.

#### `CMD_BLIT` (0x42)
Image copy with scaling and format conversion via hardware Blitter (12 dwords, 48 bytes):
- `dword 0`: Header (`opcode = 0x42`, `dwords = 12`)
- `dword 1`: `src_va[31:0]` (64-bit session GPU VA pointing directly to source subresource slice base)
- `dword 2`: `src_va[63:32]`
- `dword 3`: `dst_va[31:0]` (64-bit session GPU VA pointing directly to destination subresource slice base)
- `dword 4`: `dst_va[63:32]`
- `dword 5`: `src_pitch` (Source surface row pitch in bytes)
- `dword 6`: `dst_pitch` (Destination surface row pitch in bytes)
- `dword 7`: `src_min_xy` (`[15:0] x0`, `[31:16] y0`)
- `dword 8`: `src_max_xy` (`[15:0] x1`, `[31:16] y1`)
- `dword 9`: `dst_min_xy` (`[15:0] x0`, `[31:16] y0`)
- `dword 10`: `dst_max_xy` (`[15:0] x1`, `[31:16] y1`)
  Each axis spans `[min(x0, x1), max(x0, x1))` (`min` inclusive, `max` exclusive), and mirrors along that axis when `x1 < x0` (or `y1 < y0`).
- `dword 11`: `formats_and_filter` (`[7:0] src_format` (`GhciFormat`), `[15:8] dst_format` (`GhciFormat`), `[16] filter` (0: Nearest, 1: Linear), `[17] src_tiled`, `[18] dst_tiled`, `[31:19] reserved (0)`)
- *Blit Rules & Capability (`CAP_BLT_SCALE`)*: `src_format` must have `BLIT_SRC == 1` and `dst_format` must have `BLIT_DST == 1` in the respective layout (a compressed `_BLK` destination format raises `GHCI_FAULT_KIND_INVALID_OP`). `FMT.BLIT_SRC`/`FMT.BLIT_DST` describe hardware `CMD_BLIT` support (1:1 when `CAP_BLT_SCALE == 0`); when a Vulkan driver implements blits via 3D draw passes (e.g., for scaled blits when `CAP_BLT_SCALE == 0`, or integer/fp32 formats where `FMT.BLIT_DST == 0`), Vulkan `VK_FORMAT_FEATURE_BLIT_SRC_BIT` / `BLIT_DST_BIT` follow `SAMPLED` / `COLOR_ATTACHMENT`. Linear filtering (`filter == 1`) on integer (`UINT`/`SINT`) formats raises `GHCI_FAULT_KIND_INVALID_OP`. sRGB <-> linear and UNORM/SNORM/float conversions follow standard IEC 61966-2-1 / normalized conversion rules. Arbitrary resolution scaling in `CMD_BLIT` ($|src\_extent| \ne |dst\_extent|$) requires hardware 2D scaling support (`EXT_CAP_FEATURE[31]` `CAP_BLT_SCALE = 1`); when `CAP_BLT_SCALE = 0`, `CMD_BLIT` supports 1:1 direct rectangular copies only, while scaling blits are executed by the driver via 3D pipeline draw passes.
- *Blit Conversion*: When the two formats are the same and the filter is nearest, the bits of each pixel are copied, so NaNs and the most negative `SNORM` code are kept. Otherwise each pixel is read and written by the rules of §8.5.3; a component that the source does not have takes the value of a texture read (`A = 1`). The formats must be of the same kind: both `UINT`, both `SINT`, or both neither. The device does not check this, and the pixels are undefined when the kinds differ. `BLIT_SRC` and `BLIT_DST` of `FMT[id]` say which formats the device accepts; both are always `0` for depth/stencil, `_BLK`, and Y'CbCr formats.
- *Blit Filtering*: With the linear filter, the source position of a destination pixel center is rounded down to a multiple of 1/256 of a pixel, so each weight has 8 fractional bits. The four nearest pixels are weighted along x and then along y, and a position beyond the edge of the source rectangle takes the edge pixel. `SRGB` pixels are filtered after decoding. The precision of the filtered value is not specified, but values are not limited to a range that the source format exceeds.

#### `CMD_FILL_BUFFER` (0x43)
Fills buffer range with 32-bit pattern (5 dwords, 20 bytes):
- `dword 0`: Header (`opcode = 0x43`, `dwords = 5`)
- `dword 1`: `dst_va[31:0]`
- `dword 2`: `dst_va[63:32]`
- `dword 3`: `size_bytes` (4-byte multiple)
- `dword 4`: `pattern_data`

#### `CMD_RESOLVE_IMAGE` (0x44)
Resolves a multisample (2x or 4x MSAA, requires `CAP_MSAA == 1`; `CAP_MSAA == 0` raises `GHCI_FAULT_KIND_KICK_ABSENT`) image attachment slice to a single-sample (1x) destination image slice (11 dwords, 44 bytes):
- `dword 0`: Header (`opcode = 0x44`, `dwords = 11`)
- `dword 1`: `src_va[31:0]` (64-bit session GPU VA of source MSAA slice)
- `dword 2`: `src_va[63:32]`
- `dword 3`: `dst_va[31:0]` (64-bit session GPU VA of destination 1x slice)
- `dword 4`: `dst_va[63:32]`
- `dword 5`: `src_pitch` (Source MSAA surface row pitch in bytes)
- `dword 6`: `dst_pitch` (Destination 1x surface row pitch in bytes)
- `dword 7`: `src_offset_xy` (`[15:0] src_x`, `[31:16] src_y`)
- `dword 8`: `dst_offset_xy` (`[15:0] dst_x`, `[31:16] dst_y`)
- `dword 9`: `extent_xy` (`[15:0] width`, `[31:16] height`)
- `dword 10`: `params` (`[7:0] format` (`GhciFormat`), `[9:8] resolve_mode` (0: Average, 1: Min, 2: Max, 3: Sample Zero), `[11:10] samples` (1: 2x, 2: 4x; 0 and 3 reserved -> `INVALID_OP`), `[31:12] reserved (0)`)
- *Resolve Rules*: `Average` on integer (`UINT`/`SINT`) or depth/stencil formats raises `GHCI_FAULT_KIND_INVALID_OP` (use `Sample Zero`, `Min`, or `Max`). `Average` on sRGB formats averages in linear space and encodes back to sRGB.
- *Resolve Precision*: `Average` of a `UNORM` format is the exact mean of the codes, rounded to the nearest code, ties to even. For an `SRGB` format, R, G, and B are decoded to fp32, averaged, and encoded by the rules of §8.5.3, and A is averaged as `UNORM`. For float formats, the sum of the samples is computed in fp32 and scaled, and then written by the rules of §8.5.3; the order of the additions is not defined, samples that are denormal in fp32 count as `0`, and a NaN sample gives a NaN. `Min` and `Max` compare integers by value, `SRGB` codes by the value that they stand for (which is the order of the codes), and depth as in the depth test. The result for a color sample that is NaN is not defined. For `D32_SFLOAT`, a NaN sample is ignored unless all samples are NaN. `Min` and `Max` of a format with depth and stencil select by depth, and the stencil of the result is the stencil of one of the samples; which one is not defined. A render pass resolve (§8.4) selects each aspect by its own mode. `S8_UINT` compares the stencil values.

#### `CMD_COPY_BUFFER_TO_IMAGE` (0x45)
Transfers linear buffer data to an image surface slice (10 dwords, 40 bytes):
- `dword 0`: Header (`opcode = 0x45`, `dwords = 10`, `flags[1:0]`: aspect selector for combined depth/stencil `D24S8`/`D32S8`: `0` = full interleaved element, `1` = depth only, `2` = stencil only, `3` reserved -> `INVALID_OP`; `flags[1:0] != 0` on a non-combined format raises `GHCI_FAULT_KIND_INVALID_OP`; `flags[15:2]` reserved `0`). `src_buffer_va` MUST be a multiple of the buffer-side element size (`4` for depth/stencil aspects, else `element_bytes` / block size; unaligned raises `INVALID_OP`). Buffer packing for aspect-only copies: `D24S8` depth-only uses 4B/texel (`[23:0]` depth, `[31:24]` `0` on read / ignored on write); `D32S8` depth-only uses 4B `fp32`; stencil-only uses 1B/texel (`[7:0]`).
- `dword 1`: `src_buffer_va[31:0]` (64-bit session GPU VA of linear buffer)
- `dword 2`: `src_buffer_va[63:32]`
- `dword 3`: `dst_image_va[31:0]` (64-bit session GPU VA of destination image slice)
- `dword 4`: `dst_image_va[63:32]`
- `dword 5`: `buffer_row_pitch` (Linear buffer row pitch in bytes; for compressed formats, bytes per block row)
- `dword 6`: `image_row_pitch` (Destination image row pitch in bytes; for compressed formats, bytes per block row)
- `dword 7`: `image_offset_xy` (`[15:0] dst_x`, `[31:16] dst_y`)
- `dword 8`: `image_extent_xy` (`[15:0] width`, `[31:16] height`)
- `dword 9`: `format_and_flags` (`[7:0] format` (`GhciFormat`), `[8] tiled` (1 = optimal tiled, 0 = linear; when `tiled == 1`, `dst_image_va` MUST be 64-byte aligned and element size MUST be 2 or 4 bytes non-block, else `GHCI_FAULT_KIND_INVALID_OP`), `[31:9] reserved (0)`)

#### `CMD_COPY_IMAGE_TO_BUFFER` (0x46)
Transfers an image surface slice to a linear buffer (10 dwords, 40 bytes):
- `dword 0`: Header (`opcode = 0x46`, `dwords = 10`, `flags[1:0]`: aspect selector for combined depth/stencil `D24S8`/`D32S8`: `0` = full interleaved element, `1` = depth only, `2` = stencil only, `3` reserved -> `INVALID_OP`; `flags[1:0] != 0` on a non-combined format raises `GHCI_FAULT_KIND_INVALID_OP`; `flags[15:2]` reserved `0`). `dst_buffer_va` MUST be a multiple of the buffer-side element size (`4` for depth/stencil aspects, else `element_bytes` / block size; unaligned raises `INVALID_OP`). Buffer packing for aspect-only copies matches `CMD_COPY_BUFFER_TO_IMAGE` (`0x45`).
- `dword 1`: `src_image_va[31:0]` (64-bit session GPU VA of source image slice)
- `dword 2`: `src_image_va[63:32]`
- `dword 3`: `dst_buffer_va[31:0]` (64-bit session GPU VA of destination linear buffer)
- `dword 4`: `dst_buffer_va[63:32]`
- `dword 5`: `image_row_pitch` (Source image row pitch in bytes; for compressed formats, bytes per block row)
- `dword 6`: `buffer_row_pitch` (Linear buffer row pitch in bytes; for compressed formats, bytes per block row)
- `dword 7`: `image_offset_xy` (`[15:0] src_x`, `[31:16] src_y`)
- `dword 8`: `image_extent_xy` (`[15:0] width`, `[31:16] height`)
- `dword 9`: `format_and_flags` (`[7:0] format` (`GhciFormat`), `[8] tiled` (1 = optimal tiled, 0 = linear; when `tiled == 1`, `src_image_va` MUST be 64-byte aligned and element size MUST be 2 or 4 bytes non-block, else `GHCI_FAULT_KIND_INVALID_OP`), `[31:9] reserved (0)`)

#### Display Commands (`0x50..0x59`, Primary Ring Only)

All display opcodes (`0x50..0x57`) require `DEVICE_CAPS[30]` (`CAP_DISP == 1`; otherwise `GHCI_FAULT_KIND_KICK_ABSENT`, Kind 2) and are valid in the **primary command ring only** (executing `0x50..0x57` in a secondary command buffer via `CMD_EXECUTE_COMMANDS` raises `GHCI_FAULT_KIND_PROT_FAULT`, Kind 6). Opcodes `0x58` and `0x59` further require `CAP_DISP_UNDERLAY == 1` (Word 18`[29]`), are otherwise reserved opcodes, and follow the same rules. `display_id` selects the target display (`0 <= display_id < DISPLAY_COUNT`, where `DISPLAY_COUNT` is reported in `CMD_QUERY_CAPS` Word 23`[23:21]`; out-of-range `display_id` raises `GHCI_FAULT_KIND_INVALID_OP`, Kind 1). All display packets use asynchronous Display Service Queues (DSQ, §13.2).

Non-flip completion-capable display commands (`0x50`, `0x52`, `0x53`, `0x55`, `0x56`, `0x57`, `0x59`) share common `header.flags`:
- `flags[8]`: `GHCI_DISP_FLAG_COMP_WRITE` — Write 64-bit completion value to `comp_pa` upon DSQ completion (for `0x50`, `0x52`, `0x53`, `0x55`, `0x57`, `0x59`, the host MUST supply `comp_val[63:56] == 0`; non-zero upper byte raises `GHCI_FAULT_KIND_INVALID_OP` at CP decode time if `COMP_WRITE == 1`). On writeback, hardware writes `comp_val | (cancel << 63) | (comp_status << 56)` (`comp_status = 0` OK, `1` `INVALID_STATE`).
- `flags[9]`: `GHCI_DISP_FLAG_COMP_IRQ` — Assert `IRQ_STATUS[3]` (`GHCI_IRQ_DISPLAY`) after completion writeback (or upon completion if `COMP_WRITE == 0`).

##### `CMD_DISP_SET` (0x50)
Configures display enable, soft-reset, and test-pattern state (6 dwords, 24 bytes, DSQ control queue):
- `dword 0`: Header (`opcode = 0x50`, `dwords = 6`, `flags`: `[0]` `ENABLE`, `[1]` `RESET`, `[2]` `TEST_PATTERN`, `[8]` `COMP_WRITE`, `[9]` `COMP_IRQ`, others `0`)
- `dword 1`: `display_id`
- `dword 2-3`: `comp_pa[63:0]` (8-byte aligned host PA / IOVA; ignored if `COMP_WRITE == 0`)
- `dword 4-5`: `comp_val[63:0]` (`comp_val[63:56]` must be `0` if `COMP_WRITE == 1`)

##### `CMD_FLIP` (0x51)
Queues a Plane 0 (primary scanout) or Plane 1 (hardware cursor) framebuffer flip (10 dwords, 40 bytes, DSQ control/flip queues) ([`include/ghci_cmd.h`](../include/ghci_cmd.h)):
- `dword 0`: Header (`opcode = 0x51`, `dwords = 10`, `flags = 0`)
- `dword 1`: `display_id`
- `dword 2-3`: `base[63:0]` (64-byte aligned physical scanout address: `[5:0] == 0`, with `base[63:PA_BITS] == 0`, in local VRAM $[\text{MEM\_VRAM\_BASE}, \text{MEM\_VRAM\_BASE} + \text{MEM\_VRAM\_SIZE})$ or in host physical memory $[0, H_{\text{PA}}) \setminus \text{VRAM}$ where $H_{\text{PA}} = \text{MEM\_HOST\_LIMIT}$ when `CAP_BOOT_MEM == 1 && MEM_HOST_LIMIT != 0`, else $2^{\text{PA\_BITS}}$, §11.3; non-64B-aligned or outside the valid PA range raises `GHCI_FAULT_KIND_INVALID_OP` at decode per §13.2; the driver MUST ensure the entire scanout or cursor surface lies within that single contiguous range and outside permanently reserved `MEM_FW_VRAM`, except the PCIe `BOOT_DISP` framebuffer extent strictly after display takeover completes per §13.3)
- `dword 4`: `stride_bytes` (for Plane 0: `> 0` and 64-byte aligned `[5:0] == 0`, otherwise `INVALID_OP`; minimum byte width for resolution is not checked by hardware; for Plane 1 Cursor: must be `0`)
- `dword 5`: `scanout_format` (`[7:0]` `GhciFormat` ID for Plane 0 with `FMT_SCANOUT == 1` (§8.5); `[31:8]` `0`; for Plane 1 Cursor: `0` = 64x64 BGRA8 premultiplied alpha with 256-byte rows, requires `HAS_CURSOR == 1`; `1` = 64x64, 2 bits per pixel (§13.5), requires `CAP_DISP_CURSOR_MONO == 1` and `base` to be a multiple of 1,024; every other value is `INVALID_OP`)
- `dword 6`: `flags`:
  - `[0]`: `GHCI_FLIP_FLAG_VSYNC_WAIT` (0x1) — Flip at next VSYNC
  - `[1]`: `GHCI_FLIP_FLAG_IMMEDIATE` (0x2) — Flip immediately without waiting for VSYNC (takes precedence over `VSYNC_WAIT`; if both `[0]` and `[1]` are `0`, defaults to `VSYNC_WAIT = 1`)
  - `[2]`: `GHCI_FLIP_FLAG_PLANE_CURSOR` (0x4) — `0` = Plane 0 (Primary), `1` = Plane 1 (Cursor; requires `HAS_CURSOR == 1` in Word 23`[18]` or `CAP_DISP_CURSOR_MONO == 1` in Word 18`[30]`, else `INVALID_OP`)
  - `[3]`: `GHCI_FLIP_FLAG_RECORD_ENABLE` (0x8) — Write 16-byte `GhciFlipRecord` to `record_pa`
  - `[4]`: `GHCI_FLIP_FLAG_WAIT_GPU_IDLE` (0x10) — Display waits until all prior GPU rendering/blitter writes (`submit_epoch` at `CMD_FLIP` decode <= `done_epoch`) have completed at the L2 point of coherence before executing the flip; because scanout bypasses L2, images in L2-cached memory also require `FLUSH_L2` or `CMD_FENCE` with `HOST_FLUSH == 1` (§11.5, §13.2)
  - `[5]`: `GHCI_FLIP_FLAG_RECORD_IRQ` (0x20) — Assert `IRQ_STATUS[3]` (`GHCI_IRQ_DISPLAY`) after the flip takes effect or is cancelled (and after `GhciFlipRecord` write completes; requires `RECORD_ENABLE == 1`, setting `RECORD_IRQ == 1` with `RECORD_ENABLE == 0` raises `GHCI_FAULT_KIND_INVALID_OP` at decode)
- `dword 7`: `value` (`[30:0]` `flip_cookie`; `[31]` reserved `0` on input)
- `dword 8-9`: `record_pa[63:0]` (8-byte aligned host PA / IOVA for `GhciFlipRecord`; ignored if `RECORD_ENABLE == 0`; PA `0` is valid when `RECORD_ENABLE == 1`)
- **Flip Record (`GhciFlipRecord`, 16 bytes)**: `{ uint32_t value ([30:0] flip_cookie, [31] 1=CANCELLED); uint32_t frame_count; uint32_t timestamp_lo; uint32_t timestamp_hi; }`. `frame_count` and `timestamp` are sampled when the flip is taken or cancelled: the start of vertical blanking for a flip taken at VSYNC, otherwise the time of the take or cancellation.

##### `CMD_DISP_SET_MODE` (0x52)
Validates or applies a display timing mode (8 dwords, 32 bytes, DSQ control queue):
- `dword 0`: Header (`opcode = 0x52`, `dwords = 8`, `flags`: `[0]` `CHECK_ONLY`, `[8]` `COMP_WRITE`, `[9]` `COMP_IRQ`, others `0`)
- `dword 1`: `display_id`
- `dword 2-3`: `mode_pa[63:0]` (64-byte aligned host PA / IOVA of 64-byte `GhciDisplayModeDesc`)
- `dword 4-5`: `comp_pa[63:0]` (8-byte aligned host PA / IOVA; ignored if `COMP_WRITE == 0`)
- `dword 6-7`: `comp_val[63:0]` (`comp_val[63:56]` must be `0` if `COMP_WRITE == 1`)
- **Semantics**: With `CHECK_ONLY == 1`, hardware validates the descriptor even while `ENABLE == 1`, writes `actual_pclk_khz` and `status` (`0` OK, `1` UNSUPPORTED, `3` INVALID_DESC) back into `*mode_pa`, and changes no live display state. With `CHECK_ONLY == 0`: if `ENABLE == 1`, writes `status = 2 (ENABLED)` into `GhciDisplayModeDesc`, leaves timing unchanged, and sets DSQ `comp_status = 1 (INVALID_STATE)`; otherwise applies the timing and writes `status = 0 (OK)` (on success) or `1`/`3` (on validation failure). Also triggers `BOOT_DISP` takeover when `CHECK_ONLY == 0` succeeds (§13.3).

##### `CMD_DISP_QUERY_STATE` (0x53)
Captures an atomic display state snapshot, 192 bytes when `CAP_DISP_UNDERLAY == 1` and 128 bytes otherwise (9 dwords, 36 bytes, DSQ control queue):
- `dword 0`: Header (`opcode = 0x53`, `dwords = 9`, `flags`: `[8]` `COMP_WRITE`, `[9]` `COMP_IRQ`, others `0`)
- `dword 1`: `display_id`
- `dword 2-3`: `dst_pa[63:0]` (64-byte aligned host PA / IOVA)
- `dword 4`: `dst_bytes` (`>= 128` and multiple of 64; violations raise `INVALID_OP` at decode; hardware writes `min(dst_bytes, struct_bytes)` bytes of `GhciDisplayState`)
- `dword 5-6`: `comp_pa[63:0]` (8-byte aligned host PA / IOVA)
- `dword 7-8`: `comp_val[63:0]` (`comp_val[63:56]` must be `0` if `COMP_WRITE == 1`)

##### `CMD_DISP_SET_CURSOR` (0x54)
Updates hardware cursor position and visibility (4 dwords, 16 bytes, DSQ cursor state queue):
- `dword 0`: Header (`opcode = 0x54`, `dwords = 4`, `flags = 0`)
- `dword 1`: `display_id` (requires `HAS_CURSOR == 1` in Word 23`[18]` or `CAP_DISP_CURSOR_MONO == 1` in Word 18`[30]`, else `INVALID_OP`)
- `dword 2`: `pos_xy` (`[15:0]` signed `int16_t x`, `[31:16]` signed `int16_t y`)
- `dword 3`: `ctrl` (`[0]` `SHOW`, `[31:1]` reserved `0`)
- Cursor position and visibility take effect on the next frame regardless of `ENABLE` state (`HAS_CURSOR_IMAGE` is preserved across `ENABLE 1->0` transitions, §13.2).

##### `CMD_DISP_QUERY_MODES` (0x55)
Enumerates fixed display modes supported by hardware (9 dwords, 36 bytes, DSQ control queue):
- `dword 0`: Header (`opcode = 0x55`, `dwords = 9`, `flags`: `[8]` `COMP_WRITE`, `[9]` `COMP_IRQ`, others `0`)
- `dword 1`: `display_id`
- `dword 2-3`: `dst_pa[63:0]` (64-byte aligned host PA / IOVA for 64-byte `GhciDisplayModesHeader` followed by up to `max_modes` 64-byte `GhciDisplayModeDesc` records)
- `dword 4`: `max_modes` (`>= 0`; total output buffer is `64 + 64 * max_modes` bytes)
- `dword 5-6`: `comp_pa[63:0]` (8-byte aligned host PA / IOVA)
- `dword 7-8`: `comp_val[63:0]` (`comp_val[63:56]` must be `0` if `COMP_WRITE == 1`)

##### `CMD_DISP_EVENT_SETUP` (0x56)
Configures or disables the display event log ring (7 dwords, 28 bytes, DSQ control queue):
- `dword 0`: Header (`opcode = 0x56`, `dwords = 7`, `flags`: `[0]` `ENABLE`, `[8]` `COMP_WRITE`, `[9]` `COMP_IRQ`, others `0`)
- `dword 1`: `display_id`
- `dword 2-3`: `event_ring_pa[63:0]` (64-byte aligned host PA / IOVA; ignored when `ENABLE == 0`)
- `dword 4`: `ring_cfg`:
  - `[15:0]`: `capacity_entries` (power of 2, `>= 2` when `ENABLE == 1`; `0` when `ENABLE == 0`)
  - `[19:16]`: `event_enable_mask` (`[0]` `VSYNC`, `[1]` `HOTPLUG`, `[2]` `UNDERFLOW`, `[3]` `DISP_ERROR`)
  - `[20]`: `irq_enable` (`1` = raise `GHCI_IRQ_DISPLAY` after each written event record becomes globally visible; `0` = no interrupt per event)
  - `[31:21]`: Reserved (`0`)
- `dword 5-6`: `comp_pa[63:0]` (8-byte aligned host PA / IOVA; ignored when `COMP_WRITE == 0`; PA `0` is valid when `COMP_WRITE == 1`)
- **Completion & Indexing**: When `COMP_WRITE == 1`, hardware writes the 64-bit `setup_next_seq` (`1 <= setup_next_seq < 2^56`) directly to `*comp_pa` with `[63]` cancel (`0` on normal setup, `1` if cancelled during reset) and `[62:56] = 0`. Event `seq` starts at `1` after reset (`CTRL.RESET` clears `ENABLE = 0` and resets next `seq` to `1`). Ring slot index is `slot = (seq - setup_next_seq) % capacity_entries`.
- **`ENABLE == 0`**: the `COMP_WRITE` rule above applies unchanged (`setup_next_seq` is written when `COMP_WRITE == 1`). Events occurring while the event ring is disabled are discarded and consume no `seq`, so the `setup_next_seq` written for `ENABLE == 0` is the `seq` that the first event after the next `ENABLE == 1` setup will carry (the last assigned `seq + 1`, or `1` if no event has been assigned since reset).
- **Reconfiguration boundary**: when `CMD_DISP_EVENT_SETUP` changes `ENABLE`, the ring address, or the capacity, every event with `seq < setup_next_seq` (assigned under the previous configuration) has been written to the previous ring before `*comp_pa` is written; events with `seq >= setup_next_seq` follow the new configuration (written to the new ring, or discarded when `ENABLE == 0`).

##### `CMD_DISP_I2C_XFER` (0x57)
Executes a DDC (EDID or sink I2C register) transfer in the DSQ control queue (10 dwords, 40 bytes):
- `dword 0`: Header (`opcode = 0x57`, `dwords = 10`, `flags`: `[0]` `WRITE`, `[1]` `HAS_OFFSET`, `[2]` `HAS_SEG`, `[8]` `COMP_WRITE`, `[9]` `COMP_IRQ`, others `0`)
- `dword 1`: `display_id` (requires `HAS_I2C == 1` in Word 23`[20]`, else `INVALID_OP`)
- `dword 2`: `addr_cfg` (`[6:0]` `slave_addr_7b`, `[7]` `0`, `[15:8]` `reg_offset`, `[23:16]` `segment` for E-DDC `0x30`, `[31:24]` `0`)
- `dword 3`: `xfer_bytes` (`1..256`; `0` or `> 256` raises `INVALID_OP`)
- `dword 4-5`: `buf_pa[63:0]` (4-byte aligned host PA / IOVA of 4-byte `GhciDisplayI2cBufHeader` + `xfer_bytes` payload)
- `dword 6-7`: `comp_pa[63:0]` (8-byte aligned host PA / IOVA)
- `dword 8-9`: `comp_val[63:0]` (`comp_val[63:56]` must be `0` if `COMP_WRITE == 1`)
- **Bus Wire Sequences (`S` = START, `Sr` = Repeated START, `P` = STOP, `addr(W/R)` = 7-bit address + R/W bit)**:

  | `WRITE` | `HAS_OFFSET` | `HAS_SEG` | Wire Sequence |
  | :---: | :---: | :---: | :--- |
  | `0` | `0` | `0` | `S`, `addr(R)`, `data[0..N-1]`, `P` |
  | `0` | `1` | `0` | `S`, `addr(W)`, `reg_offset`, `Sr`, `addr(R)`, `data[0..N-1]`, `P` |
  | `0` | `0` | `1` | `S`, `0x30(W)`, `segment`, `Sr`, `addr(R)`, `data[0..N-1]`, `P` |
  | `0` | `1` | `1` | `S`, `0x30(W)`, `segment`, `Sr`, `addr(W)`, `reg_offset`, `Sr`, `addr(R)`, `data[0..N-1]`, `P` |
  | `1` | `0` | `0` | `S`, `addr(W)`, `data[0..N-1]`, `P` |
  | `1` | `1` | `0` | `S`, `addr(W)`, `reg_offset`, `data[0..N-1]`, `P` |
  | `1` | `0` | `1` | `S`, `0x30(W)`, `segment`, `Sr`, `addr(W)`, `data[0..N-1]`, `P` |
  | `1` | `1` | `1` | `S`, `0x30(W)`, `segment`, `Sr`, `addr(W)`, `reg_offset`, `data[0..N-1]`, `P` |

- **`bytes_done`**: Number of payload data bytes (`data[]`, excluding slave address, segment, and offset bytes) successfully transferred/ACKed (`0..xfer_bytes`; equals `xfer_bytes` on `OK`, `0` if NACKed on address/segment/offset or `CANCELLED` before start, or partial byte count on mid-payload NACK/TIMEOUT/BUS_ERROR).

##### `CMD_DISP_COMMIT` (0x58)
Queues one change of Plane 0, of the video underlay, or of both, that takes effect as a whole at one VSYNC (24 dwords, 96 bytes, DSQ primary plane queue; requires `CAP_DISP_UNDERLAY == 1`):
- `dword 0`: Header (`opcode = 0x58`, `dwords = 24`, `flags = 0`)
- `dword 1`: `display_id`
- `dword 2`: `flags`:
  - `[0]`: `GHCI_COMMIT_PRIMARY` (0x1) — Change Plane 0 to `dword 6..9`. When `0`, Plane 0 keeps its image and `dword 6..9` MUST be `0`
  - `[1]`: `GHCI_COMMIT_UNDERLAY` (0x2) — Change the underlay. When `0`, the underlay keeps its state, `flags[2]` and `flags[6]` MUST be `0`, and `dword 10..20` MUST be `0`
  - `[2]`: `GHCI_COMMIT_UNDERLAY_ENABLE` (0x4) — `1` = show the underlay described by `dword 10..20`; `0` = remove the underlay (`flags[6]` and `dword 10..20` MUST be `0`)
  - `[3]`: `GHCI_COMMIT_RECORD_ENABLE` (0x8) — Write a 16-byte `GhciFlipRecord` to `record_pa`
  - `[4]`: `GHCI_COMMIT_WAIT_GPU_IDLE` (0x10) — As `GHCI_FLIP_FLAG_WAIT_GPU_IDLE` of `CMD_FLIP`
  - `[5]`: `GHCI_COMMIT_RECORD_IRQ` (0x20) — As `GHCI_FLIP_FLAG_RECORD_IRQ` of `CMD_FLIP` (requires `RECORD_ENABLE == 1`)
  - `[6]`: `GHCI_COMMIT_OVER_PRIMARY` (0x40) — Show the underlay in its whole rectangle and do not look at Plane 0 there, whatever `ALPHA_PREMULTIPLIED` is
  - `[31:7]`: Reserved (`0`). `flags[1:0] == 0` raises `INVALID_OP`
- `dword 3`: `value` (`[30:0]` `flip_cookie`; `[31]` reserved `0` on input)
- `dword 4-5`: `record_pa[63:0]` (as `CMD_FLIP`; ignored if `RECORD_ENABLE == 0`)
- `dword 6-7`: `primary_base[63:0]` (the rules of `CMD_FLIP` `base` for Plane 0)
- `dword 8`: `primary_stride_bytes` (`> 0`, multiple of 64)
- `dword 9`: `primary_format` (`[7:0]` `GhciFormat` ID with `FMT_SCANOUT == 1`; `[8]` `ALPHA_PREMULTIPLIED`: `1` = the alpha of Plane 0 selects or mixes the underlay (§13.4), allowed for the `R8G8B8A8` and `B8G8R8A8` formats only; `[31:9]` `0`)
- `dword 10-11`: `luma_base[63:0]` (64-byte aligned physical address of the Y plane; the address range rules of `CMD_FLIP` `base`)
- `dword 12-13`: `chroma_base[63:0]` (64-byte aligned physical address of the interleaved Cb, Cr plane; same rules)
- `dword 14`: `luma_stride_bytes` (multiple of 64, `>= src_x + src_w`)
- `dword 15`: `chroma_stride_bytes` (multiple of 64, `>= src_x + src_w`)
- `dword 16`: `video_format`:
  - `[7:0]`: `GhciFormat` ID, one of `GhciDisplayPlaneCaps.formats` (`0xD3` `G8_B8R8_2PLANE_420_UNORM`)
  - `[9:8]`: `matrix` (`0` = BT.601, `1` = BT.709, `2..3` reserved)
  - `[10]`: `FULL_RANGE` (`0` = limited range, `1` = full range)
  - `[11]`: `CHROMA_X_CENTRE` (`0` = chroma on the even luma columns, `1` = midway between two luma columns)
  - `[12]`: `CHROMA_Y_TOP` (`0` = chroma midway between two luma lines, `1` = on the even luma lines). `[12:11]` are used when `GhciDisplayPlaneCaps.plane_flags[7]` is `1` and ignored otherwise
  - `[15:13]`: Reserved (`0`)
  - `[19:16]`: `layout`, the arrangement of the samples in memory (`0` = linear; every value whose bit in `GhciDisplayPlaneCaps.layout_flags` is `0` is `INVALID_OP`)
  - `[31:20]`: Reserved (`0`)
- `dword 17`: `src_pos` (`[15:0]` x, `[31:16]` y, in luma samples, both even)
- `dword 18`: `src_size` (`[15:0]` width, `[31:16]` height, in luma samples, both even and `>= 2`)
- `dword 19`: `dst_pos` (`[15:0]` signed `int16_t` x, `[31:16]` signed `int16_t` y, in display pixels; the rectangle may reach beyond any edge of the display when `plane_flags[4]` (`CLIP`) is `1`)
- `dword 20`: `dst_size` (`[15:0]` width, `[31:16]` height, in display pixels, both `>= 1`)
- `dword 21-23`: Reserved (`0`)
- **Semantics**: The planes named by the packet change together at the start of vertical blanking; no frame shows one plane changed and the other not. While `ENABLE == 0` the change is taken immediately, as for `CMD_FLIP`. There is no immediate form. One `GhciFlipRecord` covers the packet, and `last_flip_cookie_primary` is updated from it. Ordering, `WAIT_GPU_IDLE`, L2 flushing, cancellation and reclaiming are those of a Plane 0 `CMD_FLIP` (§13.2).

##### `CMD_DISP_QUERY_PLANES` (0x59)
Writes what the underlay of a display can do (9 dwords, 36 bytes, DSQ control queue; requires `CAP_DISP_UNDERLAY == 1`):
- `dword 0`: Header (`opcode = 0x59`, `dwords = 9`, `flags`: `[8]` `COMP_WRITE`, `[9]` `COMP_IRQ`, others `0`)
- `dword 1`: `display_id`
- `dword 2-3`: `dst_pa[63:0]` (64-byte aligned host PA / IOVA)
- `dword 4`: `dst_bytes` (`>= 64` and multiple of 64; hardware writes `min(dst_bytes, struct_bytes)` bytes of `GhciDisplayPlaneCaps`, §13.2)
- `dword 5-6`: `comp_pa[63:0]` (8-byte aligned host PA / IOVA; ignored if `COMP_WRITE == 0`)
- `dword 7-8`: `comp_val[63:0]` (`comp_val[63:56]` must be `0` if `COMP_WRITE == 1`)

### 7.4 Unallocated & Reserved Command Ranges

All conforming GHCI 1.1 drivers and hardware operate exclusively using the structured command packets (§7.2, §7.3) and virtual memory commands (§11.2). Unlisted opcodes outside §7.2 raise `GHCI_FAULT_KIND_INVALID_OP` (Kind 1).

8. In-Memory Pipeline State and Descriptors
------------------------------------------

### 8.1 Architectural Principles

In traditional architectures, pipeline state changes required hundreds of
MMIO register writes or `SET_REG` packets per draw call, generating massive bus
chatter and stalling the CPU driver thread.

GHCI 1.0 moves all static and semi-static pipeline states into **in-memory
immutable data structures**:
- **Bake Once, Execute Anywhere:** Host driver software validates state
  combinations and bakes `GhciPipelineState` objects into shared memory during
  pipeline creation.
- **Single Pointer Binding:** Switching pipelines requires only a 3-dword
  `CMD_BIND_PIPELINE(pso_va)` packet.
- **Fast Hardware Prefetch:** The Command Processor prefetches the 128-byte
  PSO in two 64-byte burst reads, broadcasting configuration registers to
  VF, SU, RX, and ROP in parallel.

### 8.2 Immutable Pipeline State Object (`GhciPipelineState`)

The `GhciPipelineState` structure is exactly 128 bytes (aligned to 64 or 128
bytes) ([`include/ghci_cmd.h`](../include/ghci_cmd.h)):

| Byte Offset | Dword | Field Name | Type | Description |
| --- | :---: | --- | --- | --- |
| `0x00` | dw0-1 | `vs_code_va` | uint64_t | Vertex Shader instruction base (64-bit GPU VA) |
| `0x08` | dw2-3 | `fs_code_va` | uint64_t | Fragment Shader instruction base (64-bit GPU VA) |
| `0x10` | dw4-5 | `cs_code_va` | uint64_t | Compute Shader instruction base (64-bit GPU VA) |
| `0x18` | dw6-7 | `ms_code_va` | uint64_t | Mesh Shader instruction base (64-bit GPU VA; standalone Task shaders unsupported in GHCI 1.0) |
| `0x20` | dw8 | `flags` | uint32_t | `[2:0]` topology, `[3]` primitive restart, `[4]` depth clamp, `[5]` logic op enable, `[9:6]` logic op opcode (`0..15`), `[10]` alpha to coverage, `[11]` sample shading, `[15:12]` sample mask, `[16]` has_ext_stages (1 = 256-byte GhciPipelineStateExt, dw32..63 active) |
| `0x24` | dw9 | `raster_state` | uint32_t | `[1:0]` cull mode, `[2]` front face CW, `[4:3]` polygon mode, `[5]` depth bias enable, `[13:6]` line width (8-bit unsigned 4.4 fixed-point: `16 = 1.0`, max `255 = 15.9375`; values `0..15` clamp to `16 = 1.0`; see `CMD_SET_DYNAMIC_STATE` `0x04` for ATG1 erratum), `[14]` rasterizer discard enable |
| `0x28` | dw10 | `depth_stencil_state` | uint32_t | `[0]` depth test, `[1]` depth write, `[4:2]` depth op, `[5]` stencil test, `[8:6]` front fail op, `[11:9]` front pass op, `[14:12]` front depth fail op, `[17:15]` front compare op, `[20:18]` back fail op, `[23:21]` back pass op, `[26:24]` back depth fail op, `[29:27]` back compare op, `[30]` separate back stencil enable |
| `0x2C` | dw11 | `blend_state` | uint32_t | `[0]` blend enable, `[5:1]` src color factor, `[10:6]` dst color factor, `[13:11]` color op, `[18:14]` src alpha, `[23:19]` dst alpha, `[26:24]` alpha op, `[30:27]` write mask |
| `0x30` | dw12 | `vertex_strides` | uint32_t | Default 8-bit strides for bindings 0..3 (`[7:0]`, `[15:8]`, `[23:16]`, `[31:24]`). Used as static fallback when `CMD_BIND_VERTEX_BUFFERS` specifies `stride_bytes == 0xFFFFFFFF` (`GHCI_STRIDE_FROM_PSO`). Dynamic strides 0..4095 in `CMD_BIND_VERTEX_BUFFERS` are authoritative, with stride 0 valid for reading a single element |
| `0x34` | dw13 | `shader_resource_limits` | uint32_t | `[7:0] used_regs_vs` (1..63, allocating `r0..r62`), `[15:8] used_regs_fs` (1..63), `[23:16] used_regs_cs` (1..63, also applies to `ms_code_va`), `[31:24] varying_count` (0..16) |
| `0x38` | dw14 | `compute_local_size` | uint32_t | `[9:0] local_size_x` (1..1024), `[19:10] local_size_y` (1..1024), `[29:20] local_size_z` (1..64); `0` on any axis of a pipeline with a compute or mesh program raises `INVALID_OP` at `CMD_BIND_PIPELINE`. The dword is `0` in a pipeline without such a program; any other value raises `INVALID_OP`. Encodings up to 1024; hardware limits are `min({256, 256, 64}, max_invocations)` and `max_invocations = min(256, 32 * floor(RESIDENT_WARPS / NUM_SU))` (§8.6) |
| `0x3C` | dw15 | `compute_lds_and_flags` | uint32_t | `[15:0] lds_bytes` (`0` or power of two `<= min(32768, CAP_LDS_SIZE_KB * 1024)`; exceeding limit raises `INVALID_OP` at `CMD_BIND_PIPELINE`), `[16] fs_centroid`, `[17] fs_depth_export`, `[18] fs_discard` (`1` = the fragment program can execute `kill`, or can export a `SAMPLE_MASK` that clears a covered sample), `[19] fs_side_effects` (`1` = FS has global or image stores or atomics; early-Z/Hi-Z MUST NOT suppress FS unless `fs_force_early_tests == 1`), `[20] fs_force_early_tests` (`1` = D/S/bounds tests, writes, and occlusion counting run before FS even when `fs_discard == 1` or `fs_side_effects == 1`, taking precedence over `fs_side_effects`; MUST NOT be combined with `fs_depth_export`), `[21] fs_no_barycentrics` (`1` = the fragment program does not read the `r0..r2` it starts with), `[22] fs_no_depth_in` (the same for `r3`), `[23] fs_no_frag_coord` (`r4`, `r5`), `[24] fs_no_sample_mask_in` (`r6`); a register so named has undefined contents at entry, a device may write it or not, and nothing else changes: coverage, helper lanes, `EXEC`, `mask` and the depth and stencil tests are those of the pipeline without the bit (`[24:21]` require `CAP_FS_INPUT_SKIP == 1`, otherwise reserved, `0`), `[31:25] reserved` (`0`) |
| `0x40..0x7F` | dw16-31 | `attributes[16]` | 16 × 4 B | Packed vertex input attributes: 16 entries of 4 bytes each |

#### Extended Pipeline State Object (`GhciPipelineStateExt`, 256 Bytes)

When `flags[16]` (`has_ext_stages`) is 1, the Command Processor fetches a 256-byte descriptor spanning dw0 through dw63, supporting Tessellation and Geometry Shader stages:

| Byte Offset | Dword | Field Name | Type | Description |
| --- | :---: | --- | --- | --- |
| `0x00..0x7F` | dw0-31 | *Core PSO* | 128 B | Identical to standard `GhciPipelineState` dw0..31 above |
| `0x80` | dw32-33 | `tcs_code_va` | uint64_t | Tessellation Control Shader instruction base (64-bit GPU VA) |
| `0x88` | dw34-35 | `tes_code_va` | uint64_t | Tessellation Evaluation Shader instruction base (64-bit GPU VA) |
| `0x90` | dw36-37 | `gs_code_va` | uint64_t | Geometry Shader instruction base (64-bit GPU VA) |
| `0x98` | dw38 | `tess_state` | uint32_t | `[5:0] input_patch_control_points` (1..32), `[11:6] output_patch_control_points` (1..32), `[13:12] domain` (0: Tri, 1: Quad, 2: Isoline), `[15:14] spacing` (0: Equal, 1: Fractional Even, 2: Fractional Odd), `[16] domain_orientation` (0: CCW, 1: CW), `[17] point_mode`, `[24:18] cp_stride_words` (0..127 words per CP), `[31:25] patch_stride_128b` (1..127 x 128B patch LDS size; must satisfy `patch_stride_128b * 128 >= 0x220 + output_points * cp_stride * 4`) |
| `0x9C` | dw39 | `gs_state` | uint32_t | `[3:0] input_topology` (0: Points, 1: Lines, 2: LineStrip, 3: Triangles, 4: TriangleStrip, 5: TriangleFan, 6: LinesAdj, 7: LineStripAdj, 8: TrianglesAdj, 9: TriangleStripAdj), `[6:4] output_topology` (0: Points, 1: LineStrip, 2: TriangleStrip), `[15:7] max_vertices` (1..256), `[21:16] invocations` (1..32), `[23:22] stream_count` (0..3 -> 1..4 streams, reserved), `[30:24] output_stride_words` (1..127 words per output vertex), `[31]` reserved |
| `0xA0` | dw40 | `shader_resource_limits_ext` | uint32_t | `[7:0] used_regs_tcs` (1..63), `[15:8] used_regs_tes` (1..63), `[23:16] used_regs_gs` (1..63), `[31:24] reserved` |
| `0xA4` | dw41 | `geom_spill_va_lo` | uint32_t | Geometry Shader spill memory ring buffer GPU VA `[31:0]` (64-byte aligned; 0 = LDS internal only) |
| `0xA8` | dw42 | `geom_spill_va_hi` | uint32_t | Geometry Shader spill memory ring buffer GPU VA `[63:32]` |
| `0xAC` | dw43 | `geom_spill_size_bytes` | uint32_t | Size in bytes of spill ring buffer |
| `0xB0` | dw44 | `geom_spill_stride_bytes` | uint32_t | Maximum per-invocation spill slice size |
| `0xB4` | dw45 | `tess_state_ext` | uint32_t | *(GHCI 1.1)* `[0]` `domain_origin` (`0`: Upper-Left [`VK_TESSELLATION_DOMAIN_ORIGIN_UPPER_LEFT`, GHCI 1.0 default], `1`: Lower-Left [`VK_TESSELLATION_DOMAIN_ORIGIN_LOWER_LEFT`, `VK_KHR_maintenance2`]); `[31:1]` reserved (`0`). Placed at dw45 because `tess_state` (dw38) occupies all 32 bits in GHCI 1.0, preserving 100% binary compatibility |
| `0xB8..0xFF` | dw46-63 | `reserved[18]` | 18 × 4 B | Reserved for future pipeline extensions (ray tracing, amplification, etc.); must be 0 |

**Shader Stage Entry Points & Reserved Bits:**
`vs_code_va`, `fs_code_va`, `cs_code_va`, and `ms_code_va` are 64-bit GPU virtual addresses pointing directly to the first executable instruction of each shader program (no container or reflection headers). When `flags[16]` is set, `tcs_code_va`, `tes_code_va`, and `gs_code_va` specify entry points for extended stages. For Mesh shaders (`ms_code_va`), the register allocation limit is governed by `used_regs_cs` (dw13 `[23:16]`). Reserved bits in `dw8..dw15` (`flags[31:17]`, `raster_state[31:15]`, `depth_stencil_state[31]`, `blend_state[31]`, `compute_local_size[31:30]`, `compute_lds_and_flags[31:25]`, and `[24:21]` when `CAP_FS_INPUT_SKIP == 0`) MUST be `0`; non-zero raises `GHCI_FAULT_KIND_INVALID_OP` at `CMD_BIND_PIPELINE`. A graphics PSO MUST have `fs_code_va != 0` unless `raster_state[14]` (`rasterizer_discard_enable`) is `1`; if a PSO with `fs_code_va == 0` is bound and `CMD_SET_DYNAMIC_STATE` `0x11` subsequently clears `rasterizer_discard_enable` to `0`, the next draw raises `GHCI_FAULT_KIND_INVALID_OP`. For a pipeline without a fragment shader when `rasterizer_discard_enable == 0`, the driver supplies the two-instruction null fragment program of §12.11.

**State Encodings (include/ghci_cmd.h):**
- **Topology (`flags[2:0]`)**: `0`: `POINT`, `1`: `LINE`, `2`: `LINE_STRIP`, `3`: `TRIANGLE`, `4`: `TRIANGLE_STRIP`, `5`: `TRIANGLE_FAN` (triangle `i` = `v[i+1], v[i+2], v[0]`, provoking vertex `v[i+1]`, with primitive restart), `7`: `PATCH_LIST` (tessellation patch primitive). Value `6` raises `GHCI_FAULT_KIND_INVALID_OP`. Geometry shader adjacency topologies (lines/triangles with adjacency) are configured authoritatively via `GhciPipelineStateExt.gs_state.input_topology`.
- **Primitive Assembly**: Let `v[0], v[1], ...` be the vertices of one *run*. A run starts at the first vertex of each instance and after each restart index. Primitives are formed only from vertices of the same run:

  | Topology | Primitive `i` of a run (vertex `0`, `1`, `2`) | Vertices that are dropped |
  | --- | --- | --- |
  | `POINT` | `v[i]` | none |
  | `LINE` | `v[2i], v[2i+1]` | a last single vertex |
  | `LINE_STRIP` | `v[i], v[i+1]` | a run of one vertex |
  | `TRIANGLE` | `v[3i], v[3i+1], v[3i+2]` | the last one or two vertices |
  | `TRIANGLE_STRIP`, `i` even | `v[i], v[i+1], v[i+2]` | a run of one or two vertices |
  | `TRIANGLE_STRIP`, `i` odd | `v[i], v[i+2], v[i+1]` | as above |
  | `TRIANGLE_FAN` | `v[i+1], v[i+2], v[0]` | a run of one or two vertices |

  `i` starts at `0` in every run, so the first triangle of a strip after a restart is an even one. Primitives are drawn in this order, run after run and instance after instance. Whether the vertex shader runs for a vertex that no primitive uses, and how many times it runs for a vertex that several primitives share, is not defined.
- **Primitive Restart (`flags[3]`, dynamic state `0x12`)**: Applies to indexed draws only, and to every topology including the lists. The restart index is the largest value of the index type (`0xFFFF` for `UINT16`, `0xFFFFFFFF` for `UINT32`); it is compared before `vertex_offset` is added. A restart index ends the run, drops the vertices of an unfinished primitive, and is not a vertex itself. Consecutive, leading, and trailing restart indices draw nothing. When restart is disabled, the same index value is an ordinary index.
- **Primitive Number**: The primitive number that the fragment shader sees when no shader exports `PRIMITIVE_ID` counts the primitives of an instance from `0` in the order above. It is not reset by a restart, and dropped vertices do not advance it. Culled and clipped primitives are counted.
- **Logic Operations (`flags[9:6]`)**: `0`: `CLEAR`, `1`: `AND`, `2`: `AND_REVERSE`, `3`: `COPY`, `4`: `AND_INVERTED`, `5`: `NO_OP`, `6`: `XOR`, `7`: `OR`, `8`: `NOR`, `9`: `EQUIV`, `10`: `INVERT`, `11`: `OR_REVERSE`, `12`: `COPY_INVERTED`, `13`: `OR_INVERTED`, `14`: `NAND`, `15`: `SET`.
- **Cull Mode (`raster_state[1:0]`)**: `0`: `NONE`, `1`: `FRONT`, `2`: `BACK`, `3`: `FRONT_AND_BACK`.
- **Front Face (`raster_state[2]`)**: `0`: `CCW`, `1`: `CW`.
- **Polygon Mode (`raster_state[4:3]`)**: `0`: `FILL`, `1`: `LINE`, `2`: `POINT`. `LINE` and `POINT` are available only when `EXT_CAP_FEATURE2[25]` (`CAP_FILL_MODE_NON_SOLID`) is `1`; when it is `0`, a graphics pipeline with either raises `GHCI_FAULT_KIND_INVALID_OP` at `CMD_BIND_PIPELINE`.
- **Compare Ops (`depth_stencil_state[4:2]`, `[17:15]`, `[29:27]`)**: `0`: `NEVER`, `1`: `LESS`, `2`: `EQUAL`, `3`: `LEQUAL`, `4`: `GREATER`, `5`: `NEQUAL`, `6`: `GEQUAL`, `7`: `ALWAYS`.
- **Stencil Operations (`depth_stencil_state[8:6]`, `[11:9]`, `[14:12]`, `[20:18]`, `[23:21]`, `[26:24]`)**: `0`: `KEEP`, `1`: `ZERO`, `2`: `REPLACE`, `3`: `INCR_CLAMP`, `4`: `DECR_CLAMP`, `5`: `INVERT`, `6`: `INCR_WRAP`, `7`: `DECR_WRAP`. Dynamic stencil compare/write masks and references are configured via `CMD_SET_DYNAMIC_STATE` (0x26, `state_id = 0x03`).
- **Blend Operations (`blend_state[13:11]`, `[26:24]`)**: `0`: `ADD`, `1`: `SUBTRACT`, `2`: `REVERSE_SUBTRACT`, `3`: `MIN`, `4`: `MAX`.
- **Blend Factors (`blend_state[5:1]`, `[10:6]`, `[18:14]`, `[23:19]`)**:
  `0`: `ZERO`, `1`: `ONE`, `2`: `SRC_COLOR`, `3`: `ONE_MINUS_SRC_COLOR`, `4`: `DST_COLOR`, `5`: `ONE_MINUS_DST_COLOR`,
  `6`: `SRC_ALPHA`, `7`: `ONE_MINUS_SRC_ALPHA`, `8`: `DST_ALPHA`, `9`: `ONE_MINUS_DST_ALPHA`,
  `10`: `CONSTANT_COLOR`, `11`: `ONE_MINUS_CONSTANT_COLOR`, `12`: `CONSTANT_ALPHA`, `13`: `ONE_MINUS_CONSTANT_ALPHA`,
  `14`: `SRC_ALPHA_SATURATE`, `15`: `SRC1_COLOR`, `16`: `ONE_MINUS_SRC1_COLOR`, `17`: `SRC1_ALPHA`, `18`: `ONE_MINUS_SRC1_ALPHA` (blend factors `15..18` require `CAP_DUAL_SOURCE == 1`; using them when `CAP_DUAL_SOURCE == 0` raises `GHCI_FAULT_KIND_INVALID_OP`).
- **Color Write Mask (`blend_state[30:27]`)**: `bit 27`: R, `bit 28`: G, `bit 29`: B, `bit 30`: A.
- **Independent Attachment Blending (`CAP_MRT_BLEND`)**: When `EXT_CAP_FEATURE[15] == 1`, the driver can dynamically configure per-attachment blend states for color attachments 0..7 via `CMD_SET_DYNAMIC_STATE` (0x26, `state_id = 0x07..0x0E`). When `CAP_MRT_BLEND == 0`, `blend_state` (dw11) applies globally across all active color attachments.

Each attribute entry (`GhciVertexAttribute`, 4 bytes / 32 bits) is packed as follows:
- `[7:0] format`: Vertex format code (`GhciFormat` ID).
- `[11:8] binding`: Vertex buffer binding slot index (0..15).
- `[12] input_rate`: Input rate (`0` = Per-Vertex, `1` = Per-Instance).
- `[31:13] offset`: Byte offset within vertex buffer (0..524,287 bytes, 512 KiB range).

Helper macro (`GHCI_VERTEX_ATTR_PACK`, with `GHCI_MAKE_VERTEX_ATTR` as an alias in [`include/ghci_cmd.h`](../include/ghci_cmd.h)):
```c
#define GHCI_MAKE_VERTEX_ATTR(fmt, bind, rate, off) \
    GHCI_VERTEX_ATTR_PACK(fmt, bind, rate, off)
```

### 8.3 In-Memory Resource Descriptors

#### Texture Descriptor (`GhciTextureDescriptor`, 32 Bytes)
A compact 32-byte structure describing a texture resource:

| Byte Offset | Field Name | Type | Description |
| --- | --- | --- | --- |
| `0x00` | `base_address` | uint64_t | 64-bit GPU virtual address of level 0 texel data (64-byte aligned for images, §8.5.2; when `flags[6]` `TEXEL_BUFFER == 1`, aligned to `max(element_bytes, 16)` bytes, else `GHCI_FAULT_KIND_INVALID_OP`) |
| `0x08` | `width` | uint16_t | Width in texels (`1..MAX_TEX_EXTENT`). When `flags[6]` (`TEXEL_BUFFER`) is `1` (GHCI 1.1), `{height, width}` forms a 32-bit `uint32_t texel_count` (`1..maxTexelBufferElements`, `>= 65,536`) |
| `0x0A` | `height` | uint16_t | Height in texels (`1..MAX_TEX_EXTENT`; `1` for 1D). High 16 bits of `texel_count` when `flags[6]` (`TEXEL_BUFFER`) is `1` |
| `0x0C` | `depth` | uint16_t | 1D/2D `ARRAY==0`: `1`; 1D/2D `ARRAY==1`: layer count (`1..MAX_ARRAY_LAYERS`); 3D: depth (`1..MAX_TEX_DEPTH_3D`, `ARRAY==1` is `INVALID_OP`); Cube `ARRAY==0`: `6` (else `INVALID_OP`); Cube `ARRAY==1` raises `INVALID_OP` in GHCI 1.1 (no 4-coord texture instruction in GSI1) |
| `0x0E` | `format` | uint8_t | `GhciFormat` code (encodes sRGB, UNORM/SNORM/INT/FLOAT directly; e.g. `R8G8B8A8_UNORM = 0x20`, `B8G8R8A8_UNORM = 0x28`, `R5G6B5_UNORM_P16 = 0x02`, `D24_UNORM_S8_UINT = 0x74`, `D32_SFLOAT = 0x72`, BC1..7 = `0x80..0x8F`, ETC2 = `0x90..0x99`). For non-`TEXEL_BUFFER` descriptors, the format's `SAMPLED` capability bit for the selected tiling (`TILED == 1` -> `OPTIMAL.SAMPLED`, `TILED == 0` -> `LINEAR.SAMPLED`, §3.2.5) MUST be `1` (else `GHCI_FAULT_KIND_INVALID_OP`) |
| `0x0F` | `mip_levels` | uint8_t | Number of mipmap levels (`1..MAX_MIP_LEVELS` reported in `CMD_QUERY_CAPS` Word 27`[3:0]`; `0` or `> MAX_MIP_LEVELS` raises `INVALID_OP`) |
| `0x10` | `row_pitch_bytes` | uint32_t | Level 0 texel row pitch in bytes: must be `0` (reserved; MUST be `0` when `TEXEL_BUFFER == 1`) or equal to the normative level 0 row bytes computed per §8.5.2 (for `TILED == 1`, `roundup(width, 4) * ps`; mismatch raises `INVALID_OP`). |
| `0x14` | `slice_pitch_bytes`| uint32_t | `0` = the layer/face stride computed per §8.5.2 from this descriptor's `width`, `height` and `mip_levels` (MUST be `0` when `TEXEL_BUFFER == 1`). Non-zero, for `dimension` 0, 1, or 3 (any `ARRAY` value): explicit layer/face stride in bytes. It MUST be a multiple of `64` and `>=` the computed layer/face size per §8.5.2, else `INVALID_OP`. With `ARRAY == 0` and `dimension != 3`, the value is validated the same way and otherwise unused. For `dimension == 2` (3D), it MUST be `0` or equal to the computed level 0 slice bytes. |
| `0x18` | `sample_count` | uint8_t | MSAA sample count (1, 2, or 4; `> 1` requires `CAP_MSAA`, `mip_levels == 1`, `dimension == 1` (2D), `TILED == 0`, and non-block format, else `INVALID_OP`) |
| `0x19` | `dimension` | uint8_t | 0=1D, 1=2D, 2=3D, 3=CubeMap |
| `0x1A` | `flags` | uint16_t | `[0]` `TILED` (`0`=Linear, `1`=Optimal Tiled, restricted to non-block 2B/4B formats with `FMT[format].OPTIMAL != 0`, else `INVALID_OP`); `[1]` reserved (`0`, sRGB comes solely from `format`); `[2]` `STENCIL_ASPECT` (`1`=sample stencil aspect of depth-stencil format; ignored for a format without stencil); `[4:3]` `ROW_ALIGN_LOG2` (row width alignment in texels for `sample_count == 1`, linear non-block formats: `2^ROW_ALIGN_LOG2` texels, `1..8` texels; ignored when `TILED == 1`, `_BLK`, MSAA, or `ROW_ALIGN_64B == 1`); `[5]` `ARRAY` (`1`=arrayed 1D/2D); `[6]` `TEXEL_BUFFER` *(GHCI 1.1)* (`1` = 1D typed uniform texel buffer: `{height, width}` is 32-bit `texel_count >= 1`; MUST satisfy `base_address % max(element_bytes, 16) == 0`, `dimension == 0`, `TILED == 0`, `STENCIL_ASPECT == 0`, `ROW_ALIGN_LOG2 == 0`, `ARRAY == 0`, `mip_levels == 1`, `sample_count == 1`, `depth == 1`, `row_pitch_bytes == 0`, `slice_pitch_bytes == 0`, and `FMT[format].BUFFER.UNIFORM_TEXEL_BUFFER == 1`, else `GHCI_FAULT_KIND_INVALID_OP`; §12.9); `[7]` `ROW_ALIGN_64B` *(GHCI 1.1)* (`1` = 64-byte row alignment across all mip levels per §8.5.2; *not supported on ATG1*); `[15:8]` reserved (`0`) |
| `0x1C` | `component_swizzle` | uint32_t | Component swizzle mappings: `[2:0]` R swizzle, `[5:3]` G swizzle, `[8:6]` B swizzle, `[11:9]` A swizzle (`0`: ZERO, `1`: ONE, `2`: R, `3`: G, `4`: B, `5`: A; note `0` is ZERO, so drivers MUST write `R=2, G=3, B=4, A=5` for an identity view), `[31:12]` reserved (`0`); a value of `6..7` or `[31:12] != 0` raises `GHCI_FAULT_KIND_INVALID_OP` when a texture instruction uses the descriptor |

**Null Descriptor & Validation Timing (GHCI 1.1)**:
- A `GhciTextureDescriptor` whose 32 bytes are all zero is a **null descriptor** in GHCI 1.1 (returns `0, 0, 0, 0x3F800000` on `texl`/`texb`/`texf`/`texg`, `0` on `texsz*`, and `0, 0, 0, 0` on `texqlod` without faulting per §12.9; note that ATG1 raises `INVALID_OP` on an all-zero in-memory texture descriptor, so GHCI 1.0 drivers/hardware use out-of-bounds slots or `table_va == 0` for null descriptors).
- Descriptor contents are validated **only** when a texture instruction executes with at least one lane in `EXEC` selecting that entry; lanes outside `EXEC` never cause a descriptor fetch or fault.
- Consistent with §7.3 (`CMD_BIND_DESCRIPTOR_TABLE`), §8.4, and §12.9, an out-of-bounds sampler index or unbound sampler table (`samp_table_va == 0`) makes `texl`/`texb`/`texg`/`texqlod` read a null descriptor without faulting (`texf` and `texsz*` ignore the sampler tables; see §12.9 for exact return values and ATG1 `texqlod` erratum).

#### Sampler Descriptor (`GhciSamplerDescriptor`, 16 Bytes)
A compact 16-byte structure describing texture sampling parameters:

| Byte Offset | Field Name | Type | Description |
| --- | --- | --- | --- |
| `0x00` | `min_filter` | uint8_t | 0=Nearest, 1=Linear |
| `0x01` | `mag_filter` | uint8_t | 0=Nearest, 1=Linear |
| `0x02` | `mipmap_mode` | uint8_t | 0=Nearest, 1=Linear |
| `0x03` | `address_mode_u` | uint8_t | 0=Repeat, 1=MirroredRepeat, 2=ClampToEdge, 3=ClampToBorder, 4=MirrorClampToEdge (requires `CAP_MIRROR_CLAMP_TO_EDGE`, Word 18`[6]`, else `INVALID_OP`) |
| `0x04` | `address_mode_v` | uint8_t | 0=Repeat, 1=MirroredRepeat, 2=ClampToEdge, 3=ClampToBorder, 4=MirrorClampToEdge (requires `CAP_MIRROR_CLAMP_TO_EDGE`) |
| `0x05` | `address_mode_w` | uint8_t | 0=Repeat, 1=MirroredRepeat, 2=ClampToEdge, 3=ClampToBorder, 4=MirrorClampToEdge (requires `CAP_MIRROR_CLAMP_TO_EDGE`) |
| `0x06` | `compare_enable` | uint8_t | 1 = Enable depth comparison (Percentage-Closer Filtering) |
| `0x07` | `compare_op` | uint8_t | Depth compare operator (`0`: NEVER, `1`: LESS, `2`: EQUAL, `3`: LEQUAL, `4`: GREATER, `5`: NOTEQUAL, `6`: GEQUAL, `7`: ALWAYS) |
| `0x08` | `lod_bias_fx8` | int16_t | Signed 8.8 fixed-point LOD bias (values outside `[-16.0, +15.996]` are clamped to `[-16.0, +15.996]`) |
| `0x0A` | `min_lod_fx4` | uint8_t | Unsigned 4.4 fixed-point minimum LOD clamp |
| `0x0B` | `max_lod_fx4` | uint8_t | Unsigned 4.4 fixed-point maximum LOD clamp |
| `0x0C` | `max_anisotropy` | uint8_t | Ignored in GHCI 1.1; the driver writes `1` (`0` and `1` both mean none) |
| `0x0D` | `border_color_type` | uint8_t | 0=TransparentBlack, 1=OpaqueBlack, 2=OpaqueWhite, 3=CustomTable; `4..255` raise `GHCI_FAULT_KIND_INVALID_OP` when a texture instruction uses the sampler. A component that the texture format does not have is replaced as in §8.5.3, so a transparent border of an `R8` texture has `A = 1`. A CustomTable color is used as it is: it is not clamped to the range of the format, and it is linear for an `SRGB` format |
| `0x0E` | `border_color_idx` | uint8_t | Index (0..15) into 16-entry table of 128-bit border colors (`{ r, g, b, a }`), bound via `CMD_SET_DYNAMIC_STATE` with `state_id = 0x10` taking 64-bit session GPU VA in `table_va` |
| `0x0F` | `flags` | uint8_t | `[0]` `unnormalized_coords`: `0` = Normalized `[0.0, 1.0]`, `1` = Unnormalized `[0.0, width/height]`; `[2:1]` `reduction_mode` *(GHCI 1.1)*: `0` = WeightedAverage (default), `1` = Min, `2` = Max, `3` = Reserved (`INVALID_OP`; `1..2` require `CAP_SAMPLER_MINMAX == 1`, `compare_enable == 0`, `ycbcr_enable == 0`, and `FMT2[id]` `OPT_SAMPLED_FILTER_MINMAX` (`[34]`, when `TILED == 1`) or `LIN_SAMPLED_FILTER_MINMAX` (`[46]`, when `TILED == 0`) `== 1`, else `GHCI_FAULT_KIND_INVALID_OP`; zero-weight texels are excluded from min/max, NaNs are ignored if any non-NaN texel contributes, and `texg` uses standard gather without min/max); `[3]` `ycbcr_enable` *(GHCI 1.1)* (`1` = apply `ycbcr_conv_idx` from `GHCI_DYNAMIC_STATE_YCBCR_TABLE`, requires `CAP_SAMPLER_YCBCR == 1`, `ycbcr_table_va != 0`, `compare_enable == 0`, `reduction_mode == 0`, `unnormalized_coords == 0`, `address_mode_* == 2` [`ClampToEdge`], else `GHCI_FAULT_KIND_INVALID_OP`); `[7:4]` `ycbcr_conv_idx` (`0..15`; must be `0` when `ycbcr_enable == 0`, else `INVALID_OP`) |

#### Buffer Descriptor (`GhciBufferDescriptor`, 16 Bytes)
A compact 16-byte structure describing raw, uniform, storage, or texel buffers:

| Byte Offset | Field Name | Type | Description |
| --- | --- | --- | --- |
| `0x00` | `base_address` | uint64_t | 64-bit GPU virtual address of buffer base (software/compiler ABI when `flags[2] INLINE_CONST == 1`: `base_address[8:0]` is the dword offset `0..511` in the constant bank and `base_address[63:9]` is `0`; the offset is absolute, read with `lwc` and not `lwc.rel`, and an inline uniform block lies in the first 512 words on every device) |
| `0x08` | `size_bytes` | uint32_t | Buffer range in bytes (when `flags[2] INLINE_CONST == 1`: `4..256`, `size_bytes % 4 == 0`, and `base_address[8:0] + size_bytes / 4 <= 512`) |
| `0x0C` | `stride_bytes` | uint16_t | Element stride in bytes for texel buffers; 0 for raw/uniform/inline |
| `0x0E` | `format` | uint8_t | Format code (`GhciFormat`) for typed texel buffers; 0 for uniform/storage/inline |
| `0x0F` | `flags` | uint8_t | `[0]` ReadOnly (`1` when `INLINE_CONST == 1`), `[1]` Coherent, `[2]` `INLINE_CONST` *(GHCI 1.1 software/compiler ABI for `VK_EXT_inline_uniform_block`, paired with `CMD_LOAD_CONST` `flags[0]`; `GhciBufferDescriptor` is not fetched by hardware, §8.4)*, `[7:3]` reserved (`0`) |

#### Y'CbCr Conversion Descriptor (`GhciYcbcrConversionDesc`, 64 Bytes, GHCI 1.1 `CAP_SAMPLER_YCBCR`)
Bound via `CMD_SET_DYNAMIC_STATE` `state_id = 0x17` (`GHCI_DYNAMIC_STATE_YCBCR_TABLE`, 16 entries × 64 bytes, 64-byte aligned):

| Byte Offset | Field Name | Type | Description |
| --- | --- | --- | --- |
| `0x00` | `ycbcr_model` | uint8_t | `0`=RGB_IDENTITY, `1`=YCBCR_IDENTITY, `2`=BT709, `3`=BT601, `4`=BT2020 (`>4` raises `INVALID_OP`) |
| `0x01` | `ycbcr_range` | uint8_t | `0`=ITU_FULL, `1`=ITU_NARROW (`>1` raises `INVALID_OP`) |
| `0x02` | `x_chroma_offset` | uint8_t | `0`=COSITED_EVEN, `1`=MIDPOINT (`>1` raises `INVALID_OP`; must match `FMT2` `COSITED_CHROMA_SAMPLES` / `MIDPOINT_CHROMA_SAMPLES` for the texture's format & tiling, else `INVALID_OP`) |
| `0x03` | `y_chroma_offset` | uint8_t | `0`=COSITED_EVEN, `1`=MIDPOINT (`>1` raises `INVALID_OP`; must match `FMT2` chroma offset bit, else `INVALID_OP`) |
| `0x04` | `chroma_filter` | uint8_t | `0`=NEAREST, `1`=LINEAR (`>1` raises `INVALID_OP`; `1` requires `FMT2` `SAMPLED_YCBCR_LINEAR == 1`, else `INVALID_OP`) |
| `0x05` | `force_explicit_reconstruction` | uint8_t | `0` or `1` (`>1` raises `INVALID_OP`) |
| `0x06..0x07` | `reserved0` | uint16_t | `0` (non-zero raises `INVALID_OP`) |
| `0x08` | `plane1_offset_bytes` | uint32_t | Plane 1 (Cb/CbCr) byte offset from `base_address` (64-byte aligned `% 64 == 0`; must be `> 0` on 2/3-plane `0xD2..0xD5` when `plane1_va == 0`, and `0` on 1-plane `0xD0`/`0xD1` or when `plane1_va != 0`, else `INVALID_OP`) |
| `0x0C` | `plane2_offset_bytes` | uint32_t | Plane 2 (Cr) byte offset from `base_address` (64-byte aligned `% 64 == 0`; must be `> 0` on 3-plane `0xD2`/`0xD4` when `plane2_va == 0`, and `0` on 1/2-plane `0xD0`/`0xD1`/`0xD3`/`0xD5` or when `plane2_va != 0`, else `INVALID_OP`) |
| `0x10` | `plane1_va` | uint64_t | Disjoint Plane 1 GPU VA (64B aligned; non-zero requires `FMT2` `DISJOINT == 1` and 2/3-plane format, else `INVALID_OP`) |
| `0x18` | `plane2_va` | uint64_t | Disjoint Plane 2 GPU VA (64B aligned; non-zero requires `FMT2` `DISJOINT == 1` and 3-plane `0xD2`/`0xD4`, else `INVALID_OP`) |
| `0x20` | `chroma_row_pitch_bytes` | uint32_t | Chroma plane row pitch in bytes (`0` = derived per §8.5.2; must be `0` on 1-plane `0xD0`/`0xD1`, else `INVALID_OP`) |
| `0x24` | `components` | uint32_t | Pre-conversion component swizzle (`[2:0]` R, `[5:3]` G, `[8:6]` B, `[11:9]` A; values `0..5` per `GhciTextureDescriptor.component_swizzle`, `6..7` or `[31:12] != 0` raise `INVALID_OP`; applied prior to `ycbcr_model` conversion while `GhciTextureDescriptor.component_swizzle` applies after) |
| `0x28..0x3F` | `reserved1[6]` | uint32_t[6] | `0` (non-zero raises `INVALID_OP`) |

- **Y'CbCr Sampling & Texture Restrictions**: Sampling a Y'CbCr format (`0xD0..0xD5`) requires `ycbcr_enable == 1` (sampling with `ycbcr_enable == 0` raises `INVALID_OP`), `dimension == 1` (2D), `mip_levels == 1`, `ARRAY == 0`, `sample_count == 1`, and `texl`/`texb` (using `texf`, `texg`, or `.c` depth-compare on `0xD0..0xD5` raises `GHCI_FAULT_KIND_INVALID_OP`).

### 8.4 Descriptor Tables, Push Constants & Shader Resource Binding

Resource binding follows a flat, table-based descriptor architecture with separate Graphics and Compute binding points across `8` descriptor sets (`set 0..7`, `GHCI_MAX_DESCRIPTOR_SETS = 8` reported in `CMD_QUERY_CAPS` Word 26`[7:0]`):
- The driver allocates arrays of `GhciTextureDescriptor` (32 bytes), `GhciSamplerDescriptor` (16 bytes), or `GhciBufferDescriptor` (16 bytes) structures in session GPU VA space.
- `CMD_BIND_DESCRIPTOR_TABLE` (`0x23`) binds a **texture** (`TABLE_KIND = 0`, 32-byte entries) or **sampler** (`TABLE_KIND = 1`, 16-byte entries) descriptor table independently to set `0..7` for Graphics (`BIND_POINT = 0`) or Compute (`BIND_POINT = 1`), along with its bounds `table_size_16b` (table size in 16-byte units).
- **Texture & Sampler Lookup (6-bit `.idx` Single Encoding, §12.9)**:
  In all GSI1 texture instructions (`texl`, `texg`, `texb`, `texqlod`, `texf`, `texsz`), `w1[21]` (`I/R`) selects immediate vs. GPR register indexing (`w1[31]` must be `0`):
  - **Immediate mode (`w1[21] == 0`)**: `tex_field[5:0]` (`{w1[15:14], w1[20:17]}`) indexes Set `0`'s texture table (`0..63`) at `tex_table_va[0] + tex_idx * 32`, and `samp_field[5:0]` (`{w1[30], w1[16], w1[9:6]}`) indexes Set `0`'s sampler table (`0..63`) at `samp_table_va[0] + samp_idx * 16`.
  - **Register mode (`w1[21] == 1`)**: `tex_field[5:0]` and `samp_field[5:0]` name general-purpose registers (`r0..r62` only; constant words `c` and system operands are invalid). The low 16 bits of each GPR hold `{set_id[2:0] (bits [15:13]), index[12:0] (bits [12:0], 0..8191)}`, indexing `tex_table_va[set_id] + index * 32` and `samp_table_va[set_id] + index * 16`.
  - **Bounds & Null Descriptors**: Out-of-bounds texture indices (`(i * 2 + 2) > tex_table_size_16b[set]`) or unbound texture tables (`tex_table_va == 0`) resolve to a null descriptor without faulting (`texl`/`texb`/`texf`/`texg` return `0, 0, 0, 0x3F800000`, `texsz*` returns `0`, and `texqlod` returns `0, 0, 0, 0` per §12.9); out-of-bounds sampler indices (`(j + 1) > samp_table_size_16b[set]`) or unbound sampler tables (`samp_table_va == 0`) make `texl`/`texb`/`texg`/`texqlod` read a null descriptor (`texf` and `texsz*` ignore the sampler tables, §12.9).
  - **Cache Keys & Invalidation**:
    - The CP descriptor and PSO prefetch buffers are keyed by `(session, descriptor GPU VA)` (or cleared on `CMD_BIND_DESCRIPTOR_TABLE` / `CMD_BIND_SESSION`); binding a different `table_va` never returns entries from the previous table. Modifying descriptor memory in place requires issuing `CMD_BARRIER` (`0x31`) with `GHCI_BARRIER_FLAG_INVAL_DESCRIPTOR` (`flags[5] == 1`), `CMD_BARRIER2` (`0x38`, when `CAP_SYNC2 == 1`) with `cache_flags[5] == 1` or `AUTO_CACHE_OPS` + `DESCRIPTOR_READ`, or `CMD_BIND_DESCRIPTOR_TABLE` with `flags[1] INVAL_CACHE == 1` before subsequent draws/dispatches (`CMD_FENCE` does not invalidate descriptor caches).
    - `CMD_BIND_PIPELINE` reads the PSO from memory every time it executes (there is no cross-bind PSO cache).
    - Shader machine code is cached by `(session, VA)` in the `I$`; rewriting executable memory that was executed since the last `INVAL_ICACHE` requires `CMD_BARRIER`/`CMD_BARRIER2` with `INVAL_ICACHE` before the next draw/dispatch.
    - `CMD_BIND_SESSION` drains all units and invalidates unit caches (`I$`, `L1D`, `T$`, CP descriptor and PSO prefetch buffers) automatically; `CMD_SESSION_CLOSE(s)` invalidates entries for session `s`, and `CTRL.RESET` invalidates all unit caches.
- **Buffer Descriptors**:
  Buffer descriptor table base addresses (or buffer addresses themselves) are loaded into the Shader Unit constant bank via `CMD_LOAD_CONST`, and shaders fetch buffer bases via `lw` / `ld.64` / `.a64` (`base + binding_offset_bytes + element_idx * 16` + dynamic offset). Because texture/sampler tables are latched internally per `(BIND_POINT, TABLE_KIND, set)`, `CMD_BIND_DESCRIPTOR_TABLE` does NOT write to `c[24..31]`, leaving the entire `c[0..31]` window (`128` bytes) freely available for push constants without any register conflict.

#### In-Memory Render Pass Descriptor (`GhciRenderPassDesc`, 192 Bytes; `GhciRenderPassDescExt`, 256 Bytes)

Pointed to by `CMD_BEGIN_RENDER_PASS` via `render_pass_desc_va`. Provides complete definitions for up to 8 color attachments, depth/stencil attachment, color 0 resolve target, and framebuffer dimensions/sampling (192 bytes, 64-byte aligned). In GHCI 1.1, setting `rp_flags[0]` (`GHCI_RP_FLAG_HAS_EXT`) extends the structure by one 64-byte burst to 256 bytes (`GhciRenderPassDescExt`), adding independent **Depth/Stencil Resolve** (`VK_KHR_depth_stencil_resolve`), per-attachment **layer strides** for **Layered Rendering** (`layers > 1`; `MAX_FB_LAYERS >= 256` under `CAP_VK13_PROFILE`), and optional **Multiview** `view_mask`:

```c
typedef struct GhciColorAttachmentDesc {
    uint64_t image_va;         /* Color attachment GPU virtual address (64-bit GPU VA) */
    uint32_t row_pitch_bytes;  /* Row pitch in bytes (supports up to 4 GiB pitch) */
    uint8_t  format;           /* GhciFormat ID (e.g. GHCI_FMT_R8G8B8A8_UNORM = 0x20) */
    uint8_t  ops;              /* [1:0] LoadOp (0: Load, 1: Clear, 2: DontCare, 3: reserved -> INVALID_OP), [3:2] StoreOp (0: Store, 1: DontCare, 2: None, 3: reserved -> INVALID_OP), [7:4] reserved 0 (non-zero -> INVALID_OP) */
    uint8_t  mip_level;        /* Reserved (MUST be 0) */
    uint8_t  base_array_layer; /* Reserved (MUST be 0) */
} GhciColorAttachmentDesc;

typedef struct GhciDepthStencilAttachmentDesc {
    uint64_t depth_stencil_va; /* Depth/stencil GPU virtual address (64-bit GPU VA) */
    uint32_t row_pitch_bytes;  /* Row pitch in bytes */
    uint8_t  format;           /* GhciFormat with FMT[id].DEPTH_STENCIL == 1 (0x70..0x75, section 8.5.1) */
    uint8_t  ops;              /* [1:0] DepthLoadOp, [3:2] DepthStoreOp, [5:4] StencilLoadOp, [7:6] StencilStoreOp (same valid encodings as color ops; reserved -> INVALID_OP) */
    uint8_t  mip_level;        /* Reserved (MUST be 0) */
    uint8_t  base_array_layer; /* Reserved (MUST be 0) */
} GhciDepthStencilAttachmentDesc;

typedef struct GhciResolveAttachmentDesc {
    uint64_t resolve_va;       /* Multisample resolve target GPU VA (0 = disabled) */
    uint32_t row_pitch_bytes;  /* Row pitch in bytes */
    uint8_t  format;           /* Resolve destination GhciFormat */
    uint8_t  mode;             /* [1:0] ColorResolveMode (GHCI_COLOR_RESOLVE_*: 0=Average, 1=Min, 2=Max, 3=SampleZero; [7:2] reserved 0 -> INVALID_OP) */
    uint8_t  mip_level;        /* Reserved (MUST be 0) */
    uint8_t  base_array_layer; /* Reserved (MUST be 0) */
} GhciResolveAttachmentDesc;

typedef struct GhciDepthStencilResolveDesc { /* GHCI 1.1: 16 bytes */
    uint64_t resolve_va;       /* 1x depth/stencil resolve target GPU VA (0 = disabled) */
    uint32_t row_pitch_bytes;  /* Row pitch in bytes */
    uint8_t  format;           /* Resolve destination GhciFormat */
    uint8_t  resolve_modes;    /* [2:0] depth_resolve_mode, [3] rsvd 0, [6:4] stencil_resolve_mode, [7] rsvd 0 (GHCI_DS_RESOLVE_*: 0=None, 1=SampleZero, 2=Average[INVALID_OP], 3=Min, 4=Max) */
    uint8_t  mip_level;        /* Reserved (0) */
    uint8_t  base_array_layer; /* Reserved (0) */
} GhciDepthStencilResolveDesc;

typedef struct GhciRenderPassDesc {
    /* 0x00 - 0x7F: 8 Color Attachments (16 bytes each = 128 bytes total) */
    GhciColorAttachmentDesc colors[8];
    /* 0x80 - 0x8F: Depth/Stencil Attachment (16 bytes) */
    GhciDepthStencilAttachmentDesc depth_stencil;
    /* 0x90 - 0x9F: Multisample Resolve Attachment for Color 0 (16 bytes) */
    GhciResolveAttachmentDesc resolve;
    /* 0xA0 - 0xBF: Framebuffer Dimensions & Sample/Clear Config (32 bytes) */
    uint16_t width;            /* Framebuffer width in pixels (1..MAX_TEX_EXTENT) */
    uint16_t height;           /* Framebuffer height in pixels (1..MAX_TEX_EXTENT) */
    uint16_t layers;           /* Array layer count (1..MAX_FB_LAYERS; >= 256 under CAP_VK13_PROFILE) */
    uint8_t  samples;          /* Sample count: 1, 2, or 4 (MSAA) */
    uint8_t  rp_flags;         /* [0] GHCI_RP_FLAG_HAS_EXT (256B GhciRenderPassDescExt), [1] GHCI_RP_FLAG_DYNAMIC_RENDERING, [7:2] reserved (0; 0 in GHCI 1.0) */
    uint64_t clear_color_table_va; /* 64-bit GPU VA pointing to table of 8 x 16-byte 128-bit clear color entries (128 bytes total); 0 = default */
    uint64_t reserved1;        /* Reserved (0) */
    uint64_t reserved2;        /* Reserved (0); base struct size = 192 bytes, 64-byte aligned */
} GhciRenderPassDesc;

typedef struct GhciRenderPassDescExt { /* GHCI 1.1: 256 bytes, 64-byte aligned, active when rp_flags[0] == 1 */
    GhciRenderPassDesc base;                       /* 0x00 - 0xBF (192 bytes) */
    GhciDepthStencilResolveDesc depth_stencil_resolve; /* 0xC0 - 0xCF (16 bytes) */
    uint32_t color_layer_stride_bytes[8];          /* 0xD0 - 0xEF (32 bytes): per-color layer stride (64B aligned; mandatory non-zero when layers > 1 and bound, 0 if unbound) */
    uint32_t ds_layer_stride_bytes;                /* 0xF0 - 0xF3 (4 bytes): D/S layer stride (64B aligned; mandatory non-zero when layers > 1 and bound, 0 if unbound) */
    uint32_t resolve_layer_stride_bytes;           /* 0xF4 - 0xF7 (4 bytes): Color 0 resolve layer stride (64B aligned; mandatory non-zero when layers > 1 and bound, 0 if unbound) */
    uint32_t ds_resolve_layer_stride_bytes;        /* 0xF8 - 0xFB (4 bytes): D/S resolve layer stride (64B aligned; mandatory non-zero when layers > 1 and bound, 0 if unbound) */
    uint32_t view_mask;                            /* 0xFC - 0xFF (4 bytes): Multiview mask (0 unless CAP_MULTIVIEW == 1) */
} GhciRenderPassDescExt;
```

**Attachment Memory Layout & Subresource Rules**:
- **Strict Linear Layout & Row Pitch**: Color, depth/stencil, and resolve attachments always use **linear row layouts** (`TILED == 0`). The hardware ROP directly uses the driver-provided `row_pitch_bytes` as the row stride ($y \times \text{row\_pitch\_bytes}$) and requires `row_pitch_bytes >= P_min` where $P_{\text{min}} = \text{roundup}(\text{width}, 2) \times S_a \times ps$ and `row_pitch_bytes` is a multiple of $\min(64, 2 \times S_a \times ps)$ (`S_a` is `samples` for color and depth/stencil attachments and `1` for resolve targets). A bound attachment or resolve target whose `row_pitch_bytes` is `< P_min` or not a multiple of $\min(64, 2 \times S_a \times ps)$ raises `GHCI_FAULT_KIND_INVALID_OP` at `CMD_BEGIN_RENDER_PASS`. *(Erratum: ATG1 checks only the resolve target, against `width * bytes`.)* A single-sample image that is rendered to, including by the driver's own clear, copy and blit draws, MUST use `ROW_ALIGN_LOG2 >= 1` or `ROW_ALIGN_64B`; MSAA images always use `roundup(width, 2) * samples * ps` with `ROW_ALIGN_64B == 0`, and drivers targeting ATG1 use `ROW_ALIGN_LOG2 >= 1`. For an image to also be sampled by the Texture Unit, drivers set `row_pitch_bytes` to a normative row stride of §8.5.2 (`ROW_ALIGN_LOG2 = 1` for single-sample attachments, i.e. $P_{\text{min}} = \lceil \text{width} / 2 \rceil \times 2 \times ps$; $\lceil \text{width} / 2 \rceil \times 2 \times S \times ps$ for multisample $S \in \{2, 4\}$; or `ROW_ALIGN_64B = 1` in `GhciTextureDescriptor.flags[7]` for 64B alignment when zero-copy scanout+sampling is needed).
- **Direct Subresource Base Addressing**: The attachment pointers (`image_va`, `depth_stencil_va`, `resolve_va`, `depth_stencil_resolve.resolve_va`) must point directly to the 64-byte aligned base GPU virtual address of the specific subresource slice (mip level, base array layer 0 of the render pass) being rendered to.
- **Reserved Subresource Fields**: `mip_level` and `base_array_layer` in all attachment structures MUST be `0` (non-zero raises `GHCI_FAULT_KIND_INVALID_OP`).
- **Depth/Stencil Format**: The `format` of a bound `depth_stencil` attachment MUST have `FMT[id]` `LINEAR.DEPTH_STENCIL` (`[13]`) `== 1` (§3.2.5; attachments are linear). A format whose bit is `0` raises `GHCI_FAULT_KIND_INVALID_OP` (Kind 1) at `CMD_BEGIN_RENDER_PASS`.
- **Extension Presence (`rp_flags[0] == 0`)**: When `rp_flags[0] == 0`, bytes `0xC0..0xFF` (`GhciRenderPassDescExt`) are not fetched, `view_mask` is `0`, and depth/stencil resolve is disabled.
- **Layered Rendering (`layers > 1`, GHCI 1.1)**:
  - `layers` must satisfy `1 <= layers <= MAX_FB_LAYERS` (where `MAX_FB_LAYERS = Word 31[27:16] + 1`; `layers == 0` or `layers > MAX_FB_LAYERS` raises `GHCI_FAULT_KIND_INVALID_OP`). Under `CAP_VK13_PROFILE == 1`, `MAX_FB_LAYERS` MUST be `>= 256` (satisfying Vulkan 1.3 `maxFramebufferLayers >= 256`).
  - When `layers > 1`, `rp_flags[0]` MUST be `1` and every bound attachment (`*_va != 0`) MUST have a non-zero `*_layer_stride_bytes` (set to the image's `slice_pitch_bytes` for arrays/cubes or `plane_bytes` for 3D slices). When `rp_flags[0] == 1`, each `*_layer_stride_bytes` MUST be `0` or a multiple of `64` that is `>= roundup(height * row_pitch_bytes, 64)`; it MUST be `0` for an unbound attachment (`*_va == 0`); and `layers * stride` MUST NOT exceed `2^32` bytes. A violation raises `GHCI_FAULT_KIND_INVALID_OP` at `CMD_BEGIN_RENDER_PASS`. When `layers == 1` the value is validated but not used.
  - When a geometry-producing shader (VS, TES, GS, or MS) exports `LAYER` (`target 0x005`, §12.10.3) with value $L$:
    - If $0 \le L < \text{layers}$, hardware targets layer $L$ of every bound attachment at $\text{base\_va} + L \times \text{effective\_layer\_stride}$, where $\text{effective\_layer\_stride}$ is the corresponding `*_layer_stride_bytes` field in `GhciRenderPassDescExt` (when `rp_flags[0] == 1` and non-zero), or `roundup(height * row_pitch_bytes, 64)` when `layers == 1` and `0`.
    - If $L \ge \text{layers}$, the primitive is safely discarded without writing out-of-bounds memory or faulting. If a shader does not export `LAYER`, $L$ defaults to `0`.
  - Hardware clear operations (`LoadOp == Clear` / `clear_flags`) and automatic end-of-pass resolves iterate across all `layers` (`0 .. layers - 1`) when `view_mask == 0`, or strictly across active views `v` with `(view_mask >> v) & 1 == 1` when `view_mask != 0` (non-set bits of `view_mask` are never cleared, rendered, stored, or resolved).
- **Dynamic Rendering (`VK_KHR_dynamic_rendering`, `rp_flags[1]`)**: Setting `GHCI_RP_FLAG_DYNAMIC_RENDERING` (`rp_flags[1] == 1`) marks a dynamic rendering pass (`vkCmdBeginRendering` / `vkCmdEndRendering`) without a pre-baked render pass object; execution semantics, attachment bounds, clear/resolve behavior, and `layers` handling are identical to standard `CMD_BEGIN_RENDER_PASS`. Setting `rp_flags[1] == 1` when `EXT_CAP_FEATURE2[3]` (`CAP_DYNAMIC_RENDERING == 0`) raises `GHCI_FAULT_KIND_KICK_ABSENT` (Kind 2).
- **Multiview (`view_mask`, `0xFC`)**: When `EXT_CAP_FEATURE2[20]` (`CAP_MULTIVIEW == 0`), `view_mask` MUST be `0`, and any non-zero `view_mask` raises `GHCI_FAULT_KIND_KICK_ABSENT` (Kind 2). When `CAP_MULTIVIEW == 1` (requires `MAX_FB_LAYERS >= 6`), a non-zero `view_mask` enables hardware multiview rendering across every view `v` (`0 <= v < 32`) with `(view_mask >> v) & 1 == 1`: all set bits MUST satisfy `v < layers` (otherwise `GHCI_FAULT_KIND_INVALID_OP`, Kind 1). For each active view `v` in ascending order, hardware binds GSI1 operand `126` (`view_idx`) to `v` across all active graphics stages (`VS`, `TCS`, `TES`, `GS`, `MS`, `FS`), ignores any shader `LAYER` (`0x005`) export, and routes attachment reads/writes/clears/resolves strictly to layer `v` using `*_layer_stride_bytes` (mandatory non-zero when `layers > 1`, or dense plane stride when `layers == 1`). Active occlusion queries (`CMD_BEGIN_QUERY`/`CMD_END_QUERY`) during a multiview pass record per-view results into consecutive slots `query_index + k` (`k = 0 .. popcount(view_mask) - 1` in ascending view order). When one query covers both multiview passes and passes with `view_mask == 0`, the samples counted in the latter are added to slot `query_index`. `CMD_END_QUERY` writes as many consecutive slots as the largest `popcount(view_mask)` among the multiview passes the query covers, and their availability words when `AVAILABILITY == 1`, whether or not anything was drawn in those passes: a slot for which nothing was counted receives the result `0`.
- **Multisample Attachments**: 2x and 4x MSAA attachments also adhere to linear layout (per §12.11, sample locations are interleaved linearly across scanlines).
- **Unbound Attachments**:
  - **Binding Consistency**: For every color attachment `colors[k]` and for `depth_stencil`, an attachment is unbound iff BOTH its GPU VA (`image_va` / `depth_stencil_va`) and `format` are `0`. Supplying `*_va != 0` with `format == 0`, or `*_va == 0` with `format != 0` (`(*_va == 0) != (format == 0)`), raises `GHCI_FAULT_KIND_INVALID_OP` (Kind 1) at `CMD_BEGIN_RENDER_PASS`. Similarly, for `resolve` (`GhciResolveAttachmentDesc`) and `depth_stencil_resolve` (`GhciDepthStencilResolveDesc`, when `rp_flags[0] == 1`), when `resolve_va == 0`, ALL remaining fields of that resolve descriptor (`row_pitch_bytes`, `format`, `mode` / `resolve_modes`, `mip_level`, `base_array_layer`, plus the corresponding `*_resolve_layer_stride_bytes` when `rp_flags[0] == 1`) MUST be `0`; any non-zero field with `resolve_va == 0` raises `GHCI_FAULT_KIND_INVALID_OP` (Kind 1).
  - **Color (`colors[k].image_va == 0 && format == 0`)**: Hardware performs no reads or writes for an unbound color attachment. Any fragment shader `COLOR(k, c)` export (including `k == 0`, and `COLOR0_SRC1(c)` when attachment `0` is unbound) targeting an unbound color attachment is silently discarded without reading/writing memory or raising a fault.
  - **Depth/Stencil (`depth_stencil.depth_stencil_va == 0 && format == 0`)**: When no depth/stencil attachment is bound, hardware performs neither depth/stencil tests (including depth bounds test) nor depth/stencil writes — no depth/stencil memory reads or writes occur, and fragments pass unconditionally regardless of pipeline depth/stencil enable bits.

**Attachment Clear & Resolve Semantics**:
- **Priority**: If an attachment's `ops` field specifies `LoadOp == 1 (CLEAR)` OR the corresponding clear flag is asserted in `CMD_BEGIN_RENDER_PASS.flags`, clear execution is mandatory.
- **Clear Value Resolution**:
  - If `clear_color_table_va` is non-zero, attachments $0..7$ read their 128-bit clear colors directly from `clear_color_table_va[i]` (`{ float32[4] / int32[4] / uint32[4] }`), providing complete support for floating-point and integer formats.
  - If `clear_color_table_va` is zero:
    - **Color Attachment 0**: Always cleared using `CMD_BEGIN_RENDER_PASS.color_clear_rgba`: packed `RGBA8` (`[7:0] R, [15:8] G, [23:16] B, [31:24] A`) converted for every format with `<= 8` bits/channel (including `R8` and `R8G8`) and for the packed formats `0x01..0x07`; raw 32-bit float or integer value for single-channel `R32_*` formats; every other format (`R16_*`, `RG16*`, `RGBA16*`, `RG32*`, `RGBA32*`) requires `clear_color_table_va != 0` and raises `GHCI_FAULT_KIND_INVALID_OP` if `clear_color_table_va == 0`.
      - For `UNORM`, `SRGB`, and float formats, each byte `b` stands for the linear value `b / 255`, which is then written by the rules of §8.5.3. With an `SRGB` format the value is encoded, so the byte `0x80` is stored as `0xBC`.
      - For `UINT` and `SINT` formats, each byte is the integer value `0..255`. Its bits are written unchanged, so the byte `0xFF` stores `-1` in an 8-bit `SINT` channel.
      - The color write mask of a pipeline has no effect on a clear, with either form of the clear value. Entries of the table are written by the rules of §8.5.3 as well, and are linear for an `SRGB` format.
    - **Color Attachments 1..7**: Automatically cleared to all zeros (0.0f / integer 0 / transparent black) according to their respective format.
  - Depth buffer: Cleared with `CMD_BEGIN_RENDER_PASS.depth_clear_value`.
  - Stencil buffer: Cleared with `CMD_BEGIN_RENDER_PASS.stencil_clear_value`.
- **Multisample Color & Depth/Stencil Resolve**:
  - `GhciRenderPassDesc.resolve` specifies the automatic hardware resolve destination for color attachment 0 executed at `CMD_END_RENDER_PASS` (`resolve.resolve_va == 0` disables automatic color resolve; `Average` on integer formats raises `INVALID_OP` as in `CMD_RESOLVE_IMAGE`). Note that `GhciResolveAttachmentDesc.mode` (`GHCI_COLOR_RESOLVE_*`: `0=Average, 1=Min, 2=Max, 3=SampleZero`) and `GhciDepthStencilResolveDesc.resolve_modes` (`GHCI_DS_RESOLVE_*`: `0=None, 1=SampleZero, 2=Average[INVALID_OP], 3=Min, 4=Max`) use distinct encodings; headers define distinct `GHCI_COLOR_RESOLVE_*` and `GHCI_DS_RESOLVE_*` prefixes. For multi-target MRT resolve (attachments 1..7), or depth/stencil resolve between formats sharing only one aspect, the driver issues explicit `CMD_RESOLVE_IMAGE` (0x44) commands or shader resolves after `CMD_END_RENDER_PASS`.
  - **Depth/Stencil Resolve (`GhciRenderPassDescExt.depth_stencil_resolve`, GHCI 1.1)**: When `rp_flags[0] == 1` and `depth_stencil_resolve.resolve_va != 0`, hardware executes automatic depth and/or stencil resolve at `CMD_END_RENDER_PASS` across all `layers` (`0 .. layers - 1`) when `view_mask == 0`, or strictly across active views `v` with `(view_mask >> v) & 1 == 1` when `view_mask != 0`:
    - **Mandatory Resolve Modes (when `CAP_MSAA == 1`)**: Whenever `DEVICE_CAPS[31]` (`CAP_MSAA == 1`), hardware MUST support `NONE` (`0`), `SAMPLE_ZERO` (`1`), `MIN` (`3`), and `MAX` (`4`) for both `depth_resolve_mode` (`resolve_modes[2:0]`) and `stencil_resolve_mode` (`resolve_modes[6:4]`). Value `2` (`AVERAGE`) and values `5..7` are reserved and raise `GHCI_FAULT_KIND_INVALID_OP` on depth/stencil attachments.
    - **Independent Modes & Aspect Preservation (`independentResolve = true`, `independentResolveNone = true`)**: `depth_resolve_mode` and `stencil_resolve_mode` may be chosen independently (including setting either one to `NONE` while the other is active). On combined depth/stencil formats (`D24_UNORM_S8_UINT`, `D32_SFLOAT_S8_UINT`), when one aspect's resolve mode is `NONE` and the other is active, hardware MUST write only the active aspect and preserve the unresolved aspect's existing bits in `*resolve_va`.
    - **Validation**:
      - When `depth_stencil_resolve.resolve_va == 0` (disabled): `row_pitch_bytes`, `format`, `resolve_modes`, `mip_level`, and `base_array_layer` MUST all be `0` (non-zero raises `GHCI_FAULT_KIND_INVALID_OP`).
      - When `depth_stencil_resolve.resolve_va != 0`: requires `CAP_MSAA == 1` (else `GHCI_FAULT_KIND_KICK_ABSENT`), `samples > 1`, `depth_stencil.depth_stencil_va != 0`, `resolve_va` 64-byte aligned, `depth_stencil_resolve.format == depth_stencil.format`, `resolve_modes[3] == 0 && resolve_modes[7] == 0`, `mip_level == 0`, `base_array_layer == 0`, and `(depth_resolve_mode != 0 || stencil_resolve_mode != 0)` (else `GHCI_FAULT_KIND_INVALID_OP`). Furthermore, setting `depth_resolve_mode != 0` on a stencil-only format (`GHCI_FMT_S8_UINT`, `0x73`) or setting `stencil_resolve_mode != 0` on a depth-only format (`D16_UNORM`, `X8D24_UNORM_P32`, `D32_SFLOAT`) raises `GHCI_FAULT_KIND_INVALID_OP`.
- **Render Area & Attachment Write-Bounds Guarantee**:
  `CMD_BEGIN_RENDER_PASS.render_area` MUST satisfy `render_area_offset.x + render_area_extent.width <= GhciRenderPassDesc.width` and `render_area_offset.y + render_area_extent.height <= GhciRenderPassDesc.height` (else `GHCI_FAULT_KIND_INVALID_OP`). `render_area_extent.width` and `.height` MUST both be non-zero (else `GHCI_FAULT_KIND_INVALID_OP`). *(Erratum: ATG1 firmware treats a zero width or height as the full framebuffer extent and clamps an out-of-range area; drivers targeting ATG1 never send either.)* LoadOp `Clear` / `clear_flags` clears, LoadOp/StoreOp `DontCare`, and automatic color and depth/stencil resolves at `CMD_END_RENDER_PASS` read and write **only** pixels inside `render_area` of each active layer; pixels outside `render_area` are never written by them. Draw rasterization is clipped to the framebuffer `width x height` and the active scissor, not to `render_area`. Hardware ROP rendering, MSAA sample memory writes, clears, and automatic resolves NEVER write outside the render pass dimensions ($0 \le x < \text{width}$, $0 \le y < \text{height}$, $0 \le L < \text{layers}$) and each bound attachment's `row_pitch_bytes` and layer stride.
- **StoreOp & Fast-Clear Materialization**:
  At `CMD_END_RENDER_PASS`, for every attachment aspect with `StoreOp == Store` (`0`), all pixels of `render_area` hold their final values in memory, including pixels that were only cleared (fast-clear metadata is strictly on-chip, never written to off-chip memory, and does not outlive the pass). `StoreOp == None` (`2`): the store step neither reads nor writes the attachment aspect. Pixels of the aspect that no clear and no fragment of the pass wrote keep their memory contents exactly; pixels that were written, including by `LoadOp == Clear`, are undefined after the pass. For combined depth/stencil formats the rule applies per aspect at byte granularity: storing or materializing one aspect never modifies the bytes of the other. With `StoreOp == DontCare` (`1`), the pixels of `render_area` of that aspect are undefined after the pass. With `LoadOp == DontCare`, the pixels of `render_area` are undefined at the start of the pass and, if not written, after it. A pass beginning with `LoadOp == Load` after a pass that ended with `Store` (or `None` with no writes) observes the exact stored values (used for `VK_KHR_dynamic_rendering` suspend/resume).

#### Descriptor Table Persistence & Dynamic Binding
- Texture and sampler descriptor tables bound to sets `0..7` via `CMD_BIND_DESCRIPTOR_TABLE` remain active per bind point (`Graphics` vs. `Compute`) and persist across draws/dispatches until explicitly rebound or reset (`CMD_BIND_SESSION`, `CMD_SESSION_CLOSE`, or `CTRL.RESET`).
- Shaders access descriptor entries directly:
  - Textures and samplers: Sampled via GSI1 `texl`, `texg`, `texb`, `texqlod`, `texf`, `texsz` instructions (§12.9) using the single 6-bit `.idx` encoding (`w1[21] I/R`: Set 0 static immediate `0..63`, or GPR `{set_id[2:0], index[12:0]}` across sets `0..7`).
  - Uniform / storage buffers: Descriptor table addresses are placed in the constant bank (`CMD_LOAD_CONST`) and read via `lw`, `ld.64`, or `.a64` instructions, or constants read directly via `lwc rd, imm(rs1)`.
  - Array descriptors: Indexed by multiplying element index by descriptor structure size (`16` or `32` bytes), or via dynamic register `.idx` for texture/sampler descriptors.
  - Dynamic offsets: Added by shader code to the buffer base GPU VA loaded from the buffer descriptor before memory instructions.

#### Push Constants & Constant Register Bank (`CMD_LOAD_CONST`)
The on-chip Shader Unit constant bank provides `CONST_BANK_DWORDS` 32-bit words (Word 26, 512 or more). $c[n]$ is word $n$ of the bank:
- **Constant Base (`CAP_CONST_BASE == 1`)**: A draw or dispatch command gives `const_base` in `header.flags[15:8]` (§7.3). In its shaders $c0..c31$ are the bank words `32 * const_base + 0..31`, and `lwc.rel rd, imm(rs1)` reads word `(32 * const_base + rs1 + imm) mod CONST_BANK_DWORDS`. `lwc rd, imm(rs1)` without `.rel` always takes the absolute word number, for values that all draws share. Every shader stage of a draw sees the base of that draw, also while warps of several draws run at the same time. Example: 64 draws with 32 words each use one `CMD_LOAD_CONST_BUFFER` of 2048 words and `const_base = 0..63`.
- **Direct Operand Access ($c0..c31$)**: The 32 words from `32 * const_base` (the first 32 words when `const_base == 0`) map directly to GSI1 7-bit operand numbers 64..95 ($c0..c31$), providing immediate 1-cycle latency operands for arithmetic without register pressure or cache lookups.
- **Extended Constant Access**: Any bank word is read with `lwc rd, imm(rs1)` (absolute word number) or `lwc.rel rd, imm(rs1)` (from `const_base`).
- **Full 128-Byte Push Constant Availability**: All 32 direct words ($c[0..31]$, 128 bytes) are available for push constants loaded via `CMD_LOAD_CONST`. Texture and sampler descriptor tables bound by `CMD_BIND_DESCRIPTOR_TABLE` are latched internally in the Texture Unit (`Graphics` and `Compute` bind points, sets `0..7`) and never overwrite `c[0..31]`. Buffer descriptor set addresses (if needed by shaders) are placed in the constant bank via `CMD_LOAD_CONST` alongside push constants.
- **Extended Constant Loading**: Any region of the bank can be loaded via `CMD_LOAD_CONST(offset_dwords, count_dwords, data...)` or, with `CAP_LOAD_CONST_BUFFER`, via `CMD_LOAD_CONST_BUFFER(offset_dwords, count_dwords, src_va)` prior to draw/dispatch; shaders read any word via `lwc` or `lwc.rel`.
- **Bank Scope (one bank, not per bind point)**: Unlike descriptor tables, the constant bank is a single bank shared by the `Graphics` and `Compute` bind points. When the driver alternates between draws and dispatches, it reloads (via `CMD_LOAD_CONST`) whatever push constants and table addresses the next bind point needs.
- **Load Ordering & Performance Note**: `CMD_LOAD_CONST` takes effect only for draws and dispatches submitted after it; draws and dispatches submitted earlier (including ones still executing) observe the values from before the load (CP waits for the earlier shader work before updating the bank, so per-draw `CMD_LOAD_CONST` updates serialize draws; drivers should load the constants of many draws at once and select them with `const_base` when `CAP_CONST_BASE == 1`, or place per-draw data in buffer memory, when high draw throughput is needed).
- **Session Isolation**: `CMD_BIND_SESSION` deterministically clears the constant bank to `0`, so constant values loaded under one session are never readable by another session (direct operands or `lwc`). Within one session the bank keeps its contents across draws and dispatches until reloaded.

#### Dual-Source Blending & State Encodings
- **Dual-Source Blending Export**: In dual-source blending pipelines (`CAP_DUAL_SOURCE = 1`), the fragment shader exports primary color (`SRC0`) to export targets `0x100..0x103` (`GHCI_EXP_COLOR(0, c)`) and secondary blend color (`SRC1`) to export targets `0x108..0x10B` (`GHCI_EXP_COLOR0_SRC1(c)`) using the `exp` instruction (§12.5, §12.10.3). When `CAP_DUAL_SOURCE == 0`, exports to `0x108..0x10B` are silently discarded by hardware (no fault).
- **Blend and Depth/Stencil Encodings**: Numerical encodings for blend ops, blend factors, logic ops, depth compare ops, and stencil ops in `GhciPipelineState` follow the tables defined in §8.2 and `include/ghci_cmd.h`.

### 8.5 Supported Image Formats, Texture Compression & Dimensions

GHCI 1.1 defines hardware texture, buffer, and render target format capabilities queried per-format via `CMD_QUERY_CAPS` Words `32 .. 32 + FMT_COUNT - 1` (32-bit `FMT[id]`) and Words `FMT2_FIRST_REG .. FMT2_FIRST_REG + 2*FMT_COUNT - 1` (64-bit `FMT2[id]`, §3.2.5). Minimal non-Vulkan devices (such as display-only or blit-only `NUM_SU == 0` devices) have no mandatory 3D formats; implementations advertising the **Vulkan 1.3 Compliance Profile** (`EXT_CAP_FEATURE2[0] CAP_VK13_PROFILE == 1`) MUST support the Vulkan 1.3 mandatory format set defined below.

#### 8.5.1 GHCI Format Table (`0x00..0xD5`) and Feature Rules

GHCI 1.1 defines an 8-bit `GhciFormat` namespace (`0x00..0x99` GHCI 1.0 formats, `0xA0..0xCD` ASTC LDR/HDR, `0xD0..0xD5` Y'CbCr, `0x9A..0x9F`, `0xBC..0xBF`, `0xCE..0xCF`, `0xD6..0xDF` reserved for future standard formats with `FMT[id]` and `FMT2[id]` reading `0`, `0xE0..0xFE` vendor-defined formats, `0xFF` `GHCI_FMT_INVALID` sentinel):
- **Byte & Bit Order**: Array formats (`R8*`, `R16*`, `R32*`, `B8G8R8A8*`) store channels in little-endian memory order from lowest address/bits to highest (`R` at `+0`, `G` at `+1`, etc.; `B` first for `B8G8R8A8*`). Packed 16-bit (`_P16`) and 32-bit (`_P32`) formats specify component bit positions `[pos:width]` from LSB in a little-endian 16-bit/32-bit word (`R`/`G`/`B`/`A` listed MSB-to-LSB in the format name). Block-compressed formats carry the `_BLK` suffix.
- **`0x00` (`GHCI_FMT_NONE`)**: Undefined / disabled attribute slot / untyped buffer.
- **Meaning of the Table**: A row gives the most that a device may support for the format. What a device does support is in `FMT[id]` and `FMT2[id]` (§3.2.5), and a driver uses nothing else. The formats that a device must support are in the list of `CAP_VK13_PROFILE` below. A device that reports `0` for a bit of the table is not at fault. An `SNORM` format that a color attachment entry does not name is not a color attachment.
- **Optional Depth/Stencil Formats**: `S8_UINT` (`0x73`) and `D32_SFLOAT_S8_UINT` (`0x75`) are optional as depth/stencil attachments; `FMT[id]` says whether the device has them, and a render pass with a format that it does not have raises `GHCI_FAULT_KIND_INVALID_OP` (§8.4).
- **IDs without a Row**: Every ID in `0x00..0xDF` that has no row below, including the IDs between two groups (`0x08..0x0F`, `0x14`, `0x25..0x27`, `0x50`, `0x51`, `0x76..0x7F`, etc.), is reserved. `FMT[id]` and `FMT2[id]` read `0`, and use of the ID as an image format raises `GHCI_FAULT_KIND_INVALID_OP`.
- **`0x01..0x0F` (Packed 16/32-bit Color)** & **`0x10..0x6F` (Array 8/16/32-bit Channels, 8-slot group stride: `+0 UNORM, +1 SNORM, +2 UINT, +3 SINT, +4 SRGB (8-bit channels) or SFLOAT (16/32-bit channels)`; only the IDs with a row exist)**:

| Format | `GhciFormat` | Layout / Bytes | Sampled | Color Attach (Blend) | Depth/Stencil | Buffer / Scanout |
| :--- | :---: | :---: | :---: | :---: | :---: | :--- |
| `GHCI_FMT_B4G4R4A4_UNORM_P16` | `0x01` | 2 B (`A[0:4] R[4:4] G[8:4] B[12:4]`) | Point + Linear | Optional (No Blend) | No | — |
| `GHCI_FMT_R5G6B5_UNORM_P16` | `0x02` | 2 B (`B[0:5] G[5:6] R[11:5]`) | Point + Linear | Yes (Blend) | No | SCANOUT |
| `GHCI_FMT_A1R5G5B5_UNORM_P16` | `0x03` | 2 B (`B[0:5] G[5:5] R[10:5] A[15:1]`) | Point + Linear | Yes (Blend) | No | — |
| `GHCI_FMT_A2B10G10R10_UNORM_P32` | `0x04` | 4 B (`R[0:10] G[10:10] B[20:10] A[30:2]`) | Point + Linear | Yes (Blend) | No | VERTEX, UNIFORM_TEXEL, STORAGE, SCANOUT |
| `GHCI_FMT_A2B10G10R10_UINT_P32` | `0x05` | 4 B (`R[0:10] G[10:10] B[20:10] A[30:2]`) | Point | Yes (No Blend) | No | UNIFORM_TEXEL, STORAGE |
| `GHCI_FMT_B10G11R11_UFLOAT_P32` | `0x06` | 4 B (`R[0:11] G[11:11] B[22:10]`) | Point + Linear | Optional (No Blend) | No | VERTEX, UNIFORM_TEXEL, STORAGE |
| `GHCI_FMT_E5B9G9R9_UFLOAT_P32` | `0x07` | 4 B (`R[0:9] G[9:9] B[18:9] Exp[27:5]`) | Point + Linear | No | No | — |
| `GHCI_FMT_R8_UNORM` .. `R8_SINT` | `0x10..0x13` | 1 B | Point + Linear (`UNORM/SNORM`) / Point (`UINT/SINT`) | `UNORM` (Blend), `UINT`/`SINT` (No Blend) | No | VERTEX, UNIFORM_TEXEL |
| `GHCI_FMT_R8G8_UNORM` .. `R8G8_SINT` | `0x18..0x1B` | 2 B | Point + Linear (`UNORM/SNORM`) / Point (`UINT/SINT`) | `UNORM` (Blend), `UINT`/`SINT` (No Blend) | No | VERTEX, UNIFORM_TEXEL |
| `GHCI_FMT_R8G8B8A8_UNORM` .. `SRGB` | `0x20..0x24` | 4 B (`R,G,B,A`) | Point + Linear (`UNORM/SNORM/SRGB`) / Point (`INT`) | `UNORM/SRGB` (Blend), `INT` (No Blend) | No | VERTEX (`UNORM..SINT`), UNIFORM_TEXEL (`UNORM..SINT`), STORAGE (`UNORM..SINT`), SCANOUT (`UNORM/SRGB`) |
| `GHCI_FMT_B8G8R8A8_UNORM`, `SRGB` | `0x28, 0x2C` | 4 B (`B,G,R,A`) | Point + Linear | Yes (Blend) | No | VERTEX (`UNORM`), UNIFORM_TEXEL (`UNORM`), STORAGE (`UNORM`), SCANOUT (`UNORM/SRGB`) |
| `GHCI_FMT_R16_UNORM` .. `R16_SFLOAT` | `0x30..0x34` | 2 B | Point + Linear (`UNORM/SNORM/SFLOAT`) / Point (`INT`) | `SFLOAT` (Blend), `UNORM` (Optional, Blend), `INT` (No Blend) | No | VERTEX, UNIFORM_TEXEL (`UINT/SINT/SFLOAT`) |
| `GHCI_FMT_R16G16_UNORM` .. `SFLOAT` | `0x38..0x3C` | 4 B | Point + Linear (`UNORM/SNORM/SFLOAT`) / Point (`INT`) | `SFLOAT` (Blend), `UNORM` (Optional, Blend), `INT` (No Blend) | No | VERTEX, UNIFORM_TEXEL (`UINT/SINT/SFLOAT`), STORAGE (`SFLOAT`) |
| `GHCI_FMT_R16G16B16A16_UNORM` .. `SFLOAT` | `0x40..0x44` | 8 B | Point + Linear (`UNORM/SNORM/SFLOAT`) / Point (`INT`) | `SFLOAT` (Blend), `UNORM` (Optional, Blend), `INT` (No Blend) | No | VERTEX, UNIFORM_TEXEL (`UINT/SINT/SFLOAT`), STORAGE (`UINT/SINT/SFLOAT`) |
| `GHCI_FMT_R32_UINT`, `SINT`, `SFLOAT` | `0x52..0x54` | 4 B | Point (`UINT/SINT`), Point + Linear (`SFLOAT`) | Yes (`SFLOAT` Blend optional; `INT` No Blend) | No | VERTEX, UNIFORM_TEXEL, STORAGE, STORAGE_ATOMIC (`0x52, 0x53`) |
| `GHCI_FMT_R32G32_UINT`, `SINT`, `SFLOAT` | `0x5A..0x5C` | 8 B | Point (`UINT/SINT`), Point + Linear (`SFLOAT`) | Yes (No Blend) | No | VERTEX, UNIFORM_TEXEL, STORAGE |
| `GHCI_FMT_R32G32B32_UINT`, `SINT`, `SFLOAT` | `0x62..0x64` | 12 B | No | No | No | `VERTEX_BUFFER` **only** (excluded from `OPTIMAL.STORAGE_IMAGE`, `LINEAR.STORAGE_IMAGE` & `STORAGE_TEXEL_BUFFER`) |
| `GHCI_FMT_R32G32B32A32_UINT`, `SINT`, `SFLOAT` | `0x6A..0x6C` | 16 B | Point (`UINT/SINT`), Point + Linear (`SFLOAT`) | Yes (`SFLOAT` Blend optional; `INT` No Blend) | No | VERTEX, UNIFORM_TEXEL, STORAGE |
| `GHCI_FMT_D16_UNORM` | `0x70` | 2 B (`D[0:16]`) | Point + Linear | No | Yes | — |
| `GHCI_FMT_X8D24_UNORM_P32` | `0x71` | 4 B (`D[0:24]`) | Point + Linear | No | Yes | — |
| `GHCI_FMT_D32_SFLOAT` | `0x72` | 4 B (`D[0:32]`) | Point + Linear | No | Yes | — |
| `GHCI_FMT_S8_UINT` | `0x73` | 1 B (`S[0:8]`) | Implementation-reported via Word 32 + `0x73` | No | Optional (Stencil) | — |
| `GHCI_FMT_D24_UNORM_S8_UINT` | `0x74` | 4 B (`D[0:24], S[24:8]`) | Point + Linear | No | Yes | — |
| `GHCI_FMT_D32_SFLOAT_S8_UINT` | `0x75` | 8 B (`D[0:32], S[32:8]`) | Point | No | Optional | — |
| `GHCI_FMT_BC1_RGB_UNORM_BLK`, `SRGB` | `0x80, 0x81` | 4x4 blk, 8 B | Point + Linear | No | No | — |
| `GHCI_FMT_BC1_RGBA_UNORM_BLK`, `SRGB` | `0x82, 0x83` | 4x4 blk, 8 B | Point + Linear | No | No | — |
| `GHCI_FMT_BC2_UNORM_BLK`, `SRGB` | `0x84, 0x85` | 4x4 blk, 16 B | Point + Linear | No | No | — |
| `GHCI_FMT_BC3_UNORM_BLK`, `SRGB` | `0x86, 0x87` | 4x4 blk, 16 B | Point + Linear | No | No | — |
| `GHCI_FMT_BC4_UNORM_BLK`, `SNORM` | `0x88, 0x89` | 4x4 blk, 8 B | Point + Linear | No | No | — |
| `GHCI_FMT_BC5_UNORM_BLK`, `SNORM` | `0x8A, 0x8B` | 4x4 blk, 16 B | Point + Linear | No | No | — |
| `GHCI_FMT_BC6H_UFLOAT_BLK`, `SFLOAT` | `0x8C, 0x8D` | 4x4 blk, 16 B | Point + Linear | No | No | — |
| `GHCI_FMT_BC7_UNORM_BLK`, `SRGB` | `0x8E, 0x8F` | 4x4 blk, 16 B | Point + Linear | No | No | — |

- **ETC2 / EAC Formats (`0x90..0x99`, 4x4 Texel Blocks)**:
  Hardware ETC2 and EAC decompression is reported via `EXT_CAP_FMT0[7]` (`CAP_ETC2`) and per-format words `Word 32 + 0x90..0x99`. Every entry below uses a 4x4 texel block:

| `GhciFormat` | Name | Block Bytes | Channels | Type |
| :---: | :--- | :---: | :---: | :--- |
| `0x90` | `GHCI_FMT_ETC2_R8G8B8_UNORM_BLK` | 8 B | 3 | UNORM |
| `0x91` | `GHCI_FMT_ETC2_R8G8B8_SRGB_BLK` | 8 B | 3 | SRGB |
| `0x92` | `GHCI_FMT_ETC2_R8G8B8A1_UNORM_BLK` | 8 B | 4 | UNORM |
| `0x93` | `GHCI_FMT_ETC2_R8G8B8A1_SRGB_BLK` | 8 B | 4 | SRGB |
| `0x94` | `GHCI_FMT_ETC2_R8G8B8A8_UNORM_BLK` | 16 B | 4 | UNORM |
| `0x95` | `GHCI_FMT_ETC2_R8G8B8A8_SRGB_BLK` | 16 B | 4 | SRGB |
| `0x96` | `GHCI_FMT_EAC_R11_UNORM_BLK` | 8 B | 1 | UNORM |
| `0x97` | `GHCI_FMT_EAC_R11_SNORM_BLK` | 8 B | 1 | SNORM |
| `0x98` | `GHCI_FMT_EAC_R11G11_UNORM_BLK` | 16 B | 2 | UNORM |
| `0x99` | `GHCI_FMT_EAC_R11G11_SNORM_BLK` | 16 B | 2 | SNORM |

- **ASTC LDR & HDR Formats (`0xA0..0xCD`, 16 B per `bw × bh` Texel Block, GHCI 1.1)**:
  Hardware ASTC LDR decompression (`0xA0..0xBB`) is reported via `EXT_CAP_FMT0[8]` (`CAP_ASTC`) and ASTC HDR (`0xC0..0xCD`, requires `CAP_ASTC == 1`) via `EXT_CAP_FEATURE2[15]` (`CAP_ASTC_HDR`), with per-format words `Word 32 + 0xA0..0xCD` (`SAMPLED`, `FILTER_LINEAR` gated by `CAP_TU_BILINEAR` [LDR] / `CAP_FFILT_FP16` [HDR], `OPT_TRANSFER_SRC`/`OPT_TRANSFER_DST` gated by `CAP_BLT`; odd `SRGB_BLK` IDs require `CAP_SRGB == 1`; `0` when unsupported):

| Block Size (`bw × bh`) | LDR `UNORM_BLK` ID | LDR `SRGB_BLK` ID | HDR `SFLOAT_BLK` ID |
| :---: | :---: | :---: | :---: |
| 4x4 | `0xA0` (`GHCI_FMT_ASTC_4x4_UNORM_BLK`) | `0xA1` | `0xC0` (`GHCI_FMT_ASTC_4x4_SFLOAT_BLK`) |
| 5x4 | `0xA2` (`GHCI_FMT_ASTC_5x4_UNORM_BLK`) | `0xA3` | `0xC1` (`GHCI_FMT_ASTC_5x4_SFLOAT_BLK`) |
| 5x5 | `0xA4` (`GHCI_FMT_ASTC_5x5_UNORM_BLK`) | `0xA5` | `0xC2` (`GHCI_FMT_ASTC_5x5_SFLOAT_BLK`) |
| 6x5 | `0xA6` (`GHCI_FMT_ASTC_6x5_UNORM_BLK`) | `0xA7` | `0xC3` (`GHCI_FMT_ASTC_6x5_SFLOAT_BLK`) |
| 6x6 | `0xA8` (`GHCI_FMT_ASTC_6x6_UNORM_BLK`) | `0xA9` | `0xC4` (`GHCI_FMT_ASTC_6x6_SFLOAT_BLK`) |
| 8x5 | `0xAA` (`GHCI_FMT_ASTC_8x5_UNORM_BLK`) | `0xAB` | `0xC5` (`GHCI_FMT_ASTC_8x5_SFLOAT_BLK`) |
| 8x6 | `0xAC` (`GHCI_FMT_ASTC_8x6_UNORM_BLK`) | `0xAD` | `0xC6` (`GHCI_FMT_ASTC_8x6_SFLOAT_BLK`) |
| 8x8 | `0xAE` (`GHCI_FMT_ASTC_8x8_UNORM_BLK`) | `0xAF` | `0xC7` (`GHCI_FMT_ASTC_8x8_SFLOAT_BLK`) |
| 10x5 | `0xB0` (`GHCI_FMT_ASTC_10x5_UNORM_BLK`) | `0xB1` | `0xC8` (`GHCI_FMT_ASTC_10x5_SFLOAT_BLK`) |
| 10x6 | `0xB2` (`GHCI_FMT_ASTC_10x6_UNORM_BLK`) | `0xB3` | `0xC9` (`GHCI_FMT_ASTC_10x6_SFLOAT_BLK`) |
| 10x8 | `0xB4` (`GHCI_FMT_ASTC_10x8_UNORM_BLK`) | `0xB5` | `0xCA` (`GHCI_FMT_ASTC_10x8_SFLOAT_BLK`) |
| 10x10 | `0xB6` (`GHCI_FMT_ASTC_10x10_UNORM_BLK`) | `0xB7` | `0xCB` (`GHCI_FMT_ASTC_10x10_SFLOAT_BLK`) |
| 12x10 | `0xB8` (`GHCI_FMT_ASTC_12x10_UNORM_BLK`) | `0xB9` | `0xCC` (`GHCI_FMT_ASTC_12x10_SFLOAT_BLK`) |
| 12x12 | `0xBA` (`GHCI_FMT_ASTC_12x12_UNORM_BLK`) | `0xBB` | `0xCD` (`GHCI_FMT_ASTC_12x12_SFLOAT_BLK`) |

- **Y'CbCr Multi-Planar & Packed Formats (`0xD0..0xD5`, GHCI 1.1 `CAP_SAMPLER_YCBCR`)**:
  Reported via `EXT_CAP_FEATURE2[17]` (`CAP_SAMPLER_YCBCR`) and `FMT2[0xD0..0xD5]` bits `[38..41]` / `[50..53]` (`0` when `CAP_SAMPLER_YCBCR == 0`). When `CAP_SAMPLER_YCBCR == 1`, all six formats `0xD0..0xD5` MUST report `SAMPLED == 1`, `OPT_TRANSFER_SRC`/`OPT_TRANSFER_DST == 1` (gated by `CAP_BLT`), and at least one chroma-offset bit (`MIDPOINT_CHROMA_SAMPLES` or `COSITED_CHROMA_SAMPLES`):
  - `0xD0` `GHCI_FMT_G8B8G8R8_422_UNORM` (4 B / 2×1 macropixel, 1-plane 4:2:2: `G0` at `+0`, `B` at `+1`, `G1` at `+2`, `R` at `+3`)
  - `0xD1` `GHCI_FMT_B8G8R8G8_422_UNORM` (4 B / 2×1 macropixel, 1-plane 4:2:2: `B` at `+0`, `G0` at `+1`, `R` at `+2`, `G1` at `+3`)
  - `0xD2` `GHCI_FMT_G8_B8_R8_3PLANE_420_UNORM` (3-plane 4:2:0, 8-bit: Plane 0 `Y`, Plane 1 `Cb`, Plane 2 `Cr`)
  - `0xD3` `GHCI_FMT_G8_B8R8_2PLANE_420_UNORM` (2-plane NV12 4:2:0, 8-bit: Plane 0 `Y`, Plane 1 interleaved `Cb, Cr`)
  - `0xD4` `GHCI_FMT_G8_B8_R8_3PLANE_422_UNORM` (3-plane 4:2:2, 8-bit: Plane 0 `Y`, Plane 1 `Cb`, Plane 2 `Cr`)
  - `0xD5` `GHCI_FMT_G8_B8R8_2PLANE_422_UNORM` (2-plane NV16 4:2:2, 8-bit: Plane 0 `Y`, Plane 1 interleaved `Cb, Cr`)

*(Block Bytes = byte size per block in compressed formats.)*

> [!NOTE]
> **Dynamic Format Reporting & Vulkan 1.3 Mandatory Format Set (`CAP_VK13_PROFILE == 1`)**:
> Drivers MUST determine exact per-format capabilities (`FMT[id]` and 64-bit `FMT2[id]`) strictly from `CMD_QUERY_CAPS` (§3.2.5). The per-format word (`Word 32 + id` / `FMT2[id]`) is authoritative for `FILTER_LINEAR`; `EXT_CAP_FMT0[10]` (`CAP_FFILT_FP16`) and `EXT_CAP_FMT0[11]` (`CAP_FFILT_FP32`) are summary bits.
> When `EXT_CAP_FEATURE2[0]` (`CAP_VK13_PROFILE == 1`) is reported, hardware MUST expose at least the following Vulkan 1.3 mandatory format capabilities (all listed `OPTIMAL` formats MUST also set `FMT2` `OPT_TRANSFER_SRC` and `OPT_TRANSFER_DST` bits `[32]`/`[33]`, and `FMT[id]` `OPTIMAL.STORAGE_IMAGE` `[8]` / `BUFFER.UNIFORM_TEXEL_BUFFER` `[18]` as specified). The `BLIT_SRC` and `BLIT_DST` entries of this table are Vulkan format features that the driver MUST be able to advertise; they are not `FMT` bits. The device satisfies `BLIT_SRC` when `FMT.OPTIMAL.SAMPLED == 1` and `BLIT_DST` when `FMT.OPTIMAL.COLOR_ATTACHMENT == 1`, because the driver blits by draws (§7.3 `CMD_BLIT`). `FMT.BLIT_SRC` and `FMT.BLIT_DST` are never mandatory. The device MUST support at least one compressed family (`CAP_BC == 0x7F`, `CAP_ETC2`, or `CAP_ASTC`) with every format of that family reporting `SAMPLED | FILTER_LINEAR`. When the family is BC, `GhciTextureDescriptor.dimension == 2` (3D) MUST be supported for `0x80..0x8F`.
>
> | `GhciFormat` Group | Mandatory `OPTIMAL` Features | Mandatory `BUFFER` Features |
> | :--- | :--- | :--- |
> | `B4G4R4A4_UNORM_P16` (`0x01`) | `SAMPLED`, `FILTER_LINEAR`, `BLIT_SRC` | — |
> | `R5G6B5_UNORM_P16` (`0x02`), `A1R5G5B5_UNORM_P16` (`0x03`) | `SAMPLED`, `FILTER_LINEAR`, `COLOR_ATTACHMENT`, `BLEND`, `BLIT_SRC`, `BLIT_DST` | — |
> | `A2B10G10R10_UNORM_P32` (`0x04`) | `SAMPLED`, `FILTER_LINEAR`, `COLOR_ATTACHMENT`, `BLEND`, `BLIT_SRC`, `BLIT_DST` | `UNIFORM_TEXEL_BUFFER`, `VERTEX_BUFFER` |
> | `A2B10G10R10_UINT_P32` (`0x05`) | `SAMPLED`, `COLOR_ATTACHMENT`, `BLIT_SRC`, `BLIT_DST` | `UNIFORM_TEXEL_BUFFER` |
> | `B10G11R11_UFLOAT_P32` (`0x06`) | `SAMPLED`, `FILTER_LINEAR`, `BLIT_SRC` | `UNIFORM_TEXEL_BUFFER` |
> | `E5B9G9R9_UFLOAT_P32` (`0x07`) | `SAMPLED`, `FILTER_LINEAR`, `BLIT_SRC` | — |
> | `R8_UNORM` (`0x10`), `R8G8_UNORM` (`0x18`) | `SAMPLED`, `FILTER_LINEAR`, `COLOR_ATTACHMENT`, `BLEND`, `BLIT_SRC`, `BLIT_DST` | `UNIFORM_TEXEL_BUFFER`, `VERTEX_BUFFER` |
> | `R8_SNORM` (`0x11`), `R8G8_SNORM` (`0x19`) | `SAMPLED`, `FILTER_LINEAR`, `BLIT_SRC` | `UNIFORM_TEXEL_BUFFER`, `VERTEX_BUFFER` |
> | `R8_{UINT,SINT}` (`0x12..0x13`), `R8G8_{UINT,SINT}` (`0x1A..0x1B`) | `SAMPLED`, `COLOR_ATTACHMENT`, `BLIT_SRC`, `BLIT_DST` | `UNIFORM_TEXEL_BUFFER`, `VERTEX_BUFFER` |
> | `R8G8B8A8_UNORM` (`0x20`) *(little-endian `R8G8B8A8_*` aliases `A8B8G8R8_{UNORM,SNORM,UINT,SINT,SRGB}_PACK32`)* | `SAMPLED`, `FILTER_LINEAR`, `COLOR_ATTACHMENT`, `BLEND`, `BLIT_SRC`, `BLIT_DST`, `STORAGE_IMAGE` | `UNIFORM_TEXEL_BUFFER`, `STORAGE_TEXEL_BUFFER`, `VERTEX_BUFFER` |
> | `R8G8B8A8_SNORM` (`0x21`) | `SAMPLED`, `FILTER_LINEAR`, `BLIT_SRC`, `STORAGE_IMAGE` | `UNIFORM_TEXEL_BUFFER`, `STORAGE_TEXEL_BUFFER`, `VERTEX_BUFFER` |
> | `R8G8B8A8_{UINT,SINT}` (`0x22..0x23`) | `SAMPLED`, `COLOR_ATTACHMENT`, `BLIT_SRC`, `BLIT_DST`, `STORAGE_IMAGE` | `UNIFORM_TEXEL_BUFFER`, `STORAGE_TEXEL_BUFFER`, `VERTEX_BUFFER` |
> | `R8G8B8A8_SRGB` (`0x24`), `B8G8R8A8_SRGB` (`0x2C`) | `SAMPLED`, `FILTER_LINEAR`, `COLOR_ATTACHMENT`, `BLEND`, `BLIT_SRC`, `BLIT_DST` | — |
> | `B8G8R8A8_UNORM` (`0x28`) | `SAMPLED`, `FILTER_LINEAR`, `COLOR_ATTACHMENT`, `BLEND`, `BLIT_SRC`, `BLIT_DST` | `UNIFORM_TEXEL_BUFFER`, `VERTEX_BUFFER` |
> | `R16_{UNORM,SNORM}` (`0x30..0x31`), `R16G16_{UNORM,SNORM}` (`0x38..0x39`), `R16G16B16A16_{UNORM,SNORM}` (`0x40..0x41`) | *(Optional)* | `VERTEX_BUFFER` |
> | `R16_{UINT,SINT}` (`0x32..0x33`), `R16G16_{UINT,SINT}` (`0x3A..0x3B`) | `SAMPLED`, `COLOR_ATTACHMENT`, `BLIT_SRC`, `BLIT_DST` | `UNIFORM_TEXEL_BUFFER`, `VERTEX_BUFFER` |
> | `R16_SFLOAT` (`0x34`), `R16G16_SFLOAT` (`0x3C`) | `SAMPLED`, `FILTER_LINEAR`, `COLOR_ATTACHMENT`, `BLEND`, `BLIT_SRC`, `BLIT_DST` | `UNIFORM_TEXEL_BUFFER`, `VERTEX_BUFFER` |
> | `R16G16B16A16_{UINT,SINT}` (`0x42..0x43`) | `SAMPLED`, `COLOR_ATTACHMENT`, `BLIT_SRC`, `BLIT_DST`, `STORAGE_IMAGE` | `UNIFORM_TEXEL_BUFFER`, `STORAGE_TEXEL_BUFFER`, `VERTEX_BUFFER` |
> | `R16G16B16A16_SFLOAT` (`0x44`) | `SAMPLED`, `FILTER_LINEAR`, `COLOR_ATTACHMENT`, `BLEND`, `BLIT_SRC`, `BLIT_DST`, `STORAGE_IMAGE` | `UNIFORM_TEXEL_BUFFER`, `STORAGE_TEXEL_BUFFER`, `VERTEX_BUFFER` |
> | `R32_{UINT,SINT}` (`0x52..0x53`) | `SAMPLED`, `COLOR_ATTACHMENT`, `BLIT_SRC`, `BLIT_DST`, `STORAGE_IMAGE`, `STORAGE_IMAGE_ATOMIC` | `UNIFORM_TEXEL_BUFFER`, `STORAGE_TEXEL_BUFFER`, `STORAGE_TEXEL_BUFFER_ATOMIC`, `VERTEX_BUFFER` |
> | `R32_SFLOAT` (`0x54`) | `SAMPLED`, `COLOR_ATTACHMENT`, `BLIT_SRC`, `BLIT_DST`, `STORAGE_IMAGE` | `UNIFORM_TEXEL_BUFFER`, `STORAGE_TEXEL_BUFFER`, `VERTEX_BUFFER` |
> | `R32G32_{UINT,SINT,SFLOAT}` (`0x5A..0x5C`), `R32G32B32A32_{UINT,SINT,SFLOAT}` (`0x6A..0x6C`) | `SAMPLED`, `COLOR_ATTACHMENT`, `BLIT_SRC`, `BLIT_DST`, `STORAGE_IMAGE` | `UNIFORM_TEXEL_BUFFER`, `STORAGE_TEXEL_BUFFER`, `VERTEX_BUFFER` |
> | `R32G32B32_{UINT,SINT,SFLOAT}` (`0x62..0x64`) | — | `VERTEX_BUFFER` |
> | `D16_UNORM` (`0x70`) | `SAMPLED`, `DEPTH_STENCIL`, `BLIT_SRC`, `FMT2.OPT_SAMPLED_DEPTH_COMPARE` | — |
> | `D32_SFLOAT` (`0x72`) | `SAMPLED`, `BLIT_SRC`, `FMT2.OPT_SAMPLED_DEPTH_COMPARE` *(always)* | — |
> | At least one of `X8D24_UNORM_P32` (`0x71`) or `D32_SFLOAT` (`0x72`) | `SAMPLED`, `DEPTH_STENCIL`, `BLIT_SRC`, `FMT2.OPT_SAMPLED_DEPTH_COMPARE` | — |
> | At least one of `D24_UNORM_S8_UINT` (`0x74`) or `D32_SFLOAT_S8_UINT` (`0x75`) | `SAMPLED`, `DEPTH_STENCIL`, `BLIT_SRC`, `FMT2.OPT_SAMPLED_DEPTH_COMPARE` | — |

- **Storage Image & Texel Buffer Element-Size Rule, Linear Backing & `LINEAR >= OPTIMAL` Rule**:
  `OPTIMAL.STORAGE_IMAGE` (`Word 32+id[8]`, GHCI 1.1), `LINEAR.STORAGE_IMAGE` (`[17]`), and `BUFFER.STORAGE_TEXEL_BUFFER` (`[19]`) are defined **exclusively for formats whose element size is 4, 8, or 16 bytes**, so GSI1 Shader Unit `lw`/`sw`/`ld.64`/`sd.64` instructions never race on adjacent texels within a 32-bit word. Consequently, 12-byte formats (`GHCI_FMT_R32G32B32_{UINT,SINT,SFLOAT}`, `0x62..0x64`) are excluded from `OPTIMAL.STORAGE_IMAGE`, `LINEAR.STORAGE_IMAGE`, and `STORAGE_TEXEL_BUFFER` (`VERTEX_BUFFER` only). `STORAGE_IMAGE_ATOMIC` (`[5]`/`[14]`) and `STORAGE_TEXEL_BUFFER_ATOMIC` (`[20]`) indicate coherent 32-bit atomic instruction support (`atom`/`atom.a64`) on `R32_UINT` (`0x52`) and `R32_SINT` (`0x53`).
  Because GSI1 `SU` accesses storage image texels directly via flat GPU virtual addresses while `TILED == 1` physical layout is opaque (§8.5.2), `OPTIMAL.STORAGE_IMAGE == 1` MUST imply `LINEAR.STORAGE_IMAGE == 1`, `OPTIMAL.STORAGE_IMAGE_ATOMIC == 1` MUST imply `LINEAR.STORAGE_IMAGE_ATOMIC == 1`, and for **every** format `id` (§3.2.5), every `LINEAR` bit (`[17:9]`) MUST be `>=` the corresponding `OPTIMAL` bit (`[8:0]`), i.e. `(FMT[id] & 0x1FF) & ~((FMT[id] >> 9) & 0x1FF) == 0` and similarly for `FMT2` (`((FMT2[id] >> 32) & 0xFFF) & ~((FMT2[id] >> 44) & 0xFFF) == 0`). Drivers back Vulkan `VK_IMAGE_TILING_OPTIMAL` attachments and storage images (`VK_IMAGE_USAGE_STORAGE_BIT`) in GHCI linear layout (`TILED == 0`) so `SU` accesses texels directly by VA while `TU`, `ROP`, and `BLT` preserve full feature parity.
- **sRGB Transfer Function (IEC 61966-2-1)**:
  For `*_SRGB*` formats, R/G/B channels use the piecewise IEC 61966-2-1 transfer function while A (if present) remains linear:
  - **Decode (sRGB -> Linear)**: $c / 12.92$ for $c \le 0.04045$; $((c + 0.055) / 1.055)^{2.4}$ for $c > 0.04045$. The result is the nearest fp32 value (§8.5.3).
  - **Encode (Linear -> sRGB)**: $12.92\,c$ for $c \le 0.0031308$; $1.055\,c^{1/2.4} - 0.055$ for $c > 0.0031308$. Hardware 8-bit sRGB encode is within **`±1` code** of the correctly rounded 8-bit value. `0.0` always gives `0` and `1.0` always gives `255`.
- **Depth/Stencil Linear Visibility Scope**:
  The bit layouts specified for `D24_UNORM_S8_UINT` (`D[23:0]`, `S[31:24]`), `X8D24_UNORM_P32` (`D[23:0]`), and `D32_SFLOAT_S8_UINT` (`D[31:0]`, `S[39:32]`, `pad[63:40]`) apply normatively to **linear images and buffer<->image transfers** (`CMD_COPY_BUFFER_TO_IMAGE`, `CMD_COPY_IMAGE_TO_BUFFER`); internal physical layout of `OPTIMAL` tiled images is implementation-defined.

#### 8.5.2 Texture Dimensions and Image Layouts
Textures are configured through `GhciTextureDescriptor.dimension` (`0x19`) and layout parameters:

| Dimension Code | View / Image Type | Description & `depth` Rules |
| :---: | :--- | :--- |
| `0` | 1D / 1D Array | `width`, `height = 1`; `ARRAY == 0` -> `depth = 1`; `ARRAY == 1` -> `depth` = layers (`1..MAX_ARRAY_LAYERS`) |
| `1` | 2D / 2D Array | `width`, `height`; `ARRAY == 0` -> `depth = 1`; `ARRAY == 1` -> `depth` = layers (`1..MAX_ARRAY_LAYERS`) |
| `2` | 3D Volumetric | `width`, `height`, `depth` (`1..MAX_TEX_DEPTH_3D`, Word 31`[15:0]`); `ARRAY == 1` raises `GHCI_FAULT_KIND_INVALID_OP` |
| `3` | Cube | 6 faces per cube (`width == height`); `ARRAY == 0` -> `depth = 6` (other values raise `INVALID_OP`); `ARRAY == 1` raises `GHCI_FAULT_KIND_INVALID_OP` in GHCI 1.1 |

- **Mipmaps:** Supports `1` to `MAX_MIP_LEVELS` (`CMD_QUERY_CAPS` Word 27`[3:0]`; `0` or `> MAX_MIP_LEVELS` raises `GHCI_FAULT_KIND_INVALID_OP`). Each level $l$ extent is $\max(1, \text{size} \gg l)$.
- **Multisampling (MSAA):** Supports 1, 2, and 4 samples per texel (`sample_count`). Any texture with `sample_count > 1` requires `CAP_MSAA == 1`, `mip_levels == 1`, `dimension == 1` (2D), `TILED == 0` (linear), and a non-block format (`_BLK` forbidden), raising `GHCI_FAULT_KIND_INVALID_OP` otherwise. MSAA rows interleave all samples per texel across an even-aligned width: $\text{row\_bytes} = \text{roundup}(\text{width}, 2) \times \text{sample\_count} \times \text{ps}$.
- **Tiling Layouts:**
  - `flags[0] = 0` is **Linear** (normative packed-texel row layout, matching [`include/ghci_layout.h`](../include/ghci_layout.h)):
    - Uncompressed single-sample level $l$: if `flags[7]` (`ROW_ALIGN_64B`, GHCI 1.1) is `1`, every level's row is `roundup(w_l * ps, 64)` bytes (`16` texels for 4-byte formats, `32` for 2-byte formats, `64` for 1-byte formats; requires `sample_count == 1`, `TILED == 0`, non-`_BLK`, non-Y'CbCr, `TEXEL_BUFFER == 0`, else `INVALID_OP`, and ignores `[4:3]`; *not supported on ATG1*); otherwise $\text{row\_bytes}_l = \text{roundup}(w_l, 2^{\text{ROW\_ALIGN\_LOG2}}) \times \text{ps}$ (attachments use `row_align_texels >= 2` for 2-texel quad alignment).
    - Uncompressed MSAA (`sample_count > 1`): `ROW_ALIGN_LOG2` is ignored and `flags[7]` MUST be `0`, giving $\text{row\_bytes}_0 = \text{roundup}(w_0, 2) \times \text{sample\_count} \times \text{ps}$ (§12.11).
    - Block-compressed (`bw × bh` `_BLK`, where `bw = bh = 4` for BC1..BC7 and ETC2/EAC, and `bw × bh` is the format's block size `4x4..12x12` for ASTC `0xA0..0xCD`) level $l$: $\text{row\_bytes}_l = \lceil w_l / bw \rceil \times B$ bytes per block row, with $\lceil h_l / bh \rceil$ block rows.
    - Y'CbCr (`0xD0..0xD5`): `width` MUST be even (`width % 2 == 0`); 4:2:0 formats (`0xD2`, `0xD3`) also require `height % 2 == 0` (else `INVALID_OP`). For 1-plane `0xD0`/`0xD1`, $\text{row\_bytes}_0 = \text{roundup}((w / 2) \times 4, 2^{\text{ROW\_ALIGN\_LOG2}} \times 4)$. For 2/3-plane `0xD2..0xD5`, Plane 0 (luma `Y`, 1 B/texel) uses $\text{row\_bytes}_0 = \text{roundup}(w, 2^{\text{ROW\_ALIGN\_LOG2}})$; if `GhciYcbcrConversionDesc.chroma_row_pitch_bytes == 0`, Plane 1/2 chroma pitch is $(w / 2) \times 2$ (2-plane) or $w / 2$ (3-plane) rounded up to `2^ROW_ALIGN_LOG2`. `GhciTextureDescriptor.slice_pitch_bytes` is `0` or the total luma+chroma plane size for non-disjoint layouts.
    - Plane (one 2D slice of level $l$): $\text{plane\_bytes}_l = \text{roundup}(\text{rows}_l \times \text{row\_bytes}_l, 64)$.
    - Level bytes: $\text{level\_bytes}_l = \text{plane\_bytes}_l \times d_l$ (where $d_l = 1$ for non-3D, or $\max(1, \text{depth} \gg l)$ for 3D).
  - `flags[0] = 1` is **Optimal Tiled**: restricted to non-block 2-byte and 4-byte formats with `FMT[format].OPTIMAL != 0` (else `GHCI_FAULT_KIND_INVALID_OP`). `ROW_ALIGN_LOG2` (`flags[4:3]`) is ignored (while `ROW_ALIGN_64B == 1` raises `INVALID_OP`). Its normative tile-padded row width for level $l$ is $\text{row\_bytes}_l = \text{roundup}(w_l, 4) \times \text{ps}$ (`GhciTextureDescriptor.row_pitch_bytes` MUST be `0` or $\text{roundup}(w_0, 4) \times \text{ps}$), and each mip level $l$ occupies $\lceil w_l / 4 \rceil \times \lceil h_l / 4 \rceil \times 16 \times \text{ps}$ bytes, rounded up to a 64-byte plane alignment (internal intra-tile swizzle is implementation-defined). Images used as shader storage images (`OPTIMAL.STORAGE_IMAGE == 1`) are backed in GHCI linear layout (`TILED == 0`) per §3.2.5 and §8.5.1 so `SU` can access texels directly via flat GPU virtual addresses.
- **Normative Source:** This section and [`include/ghci_layout.h`](../include/ghci_layout.h) (unified GHCI 1.1 header covering GHCI 1.0 linear layouts, `ROW_ALIGN_64B`, ASTC `bw × bh`, and Y'CbCr helpers; `ghci-1.1.md` remains authoritative if any ambiguity arises) together form the normative definition of linear image layout for drivers and hardware.
- **Subresource Placement:** Stored contiguously by array layer / cube face (1D/2D arrays and 6-face Cubes): Layer/Face 0 contains Mip 0, Mip 1, Mip 2... back-to-back, followed by Layer/Face 1 at the layer stride (the sum of all levels' bytes in one layer/face when `slice_pitch_bytes == 0`, else `slice_pitch_bytes`). For 3D images, each level's $d_l$ slices are stored contiguously back-to-back.
- **Depth/Stencil Formats:** Interleaved packed pixels. D24S8 is 32-bit (depth in `[23:0]`, stencil in `[31:24]`). D32S8 is 64-bit (float32 depth in `[31:0]`, uint8 stencil in `[39:32]`).
- **Memory Alignment:** Image base addresses and each 2D slice/plane are aligned to 64 bytes (`GHCI_LAYOUT_ALIGN = 64`).

#### 8.5.3 Conversion between Pixels and Values

These rules hold wherever the device converts, unless a section says otherwise: texture reads (§12.9), vertex attributes (§12.10.3), color and depth writes, render pass clears, and `CMD_BLIT`.

**Reading (pixel to shader value)**

- **`UNORM`, `SNORM`**: An n-bit `UNORM` code `x` is the fp32 value nearest to `x / (2^n - 1)`. An `SNORM` code is the one nearest to `max(x / (2^(n-1) - 1), -1.0)`, so both of the two most negative codes are `-1.0`. With linear filtering of an 8-bit `UNORM` format, a device may add the weighted codes exactly and round once at the end, instead of converting each texel first.
- **`SRGB`**: R, G, and B are the fp32 value nearest to the result of the decode formula of §8.5.1. A is `UNORM`.
- **Integers**: `UINT` is zero-extended and `SINT` is sign-extended to 32 bits.
- **Small floats**: 16-, 11-, and 10-bit floats convert exactly, denormals included. Infinities stay infinities, and every NaN becomes `0x7FC00000`. This is not the rule of `unpackh` (§12.7), which flushes denormals.
- **`E5B9G9R9`**: Each of R, G, and B is `mantissa * 2^(Exp - 24)`. The mantissa has no hidden bit.
- **32-bit floats**: The bits are returned unchanged when one texel is read without filtering. A filtered result is arithmetic: denormal inputs count as `0` and a NaN result is `0x7FC00000`.
- **Missing components**: A color component that the format does not have reads `0` for G and B and `1` for A. A depth format reads `(D, 0, 0, 1.0)`. The stencil aspect reads `(S, 0, 0, 1)` as integers.
- **Type of `1`**: Wherever the device supplies a `1` (a missing A, the swizzle value ONE, the A of an opaque border), it is the integer `1` for `UINT`, `SINT`, and the stencil aspect, and `1.0f` for all other formats. The null descriptor is the only exception (§12.9).
- **4:2:2 and planar formats**: In the names of `0xD0..0xD5`, G is Y, B is Cb, and R is Cr.

**Writing (value to pixel)**

- **`UNORM`**: The value is clamped to `[0, 1]`, multiplied by `2^n - 1`, and rounded to the nearest integer, ties to even. NaN and every negative value give `0`.
- **`UNORM` with fewer than 8 bits**: A device may round to 8 bits first and then to the width of the channel. The result is then always one of the two codes nearest to the exact value, and a value that is exactly a code gives that code.
- **`SNORM`**: The value is clamped to `[-1, 1]`, multiplied by `2^(n-1) - 1`, and rounded to the nearest integer, ties to even. NaN gives `0`. The most negative code (such as `-128`) is never written.
- **`SRGB`**: The value is clamped to `[0, 1]` (NaN gives `0`) before the encode formula of §8.5.1. A is `UNORM`.
- **Integers**: The low n bits of the value are written. There is no clamp: `300` written to an 8-bit channel gives `44`.
- **16-bit floats**: Rounded to nearest, ties to even. Denormals are written, a finite value that rounds beyond `65504` becomes infinity, and NaN becomes a quiet NaN.
- **11- and 10-bit floats** (only on a device that reports `COLOR_ATTACHMENT` or `BLIT_DST` for the format): As 16-bit floats, but every negative value, `-0.0`, and negative infinity give `0`.
- **`E5B9G9R9`** (only on a device that reports `COLOR_ATTACHMENT` or `BLIT_DST` for it): NaN and negative values give `0`, and larger values are limited to `65408`. The largest of the three, `m`, selects the exponent `max(0, floor(log2(m)) + 16)`. Each mantissa is rounded to nearest with ties upward, and the exponent is raised by one when a mantissa would need ten bits.
- **32-bit floats**: The bits are written unchanged, including NaNs and denormals.
- **Type of the output**: The device does not compare the type that the shader exports with the type of the attachment. An integer attachment takes the exported 32 bits as an integer.
- **Write mask**: A mask bit for a component that the format does not have is ignored.

**Depth and stencil**

- **Conversion**: `D16`, `X8D24`, and `D24S8` convert depth as a `UNORM` write of 16 or 24 bits. This applies to the fragment depth, to a clear, and to `Dref` (§12.9).
- **`D32_SFLOAT` and the depth of `D32_SFLOAT_S8_UINT`**: The bits are stored unchanged. The value is not clamped to `[0, 1]` by a write, a clear, or a comparison.
- **Depth test**: The test is `new op stored`. With a `UNORM` format, the fragment depth is converted first and the two codes are compared as integers, so drawing the same surface twice passes `EQUAL`. With `D32_SFLOAT`, the two floats are compared: `-0.0` equals `+0.0`, and a NaN on either side passes only `NOT_EQUAL` and `ALWAYS`. A device may compare a denormal as `0`, here, in the depth bounds test, and in the depth comparison of a texture instruction; the stored bits keep the denormal.
- **Missing aspects**: A clear or a load operation for an aspect that the format does not have is ignored, and the other aspect keeps its value.
- **Stencil test**: The test is `(reference & compare_mask) op (stored & compare_mask)`.
- **Depth bounds test**: The stored depth is converted to fp32 and compared with the two fp32 bounds. A NaN fails.
- **Unused bits**: The bits `[31:24]` of `X8D24` and `[63:40]` of `D32S8` have no meaning. A clear or a copy of all aspects may write them (a clear writes `0`, a copy writes the source bits), and a draw or a clear of one aspect leaves them unchanged. Software must not depend on them.

### 8.6 Hardware Limits and Standard Architectural Constants

Drivers querying GHCI 1.1 architectural limits use the following hardware parameters and capability-word sources (values marked `CAP_VK13_PROFILE` are mandatory minimum bounds whenever `EXT_CAP_FEATURE2[0] == 1`):

| Limit Parameter | Value | Hardware Source / Explanation |
| :--- | :---: | :--- |
| Max 1D image dimension | Word 27`[31:16]` (e.g. `16,384`) | `MAX_TEX_EXTENT` in `CMD_QUERY_CAPS` Word 27`[31:16]` (`>= 4,096` for Vulkan 1.3) |
| Max 2D image dimension | Word 27`[31:16]` (e.g. `16,384`) | `MAX_TEX_EXTENT` in `CMD_QUERY_CAPS` Word 27`[31:16]` (`>= 4,096` for Vulkan 1.3) |
| Max 3D image dimension | Word 31`[15:0]` (e.g. `2,048`) | `MAX_TEX_DEPTH_3D` in `CMD_QUERY_CAPS` Word 31`[15:0]` (`0` if `TEX_3D == 0`; `>= 256` for Vulkan 1.3) |
| Max Cube image dimension | Word 27`[31:16]` (e.g. `16,384`) | Cube face extent limit from Word 27`[31:16]` (`>= 4,096` for Vulkan 1.3) |
| Max image array layers | Word 27`[15:4] + 1` (e.g. `2,048`) | `MAX_ARRAY_LAYERS_M1 + 1` in `CMD_QUERY_CAPS` Word 27`[15:4]` (`>= 256` for Vulkan 1.3) |
| Max framebuffer layers | Word 31`[27:16] + 1` (`>= 256` in `CAP_VK13_PROFILE`) | `MAX_FB_LAYERS_M1 + 1` in `CMD_QUERY_CAPS` Word 31`[27:16]` (`1` in GHCI 1.0; `>= 256` in GHCI 1.1 Vulkan 1.3 profile) |
| Max texel buffer elements | `>= 65,536` (up to `2^32 - 1`) | 32-bit `texel_count` in `GhciTextureDescriptor` (`flags[6] TEXEL_BUFFER == 1`) |
| Min texel buffer offset alignment | `16` bytes (`max(element_bytes, 16)`) | `GhciTextureDescriptor.base_address` alignment for `TEXEL_BUFFER == 1` (§8.3; satisfies Vulkan `<= 256` bytes) |
| Max storage / buffer size | `min(2^32 - 1, largest range the driver can map)` (at least `2^30` when `CAP_VK13_PROFILE == 1`) | `uint32_t size_bytes` in `GhciBufferDescriptor` (exceeds Vulkan 1.3 Maintenance4 `maxBufferSize >= 1 GiB` (`2^30`); `CAP_VK13_PROFILE` requires `VA_BITS >= 32`) |
| Max image size | `2^32` bytes | Total byte size of one `GhciTextureDescriptor` image (all levels, layers, slices and samples). A larger image raises `INVALID_OP` when a texture instruction uses it. *(Erratum: ATG1 does not check; addresses wrap.)* |
| Max framebuffer layer span | `2^32` bytes | `layers * *_layer_stride_bytes <= 2^32` in `GhciRenderPassDescExt` (§8.4) |
| Min uniform / storage buffer offset alignment | `16` bytes recommended (`8` bytes min) | `ld.64`/`sd.64`/`atom64` require 8-byte alignment (`EA[2:0] == 0`); unaligned `PhysicalStorageBuffer` accesses are lowered by the compiler via `lb`/`lbu` or aligned loads |
| Max memory allocation size | `1 GiB .. 1 TiB` (or bounded by `MEM_VRAM_SIZE` / contiguous flat host range when `CAP_MMU == 0`) | Governed by `VA_BITS` (`30..40` bits; `VA_BITS >= 32` under `CAP_VK13_PROFILE`), or by the single-range flat limits of §11.2 when `CAP_MMU == 0` |
| Max push constants size | `128` bytes | Full `c[0..31]` loaded via `CMD_LOAD_CONST` into on-chip constant bank |
| Max bound descriptor sets | `8` (`Word 26[7:0]`) | `MAX_DESCRIPTOR_SETS` (`set 0..7` in `CMD_BIND_DESCRIPTOR_TABLE`) |
| Max per-set descriptors | `8,192` | `13`-bit per-set index range (`0..8191`; exceeds Vulkan 1.1+ `maxPerSetDescriptors >= 1,024`) |
| Max per-stage samplers | `8,192` (`64` immediate) | `2^INDEX_BITS` (`Word 26[19:16] = 13`) via `.idx` register mode; `64` via static immediate mode |
| Max per-stage sampled images | `8,192` (`64` immediate) | `2^INDEX_BITS` (`Word 26[19:16] = 13`) via `.idx` register mode; `64` via static immediate mode |
| Max per-stage storage images | `8,192` (`64` immediate) | `2^INDEX_BITS` via `.idx` register mode (`OPTIMAL` + `LINEAR`; `>= 4` in `CAP_VK13_PROFILE`) |
| Max Y'CbCr `(conversion, image)` pairs per draw/dispatch | `16` | 16-entry `GhciYcbcrConversionDesc` table (`state_id = 0x17`, `CAP_SAMPLER_YCBCR`) |
| Max vertex input attributes | 16 | Hardware vertex fetcher attribute channels (0..15) |
| Max vertex input bindings | 16 | Hardware vertex stream buffer slots (0..15) |
| Max vertex attribute offset | 524,287 | 19-bit packed attribute offset field in `GhciPipelineState` (512 KiB range) |
| Max vertex binding stride | 4,095 | Fallback 8-bit default in PSO, or up to 4095 dynamic stride via `CMD_BIND_VERTEX_BUFFERS` / `CMD_SET_DYNAMIC_STATE` `0x15` |
| Max color attachments | `1..8` (`>= 4` in `CAP_VK13_PROFILE`) | Reported authoritatively via `EXT_CAP_FEATURE[19:16]`, mirroring `EXT_CAP_FMT0[15:12]` and `FMT_LIMITS[3:0]` |
| Max viewports / scissors | `Word 15[7:4] + 1` (`1..16`) | `MAX_VIEWPORTS_M1 + 1` in `CMD_QUERY_CAPS` Word 15`[7:4]` (`1` in GHCI 1.0; up to `16` in GHCI 1.1) |
| Max compute workgroup count | {65535, 65535, 65535} | 16-bit workgroup dispatch counters (`CMD_DISPATCH` / `CMD_DISPATCH_BASE`) |
| Max compute workgroup invocations | `min(256, 32 * floor(RESIDENT_WARPS / NUM_SU))` | All warps of a workgroup are resident together on one SU (`>= 128` under `CAP_VK13_PROFILE` where `RESIDENT_WARPS / NUM_SU >= 4`) |
| Max compute workgroup size | `min({256, 256, 64}, max_invocations)` | Per-axis limit clamped by max workgroup invocations (`INVALID_OP` if exceeded at `CMD_BIND_PIPELINE`; *erratum: ATG1 does not check the `RESIDENT_WARPS / NUM_SU` bound; invocations beyond it are not executed, so drivers MUST enforce the limit*) |
| Max compute shared memory (LDS) | `min(32768, Word 3[27:20] * 1024)` bytes (`>= 16 KiB` in `CAP_VK13_PROFILE`) | On-chip Local Data Share (LDS) RAM per SU (`CAP_LDS_SIZE_KB` in `EXT_CAP_FEATURE[27:20]`, capped at 32 KiB power-of-2 by 16-bit `lds_bytes`) |
| Subgroup width | 32 | Native SIMD warp width (`SUBGROUP_BASIC` mandatory in GHCI 1.1 when `NUM_SU > 0`) |
| Max timeline semaphore value diff | `2^63 - 1` | Signed 64-bit `CMD_FENCE`/`CMD_WAIT_FENCE` arithmetic (exceeds Vulkan 1.2+ `>= 2^31 - 1`) |
| Core cycle period (ns, informative) | `1.0e9 / GCLK_HZ` ns | Dynamically computed from `CMD_QUERY_CAPS` Word 7 (`GCLK_HZ`); `TIMESTAMP` period uses `TIMESTAMP_HZ` (Word 30, §3.2.3) |
| Subpixel / Subtexel / Mipmap precision bits | `>= 4` / `4` / `4` | Fixed-point precision of window coordinates (§12.13; 8 bits in ATG3) / 1/16 texel / 1/16 LOD |
| Max sampler LOD bias | `15.996` (`[-16.0, 15.996]`) | Signed 8.8 fixed-point `lod_bias_fx8` in `GhciSamplerDescriptor` |
| Max framebuffer width / height | `MAX_TEX_EXTENT` (Word 27`[31:16]`) | `GhciRenderPassDesc.width/height` limited to `MAX_TEX_EXTENT` |
| Max draw indexed index value | `2^32 - 1` | Full 32-bit `UINT32` index buffer (`fullDrawIndexUint32 = VK_TRUE`) |
| Max draw indirect count | `2^32 - 1` (software-bounded) | 32-bit `draw_count` / `max_draw_count` in `CMD_DRAW_INDIRECT` |
| Max viewport dimensions | `{MAX_TEX_EXTENT, MAX_TEX_EXTENT}` | Limited by `MAX_TEX_EXTENT` (Word 27`[31:16]`) |
| Viewport coordinate bounds | [-32768.0, 32767.0] | Viewport coordinate bounds range |

**Vulkan Optional Base Features -> GHCI Source (Informative)**:
- `wideLines`: Always supported (`lineWidthRange = [1.0, 15.9375]`).
- `largePoints`: `VK_FALSE` in GHCI 1.1 (`pointSizeRange = [1.0, 1.0]`; `POINT_SIZE` `0x004` is ignored). `pointClippingBehavior`: `VK_POINT_CLIPPING_BEHAVIOR_USER_CLIP_PLANES_ONLY`; a point is dropped by its `w` and `z` only, and its square is cut at the viewport and the scissor.
- `depthClamp`: Always supported (`GhciPipelineState.flags[4]`).
- `depthBiasClamp`: Always supported (`CMD_SET_DYNAMIC_STATE` `0x01`).
- `fillModeNonSolid`: `EXT_CAP_FEATURE2[25]` (`CAP_FILL_MODE_NON_SOLID`; `GhciPipelineState.raster_state[4:3]` `LINE`/`POINT`).
- `sampleRateShading`: Supported when `CAP_MSAA == 1` (`GhciPipelineState.flags[11]`).
- `independentBlend`: `EXT_CAP_FEATURE[15]` (`CAP_MRT_BLEND`).
- `samplerAnisotropy`: `VK_FALSE` in GHCI 1.1 (`maxSamplerAnisotropy = 1.0`).
- `shaderClipDistance` / `shaderCullDistance`: `VK_FALSE` in GHCI 1.1 (`maxClipDistances = 0`, `maxCullDistances = 0`).
- `maxMultiviewInstanceIndex`: `2^32 - 1` (`first_instance` is 32-bit).

*(Note: Host-API resource limits such as memory/sampler allocation counts and per-stage uniform/storage descriptor counts are software-defined by the driver rather than fixed in GHCI 1.1 hardware.)*

9. Fences and interrupts
------------------------

### 9.1 Fences

- A fence value is **64 bits** (`uint64_t`) and increases monotonically at each fence memory location.
  Values compare using signed 64-bit comparison:
  $$\text{(int64\_t)}(\text{current\_seq} - \text{wait\_seq}) \ge 0$$
  This protects against wrap-around without requiring 32-bit folding (hardware does not enforce monotonicity across different rings or locations).
- A fence command has two visibility levels controlled by `GHCI_FENCE_FLAG_HOST_FLUSH` (`flags[2]`):
  - **`HOST_FLUSH == 0`**: the GPU issues the fence write only after every earlier command — blits, draws and dispatches included — has finished and its writes are visible to GPU agents (the L2 point of coherence).
  - **`HOST_FLUSH == 1`**: the GPU additionally flushes all dirty GPU caches to host/system memory and waits for every write response before issuing the fence write, guaranteeing visibility to the host and system. The driver MUST set `HOST_FLUSH = 1` on any fence after which the host reads GPU-written output (whether polled or IRQ-waited).
  - In both cases, the fence value write itself always bypasses L2 directly to memory per §11.5 and is acknowledged before `IRQ_FENCE` is raised (`HOST_FLUSH` governs only earlier GPU writes; if `fence_addr` targets L2-cached memory that Category-1 GPU work holds dirty or will later read, the bypassing-write L2 coherence rules of §11.5 apply).
- Fence memory resides in host system memory (`fence_addr`, 64-bit host DMA address / IOVA) or local DRAM (within $[\text{MEM\_VRAM\_BASE}, \text{MEM\_VRAM\_BASE} + \text{MEM\_VRAM\_SIZE})$, §11.3).
- `CMD_FENCE` flags: `[0]` `GHCI_FENCE_FLAG_IRQ` (raise `IRQ_STATUS[0]`), `[1]` `GHCI_FENCE_FLAG_MEM_WRITE` (write 64-bit sequence to memory; if 0, memory write is omitted), `[2]` `GHCI_FENCE_FLAG_HOST_FLUSH` (flush GPU dirty caches to host/system memory).
- **Ordering:** when `HOST_FLUSH == 1`, the fence write reaches the host only after every earlier GPU write is visible there (section 11.5).

### 9.2 Interrupts

- The interrupt line is asserted by: $\text{CTRL.IRQ\_GLOBAL} \ \&\& \ ((\text{IRQ\_STATUS} \ \& \ \text{IRQ\_ENABLE}) \ne 0)$. An MSI message is sent on a `0 -> 1` transition of this condition, as well as after a write to `IRQ_STATUS`, `IRQ_ENABLE`, or `CTRL` (setting `IRQ_GLOBAL` `0 -> 1`) that leaves the condition `1`.
- The handler reads `IRQ_STATUS`, clears handled bits by writing them back (W1C), and masks/unmasks via `IRQ_ENABLE`.
- Display interrupts (`IRQ_DISPLAY`, bit 3) are raised upon display command completion (`COMP_IRQ`), flip record completion (`RECORD_IRQ`), or display event ring delivery when `ring_cfg[20] == 1` (§13.2). The handler clears `IRQ_STATUS[3]` via W1C.

10. Faults, watchdog, quiesce and reset
---------------------------------------

- **Fault Log Ring (`0x16 CMD_FAULT_LOG_SETUP`) & MMIO `FAULT_INFO` Split**:
  - Client session faults (`session_id` `0x0001..0xFFFE`, when `CAP_MMU == 1` or `CAP_PROT == 1`) can be logged non-destructively to a host circular buffer of 32-byte `GhciFaultRecord` entries (`{ uint64_t seq; uint64_t fault_addr; uint64_t timestamp; uint32_t session_id; uint32_t fault_info_word; }`; `session_id[15:0]` is the 16-bit session ID and `[31:16]` is `0`) configured via `CMD_FAULT_LOG_SETUP` (`0x16`).
  - When the fault log ring is enabled (`ENABLE == 1`), client session faults write a 32-byte `GhciFaultRecord` at `slot = (seq - setup_next_seq) % capacity_entries` (overwriting oldest entries on wrap; the host detects drops via gaps in `seq`), and raise `IRQ_STATUS.IRQ_FAULT` **after** the 32-byte record DMA write is visible to the host (without latching MMIO `FAULT_INFO`/`FAULT_SESSION`/`FAULT_ADDR` or setting `STATUS.FAULTED`).
  - Device-wide faults and Session 0 faults (and all faults when `ENABLE == 0`) latch into MMIO `FAULT_INFO`, `FAULT_SESSION`, and `FAULT_ADDR`.
  - If a bus error occurs while writing `GhciFaultRecord`, CP latches a device-wide `GHCI_FAULT_KIND_AXI_ERROR` (`UNIT = CP`) into MMIO `FAULT_INFO`/`FAULT_ADDR` (the failing record PA), sets `STATUS.FAULTED = 1`, and raises `IRQ_STATUS.IRQ_FAULT`.
  - `CTRL.RESET = 1` disables the fault log ring (`ENABLE = 0`) and resets the next assigned `seq` to `1`.
- **Fault Handling & Isolation**:
  - **Individual Session Fault (`CAP_MMU == 1` or `CAP_PROT == 1`)**:
    When a fault occurs within an isolated client session $i$ (`0x0001..0xFFFE`) (e.g. unmapped virtual address, `PROT` violation, shader illegal instruction, or memory permission fault):
    - Session $i$ becomes faulted and stops counting in `SESSION_ACTIVE` (it keeps its number and resources until `CMD_SESSION_CLOSE(i)`).
    - Error details are written to the `0x16` fault log ring (if `ENABLE == 1`) or latched into `FAULT_INFO`, `FAULT_SESSION`, and `FAULT_ADDR` (if `ENABLE == 0`).
    - `IRQ_STATUS.IRQ_FAULT` is raised.
    - **`STATUS.FAULTED` (bit 2) is NOT set**. The CP and GPU continue `RUNNING` without interruption even if only 1 client is open.
    - **Faulted Session Execution Table (Normative)**:
      While the bound session is faulted (`CAP_MMU == 1 || CAP_PROT == 1`), in-flight work of that session is aborted (partial writes may have reached memory), and subsequent packets for that session behave as follows:
      - **Consumed as NOPs** (header length still checked for `BAD_REG`, no memory access, no further fault): `0x20..0x32` (`CMD_BIND_PIPELINE`..`CMD_EXECUTE_COMMANDS`), `0x35` with `flags[0] == 0` (`CMD_WRITE_TIMESTAMP` GPU VA), `0x36..0x39` (`CMD_BEGIN_QUERY`, `CMD_END_QUERY`, `CMD_BARRIER2`, `CMD_LOAD_CONST_BUFFER`), `0x3C` (`CMD_WRITE_MEM`), and `0x40..0x46` (`CMD_COPY_*`, `CMD_BLIT`, `CMD_FILL_BUFFER`, `CMD_RESOLVE_IMAGE`).
      - **Executed Normally**: `0x33` (`CMD_FENCE`), `0x34` (`CMD_WAIT_FENCE`), `0x35` with `flags[0] == 1` (`CMD_WRITE_TIMESTAMP` host PA), `0x10..0x18` (VM/session/caps/MMU), and `0x50..0x59` (`CMD_FLIP`, `CMD_DISP_*`).
    - **Fault-vs-Fence Ordering**: A fault caused by a packet preceding `CMD_FENCE` in ring order is reported (32B `GhciFaultRecord` host-visible, or MMIO `FAULT_INFO`/`FAULT_SESSION` latched) before that `CMD_FENCE`'s value is written and before `IRQ_FENCE` is raised *(erratum: on ATG1, `CMD_FENCE` executes directly in hardware without interlocking against firmware `ghci_fault_poll()`, so fault-record-before-fence ordering holds for synchronous firmware-decoded faults only, not for asynchronous MMU/SU/TU/BLT/WDT faults when the `0x16` fault log ring is enabled; a driver targeting ATG1 ends the work of each client session, before work of another client session follows on the ring, with `CMD_WRITE_TIMESTAMP` (`0x35`, `flags[0] == 1` host PA to an 8-byte scratch location, `pipeline_stage = 2` `BOTTOM`, which synchronously waits in firmware for all prior units to drain), followed by one firmware-executed no-op packet, preferably a second `CMD_WRITE_TIMESTAMP` with `flags[0] == 1, pipeline_stage = 0` [a 0-byte `CMD_COPY_BUFFER` faults if an MMU is present but not yet enabled], followed by `CMD_FENCE`, and reads the fault log after that fence, which cannot complete before `ghci_fault_poll()` has run after the units drained to idle)*. A client session produces at most one fault report between `CMD_SESSION_OPEN` and `CMD_SESSION_CLOSE`. *(Erratum: ATG1 can write more than one record for a session, for example one for an MMU fault and one for a unit fault. A driver targeting ATG1 ignores further records for a session that it already holds as faulted, and reads the log by `seq`.)* A driver that opens client sessions MUST first enable the `0x16` fault log ring with `capacity_entries >= MAX_SESSIONS`. With the ring disabled, faults of further sessions while `FAULT_INFO != 0` are not reported.
    - **Fence Completion & Monotonic Ordering**:
      - Fences use 64-bit monotonically increasing sequence numbers compared with signed 64-bit arithmetic (`(int64_t)(current_seq - wait_seq) >= 0`).
      - When a client session faults, subsequent `CMD_FENCE` packets for that session on the ring are NOT dropped; they execute normally and write their exact 64-bit sequence numbers `target_seq` to memory, guaranteeing that waiting host threads unblock promptly without deadlocks.
      - If pending command buffers were aborted before submission to the ring, the kernel driver completes the aborted in-flight timeline fences by writing the requested 64-bit sequence value `target_seq` directly into the fence memory location and sets error status in its session tracking state.
      - A fence location's value must never decrease (in signed 64-bit order) between writes, including across `CTRL.RESET` (drivers MUST keep the sequence counter monotonic across resets and MUST NOT restart at `0`).
    - A single client session faulting does NOT trigger a whole-device reset. The host driver clears `IRQ_STATUS.IRQ_FAULT` (and `FAULT_INFO` if latched), reclaims the session's page tables or `PROT` ownership via `CMD_SESSION_CLOSE(i)` + `CMD_FENCE`, and notifies the affected context. Session 0 is reserved for kernel execution and is not counted as an application client session.
  - **Whole-Device Fault**:
    - When `CAP_MMU == 0` and `CAP_PROT == 0`, there is no session isolation, so any fault asserts `STATUS.FAULTED`, halts the engine, and quiesces the pipeline.
    - When `CAP_MMU == 1` or `CAP_PROT == 1`, `STATUS.FAULTED` is asserted only on fatal system-wide errors: AXI bus deadlock (`AXI_STUCK`), command ring framing corruption, `0x16` fault-log DMA error, illegal access under Session 0, or unrecoverable hardware pipeline hang. Faults in client sessions (`0x0001..0xFFFE`) NEVER assert `STATUS.FAULTED`.
    - When `STATUS.FAULTED` is set, CP quiesces. Recovery requires `CTRL.RESET = 1`.
- **Watchdog Execution Monitor (CTRL.WDT_EN)**:
  - The watchdog timer monitors command execution duration to prevent system hangs.
  - Initial reset value: `WDT_CYCLES = 0x10000000` ($2^{28}$ core clock cycles, $\approx 1.34$ seconds at 200 MHz core clock). A write to `WDT_CYCLES` takes effect from the next packet. Kernel drivers SHOULD set `WDT_CYCLES` from `GCLK_HZ` to the desired policy timeout (e.g., several seconds), as Vulkan imposes no per-command time bound.
  - **Per-Packet Counting**: The counter runs while the CP is executing a packet, including the time that packet waits for work started by earlier packets. It restarts at each packet, and at each draw of a multi-draw (`CMD_DRAW_INDIRECT`). For `CMD_EXECUTE_COMMANDS`, the counter restarts at each secondary packet inside the secondary buffer, and the `CMD_EXECUTE_COMMANDS` packet itself is not timed as a whole.
  - While `CTRL.WDT_EN == 1`, the hardware counter increments every core clock cycle that the current packet is actively executing.
  - **Pause on External Events**: The watchdog counter **pauses** when waiting for external events:
    - Ring buffer empty (`RING_RPTR == RING_WPTR`).
    - Waiting for host fence in `CMD_WAIT_FENCE`.
    - Waiting while enqueueing into a full Display Service Queue (DSQ), if stalled by a previously queued `CMD_FLIP` awaiting VSYNC or DSQ drain. Every DSQ entry finishes in bounded time or is guaranteed to make progress: a Plane 0 `CMD_FLIP` while `ENABLE == 0` is taken immediately and a Plane 1 (cursor) `CMD_FLIP` while `ENABLE == 0` is taken immediately (§13.2), so flips never wait for a VSYNC that does not come; I2C transfers end within the 25 ms timeout; and a `CMD_FLIP` with `WAIT_GPU_IDLE == 1` waits for `done_epoch`, which always advances because hung GPU work is detected by that work's own watchdog (the faulting client session's work is aborted and its epochs complete; a Session 0 or pipeline hang asserts `STATUS.FAULTED`, which freezes the DSQ until `CTRL.RESET` cancels it). A stall on a full DSQ therefore never hides a GPU hang.
    - Execution fully halted with no packet in-flight (`STATUS.HALTED == 1` and no active packet; packets stalling during `HALTING` continue to be monitored by the watchdog).
    - External bus stalls (memory controller arbitration, AXI latency, PCIe retries) *(erratum: on ATG1, a bus stall during an active command does not pause the watchdog)*.
  - **Timeout Expiration**: When active packet execution exceeds `WDT_CYCLES`:
    - For a client session (`0x0001..0xFFFE`), watchdog reporting follows the fault-log split: if the `0x16` fault log ring is enabled (`ENABLE == 1`), CP writes a `GhciFaultRecord` with `KIND = 4` (`GHCI_FAULT_KIND_WATCHDOG`); otherwise CP latches MMIO `FAULT_INFO{KIND=4}` and `FAULT_SESSION`. In both cases CP raises **both** `IRQ_STATUS.IRQ_WATCHDOG` and `IRQ_STATUS.IRQ_FAULT`.
    - A watchdog expiry is always charged to the session bound when it fires (for `CMD_BIND_SESSION`, the outgoing session), whatever the opcode of the timed packet. It is fatal only when Session 0 is bound. If the bound session is a client session $i$ (`0x0001..0xFFFE`), that session faults (it stops counting in `SESSION_ACTIVE`), its in-flight command is aborted, and CP advances to the next packet. If the timed packet is one that the Faulted Session Execution Table above (§10) executes for a faulted session, it then completes normally: a `CMD_FENCE` writes its value and raises `IRQ_FENCE` after the fault report. *(Erratum: on ATG1, shader units have no per-session abort, so a shader that never ends in a client session cannot be stopped without `CTRL.RESET`. The ring does not advance past the next packet that waits for the units (`CMD_BIND_SESSION`, the sequence of the fault-vs-fence erratum above, or `CMD_FENCE`), and the watchdog's fault record may not be written. `IRQ_WATCHDOG` is raised. A driver targeting ATG1 bounds its wait for the fence with its own timeout and then uses `CTRL.RESET`.)*
    - If the bound session is Session 0 (`0x0000`) or the pipeline is deadlocked, CP latches MMIO `FAULT_INFO{KIND=4}`, raises `IRQ_WATCHDOG` and `IRQ_FAULT`, and asserts `STATUS.FAULTED`.
- **Quiesce.** The GPU stops issuing new memory accesses for its blocks,
  lets every issued write send all of its data, and waits for every
  response. Responses always come on a working bus, so this ends. When it
  has not ended after 4 x WDT_CYCLES, STATUS.AXI_STUCK is set, and only a
  reset of the platform's link (a platform or PCIe reset) can
  recover.
- **Reset order** (CTRL.RESET): quiesce, wait for `MC_IDLE`, reset the core
  for one cycle, flush the memory clients' queues, clear `CTRL.RESET`. No
  reset happens in the middle of a bus transaction. The memory
  controller's bus side and active display scanout / in-flight I2C transfers are not stopped by
  `CTRL.RESET`; scan-out reads continue through a quiesce
  and a reset, while already-accepted pending flips inside the Display Controller continue to take effect at VSYNC (with record writes deferred until after reset), and unstarted DSQ entries (including queued flips in the DSQ) are cancelled as specified in section 13.2. A display Control-queue command (for example `CMD_DISP_QUERY_STATE`) submitted after `CTRL.RESET` starts and writes its completion only after every flip that the Display Controller had accepted before the reset has been taken or cancelled and its `GhciFlipRecord` write has completed (§13.2); a `CMD_FLIP` with `RECORD_ENABLE == 1` whose record has not appeared by then was discarded with the ring (never decoded) and will never be recorded.
  **Driver Recovery Requirement**: In addition to polling for `CTRL.RESET == 0` (self-cleared), the host recovery sequence MUST explicitly wait for `STATUS.MEM_READY == 1` (DRAM PHY and memory calibration stable, §3.3) before restoring state, writing `CTRL.RUN = 1`, or submitting liveness probes. Bypassing `STATUS.MEM_READY` check risks initiating memory accesses while arbitration / calibration is settling, causing `AXI_STUCK` / `AXI_ERROR` and resulting in unrecoverable `RECOVERY_LOST`.

11. Memory model
----------------

### 11.1 How the host reaches the GPU

The host makes register accesses only: the register window, the doorbell
(RING_WPTR) and, where the GPU has one, the **local window** onto its local
memory. Every other memory access — the ring, command buffers and fences
in host memory, programs and resources in host memory or its own — is made
by the GPU itself, by DMA. Moving data between host memory and local memory
(uploads, readbacks) is a copy command, completed by a fence.

The local window is for the Graphics Output Protocol (GOP) boot framebuffer
only, when the platform firmware places that framebuffer in on-board VRAM
(a boot console, a simple display path). The host does not read or write any
other local memory through this window: all resources shared between the host
and GPU—the command ring, command buffers, vertex/index data, staging buffers,
and synchronization fences—reside in host memory and are accessed by the GPU
itself by DMA. Consequently, no hardware cache coherency or invalidation
mechanism exists between the host BAR local window and the GPU L2 cache.
The window is open after reset, so that the platform's firmware (a UEFI GOP,
for example) and a boot console can use it; a driver that does not use it
closes it (WINDOW_CTRL.ENABLE = 0 in the MEM capability, section 11.3).
While it is closed, host writes through the window are dropped and host reads
return 0; the bus transactions still complete normally.

### 11.2 Addresses, Virtual Memory & Autonomous MMU

> [!IMPORTANT]
> **MMU Internal Layout Invisible to Driver**:
> **The host driver manages only session context protection and virtual mappings (`CMD_VM_QUERY_PT_MEM`, `CMD_MMU_ENABLE`, `CMD_SESSION_OPEN`, `CMD_VM_MAP`, `CMD_VM_UNMAP`).**
> The page table format and level hierarchy are implementation-defined; the host does not read or write page tables and does not depend on their layout. PTE encoding, page table initialization, and TLB invalidation are managed exclusively by the CP and hardware MMU.

GHCI 1.0 establishes an **autonomous virtual memory architecture** optimized for both Unified Memory Architectures (UMA) and discrete VRAM systems. Rather than exposing raw page table entry formats or manual TLB invalidation registers to the host, GHCI delegates all page table initialization, updates, and TLB invalidation to the on-chip Command Processor (CP) and hardware MMU while letting the driver supply page table memory on demand.

#### MMU Bringup, Memory Placement & Lifecycle
- **Post-Reset Initial State (`MMU = OFF` when `CAP_MMU == 1`)**:
  - When `CAP_MMU == 1`, after power-on or `CTRL.RESET = 1 -> 0`, the MMU starts **disabled (`MMU = OFF`)** with no session open (`SESSION_ACTIVE == 0`).
  - While `CAP_MMU == 1` and `MMU == OFF`, only physical-address primary-ring commands (`CMD_NOP`, `CMD_QUERY_CAPS`, `CMD_FAULT_LOG_SETUP`, `CMD_VM_QUERY_PT_MEM`, `CMD_MMU_ENABLE`, `CMD_FENCE`, `CMD_WAIT_FENCE`, `CMD_WRITE_TIMESTAMP` with `flags[0] == 1`, and display commands `0x50..0x59`) are permitted; GPU-VA commands (`0x10..0x14`, `0x20..0x2F`, `0x30..0x32`, `0x35(flags[0]==0)`, `0x36..0x39`, `0x3C`, `0x40..0x46`) raise `GHCI_FAULT_KIND_INVALID_OP`.
- **Page Table Memory Placement (Configuration-Determined)**:
  - All page table memory (Session 0 initial PT, per-session initial PT, and intermediate PT memory passed to `CMD_VM_MAP`) MUST reside in:
    - **Discrete VRAM configuration** (`MEM_VRAM_SIZE > 0`): `[MEM_VRAM_BASE, MEM_VRAM_BASE + MEM_VRAM_SIZE)`, **not overlapping** `[MEM_FW_VRAM_BASE, MEM_FW_VRAM_BASE + MEM_FW_VRAM_SIZE)`.
    - **Unified Memory configuration** (`MEM_VRAM_SIZE == 0` or `CAP_BOOT_MEM == 0`): host physical memory (below `MEM_HOST_LIMIT` if non-zero).
  - Because GHCI physical addresses share one space (§11.3), CP determines the target memory from the address itself. Passing an address outside the valid range for the configuration, overlapping `MEM_FW_VRAM`, or violating required alignment raises `GHCI_FAULT_KIND_INVALID_OP` at packet decode.
- **Bringup Sequence (`CAP_MMU == 1`)**:
  1. Issue `CMD_VM_QUERY_PT_MEM` (`0x17`) to obtain `GhciVmPtMemInfo` (`init_pt_bytes`, `init_pt_align`, `table_page_bytes`, `table_page_align`).
  2. Allocate initial page table memory for Session 0 (uninitialized contents are fine) and issue `CMD_MMU_ENABLE` (`0x18`). CP initializes the table (contents implementation-defined), invalidates all TLBs, enables the MMU (`MMU = ON`), and creates Session 0 (`0x0000`).
  3. Open client sessions (`0x0001..0xFFFE`, at most `MAX_SESSIONS` at once) via `CMD_SESSION_OPEN` (`0x12`), always supplying per-session initial PT memory (`>= init_pt_bytes`, `init_pt_align`-aligned).
  4. Map pages via `CMD_VM_MAP` (`0x10`), optionally supplying intermediate PT memory (`pt_mem_pa`, `pt_mem_bytes`, a multiple of `table_page_bytes`). Unused remainder `[pt_mem_pa + used_bytes, pt_mem_pa + pt_mem_bytes)` is returned immediately to the driver. If supplied memory is insufficient, CP leaves mappings untouched, writes `status = NEED_PT_MEM` with `required_bytes`/`required_align` to `GhciVmMapComp`, and does not stall the ring; the driver re-issues `CMD_VM_MAP` with sufficient memory.
- **Without an MMU (`CAP_MMU == 0`)**:
  With `CAP_MMU == 0`, there is no MMU and no `MMU == OFF` bringup phase. GPU units (VF, SU — including shader instruction fetch `I$` — TU, ROP, BLT) and all CP Category-1 unit-addressing accesses (§6.0: PSOs, render-pass descriptors, descriptor tables, dynamic-state tables, indirect draw/dispatch arguments, the source of `CMD_LOAD_CONST_BUFFER`, occlusion queries, `CMD_WRITE_MEM`, `CMD_WRITE_TIMESTAMP` with `flags[0] == 0`, and `CMD_EXECUTE_COMMANDS` plus all commands inside secondary buffers) use flat physical addresses of width $W = \max(\text{VA\_BITS}, 32)$ (upper bits `[63:W]` MUST be `0`), confined to the **unit-reachable flat ranges** defined below. Category-2 and Category-3 physical-address DMA (§6.0) is **not** limited to $W$ bits and instead uses the full `PA_BITS` physical address space (§11.3, with upper bits `[63:PA_BITS] == 0`):
  - **Host-memory-only physical addresses** (MUST reside in host memory $[0, H_{\text{PA}}) \setminus \text{VRAM}$, §11.3; never local VRAM): the primary command ring (`RING_BASE_LO/HI`), `PROT` table (`PROT_TABLE_LO/HI`, `CAP_PROT == 1`), `CMD_QUERY_CAPS` `dst_pa`, `CMD_VM_MAP` / `CMD_VM_UNMAP` `comp_pa`, `CMD_FAULT_LOG_SETUP` `ring_pa` and `comp_pa`, and display control/query/record/event/I2C buffers (`comp_pa`, `record_pa`, `mode_pa`, `dst_pa`, `event_ring_pa`, `buf_pa` across `0x50..0x59`).
  - **Host-or-VRAM physical addresses** (MAY target either host memory $[0, H_{\text{PA}}) \setminus \text{VRAM}$ or local VRAM $[\text{MEM\_VRAM\_BASE}, \text{MEM\_VRAM\_BASE} + \text{MEM\_VRAM\_SIZE})$ outside permanently reserved `MEM_FW_VRAM`): `fence_addr` in `CMD_FENCE` (`0x33`) and `CMD_WAIT_FENCE` (`0x34`), `dst_addr` in `CMD_WRITE_TIMESTAMP` (`0x35`) with `flags[0] == 1`, and display scanout `base` in `CMD_FLIP` (`0x51`, both Plane 0 Primary and Plane 1 Cursor; `CMD_DISP_SET_CURSOR` `0x54` sets cursor position/visibility only and carries no address).
  `CMD_EXECUTE_COMMANDS` is accepted in the primary ring when `CAP_SECONDARY_RING == 1`, obeying the exact same nesting, forbidden-command, length/alignment, and fault-discard rules as with the MMU (§11.6). `CMD_VM_MAP` / `CMD_VM_UNMAP` take `gpu_va == phys` and, when `CAP_PROT == 1`, set the session ownership of physical ranges in the `PROT` table (§7.3, §11.6).

  Let $H = \min(2^W, \text{MEM\_HOST\_LIMIT})$ when `CAP_BOOT_MEM == 1` and `MEM_HOST_LIMIT != 0`, or $H = 2^W$ when `CAP_BOOT_MEM == 0` or `MEM_HOST_LIMIT == 0` (per §11.3 rule 2, `MEM_HOST_LIMIT == 0` with `MEM_VRAM_SIZE != 0` is permitted only on a non-PCIe SoC whose VRAM lies inside the host physical address map). The **unit-reachable flat ranges** are:
  - **Local VRAM** (only when `CAP_BOOT_MEM == 1` and `MEM_VRAM_SIZE != 0`, taking strict routing priority over host memory per §11.3): $[\text{MEM\_VRAM\_BASE}, \text{MEM\_VRAM\_BASE} + \text{MEM\_VRAM\_SIZE})$. Byte `offset` ($0 \le \text{offset} < \text{MEM\_VRAM\_SIZE}$) of VRAM is named by the physical address `MEM_VRAM_BASE + offset`. When `CAP_MMU == 0`, the implementation MUST place all of VRAM within the flat address width without 64-bit unsigned overflow: $\text{MEM\_VRAM\_BASE} + \text{MEM\_VRAM\_SIZE} \le 2^W$ (§3.2.0 attach check). (Note: short 32-bit shader loads/stores/atomics address `[0, 4 GiB)` per §12.8; on a `VA_BITS == 40` flat configuration, any VRAM at or above `4 GiB` is reachable from shaders only via `.a64` instructions.)
  - **Host memory**: $[0, H)$ when `CAP_BOOT_MEM == 0`, `MEM_VRAM_SIZE == 0`, or `MEM_VRAM_BASE >= H`; or $[0, H) \setminus [\text{MEM\_VRAM\_BASE}, \text{MEM\_VRAM\_BASE} + \text{MEM\_VRAM\_SIZE})$ on a non-PCIe SoC whose VRAM lies inside $[0, H)$ (§11.3 rule 2, partitioning host memory into up to two disjoint contiguous host subranges $[0, \text{MEM\_VRAM\_BASE})$ and $[\text{MEM\_VRAM\_BASE} + \text{MEM\_VRAM\_SIZE}, H)$).

  The address alone selects the memory (§11.3), and no addressed span `[addr, addr + size)` may overflow 64-bit unsigned arithmetic. **Driver obligation against range-crossing accesses**: the **driver MUST** place every access whose address the driver itself writes or validates, and every GPU- or CP-accessed object — including all buffers, images (all mip levels, array layers, 3D slices, and MSAA rows), render-pass color/depth-stencil attachments and resolve targets, PSOs (`128B`/`256B`), render-pass descriptors (`192B`/`256B`), texture/sampler/buffer descriptor tables, border-color and Y'CbCr conversion tables, indirect draw/dispatch argument buffers, query pools, primary and secondary command buffers, display scanout and cursor surfaces, and shader programs (including their §12.4 64-byte-aligned instruction-fetch and 64-byte post-program padding span `[rounddown(start, 64), roundup(end + 64, 64))`) — entirely within its permitted contiguous range (local VRAM, or **one contiguous subrange** of host memory, respecting the host-memory-only restriction above for Category-2 host-only structures such as the primary command ring), never crossing a boundary between host memory and local VRAM (nor crossing `MEM_HOST_LIMIT`, `MEM_VRAM_BASE + MEM_VRAM_SIZE`, $2^W$ for Category-1 unit-addressed accesses, or $2^{\text{PA\_BITS}}$ for Category-2/3 physical-address accesses) and never reaching an unroutable address outside valid ranges. For two-operand copy, blit, or resolve commands (`0x40..0x42`, `0x44..0x46`), source and destination are separate operands: one may reside in host memory and the other in local VRAM while each individually stays entirely within one contiguous range. The device is **not** required to detect range-crossing accesses or objects in hardware; crossing a range boundary has undefined behavior. An access to an unroutable physical address within `PA_BITS` (or within $W$ bits for Category-1), i.e., outside every valid host and local-VRAM range, NEVER aliases into a valid address by upper-bit truncation; it either raises `GHCI_FAULT_KIND_AXI_ERROR` (Kind 5) (or `GHCI_FAULT_KIND_INVALID_OP` at decode where a command specifies decode-time PA bounds validation, such as `CMD_FLIP.base` §7.3) or completes with undefined read data and a discarded write, and MUST NOT hang the device beyond what the watchdog (`WDT_CYCLES`) reports (§11.3). Setting non-zero upper bits `[63:W]` on a Category-1 address (or `[63:PA_BITS]` on a Category-2/3 address) MUST NOT alias into a valid address on CP-decoded command packet addresses or shader `.a64` loads/stores/atomics (raising `INVALID_OP` / `AXI_ERROR` / `PAGE_FAULT` / `PROT_FAULT`, completing with undefined read data and a discarded write without hanging beyond the watchdog, or — for a Category-1 address whose bits `[63:PA_BITS]` are zero and whose full address is a valid physical address of §11.3 — accessing that full address, §12.8); however, for in-memory unit descriptors (such as `GhciTextureDescriptor.base_address`) and internal unit address-arithmetic carry-out past bit $W - 1$ (or $\text{PA\_BITS} - 1$), hardware MAY drop upper bits above the internal unit width (for example, ATG1 slices `base_hi` and address carry-out to `UNIT_ADDR_W` in `atg_tu_cache` and `atg_vf_fetch`), which can alias into valid memory — the driver MUST therefore keep upper bits zero in all descriptors and prevent every object span from wrapping or crossing a range boundary. An access at an address computed by a shader that leaves the valid ranges is an unroutable access as described above; without an MMU and without `PROT` the driver cannot prevent it.

  **Firmware-reserved VRAM (`MEM_FW_VRAM`)**: When `CAP_MMU == 0`, hardware does not block accesses to `[MEM_FW_VRAM_BASE, MEM_FW_VRAM_BASE + MEM_FW_VRAM_SIZE)` (empty when `MEM_FW_VRAM_SIZE == 0`). This region is **permanently reserved for device firmware for the entire lifetime of the device** (across `CTRL.RESET` and throughout firmware operation; `MEM_FW_VRAM_BASE/SIZE` never change). The driver MUST NOT allocate from `MEM_FW_VRAM` and MUST NOT allow any address that the driver itself writes or validates — including kernel driver submissions, validated command packets, PSOs, descriptors, buffers, images, `CMD_FENCE`/`CMD_WAIT_FENCE`/`CMD_WRITE_TIMESTAMP`/`CMD_FLIP` scanout and cursor surfaces, and §12.4 shader instruction-fetch read-ahead spans — to reach it, with the **sole exception** of the PCIe `BOOT_DISP` framebuffer extent `[MEM_VRAM_BASE + BOOT_DISP_FB_OFFSET, MEM_VRAM_BASE + BOOT_DISP_FB_OFFSET + BOOT_DISP_STRIDE * BOOT_DISP_HEIGHT)` **strictly after** display takeover completes per §13.3 (the remainder of `MEM_FW_VRAM` is never reclaimed). For addresses dynamically computed by a shader in flat mode (`CAP_MMU == 0`), an access reaching `MEM_FW_VRAM` has undefined behavior. When `CAP_MMU == 0` and `MEM_FW_VRAM_SIZE != 0`, a corrupted `MEM_FW_VRAM` MUST NOT prevent `CTRL.RESET` followed by the start sequence of §4.3 (or, in the PCIe binding, an FLR) from returning the device to operation.
- **`CTRL.RESET` Page Table Reclamation**:
  On `CTRL.RESET`, CP forgets all page tables (Session 0 and all client sessions) and all `PROT` ownership, and `SESSION_ACTIVE` becomes `0`. All page table memory previously supplied by the driver returns to the driver once `CTRL.RESET` finishes, and CP neither reads nor writes it afterward. The driver re-issues `CMD_VM_QUERY_PT_MEM` -> `CMD_MMU_ENABLE` -> `CMD_SESSION_OPEN` -> `CMD_VM_MAP`, and may reuse the same physical memory (CP re-initializes it).

#### Ring-Based Virtual Memory Operations

| Command | Opcode | Dwords | Meaning |
| :---: | :---: | :---: | :--- |
| `CMD_VM_MAP` | `0x10` | 16 | Maps physical/IOVA pages into one session's (`0x0000..0xFFFE`) or all sessions' (`0xFFFF`) GPU VA space with optional intermediate PT memory and 32B `GhciVmMapComp`; without an MMU, records `PROT` ownership (§7.3) |
| `CMD_VM_UNMAP` | `0x11` | 12 | Unmaps virtual address range, drains/invalidates TLB, and returns freed intermediate PT pages via `GhciVmUnmapComp`; without an MMU, clears `PROT` ownership |
| `CMD_SESSION_OPEN` | `0x12` | 6 | Opens client session context (`0x0001..0xFFFE`, up to `MAX_SESSIONS`) using supplied initial PT memory (`CAP_MMU == 1`) |
| `CMD_SESSION_CLOSE` | `0x13` | 2 | Destroys session context, drains in-flight work, and flushes session TLB / releases `PROT` ownership |
| `CMD_BIND_SESSION` | `0x14` | 2 | Binds active session (`0x0000..0xFFFE`) for subsequent draws/dispatches |
| `CMD_VM_QUERY_PT_MEM` | `0x17` | 5 | Queries `GhciVmPtMemInfo` (`init_pt_bytes/align`, `table_page_bytes/align`) |
| `CMD_MMU_ENABLE` | `0x18` | 6 | Initializes Session 0 PT, enables MMU (`MMU = ON`), creates Session 0 |

**Mapping Flags (`flags`):**
- `GHCI_VM_FLAG_READ` (`0x1`): Read permission granted to GPU execution units.
- `GHCI_VM_FLAG_WRITE` (`0x2`): Write permission granted (render targets, storage buffers).
- `GHCI_VM_FLAG_EXEC` (`0x4`): Instruction fetch permitted (shader code).
- `GHCI_VM_FLAG_COHERENT` (`0x8`): Pages mapped with `COHERENT` bypass GPU L1D/L2 caches (write-through / uncached in GPU caches) on UMA/L2-cached-host configurations (`MEM_VRAM_SIZE == 0`). On discrete configurations (`MEM_VRAM_SIZE != 0`), host memory outside `[MEM_VRAM_BASE, MEM_VRAM_BASE + MEM_VRAM_SIZE)` always bypasses L2 regardless of this flag, while L1D is invalidated at draw start (§11.5). All mappings of a physical page MUST carry the same `COHERENT` value; otherwise accesses through them are undefined. *(Erratum: ATG1 ignores `COHERENT` in the MMU bridge. On a GHCI 1.0 device the driver uses neither `COHERENT` nor `INVAL_L2`. On a discrete GHCI 1.0 device host memory is never held in L2, and the unit caches are invalidated as in §11.5, so nothing more is needed. A GHCI 1.0 device with `MEM_VRAM_SIZE == 0` and an L2 is not covered by these rules.)*
- `GHCI_VM_FLAG_WC` (`0x10`): Write-combining attribute flag (no defined hardware effect in GHCI 1.1; accepted for forward compatibility).
- `GHCI_VM_FLAG_PROTECTED` (`0x20`, GHCI 1.1 `CAP_PROTECTED_MEMORY`): Protected memory page/range (§11.6; requires `CAP_PROTECTED_MEMORY == 1`, else `GHCI_FAULT_KIND_KICK_ABSENT`).
- `flags[31:6]`: Reserved (must be `0`; non-zero raises `GHCI_FAULT_KIND_INVALID_OP`). Target memory (local VRAM vs. host memory) is determined solely by the physical address `phys` (§11.3).
- With `CAP_MMU == 0`, only `READ`, `READ + WRITE`, and (for protected sessions when `CAP_PROTECTED_MEMORY == 1`) `PROTECTED` are valid; `EXEC`, `COHERENT`, and `WC` raise `INVALID_OP` (`READ` also permits instruction fetch, and coherence is fixed by the configuration; §7.3).

#### In-Flight Memory Drain & Race-Free TLB Invalidation
When `CMD_VM_UNMAP` is executed:
1. If `(comp_bytes - 16) / 16 < freed_count`, CP leaves all PTEs and TLBs unchanged and writes `status = 1 (NEED_BUF)` with `freed_count` and `required_bytes = roundup(16 + 16 * freed_count, 64)` into `GhciVmUnmapComp`.
2. Otherwise, CP waits until all work decoded before `CMD_VM_UNMAP` that can reference the session's address space (for `0xFFFF`, all work) has completed (including `ASYNC` copies and `MMU_INFLIGHT == 0`), flushes/discards any dirty and clean L2 cache lines belonging to the unmapped physical pages (L1D is write-through; L2 clean+invalidate for L2-cached VRAM or UMA host pages), clears the target leaf mappings, invalidates the affected TLB entries, and writes `GhciVmUnmapComp` (`status = 0 (OK)`, `freed_count`, `written_count`, `entries[]`) so it is host-visible before `CMD_VM_UNMAP` retires. *(Erratum: ATG1 performs only the drain and the TLB flush, without L2 clean/discard or unit-cache invalidation; drivers targeting ATG1 complete a `HOST_FLUSH` fence after unmap/close before reusing memory.)*
3. Upon completion of a subsequent `CMD_FENCE` (any `HOST_FLUSH` value), the GPU makes no further access to the unmapped backing pages or to the returned intermediate PT pages in `entries[]`, and the driver may safely reclaim and reuse them. Because `I$`, `L1D`, `T$`, and the CP descriptor and PSO prefetch buffers are VA-tagged and hits are not checked against the current MMU mapping, the driver issues `CMD_BARRIER` with `INVAL_ICACHE | INVAL_TEX | INVAL_L1_DATA | INVAL_DESCRIPTOR` before work that uses a `gpu_va` range mapped after an unmap in the same session, unless a `CMD_BIND_SESSION` came between.
(`CMD_SESSION_CLOSE` performs the identical drain, cache flush/discard, and TLB invalidation for every page of the closed session before retiring.)

### 11.3 Unified and discrete

GHCI 1.0 defines a single, unified driver programming model for both Unified
Memory Architecture (UMA) and Discrete GPU systems. The driver uses the same
register layout, command set, and synchronization model across both
topologies.

#### Unified Memory Architecture (UMA)

On UMA platforms (such as integrated SoCs), the host CPU and GPU share a
single physical DRAM pool over an AXI4-coherent interconnect. The GPU Command
Processor integrates an autonomous hardware page table walker and unified L1/L2
TLBs, enabling complete zero-copy resource sharing:

![GHCI UMA System Architecture](../docs/svg/ghci_uma_system.svg)

- **Zero-Copy Pipeline Objects:** Pipeline state structures (`GhciPipelineState`),
  descriptor tables, and vertex buffers are shared directly without staging copies.
- **Hardware Page Table Walking:** When `CAP_MMU == 1`, the CP walks
  the page tables that it builds itself from the physical addresses the driver
  passes in `CMD_VM_MAP` (section 11.2); the host's own page tables are not
  shared with the GPU.
- **Direct Scanout:** Framebuffers generated in shared DRAM can be scanned out
  directly by the Display Controller or read back by the host without bus transfers.

#### Discrete GPU Architecture (PCIe Binding)

On discrete GPU platforms, the GPU operates as a PCIe endpoint device with
dedicated high-bandwidth local memory (VRAM):

![GHCI Discrete System Architecture](../docs/svg/ghci_discrete_system.svg)

- **BAR0 MMIO Window:** 128 KiB physical window (with all control-path registers and fixed-offset windows `0x000..0x1FF` residing entirely within the first 4 KiB host physical page) mapped into host physical address space for doorbells, configuration, and interrupt control.
- **Bus Master DMA:** The GPU's autonomous DMA engine fetches ring packets and
  stages large assets between host memory and local VRAM across PCIe.
- **Local Shared L2 Cache & VRAM:** Render targets, depth buffers, and high-frequency
  textures reside in local VRAM with on-chip Shared L2 Cache (LLC) acceleration.

#### Comparison Table

| | Unified | Discrete |
| --- | --- | --- |
| MEM window (`CAP_BOOT_MEM`) | Absent, or `MEM_VRAM_SIZE` = 0 | `MEM_VRAM_SIZE` > 0 |
| Where the driver allocates | Everything in host memory | Device-local resources in local memory; host-visible resources (staging, uniforms the host rewrites, readback) in host memory |
| Ring, command buffers, fences | Host memory | Host memory |
| Upload and readback | Not needed: the host writes the buffer | A copy command between host and local memory, then a fence |
| Framebuffer | Host memory | Local memory or Host memory (scanout supports both; a boot framebuffer in board VRAM is accessed via the local window, section 13) |

Everything else — the registers, the ring, the commands, fences,
interrupts and the ISA — is the same in both. A driver exposes one
memory heap on a unified GPU and two on a discrete one: device-local, and host
memory that is host-visible and host-coherent.

**The `MEM` window (`0x100..0x13F`, present when `BOOT_CAPS[3] CAP_BOOT_MEM == 1`)**:

All 64-bit address and size fields are 8-byte aligned `LO/HI` pairs (`offset % 8 == 0` is `_LO`, `+4` is `_HI`):

| Offset | Name | Access | Contents |
| --- | --- | :---: | --- |
| `0x100` | `MEM_VRAM_BASE_LO` | RO | Position of local VRAM in the GPU's physical address space `[31:0]` (`0` in UMA). On a PCIe device an implementation-fixed value outside the host range (rule 2 below); on a non-PCIe SoC the real physical address |
| `0x104` | `MEM_VRAM_BASE_HI` | RO | Position of local VRAM in the GPU's physical address space `[63:32]` (`0` in UMA) |
| `0x108` | `MEM_VRAM_SIZE_LO` | RO | Local VRAM total size in bytes `[31:0]` (`0` = UMA / no local memory) |
| `0x10C` | `MEM_VRAM_SIZE_HI` | RO | Local VRAM total size in bytes `[63:32]` |
| `0x110` | `MEM_FW_VRAM_BASE_LO` | RO | Firmware-reserved VRAM region start PA `[31:0]` (`0` if unused/UMA) |
| `0x114` | `MEM_FW_VRAM_BASE_HI` | RO | Firmware-reserved VRAM region start PA `[63:32]` |
| `0x118` | `MEM_FW_VRAM_SIZE_LO` | RO | Firmware-reserved VRAM region size in bytes `[31:0]` (`0` if unused/UMA) |
| `0x11C` | `MEM_FW_VRAM_SIZE_HI` | RO | Firmware-reserved VRAM region size in bytes `[63:32]` |
| `0x120` | `MEM_HOST_LIMIT_LO` | RO | Exclusive host PA limit reachable by GPU `[31:0]` (`0` = full `PA_BITS` reachable) |
| `0x124` | `MEM_HOST_LIMIT_HI` | RO | Exclusive host PA limit reachable by GPU `[63:32]` |
| `0x128` | `MEM_WINDOW_SIZE_LO` | RO | Bytes of the host-visible local window starting at `MEM_VRAM_BASE` `[31:0]` (`0` = no window). The window covers the boot framebuffer range, not all of VRAM (rule 4 below) |
| `0x12C` | `MEM_WINDOW_SIZE_HI` | RO | Host-visible local window bytes `[63:32]` |
| `0x130` | `MEM_WINDOW_CTRL` | RW | `[0] ENABLE` (1=open; 1 after POR/FLR, unchanged on `CTRL.RESET`; RO `0` if no window), `[31:1]` reserved `0` |
| `0x134..0x13F` | `RESERVED_134..13F` | RO | Reserved (reads 0, writes ignored) |

Physical address routing is strictly binary with **local VRAM taking priority over host memory**. Let $H_{\text{PA}} = \text{MEM\_HOST\_LIMIT}$ when `CAP_BOOT_MEM == 1 && MEM_HOST_LIMIT != 0`, or $H_{\text{PA}} = 2^{\text{PA\_BITS}}$ when `CAP_BOOT_MEM == 0 || MEM_HOST_LIMIT == 0` (the implementation MUST report `MEM_HOST_LIMIT <= 2^PA_BITS`). When `CAP_BOOT_MEM == 1`, `MEM_VRAM_BASE`, `MEM_VRAM_SIZE`, `MEM_FW_VRAM_BASE`, `MEM_FW_VRAM_SIZE`, and a non-zero `MEM_HOST_LIMIT` MUST be multiples of 4096 (4 KiB), and a driver MAY fail device attach when any of them is not (§3.2.0; the PCIe `BOOT_DISP` framebuffer extent of §13.3 has no 4 KiB alignment requirement, and the driver rounds it inward if needed when reclaiming it after takeover). When `CAP_BOOT_MEM == 1 && MEM_VRAM_SIZE != 0`, `MEM_VRAM_BASE + MEM_VRAM_SIZE` MUST NOT overflow 64-bit unsigned arithmetic and MUST satisfy $\text{MEM\_VRAM\_BASE} + \text{MEM\_VRAM\_SIZE} \le 2^{\text{PA\_BITS}}$ (and additionally $\le 2^{\max(\text{VA\_BITS}, 32)}$ when `CAP_MMU == 0`, §3.2.0, §11.2); if `MEM_FW_VRAM_SIZE != 0`, `[MEM_FW_VRAM_BASE, MEM_FW_VRAM_BASE + MEM_FW_VRAM_SIZE)` MUST NOT overflow 64 bits and MUST lie within $[\text{MEM\_VRAM\_BASE}, \text{MEM\_VRAM\_BASE} + \text{MEM\_VRAM\_SIZE})$ (`MEM_FW_VRAM_SIZE` MUST be `0` when `MEM_VRAM_SIZE == 0`). For any physical address $a$ (with upper bits $a[63:\text{PA\_BITS}] == 0$ and no 64-bit unsigned overflow across any addressed span $[a, a + \text{size})$):
- If `CAP_BOOT_MEM == 1 && MEM_VRAM_SIZE != 0` and $a \in [\text{MEM\_VRAM\_BASE}, \text{MEM\_VRAM\_BASE} + \text{MEM\_VRAM\_SIZE})$, the access routes to **local VRAM** (even on a non-PCIe SoC where VRAM lies inside $[0, H_{\text{PA}})$).
- Otherwise, if $a \in [0, H_{\text{PA}}) \setminus [\text{MEM\_VRAM\_BASE}, \text{MEM\_VRAM\_BASE} + \text{MEM\_VRAM\_SIZE})$, the access routes to **host bus / IOVA memory** (on a SoC whose VRAM overlaps $[0, H_{\text{PA}})$, this forms up to two disjoint contiguous host subranges $[0, \text{MEM\_VRAM\_BASE})$ and $[\text{MEM\_VRAM\_BASE} + \text{MEM\_VRAM\_SIZE}, H_{\text{PA}})$).
- Addresses within `PA_BITS` that are $\ge H_{\text{PA}}$ and outside local VRAM, or accesses hitting bus errors, are unroutable: they NEVER alias into a valid address by upper-bit truncation, and either raise `GHCI_FAULT_KIND_AXI_ERROR` (Kind 5) (or `GHCI_FAULT_KIND_INVALID_OP` at decode where a command specifies decode-time PA bounds validation) or complete with undefined read data and a discarded write, without hanging the device beyond what the watchdog (`WDT_CYCLES`) reports (upper-bit `[63:PA_BITS]` / `[63:W]` handling for CP packets, shader `.a64`, and in-memory unit descriptors is specified in §11.2). When `CAP_BOOT_MEM == 0`, the system is UMA (`MEM_VRAM_SIZE == 0`) with $H_{\text{PA}} = 2^{\text{PA\_BITS}}$ and no local window.

**VRAM placement and host DMA addresses (normative)**:

Inside the GPU, host memory and VRAM share one `PA_BITS`-wide physical address space, and `MEM_VRAM_BASE` reports where VRAM sits in it. Because the target memory is determined by the address alone (with VRAM taking priority), a host DMA address / IOVA inside the VRAM range would be unreachable. The following rules prevent that:

1. `MEM_VRAM_BASE_LO/HI` reports the position of VRAM in the GPU's physical address space. On a PCIe device it is an implementation-fixed value satisfying rule 2; on a non-PCIe SoC it is the real physical address of the VRAM. No other register is needed.
2. When `MEM_VRAM_SIZE != 0`, the implementation MUST report `MEM_HOST_LIMIT != 0` and MUST place VRAM outside the host range: `MEM_VRAM_BASE >= MEM_HOST_LIMIT` (the VRAM range does not overlap `[0, MEM_HOST_LIMIT)`; in the PCIe binding, violating this rule fails device attach per §3.2.0). The only exception is a non-PCIe SoC whose VRAM lies inside the host physical address map (including when `MEM_HOST_LIMIT == 0`, i.e., $H_{\text{PA}} = 2^{\text{PA\_BITS}}$); there VRAM takes strict routing priority over host memory and host DMA overlap is avoided by the operating-system reservation in rule 3.
3. Driver obligation: when `CAP_BOOT_MEM == 1 && MEM_HOST_LIMIT != 0`, the driver sets the device DMA limit (for example Linux `dma_set_mask`) to `MEM_HOST_LIMIT` (and when `CAP_BOOT_MEM == 0 || MEM_HOST_LIMIT == 0`, to $2^{\text{PA\_BITS}}$) and never passes a host DMA address $\ge H_{\text{PA}}$ to the GPU (the OS DMA allocator does not return memory above the limit; memory beyond it is reached through bounce buffers); when `CAP_MMU == 0`, the driver also keeps all Category-1 unit-addressed host allocations below $2^{\max(\text{VA\_BITS}, 32)}$ (§11.2). On a non-PCIe SoC whose VRAM lies inside $[0, H_{\text{PA}})$, the operating system reserves the VRAM physical range (for example a device-tree `reserved-memory` node with `no-map`) so host DMA allocations never fall inside VRAM and never straddle across VRAM.
4. The host does not read or write VRAM, and no BAR exposes all of VRAM. The only exception is the local window (BAR2, §15.2), sized to cover the boot framebuffer (`MEM_WINDOW_SIZE`, §13.3) so that firmware (GOP) can show the boot screen. An operating-system driver uses the window only for the boot framebuffer takeover (§13.3) and for host panic scanout (§13.2). This keeps the PCI MMIO space used by the BAR independent of the VRAM size.

### 11.4 Coherence with the host's caches

Whether the GPU's accesses to host memory are coherent with the CPU's
caches is a property of the platform, not of the GPU, and the GPU does not
need to know it.

- **The platform reports coherence:** platform firmware/bus attributes indicate whether DMA accesses are cache-coherent; on PCIe, accesses are snooped unless No Snoop is set.
- **The driver** uses the operating system's DMA synchronization around
  the GPU's accesses to host memory (a no-op on a coherent platform; a
  cache clean before the GPU reads, an invalidate before the host reads
  what the GPU wrote), or maps those buffers uncached.
- **The GPU does not opt out of coherence:** on PCIe it does not set No
  Snoop in version 1. On an AXI platform the cache attributes of its
  requests are fixed by the integration (wiring or a vendor register), so
  that they take the platform's coherent path where it has one.

### 11.5 Ordering and the GPU's own caches

- The GPU maintains hardware caches: instruction cache (section 12.1), texture cache
  (section 12.9), data cache (section 12.8), and CP descriptor and PSO prefetch buffers.
- **Host Memory & L2 Bypass / Coherency**:
  On discrete GPU configurations (`MEM_VRAM_SIZE > 0`), accesses to host memory outside `[MEM_VRAM_BASE, MEM_VRAM_BASE + MEM_VRAM_SIZE)` bypass the shared L2 cache (`s_req_nc == 1`), so host writes to persistently mapped host memory (uniforms, staging, vertex/index buffers, query resets) are immediately visible to L2/CP without `INVAL_L2`. L2 is present when `MEM_CACHE_CFG[15:0] != 0`. With `MEM_VRAM_SIZE == 0` and no L2, the discrete row applies. Host-written memory coherence follows:

  | Configuration | L2 behaviour | What the driver does |
  | :-- | :-- | :-- |
  | `MEM_VRAM_SIZE != 0` (discrete, whether `CAP_MMU == 1` or `CAP_MMU == 0`), or `MEM_VRAM_SIZE == 0` with no L2 (`MEM_CACHE_CFG[15:0] == 0`) | Never holds host memory | Nothing for L2. Invalidate `L1D` / `T$` / descriptor / `I$` explicitly, or by `CMD_BIND_SESSION`, before work that reads the data. Draws invalidate `L1D` and `T$` themselves. |
  | `MEM_VRAM_SIZE == 0`, L2 present (`MEM_CACHE_CFG[15:0] != 0`), `CAP_MMU == 1`, page mapped `COHERENT` | Never holds the page; neither does `L1D` | Nothing for `L1D` or L2. `T$` / descriptor / `I$` as above. |
  | `MEM_VRAM_SIZE == 0`, L2 present (`MEM_CACHE_CFG[15:0] != 0`), and either `CAP_MMU == 0` or (`CAP_MMU == 1` and page mapped without `COHERENT`) | May hold the lines | *Before* the host writes: a `HOST_FLUSH` fence that covers the GPU's own writes to those lines. *After* the host writes: `INVAL_L2` before work that reads or writes them. Invalidate `L1D` / `T$` / descriptor / `I$` as above. |

  The host MUST NOT write a 64-byte line that L2 may hold dirty. It first completes a `HOST_FLUSH` fence that covers the GPU's writes to that line.

  **L2 & Unit-Cache Bypass by Access Kind**: Whether an access bypasses L2 is determined strictly by its **access kind** (and, on discrete GPUs, by targeting host memory), not by whether the address is virtual or physical:
  - **Always bypass L2 and unit caches** (in every configuration, regardless of `CAP_MMU`): (1) primary ring fetch (`RING_BASE_LO/HI`); (2) `CMD_WAIT_FENCE` reads; (3) Display Controller scanout and cursor reads (`CMD_FLIP.base`); (4) CP writes of fence values (`CMD_FENCE`), completion records (`CMD_VM_MAP`, `CMD_VM_UNMAP`, `CMD_FAULT_LOG_SETUP` `comp_pa`, display `comp_pa`, `GhciFlipRecord`), fault log records (`CMD_FAULT_LOG_SETUP` `ring_pa`), capability/query/display output buffers (`CMD_QUERY_CAPS`, `CMD_VM_QUERY_PT_MEM`, `CMD_DISP_QUERY_STATE`, `CMD_DISP_QUERY_MODES`, display event ring), and `CMD_WRITE_TIMESTAMP` with `flags[0] == 1`, as well as CP/display reads and writes of `CMD_DISP_SET_MODE` `mode_pa` and `CMD_DISP_I2C_XFER` `buf_pa`; (5) `PROT_TABLE` accesses (`CAP_PROT == 1`); and (6) on discrete configurations (`MEM_VRAM_SIZE != 0`), all accesses to host memory outside `[MEM_VRAM_BASE, MEM_VRAM_BASE + MEM_VRAM_SIZE)`. *(Internal MMU page table memory supplied to `CMD_MMU_ENABLE`/`CMD_SESSION_OPEN`/`CMD_VM_MAP` is owned exclusively by the CP and hardware walker, §11.2, and may use L2.)*
  - **Governed by the table above**: every Category-1 unit-addressed access (§6.0 — translated GPU VAs when `CAP_MMU == 1`, and flat physical addresses in the unit-reachable flat ranges when `CAP_MMU == 0`), including all execution-unit accesses (`VF`, `SU` including `I$`, `TU`, `ROP`, `BLT`), `CMD_WRITE_MEM`, `CMD_WRITE_TIMESTAMP` with `flags[0] == 0`, occlusion queries (`CMD_BEGIN_QUERY`/`CMD_END_QUERY`), and CP reads of secondary command buffers (`CMD_EXECUTE_COMMANDS`), PSOs, render-pass descriptors, descriptor tables, dynamic-state tables, indirect draw/dispatch arguments, and the source of `CMD_LOAD_CONST_BUFFER` (see §7.3 for per-packet retirement ordering of query, timestamp, and `CMD_WRITE_MEM` writes). On discrete configurations (`MEM_VRAM_SIZE != 0`), these Category-1 accesses bypass L2 when targeting host memory and use L2 (when present) when targeting local VRAM.

  **Coherence Between L2-Bypassing and L2-Cached Accesses**: An access that bypasses L2 (items (1)–(5) above) does **not** look up, update, or invalidate any L2 cache line:
  - **Bypassing writes** (item (4): `CMD_FENCE`, completion/fault/display/caps writes, `CMD_WRITE_TIMESTAMP` with `flags[0] == 1`) behave with respect to L2 identically to host CPU writes: when targeting memory that L2 may hold (local VRAM when `MEM_CACHE_CFG[15:0] != 0`, or host memory when `MEM_VRAM_SIZE == 0`, `MEM_CACHE_CFG[15:0] != 0`, and either `CAP_MMU == 0` or mapped without `COHERENT`), the driver MUST flush L2 (`FLUSH_L2` or `CMD_FENCE` with `HOST_FLUSH == 1`, noting that `CMD_FENCE(HOST_FLUSH == 1)` flushes L2 before its own write) *before* issuing a bypassing write to a 64-byte line that L2 may hold dirty, and MUST issue `INVAL_L2` (plus unit-cache invalidations as needed) *after* the bypassing write and before any Category-1 L2-cached access, read or write, to that line. L2 allocates a line only on a Category-1 L2-cached access (or, when `CAP_MMU == 1`, an internal CP/walker access to page-table memory owned exclusively by the CP per §11.2); there is no speculative prefetch into L2 and bypassing accesses never allocate in L2. A driver that keeps the targets of bypassing writes (fence values, completion and fault records, `flags[0] == 1` timestamps) in 64-byte lines that no Category-1 access touches therefore needs neither `FLUSH_L2` nor `INVAL_L2` for them. On discrete host memory, UMA without L2, or UMA `COHERENT` pages, L2 never holds the line, so neither `FLUSH_L2` nor `INVAL_L2` is needed.
  - **Bypassing reads** (`CMD_WAIT_FENCE`, Display Controller scanout and cursor reads, primary ring fetch, `mode_pa`, `buf_pa`) do not look up L2: data written through L2 (for example by shaders, ROP, BLT, `CMD_WRITE_MEM`, `CMD_END_QUERY`, or `CMD_WRITE_TIMESTAMP` with `flags[0] == 0`) MUST first be written back to memory by `FLUSH_L2` or by a completed `CMD_FENCE` with `HOST_FLUSH == 1`.
  *(Erratum for ATG1: `atg_mc.v` drives `l2_req_nc` solely from `g_host`, so on discrete builds with L2, CP and Display Controller accesses to local VRAM pass through L2 rather than bypassing it, whereas host accesses bypass L2 for every client. On a GHCI 1.0 device (`GHCI_VERSION[15:0] == 0`), the driver MUST NOT issue `INVAL_L2` (§16.1 rule 1; ATG1's `ghci_cmd.c` rejects `CMD_BARRIER flags[7]` with `INVALID_OP`). None is needed there: CP and Display Controller accesses to local VRAM pass through L2, and host memory is never held in L2. `FLUSH_L2` and `HOST_FLUSH == 1` are allowed and harmless. As noted in §11.2, ATG1 with `MEM_VRAM_SIZE == 0` and an L2 is not covered by these rules.)*
- **Shader Store Visibility Between Draws & Dispatches**:
  The SU L1 data cache (`L1D`) is write-through, and global stores (`sb`, `sh`, `sw`, `sd.64`) wait for their memory response before retiring, so all stores made by a draw or dispatch are visible at the L2 point of coherence when that command completes. `CMD_DRAW*` invalidates `L1D` and `T$` at draw start, whereas `CMD_DISPATCH*` does not invalidate `L1D` automatically; therefore, when a dispatch reads data written by a prior draw/dispatch through `L1D`, the driver issues `CMD_BARRIER`/`CMD_BARRIER2` with `INVAL_L1_DATA` (both are legal inside a render pass for self-dependencies).
- **Explicit Cache Maintenance via `CMD_BARRIER` (`0x31`) / `CMD_BARRIER2` (`0x38`)**:
  In GHCI 1.0/1.1, cache invalidation is explicit and software-controlled via `CMD_BARRIER` (opcode `0x31`) or, when `EXT_CAP_FEATURE2[1]` (`CAP_SYNC2 == 1`), `CMD_BARRIER2` (opcode `0x38`, explicit `cache_flags[6:0]` and `cache_flags[8]` `INVAL_L2`, or `AUTO_CACHE_OPS` `cache_flags[7] == 1`, §7.3):
  - When the host driver updates shader machine code in memory, it must issue `CMD_BARRIER` / `CMD_BARRIER2` with explicit `INVAL_ICACHE` (`flags[1] = 1`; never auto-derived by `AUTO_CACHE_OPS`).
  - When image data or textures are modified by CPU or DMA, the driver issues `CMD_BARRIER` / `CMD_BARRIER2` with `INVAL_TEX` (`flags[2] = 1`, or `AUTO_CACHE_OPS` with `SHADER_SAMPLED_READ`).
  - When buffer data is written by compute shaders and subsequently read by vertex fetch or host, the driver issues `CMD_BARRIER` / `CMD_BARRIER2` with `FLUSH_L1_DATA` (`flags[3] = 1`) and `INVAL_L1_DATA` (`flags[4] = 1`, or `AUTO_CACHE_OPS`).
  - When descriptor tables or PSOs are updated, the driver issues `CMD_BARRIER` / `CMD_BARRIER2` with `INVAL_DESCRIPTOR` (`flags[5] = 1`, or `AUTO_CACHE_OPS` with `DESCRIPTOR_READ`).
  - When full synchronization with host memory is required, the driver issues `CMD_BARRIER` / `CMD_BARRIER2` with `FLUSH_L2` (`flags[6] = 1`, or `AUTO_CACHE_OPS` with `HOST_READ` / `HOST` stage).
  - The CP automatically invalidates its PSO prefetch register staging whenever `CMD_BIND_PIPELINE` executes.
- A fence is complete (section 9.1): when `HOST_FLUSH == 0`, before the fence write, every earlier write of the GPU has completed and is visible to GPU agents at the L2 point of coherence. When `HOST_FLUSH == 1`, every earlier write of the GPU, through its own caches, has reached host/system memory and been acknowledged; the fence write, and an interrupt message that follows it, are not reordered ahead of those writes (on PCIe: no Relaxed Ordering on the fence write and the interrupt message).

### 11.5.1 Cache Hierarchy Configuration Reporting

Cache hierarchy parameters are reported to the host via `CMD_QUERY_CAPS` Word 12 (`MEM_CACHE_CFG`):
- `[15:0]`: Shared L2 cache capacity in KiB (0 = no L2 / bypass)
- `[23:16]`: L2 cache associativity ways
- `[27:24]`: Texture L1 cache capacity in KiB
- `[31:28]`: Vertex attribute line buffer count

Cache maintenance (invalidation and flushing of instruction, texture, data, descriptor, and L2 caches) is governed explicitly by `CMD_BARRIER` (`0x31`) and optional `CMD_BARRIER2` (`0x38`, `CAP_SYNC2`) (§11.5). Exact cache capacities depend on the hardware configuration.

### 11.6 Session Protection & Virtual Memory Isolation

Under GHCI 1.x, each configuration has exactly one memory-isolation mechanism, and the driver programs it with the same commands (`CMD_SESSION_OPEN`, `CMD_VM_MAP`, `CMD_VM_UNMAP`, `CMD_SESSION_CLOSE`) in every configuration:

| Configuration | Isolation mechanism | Client sessions |
| --- | --- | --- |
| `CAP_MMU == 1` (then `CAP_PROT == 0`) | Per-session page tables (§11.2) | Up to `MAX_SESSIONS` |
| `CAP_MMU == 0`, `CAP_PROT == 1` (`MEM_VRAM_SIZE == 0` only) | CP-owned physical-range protection table (`PROT`, `0x1D0..0x1DF`) | Up to `MAX_SESSIONS` |
| `CAP_MMU == 0`, `CAP_PROT == 0` | None | None (Session 0 only; `MAX_SESSIONS == 0`) |

Session IDs are 16 bits: `0x0000` (`GHCI_SESSION_KERNEL`) is Session 0, created by `CMD_MMU_ENABLE` (`CAP_MMU == 1`) or present from reset (`CAP_MMU == 0`); `0x0001..0xFFFE` are client sessions, whose numbers are names chosen by the driver; `0xFFFF` (`GHCI_SESSION_ALL`) addresses all sessions in `CMD_VM_MAP` / `CMD_VM_UNMAP` only. The CP maps each open session number to an internal slot (page table, `PROT` slot, fault tag); slot numbers are never visible to the host.

**Operation Under Capability Variations**:
- **No Isolation (`CAP_MMU == 0`, `CAP_PROT == 0`)**:
  - The GPU lacks an MMU and a protection table. All addresses are flat physical, and `Session 0` is the only execution context.
  - Permitted on UMA (`MEM_VRAM_SIZE == 0`) and discrete (`MEM_VRAM_SIZE != 0`) configurations. On a discrete configuration units address local VRAM directly at `MEM_VRAM_BASE + offset` (§11.2), and the lack of isolation covers VRAM as well as host memory.
  - GPU hardware performs no memory isolation; validating client command streams and placing validated secondary command buffers in kernel-only writable memory is the host driver's responsibility.
  - `CMD_VM_MAP` / `CMD_VM_UNMAP` accept only the all-session no-op form (§7.3). `CMD_SESSION_OPEN`, `CMD_SESSION_CLOSE`, `CMD_FAULT_LOG_SETUP`, `CMD_VM_QUERY_PT_MEM`, and `CMD_MMU_ENABLE` raise `GHCI_FAULT_KIND_KICK_ABSENT` (Kind 2) (no client session and no session fault exists). `CMD_BIND_SESSION` accepts `session_id == 0x0000` only (other values raise `INVALID_OP`).
  - Primary-ring `CMD_EXECUTE_COMMANDS` is supported when `CAP_SECONDARY_RING == 1` (with physical addresses in the unit-reachable flat ranges (§11.2) and identical nesting, privilege, length, and alignment rules as with the MMU).
  - All faults (including faults inside secondary buffers, where CP discards the remainder of the secondary buffer) are whole-device faults asserting `STATUS.FAULTED`.
- **Per-Session Virtual Memory (`CAP_MMU == 1`)**:
  - **Every session ALWAYS has its own private page table hierarchy**: Session 0 is initialized via `CMD_MMU_ENABLE`, and each client session is initialized from the driver-supplied `init_pt_pa`/`init_pt_bytes` via `CMD_SESSION_OPEN` (and freed on `CMD_SESSION_CLOSE` or `CTRL.RESET`).
  - Mappings made with `session_id == 0xFFFF` are visible at the same `gpu_va` in every session, including sessions opened later.
  - Every client session fault is isolated to that session (`STATUS.FAULTED` is NOT set).
- **Physical-Range Protection (`CAP_MMU == 0`, `CAP_PROT == 1`, UMA-only)**:
  - Permitted only on UMA configurations (`MEM_VRAM_SIZE == 0`), because the `PROT` table covers host memory only. A discrete configuration that needs session isolation MUST implement the MMU (`CAP_MMU == 1`). Addresses are flat physical (`gpu_va == phys`). Each 4 KiB granule of the aperture has an owner recorded by the CP in the `PROT` table; client sessions reach only the ranges they own, ranges granted to them, and `PUBLIC` ranges (read only).
  - Client sessions can be opened only while `PROT_TABLE_LO.ENABLE == 1` (otherwise `CMD_SESSION_OPEN` raises `INVALID_OP`, so no session appears to exist without protection).
  - Every client session fault is isolated to that session (`STATUS.FAULTED` is NOT set).
- **On-Chip State & Cache Isolation**: Isolation between sessions covers all on-chip state and caches (`I$`, `T$`, `L1D`, VF line buffers, CP descriptor and PSO prefetch buffers, L2, constant bank, and LDS): `CMD_BIND_SESSION` drains all units (including `ASYNC` copies), invalidates unit caches (`I$`, `L1D`, `T$`, CP descriptor and PSO prefetch buffers), and clears the constant bank (§8.4) to `0`; L2 is physically tagged (`PA`-tagged) and TLBs are session-tagged; and LDS contents (§12.8) written under one session are never readable by another session's work. The driver does not need to issue `CMD_BARRIER` on `CMD_BIND_SESSION` for cross-session cache isolation. Shader register values written under one session are never readable by another client session's work (how this is guaranteed is implementation-defined).

- **Protected Memory Unidirectional Isolation (`CAP_PROTECTED_MEMORY == 1`, GHCI 1.1)**:
  - Requires `CAP_MMU == 1 || CAP_PROT == 1`. A client session opened with `CMD_SESSION_OPEN.flags[0]` (`GHCI_SESSION_FLAG_PROTECTED == 1`) is a **protected session**; Session 0 (`0x0000`) and sessions opened with `flags[0] == 0` are **non-protected**.
  - Pages/ranges mapped with `CMD_VM_MAP.flags[5]` (`GHCI_VM_FLAG_PROTECTED == 1`) carry the hardware `PROTECTED` attribute:
    - Under `CAP_MMU == 1`: stored in the session's PTE AND tracked per physical page/carveout in the memory controller's PA-level protected-page table/range so non-protected sessions, Session 0, and `DC` scanout identify protected physical pages independently of page tables. On discrete configurations (`MEM_VRAM_SIZE != 0`), `PROTECTED` mappings MUST reside in device-local VRAM (`[MEM_VRAM_BASE, MEM_VRAM_BASE + MEM_VRAM_SIZE)` outside `MEM_FW_VRAM`); host-visible/PCIe ranges are rejected with `GHCI_FAULT_KIND_INVALID_OP`. Mapping a PA already marked `PROTECTED` with `flags[5] == 0` (or mapping a PA already mapped non-protected with `flags[5] == 1`) is a state-dependent mismatch: CP leaves mappings unchanged and writes `GhciVmMapComp.status = 5 (PROTECTED_MISMATCH)` without faulting (§7.3; *erratum: `fw/atg3` Stage 1 raises `INVALID_OP`*). A physical page's PA-level `PROTECTED` status is cleared only on `CMD_VM_UNMAP`, `CMD_SESSION_CLOSE`, or `CTRL.RESET` after draining in-flight work and scrubbing/zeroing the physical page before non-protected reuse.
    - Under `CAP_MMU == 0, CAP_PROT == 1` (UMA): tracked via the `PROT` session slot (`session.protected == 1` implies all granules owned by that slot are protected; taking ownership of an unowned range under a protected session requires `flags[5] == 1`, else `GHCI_FAULT_KIND_INVALID_OP`, while a non-protected session requesting `READ` access to a protected slot's granules leaves mappings unchanged and writes `GhciVmMapComp.status = 5 (PROTECTED_MISMATCH)` without faulting).
  - **Non-Protected Accesses to `PROTECTED` Pages Fault**: Any GPU unit access (including Session 0 — which bypasses `PROT` ownership for non-protected granules only, never for `PROTECTED` granules — and any non-protected client session) targeting a `PROTECTED` physical page/granule or PTE is refused and raises `GHCI_FAULT_KIND_PERM_FAULT` (`CAP_MMU == 1`) or `GHCI_FAULT_KIND_PROT_FAULT` (`CAP_PROT == 1`). Display scanout (`CMD_FLIP`) targeting a `PROTECTED` physical page when `CAP_DISP_PROTECTED == 0` is cancelled (`GhciFlipRecord.value[31] = 1`), emits one `GHCI_DISP_ERR_PROTECTED_SCANOUT` (`5`) event, and leaves the previous image on screen per §13.2 (never a CP fault).
  - **Protected Sessions Cannot Write/Copy to Unprotected or Host-Visible Pages**: Under a protected session (`session.protected == 1`), any store (`sw`, `sh`, `sb`, `sd.64`, `sw.x`, GS `geom_spill_va` writes), atomic (`atom`, `atom64`), ROP attachment/resolve/clear/query write (`CMD_BEGIN_RENDER_PASS`, `CMD_END_QUERY`), `BLT` destination write (`CMD_COPY_BUFFER`, `CMD_COPY_IMAGE`, `CMD_BLIT`, `CMD_FILL_BUFFER`, `CMD_RESOLVE_IMAGE`, `CMD_COPY_BUFFER_TO_IMAGE`, `CMD_COPY_IMAGE_TO_BUFFER`), `CMD_WRITE_MEM`, or `CMD_WRITE_TIMESTAMP` targeting an **unprotected** (`PROTECTED == 0`) page—or (on discrete GPUs with `MEM_VRAM_SIZE != 0`) any **host-visible** PCIe/system page—is refused and raises `GHCI_FAULT_KIND_PERM_FAULT` (`CAP_MMU == 1`) or `GHCI_FAULT_KIND_PROT_FAULT` (`CAP_PROT == 1`). Protected sessions MAY read unprotected pages (unidirectional isolation).
  - **On-Chip Scrubbing**: Register, cache, and LDS contents of a protected session are scrubbed before any non-protected session executes.

**`VM_MAP` / `VM_UNMAP` / `SESSION_OPEN` Edge Cases & Fault Semantics**:
- **Completion-Record-Only Execution Errors (`CMD_VM_MAP` / `CMD_VM_UNMAP`)**:
  - **Collision (`CMD_VM_MAP`)**: If the target range overlaps an existing mapping (`CAP_MMU == 1`) or conflicts with another session's ownership (`CAP_PROT == 1`, §7.3), CP leaves mappings unchanged and writes `GhciVmMapComp.status = 2 (COLLISION)` without faulting the ring or session (for both Session 0 and client sessions).
  - **Target Session Not Open (`CMD_VM_MAP` / `CMD_VM_UNMAP`)**: If the target session is not open or has faulted, CP leaves mappings unchanged and writes `status = 3 (INVALID_SESSION)` in `GhciVmMapComp` (or `status = 2 (INVALID_SESSION)` in `GhciVmUnmapComp`) without faulting the ring or session.
  - **Protected Mismatch (`CMD_VM_MAP`)**: Mapping a PA already marked `PROTECTED` with `flags[5] == 0`, mapping a PA already mapped non-protected with `flags[5] == 1`, or requesting a `CAP_PROT` read grant from a non-protected session onto a `PROTECTED` range leaves mappings unchanged and writes `GhciVmMapComp.status = 5 (PROTECTED_MISMATCH)` without faulting the ring or session (§7.3).
  - **Insufficient Page Table / Completion Buffer / Grants (`NEED_PT_MEM` / `NEED_BUF` / `NO_GRANT`)**: Reported solely via `GhciVmMapComp.status = 1` or `4`, or `GhciVmUnmapComp.status = 1`, without modifying mappings or faulting (§7.3, §11.2).
- **Administrative Faults (`CMD_SESSION_OPEN`)**:
  - **Duplicate `CMD_SESSION_OPEN`**: Issuing `CMD_SESSION_OPEN` on a session number that is already open (including a faulted session not yet closed) raises `GHCI_FAULT_KIND_INVALID_OP` (Kind 1, syndrome `0x0020`), charged to Session 0 (fatal, asserts `STATUS.FAULTED`).
  - **Session Limit**: Opening a client session while `MAX_SESSIONS` client sessions are open (faulted sessions not yet closed included) raises `GHCI_FAULT_KIND_INVALID_OP`.
  - **Reserved Numbers**: `CMD_SESSION_OPEN` with `0x0000` or `0xFFFF`, `CMD_SESSION_CLOSE` with `0x0000` or `0xFFFF`, and `CMD_BIND_SESSION` with `0xFFFF` raise `GHCI_FAULT_KIND_INVALID_OP`.
  - **Partial `UNMAP`**: `CMD_VM_UNMAP` supports unmapping arbitrary subsets of previously mapped pages with 4 KiB page granularity.
  - **Unmap of Unmapped Range**: Issuing `CMD_VM_UNMAP` on an unmapped range in an open session succeeds with `status = 0 (OK)` and `freed_count = 0`.
  - **Session 0 Faults**: Faults occurring during Session 0's own execution (e.g. Session 0 unmapped access) transition the device to `STATUS.FAULTED`. Faults in client sessions (`0x0001..0xFFFE`) NEVER assert `STATUS.FAULTED`.
- Work submitted for a client session $i$ can address only memory explicitly made reachable for session $i$ via `CMD_VM_MAP` (mapped into its page table, owned by it, granted to it, mapped for all sessions, or `PUBLIC`).
- With `CAP_MMU == 1`, hardware MMU checks ensure that any unmapped access traps as `kind 9 PAGE_FAULT`, and VM page protection flag (`GHCI_VM_FLAG_READ`/`WRITE`/`EXEC`) violation traps as `kind 10 GHCI_FAULT_KIND_PERM_FAULT` (read vs write indicated by `FAULT_INFO[20]`). With `CAP_PROT == 1`, an access by a client session to memory it may not access (or a write to memory it may only read) traps as `kind 6 GHCI_FAULT_KIND_PROT_FAULT`. In both cases the offending session is isolated and whole-device operation is preserved.

#### Optional Physical-Range Protection Table (`PROT`, `0x1D0..0x1DF`)

When `CAP_PROT == 1` (`BOOT_CAPS[2]` and `DEVICE_CAPS[24]`, permitted only when `CAP_MMU == 0` and `MEM_VRAM_SIZE == 0`), the GPU implements a physical-range protection table checked at the memory controller. The table contents are written **only by the CP**, as a result of `CMD_VM_MAP`, `CMD_VM_UNMAP`, and `CMD_SESSION_CLOSE`:

- **Control-Path Registers (`0x1D0..0x1DF`, present when `CAP_PROT == 1`)**:
  - `0x1D0` `PROT_CAPS` (RO, mirrors `CMD_QUERY_CAPS` Word 13):
    - `[7:0]` `PROT_SLOTS`: Hardware protection slot count (`0` when `CAP_PROT == 0`; `PROT_SLOTS <= 64`). `MAX_SESSIONS` is at most `PROT_SLOTS - 1` (slot `0` is Session 0).
    - `[15:8]` `GRANULE_LOG2`: Protection granule size as $\log_2(\text{bytes})$ (typically `12` for `4 KiB` granules).
    - `[31:16]` `GRANTS`: Number of hardware grant CAM entries used for `READ`-only cross-session sharing (§7.3; `0` if unused).
  - `0x1D4` `PROT_TABLE_BYTES` (RO): Required size in bytes of the protection table (1 byte per granule of the GPU-accessible physical aperture, rounded up to 4 KiB).
  - `0x1D8` `PROT_TABLE_LO` (RW): `[0]` `ENABLE` (`1` = protection table active; `0` = disabled and table address ignored), `[11:1]` reserved `0`, `[31:12]` 4 KiB-aligned GPU physical address `[31:12]`.
  - `0x1DC` `PROT_TABLE_HI` (RW): Protection table GPU physical address `[63:32]`.
  - **Programming Constraint**: `PROT_TABLE_LO` and `PROT_TABLE_HI` are writable **only in `IDLE` while no client session is open**; writes while running or with any open client session raise `GHCI_FAULT_KIND_LOCKED_REG` (Kind 7). While `ENABLE == 1`, any non-CP unit write targeting `[PROT_TABLE, PROT_TABLE + PROT_TABLE_BYTES)` is refused with `GHCI_FAULT_KIND_PROT_FAULT` (Kind 6).
- **Driver Setup**: The driver allocates `PROT_TABLE_BYTES` of host memory (4 KiB aligned, below `MEM_HOST_LIMIT` when `CAP_BOOT_MEM == 1 && MEM_HOST_LIMIT != 0`, else below $2^{\text{PA\_BITS}}$), fills it with zero (every granule kernel-only), writes `PROT_TABLE_HI` first and then `PROT_TABLE_LO` with `ENABLE = 1` (`ENABLE` takes effect on the `PROT_TABLE_LO` write). While `ENABLE == 1` the host never writes the table. On `CTRL.RESET` the CP clears `PROT_TABLE_LO.ENABLE` (keeping the address) and forgets all client ownership and grants; before re-opening client sessions the driver re-zeros the table and writes `PROT_TABLE_HI` then `PROT_TABLE_LO` with `ENABLE = 1` (§5).
- **Protection Table Entry Format (1 Byte per 4 KiB Granule)** (written by the CP; described for completeness):
  Each byte in the table corresponds to one `2^GRANULE_LOG2` (4 KiB) granule in the aperture:
  - `[5:0]` (`owner_slot`): Owning protection slot (`0` = no client owner: kernel-only unless `PUBLIC`; `1..63` = the internal slot of the owning client session).
  - `[6]` (`RO`): `1` = owning slot has read-only access (writes by the owning slot are refused with `GHCI_FAULT_KIND_PROT_FAULT`); `0` = owning slot has read/write access.
  - `[7]` (`PUBLIC`): `1` = read allowed by every session (writes still require `owner_slot == slot && RO == 0`, i.e. only Session 0 for a range mapped for all sessions); `0` = non-public.
- **Slots**: Slot `0` is Session 0 (kernel context; accesses under slot `0` bypass `PROT_TABLE` ownership checks for non-protected granules, but are still refused with `GHCI_FAULT_KIND_PROT_FAULT` if targeting a `PROTECTED` granule when `CAP_PROTECTED_MEMORY == 1`). `CMD_SESSION_OPEN` binds each client session to a free internal slot `1..PROT_SLOTS-1`; `CMD_SESSION_CLOSE` and a session's ownership removal return its granules to slot `0`. All memory accesses (including `CMD_WRITE_MEM` and secondary buffers) executed under a client session are checked against the table.
- **Ownership Updates**: A `CMD_VM_MAP` / `CMD_VM_UNMAP` that removes or reduces a session's access takes effect only after that session's earlier work has finished (CP drains it and invalidates the memory controller's copy of the affected entries); work submitted after the command retires sees the new table.

**Session Lifecycle (`CAP_MMU == 1` or `CAP_PROT == 1`)**:
1. **Session 0**: With `CAP_MMU == 1`, `CMD_MMU_ENABLE` (0x18) enables the MMU and creates Session 0 using Session 0's `init_pt_pa`. With `CAP_MMU == 0`, Session 0 exists from reset; with `CAP_PROT == 1`, the driver first sets up the `PROT` table (above).
2. **`CMD_SESSION_OPEN` (0x12)**: Opens a client session (`0x0001..0xFFFE`, at most `MAX_SESSIONS` at once). With `CAP_MMU == 1`, it initializes the session's own page table from `init_pt_pa` / `init_pt_bytes` (constant from reset; any existing all-session `0xFFFF` mappings are realized without growing `init_pt_bytes`); with `CAP_PROT == 1`, it binds a free internal `PROT` slot. The session then counts in `SESSION_ACTIVE`.
3. **`CMD_VM_MAP` (0x10)**: With `CAP_MMU == 1`, maps physical/IOVA pages into the session's private virtual address space (or all sessions' with `0xFFFF`), consuming intermediate PT pages from `pt_mem_pa` if needed. With `CAP_PROT == 1`, makes the session the owner of the physical range (or grants it read access, or makes the range `PUBLIC` with `0xFFFF`).
4. **Sharing Memory Between Sessions**:
   - With `CAP_MMU == 1`, the driver issues `CMD_VM_MAP` with the **same physical/IOVA backing address (`phys`)** into both sessions (or once with `0xFFFF`); read/write permissions are controlled per session via `GHCI_VM_FLAG_READ` and `GHCI_VM_FLAG_WRITE`.
   - With `CAP_PROT == 1`, one session owns the range; another session obtains read access by a `READ`-only `CMD_VM_MAP` of the same range, which consumes a grant (`NO_GRANT` when none is free); a range every session may read is mapped `READ`-only with `0xFFFF` (`PUBLIC`). Writable sharing between two client sessions is not expressible (`COLLISION`).
5. **`CMD_SESSION_CLOSE(session_id)` (0x13)**:
   - Drains in-flight work for `session_id`, invalidates all TLB entries for the session (`CAP_MMU == 1`) or returns all of its granules and grants to slot `0` (`CAP_PROT == 1`), releases its internal slot, and removes it from `SESSION_ACTIVE`.
   - After a subsequent `CMD_FENCE` completes, the driver reclaims all initial and remaining intermediate page table memory held for that session (`CAP_MMU == 1`).
   - **Benign No-op on Sessions Not Open**: Submitting `CMD_SESSION_CLOSE` on an already-closed or never-opened client session number is a safe no-op that succeeds without fault.
6. **`CMD_BIND_SESSION(session_id)` (0x14)**:
   - Binds active session context (`0x0000..0xFFFE`) for all subsequent draw, compute, transfer, and `CMD_WRITE_MEM` commands in the ring.

12. The standard shader ISA (GSI1)
----------------------------------

### 12.1 Overview

- GHCI defines one standard shader ISA, **GSI1** (FourCC "GSI1",
  `0x47534931`, version 1). Every GHCI GPU with a shader unit accepts GSI1
  programs: it runs them natively, or its command processor translates
  them to the GPU's native ISA, invisibly to the driver.
- A native ISA is optional and vendor-specific; `NATIVE_ISA_ID` is queried via `CMD_QUERY_CAPS` Word 6 (reports `"GSI1"` for Lumiere).
- GSI1 is an ISA of its own. The low 32 bits of each instruction follow
  the field layout of the RISC-V 32-bit instruction formats, and the
  instructions it shares with RISC-V keep their major opcodes,
  funct3/funct7 values and mnemonics (The RISC-V Instruction Set Manual,
  Volume I: Unprivileged ISA, version 20240411: RV32I, "M", "F", "Zfa",
  "Zbb"). It does not claim RISC-V compatibility.
- Optional capabilities and ISA execution features are reported through `CMD_QUERY_CAPS`:
  - `CMD_QUERY_CAPS` Word 2 (`GHCI_CAP_WORD_DEVICE_CAPS`): `bit 6` packed fp16/int16 arithmetic (`GHCI_CAP_FP16`), `bit 7` native GSI1 core (`GHCI_CAP_GSI1`), `bits [15:8]` physical lanes per SU (`PHYS_LANES`), `bits [23:16]` number of Shader Units (`NUM_SU`), `bit 24` memory protection (`CAP_PROT`), `bit 25` float texture filter (`CAP_TEX_FFILT`), `bit 26` ROP packer (`CAP_ROP_PACK`), `bit 27` reserved (`0`), `bit 28` mesh shaders, `bit 31` multisampling (`CAP_MSAA`).
  - `CMD_QUERY_CAPS` Word 3 (`GHCI_CAP_WORD_EXT_CAP_FEATURE`): Rendering capabilities, address widths, `[19:16] MAX_MRT`, `[27:20] CAP_LDS_SIZE_KB`, `[28] CAP_FP16`, `[29] CAP_SUBGROUP`.
  - `CMD_QUERY_CAPS` Word 5 (`GHCI_CAP_WORD_RESIDENT_WARPS`): `[15:0]` Maximum resident warp capacity across all Shader Units (`[23:16]` register count per thread).
- **Architectural Capability Mapping for GSI1 Core**:
  Instruction subsets are governed by host-visible registers:
  - **Subgroup Basic (`VK_SUBGROUP_FEATURE_BASIC_BIT`, mandatory in GHCI 1.1)**: Whenever `NUM_SU > 0`, every GHCI 1.1 implementation MUST guarantee fixed 32-lane SIMT warp execution, operand `102` (`lane`, `0..31`), `exec.*` lane-mask control, `fence` subgroup memory barriers, and core quad operations (`qd*`).
  - **Extended Subgroup operations (`shfl`, `vote`, `ballot`)**: governed by `EXT_CAP_FEATURE[29]` (`CAP_SUBGROUP`). When `CAP_SUBGROUP == 0`, `SUBGROUP_BASIC` (and core `qd*`) remain guaranteed, while executing `shfl`, `vote.*`, or `ballot` raises `GHCI_FAULT_KIND_INVALID_OP`.
  - Packed FP16 arithmetic (custom-2): governed by `DEVICE_CAPS[6]` / `EXT_CAP_FEATURE[28]` (`CAP_FP16`).
  - Texture view / `.3` coordinate forms follow `EXT_CAP_FMT0` (`CMD_QUERY_CAPS` Word 4): 1D/2D array `.3` sampling requires `EXT_CAP_FMT0[19]` (`CAP_TEX_ARRAY == 1`), 3D `.3` sampling requires `EXT_CAP_FMT0[20]` (`CAP_TEX_3D == 1`), and cubemap `.3` sampling requires `EXT_CAP_FMT0[21]` (`CAP_TEX_CUBE == 1`). Depth compare `.c` and gather `texg` are standard TU operations (`NUM_SU > 0`, `GHCI_CAP_GSI1 == 1`). `DEVICE_CAPS[25]` (`CAP_TEX_FFILT`) indicates whether floating-point linear filtering is supported in hardware; when `CAP_TEX_FFILT == 0`, UNORM8 bilinear filtering is performed (if `CAP_TU_BILINEAR == 1`), while FP16/FP32 textures fall back to nearest point-sampling.
  - Multisampling queries (`texsz.s`): governed by `DEVICE_CAPS[31]` (`CAP_MSAA`).
  - ROP format packing: governed by `DEVICE_CAPS[26]` (`CAP_ROP_PACK`).
  - Special operand `126` is `view_idx` (`ViewIndex`, §8.4, §12.3); operand `127` is reserved (reads `0`).
- Reference implementation: `mk/gsi1asm.py` (the assembler and the
  decode table), `mk/gsi1dis.py` (the disassembler), together with the
  reference execution model (`gsi1model`) and arithmetic model
  (`gsi1fp`).

### 12.2 Execution model

- A **warp** is 32 lanes; the subgroup width is 32 on every
  implementation. An implementation may execute a warp in groups of
  physical lanes; results do not depend on that.
- Each lane has general registers r0-r62 of 32 bits. A program declares
  how many it uses via `used_regs` in PSO dw13 (1..63, allocating `r0..r(used_regs-1)`). r0 is an ordinary register.
- Warp state: **PC** (an instruction index), **EXEC** (a 32-bit lane mask
  that the program manages with `exec.*`), and **KILLED** (sticky per lane,
  for fragment discard).
- Lanes outside EXEC neither write registers nor have side effects
  (except `exec.save`, `vote` and `ballot`, which write every lane). Killed
  lanes and fragment helper lanes have no side effects (`sb`, `sh`, `sw`, `sd.64`, `atom`,
  `atom64`, `atoms`, `atoms64`, `stsb`, `stsh`, `sts`, `exp`, including `.a64` forms), except `sw.x`, the store to the warp's scratch memory
  (section 12.8), which every lane in EXEC makes.
- Branches are per warp; the hardware does not reconverge. The compiler
  manages divergence with EXEC. A warp runs until `end`, also when EXEC is
  empty or every lane is killed.
- **Register contents at entry**: only the registers that section 12.10.3
  lists hold defined values when a warp starts. Any other register holds an
  undefined value, which may be one that an earlier warp of the same
  session left. When `CAP_MMU == 1` or `CAP_PROT == 1`, registers, shared
  memory, the constant bank and the post-transform buffer never show the
  values of another session. A device with neither bit does not isolate
  sessions, in memory or here.
- **`kill`** sets KILLED and leaves EXEC as it is. `vote`, `ballot` and
  `shfl` look at EXEC only, so a killed lane still takes part in them. A
  compiler that ends an invocation (rather than demoting it to a helper)
  also removes the lane from EXEC. `kill` does not take back what the lane
  did before: a value that `exp` wrote stays, and the lane still reaches
  the render output with it. A compiler puts every `exp` of a fragment
  program after the last `kill`.
- Instructions issue in order per warp. Results of long instructions
  (memory, texture, transcendental, divide) may return out of order; the
  hardware keeps register dependences, so a program never waits for a
  value explicitly. `wait cm, ct, cx` waits until at most cm stores and
  atomics, ct texture instructions and cx transcendental and divide
  instructions of the warp are outstanding; `end` waits for all.
- **Compute Workgroup Partitioning & Special Operands**:
  A compute workgroup with $N = \text{local\_size\_x} \times \text{local\_size\_y} \times \text{local\_size\_z}$ invocations ($1 \le N \le \min(256, 32 \times \lfloor \text{RESIDENT\_WARPS} / \text{NUM\_SU} \rfloor)$, arbitrary $N$ with no multiple-of-32 padding required) runs as $\lceil N / 32 \rceil$ warps on a single Shader Unit. Warp $k$ ($0 \le k < \lceil N / 32 \rceil$) holds invocations with $\text{lidn} = 32k \dots \min(32k + 31, N - 1)$; invocation $i$ runs in lane $i \bmod 32$ of warp $\lfloor i / 32 \rfloor$, with $\text{lidx} = \text{lidn} \bmod X$, $\text{lidy} = \lfloor \text{lidn} / X \rfloor \bmod Y$, and $\text{lidz} = \lfloor \text{lidn} / (X \times Y) \rfloor$. Operand `mask` (`119`) and the initial `EXEC` have `0xFFFFFFFF` for full warps and `(1 << (N % 32)) - 1` for the final partial warp (only existing invocations are set). All warps of a workgroup are resident together on the same SU (required by `bar`).
- **Fragment Warp Entry, `EXEC` & `kill`**:
  At fragment warp entry, initial `EXEC` has all 4 lanes of every non-empty 2x2 quad set (`1` for both covered and helper lanes, `0` for unused quads); operand `mask` (`119`) holds the per-lane pixel coverage mask (`1` for covered lanes, `0` for helper lanes and unused quads); and `r6` holds the per-lane 4-bit MSAA sample coverage mask after sample-mask testing (`0` in helper lanes). `exec.set` and `exec.or` write `EXEC` directly without hardware masking against initial lane count (in ATG1), so compilers MUST NOT enable non-existent lanes. Lanes outside the initial `EXEC` that a fragment program enables via `exec.set` or `exec.or` run with undefined register contents and count as helper lanes: they write registers but have no side effects. In vertex and compute warps as well, lanes outside the initial `EXEC` that a program enables via `exec.set` or `exec.or` run with undefined register contents and have no side effects: global stores, global atomics, shared-memory stores and atomics (`sts*`, `atoms*`), and exports (`exp`) are suppressed; plain global loads and `texf` follow the helper- and killed-lane rules of §12.8 and §12.9 (returning `0` without faulting when `CAP_LOAD_EXEC == 1`); and `lw.x`, `ld.64.x`, `sw.x`, and `lds*` still execute for every lane in `EXEC`. `kill` in a non-fragment warp suppresses the side effects of the selected lanes for the rest of the program (executing `kill` outside a fragment shader is forbidden by Vulkan/SPIR-V).
- Booleans are all ones (`0xFFFFFFFF`, true) and `0` (false). Every 32-bit compare (`slt`, `sltu`, `slti`, `sltiu`, `feq.s`, `flt.s`, `fle.s`, `fne.s`) and `vote.*` writes `0xFFFFFFFF` for true and `0` for false; `fcmp2.*` writes `0xFFFF` or `0` to each half and `icmp4.*` writes `0xFF` or `0` to each byte; instructions that read a Boolean take any non-zero value as true.

### 12.3 Operands

Operand numbers have 7 bits:

| Number | Operand |
| --- | --- |
| 0-62 | r0-r62 |
| 63 | reserved |
| 64-95 | c0-c31, the words `32 * const_base + 0..31` of the constant bank (words 0..31 when `const_base == 0`; sources only) |
| 96 | `zero` |
| 97 | `one` (1.0) |
| 98 | `onei` (1) |
| 99 | `half` (0.5) |
| 100 | `two` (2.0) |
| 101 | `mone` (-1.0) |
| 102 | `lane` (0-31) |
| 103 | `warp` (the warp's number: different for every warp the GPU runs at once, 0 to the GPU's resident warps - 1; with several shader units, unit u's numbers follow unit u - 1's; a number is used again only after every store of the warp that had it is complete, so memory indexed by it is free) |
| 104 | `exec` (the EXEC mask) |
| 105 | `killed` (the lane's KILLED bit, as a Boolean) |
| 106-108 | `wgx` `wgy` `wgz` (workgroup ID: `base_group_* + g_*` for `CMD_DISPATCH_BASE`, `g_*` for `CMD_DISPATCH`) |
| 109-111 | `lidx` `lidy` `lidz` (local ID) |
| 112 | `lidn` (local index) |
| 113 | `prim` (primitive index in FS/GS/TCS/TES) |
| 114 | `front` (front facing, a Boolean; true for points and lines) |
| 115-117 | `nwgx` `nwgy` `nwgz` (workgroup counts: `group_count_*` for both `CMD_DISPATCH` and `CMD_DISPATCH_BASE`) |
| 118 | `oneh2` (packed 1.0h, 1.0h: `0x3C003C00`) |
| 119 | `mask` (per-lane pixel coverage in fragment warps: `1` for covered lanes, `0` for helper lanes and unused quads; for compute and vertex warps, the initial `EXEC`) |
| 120 | `vtx_idx` (vertex index, uint32, Vertex Shader only; reads 0 in other stages) |
| 121 | `inst_idx` (instance index, uint32, Vertex Shader only; reads 0 in other stages) |
| 122 | `invid` (invocation ID within Geometry / Tessellation Control invocation); 122-125 are undefined in a stage that does not have them |
| 123 | `patch_vtx` (input patch vertex count) |
| 124 | `tess_u` (Tessellation Evaluation domain coordinate u) |
| 125 | `tess_v` (Tessellation Evaluation domain coordinate v) |
| 126 | `view_idx` (`ViewIndex`, uint32, active multiview index `0..31` when `CAP_MULTIVIEW == 1` and `view_mask != 0`; reads `0` when `view_mask == 0` or when `CAP_MULTIVIEW == 0`) |
| 127 | reserved (read 0; preserved for future system built-ins) |

An operand that a stage does not have never faults. Outside compute and
mesh warps, 106-112 and 115-117 are undefined; outside graphics warps, 126
is undefined; 113 is 0 and 114 is undefined outside the stages that have
them.

### 12.4 Instruction format

Every instruction is 64 bits, little endian, at an 8-byte aligned address.
The PC and branch offsets count instructions.

```
word0 (bits 31:0), the RISC-V 32-bit layouts:
  R   [6:0] opcode [11:7] rd [14:12] funct3 [19:15] rs1 [24:20] rs2 [31:25] funct7
  R4  [6:0] opcode [11:7] rd [14:12] rm/funct3 [19:15] rs1 [24:20] rs2
      [26:25] fmt (00) [31:27] rs3
  I   [6:0] opcode [11:7] rd [14:12] funct3 [19:15] rs1 [31:20] imm[11:0]
  S   [6:0] opcode [11:7] imm[4:0] [14:12] funct3 [19:15] rs1 [24:20] rs2
      [31:25] imm[11:5]
  B   [6:0] opcode [7] imm[11] [11:8] imm[4:1] [14:12] funct3 [19:15] rs1
      [24:20] rs2 [30:25] imm[10:5] [31] imm[12]      (imm[12:1]: instructions)
  U   [6:0] opcode [11:7] rd [31:12] imm[31:12]

word1 (bits 63:32):
  [1:0] rd[6:5]  [3:2] rs1[6:5]  [5:4] rs2[6:5]  [7:6] rs3[6:5]
  [8] n1 [9] a1 [10] n2 [11] a2 [12] n3 [13] a3   (float sources: negate, absolute;
                 texture instructions: [9:6] samp_field[3:0], [13:10] tex_dw)
  [14] sat      (float results clamped to [0, 1];
                 texture instructions: part of tex_field[5:4] = w1[15:14])
  [16:15] hsel  (packed: 00 both halves, 01 low only, 10 high only, 11 rs2 swapped;
                 texture instructions: w1[15:14] = tex_field[5:4], w1[16] = samp_field[4])
  [21:17] sub   (sub-operation;
                 texture instructions: w1[20:17] = tex_field[3:0], w1[21] = I/R mode)
  [31:22] imm_hi (I/S/B: for B, let f = {w0[31], w0[7], w0[30:25], w0[11:8]}; the offset in instructions is sext12(f) + (sext10(imm_hi) << 12), exact representable range -2099200 .. 2095103 (-0x200800 .. 0x1FF7FF), target = pc + offset; for I/S, sext12(imm12) + (sext10(imm_hi) << 12) with the same exact representable range -2099200 .. 2095103;
                 texture instructions: [25:22] tex_du, [29:26] tex_dv, [30] samp_field[5], [31] reserved 0, §12.9)
  U form only: [1:0] rd[6:5] [13:2] imm[11:0] (movi) [31:14] 0
```

- word0[1:0] is 11; other values fault. With word1 = 0, an instruction
  uses r0-r31 only and reads like the RISC-V instruction.
- Source modifiers: the absolute value is applied first, then the
  negation. They apply to the float instructions (the FPU, transcendental
  and packed ones; on packed operands, to both halves), also to `fmin.s`,
  `fmax.s`, `fsgnj.s`, `packh` and `unpackh`. They act on the sign bit of
  the operand: bit 31 of a 32-bit operand and bits 31 and 15 of a packed
  one. They are for float operands only: on an integer operand of an
  instruction of these groups (such as the source of `fcvt.s.w`) they do
  not fault, but the whole result is undefined (for a packed instruction both halves, also a half that is only copied), so a compiler writes 0. On an
  operand that the instruction does not read they have no effect.
- `sat` applies to a float result of an FPU or packed arithmetic
  instruction (`fadd.s fsub.s fmul.s`, the `fmadd.s` family, `fmin.s`,
  `fmax.s`, `fsgnj.s`, `fround.s`, `fcvt.s.w[u]`, `fract`, `fadd2 fsub2
  fmul2 ffma2 fmin2 fmax2`). It has no effect, and does not fault, on
  the compares, `fcvt.w[u].s`, `packh`, `unpackh`, `swaph`, `fsqrt.s`
  and `rcp`, `rsq`, `exp2`, `log2`, `sin`, `cos`: use a following
  `fadd.s.sat rd, rs, zero`.
- `hsel` 01 and 10 compute one half; the other half of `rd` gets the same
  half of `rs1`, after `n1` and `a1` and without `sat`; this holds for
  `iadd2`, `isub2` and `fcmp2` too. `hsel` 11 exchanges the halves of `rs2` only, before the
  operation. On `packh`, `unpackh` and `swaph` it is ignored. `n1` and `a1`
  of `swaph` act on the sign of each half.
- `movi rd, imm32` is `lui` with imm[11:0] in word1.
- `nop` is custom-3 funct3 111, sub 0.
- **Instruction Fetch Read-Ahead Bound**: Instruction fetch does not speculatively fetch past `end` or statically unreachable branch targets, but an I$ line fill may read up to the end of any 64-byte aligned block that contains at least one executed instruction (and never reads any 64-byte aligned block containing no executed instruction). Compilers MUST ensure at least 64 bytes of padding (e.g., `nop`s) after the end of a shader program (`end = start + code_bytes`). In configurations without an MMU (`CAP_MMU == 0`), kernel drivers MUST place and validate the entire 64-byte-aligned fetch and padding span `[rounddown(start, 64), roundup(end + 64, 64))` so that it lies entirely within **one contiguous unit-reachable flat range** of §11.2 (either host memory or local VRAM — never crossing a host/VRAM boundary, `MEM_HOST_LIMIT`, `MEM_VRAM_BASE + MEM_VRAM_SIZE`, or $2^{\max(\text{VA\_BITS}, 32)}$), does not overlap permanently reserved `MEM_FW_VRAM` (§11.2, §13.3), and — when `CAP_PROT == 1` — is permitted for the session by the `PROT` table (for the executed program alone, `[rounddown(start, 64), roundup(end, 64))` is at most `code_bytes + 112` bytes because instructions are 8-byte aligned, or at most `code_bytes + 56` bytes when the stage instruction base `*_code_va` is 64-byte aligned, which compilers and drivers SHOULD ensure; including the 64-byte post-program padding adds 64 bytes). The device is not required to clamp 64-byte I$ line fills at host/VRAM or `MEM_FW_VRAM` boundaries in hardware.

### 12.5 Opcode map

| Opcode | Instructions |
| --- | --- |
| 0110011 OP | `add sub sll slt sltu xor srl sra or and`; funct7 0000001: `mul mulh mulhsu mulhu div divu rem remu`; funct7 0000101: `min max minu maxu` (funct3 100, 110, 101, 111); funct7 0100000: `andn orn xnor` (funct3 111, 110, 100) besides `sub sra` |
| 0010011 OP-IMM | `addi slti sltiu xori ori andi slli srli srai` |
| 0110111 LUI | `lui`, `movi` |
| 0000011 LOAD | funct3 `000` `lb` / `001` `lh` / `100` `lbu` / `101` `lhu` (`sub[1:0] = 0` 32-bit EA, `sub[1:0] = 2` `.a64` 64-bit EA; `lb`/`lbu` gated by `CAP_STORAGE_8BIT`, `lh`/`lhu` gated by `CAP_STORAGE_16BIT`); funct3 `010` `lw rd, imm(rs1)` (`sub[1:0] = 0`: global 32-bit EA), `lw.x rd, imm(rs1)` (`sub[1:0] = 1`: 32-bit EA, load of every lane in EXEC, helper and killed lanes included, §12.8, needs `CAP_LOAD_EXEC`), `lw.a64 rd, imm(rs1)` (`sub[1:0] = 2`: global 64-bit EA); funct3 `011` `ld.64 rd, imm(rs1)` (`sub[1:0] = 0`: global 32-bit EA), `ld.64.x rd, imm(rs1)` (`sub[1:0] = 1`: the 64-bit form of `lw.x`), `ld.64.a64 rd, imm(rs1)` (`sub[1:0] = 2`: global 64-bit EA) loading 64-bit pair into consecutive registers `rd, rd+1`; `sub[3:2] = 01` (`.acq` acquire at device scope, gated by `CAP_VULKAN_MEMORY_MODEL`, `00` = relaxed); `110` `lwc rd, imm(rs1)` (constant bank, word index rs1 + imm, `sub = 0`), `lwc.rel rd, imm(rs1)` (word index 32 * const_base + rs1 + imm, `sub = 1`, gated by `CAP_CONST_BASE`) |
| 0100011 STORE | funct3 `000` `sb` / `001` `sh` (`sub[1:0] = 0` 32-bit EA, `sub[1:0] = 2` `.a64` 64-bit EA; `sb` gated by `CAP_STORAGE_8BIT`, `sh` gated by `CAP_STORAGE_16BIT`); funct3 `010` `sw rs2, imm(rs1)` (`sub[1:0] = 0`: 32-bit EA), `sw.x rs2, imm(rs1)` (`sub[1:0] = 1`: 32-bit EA, store of every lane in EXEC, helper and killed lanes included, for warp scratch memory, §12.8), `sw.a64 rs2, imm(rs1)` (`sub[1:0] = 2`: 64-bit EA); funct3 `011` `sd.64 rs2, imm(rs1)` (`sub[1:0] = 0`: 32-bit EA), `sd.64.a64 rs2, imm(rs1)` (`sub[1:0] = 2`: 64-bit EA) storing 64-bit pair from consecutive registers `rs2, rs2+1`; `sub[3:2] = 10` (`.rel` release at device scope, gated by `CAP_VULKAN_MEMORY_MODEL`, `00` = relaxed) |
| 1100011 BRANCH | funct3 000 `bany rs1, off`, 001 `bnone`, 010 `ball`, 011 `j off`, 100 `bexnz off`, 101 `bexz off` (`bany`/`bnone`/`ball` read only `EXEC` lanes; target is `(pc_of_branch + off) mod 2^PC_BITS`) |
| 1010011 OP-FP (single) | `fadd.s fsub.s fmul.s` (funct7 0000000/0000100/0001000), `fsgnj.s` (0010000, funct3 000), `fmin.s fmax.s` (0010100, funct3 000/001), `fsqrt.s` (0101100, rs2 0), `fcvt.w.s fcvt.wu.s` (1100000, rs2 0/1), `fcvt.s.w fcvt.s.wu` (1101000, rs2 0/1), `feq.s flt.s fle.s fne.s` (1010000, funct3 010/001/000/011), `fround.s` (0100000, rs2 00100) |
| 1000011 1000111 1001011 1001111 | `fmadd.s fmsub.s fnmsub.s fnmadd.s` (R4) |
| 0001011 custom-0 | funct3 `000` `lds rd, imm(rs1)` (`sub = 0` 32-bit; `sub = 1..2` `ldsb`/`ldsbu` gated by `CAP_STORAGE_8BIT`; `sub = 3..4` `ldsh`/`ldshu` gated by `CAP_STORAGE_16BIT`; `w1[16:15] = 01` `.acq` gated by `CAP_VULKAN_MEMORY_MODEL`), `001` `sts rs2, imm(rs1)` (`sub = 0` 32-bit; `sub = 1` `stsb` gated by `CAP_STORAGE_8BIT`; `sub = 2` `stsh` gated by `CAP_STORAGE_16BIT`; `w1[16:15] = 10` `.rel` gated by `CAP_VULKAN_MEMORY_MODEL`), `010` `atom.<op>` (`fmt = 00`: 32-bit data) / `atom64.<op>` (`fmt = 01`: 64-bit data `{rd+1,rd}`, `{rs2+1,rs2}`, `{rs3+1,rs3}`, gated by `CAP_SHADER_INT64_ATOMIC`) (R4, 32-bit EA; `sub[4] == 1` selects shared memory `atoms`/`atoms64`; `w1[16:15]` memory order `00` relaxed, `01` `.acq`, `10` `.rel`, `11` `.acq_rel` gated by `CAP_VULKAN_MEMORY_MODEL`), `011` `atom.<op>.a64` (`fmt = 00`) / `atom64.<op>.a64` (`fmt = 01`, gated by `CAP_SHADER_INT64_ATOMIC`) (R4, 64-bit EA `{rs1+1, rs1}`, global only; `w1[16:15]` memory order), `100` `fence imm`, `101` `bar`, `110` `wait cm, ct, cx` (I: imm[3:0] cm, [7:4] ct, [11:8] cx), `111` `end` |
| 0101011 custom-1 | funct3 000 `texl`, 001 `texb`, 010 `texf` (rd..rd+3; rs1, rs1+1 coordinates; single 6-bit `.idx` encoding §12.9: `w1[21] I/R`, `tex_field = {w1[15:14], w1[20:17]}`, `samp_field = {w1[30], w1[16], w1[9:6]}`, `w1[31] = 0`; funct7 modifiers: `texl`/`texb` [0] `.c` (Dref after the coordinates), `texl` [1] gather `texg` with the component in [3:2], `texb` 0010000 `texqlod`, `texf` [2] `.x` (`texf.x`, the fetch of the helper and killed lanes too, §12.9, needs `CAP_LOAD_EXEC`), [5] `.3` (a third coordinate in rs1+2); word1 [25:22] du, [29:26] dv, [13:10] dw texel offsets), 011 `texsz` (I; immediate 1: `texsz.l`, 2: `texsz.d`, 3: `texsz.s`; uses `tex_field` with single 6-bit `.idx` encoding; the I-form `imm_hi` `w1[31:22]` overlaps `samp_field[5]` (`w1[30]`) and MUST be `0` in full, as must `w1[16]` and `w1[9:6]`; non-zero raises `INVALID_OP`, §12.6), 100 `exp rs2, target` (S), 101 `lda rd, imm(rs1)` (I; sub[0] dynamic index flag, imm layout §12.10.3), 110 `qd` (sub 0 qdx, 1 qdy, 2-4 qswap1-3, 5 qbcast), 111 `shfl` (sub 0 idx, 1 xor, 2 up, 3 down, 4 rot) |
| 1011011 custom-2 (packed) | funct3 `000` `fadd2`, `001` `fsub2`, `010` `fmul2`, `011` `ffma2` (`fmt = 00`, R4, `CAP_FP16`) / integer dot product (`fmt = 01`, R4, `CAP_SHADER_INT_DOT_PRODUCT`: `sub = 0..5` `sdot4`/`udot4`/`sudot4`/`sdot2`/`udot2`/`sudot2` `rd = rs3 + dot(rs1, rs2)` with `rs1` signed and `rs2` unsigned on `sudot*`, exact >=34-bit intermediate, `w1[14] sat = 1` saturates), `100` `fmin2`/`fmax2` (funct7 0/1, `CAP_FP16`), `101` `iadd2`/`isub2`/`imul2` (funct7 0..2, `CAP_FP16`) / `iadd4`/`isub4`/`imul4`/`imin4`/`imax4`/`umin4`/`umax4` (funct7 3..9, 4×8-bit wraparound/min/max, `CAP_SHADER_INT8`), `110` `fcmp2.lt/ge/eq/ne` (funct7 0..3, `CAP_FP16`) / `icmp4.lt/ge/eq/ne/ult/uge` (funct7 4..9, 4×8-bit per-byte `0xFF`/`0x00`, `CAP_SHADER_INT8`), `111`: funct7 `0` `packh`, `1` `unpackh` (sub 0 low, 1 high), `2` `swaph` (`CAP_FP16`), `3` `sext.b`, `4` `zext.b` (byte lane `sub[1:0]`, `rs2 == 0`), `5` `packb4` (`{rs2[15:0], rs1[15:0]}`) (`CAP_SHADER_INT8`) |
| 1111011 custom-3 | funct3 000 `sel rd, rs1, rs2, rs3` (R4, bitwise: (rs1 & rs2) \| (~rs1 & rs3)), 001 `exec.set rs1` / `exec.and rs1` / `exec.or rs1` / `exec.save rd` (sub 0-3; `exec.set`/`exec.or` read all 32 lanes, `exec.and` reads `EXEC` lanes, `exec.save` writes `Boolean(EXEC bit)`), 010 `kill rs1` (`KILLED \|= rs1 & EXEC`), 011 transcendental (sub 0 `rcp`, 1 `rsq`, 2 `exp2`, 3 `log2`, 4 `sin`, 5 `cos`, 6 `fract`), 100 `vote.any/all rd, rs1` (sub 0/1), 101 `ballot rd, rs1`, 111 `nop` |
| 0000111 0100111 0001111 1110011 1010111 1110111 | Vendor extensions (not GSI1) |

- **Atomic operations** (`atom` sub[3:0]): 0 and, 1 or, 2 xor, 3 xchg, 4 add,
  5 sub, 6 smax, 7 smin, 8 umax, 9 umin, 10 cmpxchg (rs3 is the compare
  value). On `funct3 010`, `sub[4]` selects the memory: `0` global (`atom.<op>`, 32-bit EA `{32'd0, rs1[31:0]}`), `1` shared (`atoms.<op>`, byte address in shared memory, section 12.8). On `funct3 011` (`atom.<op>.a64`), `sub[4]` must be `0` (`sub[4] == 1` raises `GHCI_FAULT_KIND_INVALID_OP`) and the global EA is `{rs1_p1[31:0], rs1[31:0]}` from consecutive GPR pair `rs1, rs1+1`. `rd` gets the word's old value.
- **`fence imm`:** `imm[0]` waits until the warp's stores and atomics are
  complete, `imm[1]` the same for shared memory, `imm[2]` (acquire)
  invalidates the data cache. When `CAP_VULKAN_MEMORY_MODEL == 1`, `imm[4:3]` encodes scope (`00` subgroup, `01` workgroup, `10` device, `11` queue-family/host), `imm[5]` (`avail`) flushes L1/L2 dirty lines for `scope`, `imm[6]` (`vis`) invalidates L1/L2 for `scope`, `imm[7]` marks non-private memory domain (enforcing device-scope ordering across non-private shader/image buffers), and `imm[11:8]` MUST be `0` (`imm[7:3] != 0` when `CAP_VULKAN_MEMORY_MODEL == 0`, `imm[11:8] != 0`, or `w1[31:22] != 0` / `rd != 0` / `rs1 != 0`, raises `GHCI_FAULT_KIND_INVALID_OP`). When `CAP_VULKAN_MEMORY_MODEL == 1`: if `imm[7:3] == 0` (legacy GHCI 1.0 encoding), `imm[2:0]` retains identical GHCI 1.0 semantics (`imm[0]` drains global stores/atomics, `imm[1]` drains shared stores/atomics, and `imm[2]` invalidates `L1D`); if `imm[7:3] != 0`, `imm[2:0]` selects the memory domains to drain/invalidate alongside the VMM scope operation (`imm[0]` global stores/atomics, `imm[1]` shared/LDS stores/atomics, `imm[2]` L1D acquire invalidate).
- **Quads (`qdx`, `qdy`, `qswap1..3`, `qbcast`)**:
  In a fragment warp, lanes `4q .. 4q+3` form one 2×2 pixel quad: lane `4q` is `(x, y)`, `4q+1` is `(x+1, y)`, `4q+2` is `(x, y+1)`, and `4q+3` is `(x+1, y+1)` (`x`, `y` even). In non-fragment stages the same lane-index arithmetic applies to lanes `4q..4q+3`. `rs2`, `funct7`, and `imm_hi` are MBZ. Source partner lanes are read regardless of `EXEC`, `KILLED`, or helper state; only lanes in `EXEC` are written:
  - `qdx rd, rs1` (`sub = 0`): `rd = RNE(rs1[lane | 1] - rs1[lane & ~1])` (fp32 RNE, `dFdxFine`: `lane1 - lane0` in top row, `lane3 - lane2` in bottom row).
  - `qdy rd, rs1` (`sub = 1`): `rd = RNE(rs1[lane | 2] - rs1[lane & ~2])` (fp32 RNE, `dFdyFine`: `lane2 - lane0` in left column, `lane3 - lane1` in right column).
  - `qswapN rd, rs1` (`sub = 2, 3, 4` for `N = 1, 2, 3`): `rd = rs1[lane ^ N]`.
  - `qbcast rd, rs1` (`sub = 5`): `rd = rs1[lane & ~3]` (quad's lane 0).
  - Coarse derivatives (`dFdxCoarse`/`dFdyCoarse`) are compiled as `qbcast` of `qdx`/`qdy` (i.e., lane 0's difference broadcast to the quad).
- **Subgroup operations**:
  - **Mandatory `SUBGROUP_BASIC` (GHCI 1.1, all `NUM_SU > 0`)**: 32-lane warp width, operand `102` (`lane`), `exec.*`, `fence` (subgroup memory barrier), and `qd*` (`qdx`, `qdy`, `qswap1..3`, `qbcast`).
  - **Optional Extended Subgroup (`EXT_CAP_FEATURE[29]` `CAP_SUBGROUP`)**:
    - `shfl rd, rs1, rs2`: lane l reads rs1 of a source lane s: `idx` s =
      rs2, `xor` s = l XOR rs2, `up` s = l - rs2, `down` s = l + rs2 (rs2
      unsigned, no wrap-around), `rot` s = (l + rs2) mod 32. When s is
      outside 0-31 or outside EXEC, the lane gets its own rs1. Lanes in EXEC are written.
    - `ballot rd, rs1`: the mask of the lanes in EXEC whose rs1 is not 0.
    - `vote.any rd, rs1`: true when that mask is not 0; `vote.all`: true when
      the mask equals EXEC (true for an empty EXEC).
    - `vote` and `ballot` write the same value to every lane.
- **Optional instructions:** packed FP16/Int16 arithmetic in `custom-2` (`funct3 = 0..2`, `funct3 = 3` `fmt = 00`, `funct3 = 4`, `funct3 = 5` `funct7 = 0..2`, `funct3 = 6` `funct7 = 0..3`, `funct3 = 7` `funct7 = 2`) needs `DEVICE_CAPS[6]` / `EXT_CAP_FEATURE[28]` (`CAP_FP16`); `packh`/`unpackh` (`funct3 = 7` `funct7 = 0..1`) are mandatory; Int8 ops (`funct3 = 5` `funct7 = 3..9`, `funct3 = 6` `funct7 = 4..9`, `funct3 = 7` `funct7 = 3..5`) need `EXT_CAP_FEATURE2[12]` (`CAP_SHADER_INT8`); integer dot-product ops (`funct3 = 3` `fmt = 01`) need `EXT_CAP_FEATURE2[14]` (`CAP_SHADER_INT_DOT_PRODUCT`); `shfl`, `vote` and
  `ballot` need `EXT_CAP_FEATURE[29]` (`CAP_SUBGROUP`); 8/16-bit load/store ops need `CAP_STORAGE_8BIT`/`CAP_STORAGE_16BIT`; `atom64`/`atoms64` (`fmt = 01`) need `CAP_SHADER_INT64_ATOMIC`; Vulkan Memory Model `fence` & `.acq`/`.rel`/`.acq_rel` modifiers need `CAP_VULKAN_MEMORY_MODEL`.

### 12.6 ISA faults

The warp stops, and the GPU reports an ISA execution fault:
- **Fault Classification**:
  - `kind 1` (`GHCI_FAULT_KIND_INVALID_OP`): Reported for illegal opcodes, undefined funct3/funct7/sub, unsupported sub-operations, invalid rounding modes, `.a64` forms when `VA_BITS <= 32`, or out-of-range / non-GPR register pairs `r_k` (`k > min(NREGS - 2, 61)`).
  - `kind 9` (`GHCI_FAULT_KIND_PAGE_FAULT`): Reported (when `CAP_MMU == 1`) when an executed active lane's global memory load/store/atomic references an unmapped virtual address or a `.a64` effective address has non-zero upper bits `EA[63:VA_BITS] != 0` (`FAULT_INFO[20]`: `0` Read, `1` Write).
  - `kind 10` (`GHCI_FAULT_KIND_PERM_FAULT`): Reported for VM page permission violations (`GHCI_VM_FLAG_READ`/`WRITE`/`EXEC` or Protected Memory unidirectional isolation violations, §11.6) or unaligned global memory access (`lh`/`lhu`/`sh` with `EA[0] != 0`, `lw`/`lw.x`/`sw`/`sw.x`/`atom.<op>` with `EA[1:0] != 0`, or `ld.64`/`ld.64.x`/`sd.64`/`atom64.<op>` with `EA[2:0] != 0`, including `.a64` forms; `FAULT_INFO[20]`: `0` Read, `1` Write / Atomic). (Shared memory never raises an alignment fault, §12.8.)
- **Diagnostic Information**:
  - `FAULT_ADDR` latches the faulting data GPU VA for `KIND` 9 (`PAGE_FAULT`) and `KIND` 10 (`PERM_FAULT`) with `UNIT = 2` (Shader Unit) (for kinds 9 and 10 the instruction index is not reported), and latches the faulting instruction index (`PC`, up to `2^PC_BITS` instructions where `PC_BITS` is reported in Word 5`[31:24]`, `0` = effective 16 bits = 65,536 instructions; the PC wraps at `2^PC_BITS` without a fault, so a program must not be longer) for non-MMU Shader Unit ISA faults (`UNIT = 2`, `KIND = 1` `INVALID_OP`).
  - `FAULT_INFO[7:4]` (`UNIT = 2`, Shader Unit) and `FAULT_INFO[19:16]` identifies the active shader stage (`0`: VS, `1`: FS, `2`: CS, `3`: MS, `4`: TS, `5`: TCS, `6`: TES, `7`: GS, matching §3.5).
  - `FAULT_SESSION[15:0]` (or `GhciFaultRecord.session_id[15:0]` when the fault log ring is enabled) identifies the 16-bit `session_id`.
  - For a fault that address translation finds (an unmapped address or a page permission), the stage field may be `0` whatever the stage is, `FAULT_ADDR` may be rounded down to a 64-byte line, and an atomic on an unmapped address may be reported as a read. For an alignment fault or non-zero upper address bits, `FAULT_ADDR` is the exact address of a lane of the first group of lanes that has such a fault: of its lowest misaligned lane, or, when no lane of the group is misaligned, of its lowest lane with non-zero upper address bits.
  - A fault of an instruction fetch reports the GPU VA of the instruction's line with `UNIT = 2`. A fault that the Texture Unit finds (a texture instruction that the descriptor does not allow, or the read of a descriptor or a texel) has `UNIT = 4`, not `2`; for kind 1 its `FAULT_ADDR` is the address of the descriptor. A watchdog expiry has `UNIT = 0`, stage `0` and `FAULT_ADDR = 0`: it does not tell which program ran.
- **What a fault depends on**: an illegal encoding, register number or `exp` target faults whenever the warp reaches the instruction, also with an empty EXEC. A memory fault, and the fault of `lds*`/`sts*`/`atoms*` with `lds_bytes == 0`, needs a lane that makes the access: an active lane, or, for the instructions that also access memory in helper and killed lanes, any lane that does so (`lw.x`, `ld.64.x` and `sw.x`: every lane in EXEC, §12.8; the texture instructions: §12.9).
- **What a faulting instruction leaves behind**: a memory instruction runs in groups of lanes (`PHYS_LANES` lanes, in lane order). A group in which a lane has a misaligned address or non-zero upper address bits accesses nothing; the other groups of the instruction may still store. In a group whose fault only translation or the memory system finds, the lanes that do not fault may store or not. Within a group misalignment is reported in preference to the upper address bits, with the address of the lowest misaligned lane, and both before anything that translation finds. Between two groups there is no such order: when translation finds a fault in one group and another group is misaligned, either may be the one that is reported. When translation or the memory system finds the fault (kinds 5, 6, 9 and 10), any faulting lane may be the one that is reported. When several warps or units fault at about the same time, any one of the faults may be the one that is reported. Colours and depths that finished warps already gave to the render output may still be written.

The following encodings raise `GHCI_FAULT_KIND_INVALID_OP`:

- an undefined opcode, funct3, funct7 or sub; word0[1:0] other than 11;
- operand `63` as a source or destination that the instruction uses;
- non-zero Word-1 reserved bits on non-texture forms (`hsel` `w1[16:15]` except `custom-2` and `CAP_VULKAN_MEMORY_MODEL` `lds`/`sts`/`atom`/`atom64`, `sat` and `n/a` except on the float and packed instructions and `sat` on `custom-2 f3=3 fmt=01` (§12.4), `rs3[6:5]`, `imm_hi` except where it is part of an immediate or listed as ignored below, U-form `w1[31:14]`, R4 `fmt` except `custom-0 f3=2..3` and `custom-2 f3=3`) are must-be-zero (MBZ) and raise `GHCI_FAULT_KIND_INVALID_OP`;
- a rounding mode 5 or 6; `fround.s` with rm above 3; an R4 fmt other than
  00 (except `atom` `custom-0 f3=2..3` and `custom-2 f3=3` where `fmt == 01` is valid when `CAP_SHADER_INT64_ATOMIC` / `CAP_SHADER_INT_DOT_PRODUCT` is `1`);
- a general register `r_k` with `k >= NREGS` where `NREGS = min(used_regs_stage, Word5[23:16])` (and `used_regs_stage > Word5[23:16]` raises `GHCI_FAULT_KIND_INVALID_OP` at `CMD_BIND_PIPELINE`), including
  `rd+3` of the texture instructions and `rs1+k` (`k = 1..3` as used) of `texl`/`texb`/`texf`/`texg`,
  which must stay within `r0..r62`, `c0..c31`, or `96..126`; any consecutive 2-register pair
  (`ld.64` `rd`, `sd.64` `rs2`, `.a64` `rs1`, and `atom64`/`atoms64` `rd`, `rs2`, plus `rs3` when `sub[3:0] == 10`) whose base operand is not a GPR
  `r_k` with `k <= min(NREGS - 2, 61)` (constant bank `c` and special operands
  are invalid for pair operands); `.a64` forms (`LOAD`/`STORE` `sub[1:0] == 2`, `custom-0` `funct3 = 3`) when `VA_BITS <= 32`; a destination of 64 or above;
- an optional instruction (section 12.5) without its CAPS bit.

- **Unused Fields & Out-of-Range `lda`/`exp`**: Register fields that an instruction does not use (such as `rs1` on `exp`/`lda` with `sub[0]==0`, `rs2` on `texg`/`texqlod`, `rs1`/`rs2` on `j`/`bexz`/`bexnz`, `rs3[4:0]` on `atom`/`atom64` other than `cmpxchg`) are ignored by hardware (assemblers write `0`). `imm_hi` is ignored on `slli`, `srli`, `srai`, `wait` and `lda`, as are `w1[13:10]` on `texsz` and the offsets `du`, `dv` and `dw` on `texqlod`. `bar` and `end` have no operands: `rd`, `rs1`, `rs2` and `w1[5:0]` are ignored, and a non-zero `funct7` or any other non-zero bit of word 1 raises `INVALID_OP`. `sub[4:1]` of `lda` is not ignored: a non-zero value raises `INVALID_OP`. The ignored fields are reserved, and assemblers write `0`. `lda` targeting a PT word `>= 4 + 4 * varying_count`, other than PT words `68` and `69` in a fragment program (§12.10.3), or `exp` to `0x010 + w` with `w >= 4 * varying_count`, returns an undefined value (`lda`) or is discarded (`exp`) without faulting.

Undefined encodings, in detail: OP funct7 0100000 with funct3 001, 010 or
011; funct7 0000101 with funct3 0xx; `slli` with imm[11:5] other than 0,
`srli`/`srai` with imm[11:5] other than 0 and 0100000; an R-form custom instruction whose
funct7 differs from its defined value (`texl`: `0, 1, 2, 3, 6, 10, 14` and `.3` forms `32, 33, 34, 35, 38, 42, 46` [i.e. `funct7[5]` `.3` with `funct7[4:0]` in `{0, 1, 2, 3, 6, 10, 14}` and `funct7[6] == 0`]; `texb`: `0, 1, 16 (0010000)` and `.3` forms `32, 33, 48` [i.e. `funct7[5]` `.3` with `funct7[4:0]` in `{0, 1, 16}` and `funct7[6] == 0`]; `texf`: `0`, `4` (`.x`, with `CAP_LOAD_EXEC`) and `.3` forms `32, 36` [i.e. `funct7[5]` `.3` and `funct7[2]` `.x`, with the other bits `0`]); in `texl`/`texg`/`texb`/`texqlod`/`texf` (`custom-1, f3 = 0..2`), an undefined `funct7`, `w1[31] != 0`, a non-zero `samp_field` on `texf`, or when `w1[21] == 1` (Register mode) `tex_field >= min(NREGS, 63)` or (for sampler-using forms) `samp_field >= min(NREGS, 63)` raises `GHCI_FAULT_KIND_INVALID_OP`; in `texsz` (`custom-1, f3 = 3`), `w0[31:25] != 0`, `w0[24:20]` other than `0, 1, 2` or (with `DEVICE_CAPS[31]` `CAP_MSAA`) `3`, `w1[31:22] != 0` (including `w1[30]`), `w1[16] != 0`, `w1[9:6] != 0`, or when `w1[21] == 1` `tex_field >= min(NREGS, 63)` raises `INVALID_OP` (Register-mode index operands accept GPRs `r0..r62` only, never constant bank `c` or special operands); a `.c` form (`texl.c`, `texb.c`, `texg.c`) with rs1+2 past r62, NREGS, c31 or the specials;
`LOAD` `sub[1:0]` other than `0` or `2` on `lb`/`lbu`/`lh`/`lhu` (or on `lwc`: `sub != 0` when `CAP_CONST_BASE == 0`, `sub > 1` when `CAP_CONST_BASE == 1`), `sub[1:0]` other than `0`, `2` or (with `CAP_LOAD_EXEC`) `1` on `lw`/`ld.64`, or `sub[3:2]` other than `0` (`01` `.acq` when `CAP_VULKAN_MEMORY_MODEL == 1`; forbidden on `lw.x`/`ld.64.x`), or `sub[4] != 0`; `STORE` `sub[1:0]` other than `0, 1, 2` on `sw` (or `0, 2` on `sb`/`sh`/`sd.64`), or `sub[3:2]` other than `0` (`10` `.rel` when `CAP_VULKAN_MEMORY_MODEL == 1`; forbidden on `sw.x`), or `sub[4] != 0`; `custom-0` `funct3 = 3` (`atom.<op>.a64`/`atom64.<op>.a64`) with `sub[4] != 0`; `atom`/`atom64` `sub[3:0]` above `10`, or `w1[16:15] != 0` when `CAP_VULKAN_MEMORY_MODEL == 0`; `lds` `sub` above `4` or `w1[16:15]` not in `{0, 1}` (or `!= 0` when `CAP_VULKAN_MEMORY_MODEL == 0`); `sts` `sub` above `2` or `w1[16:15]` not in `{0, 2}` (or `!= 0` when `CAP_VULKAN_MEMORY_MODEL == 0`); `custom-2` `funct3 = 3` `fmt = 01` with `sub` above `5` or `w1[16:15] != 0` or `w1[13:8] != 0`; `custom-2` Int8 ops (`f3 = 5` `f7 = 3..9`, `f3 = 6` `f7 = 4..9`, `f3 = 7` `f7 = 3..5`) with `f7` above range, `w1[16:8] != 0`, `sub != 0` (except `sext.b`/`zext.b` `sub > 3`), or `rs2 != 0` on `sext.b`/`zext.b`; `qd` `sub` above `5`; `shfl` `sub` above `4`; transcendental
sub above `6`; `exec.*` `sub` above `3`; `vote` `sub` above `1`; `unpackh` `sub` above
`1`; `nop` `sub` other than `0`.

### 12.7 Arithmetic

- **Integers:** 32-bit two's complement. Division by zero gives all ones
  (`div`, `divu`) and the dividend (`rem`, `remu`); INT_MIN / -1 gives
  INT_MIN and remainder 0 (as RISC-V). Shifts use the low 5 bits of the
  amount. `mulhsu` takes rs1 as signed and rs2 as unsigned.
  `andn` = rs1 & ~rs2, `orn` = rs1 | ~rs2, `xnor` = ~(rs1 ^ rs2).
- **fp32:** IEEE binary32 with one rounding under the instruction's rm
  (0 RNE, 1 RTZ, 2 RDN, 3 RUP, 4 RMM; 7, "dynamic", is RNE, as there is no
  CSR).
  - Denormals are flushed to zeros of their sign on input and on output (a
    result whose exponent after rounding is below the normal range is a
    zero of its sign).
  - A NaN result is `0x7FC00000`.
  - Overflow gives infinity, or the largest finite number when rm rounds
    towards zero.
- The fmadd family is fused (one rounding). `fmul` has no addend: the sign
  of a zero product survives every rounding mode.
- `fmin`/`fmax` return the other operand when one is NaN (`0x7FC00000`
  when both), and order -0 below +0; a denormal operand is returned as a
  zero of its sign. `feq`, `flt`, `fle` are false, and
  `fne` is true, when an operand is NaN. `fsgnj.s` copies bits (no flush).
- `fcvt.s.w`/`fcvt.s.wu` round under rm. `fcvt.w.s`/`fcvt.wu.s` round under rm and saturate; NaN converts like
  +infinity; negative values give 0 for `fcvt.wu.s`. `fround.s` rounds to
  an integral value under rm (0-3) and keeps the sign of zero.
  `fract x` = RNE(x - floor(x)) (it can give 1.0 for tiny negative x);
  `fract` of an infinity is NaN and of -0 is +0.
- `sat` clamps a float result to [0, 1]; NaN, negatives and -0 give +0. On `custom-2` `funct3 = 3` `fmt = 01` integer dot product, `sat = 1` saturates the >=34-bit intermediate sum to `[INT32_MIN, INT32_MAX]` (`sdot*`, `sudot*`) or `[0, UINT32_MAX]` (`udot*`); `rs3` is a signed number for the former and an unsigned one for the latter.
- **Transcendentals**: they always round as RNE; the rm field of `fsqrt.s`
  must be a valid one but has no effect. `rcp` and `fsqrt.s` are correctly
  rounded; `rsq` and `exp2` within 1 ulp (an `exp2` result that rounds to
  2^128 or more is +inf); `log2` within 2^-21 absolute in
  [0.5, 2] and 2 ulp elsewhere; `sin` and `cos` perform argument range
  reduction in hardware (compilers are not required to reduce arguments into
  `[-pi, pi]`): they achieve within `2^-20` absolute accuracy on `[-pi, pi]`
  (and evaluate the reduced angle `x mod (2*pi)` for finite inputs outside
  `[-pi, pi]`, where reduction precision for large `|x|` is implementation-defined), and
  their results never leave `[-1, 1]`;
  `sin(±inf)`, `cos(±inf)`, `sin(NaN)`, and `cos(NaN)` return NaN (`0x7FC00000`). There is no `fdiv.s`; `OpFDiv` is compiled as `fmul.s(x, rcp(y))`, which meets Vulkan's 2.5 ULP bound for `|y|` in `[2^-126, 2^126]`. Bit operations (`FindILsb`, `FindSMsb`, `FindUMsb`, `OpBitCount`, `OpBitReverse`, bitfield insert/extract) are compiler sequences; `subgroupElect` without `ballot` is `((1 << lane) & (exec & -exec)) != 0`. Special values follow IEEE: `rcp(±0)` = ±inf, `rsq(-0)` =
  -inf, `log2(0)` = -inf; negative inputs of `rsq`, `fsqrt.s` and `log2`
  give NaN. `rcp(±inf)` = ±0, `rcp(y)` is a zero of the sign of y for
  `|y| > 2^126`, `rsq(+0)` = `rsq` of a positive denormal = +inf, and
  `rsq(+inf)` = +0. These results are exact: `exp2` of an integer in
  `[-126, 127]`, `log2` of a power of two, `sin(±0)` = ±0 and `cos(±0)` =
  1.0. Within the bounds above, two implementations may give different
  bits, but one device gives the same bits for the same operand every time,
  in every stage. Transcendental instructions (`fsqrt.s` and `custom-3 funct3 = 3 sub 0..6`: `rcp`, `rsq`, `exp2`, `log2`, `sin`, `cos`, `fract`) are mandatory on every GHCI implementation with a Shader Unit (`NUM_SU > 0`); there is no capability bit for them in `CMD_QUERY_CAPS`.
- **fp16 halves** (packed): the same rules in binary16 (NaN `0x7E00`),
  always rounded as RNE, because funct3 selects the operation and there is no
  rm field. `packh` converts two fp32 values (rs1 to the low half, rs2 to
  the high half) with RNE; a result below the normal range of binary16 is a
  zero of its sign. `unpackh` converts one half exactly, except that a
  denormal half gives a zero of its sign. A program that needs a binary16
  denormal builds the value with integer instructions.

### 12.8 Memory

- **Global memory:** GPU virtual addresses in the session's address space when `CAP_MMU == 1`, or flat physical addresses in the unit-reachable flat ranges (host memory or local VRAM) when `CAP_MMU == 0` (section 11.2).
  - **Short 32-bit Addressing**: `lb`, `lbu`, `lh`, `lhu`, `lw`, `lw.x`, `ld.64`, `ld.64.x`, `sb`, `sh`, `sw`, `sd.64`, and `sw.x` compute the 64-bit effective address with 32-bit modular wrap and upper-half zero-extension:
    $$\text{EA} = \{\text{32'd0},\ (\text{rs1}[31:0] + \text{sext32}(\text{imm}))[31:0]\}$$
    `atom.<op>` / `atom64.<op>` (`custom-0, funct3 = 2, sub[4] = 0`) uses $\text{EA} = \{\text{32'd0},\ \text{rs1}[31:0]\}$. Thus short forms always address `[0, 4 GiB)` even when `VA_BITS > 32`.
  - **Extended 64-bit Addressing (`.a64`) & Consecutive Register Pairs**: When `VA_BITS > 32` (when `VA_BITS <= 32`, any `.a64` form with `LOAD`/`STORE` `sub[1:0] == 2` or `custom-0` `funct3 = 3` raises `GHCI_FAULT_KIND_INVALID_OP`), shaders use `.a64` instructions (`lb.a64`, `lbu.a64`, `lh.a64`, `lhu.a64`, `lw.a64`, `ld.64.a64`, `sb.a64`, `sh.a64`, `sw.a64`, `sd.64.a64` via `LOAD`/`STORE` `sub[1:0] = 2`, and `atom.<op>.a64` / `atom64.<op>.a64` via `custom-0` `funct3 = 3`) with a consecutive GPR pair `{r_{k+1}, r_k}` (`k <= min(NREGS - 2, 61)`, valid for any `k` without register-index parity restriction; `r_k` holds bits `[31:0]` and `r_{k+1}` holds bits `[63:32]`):
    - `lb.a64`..`ld.64.a64` / `sb.a64`..`sd.64.a64`: $\text{EA} = \{r_{k+1}[31:0],\ r_k[31:0]\} + \text{sext64}(\text{imm})$
    - `atom.<op>.a64` / `atom64.<op>.a64`: $\text{EA} = \{r_{k+1}[31:0],\ r_k[31:0]\}$
    If `EA[63:VA_BITS] != 0` on an executed lane, hardware raises `GHCI_FAULT_KIND_PAGE_FAULT` (`kind 9`) when `CAP_MMU == 1`; when `CAP_MMU == 0`, upper bits `[63:max(VA_BITS, 32)]` MUST be `0` per §11.2 — a non-zero upper bit MUST NOT alias into a valid address by truncation, and either raises `GHCI_FAULT_KIND_PAGE_FAULT` / `GHCI_FAULT_KIND_AXI_ERROR` / `GHCI_FAULT_KIND_PROT_FAULT`, completes with undefined read data and a discarded write without hanging beyond the watchdog, or — when bits `[63:PA_BITS]` are zero and the full address is a valid physical address of §11.3 — accesses that address (ATG1 checks `EA[63:UNIT_ADDR_W] != 0` in `atg_su_lsu` and raises `kind 9` `PAGE_FAULT`, where `UNIT_ADDR_W = max(PA_BITS, 32)` when `CAP_MMU == 0` in `atg_top.v`, so bits `[PA_BITS-1:max(VA_BITS, 32)]` are forwarded to `atg_mc` rather than truncated).
  - **Sub-Word & 64-bit Data Transfers**: `lb`/`ldsb` sign-extend the loaded byte `[7:0]` to 32 bits; `lbu`/`ldsbu` zero-extend `[7:0]` to 32 bits; `lh`/`ldsh` sign-extend `[15:0]` to 32 bits; `lhu`/`ldshu` zero-extend `[15:0]` to 32 bits; `sb`/`stsb` write `rs2[7:0]` and `sh`/`stsh` write `rs2[15:0]` without clobbering adjacent bytes/halfwords. `ld.64` / `ld.64.a64` load 64 bits into consecutive GPR pair `{rd+1, rd}` (`rd = r_k` with `k <= min(NREGS - 2, 61)`), `sd.64` / `sd.64.a64` store 64 bits from `{rs2+1, rs2}`, and `atom64` / `atoms64` use `{rd+1, rd}`, `{rs2+1, rs2}`, and (for `cmpxchg`) `{rs3+1, rs3}`, without register-index parity restriction.
  - **Alignment & Active-Lane Fault Rules**: Every global memory access enforces natural alignment:
    - 8-bit operations (`lb`, `lbu`, `sb`, including `.a64` forms) require 1-byte alignment (always aligned).
    - 16-bit operations (`lh`, `lhu`, `sh`, including `.a64` forms) require 2-byte alignment (`EA[0] == 0`).
    - 32-bit operations (`lw`, `lw.x`, `sw`, `sw.x`, `atom.<op>`, including `.a64` forms) require 4-byte alignment (`EA[1:0] == 0`).
    - 64-bit operations (`ld.64`, `ld.64.x`, `sd.64`, `atom64.<op>`, including `.a64` forms) require 8-byte alignment (`EA[2:0] == 0`).
    - Any misaligned access raises `GHCI_FAULT_KIND_PERM_FAULT` (`kind 10`, with `FAULT_INFO[20]` distinguishing `0 = Read`, `1 = Write`).
    - Lanes outside `EXEC`, as well as killed or fragment helper lanes on `sb`, `sh`, `sw`, `sd.64`, `atom.<op>`, and `atom64.<op>` (including `.a64` forms), perform no memory access and NEVER trigger alignment or address faults (`sw.x` executes and checks alignment/addressing for all lanes in `EXEC`, including helper and killed lanes).
    - **Loads of Helper and Killed Lanes**: When `CAP_LOAD_EXEC == 1`, the plain loads (`lb`, `lbu`, `lh`, `lhu`, `lw`, `ld.64`, including the `.a64` and `.acq` forms) of a fragment helper lane or a killed lane in `EXEC` make no memory access, never raise a memory fault of any kind (`PAGE_FAULT`, `PERM_FAULT`, a protection fault or a bus error) whatever the address is, and write `0` to `rd` (and to `rd+1` for `ld.64`). When `CAP_LOAD_EXEC == 0`, plain loads execute for every lane in `EXEC` (including fragment helper and killed lanes): each lane reads memory and checks its address like a live lane, returning the loaded value on a valid address and raising the fault of a live lane otherwise (§12.10.2, §16.1). `lw.x` and `ld.64.x` load in every lane in `EXEC`: a helper lane or a killed lane gets the value in memory, and its address is checked like that of any other lane, so a misaligned one raises `PERM_FAULT` and one that is not mapped or not readable raises the fault of a live lane. `lw.x` and `ld.64.x` are thus to the loads what `sw.x` is to the stores, and outside fragment programs, where there are no helper lanes, they differ from `lw` and `ld.64` only in a lane that `kill` has marked. An atomic of a helper lane or a killed lane does nothing and leaves `rd` unchanged. The loads from shared memory (`lds*`) have no such rule: a killed lane in `EXEC` loads like any other, except that when `lds_bytes == 0` and no active lane executes the instruction, a killed lane in `EXEC` running `lds*` raises no fault (§12.6) and writes an undefined value to `rd`. In §12.6 an "active lane" is a lane in `EXEC` that is neither a helper lane nor killed; for `lw.x`, `ld.64.x`, `sw.x`, `texf.x`, `texsz` and the sampling instructions it is every lane that makes the access.
    - **Which Load a Compiler Uses**: A value that a helper lane computes can reach a derivative, an implicit level of detail, an address or a loop's condition of a live lane. In a fragment program a compiler therefore uses `lw.x` or `ld.64.x` for every load whose address it knows to be mapped in the helper lanes as well: scratch memory, the driver's own tables, and uniform and storage buffer words at an offset that is constant or was compared with the size. It uses the plain load where only a live lane is known to have a valid address, such as a pointer that the application computes. 8-bit and 16-bit loads have no `.x` form; `lw.x` of the containing word and a shift do the same.
      *(Erratum for ATG1: `atg_su_lsu`/`atg_su_lds`/`atg_su_tex` execute loads/fetches for all lanes in `EXEC`, so compilers targeting ATG1 guard potentially OOB fragment loads with `r6 != 0 && !killed`.)*
    - **Store Granularity Across Agents**: Every store modifies only the bytes it addresses, as observed by every agent (warps of any Shader Unit, `ROP`, `BLT`, `CP`). When two agents store to disjoint byte ranges (even within the same 32-bit word or cache line), both stores take effect via per-byte write-enable masks (`be`) regardless of cache write-back order.
  - The data cache is not coherent with other agents: use `fence 4`
    (acquire) before reading data that another agent wrote, and `fence 1`
    and `wait` before a result is read by another agent. `end` completes
    the warp's stores. When `CAP_VULKAN_MEMORY_MODEL == 1`, device-scope `.acq` on global `LOAD` invalidates **L1D only** (re-reading coherent lines from Shared L2 without discarding dirty L2 lines), device-scope `.rel` on global `STORE` drains prior stores and flushes **L1D -> Shared L2** before the releasing write becomes visible, `.acq_rel` on global `atom`/`atom64` performs both (`L2` flush/invalidation applies only to queue-family/host scope via `fence` `scope = 11`), workgroup-scope `.acq`/`.rel`/`.acq_rel` on `lds`/`sts`/`atoms`/`atoms64` enforce workgroup-local LDS ordering, and `CAP_VULKAN_MEMORY_MODEL == 1` guarantees `vulkanMemoryModel`, `vulkanMemoryModelDeviceScope`, and `vulkanMemoryModelAvailabilityVisibilityChains`.
  - **Bounds**: a buffer access is an ordinary global access; no hardware
    compares it with the size in a buffer descriptor. A compiler that must
    give `robustBufferAccess` compares the offset with the size itself and
    removes the lane from the access.
  - An atomic needs pages with both READ and WRITE permission, and writes
    the word also when a `cmpxchg` fails (the old value).
  - Accesses of different warps have no order unless `fence` and `bar`, or
    an atomic, make one. `fence imm[2]` invalidates the data cache only, not
    the texture cache or the instruction cache, which `CMD_BARRIER`
    (section 7.3) covers.
  - Within a warp, memory accesses take effect in program order. When
    several lanes of one `sb`/`sh`/`sw` write the same byte/halfword/word, the highest lane wins (writes to distinct bytes/halfwords within the same 32-bit word never clobber each other).
  - The lanes of one `atom`/`atom64` act in lane order. An `atom`/`atom64` is indivisible
    with respect to every other `atom`/`atom64` on the GPU; an ordinary store to
    the same word, from another warp or agent, is not excluded in
    version 1.
- **Scratch memory:** a program whose values do not fit its registers
  keeps some of them in memory of its own warp (section 12.10.2):
  it stores them with `sw.x`, which every lane in EXEC makes (a helper
  lane's or a killed lane's value can still reach a derivative, an
  implicit level of detail, an address or a loop's condition), and reads
  them back with `lw.x`, which gives those lanes their values back (a plain
  `lw` gives them `0`).
- **Shared memory (LDS):** `lds`/`ldsb`/`ldsbu`/`ldsh`/`ldshu`/`sts`/`stsb`/`stsh`/`atoms`/`atoms64` with byte addresses wrapping at the LDS size (the low address bits inside the access size are ignored: `addr[0]` for `ldsh`/`ldshu`/`stsh`, `addr[1:0]` for `lds`/`sts`/`atoms`, `addr[2:0]` for `atoms64`; shared memory has no alignment fault; the address of `atoms`/`atoms64` is `rs1`, without an immediate; `stsb`/`stsh` write only their target byte/halfword without clobbering adjacent bytes); `bar` synchronizes all warps of a
  workgroup regardless of per-lane `EXEC` (`qd*` reads partner lanes regardless of `EXEC`; only lanes in `EXEC` are written). A warp waits at `bar` until every other warp of its workgroup is at a `bar` or has executed `end`; a warp that ended is not waited for. Outside compute, mesh and tessellation control warps `bar` does nothing.
  - Vertex and fragment programs have no shared memory: `lds*`, `sts*` and `atoms*` there do not fault, but read and write undefined words, which may be words that a running workgroup of the same session uses (never those of another session). A compiler does not emit them there.
  - Wrap range:
    - For **CS and MS**, a workgroup's LDS address wraps modulo `lds_bytes` (`GhciPipelineState.compute_lds_and_flags[15:0]`, §8.2; `lds_bytes` must be `0` or a power of two and `lds_bytes <= min(32768, CAP_LDS_SIZE_KB * 1024)`, with non-power-of-two or oversized `lds_bytes` raising `GHCI_FAULT_KIND_INVALID_OP` at `CMD_BIND_PIPELINE`; executing `lds*`/`sts*`/`atoms*` when `lds_bytes == 0` raises `GHCI_FAULT_KIND_INVALID_OP`), so an access never reaches the LDS of another workgroup. An implementation that runs only one workgroup at a time on a Shader Unit may instead wrap at the Shader Unit's whole LDS (`LDS_BYTES`). A program therefore does not use an address at or above `lds_bytes`: what it reads or overwrites there is undefined, but always shared memory of its own workgroup or undefined words. An access that is larger than `lds_bytes` is such an access.
    - For **TCS and TES**, the LDS window is `patch_bytes = tess_state.patch_stride_128b * 128` (§12.10.4), wrapping within `patch_bytes` (`patch_stride_128b == 0` on `lds*`/`sts*`/`atoms*` raises `GHCI_FAULT_KIND_INVALID_OP`).
    - For **GS**, LDS allocation and management are implementation-defined.
  - Session isolation: LDS contents written by a workgroup of one session
    are never readable by a workgroup of another session (for example the
    implementation clears the LDS to zero before a different session's
    workgroup uses it; how this is guaranteed is implementation-defined).
    Within one session, contents may remain between workgroups; the initial
    LDS contents of a workgroup are undefined unless `EXT_CAP_FEATURE2[19]` (`CAP_ZERO_INIT_WORKGROUP_MEM == 1`), in which case hardware deterministically zero-initializes the workgroup's LDS prior to launch.
  - Within a warp, shared-memory accesses take effect in program order;
    when several lanes of one `stsb`/`stsh`/`sts` write the same byte/halfword/word, the highest lane
    wins (writes to distinct bytes/halfwords within the same 32-bit word never clobber each other).
  - The lanes of one `atoms`/`atoms64` act in lane order (a lane sees the words/dwords as
    the lower lanes of the same instruction left them). An `atoms`/`atoms64` is
    indivisible with respect to every other access to shared memory
    (`lds*`, `sts*`, and `atoms*` of any warp of the workgroup).
- **Constant bank:** `lwc rd, imm(rs1)` reads word (rs1 + imm) modulo the
  bank size. `lwc.rel rd, imm(rs1)` (`sub = 1`, `CAP_CONST_BASE`) reads word
  (32 * const_base + rs1 + imm) modulo the bank size. c0-c31 are the words
  32 * const_base + 0..31 as operands; const_base is 0 for a command without
  it (section 8.4). LOAD_CONST and LOAD_CONST_BUFFER (section 7.3) load the bank.

### 12.9 Texture instructions

- `texl`, `texb` and `texf` write R, G, B, A of the texel to rd..rd+3
  (fp32 for float/unorm/snorm formats, raw 32-bit uint/sint bit patterns for integer formats). The coordinates are rs1 (u or x) and rs1+1 (v or y).
- **Single 6-bit `.idx` Descriptor Indexing (Immediate & Dynamic Register Mode)**:
  All six texture instruction families (`texl`, `texg`, `texb`, `texqlod`, `texf`, `texsz`) share one unified 6-bit descriptor index encoding with `w1[31] == 0` (`w1[31] != 0` raises `GHCI_FAULT_KIND_INVALID_OP`):
  - `tex_field[5:0] = {w1[15:14], w1[20:17]}` (`0..63`)
  - `samp_field[5:0] = {w1[30], w1[16], w1[9:6]}` (`0..63`; must be `0` for `texf` and `texsz`)
  - **`w1[21] == 0` (Immediate Mode)**: `tex_field[5:0]` is a static immediate index (`0..63`) into Set `0`'s texture table (`tex_table_va[0] + tex_field * 32`), and `samp_field[5:0]` is a static immediate index (`0..63`) into Set `0`'s sampler table (`samp_table_va[0] + samp_field * 16`). Indices `0..15` keep `w1[15:14]=0`, `w1[30]=0`, `w1[16]=0`.
  - **`w1[21] == 1` (Register Mode, `.idx`)**: `tex_field[5:0]` and `samp_field[5:0]` name general-purpose registers (`r0..r62` only; `>= min(NREGS, 63)` raises `INVALID_OP`; constant bank `c` and system operands cannot be used directly). Hardware reads the low 16 bits of each GPR as `{set_id[2:0] = [15:13], index[12:0] = [12:0]}` (`set_id 0..7`, `index 0..8191`) to address `tex_table_va[set_id] + index * 32` and `samp_table_va[set_id] + index * 16`.
    - When `CAP_NON_UNIFORM_TEX_IDX == 1` (Word 26`[20]`, GHCI 1.1 optional): dynamically **non-uniform** (divergent) `{set_id, index}` values across active `EXEC` lanes are natively supported (hardware iterates across distinct descriptor indices per active lane, enabling `VK_EXT_descriptor_indexing` non-uniform sampled image indexing).
    - When `CAP_NON_UNIFORM_TEX_IDX == 0`: the GPR index value must be uniform across the lanes that take part in the access (for `texf` the live lanes, for the other instructions the lanes in `EXEC` of the quads with a live lane); the values in other lanes do not matter. Otherwise, hardware uses the index of an unspecified active lane in `EXEC` (the first active lane in ATG1's `su/atg_su_tex.v`; the lane may differ between groups of `PHYS_LANES` lanes, and the texture and sampler indices come from the same lane), applies the normal descriptor-table bounds check to it, and does not fault (result registers of lanes in `EXEC` are undefined).
  - **Typed Uniform Texel Buffers (`GhciTextureDescriptor.flags[6] TEXEL_BUFFER == 1`, GHCI 1.1)**:
    - **Permitted Instructions**: Only `texf` and `texf.x` (plain 2D/1D non-`.3` form, `funct7 == 0` or `4`) and `texsz` (`texsz`, `texsz.l`, `texsz.d`, `texsz.s`) may target a descriptor with `flags[6] == 1`. Executing `texl`, `texb`, `texg`, `texqlod`, or any `.3`/`.c` form on a `TEXEL_BUFFER` descriptor raises `GHCI_FAULT_KIND_INVALID_OP` (Kind 1).
    - **`ConstOffset` Rule**: `du`, `dv`, and `dw` (`w1[25:22]`, `w1[29:26]`, `w1[13:10]`) on `texf` targeting a `TEXEL_BUFFER` descriptor MUST be `0` (non-zero raises `GHCI_FAULT_KIND_INVALID_OP`).
    - **Addressing & Out-of-Bounds**: `texf rd, rs1, rs2` ignores `rs1+1` and `rs2`, computes the 64-bit unsigned byte address `base_address + (uint64_t)(uint32_t)rs1 * element_bytes`, decodes the element according to `format`, and applies `component_swizzle`. If `(uint32_t)rs1 >= texel_count` (where `texel_count = ((uint32_t)height << 16) | width`), hardware performs no memory read and returns typed zero-black with alpha 1 without faulting: `(0.0f, 0.0f, 0.0f, 1.0f)` for UNORM/SNORM/SFLOAT/SRGB formats and `(0u, 0u, 0u, 1u)` for UINT/SINT formats.
    - **`texsz` Semantics**: `texsz rd, rs1` writes the 32-bit `texel_count` to `rd` when `rs1 == 0` and writes `0` when `rs1 != 0`; `texsz.l rd` writes `1`; `texsz.d rd, rs1` writes `1`; `texsz.s rd` writes `1` (or raises `GHCI_FAULT_KIND_INVALID_OP` if `CAP_MSAA == 0`).
  - **Out-of-Bounds / Unbound Null Descriptor**: An out-of-bounds texture index (`(i * 2 + 2) > tex_table_size_16b[set]`) or unbound texture table (`tex_table_va == 0`) reads as a null descriptor; an out-of-bounds sampler index (`(j + 1) > samp_table_size_16b[set]`) or unbound sampler table (`samp_table_va == 0`) makes `texl`/`texb`/`texg`/`texqlod` read a null descriptor (`texf` and `texsz*` ignore the sampler tables). A null descriptor returns `0, 0, 0, 0x3F800000` for `texl`/`texb`/`texf`/`texg` regardless of the sampled type, `0` for every `texsz` form, and `0, 0, 0, 0` for `texqlod` *(erratum: ATG1 returns `0, 0, 0, 0x3F800000` for `texqlod` on a null descriptor)*. An all-zero `GhciSamplerDescriptor` is valid (`max_anisotropy` `0` and `1` both mean none).
- **The .3 forms** (funct7 [5]): `texl.3`, `texb.3`,
  `texf.3`, `texg.3.*` and `texqlod.3` take a third coordinate in rs1+2:
  the layer of a 2D array, w (or z) of a 3D image, z of a cube map's
  direction (rs1, rs1+1, rs1+2).  Without it the third coordinate is 0.
  1D arrays put the layer here too (u, 0, layer).
- `texl rd, rs1, rs2`: normalized coordinates; rs2 is the level of detail,
  in mip levels (applies sampler `lod_bias_fx8` and `min_lod`/`max_lod` clamp).
- `texb rd, rs1, rs2`: normalized coordinates; the level of detail comes
  from the quad's coarse derivatives (lane 0 against lane 1 for x + 1 and
  lane 2 for y + 1), plus `rs2` bias and sampler `lod_bias_fx8` (clamped by `min_lod`/`max_lod`). Helper lanes take part, so a
  fragment program keeps them in EXEC up to the texture instruction. The
  coordinates of all four lanes are read whatever EXEC is, so a lane that
  left EXEC takes part with the value its registers hold. A texture
  instruction with an empty EXEC makes no request and writes nothing.
- **Helper and killed lanes**: `texl`, `texb`, `texg`, `texqlod`, `texf.x` and `texsz` run in every lane in `EXEC` of a quad that has at least one live lane (a lane in `EXEC` that is neither a helper lane nor killed). Such a helper or killed lane gets the result that a live lane would get, and what it reads from memory can fault as for a live lane. In a quad without a live lane they read nothing and write `0`; when no quad of the warp has a live lane, the instruction reads no descriptor either and raises no fault of any kind that depends on the descriptor.
- `texf rd, rs1, rs2`: integer texel coordinates and the level in rs2.
  When `CAP_LOAD_EXEC == 1`, a fragment helper lane or a killed lane makes no fetch, raises no fault for it and gets `0` in rd..rd+3; when `CAP_LOAD_EXEC == 0`, `texf` executes for every lane in `EXEC` of a live quad like a live lane (fetching the texel or faulting on an invalid descriptor or address, §16.1).
  `texf.x` (and `texf.3.x`) is the same fetch, made also by the helper and killed lanes in `EXEC`. A compiler uses it in a fragment program wherever it would use `texf`, because a coordinate outside the image does not fault.
  For `.3` array forms, the layer coordinate is an integer for `texf` and float rounded to nearest for `texl`/`texb`/`texg` (clamped to `[0, layers - 1]` for `texl`/`texb`/`texg` only).
  In GHCI 1.1 (`robustImageAccess`), `texf` with an integer coordinate outside `[0, size_l)` in x, y, z, or layer (after texel offsets) or a level outside `[0, mip_levels)` performs no memory read and returns `(0, 0, 0, 1)` in the format's numeric type (with `component_swizzle` applied to the replacement value) without faulting, and `texsz`/`texsz.d` with an out-of-range level returns `0` without faulting. For multisampled images, the sample index is taken modulo `S`. *(Note: ATG1 clamps out-of-range `texf` coordinates/levels/layers to `[0, size_l - 1]` / `[0, mip_levels - 1]` / `[0, layers - 1]` without faulting; compilers targeting ATG1 emit bounds checks for `texf` when `robustImageAccess` is enabled.)*
- `texsz rd, rs1`: writes {height[31:16], width[15:0]} of level rs1 to rd
  only. `texsz.l rd` (immediate 1, no rs1): writes the level count
  (`GhciTextureDescriptor.mip_levels`) to rd. `texsz.d rd, rs1` (immediate 2): writes
  the depth of level rs1 of a 3D image, the layer count of a 2D array, 1
  otherwise (QuerySizeLod's third component).
  `texsz.s rd` (immediate 3, no rs1): writes the sample
  count (`GhciTextureDescriptor.sample_count`: 1, 2, or 4; section 12.11); without
  multisampling (`DEVICE_CAPS[31]`) an ISA fault. Other immediates are ISA faults.
  Because `texsz` is an I-form instruction, its `imm_hi` field `w1[31:22]`
  overlaps `samp_field[5]` (`w1[30]`); `texsz` uses no sampler, so
  `w1[31:22]` (including `w1[30]`), `w1[16]`, and `w1[9:6]` MUST all be `0`
  (non-zero raises `GHCI_FAULT_KIND_INVALID_OP`, §12.6).
- **Texel offsets** (`ConstOffset`): word1 [25:22], [29:26]
  and [13:10] of `texl`, `texb`, `texf` and `texg` (the R forms, whose
  imm_hi and float source modifiers are otherwise unused) are the signed
  offsets du, dv, dw in `-8..7`, added to the integer texel coordinates before the address modes
  (section 8.4). Offsets on a cube map are ignored. Assembly: a last operand `off(du, dv[, dw])`.
- **Supported Formats & Return Values**: Sampled formats are authoritatively governed by §8.5.1. Return values written to `rd..rd+3` depend on format data type:
  - **UNORM formats** (`R8G8B8A8_UNORM`, `B8G8R8A8_UNORM`, `R5G6B5_UNORM_P16`, etc.): return normalized values in $[0.0, 1.0]$ as IEEE-754 fp32.
  - **SNORM formats** (`R8_SNORM`, `R8G8_SNORM`, `R8G8B8A8_SNORM`, `R16_SNORM`, etc.): return normalized signed values in $[-1.0, 1.0]$ as IEEE-754 fp32.
  - **Floating-point formats** (`R16_SFLOAT`, `R32_SFLOAT`, `R16G16_SFLOAT`, `R16G16B16A16_SFLOAT`, `R32G32B32A32_SFLOAT`, etc.): return unconstrained IEEE-754 single-precision float values as stored in memory (without clamping or normalization to [0, 1]).
  - **UINT / SINT integer formats** (`R8_UINT`, `R8_SINT`, `R16_UINT`, `R16_SINT`, `R32_UINT`, `R32_SINT`, RGBA integer formats, etc.): return raw 32-bit unsigned or sign-extended integer bit patterns in `rd..rd+3` (`uint32_t` / `int32_t`), bypassing fp32 conversion.
  - **Missing component expansion**: formats with fewer than 4 components expand missing channels as follows: R-only returns `(R, 0, 0, 1)`, RG returns `(R, G, 0, 1)`, RGB returns `(R, G, B, 1)` (with 0.0f/1.0f for float/unorm/snorm, 0/1 for uint/sint). Depth formats without compare return `(D, 0, 0, 1.0f)`.
  - `texf` (texel fetch by integer coordinates) decodes and returns texel values according to the format rules above (UNORM returns $[0.0, 1.0]$ fp32, SNORM returns $[-1.0, 1.0]$ fp32, SFLOAT returns IEEE-754 fp32, UINT/SINT returns raw integer bit patterns, missing channels expanded to 0/1), but completely bypasses sampler filtering (linear filtering and LOD calculation) and depth comparison.
- **Depth compare**: `texl.c rd, rs1, rs2` and
  `texb.c rd, rs1, rs2` (funct7 [0]) are `texl` and `texb` with the
  reference Dref after the coordinates: rs1+2, or rs1+3 for the .3 forms
  (`texl.3.c`: a 2D array or a cube map). On a depth format whose
  `GhciSamplerDescriptor.compare_enable` is set, each texel's result is 1.0 when `Dref op D` holds
  (op = `GhciSamplerDescriptor.compare_op`, §8.3) and 0.0 otherwise, and the results are
  filtered; rd is the result (0.0 to 1.0), rd+1 and rd+2 are 0, rd+3 is
  1.0. For fixed-point UNORM depth formats (`D16_UNORM`, `X8D24_UNORM_P32`, `D24_UNORM_S8_UINT`), `Dref` is clamped to `[0.0, 1.0]` and quantized to the format's UNORM16 / UNORM24 grid using round-to-nearest-even prior to comparison (per Vulkan §16.3.7); `D32_SFLOAT` / `D32_SFLOAT_S8_UINT` compares directly in IEEE-754 fp32. A `.c` form on a sampler without compare returns the sample without
  compare, while a plain form on a compare sampler compares with `Dref = 0` (hardware undefined/unrecommended usage). The coordinate registers must be
  registers like rs1+1 (an operand past r62, or past the constant words or
  the specials, is an ISA fault). Implementation note: the four or five
  sources take two operand reads per lane group (rs1, rs1+1, rs2; then
  rs1+2, rs1+3).
- **Gather**: `texg.r`, `texg.g`, `texg.b`, `texg.a rd,
  rs1` (`texl` with funct7 [1] set and the component in funct7 [3:2]; no
  rs2) write component C of the four texels of the bilinear footprint of
  level 0 to rd..rd+3 in order: `(i0, j1)`, `(i1, j1)`, `(i1, j0)`,
  `(i0, j0)`. `texg.c rd, rs1` (funct7 0000011, Dref after the coordinates)
  writes the four compare results (1.0 or 0.0) of a compare sampler
  (DrefGather). A depth format without compare gives D for component 0,
  1.0 for 3 and 0 for 1 and 2.  On a 2D array or a cube map the .3 forms.
- **Level of detail query**: `texqlod rd, rs1` (`texb`
  with funct7 0010000; no rs2, no bias) writes to rd the level that would
  be accessed, clamp(lambda, 0, LEVELS - 1), and to rd+1 lambda' (before
  minLod / maxLod), both as fp32 multiples of 1/256; rd+2 and rd+3 are 0
  (the accessed level first, relative to the base level). `texqlod.3` for 3D images and cube maps. On a device with `MAX_MIP_LEVELS == 1` (`CMD_QUERY_CAPS` Word 27`[3:0]`), rd is `0.0` and rd+1 is undefined.
- **Instruction Form Mapping**: Implicit-LOD sampling uses `texb` (with optional bias `rs2`, `zero` otherwise); explicit-LOD uses `texl`; depth-compare variants use `texb.c` / `texl.c`; bilinear gather uses `texg.*` / `texg.c`; integer coordinate fetch uses `texf`; mip-dimension / array-depth / level-count / LOD queries use `texsz` / `texsz.d` / `texsz.l` / `texqlod`. Projective coordinates divide prior to sampling; 1D textures behave as height-1 2D textures; arrayed, 3D, and cube views use `.3` forms; integer texel offsets use the offset fields; gradient-based explicit LOD is compiled via `texsz` + gradient calculation + `texl`.
- **Optional Texture Features & Border Colors**:
  - Integer border colors (`OpaqueWhite`, `CustomTable`) use the texture format's numeric type (integer `1` / integer custom table entries for `UINT`/`SINT` formats).
  - Multisampled images without `DEVICE_CAPS[31]` (`CAP_MSAA`; when present, see §12.11).
  - Per-texel `Offsets` (non-constant gather offsets), per-view `minLod`, anisotropic filtering (`VK_FALSE` in GHCI 1.1), and sparse residency are optional extensions beyond base GHCI 1.x unless reported (`ConstOffset` on `texg` is core).
- **Floating-point texture filtering (`CAP_TEX_FFILT`):**
  Hardware implementations may optionally omit floating-point linear texture filtering (`CAP_TEX_FFILT == 0`), in which case at least the 8-bit `UNORM` formats are filtered. Which other formats can be read at all, even with nearest-neighbor sampling, is in `FMT[id].SAMPLED`: a device may report `0` for the 16- and 32-bit float formats, and the use of such a format raises `GHCI_FAULT_KIND_INVALID_OP`.
  Texture sampling from FP16 and FP32 image formats bypasses linear interpolation, falling back to
  point (nearest) sampling. Hardware reports this feature via `DEVICE_CAPS[25]` (`CAP_TEX_FFILT`)
  and `FMT_OPTIMAL`.

### 12.10 Program Binary Structure & Resource Binding Architecture

#### 12.10.1 Pure Executable Binary Structure
In GHCI 1.x, shader programs are submitted as **pure, raw executable machine code** without any container headers or reflection structures:
- **No Container Header**: Shaders are raw GSI1 machine code without container headers or software interface descriptor tables.
- **Entry Points & Alignment**:
  - Shader stage entry points (`vs_code_va`, `fs_code_va`, `cs_code_va`, `ms_code_va` in `GhciPipelineState`, §8.2) are 64-bit GPU virtual addresses pointing directly to the first 64-bit GSI1 instruction of each stage in session GPU VA.
  - Instructions are 64-bit little-endian, strictly 8-byte aligned in memory.
- **Pipeline & Execution Configuration via PSO / Commands**:
  - All metadata previously stored in container headers is now statically configured through the Pipeline State Object (`GhciPipelineState`, §8.2, dw13–15):
    - **General Register Count (`used_regs`)**: Configured per stage in `GhciPipelineState.shader_resource_limits` (dw13: `used_regs_vs`, `used_regs_fs`, `used_regs_cs`). General register pool provides 63 general-purpose registers (`r0..r62`). Valid `used_regs` values are 1..63. For Mesh shaders (`ms_code_va`), register count is governed by `used_regs_cs`.
    - **Workgroup Dimensions ($X, Y, Z$)**: For compute shaders, local workgroup sizes are encoded in `GhciPipelineState.compute_local_size` (dw14: `[9:0] x`, `[19:10] y`, `[29:20] z`). Hardware physical limits are `min({256, 256, 64}, max_invocations)` and `max_invocations = min(256, 32 * floor(RESIDENT_WARPS / NUM_SU))`.
    - **LDS Allocation**: Shared memory size allocated per workgroup is configured in `GhciPipelineState.compute_lds_and_flags` (dw15: `[15:0] lds_bytes`, `0` or power of two `<= min(32768, CAP_LDS_SIZE_KB * 1024)`).
    - **Execution Flags**: Pipeline features (`[16] fs_centroid`, `[17] fs_depth_export`, `[18] fs_discard`, `[19] fs_side_effects`, `[20] fs_force_early_tests`) are specified in dw15.
    - **Varying Counts & Mappings**: Configured in dw13 (`[31:24] varying_count`) and resolved through the `lda` instruction (§12.10.3) without software interface descriptor tables.

#### 12.10.2 Unified Resource Binding Architecture
GHCI 1.x standardizes on a direct hardware descriptor indexing architecture:
- **Direct Descriptor Table Indexing**:
  - Shaders access buffers, textures, and samplers directly through hardware descriptor tables:
    - Texture (`32`-byte entries, `TABLE_KIND = 0`) and sampler (`16`-byte entries, `TABLE_KIND = 1`) descriptor tables are bound per bind point (`Graphics` vs. `Compute`) to sets `0..7` (`GHCI_MAX_DESCRIPTOR_SETS = 8`) via `CMD_BIND_DESCRIPTOR_TABLE` (`0x23`), specifying `table_va` and `table_size_16b`.
  - Buffer descriptor tables are referenced directly by shaders via addresses loaded into the constant bank (`CMD_LOAD_CONST`) using `lw` / `ld.64` / `.a64` instructions (`base + binding_offset_bytes + element_idx * 16` + dynamic offset).
  - Texture and sampler instructions (`texl`, `texg`, `texb`, `texqlod`, `texf`, `texsz`) use the unified 6-bit `.idx` encoding (`w1[21] I/R`, §12.9) to index Set `0` (`0..63` immediate) or any bound set `0..7` (`0..8191` via GPR `{set_id[2:0], index[12:0]}`).
- **Constant Bank & Push Constants (`c0..c31`, `CMD_LOAD_CONST`)**:
  - The Shader Unit constant register bank provides immediate 1-cycle access to uniforms:
    - Operands 64–95 map directly to constant words $c0..c31$ as source operands in any GSI1 instruction (full 128 bytes total push constants, with no conflict or shadowing from `CMD_BIND_DESCRIPTOR_TABLE`).
    - All constant bank words are readable using the `lwc rd, imm(rs1)` instruction; with `CAP_CONST_BASE`, $c0..c31$ and `lwc.rel` start at the `const_base` of the command (§8.4).
  - Constant data is loaded directly into the constant bank by the command processor using `CMD_LOAD_CONST` (0x2D, `offset_dwords`, `count_dwords`, `data...`) prior to draw or dispatch.
- **Scratch Memory Allocation**:
  - For shaders requiring register spilling, scratch memory is placed below `4 GiB` (`< 0x1_0000_0000`, because `sw.x` uses a 32-bit effective address) — mapped into session GPU VA via `CMD_VM_MAP` when `CAP_MMU == 1`, or placed directly in one contiguous unit-reachable flat range (§11.2, outside permanently reserved `MEM_FW_VRAM`) when `CAP_MMU == 0` — with total size `>= RESIDENT_WARPS * bytes_per_warp`. Shaders calculate per-warp scratch offsets using the `warp` operand ($w \times \text{bytes\_per\_warp}$) and access spill storage via `sw.x` and `lw.x` (the plain `lw` gives helper and killed lanes `0` instead of the value they stored, §12.8). When `CAP_LOAD_EXEC == 0` there is no `lw.x`, and a compiler uses `lw`.

#### 12.10.3 Shader Stage Register & Export Conventions
In GHCI 1.x, shader programs execute as pure binaries without container reflection headers. Hardware execution units (Vertex Fetcher, Shader Unit, Rasterizer, ROP) and shader compilers communicate across stages using the standard calling conventions, hardware register allocations, and export target mappings defined below.

##### 1. Vertex Shader Input Conventions
The Vertex Fetcher (VF) automatically fetches enabled vertex attributes and delivers system built-in values directly into the Shader Unit general-purpose register file (`r0..r62`) prior to launching vertex warps:

- **Vertex Attributes (`attributes[16]`, dw16–31)**:
  - The Pipeline State Object (`GhciPipelineState.attributes[16]`, §8.2 dw16–31) configures up to 16 attribute slots ($i = 0..15$).
  - An attribute slot is enabled when `format != 0` (`GHCI_FMT_NONE = 0x00` indicates an unused/disabled slot; disabled slots perform no memory fetches and write no registers).
  - **Consecutive Register Allocation ABI**:
    - For each enabled attribute slot $i$, vertex attribute data is loaded into $C_i$ consecutive registers starting at base register $base_i$, where $C_i \in [1, 4]$ is the component count defined by the format (the number of colour components in the format name: `4` for `A2B10G10R10_*` and `B8G8R8A8_*`, `3` for `B10G11R11_UFLOAT_P32`; always written in the order R, G, B, A, whatever the order in memory), and $base_i$ is the cumulative component count of preceding enabled slots:
      $$base_0 = 0, \quad base_{i+1} = base_i + C_i \quad (\text{for enabled slots } i)$$
      - The valid components of slot $i$ occupy registers $r[base_i \dots base_i + C_i - 1]$ (mapped via `GHCI_VS_REG_ATTR_COMP(base_i, comp)` / `GHCI_VS_REG_ATTR(base_i, comp)` in `include/ghci_cmd.h`).
      - Unused components for vector types (e.g. padding to `vec4` with default $1.0$ or $0.0$) are synthesized by the shader compiler if required; the hardware VF writes only the $C_i$ valid format components into the register file.
      - **Conversion**: An n-bit `UNORM` component `x` becomes the fp32 value nearest to `x / (2^n - 1)`, and `SNORM` becomes the one nearest to `max(x / (2^(n-1) - 1), -1.0)` (ties to even). `UINT` is zero-extended and `SINT` sign-extended to 32 bits. 16-, 11-, and 10-bit floats convert exactly, including denormals; infinities stay infinities and every NaN becomes `0x7FC00000`. 32-bit components, including `SFLOAT` denormals and NaNs, are copied bit for bit.
      - **Formats without `VERTEX_BUFFER`**: The driver must use an attribute format only when `FMT[id].VERTEX_BUFFER` (§3.2.5) is `1`. With any other nonzero format the bind and the draw are not rejected, but the value of the attribute and the registers of the attributes in the slots after it are undefined, and the device may read the element from the buffer as it does for a valid format (with the same faults).
      - Total register allocation for VF-delivered attributes must satisfy $\sum C_i \le 60$ ($r0..r59$), and `used_regs_vs >= sum(Ci)` (and `used_regs_fs >= 7`, or `>= 10` when `fs_centroid == 1`, when `fs_code_va != 0`), validated at `CMD_BIND_PIPELINE` (`GHCI_FAULT_KIND_INVALID_OP` otherwise). When a vertex shader requires more than 60 attribute components (up to 16 attributes × vec4 = 64 components), the compiler fetches attributes beyond 60 components in the vertex program via `lw` ("vertex pulling", using buffer addresses and strides passed through the constant bank and `vtx_idx`/`inst_idx`; vertex buffer slots with `attribute.format == 0` remain bindable via `CMD_BIND_VERTEX_BUFFERS`). Because register bases depend on all enabled attribute formats, vertex shaders are compiled per pipeline.
  - **Autonomous Hardware Configuration**:
    - When executing `CMD_BIND_PIPELINE`, the Command Processor (CP) scans `PSO.attributes[0..15]`, calculates $base_i$ and $C_i$ for each enabled slot, and autonomously configures the hardware per-attribute destination register and component count state ($base_i, C_i$). Drivers never emit internal state-register writes directly.

- **System Built-in Inputs (`vtx_idx`, `inst_idx`)**:
  - To support independent stage compilation without cross-stage linking, shader built-in inputs can be read directly via native GSI1 system operands in 1 cycle without register consumption:
    - **Operand 120 (`vtx_idx`)**: Vertex index (`uint32`)
      - Non-indexed draw (`CMD_DRAW`): $\text{first\_vertex} + n$
      - Indexed draw (`CMD_DRAW_INDEXED`): $\text{index} + \text{vertex\_offset}$
    - **Operand 121 (`inst_idx`)**: Instance index (`uint32`)
      - Instance sequence value: $\text{first\_instance} + i$
  - **Fixed-Register Compatibility Delivery**:
    - Hardware VF also delivers `vtx_idx` to $r60$ (`GHCI_VS_REG_VERTEX_INDEX`) and `inst_idx` to $r61$ (`GHCI_VS_REG_INSTANCE_INDEX`) when `PSO.shader_resource_limits[7:0]` (`used_regs_vs`) $\ge 62$. If `used_regs_vs < 62`, `r60` and `r61` are not written, and only operands `120` and `121` give the values.
  - **`r62`**: Reserved exclusively for compiler scratchpad / temporary computation (`GHCI_VS_REG_SCRATCH`). Hardware never writes to $r62$.

##### 2. Vertex Shader Output / Export Interface
Vertex shaders write output values to the Post-Transform Buffer (PT) using the `exp rs2, target` instruction. The target operand specifies the 12-bit destination slot in the PT:

| Export Target (`target`) | Mnemonic | Description | Destination PT / Output Destination |
| :---: | :--- | :--- | :---: |
| `0x000` | `POS.x` | Clip-space Position X (`fp32`) | PT Word 0 |
| `0x001` | `POS.y` | Clip-space Position Y (`fp32`) | PT Word 1 |
| `0x002` | `POS.z` | Clip-space Position Z (`fp32`) | PT Word 2 |
| `0x003` | `POS.w` | Clip-space Position W (`fp32`) | PT Word 3 |
| `0x004` | `POINT_SIZE` | Point Size (`fp32`). Ignored in GHCI 1.0 (fixed at 1.0). Not stored in PT. | - |
| `0x005` | `LAYER` | Render Layer (`uint32`, layered rendering) | Primitive Header |
| `0x006` | `VIEWPORT_INDEX` | Viewport Index (`uint32`, multi-viewport) | Primitive Header |
| `0x007` | `PRIMITIVE_ID` | Primitive ID output (`uint32`, Geometry Shader output). A vertex program may export it without a fault, but the value is ignored: operand `113` stays the primitive number. | Primitive Header |
| `0x008 .. 0x00F` | *Reserved* | Reserved by hardware (`exp` to any reserved target or to a target not defined for the current shader stage raises `GHCI_FAULT_KIND_INVALID_OP`, e.g., FS `0x106`/`0x107`/`0x10C+`, VS->`0x100`, non-GS->`0x200`/`0x201`) | - |
| `0x010 + w` ($w = 0..63$) | `VARYING(w)` | Varying output word $w$ ($0 \le w \le 63$) | PT Word $4 + w$ |
| `0x200` | `EMIT_VERTEX` / `EXP_MESH` | GS: emits vertex to primitive buffer. MS: Meshlet primitive/vertex export. Stream Out (Transform Feedback) export requires `Word 19 [4] CAP_STREAM_OUT = 1` | LDS / Stream Out |
| `0x201` | `END_PRIMITIVE` | GS: terminates current primitive strip cut | LDS metadata |

- **Words that are not exported**: a `POS` or varying word that a program does not export for a lane holds an undefined value (`LAYER` and `VIEWPORT_INDEX` read as `0`). When one word is exported more than once, the last value counts.
- **Varying Slot Mapping & Direct Position Access**:
  - User-defined vertex output Location $L \in [0, 15]$, component $c \in [0, 3]$ maps to varying word index $w = 4L + c$:
    $$\text{Target}(L, c) = 0\text{x}010 + 4L + c, \quad \text{PT Word} = 4 + 4L + c$$
  - `GhciPipelineState.shader_resource_limits[31:24]` (`varying_count`) specifies the total number of varying 4-component vectors allocated ($0..16$, covering words $0..63$).
  - **Direct Clip-space Position Access**: PT words $0..3$ store raw clip-space position components ($POS.x, y, z, w$). Fragment shaders can directly access $POS.w$ from PT Word 3 using `lda rd, GSI1_LDA(3, vtx)` without exporting $POS.w$ to varying space, preserving all 64 varying words ($w = 0..63$) exclusively for user attributes.

- **Clip to Window Space Transformation**:
  - Clip Volume: $-w \le x, y \le w$ and $0 \le z \le w$. §12.13 gives the exact edges, which are whole pixels in $x$ and $y$.
  - Perspective Division: Normalized device coordinates $x_d = x/w$, $y_d = y/w$, $z_d = z/w$.
  - Viewport Mapping: Configured via `CMD_SET_VIEWPORT` (§7.3):
    $$x_w = \frac{\text{width}}{2} x_d + \left(x + \frac{\text{width}}{2}\right)$$
    $$y_w = \frac{\text{height}}{2} y_d + \left(y + \frac{\text{height}}{2}\right)$$
    A negative height goes into this formula as it is; nothing else is negated.
    $$z_w = \text{minDepth} + z_d \times (\text{maxDepth} - \text{minDepth})$$
  - Depth Clamp (`PSO.flags[4] = 1`): Disables near/far plane clipping; the depth that is tested and written is clamped to $[\text{minDepth}, \text{maxDepth}]$ (§12.13).
  - **Hardware Polygon Clipping (`CAP_CLIP_POLY`)**: `EXT_CAP_FEATURE[30]`. §12.13 gives the clipping rules, with and without it.
  - **Non-Finite Vertex Positions (`NaN` / `±Inf`)**: If any vertex of a primitive exports a non-finite (`NaN` or `±Inf`) component in clip-space position (`POS.x..w`, targets `0x000..0x003`), the rasterization output for that primitive is **undefined** (it may be discarded or may produce arbitrary fragments), EXCEPT that hardware MUST NOT hang, MUST NOT raise a fault, and MUST NOT write outside the active scissor rectangle or render-target bounds.

- **Primitive Assembly & Provoking Vertex**:
  - Vertex index $k \in \{0, 1, 2\}$ in `lda` instruction corresponds directly to barycentric coordinates $b_k$ (`r0, r1, r2`).
  - Vertex 0 is the authoritative Provoking Vertex (First Vertex convention) for every topology (including triangle `i` of a strip: `v[i]`, independent of odd-triangle winding fix-up). Flat interpolation reads vertex 0. For line primitives, vertex 2 is undefined; for point primitives, vertices 1 and 2 are undefined.

##### 3. Fragment Shader Input Interface
Before a fragment warp commences execution, the hardware rasterizer initializes general-purpose registers:

| Register | Contents | Description |
| :--- | :--- | :--- |
| `r0, r1, r2` | Barycentrics $b_0, b_1, b_2$ | Perspective-correct barycentric coordinates at pixel center (or sample location if `sample_shading` is enabled). For point primitives, `r0, r1` contain `PointCoord` ($s, t$), and `r2` is undefined. |
| `r3` | Depth ($Z$) | Depth value at the same position as `r0..r2` (§12.11, §12.13). |
| `r4, r5` | `FragCoord` ($X, Y$) | Window coordinates $(x + 0.5, y + 0.5)$, or the sample's position under `sample_shading`. |
| `r6` | Sample Mask In | Coverage bitmask ($[3:0]$ for MSAA samples $0..3$). 0 for helper lanes. Without `CAP_MSAA` only bit 0 is used: `1` in a covered lane, `0` in a helper lane (bits `[31:1]` are `0`). Under `sample_shading` (`PSO.flags[11] == 1`), `r6` has a single bit set (the sample being shaded) and `r4, r5` hold that sample's position. |
| `r7, r8, r9` | Centroid Barycentrics | Barycentrics at the centroid (§12.11). Written only when `PSO.compute_lds_and_flags[16]` `fs_centroid` is 1, with any sample count; otherwise their contents are undefined. |

A pipeline that sets one of `PSO.compute_lds_and_flags[24:21]` (`CAP_FS_INPUT_SKIP == 1`, §8.2) has undefined contents in the registers that the bit names (`r0..r2`, `r3`, `r4..r5`, `r6`). `fs_centroid` and `r7..r9` do not depend on these bits.

- **Fragment Built-in Derivation**:
  - `HelperInvocation`: A lane is a helper when `r6 == 0` at entry or `killed` is true.
  - `FragCoord.w` and `noperspective`: `FragCoord.w = rcp(b0 * w0 + b1 * w1 + b2 * w2)` using `lda ... GSI1_LDA(3, k)` (`POS.w` from PT Word 3); `noperspective` interpolation weights are `b_k * w_k / (b0 * w0 + b1 * w1 + b2 * w2)`.
  - `Layer` and `ViewportIndex`: In a fragment program, `lda` of PT word `68` returns the primitive's `LAYER` and of PT word `69` its `VIEWPORT_INDEX` (`0` when the last pre-rasterization stage exported none; the vertex selector `imm[1:0]` / `imm[11:9]` is ignored and assemblers write `0`; *erratum: ATG1 returns `0` for PT words `68` and `69`*). Under multiview (`view_mask != 0`), `view_idx` (operand `126`) provides the active view index, and `lda` of PT word `68` returns the same number.

- **Vertex Attribute Fetching via `lda` (Post-Transform Buffer Access)**:
  - Shaders read per-vertex varying outputs and clip-space position directly from the Post-Transform Buffer (PT) using the standard `lda rd, imm(rs1)` instruction (I-type, `custom-1 funct3 101`).
  - Static and dynamic index fields:
    - `imm[1:0]`: Static vertex index low bits ($0..3$).
    - `imm[8:2]`: PT table word offset (`0..127`: words `0..3` for clip-space position `POS.x..w`, words `4 + w` for varying word `w` in `[0, 63]`, word `68` for `LAYER`, word `69` for `VIEWPORT_INDEX` in fragment shaders [vertex selector ignored]).
    - `imm[11:9]`: Static vertex / control-point index high bits ($[4:2]$). Combined 5-bit static vertex index is `{imm[11:9], imm[1:0]}` ($0..31$).
    - **Dynamic Index Selection via Instruction Sub-Opcode (`w1[17]`)**:
      - **`sub[0] == 0` (Static Index Mode)**:
        The `rs1` field is ignored. The vertex/control point index is statically determined solely by `{imm[11:9], imm[1:0]}` ($0..31$).
      - **`sub[0] == 1` (Dynamic Index Mode, TCS / Dynamic Control Points)**:
        The runtime value of scalar register `rs1` (`r0..r62`) is added dynamically to the immediate vertex index:
        $$\text{effective\_vertex\_id} = (\text{GPR}[rs1] + \{imm[11:9], imm[1:0]\}) \pmod{32}$$
        If `rs1` is encoded as operand 96 (`zero`), the dynamic addition base is 0.
  - In a fragment program a vertex index of `3` or more returns `0`. In a vertex or compute program `lda` returns an undefined value. In dynamic mode a fragment program uses the index of lane `4q` for the four lanes of the quad; in a tessellation control or evaluation program each lane uses its own index.
  - In Fragment Shaders, attribute interpolation evaluates:
    $$V = b_0 \times \text{lda}(w, 0) + b_1 \times \text{lda}(w, 1) + b_2 \times \text{lda}(w, 2)$$
    The hardware has no interpolator: this is ordinary arithmetic, and its precision and order of operations are the compiler's. Two pipelines give the same bits only when they use the same sequence of instructions.
  - In Geometry Shaders, inputs across all vertices of the input primitive ($vtx \in [0, 5]$, covering lines/triangles with adjacency) are read directly via `lda rd, imm(vtx)` (with `sub[0] = 0`).
  - In Tessellation Control Shaders, input patch control points exported by the Vertex Shader are fetched directly from the PT via dynamic `lda rd, imm(rs1)` (with `sub[0] = 1`) or static `lda rd, imm` (with `sub[0] = 0`).

##### 4. Fragment Shader Output / Export Interface
Fragment shaders export final pixel results to the ROP backend using the `exp rs2, target` instruction:

| Export Target (`target`) | Mnemonic | Description |
| :---: | :--- | :--- |
| `0x100 + 16k + c` | `COLOR(k, c)` | Color Attachment $k$ ($0 \le k \le 7$), component $c$ ($0: R, 1: G, 2: B, 3: A$). Targets range `0x100` to `0x173`. |
| `0x104` | `DEPTH` | Exported fragment depth (`fp32`, requires `PSO dw15 [17] fs_depth_export`; a program that exports it without the flag does not fault, but which depth is tested and written is undefined). |
| `0x105` | `SAMPLE_MASK` | Exported sample mask (`uint32`, optional). |
| `0x108 .. 0x10B` | `COLOR0_SRC1(c)` | Dual-source blending second color output for Attachment 0 (components $0..3$). It does not make the lane reach the render output, discarded or not: a program that writes it also writes `COLOR(0, c)`. |

- **Multi-Render-Target Support**: Multi-Render-Target (MRT) exports up to 8 attachments ($k = 0..7$) are part of core hardware rasterization/ROP output and do NOT depend on `DEVICE_CAPS[26]` (`CAP_ROP_PACK`). `CAP_ROP_PACK` solely gates hardware packing for non-blended integer and 32-bit float attachments. Exports targeting unbound color attachments (`image_va == 0` / `format == 0`, including `k == 0`), attachments $k \ge \text{MAX\_MRT}$, or `COLOR0_SRC1` when `CAP_DUAL_SOURCE == 0` (or attachment `0` is unbound) are silently discarded by hardware without reading/writing memory or raising a fault. A discarded export to an attachment `k < MAX_MRT` still makes the lane reach the render output (§12.11), so depth, stencil and occlusion counting work without a colour attachment; an export only to attachments `k >= MAX_MRT` does not.

##### 5. Compute & Shader Stage Built-in Operand Interface
Shaders access workgroup, invocation, grid, and tessellation coordinates directly via native GSI1 ISA operands (§12.3) in 1 cycle, without register consumption:

| Operand Index | Mnemonic | Built-in Definition |
| :---: | :--- | :--- |
| `102` | `lane` | Subgroup / Warp Lane Index ($0..31$) |
| `103` | `warp` | Subgroup / Warp Slot Index |
| `106` | `wgx` | Workgroup ID X |
| `107` | `wgy` | Workgroup ID Y |
| `108` | `wgz` | Workgroup ID Z |
| `109` | `lidx` | Local invocation ID X |
| `110` | `lidy` | Local invocation ID Y |
| `111` | `lidz` | Local invocation ID Z |
| `112` | `lidn` | Linearized local invocation index within workgroup |
| `113` | `prim` | Primitive index (shared across GS, TCS, TES, FS) |
| `115` | `nwgx` | Workgroup grid count X |
| `116` | `nwgy` | Workgroup grid count Y |
| `117` | `nwgz` | Workgroup grid count Z |
| `118` | `oneh2` | Packed FP16 Constant $1.0$ (`0x3C003C00`) |
| `119` | `mask` | Initial per-lane pixel coverage mask at warp entry in fragment warps (`1` for covered lanes, `0` for helper lanes and unused quads; initial `EXEC` in compute and vertex warps; distinct from `EXEC` operand `104`) |
| `120` | `vtx_idx` | Vertex index (Non-indexed: `first_vertex + n`; Indexed: `index + vertex_offset`) |
| `121` | `inst_idx` | Instance index (`first_instance + i`) |
| `122` | `invid` | Geometry / Tessellation Control invocation index |
| `123` | `patch_vtx` | Number of vertices in input patch |
| `124` | `tess_u` | Tessellation Evaluation domain coordinate $u$ |
| `125` | `tess_v` | Tessellation Evaluation domain coordinate $v$ |
| `126` | `view_idx` | `ViewIndex` (`0..31` when `CAP_MULTIVIEW == 1` and `view_mask != 0`; reads `0` otherwise in a graphics warp, undefined outside graphics warps) |
| `127` | *reserved* | Reserved (read 0; domain coordinate $w$ is computed by compiler as $1.0 - u - v$ in triangle domain) |

#### 12.10.4 Mesh, Geometry Shader, and Tessellation Contracts (Optional Extensions)

When enabled via `DEVICE_CAPS` (`CAP_MESH_SHADER`) or Capability Block Word 19 (`CAP_GEOMETRY_SHADER` / `CAP_TESSELLATION`, with limits reported in Word 20 `GHCI_CAP_WORD_STAGE_LIMITS`; `CAP_TASK_SHADER` is reserved `0` and standalone Task shaders are unsupported in GHCI 1.0), drivers and compilers MUST adhere to the following ABI and memory contracts. Binding a 256-byte extended PSO (`GhciPipelineState.flags[16] == 1`, `GHCI_PSO_FLAG_HAS_EXT_STAGES`) or drawing with `GHCI_TOPOLOGY_PATCH_LIST` when the required stage capability (`CAP_GEOMETRY_SHADER` or `CAP_TESSELLATION`) is 0 raises `GHCI_FAULT_KIND_KICK_ABSENT` (Kind 2).

1. **Mesh Shaders (`CAP_MESH_SHADER`)**:
   - Dispatched via `CMD_DRAW_MESH_TASKS` (0x2A), using the core 128-byte `GhciPipelineState` (`ms_code_va` in dw6–7, register limit via `used_regs_cs` in dw13, and workgroup dimensions via `compute_local_size` in dw14).
2. **Geometry Shader ABI & Spill Ring Contract**:
   - **Operands & Exports**: Invocation ID is supplied in GSI1 operand `122` and primitive ID in `113`. For each emitted vertex, the shader writes clip-space position (`0x000..0x003`), system outputs (`0x005` Layer, `0x006` Viewport Index, `0x007` Primitive ID), and varyings (`0x010 + w`) via `exp`, and then commits the vertex with `exp target 0x200` (`EMIT_VERTEX`); strip cuts use `exp target 0x201` (`END_PRIMITIVE`).
   - **PSO Fields & Limits**: Configured via the 256-byte `GhciPipelineStateExt` (`flags[16] = 1`), using `gs_state` (including `input_topology`, `output_stride_words` $1..127$, `max_output_vertices`, and `invocations`). Architectural limit: $\text{max\_output\_vertices} \times \text{output\_stride\_words} \le 1024$ dwords ($4\,\text{KiB}$ per invocation).
   - **Spill Ring Buffer (`geom_spill_va`, `geom_spill_size_bytes`, `geom_spill_stride_bytes`)**:
     - Per-warp footprint: $\text{warp\_footprint} = 32 \times \text{max\_output\_vertices} \times \text{output\_stride\_words} \times 4 \le 128\,\text{KiB}$ (matching `geom_spill_stride_bytes * 32`, 64-byte aligned).
     - Available per-warp LDS allocation: $\text{LDS\_alloc} = (\text{CAP\_LDS\_SIZE\_KB} \times 1024) / (\text{RESIDENT\_WARPS} / \text{NUM\_SU})$.
     - If $\text{warp\_footprint} > \text{LDS\_alloc}$, the driver MUST allocate an off-chip spill ring buffer in GPU VA space satisfying $\text{geom\_spill\_size\_bytes} \ge \text{RESIDENT\_WARPS} \times \text{warp\_footprint}$ (using the maximum $\text{warp\_footprint}$ across active pipelines when sharing a ring). Submitting a malformed PSO with `geom_spill_va == 0` when spilling is required triggers `GHCI_FAULT_KIND_INVALID_OP`.
     - **Forward-Progress Guarantee**: Provided the driver-allocated spill ring satisfies this sizing equation, hardware guarantees strict forward progress without deadlock (newly dispatched warps may stall waiting for ring capacity, but all in-flight warps are guaranteed sufficient space to complete primitive emission and drain).
     - Note: On most hardware configurations, $\text{warp\_footprint}$ exceeds $\text{LDS\_alloc}$, making the off-chip spill ring the primary execution path.
3. **Tessellation ABI (TCS / TES)**:
   - **PSO & Operands**: Configured via `GhciPipelineStateExt.tess_state` (domain, spacing, orientation, control point count) and `GhciPipelineStateExt.tess_state_ext[0]` (`domain_origin`: `0 = UPPER_LEFT`, `1 = LOWER_LEFT`, GHCI 1.1 `VK_KHR_maintenance2`). TCS receives invocation ID in operand `122` and input patch vertex count in `123`; TES receives canonical domain coordinates $u$ in operand `124` (`tess_u`) and $v$ in operand `125` (`tess_v`).
   - **Patch LDS Layout & Instructions**: TCS reads input control points via `lda` and writes/synchronizes patch attributes using `sts` and `bar` (`custom-0 funct3 101`). Standardized relative LDS offsets: `0x000..0x00F` (outer tessellation levels `[4]`), `0x010..0x017` (inner tessellation levels `[2]`), `0x018..0x01F` (patch header), `0x020..0x21F` (per-patch outputs, up to 128 components), and `0x220+` (output control point array at `0x220 + i * cp_stride_words * 4`). `tess_state.patch_stride_128b` ($\text{patch\_bytes} = \text{patch\_stride\_128b} \times 128$) must satisfy `0x220 + output_points * cp_stride_words * 4 <= 16256` (maximum `3928` dwords per patch). TES fetches patch attributes using `lds`, and exports evaluated clip-space position (`0x000..0x003`) and varyings (`0x010 + w`) using `exp` identically to a Vertex Shader.

### 12.11 Multisampling

With `DEVICE_CAPS[31]` (`CAP_MSAA`), the GPU rasterizes with 1, 2, or 4 samples per pixel.
- **Sample Shading**: When `GhciPipelineState.flags[11]` (`sample_shading`) is 1, the rasterizer runs fragment shader invocations per covered sample location (with `FragCoord` and barycentrics computed at each sample). When `sample_shading` is 0, the fragment program executes once per pixel. `r0..r5` are those of the pixel center; `compute_lds_and_flags[16]` `fs_centroid` (PSO dw15 [16]) adds `r7..r9` and changes none of the others.
- **Autonomous State Programming**: In GHCI 1.x, the immutable Pipeline State Object (`GhciPipelineState`, §8.2) and Render Pass Descriptor (`GhciRenderPassDesc`, §8.4) are authoritative; sample count, centroid interpolation, alpha-to-coverage, and sample mask states are configured autonomously by the Command Processor upon `CMD_BEGIN_RENDER_PASS` and `CMD_BIND_PIPELINE`.
- **Resource Descriptor Fields**: Texture and sampler fields follow `GhciTextureDescriptor` and `GhciSamplerDescriptor` (§8.3):
  - `GhciTextureDescriptor.mip_levels`: mip level count (`1..MAX_MIP_LEVELS`).
  - `GhciTextureDescriptor.sample_count`: MSAA sample count (`1, 2, 4`).
  - `GhciTextureDescriptor.format`: `GhciFormat` ID (e.g. `GHCI_FMT_R5G6B5_UNORM_P16` = `0x02`).
  - `GhciSamplerDescriptor.compare_enable` and `compare_op`: depth comparison enable and operator (`0..7`).
  - **ROP vs. TU Stride Roles**: The ROP uses the attachment descriptor's `row_pitch_bytes` as the row stride. The Texture Unit computes the row stride from the normative layout (§8.5.2): $\text{row\_bytes} = \text{roundup}(\text{width}, 2) \times S \times ps$; `GhciTextureDescriptor.row_pitch_bytes` must be `0` or equal to it (§8.3). A multisampled image that is also sampled must therefore use `row_pitch_bytes` $= P_{\text{min}}$ as an attachment.

**Sample locations.** The standard locations: with 1 sample (0.5, 0.5);
with 2 samples, sample 0 (0.75, 0.75), sample 1 (0.25, 0.25);
with 4 samples, sample 0 (0.375, 0.125), 1 (0.875, 0.375), 2 (0.125, 0.625), 3
(0.625, 0.875) inside the pixel. A sample on an edge follows the
tie rule of §12.13, as a pixel centre does.

**Fragment program inputs and outputs** (GSI1; the rasterizer writes the
registers before the warp starts):

| Register | Contents |
| --- | --- |
| r0, r1, r2 | Barycentrics b0, b1, b2 at the pixel centre (or sample location if sample shading active), perspective-correct, relative to the original vertices |
| r3 | Depth at the pixel centre (or sample location if sample shading active), with the depth bias. It may lie outside the depth range of the viewport. With depth clamp and 1 sample it is limited to [0, 1], otherwise it may lie outside [0, 1] too; a program that needs FragCoord.z clamps it to [0, 1] |
| r4, r5 | x + 0.5, y + 0.5 (FragCoord), or the sample's position if sample shading active |
| r6 | The sample mask in: bit s = sample s covered, after the sample mask test and, with `fs_force_early_tests`, only the samples that passed the early tests (bit 0 with 1 sample); 0 in helper lanes. With sample shading, only the bit of the sample being shaded. Without `DEVICE_CAPS[31]` (`CAP_MSAA`), only bit 0 is used: `1` in a covered lane, `0` in a helper lane (bits `[31:1]` are `0`) |
| r7, r8, r9 | With `fs_centroid` (`PSO dw15 [16]`): b0, b1, b2 at the centroid: the pixel centre when it is inside the primitive or the lane is a helper, otherwise the sample of the lowest index that r6 has. With sample shading they equal r0, r1, r2 |

Export targets of a fragment warp: 0x100 + c COLOR0 component c, 0x104
DEPTH (the same depth for every sample), **0x105 SAMPLE_MASK** (the last
value written is ANDed with the lane's coverage; bits at and above the
sample count are ignored). A lane reaches the render output when it
exported any of these; a fragment program without colour outputs exports
all ones to 0x105 (not r3 to DEPTH, which would give every sample the
centre's depth). A compiler emits `movi rT, -1` and `exp rT, 0x105` (with
the entry `EXEC`, since there is no integer all-ones operand; `mone` is -1.0)
only when the shader writes no `SAMPLE_MASK` and has no colour or depth
export; a pipeline without a fragment stage gets a program of these two
instructions.

**Per-sample operations** (in this order, after the fragment program):
coverage = the sample mask the rasterizer wrote to r6 (not a later value
of r6) AND the exported SAMPLE_MASK AND, with alpha to coverage (`PSO flags[10]`), an alpha
to coverage mask; then the depth (and
stencil) test and the colour write per covered sample. A sample's depth
is the exported depth if the lane exported `0x104` (`DEPTH`) with
`fs_depth_export == 1`, or the plane of the primitive at the sample if the lane
did not export `0x104` (depth export is tracked per lane, independently of
whether other lanes of the warp exported `0x104`).
Alpha-to-coverage mask generation is implementation-defined (for example, a hardware implementation may evaluate fixed alpha thresholds such as `0.125`, `0.375`, `0.625`, and `0.875`).

- **Early Fragment Tests vs. Shader Side Effects (`dw15[20:19]`, GHCI 1.1)**:
  - When `PSO.compute_lds_and_flags[20]` (`fs_force_early_tests == 1`), depth, stencil, and depth-bounds tests, their depth/stencil writes, and occlusion sample counting run **before** the fragment program even when `fs_discard == 1` or `fs_side_effects == 1` (`fs_force_early_tests` takes precedence over `fs_side_effects`); lanes that `kill` killed before they wrote a colour, and samples removed by the exported `SAMPLE_MASK` or by alpha to coverage, lose only their colour writes. The combination `fs_force_early_tests == 1 && fs_depth_export == 1` raises `GHCI_FAULT_KIND_INVALID_OP` at `CMD_BIND_PIPELINE`. `sw.x` to scratch memory does not count as a side effect.
  - When `PSO.compute_lds_and_flags[19]` (`fs_side_effects == 1`, shader performs global or image stores or atomics) and `fs_force_early_tests == 0`, early-Z and coarse Hi-Z culling MUST NOT suppress fragment shader execution. (`fs_side_effects` is retained as an informational/future-optimization hint; under GHCI 1.x hardware early rejection is gated solely on `fs_force_early_tests == 1`.)
  - When both `fs_side_effects == 0` and `fs_force_early_tests == 0`, early rejection is NOT performed (preserving unconditional GHCI 1.0 driver compatibility, since GHCI 1.0 drivers never set `fs_side_effects`); early depth/stencil/bounds rejection is permitted ONLY when `fs_force_early_tests == 1`. *(Note: ATG1 runs Late-Z only.)*

**Multisampled images.** A multisampled image is 2D (or a 2D array) with
one level, in linear rows (not tiled). Sample s of pixel (x, y) is at
`base + layer x layer stride + y x row_bytes + (x x S + s) x ps`, where S is the
sample count, ps the pixel size, and `row_bytes` = $P_{\text{min}} = \text{roundup}(\text{width}, 2) \times S \times ps$ (§8.5.2); the base address is aligned to 64 bytes.
The ROP uses the attachment descriptor's `row_pitch_bytes` as the row stride (§8.4), while the Texture Unit computes `row_bytes` from the normative layout (§8.5.2); `GhciTextureDescriptor.row_pitch_bytes` must be `0` or equal to `row_bytes` (§8.3).
Texture slots name the sample count in `GhciTextureDescriptor.sample_count`. `texf rd,
rs1, rs2` of a multisampled slot reads sample rs2 (modulo S) of texel
(rs1, rs1+1), with the layer in rs1+2 for an array (the `.3` form);
`texsz.s rd` (immediate 3, no rs1) writes S. Without `DEVICE_CAPS[31]` (`CAP_MSAA`), `texsz.s`
is an ISA fault (an optional instruction without its capability bit).
`texf` also reads RGB565 (UNORM, a 16-bit texel; R and B divided by 31,
G by 63, rounded to nearest even; (R, G, B, 1)) as `GHCI_FMT_R5G6B5_UNORM_P16` (`0x02`),
so that a multisampled RGB565 colour attachment can be fetched.

**Resolve**: Multisample resolve is executed via automatic render pass resolve (`GhciRenderPassDesc.resolve` for color attachment 0, and `GhciRenderPassDescExt.depth_stencil_resolve` for depth/stencil in GHCI 1.1, §8.4), or explicit `CMD_RESOLVE_IMAGE` (opcode `0x44`, §7.3) for multi-target MRT resolves. Synchronization is performed using `CMD_BARRIER` (0x31) with `GHCI_BARRIER_FLAG_WAIT_IDLE` (`flags[0] = 1`) or `CMD_BARRIER2` (`0x38`), guaranteeing that all prior rendering writes have fully reached memory before the resolve operation commences.

### 12.12 Colour outputs and primitive inputs

Multi-Render-Target (MRT) exports up to 8 attachments are part of core hardware rasterization/ROP output and do not depend on `DEVICE_CAPS[26]` (`CAP_ROP_PACK`). `CAP_ROP_PACK` specifically indicates hardware render-target format packing support for non-blended integer and 32-bit float attachments.

- **Export targets of a fragment warp**: 0x100 + 16k + c is component c
  of colour attachment k (k = 0-7, up to 8 attachments; targets 0x100-0x173, section 12.10.3), 0x104 DEPTH, 0x105 SAMPLE_MASK (section 12.11), 0x108-0x10B
  (a second colour of attachment 0 for dual-source blending, `GHCI_EXP_COLOR0_SRC1`). An
  attachment no lane of the warp exported is not written; in an
  attachment some lane exported, a covered lane that exported another
  target but not this attachment writes undefined values. When a lane
  exports the same colour component, second colour component
  (`0x108..0x10B`), or `DEPTH` (`0x104`) more than once, the last value
  exported by that lane counts.
- **Inputs of a point's fragment warp**: r0 and r1 hold PointCoord (s, t)
  = (1/2 + x_p - x_f, 1/2 + y_p - y_f) at the pixel centre (or sample
  location if sample shading active) (x_p, y_p) for the vertex at (x_f, y_f) (points of size 1); r2 is undefined. A
  compiler that builds the program of a pipeline drawing points reads the
  inputs of vertex 0 with `lda` and does not interpolate them.
- **Inputs of a line's fragment warp**: as a triangle's, with b2 = 0 up
  to rounding.
- **Integer texels** (section 8.5): `texl`, `texb`, `texf` and `texg` of
  an integer format write integer bits (sign or zero extended) to
  rd..rd+3.
- **Integer & Float Render Target Packing (`CAP_ROP_PACK`):**
  When `DEVICE_CAPS[26]` (`CAP_ROP_PACK`) is 1, hardware supports render-target packing for non-blended integer (`UINT`, `SINT`) and 32-bit floating-point attachments. When `CAP_ROP_PACK == 0`, these formats are unsupported as color attachments (`FMT_OPTIMAL` clears `COLOR_ATTACHMENT` for them).

### 12.13 Rasterization

The rules below apply to every point, line, and triangle that §8.2 forms, in this order. "Vertex `0`..`2`" are the vertices of §8.2.

**Clipping**

- **Depth planes**: Without depth clamp (`PSO.flags[4] == 0`) the part of a primitive with `z < 0` or `z > w` is cut off; the planes themselves are inside. With depth clamp nothing is cut by `z`.
- **`w`**: The part with `w <= 0` is always cut off. A device may also cut off the part below a small positive limit (`2^-16` in ATG3).
- **`x` and `y`**: Nothing is drawn outside the rectangle of the viewport. Its four edges, `x` to `x + width` and `y` to `y + height`, have no subpixel precision: a device may move each of them down to a whole pixel (drivers report `viewportSubPixelBits = 0`). This also cuts a wide line or a point that reaches over the edge; no primitive draws outside its viewport.
- **New vertices**: Where a primitive is cut, the depth and the weights of the original vertices are interpolated linearly in clip space. Two primitives that share an edge get the same new vertex on it, so no gap opens between them.
- **Points**: A point is drawn or dropped as a whole by `w` and `z`; its square is then cut by the rectangle of the viewport.
- **Without `CAP_CLIP_POLY`**: A line or triangle is drawn only when no vertex would have to be cut off by `w` or `z` and every vertex has `|x| <= 4w` and `|y| <= 4w`, with a viewport of at most 4096 x 4096 pixels whose center is at most 6144 from the origin in `x` and `y`. Otherwise it is dropped as a whole. Points are not affected. The device does not report a dropped primitive, so a driver that needs correct clipping must use a device with `CAP_CLIP_POLY`.
- **Invalid viewports**: A width or height of `0` draws nothing. A negative width, and any value that is infinite or NaN, gives undefined fragments, but only inside the scissor rectangle and the attachments.

**Window coordinates**

- The position is divided by `w` and mapped by the viewport (§12.10.3) in fp32, one correctly rounded operation at a time. A denormal operand or result may be taken as `0`.
- `x` and `y` are then rounded to the nearest subpixel position (ties to even); facing, coverage, depth, and the barycentrics all use the rounded position. The number of subpixel bits is in §8.6.

**Facing and culling**

- A triangle is counterclockwise when its vertices `0`, `1`, `2` turn counterclockwise on the screen, `y` pointing down. A negative viewport height therefore reverses the facing.
- A triangle of area `0` after the rounding draws nothing. When a triangle was cut, facing and area may be taken from each piece; only a triangle thinner than a subpixel can then show a piece with the other facing.
- Points and lines are always front facing and are never culled.

**Coverage**

- **Triangles**: A sample is covered when it is inside the triangle. A sample exactly on an edge is covered when the edge is a left edge (the inside is to its right) or a horizontal top edge (the inside is below it). Two triangles that share an edge never cover the same sample, and no sample on the edge is missed.
- **Lines**: Always drawn as a parallelogram, with any sample count (drivers report `strictLines = false`). When `|dx| >= |dy|`, its corners are the two end points moved by half the line width up and down; otherwise, left and right. The ends are thus vertical or horizontal, and the width is measured along `y` or `x`, not across the line. The rule for edges is that of triangles.
- **Line width**: Rounded to the nearest 1/256 pixel after the clamp of §8.2 and §7.3. Half of it is rounded down to 1/256 pixel.
- **Points**: The square of size `1` around the rounded position, with the rule for edges of triangles. `POINT_SIZE` (`0x004`) is ignored.
- **Limits**: A sample is kept only when its pixel is inside the scissor rectangle, the rectangle of the viewport, and the framebuffer. The render area is not used (§8.4). `sample_mask` applies with every sample count, bit `0` with one sample. A quad in which nothing is left runs no fragment program.
- Conservative rasterization and programmable sample locations are not supported.

**Depth**

- The depth of a sample is the plane through the three vertices at the position of the sample, plus the bias.
- **Depth bias** (triangles only): `o = m * slope + r * constant`. `m` is the larger of `|dz/dx|` and `|dz/dy|` of the plane. `r` is `2^-16` for `D16`, `2^-24` for `X8D24` and `D24S8`, and `2^(e - 23)` for `D32_SFLOAT` and `D32_SFLOAT_S8_UINT`, where `e` is the exponent of the largest `|z|` of the three window depths. A triangle that was cut may take `m` and `e` from each piece on its own, so the bias of a `D32` format can change by a power of two from one piece to the next. A positive `depth_bias_clamp` limits `o` from above, a negative one from below, and `0` does not limit it. When one of the three values is infinite or NaN, the depth is undefined.
- **Range**: With depth clamp, the depth that is tested and written is limited to the range between `min_depth` and `max_depth`, whichever is larger. Without depth clamp it is not limited: the bias, or a pixel center that is not covered, can move it out of `[0, 1]`. A `UNORM` attachment then takes the nearest end of `[0, 1]`, and a `D32_SFLOAT` attachment keeps the value.
- **Repeatable depth**: Two draws of the same triangle give the same depth, bit for bit, when the state that §12.13 uses is the same. A different scissor rectangle or framebuffer size, and sample shading in only one of the two pipelines, may change the last bits. A driver or application that compares with `EQUAL` between passes keeps these the same.
- The fragment tests use this depth unless the program exports `DEPTH`. A program that changes `r3` does not change it.

**Barycentrics**

- `b0`, `b1`, `b2` belong to the original vertices `0`, `1`, `2`, also after clipping. They are computed in fp32, `b2` as `(1 - b0) - b1`. Outside the primitive (helper lanes, and pixel centers that are not covered) they continue on the same plane, so they can be negative.
- For a line, the values change only along the longer of `x` and `y`.
- A primitive that is cut, and a line, may be drawn in pieces. No sample is covered by two of them, but a pixel on the border of two pieces runs the fragment program once for each, with the samples of that piece in `r6` (with one sample, once as a covered pixel and possibly once more as a helper). "Inside the primitive" in the centroid rule of §12.11 then means inside the piece.
- Registers that this specification does not define for a primitive or pipeline have undefined contents.

**Order**

- A warp holds quads of one primitive only, at most 8. The order of the quads within a primitive is not defined; with sample shading, the samples of one quad run in the order of their indices, from the lowest. The results in the attachments are those of primitive order.

13. The display subsystem (DSQ, modes, events, I2C, and boot display)
-----------------------------------------------------------------------

### 13.1 Overview

A GHCI 1.x device with `DEVICE_CAPS[30]` (`CAP_DISP == 1`) exposes 1 to 7 independent displays (`DISPLAY_COUNT = CMD_QUERY_CAPS Word 23[23:21]`, indexed `0 <= display_id < DISPLAY_COUNT`). All display configuration, mode setting, presentation flips, hardware cursor updates, state/mode queries, event ring setup, and DDC/EDID I2C transactions are driven exclusively through the **primary command ring** via opcodes `0x50..0x59` (§7.2, §7.3). There is no display MMIO register window (`0x200+` is unmapped in GHCI 1.x). All display scanout, DSQ, and flip/VSYNC logic is pure hardware and operates independently of the CP firmware core (`CPFW`, §4.3).

Display capabilities are reported via `CMD_QUERY_CAPS` Words `21..25` and `28..29` (§3.2.5):
- **Word 21 (`GHCI_CAP_WORD_DISP_PCLK_MIN_KHZ`)**, **Word 22 (`GHCI_CAP_WORD_DISP_PCLK_MAX_KHZ`)**: Supported pixel clock range in kHz (`0` if `ARBITRARY_PCLK == 0`).
- **Word 23 (`GHCI_CAP_WORD_DISP_PCLK_INFO`)**:
  - `[15:0]`: Pixel clock tolerance in parts per million (ppm).
  - `[16]`: `ARBITRARY_PCLK` (`1` = arbitrary timings within `LIMITS_H/V` and `MIN_H/V_BLANK` supported; `0` = fixed mode table only via `CMD_DISP_QUERY_MODES`).
  - `[17]`: `TMDS_SCRAMBLE` (`1` = HDMI 2.0 TMDS scrambling supported when `pixel_clock_khz > 340000` kHz, i.e., `> 340 MHz`).
  - `[18]`: `HAS_CURSOR` (`1` = Plane 1 64x64 BGRA8 hardware cursor supported; `0` on a device whose cursor is the 2 bits per pixel form, `CAP_DISP_CURSOR_MONO == 1`).
  - `[19]`: `HAS_SENSE` (`1` = Sink connection / hotplug sense supported).
  - `[20]`: `HAS_I2C` (`1` = DDC / EDID / sink I2C controller supported).
  - `[23:21]`: `DISPLAY_COUNT` (`1..7` when `CAP_DISP == 1`; `0` when `CAP_DISP == 0`).
  - `[31:24]`: `FIXED_MODE_COUNT` (number of fixed modes when `ARBITRARY_PCLK == 0`, `>= 1`).
- **Word 24 (`GHCI_CAP_WORD_DISP_LIMITS_H`)**, **Word 25 (`GHCI_CAP_WORD_DISP_LIMITS_V`)**: `[15:0]` maximum active pixels/lines (`max_hactive`, `max_vactive`), `[31:16]` maximum total pixels/lines (`max_htotal`, `max_vtotal`).
- **Word 28 (`GHCI_CAP_WORD_DISP_MIN_H_BLANK`)**, **Word 29 (`GHCI_CAP_WORD_DISP_MIN_V_BLANK`)**: `[7:0]` minimum front porch, `[15:8]` minimum sync width, `[23:16]` minimum back porch, `[31:24] = 0`.

### 13.2 Display Service Queues (DSQ), Formats, Events, and I2C

#### Three Per-Display Service Queues & Ordering
When CP retires a display packet (`0x50..0x59`) at the head of the primary ring, the packet is validated at **decode time** and enqueued into one of three asynchronous per-display queues (each with minimum depth `GHCI_DSQ_MIN_DEPTH = 8`):

| Queue | Commands | Ordering & Execution Start Rule (per `display_id`) |
| :--- | :--- | :--- |
| **(1) Control Queue** | `CMD_DISP_SET` (`0x50`), `CMD_DISP_SET_MODE` (`0x52`), `CMD_DISP_QUERY_STATE` (`0x53`), `CMD_DISP_QUERY_MODES` (`0x55`), `CMD_DISP_EVENT_SETUP` (`0x56`), `CMD_DISP_I2C_XFER` (`0x57`), `CMD_DISP_QUERY_PLANES` (`0x59`) | Begins only after **all prior display commands across all three queues (`0x50..0x59`)** for the same `display_id` have completed (including flips taken or cancelled and their `GhciFlipRecord` writes completed). All subsequent Control, Primary, and Cursor commands for that `display_id` wait until this Control command finishes. |
| **(2) Primary Plane Queue** | `CMD_FLIP` (`0x51`, `PLANE_CURSOR == 0`), `CMD_DISP_COMMIT` (`0x58`) | Begins only after all prior Control commands and all prior Primary plane `CMD_FLIP`s and `CMD_DISP_COMMIT`s for the same `display_id` have completed (and, when `WAIT_GPU_IDLE == 1`, after prior GPU writes have completed at the L2 point of coherence; see below for L2-cached scanout images). **Does not wait for the Cursor queue.** |
| **(3) Cursor Plane Queue** | `CMD_FLIP` (`0x51`, `PLANE_CURSOR == 1`), `CMD_DISP_SET_CURSOR` (`0x54`) | Begins only after all prior Control commands and all prior Cursor queue commands for the same `display_id` have completed (and, for `CMD_FLIP` with `WAIT_GPU_IDLE == 1`, after prior GPU writes have completed at the L2 point of coherence; see below for L2-cached cursor images). **Does not wait for Primary plane `CMD_FLIP`s.** |

Commands targeting different `display_id` values are completely independent. Implementations may internally use a separate I2C worker/FIFO as long as host-visible execution ordering obeys the three-queue rules above. Because CP only places work into the DSQ and advances immediately (stalling only if the target queue is full), ring execution does not block on VSYNC, GPU idle waits, or slow DDC/EDID I2C buses.

- **`CMD_FLIP` States & `WAIT_GPU_IDLE` Synchronization (`CMD_FLIP` `flags[4]`)**:
  Each `CMD_FLIP` progresses through four states: **queued** (in DSQ) -> **epoch-met** (`done_epoch >= target_epoch`, or immediately if `WAIT_GPU_IDLE == 0`) -> **latched `FB_NEXT`** (at most one per plane inside the Display Controller) -> **taken** (at VSYNC or immediately) or **cancelled** (`value[31] = 1`). Control-queue commands wait until all prior queued, epoch-met, and latched flips for that `display_id` have been taken or cancelled.
  Every GPU write-producing command (draws, dispatches, blits, queries, `CMD_WRITE_MEM`) increments a monotonic CP submission epoch (`submit_epoch`), while pipeline drain / memory completion increments `done_epoch`. `done_epoch` advances strictly in submission order: `done_epoch` reaches `n` only after all memory writes of all write-producing submissions up to epoch `n` have completed at the L2 point of coherence (an out-of-order completion of a later epoch `m > n` does not advance `done_epoch` past `n - 1`; `done_epoch` does **not** flush L2). Aborted or NOP'd submissions (including faulted-session work) still retire their epoch. When `CMD_FLIP` has `WAIT_GPU_IDLE == 1`, CP snapshots `target_epoch = submit_epoch` at `CMD_FLIP` decode time; the DSQ holds execution of that flip until `done_epoch >= target_epoch` (a flip still waiting on its epoch counts as unstarted and is cancelled on `CTRL.RESET`; `CTRL.RESET` sets `done_epoch = submit_epoch`). Because scanout bypasses L2 (§11.5), when L2 is present (`MEM_CACHE_CFG[15:0] != 0`) and the scanout or cursor image resides in L2-cached memory (local VRAM, or UMA host memory with `CAP_MMU == 0` or mapped without `COHERENT`), the driver MUST issue `CMD_BARRIER` / `CMD_BARRIER2` with `FLUSH_L2` (draining the producing work) or `CMD_FENCE` with `HOST_FLUSH == 1` after the producing work and before `CMD_FLIP` (even when `WAIT_GPU_IDLE == 1`); on discrete host memory, UMA without L2, or UMA `COHERENT` pages, `WAIT_GPU_IDLE == 1` alone guarantees visibility to scanout. *(Note: ATG1 advances `done_epoch` without flushing L2 as well, though its `atg_mc.v` routes local-VRAM scanout through L2 as noted in §11.5; issuing `FLUSH_L2` or `HOST_FLUSH == 1` works safely on both GHCI 1.1 and ATG1.)*
  A `CMD_FLIP` with `WAIT_GPU_IDLE == 0` does **not** wait for GPU writes: it can be taken (and the image scanned out) before draws, dispatches, or blits submitted earlier on the ring have written the image. When the image was produced by the GPU, the driver sets `WAIT_GPU_IDLE == 1` (plus `FLUSH_L2` / `HOST_FLUSH == 1` if in L2-cached memory, as above) or first confirms completion explicitly (for example by waiting for a `CMD_FENCE` with `HOST_FLUSH == 1` written after the producing work, or after a preceding `CMD_BARRIER` / `CMD_BARRIER2` that drained the producing work and issued `FLUSH_L2` when L2 may hold the image); `WAIT_GPU_IDLE == 0` is intended for images written by the host CPU or already known to be complete (such as cursor updates).
  `CMD_DISP_COMMIT` follows every rule of this section written for a Plane 0 `CMD_FLIP` with `VSYNC_WAIT`: the four states, the epoch snapshot, L2 flushing (of both video planes as well), the record, cancellation, and `HALTED` / `FAULTED` / `CTRL.RESET`. A packet that names both planes is taken or cancelled as one.
  For `GhciFlipRecord`, `value` is written last (after `frame_count` and `timestamp`), or the entire 16-byte record is written as one atomic bus transaction.
- **Physical Address Space & Alignment**:
  Display scanout (`CMD_FLIP.base`) bypasses MMU translation to guarantee deterministic real-time scanout without TLB miss penalties. `base` must be 64-byte aligned (`[5:0] == 0`). For Plane 0 (Primary), `stride_bytes` must be `> 0` and 64-byte aligned (`[5:0] == 0`), and `scanout_format` must have `FMT_SCANOUT == 1` (§8.5); minimum stride for active width is **not** checked by hardware (short stride behavior is undefined rather than faulting). A Primary plane `CMD_FLIP` that changes `scanout_format` or `stride_bytes` takes effect atomically during blanking (at VSYNC for `VSYNC_WAIT`, or immediately per `IMMEDIATE`); the driver is **not** required to disable scanout (`ENABLE = 0`) to change scanout format. For Plane 1 (Cursor), `stride_bytes` must be `0`, and `scanout_format` selects a fixed 64x64 image: `0` = BGRA8 premultiplied alpha, 256 bytes per row (`HAS_CURSOR == 1`), `1` = 2 bits per pixel, 16 bytes per row (`CAP_DISP_CURSOR_MONO == 1`, §13.5). The cursor is composited over Plane 0 and the underlay, clipped at screen edges, and hidden when `TEST_PATTERN == 1`.
- **Display Units Outside Quiesce, Protected Scanout & Fault Semantics**:
  Display scanout reads are not counted by `STATUS.MC_IDLE` and are not stalled by quiesce. A display scanout read error outputs black for the affected scanline, records at most one `GHCI_DISP_ERR_SCANOUT_READ` (`1`) event per frame if the event ring is enabled, and never triggers a device or session fault. When `CAP_DISP_PROTECTED == 0` (`Word 18[24] == 0`), the Display Controller never outputs the contents of a `PROTECTED` physical page. The test is made when a flip would be taken, on the page containing `base` (for `CMD_DISP_COMMIT`, on the pages containing `primary_base`, `luma_base` and `chroma_base` of the planes it changes): if one is `PROTECTED`, the flip is not taken and completes as cancelled (`GhciFlipRecord.value[31] = 1`), one `DISP_ERROR` event with payload `5` (`GHCI_DISP_ERR_PROTECTED_SCANOUT`) is recorded if events are enabled, and the previous image stays on screen. Any other scanout or cursor read that reaches a `PROTECTED` page outputs black for that scanline and is reported as a scanout read error (at most one `SCANOUT_READ` event per frame).
- **Scanout Pixel Interpretation & Output Protocol**:
  Scanout sends stored component codes unchanged (no sRGB-to-linear or gamma LUT: `*_SRGB` and `*_UNORM` formats produce identical wire output). Alpha bits of Plane 0 (`A` in `R8G8B8A8`/`B8G8R8A8`/`A2B10G10R10`) are ignored, except where `CMD_DISP_COMMIT` set `ALPHA_PREMULTIPLIED` (§13.4). `R5G6B5` is expanded to 8 bits per channel by MSB bit replication (`{c[4:0], c[4:2]}` / `{c[5:0], c[5:4]}`); in GHCI 1.x the link carries 8 bits per component, and `A2B10G10R10` is truncated to the top 8 bits per channel. Zero-copy scanout of a sampled `R5G6B5` image requires a row size that is a multiple of 64 bytes (`ROW_ALIGN_64B == 1` is one way to get it) in GHCI 1.1, or `roundup(width, 8)` being a multiple of `32` on ATG1. The wire output is DVI 1.0 8b/10b TMDS RGB (with HDMI 2.0 LFSR scrambling when `TMDS_SCRAMBLE == 1` and `pixel_clock_khz > 340000`, without InfoFrames or HDR metadata in GHCI 1.x). When `TMDS_SCRAMBLE == 1` and `pixel_clock_khz > 340000`, the HDMI 2.0 TMDS clock channel runs at `1/4` of the pixel clock (`1/40` bit-clock ratio, matching SCDC `TMDS_Config` `0x20 = 0x03`, `Scrambling_Enable | TMDS_Bit_Clock_Ratio`); the driver MUST enable scrambling and the `1/40` clock ratio in the sink via `CMD_DISP_I2C_XFER` (SCDC) before `CMD_DISP_SET(ENABLE = 1)` if the sink requires SCDC, and clear `0x20 = 0x00` when switching back to `<= 340000` kHz.

#### Decode-Time vs. DSQ Runtime Error Model
- **Decode-Time Errors** (detected immediately by CP when decoding `0x50..0x59`, raising `GHCI_FAULT_KIND_*` before DSQ enqueue):
  - `CAP_DISP == 0` -> `GHCI_FAULT_KIND_KICK_ABSENT` (Kind 2).
  - Packet in secondary ring (`CMD_EXECUTE_COMMANDS`) -> `GHCI_FAULT_KIND_PROT_FAULT` (Kind 6).
  - Packet length mismatch (`header.dwords` != expected) -> `GHCI_FAULT_KIND_BAD_REG` (Kind 3, §7.1).
  - Reserved flags, `display_id >= DISPLAY_COUNT`, `HAS_CURSOR == 0` and `CAP_DISP_CURSOR_MONO == 0` on cursor ops, `HAS_I2C == 0` on `0x57`, unaligned PA / `base` / `stride_bytes`, `CMD_FLIP` (`flags[31:6] != 0`, input `value[31] != 0`, `scanout_format[31:8] != 0`, `scanout_format` missing `FMT_SCANOUT`, cursor `stride_bytes != 0`, a cursor `scanout_format` that the device does not have or its `base` alignment, `base` outside valid PA range, `RECORD_IRQ == 1 && RECORD_ENABLE == 0`), `CMD_DISP_SET_CURSOR` (`ctrl[31:1] != 0`), `CMD_DISP_QUERY_STATE` (`dst_bytes < 128` or not a multiple of 64), `CMD_DISP_QUERY_PLANES` (`dst_bytes < 64` or not a multiple of 64), `CMD_DISP_COMMIT` (a reserved bit or a field that must be `0`, an odd `src_pos` or `src_size`, an alignment, a stride, a format, `matrix` or `layout` that is not supported, a size or a scale beyond `GhciDisplayPlaneCaps`, `src_size != dst_size` where the plane does not scale, `ALPHA_PREMULTIPLIED` or `OVER_PRIMARY` where its bit in `plane_flags` is `0`, or a byte of either image outside the valid PA range), `CMD_DISP_EVENT_SETUP` (`ring_cfg[31:21] != 0`, `ENABLE == 1` with `capacity_entries < 2` or non-power-of-2, `ENABLE == 0` with `capacity_entries != 0`), `CMD_DISP_I2C_XFER` (`xfer_bytes` outside `1..256`, `addr_cfg[7] != 0` or `[31:24] != 0`, `reg_offset != 0` when `HAS_OFFSET == 0`, `segment != 0` when `HAS_SEG == 0`), or non-zero `comp_val[63:56]` on `0x50/0x52/0x53/0x55/0x57/0x59` when `COMP_WRITE == 1` -> `GHCI_FAULT_KIND_INVALID_OP` (Kind 1).
- **DSQ Runtime Errors** (occur asynchronously after enqueue; reported in 64-bit completion writeback `[63] cancel | [62:56] comp_status | [55:0] comp_val[55:0]` and command-specific output buffers, never as CP faults):
  - `CMD_DISP_SET(ENABLE = 1)` attempted when no valid mode is active: leaves `ENABLE = 0` and writes completion `comp_status = 1 (INVALID_STATE)`.
  - `CMD_DISP_COMMIT` with `UNDERLAY_ENABLE == 1` when no valid mode is active, when the active mode does not meet the timing conditions of §13.4, when `dst` reaches beyond the display and `plane_flags[4]` (`CLIP`) is `0`, or when Plane 0 has no image (`HAS_IMAGE == 0`) and `PRIMARY == 0`: neither plane changes, the commit completes as cancelled (`GhciFlipRecord.value[31] = 1`), and one `DISP_ERROR` event with payload `7` (`GHCI_DISP_ERR_PLANE_LIMIT`) is recorded if events are enabled.
  - `CMD_DISP_SET_MODE` (`CHECK_ONLY == 0`) attempted while `ENABLE == 1`: writes `GhciDisplayModeDesc.status = 2 (ENABLED)` and completion `comp_status = 1 (INVALID_STATE)`.
  - Invalid or unsupported mode descriptor: writes `GhciDisplayModeDesc.status = 1 (UNSUPPORTED)` or `3 (INVALID_DESC)`.
  - I2C NACK, bus error, or `> 25 ms` SCL-low/clock-stretch timeout (SMBus `tTIMEOUT`, `GHCI_DISP_MAX_I2C_TIMEOUT_MS = 25`, 100 kHz standard bus rate): writes `GhciDisplayI2cBufHeader.status` (`1` NACK, `2` BUS_ERROR, `3` TIMEOUT) and `bytes_done`. Legacy sinks NACK the E-DDC segment pointer (`0x30`), so drivers use `HAS_SEG` only for `segment >= 1`.
  - Completion writeback / record write / output buffer write error: raises display event `GHCI_DISP_EVENT_DISP_ERROR` (`2` `FLIP_RECORD_WRITE`, `3` `COMP_WRITE`, `4` `OUTPUT_WRITE`). An event-ring DMA write error sets `GhciDisplayState.event_status[1]` (`EVENT_RING_WRITE_ERROR`, sticky until cleared by the next `CMD_DISP_EVENT_SETUP` or `CTRL.RESET`) and disables the event ring (`ENABLE = 0`, so `event_status[0]` `EVENT_RING_ENABLED` then reads `0`).

#### Mode Validation Rules, Guarantees & `CHECK_ONLY` Consistency
`CMD_DISP_SET_MODE` validates `GhciDisplayModeDesc` against the capabilities reported in `CMD_QUERY_CAPS` Words `21..25` and `28..29` (§3.2.5, §13.1). GHCI 1.x supports progressive scanout only:

| Check | Condition | Failure `status` |
| :--- | :--- | :---: |
| Descriptor size & reserved fields | `struct_bytes == 64`, `flags[31:2] == 0` (progressive only), `reserved[0..5] == 0` | `3` (`INVALID_DESC`) |
| Non-zero active & monotonic timing | `pixel_clock_khz > 0`, `1 <= hactive <= hsync_start < hsync_end <= htotal`, `1 <= vactive <= vsync_start < vsync_end <= vtotal` | `3` (`INVALID_DESC`) |
| Horizontal limits & minimum blanking | `hactive <= max_hactive`, `hsync_start - hactive >= min_hfp`, `hsync_end - hsync_start >= min_hsync`, `htotal - hsync_end >= min_hbp`, `htotal <= max_htotal` | `1` (`UNSUPPORTED`) |
| Vertical limits & minimum blanking | `vactive <= max_vactive`, `vsync_start - vactive >= min_vfp`, `vsync_end - vsync_start >= min_vsync`, `vtotal - vsync_end >= min_vbp`, `vtotal <= max_vtotal` | `1` (`UNSUPPORTED`) |
| Pixel clock / fixed mode table | If `ARBITRARY_PCLK == 1`: `pclk_min_khz <= pixel_clock_khz <= pclk_max_khz`. If `ARBITRARY_PCLK == 0`: `(pixel_clock_khz, hactive..vtotal, flags)` matches an entry returned by `CMD_DISP_QUERY_MODES` | `1` (`UNSUPPORTED`) |

- **Normative Acceptance Guarantee**: Any `GhciDisplayModeDesc` satisfying all rows of the table above **MUST** be accepted with `status = 0 (OK)` when `CMD_DISP_SET_MODE` runs while `ENABLE == 0` (and `actual_pclk_khz` MUST lie within the pixel clock tolerance, in ppm, reported in Capability Block Word 23 `[15:0]` (§3.2.5), of `pixel_clock_khz`).
- **`CHECK_ONLY` Consistency**: Calling `CMD_DISP_SET_MODE` with `CHECK_ONLY == 1` evaluates the exact same descriptor and clock constraints and produces the **identical** `status` and `actual_pclk_khz` as calling `CHECK_ONLY == 0` while `ENABLE == 0` (except `CHECK_ONLY == 1` never returns `status = 2 (ENABLED)` and never modifies live display state).

#### Lifecycle Interaction Matrix (`HALT`, `FAULTED`, `CTRL.RESET`)
During **`HALTED`** (`CTRL.HALT = 1`) and **`STATUS.FAULTED`**, the display subsystem **performs no memory writes** (scanout reads continue):

| Lifecycle Event | Accepted Pending Flips Inside DC (`FB_NEXT` / Cursor) | Unstarted Commands Queued in DSQ (`0x50..0x59`) | In-Flight `I2C_XFER` (`0x57`) / `SET_MODE` (`0x52`) |
| :--- | :--- | :--- | :--- |
| **`CTRL.HALT` (`HALTED`)** | Already-accepted pending flips inside DC continue to be taken at VSYNC; their 16-byte `GhciFlipRecord` writes (and `RECORD_IRQ`) are **held until CP leaves `HALTED`** (`HALT = 0`). | **Held in DSQ without dispatching** (no memory writes while halted); resume when `HALT = 0`. | In-flight I2C completes to `STOP` (bus released); **result buffer (`buf_pa`) and completion writes (`comp_pa` / `COMP_IRQ`) are held until `HALT = 0`**. |
| **`STATUS.FAULTED`** | Scanout and already-accepted pending flips inside DC continue; `GhciFlipRecord` writes are deferred until recovery (`CTRL.RESET` or post-reset). | **Frozen in DSQ**, then cancelled with cancel writebacks on the subsequent `CTRL.RESET = 1`. | In-flight I2C completes to `STOP` (bus released) with **no memory write while `FAULTED`**; its **actual result** (`GhciDisplayI2cBufHeader.status`, `bytes_done`, read data, and the completion write without the cancel bit) is written after recovery (after `CTRL.RESET` finishes), because the transfer already took effect on the bus. |
| **`CTRL.RESET = 1`** | **Continue and are taken at VSYNC**; their 16-byte `GhciFlipRecord` writes complete after reset finishes. Live scanout (`ENABLE`, active timing, active Plane 0/1 images, cursor pos/visibility) continues untouched. | **All cancelled and discarded** before `CTRL.RESET` self-clears:<br>・`CMD_FLIP`, `CMD_DISP_COMMIT` (`RECORD_ENABLE==1`): `GhciFlipRecord.value \|= 0x80000000` (`last_flip_cookie_*` updated with `[31]=1`, `RECORD_IRQ` raised if set).<br>・`CMD_DISP_SET_MODE`: `mode_pa + 0x1C` written `status = 4 (CANCELLED)`.<br>・`CMD_DISP_I2C_XFER` (not yet started): `buf_pa + 0x00` written `status = 4 (CANCELLED), bytes_done = 0`.<br>・`0x50, 0x52, 0x53, 0x55, 0x57, 0x59` (`COMP_WRITE==1`): `comp_pa` written `comp_val \| (1ULL << 63)`.<br>・`0x56` (`COMP_WRITE==1`): `comp_pa` written `0x8000000000000000ULL`.<br>Event ring is disabled (`ENABLE = 0`) and next event `seq` resets to `1`.<br>A Control-queue command submitted after the reset (for example `CMD_DISP_QUERY_STATE`) starts and completes only after all flips accepted by the DC before the reset have been taken or cancelled and their `GhciFlipRecord` writes have completed. | Active I2C (already started, including one that finished to `STOP` while `FAULTED`) completes normally through `STOP` (never aborted mid-byte) and writes its **actual result** (`status`, `bytes_done`, completion without the cancel bit); cancellation values are written only for I2C commands that had not started. Any in-flight `SET_MODE` with `CHECK_ONLY == 0` aborted by `CTRL.RESET` leaves **no active valid mode** and writes `status = 4 (CANCELLED)` + completion cancel bit; an aborted `CHECK_ONLY == 1` completes as `CANCELLED` and leaves the live mode untouched. |

**Display events during `HALTED` and `FAULTED`** (event ring, `GhciDisplayEventRecord`):
- `VSYNC` events occurring while `HALTED` or `FAULTED` are discarded and do not consume a `seq` (periodic events are not accumulated).
- `HOTPLUG`, `UNDERFLOW`, and `DISP_ERROR` occurring while `HALTED` are latched internally, at most one per event type (`HOTPLUG` keeps the latest `connected` state). When CP leaves `HALTED` (`HALT = 0`), each latched event whose type is enabled is written to the event ring (if `EVENT_RING_ENABLED == 1`) with the next normal `seq`.
- Events occurring while `FAULTED` are not replayed: the only recovery is `CTRL.RESET`, which disables the event ring. After recovery the driver re-reads the current display state with `CMD_DISP_QUERY_STATE` (`CONNECTED`, `UNDERFLOW`) before re-enabling the event ring.

#### Enable / Disable / Reset State Transitions & Plane Preservation
- **Unset Mode State**: When no valid mode is configured (after power-on / hardware reset, after `CMD_DISP_SET(RESET = 1)`, or after an in-flight `CMD_DISP_SET_MODE` is cancelled by `CTRL.RESET`), `GhciDisplayState.active_mode` (`0x40..0x7F`) reports `struct_bytes = 64`, `mode_id = 0xFFFFFFFF`, and all other fields `0`.
- **Flip Behavior When `ENABLE == 0`**:
  - Both a **Plane 0** `CMD_FLIP` and a **Plane 1 (Cursor)** `CMD_FLIP` submitted while `ENABLE == 0` are taken **immediately** (Plane 0 updates `active_fb_base`, `active_fb_stride_bytes`, `scanout_format`, sets `HAS_IMAGE = 1`; Plane 1 updates the cursor image address and sets `HAS_CURSOR_IMAGE = 1`; both write `GhciFlipRecord` if enabled and raise `IRQ_DISPLAY` if `RECORD_IRQ == 1`), so a driver can preload both primary and cursor framebuffers before turning scanout on.
- **`ENABLE` Transition `1 -> 0` and `1 -> 1`** (`CMD_DISP_SET`):
  - `1 -> 0` stops scanout at frame end and **preserves** both `HAS_IMAGE` (active Plane 0 address/stride/format) and `HAS_CURSOR_IMAGE` (plus cursor position/visibility). (Because Control-queue commands only start after all prior flips have completed and later flips queue behind them, no prior flip is pending when `CMD_DISP_SET` runs.)
  - `1 -> 1` is a no-op except that `TEST_PATTERN` takes effect at the next frame boundary.
  - The completion of `CMD_DISP_SET(ENABLE = 0)` (the `comp_pa` write and `COMP_IRQ`) and the start of the next Control-queue command occur only **after** scanout has stopped and every issued scanout and cursor memory read has completed (the display DMA is idle). After observing the completion, the driver may free or reuse the memory of the previously scanned-out images.
- **`ENABLE` Transition `0 -> 1`** (`CMD_DISP_SET` with `ENABLE == 1`):
  - If no valid mode is currently configured, `ENABLE` remains `0` and completion writeback reports `comp_status = 1 (INVALID_STATE)` (no GPU fault).
  - If a valid mode is configured, starts scanout on the next frame boundary and clears sticky `UNDERFLOW`. If `HAS_IMAGE == 1`, scanout displays the preserved Plane 0 image; if no Plane 0 image has ever been taken (`HAS_IMAGE == 0`), scanout proceeds and outputs black (`TEST_PATTERN == 1` outputs the test pattern). If `HAS_CURSOR_IMAGE == 1` (even when `CURSOR_VISIBLE == 0`), hardware reloads the 64x64 cursor image, in the format it was taken with, from the preserved `active_cursor_base` upon `ENABLE 0 -> 1`; a driver that freed the previous cursor buffer after `ENABLE = 0` MUST either issue `CMD_DISP_SET(RESET = 1)` or preload a valid cursor buffer via Plane 1 `CMD_FLIP` before re-enabling.
- **Soft Display Reset (`CMD_DISP_SET` with `RESET == 1`)**:
  - If `RESET == 1` and `ENABLE == 1` are both set, `RESET` is applied before `ENABLE` (so `ENABLE` fails with `INVALID_STATE` because `RESET` clears the active mode).
  - Disables scanout (`ENABLE = 0`), clears `TEST_PATTERN = 0`, resets `frame_count = 0`, hides the cursor (`CURSOR_VISIBLE = 0`), clears both `HAS_IMAGE = 0` and `HAS_CURSOR_IMAGE = 0` (`active_fb_base = 0`, `active_fb_stride_bytes = 0`, `active_cursor_base = 0`), and resets `active_mode` to the unset state (`struct_bytes = 64`, `mode_id = 0xFFFFFFFF`, all other fields `0`) (no prior flip is pending when `CMD_DISP_SET` runs).
  - Just like `CMD_DISP_SET(ENABLE = 0)`, the completion of `CMD_DISP_SET(RESET = 1)` (the `comp_pa` write and `COMP_IRQ`) occurs only **after** scanout has stopped and every issued scanout and cursor memory read has completed (the display DMA and cursor loader are idle). A single `CMD_DISP_SET(RESET = 1)` is therefore sufficient (without a preceding `ENABLE = 0`) to guarantee that previously scanned-out Plane 0 and Plane 1 buffers are no longer read and will not be reloaded on a future `ENABLE 0 -> 1`. Soft display reset does **not** alter the display event ring configuration (`EVENT_RING_ENABLED`, ring address, capacity, enable mask, or next event `seq`).
- **Underlay and State Transitions**: The underlay is removed by `CMD_DISP_SET` with `ENABLE == 0` or `RESET == 1` (the completion is written only after its last memory read), by `CMD_DISP_SET_MODE` (`CHECK_ONLY == 0`) that succeeds, and by hardware reset; it does not return when scanout is enabled again. It continues across `CTRL.HALT`, `STATUS.FAULTED` and `CTRL.RESET` like Plane 0. The underlay and the cursor are hidden while `TEST_PATTERN == 1`. A Plane 0 `CMD_FLIP` does not change the underlay, but it makes the alpha of Plane 0 ignored, so an underlay without `OVER_PRIMARY` is not visible until the next `CMD_DISP_COMMIT` with `ALPHA_PREMULTIPLIED`.
- **Reclaiming a Replaced Primary Framebuffer**:
  - Because `VSYNC_WAIT` flip take occurs at VSYNC start while scanout DMA latches the new base at back-porch start (and an `IMMEDIATE` flip takes mid-frame while the current frame is still scanning out the previous framebuffer), the previous Plane 0 framebuffer is guaranteed to have no remaining scanout reads once the **next VSYNC after the replacement flip's take** occurs (or immediately upon completion of `CMD_DISP_SET(ENABLE = 0)` or `CMD_DISP_SET(RESET = 1)`). The memory of a replaced or removed underlay image is reclaimed by the same rule. A Plane 1 cursor buffer is read once into hardware BRAM before its `CMD_FLIP` is taken and is not re-read during active scanout (except on an `ENABLE 0 -> 1` transition while `HAS_CURSOR_IMAGE == 1`, see above).

#### Host Panic Scanout Constraints
Display scanout continues displaying the last-taken image across `CTRL.HALT` (`HALTED`), `STATUS.FAULTED`, and `CTRL.RESET` (including GPU resets). During a host panic, the host CPU can draw directly to the currently displayed scanout image **only if** that image resides in host memory, **or** resides inside the host-visible local memory window (`MEM_WINDOW_SIZE > 0`) while the window is open (`MEM_WINDOW_CTRL.ENABLE == 1`). The display controller supports scanning out images directly from host memory. The host determines the physical address, stride, and format of the currently displayed image from `CMD_DISP_QUERY_STATE` (`active_fb_base`, `active_fb_stride_bytes`, `scanout_format`) or from the last completed `CMD_FLIP` remembered by the driver.

#### Data Structures (`include/ghci_cmd.h`)
- **`GhciDisplayModeDesc` (64 bytes, 64B aligned)**:
  `0x00` `struct_bytes` (`64`), `0x04` `pixel_clock_khz`, `0x08` `hactive` (`u16`), `0x0A` `hsync_start` (`u16`), `0x0C` `hsync_end` (`u16`), `0x0E` `htotal` (`u16`), `0x10` `vactive` (`u16`), `0x12` `vsync_start` (`u16`), `0x14` `vsync_end` (`u16`), `0x16` `vtotal` (`u16`), `0x18` `flags` (`[0]` `HSYNC_POS`, `[1]` `VSYNC_POS`), `0x1C` `status` (`0` OK, `1` UNSUPPORTED, `2` ENABLED, `3` INVALID_DESC, `4` CANCELLED), `0x20` `actual_pclk_khz`, `0x24` `mode_id` (output; `0xFFFFFFFF` for arbitrary), `0x28..0x3F` `reserved[6]` (`0`). On `CMD_DISP_SET_MODE`, input `status`, `actual_pclk_khz`, and `mode_id` are ignored.
- **`GhciDisplayModesHeader` (64 bytes, 64B aligned, `CMD_DISP_QUERY_MODES` output)**:
  `0x00` `total_modes` (`u32`, total fixed modes for this display; `0` when `ARBITRARY_PCLK == 1` and `FIXED_MODE_COUNT == 0`), `0x04` `returned_modes` (`u32`), `0x08..0x3F` `reserved[14]` (`0`), followed at `dst_pa + 64` by `returned_modes` 64-byte `GhciDisplayModeDesc` entries.
- **`GhciDisplayI2cBufHeader` (4 bytes, at `buf_pa` of `CMD_DISP_I2C_XFER`)**:
  `0x00` `status` (`u16`: `0` OK, `1` NACK, `2` BUS_ERROR, `3` TIMEOUT, `4` CANCELLED), `0x02` `bytes_done` (`u16`), followed at `buf_pa + 4` by `xfer_bytes` payload bytes.
- **`GhciDisplayState` (128 bytes, or 192 bytes when `CAP_DISP_UNDERLAY == 1`; 64B aligned)**:
  `0x00` `struct_bytes` (`128` or `192`), `0x04` `reserved0` (`0`), `0x06` `state_flags` (`u16`: `[0]` `ENABLE`, `[1]` `TEST_PATTERN`, `[2]` `SCANOUT_ACTIVE`, `[3]` `CURSOR_VISIBLE`, `[4]` `CONNECTED`, `[5]` `UNDERFLOW`, `[6]` `PRIMARY_FLIP_PENDING`, `[7]` `CURSOR_FLIP_PENDING`, `[8]` `FLIP_RECORD_PENDING`, `[9]` `FLIP_RECORD_WRITE_ERROR`, `[10]` `HAS_IMAGE`, `[11]` `HAS_CURSOR_IMAGE`, `[12]` `UNDERLAY_ENABLED`, `[13]` `PRIMARY_ALPHA`, `[14]` `OVER_PRIMARY`), `0x08` `display_id`, `0x0C` `scanout_format` (`u8`), `0x0D` `dc_id` (`u8`, non-normative diagnostic ID), `0x0E` `event_status` (`u16`: `[0]` `EVENT_RING_ENABLED`, `[1]` `EVENT_RING_WRITE_ERROR`), `0x10` `frame_count` (`u32`, increments at start of vertical blanking of each scanned-out frame and wraps modulo `2^32`), `0x14` `current_line` (`u16`, sampled at `snapshot_timestamp`), `0x16` `reserved1` (`0`), `0x18` `last_flip_cookie_primary`, `0x1C` `last_flip_cookie_cursor`, `0x20` `active_fb_base` (`u64`, `0` if `!HAS_IMAGE`), `0x28` `active_fb_stride_bytes` (`0` if `!HAS_IMAGE`), `0x2C` `cursor_pos` (`int16_t x, y`), `0x30` `last_event_seq` (`u64`), `0x38` `snapshot_timestamp` (`u64`, constant-rate `TIMESTAMP`), `0x40..0x7F` `active_mode` (`GhciDisplayModeDesc`). When `struct_bytes == 192`, the active underlay follows (all `0` if `!UNDERLAY_ENABLED`): `0x80` `luma_base` (`u64`), `0x88` `chroma_base` (`u64`), `0x90` `luma_stride_bytes`, `0x94` `chroma_stride_bytes`, `0x98` `video_format`, `0x9C` `src_pos`, `0xA0` `src_size`, `0xA4` `dst_pos`, `0xA8` `dst_size` (each as in `CMD_DISP_COMMIT`), `0xAC..0xBF` reserved (`0`).
- **`CMD_DISP_QUERY_STATE.dst_bytes` Forward-Compatibility Rule**:
  Must be `>= 128` and a multiple of `64`; hardware writes `min(dst_bytes, struct_bytes)` bytes.
- **`GhciDisplayPlaneCaps` (64 bytes, 64B aligned, `CMD_DISP_QUERY_PLANES` output)**:
  `0x00` `struct_bytes` (`64`), `0x04` `plane_flags` (`[0]` `UNDERLAY` is present, `[1]` `SCALE_UP`, `[2]` `SCALE_DOWN`, `[3]` `PRIMARY_ALPHA`: `ALPHA_PREMULTIPLIED` is supported, `[4]` `CLIP`: `dst` may reach beyond the display, `[5]` `ALPHA_1BIT`: the alpha of Plane 0 selects and does not mix, `[6]` `OVER_PRIMARY` is supported, `[7]` `CHROMA_SITING`: `video_format[12:11]` is used, `[31:8]` reserved), `0x08` `max_src_w` (`u16`), `0x0A` `max_src_h` (`u16`), `0x0C` `max_dst_w` (`u16`), `0x0E` `max_dst_h` (`u16`), `0x10` `max_up_q8` (`u16`, largest `dst / src`, 8 fraction bits), `0x12` `max_down_q8` (`u16`, largest `src / dst`, 8 fraction bits), `0x14` `scale_clock_khz` (pixels the plane makes in 1 ms), `0x18` `max_fetch_vram_mib_s`, `0x1C` `max_fetch_host_mib_s` (largest read rate of all planes from each memory, §13.4; `0` = no limit), `0x20..0x27` `formats[8]` (`u8` `GhciFormat` IDs, unused entries `0`), `0x28` `colour_flags` (`[0]` BT.601 limited, `[1]` BT.709 limited, `[2]` BT.601 full, `[3]` BT.709 full range), `0x2C` `layout_flags` (bit `n` = `layout` value `n` is supported; `[0]` = linear, always `1`), `0x30..0x3F` reserved (`0`). A plane that does not scale reports `SCALE_UP == 0`, `SCALE_DOWN == 0`, `max_up_q8 == max_down_q8 == 0x100`.
- **`GhciDisplayEventRecord` (32 bytes, 32B aligned)**:
  `0x00` `seq` (`u64`, 1-based monotonic sequence `< 2^56`), `0x08` `timestamp` (`u64`, `TIMESTAMP` sampled at start of vertical blanking for `VSYNC` and `GhciFlipRecord` taken at VSYNC, or at the time of take/cancellation otherwise; for `HOTPLUG`, `UNDERFLOW`, and `DISP_ERROR`, the time the condition was detected), `0x10` `event_type` (`1` VSYNC, `2` HOTPLUG, `3` UNDERFLOW, `4` DISP_ERROR), `0x14` `display_id`, `0x18` `frame_count`, `0x1C` `payload` (`HOTPLUG[0]=connected`; `DISP_ERROR`: `1` SCANOUT_READ, `2` FLIP_RECORD_WRITE, `3` COMP_WRITE, `4` OUTPUT_WRITE, `5` PROTECTED_SCANOUT, `6` UNDERLAY_STARVED, `7` PLANE_LIMIT). Hardware writes `seq` last (after all other record fields are visible) or writes the 32-byte record as one atomic bus transaction, and raises `IRQ_DISPLAY` (when `ring_cfg[20]` `IRQ_ENABLE == 1`) only after the record is globally visible. Hardware delivers enabled events unconditionally without overflow sticky flags; event ring wrap-over is detected by comparing record `seq` against expected sequence numbers.

### 13.3 Handing Over a PCIe Boot Framebuffer (`BOOT_DISP`, GOP)

Pre-OS firmware display handover via `BOOT_DISP` (`0x140..0x15F`) is defined **exclusively for the PCIe binding** on discrete GPUs with local VRAM, a display controller, and a host-visible local window (`BAR2`). On all other bus bindings, UMA platforms, or displayless devices, `BOOT_CAPS[5]` (`CAP_BOOT_BOOT_DISP`) MUST be `0`, and `0x140..0x15F` reads `0`.

- **`BOOT_DISP` Read-Only Window (`0x140..0x15F`, PCIe Only)**:
  - `0x140` `BOOT_DISP_STATUS`: `[0]` `ACTIVE` (`1` = firmware boot display is active and valid on Display 0), `[1]` `DONE` (`1` = firmware boot display initialization has finished), `[31:2]` reserved (`0`).
  - `0x144` `BOOT_DISP_FORMAT`: `[7:0]` `GhciFormat` ID of the boot scanout surface (firmware/GOP supports only `B8G8R8A8_UNORM` or `R8G8B8A8_UNORM`), `[31:8]` reserved (`0`).
  - `0x148` `BOOT_DISP_WIDTH`: Active width in pixels.
  - `0x14C` `BOOT_DISP_HEIGHT`: Active height in lines.
  - `0x150` `BOOT_DISP_STRIDE`: Scanline stride in bytes (64-byte aligned).
  - `0x154`: Reserved (reads `0`).
  - `0x158/0x15C` `BOOT_DISP_FB_OFFSET_LO/HI`: 64-bit byte offset of the boot framebuffer from `MEM_VRAM_BASE` (identical to the offset from the start of the BAR2 local window, which maps `MEM_VRAM_BASE`; §11.3, §15.2), residing within `[MEM_FW_VRAM_BASE, MEM_FW_VRAM_BASE + MEM_FW_VRAM_SIZE)` and satisfying `BOOT_DISP_FB_OFFSET + BOOT_DISP_STRIDE * BOOT_DISP_HEIGHT <= MEM_WINDOW_SIZE` (when `MEM_WINDOW_SIZE > 0`).
- **Boot Framebuffer Placement**:
  - When `BOOT_CAPS[5] == 1`, firmware-reserved VRAM starts at the start of local VRAM: `MEM_FW_VRAM_BASE == MEM_VRAM_BASE`. The whole boot framebuffer extent is therefore reachable through the BAR2 local window even when `MEM_WINDOW_SIZE < MEM_VRAM_SIZE`.
  - `MEM_FW_VRAM` is one contiguous range. An implementation that also reserves VRAM for other device structures (for example the protected-page table of §11.6) places them in the same range, outside the boot framebuffer extent. A driver does not assume their position and does not derive the framebuffer position from `MEM_FW_VRAM_BASE`; it reads `BOOT_DISP_FB_OFFSET_LO/HI`.
- **Boot Firmware / EDID & GOP Protocol**:
  - Upon **POR, PCIe conventional reset (including hot reset and link down), or PCIe Function-Level Reset (FLR)**, dedicated boot display logic (independent of the CP firmware core `CPFW`, §4.3) configures scanout on Display 0 in firmware VRAM (`MEM_FW_VRAM`) using the sink's preferred mode when the implementation reads EDID via I2C, otherwise a fixed default such as **`640x480@60`** (`pixel_clock_khz = 25175`), and sets `BOOT_DISP_STATUS[1]` (`DONE = 1`) within a bounded startup window (<= 1 second), setting `ACTIVE = 1` when scanout is active. Host-memory boot framebuffers are not defined in GHCI 1.x.
  - **Bring-up Order**: The boot display logic (1) waits until local VRAM is initialized (for example, until DRAM training completes), (2) writes `0` to every byte of `BOOT_DISP_STRIDE * BOOT_DISP_HEIGHT` of the boot framebuffer, (3) starts scanout, and (4) sets `ACTIVE = 1` and `DONE = 1`. The display controller does not read the boot framebuffer before step (2) has completed, so earlier VRAM contents are never shown. When `DONE` and `ACTIVE` both read `1`, the `BOOT_DISP_*` geometry is valid and the framebuffer accepts writes.
  - **Bring-up Failure**: If scanout cannot start within the startup window (for example, local VRAM does not initialize), the logic sets `DONE = 1` with `ACTIVE = 0`, leaves `BOOT_DISP_FORMAT`, `BOOT_DISP_WIDTH`, `BOOT_DISP_HEIGHT`, `BOOT_DISP_STRIDE`, and `BOOT_DISP_FB_OFFSET_LO/HI` at `0`, and does not start the boot display until the next reset of the kinds listed above. GOP then proceeds as having no boot display; the OS driver attaches as usual.
  - `CTRL.RESET` does **not** re-run firmware boot display initialization: `BOOT_DISP_STATUS.ACTIVE` and `BOOT_DISP_STATUS.DONE` (and any active pre-takeover `BOOT_DISP_*` geometry) remain untouched across `CTRL.RESET`.
  - **EFI GOP Driver Constraint**: The PCIe Expansion ROM GOP driver uses **ONLY MMIO and the BAR2 local window**: it reads `BOOT_CAPS[5]`, polls `BOOT_DISP_STATUS.DONE == 1` (if `DONE` does not become `1` within the 1-second startup timeout, GOP proceeds as having no boot display), checks `ACTIVE == 1`, verifies `MEM_WINDOW_CTRL.ENABLE == 1`, reads `BOOT_DISP_FORMAT/WIDTH/HEIGHT/STRIDE/FB_OFFSET`, and renders console pixels into BAR2 (`FB_OFFSET`). GOP does NOT touch `RING_*`, `CMD_QUERY_CAPS`, `CMD_FLIP`, or interrupts.
- **OS Driver Takeover & Memory Reclamation**:
  - A native OS driver attaching while `BOOT_CAPS[5] == 1` and `BOOT_DISP_STATUS.ACTIVE == 1` MUST read all `BOOT_DISP_*` registers **before** issuing a takeover command.
  - **Takeover Triggers**: Hardware transitions `BOOT_DISP_STATUS.ACTIVE` from `1` to `0` and clears `BOOT_DISP_FORMAT`, `BOOT_DISP_WIDTH`, `BOOT_DISP_HEIGHT`, `BOOT_DISP_STRIDE`, and `BOOT_DISP_FB_OFFSET_LO/HI` to `0` (while keeping `BOOT_DISP_STATUS.DONE == 1`) as soon as display takeover occurs on Display 0 via any of:
    1. `CMD_DISP_SET_MODE` (`CHECK_ONLY == 0`) completing with `status == 0 (OK)`.
    2. `CMD_DISP_SET` with `RESET == 1` or `ENABLE == 0`.
    3. A Plane 0 `CMD_FLIP`, or a `CMD_DISP_COMMIT` with `PRIMARY == 1`, actually taking effect on Display 0 scanout.
  - **Reclamation Scope**: Until takeover, the OS driver keeps `MEM_WINDOW_CTRL.ENABLE = 1` (if console writes continue) and protects `MEM_FW_VRAM`. After takeover completes (and no boot console writes remain), using the `BOOT_DISP_FB_OFFSET`, `BOOT_DISP_STRIDE`, and `BOOT_DISP_HEIGHT` values read before takeover, the OS driver may reclaim **only** the boot framebuffer extent `[MEM_VRAM_BASE + BOOT_DISP_FB_OFFSET, MEM_VRAM_BASE + BOOT_DISP_FB_OFFSET + BOOT_DISP_STRIDE * BOOT_DISP_HEIGHT)` for general use; the remainder of `[MEM_FW_VRAM_BASE, MEM_FW_VRAM_BASE + MEM_FW_VRAM_SIZE)` remains permanently reserved for device firmware (`MEM_FW_VRAM_BASE/SIZE` stay constant). Host-memory boot framebuffers are not defined in GHCI 1.x.
  - Note that `CMD_DISP_QUERY_STATE` on Display 0 reflects the live boot display state (`ENABLE`, `SCANOUT_ACTIVE`, `HAS_IMAGE`, `active_fb_base`, `active_mode`, etc.) even prior to takeover.

### 13.4 The Video Underlay (`CAP_DISP_UNDERLAY == 1`)

Each display has one underlay: a video image in a rectangle below Plane 0. From bottom to top the picture is the underlay, Plane 0, and Plane 1 (cursor). `CMD_DISP_COMMIT` changes the underlay together with Plane 0, and `CMD_DISP_QUERY_PLANES` reports its limits.

- **Composition**: Let `P` and `Pa` be the colour and the alpha of Plane 0 (`P` premultiplied by `Pa`), and `U` the colour of the underlay after conversion to RGB. Outside the rectangle of the underlay the output is always `P`. Inside it, the first row that applies gives the output. Stored component codes are composited unchanged, without a conversion to linear light.

| Case, inside the rectangle | Output below the cursor |
| :--- | :--- |
| `OVER_PRIMARY == 1` (with either value of `ALPHA_PREMULTIPLIED`) | `U` |
| `ALPHA_PREMULTIPLIED == 0` | `P` |
| `plane_flags[5]` (`ALPHA_1BIT`) `== 0` | `min(255, P + round(U * (255 - Pa) / 255))` for each component |
| `plane_flags[5]` (`ALPHA_1BIT`) `== 1` | `P` where `Pa >= 128`, `U` where `Pa < 128` |

  With `ALPHA_1BIT`, an area where Plane 0 is partly transparent is shown either as Plane 0 or as the underlay. Software that needs such an area mixed composites the video itself.
- **Plane 0 Is Needed**: The underlay is shown only with an image in Plane 0. A commit that shows the underlay while `HAS_IMAGE == 0` MUST also set `PRIMARY == 1`; otherwise it is cancelled (§13.2, `GHCI_DISP_ERR_PLANE_LIMIT`).
- **Source and Destination**: The rectangle `src_pos`, `src_size` of the video image fills the rectangle `dst_pos`, `dst_size` of the display. The part of `dst` outside the display is not shown and does not move the rest of the picture. If all of `dst` is outside, nothing is shown and nothing is read. Samples outside the source rectangle are never used: the nearest sample inside is used instead. The plane reads only the 64-byte units that the source rectangle touches.
- **Sampling**: A plane without `SCALE_UP` and `SCALE_DOWN` shows one luma sample for each display pixel. The filters for scaling and for chroma are implementation-defined.
- **Colour Conversion**: `Y'CbCr` is converted to 8-bit `R'G'B'` with the matrix and the range of `video_format`, rounded and clamped to `0..255`.

| `matrix`, range | `R` | `G` | `B` |
| :--- | :--- | :--- | :--- |
| BT.601 limited | `1.164 (Y - 16) + 1.596 Cr'` | `1.164 (Y - 16) - 0.392 Cb' - 0.813 Cr'` | `1.164 (Y - 16) + 2.017 Cb'` |
| BT.709 limited | `1.164 (Y - 16) + 1.793 Cr'` | `1.164 (Y - 16) - 0.213 Cb' - 0.533 Cr'` | `1.164 (Y - 16) + 2.112 Cb'` |
| BT.601 full | `Y + 1.402 Cr'` | `Y - 0.344 Cb' - 0.714 Cr'` | `Y + 1.772 Cb'` |
| BT.709 full | `Y + 1.575 Cr'` | `Y - 0.187 Cb' - 0.468 Cr'` | `Y + 1.856 Cb'` |

  with `Cb' = Cb - 128` and `Cr' = Cr - 128`. An implementation may differ by 1 code in each component.
- **Timing Conditions**: `line` is `htotal / pixel_clock_khz` in ms, and `vis_w` the width of the visible part of `dst`. A commit that shows the underlay needs all of:
  1. `(vis_w + 32) * max(1, src_h / dst_h) <= scale_clock_khz * line`
  2. `3 * (vis_w + 32) / scale_clock_khz + 0.002 <= (vtotal - vsync_end - 1) * line`
  3. For VRAM and for host memory, the sum of the read rates of the planes in that memory is at most `max_fetch_vram_mib_s` or `max_fetch_host_mib_s`, when that field is not `0`. The rate of Plane 0 is `hactive * bytes per pixel / line`, and that of the underlay `2 * src_w * max(1, src_h / dst_h) / line`.
- **Normative Acceptance Guarantee**: A commit that passes the decode-time checks, meets the timing conditions in the active mode, and is not cancelled by a rule of §13.2 MUST be taken.
- **Late Data**: If the data of the underlay does not arrive in time, the display shows black instead of the underlay in the rest of that frame, keeps Plane 0 and the cursor, and records at most one `DISP_ERROR` event with payload `6` (`GHCI_DISP_ERR_UNDERLAY_STARVED`) per frame. The next frame shows the underlay again. A read error of the underlay is handled like one of Plane 0.
- **Isolation**: The underlay reads physical addresses, like Plane 0 (§13.2). The host driver MUST check that every line of both planes belongs to the memory of the client before it writes the packet.

### 13.5 The 2 Bits per Pixel Cursor (`CAP_DISP_CURSOR_MONO == 1`)

The image is 64x64 pixels, 16 bytes per row and 1,024 bytes in all, at a `base` that is a multiple of 1,024. Pixel `x` of a row is bits `[2 * (x % 4) + 1 : 2 * (x % 4)]` of byte `x / 4`:

| Value | Pixel |
| :---: | :--- |
| `0` | Transparent: the picture below |
| `1` | Inverted: the picture below with every bit of each 8-bit component inverted |
| `2` | Black (`0, 0, 0`) |
| `3` | White (`255, 255, 255`) |

Position, visibility, clipping, the queue and the reading of the image are those of the BGRA8 cursor (§7.3, §13.2). The previous image stays visible until the new one is taken.

A device has at most one form of cursor. One with `CAP_DISP_CURSOR_MONO == 1` reports `HAS_CURSOR == 0`, so a driver that does not know this form composites the cursor itself.

14. Bring-up and Timestamping
-----------------------------

- **Liveness & MMIO Verification:** The host reads `GHCI_MAGIC` (`0x47484349`)
  and `GHCI_VERSION` (`0x00010001` for GHCI 1.1; `0x00010000` for GHCI 1.0) to confirm bus connectivity and BAR mapping,
  and may read/write control-path registers such as `RING_BASE_LO/HI` before enabling `CTRL.RUN`.
- **Early Boot Capability Audit (`BOOT_CAPS` 0x008):** Reading `BOOT_CAPS` immediately exposes boot-critical platform features: CP presence (`CAP_BOOT_CP`), autonomous page table walker presence (`CAP_MMU`), physical-range protection table (`CAP_PROT`), window presence (`CAP_BOOT_MEM`, `CAP_BOOT_CPFW`, `CAP_BOOT_BOOT_DISP`), GPU virtual address width encoding (`VA_BITS_ENC`), and host physical address width encoding (`PA_BITS_ENC`).
- **Comprehensive Capability Query (`CMD_QUERY_CAPS`):** Comprehensive architecture discovery (UMA vs discrete mode `CAP_UMA`, physical lane count `PHYS_LANES`, active Shader Units `NUM_SU`, format capabilities, constant-rate `TIMESTAMP_HZ` in Word 30, etc.) is queried via `CMD_QUERY_CAPS` into host memory once the command ring is started.
- **Constant-Rate `TIMESTAMP` & Host Correlation:** All `TIMESTAMP` values (`CMD_WRITE_TIMESTAMP`, event records, flip records, and fault records) increment monotonically at the constant reference frequency reported in `CMD_QUERY_CAPS` Word 30 (`TIMESTAMP_HZ`), independent of core clock (`GCLK_HZ`) frequency scaling or clock gating. To correlate GPU timestamps with host time without MMIO timestamp registers, the host brackets `CMD_WRITE_TIMESTAMP(stage = 0 TOP)` submission and completion observation with the host monotonic clock.
- **Minimal Ring Bring-up:** A board test requires only allocating a 4 KiB
  command ring in memory, writing `RING_BASE_LO/HI` and `RING_SIZE`, setting
  `CTRL.RUN = 1`, and submitting a single `CMD_FENCE` packet via `RING_WPTR`.
  A successful fence writeback and level-triggered IRQ verify the entire DMA,
  command fetch, and interrupt pipeline.

15. Bindings
------------

### 15.1 Platform binding

The base form of GHCI. The platform's firmware describes the device:

- one register window (`reg`): 128 KiB, or the first 64 KiB of it
  (section 2);
- optionally, a second region: the local window (section 11.1), of
  WINDOW_SIZE bytes;
- one interrupt line, level-triggered, active high (the level of
  section 9.2);
- whether the GPU's memory accesses are cache coherent (per platform
  firmware / bus coherency attributes, §11.4);
- the bus addresses the GPU may reach (DMA ranges, an IOMMU).

Device tree binding property: `compatible = "ghci,ghci-1"`, optionally preceded by a
vendor-specific string. A driver identifies the device by `GHCI_MAGIC` and
`GHCI_VERSION`, not by platform strings.

### 15.2 PCIe binding

A PCIe function that implements GHCI maps the platform form as follows.
Nothing else changes.

| Item | Mapping |
| --- | --- |
| Identification | Base class 03h (display controller), subclass 02h (3D controller), or 80h when it has a display controller without VGA compatibility. Generic GHCI drivers may optionally discover conforming devices via **PCI Vendor-Specific Capability `0x09`** (`"GHCI"`, layout below; VSEC `0x000B` and DVSEC `0x0023` are not used). Implementations that cannot place Capability `0x09` in lower PCI configuration space may use implementer-assigned or provisional Vendor/Device IDs (drivers may match those IDs individually; a generic driver is not guaranteed to discover devices lacking Capability `0x09`). In all cases, a driver confirms GHCI by `GHCI_MAGIC` and `GHCI_VERSION` at offset 0 of BAR0 (no programming-interface value is assigned) |
| BAR0 | Memory, 32-bit or 64-bit (the BAR's type bits say which), non-prefetchable, 128 KiB: the register window of section 3 |
| BAR2 (optional) | Memory, 32-bit or 64-bit (the BAR's type bits say which; no GHCI capability): the local window, WINDOW_SIZE bytes rounded up to a power of two. The window covers the boot framebuffer only (§11.3 rule 4, §13.3); BARs never expose all of VRAM, and an OS driver uses BAR2 only for boot framebuffer takeover and host panic scanout. Prefetchable is recommended (it may then be mapped write-combining; section 11.1) but not required |
| Interrupts | MSI or MSI-X with one vector, or INTx as a fallback. The device sends a message when CTRL.IRQ_GLOBAL == 1 and OR(IRQ_STATUS & IRQ_ENABLE) goes from 0 to 1, and again after a write to IRQ_STATUS, IRQ_ENABLE, or CTRL (setting IRQ_GLOBAL) that leaves it 1. INTx carries the level itself. Display completion and event-ring notifications (when `ring_cfg[20] == 1`) consolidate into `IRQ_STATUS[3]` (`GHCI_IRQ_DISPLAY`): the one vector covers them |
| Expansion ROM BAR (optional) | Optional PCIe Expansion ROM BAR containing an EFI GOP (Graphics Output Protocol) driver for pre-OS boot console display. When present, GOP accesses ONLY MMIO (`BOOT_CAPS`, `MEM_WINDOW_CTRL`, `BOOT_DISP` at `0x140..0x15F`) and the BAR2 local window (`BOOT_CAPS[5] == 1`); GOP never initializes a command ring, MMU, or interrupts (§13.3) |
| DMA | The GPU makes no memory access until Bus Master Enable is set in the PCIe command register. GPU host addresses (section 11.2) are PCIe bus addresses. When `CAP_BOOT_MEM == 1 && MEM_HOST_LIMIT != 0`, the driver limits the device DMA mask to `MEM_HOST_LIMIT` (else $2^{\text{PA\_BITS}}$; in the PCIe binding, `CAP_BOOT_MEM == 1 && MEM_VRAM_SIZE != 0` with `MEM_HOST_LIMIT == 0` or `MEM_VRAM_BASE < MEM_HOST_LIMIT` fails device attach per §3.2.0; and when `CAP_MMU == 0`, keeps Category-1 unit-addressed host allocations below $2^{\max(\text{VA\_BITS}, 32)}$) so that no host bus address falls in the VRAM range (§11.2, §11.3 rules 2–3). No Snoop is not set in version 1; the fence write and the interrupt message do not use Relaxed Ordering (section 11.5) |
| Reset | CTRL.RESET is GHCI's reset (section 10). A function-level reset, where supported, resets the whole function, the display controller included |
| Power | Version 1 uses D0 only |

When present in the PCI Configuration Space capability list (offset `0x34` chain), **PCI Capability `0x09` (`"GHCI"`)** uses the following 16-byte little-endian layout:

| Offset (from Cap base) | Size | Field | Value / Description |
| :---: | :---: | :--- | :--- |
| `+0x00` | `u8` | `cap_id` | `0x09` (`PCI_CAP_ID_VNDR`) |
| `+0x01` | `u8` | `next_ptr` | Offset of next PCI Capability (`0x00` if last) |
| `+0x02` | `u8` | `cap_len` | `0x10` (16 bytes) |
| `+0x03` | `u8` | `cap_rev` | `0x01` (GHCI PCI Capability format version 1) |
| `+0x04..+0x07` | `u32` | `signature` | `0x47484349` (`"GHCI"`, matching `GHCI_MAGIC`) |
| `+0x08..+0x0B` | `u32` | `ghci_version` | `0x00010001` (matching `GHCI_VERSION`; `0x00010000` on GHCI 1.0) |
| `+0x0C..+0x0F` | `u32` | `flags` | `0x00000000` (reserved) |

A generic driver scanning the PCI capability list matches a device when `cap_id == 0x09 && cap_len >= 0x0C && signature == 0x47484349 && (ghci_version >> 16) == 1`, then verifies BAR0 `GHCI_MAGIC` and `GHCI_VERSION`.

16. Versions & Capabilities
---------------------------

### 16.1 Versioning, GHCI 1.1 Baseline & GHCI 1.0 Backward Compatibility

- **GHCI 1.0 (`0x00010000`)** and **GHCI 1.1 (`0x00010001`)** share Major Version `1` (`GHCI_VERSION[31:16] == 1`).
- **Forward-Compatibility Rules for Drivers**: Drivers MUST accept any `BLOCK_INFO[15:0] >= 1` and any `CAP_DWORDS >= 32 + FMT_COUNT`, MUST ignore dwords and reserved bits they do not recognize, and MUST NOT require `GHCI_VERSION[15:0]` to equal a specific minor version. Future minor versions only append dwords and assign previously reserved bits.
- **GHCI 1.1 Baseline (`GHCI_VERSION[15:0] >= 1`)**:
  Any device reporting `GHCI_VERSION[15:0] >= 1` MUST:
  - Report `BLOCK_INFO[15:0] >= 2` with `FMT2_FIRST_REG != 0` (`32 + ((FMT_COUNT + 1) & ~1)`) and a complete 64-bit `FMT2` table (`CAP_DWORDS = FMT2_FIRST_REG + 2 * FMT_COUNT`), and implement `CMD_BARRIER` `flags[7]` (`INVAL_L2`). (A GHCI 1.0 device with minor `0` reports `BLOCK_INFO[15:0] == 1` and `FMT2_FIRST_REG == 0`, and raises `INVALID_OP` on `0x2F`/`0x38`, and on `0x39` when `CAP_LOAD_CONST_BUFFER == 0`.)
  - When `CAP_BLT == 1`, implement `CMD_COPY_IMAGE` `dw10[13:10]` (`aspect`, `samples_log2`).
  - When `NUM_SU > 0`, implement: `SUBGROUP_BASIC` (fixed 32-lane warp, `lane`, `exec.*`, `fence`, `qd*`), `CMD_DISPATCH_BASE` (`0x2F`), `CMD_SET_DYNAMIC_STATE` `state_id` `0x05` (`enable = 0`), `0x11..0x16`, the `header.flags` forms of `0x24`/`0x25` within `MAX_VIEWPORTS`, `rp_flags[0]` and the 256-byte `GhciRenderPassDescExt` (with `layers` up to `MAX_FB_LAYERS`, `StoreOp = None (2)`, and depth/stencil resolve when `CAP_MSAA == 1`), `tess_state_ext` when `CAP_TESSELLATION == 1`, `GhciTextureDescriptor.flags[6]` (`TEXEL_BUFFER`) for formats with `BUFFER.UNIFORM_TEXEL_BUFFER == 1`, `GhciTextureDescriptor.flags[7]` (`ROW_ALIGN_64B`), `GhciTextureDescriptor.slice_pitch_bytes >= computed`, all-zero 32B null `GhciTextureDescriptor`, `texf` OOB returning typed `(0, 0, 0, 1)`, the loads of helper and killed lanes of §12.8 and §12.9 with `lw.x`, `ld.64.x` and `texf.x`, fragment-shader `lda` of PT words `68`/`69` (`LAYER`, `VIEWPORT_INDEX`), `TRIANGLE_FAN` topology (`5`) in `PSO.flags[2:0]` and `0x12`, `PSO.dw15[20:19]` (`fs_side_effects`, `fs_force_early_tests`), and `OPTIMAL.STORAGE_IMAGE` / `LINEAR >= OPTIMAL` rules (§3.2.5, §8.5.1).
  - An event-ring DMA write error disables the display event ring (`ENABLE = 0`, `event_status[0]` reads `0`, `event_status[1] = 1`, §13.2).
  - `CAP_VK13_PROFILE` (`Word 18[0] == 1`) adds the minimum limits, required capabilities, and mandatory format set of §16.2 on top of this baseline.
- **Strict Binary Superset & Unconditional Compatibility Invariants**:
  - All GHCI 1.0 MMIO registers (`0x000..0x1FF`), control-path windows, opcodes (`0x00`, `0x10..0x18`, `0x20..0x2E`, `0x30..0x37`, `0x3C`, `0x40..0x46`, `0x50..0x57`), packet layouts, and in-memory structures retain identical binary layouts and semantics when newly defined GHCI 1.1 flags/fields are left `0`. Exceptions (GHCI 1.1 tightening): a `GhciTextureDescriptor` with `dimension == 3` and `ARRAY == 1`, one with `TILED == 1` and a block format or an element size other than 2 or 4 bytes, `CMD_COPY_IMAGE` with `tiled == 1` on a block format or non-2/4B format, `CMD_BEGIN_RENDER_PASS` with a zero-size or out-of-range `render_area`, `CMD_BEGIN_RENDER_PASS` attachment/resolve `row_pitch_bytes < roundup(width, 2) * S_a * ps` or not a multiple of `min(64, 2 * S_a * ps)` (ATG1 checks only the resolve target against `width * bytes`), the render-pass scoping faults of §7.2, `CMD_DISPATCH` counts `> 65535`, and `CMD_VM_MAP` / `CMD_VM_UNMAP` 64-bit unsigned address+size overflow checks, `CMD_VM_MAP` `phys + size_bytes > 2^PA_BITS`, and `CMD_VM_UNMAP` `2^VA_BITS` / `2^max(VA_BITS, 32)` / `PROT`-aperture range checks (§7.3), and a PSO whose polygon mode is LINE or POINT when `CAP_FILL_MODE_NON_SOLID == 0` (§8.2) raise `INVALID_OP` on a GHCI 1.1 device. On a device with `CONST_BANK_DWORDS > 512`, `lwc` wraps at `CONST_BANK_DWORDS` and `CMD_LOAD_CONST` accepts words above 511.
  - Every GHCI 1.1+ device (`GHCI_VERSION[15:0] >= 1`) MUST report `CAP_DRAW_INDIRECT_COUNT == CAP_INDIRECT_DRAW` (Word 18`[5]` == Word 2`[3]`), `CAP_BUFFER_DEVICE_ADDRESS == (NUM_SU > 0 && VA_BITS > 32)` (Word 18`[4]`), and, whenever `NUM_SU > 0`, `CAP_MIRROR_CLAMP_TO_EDGE == 1` (Word 18`[6]`), `CAP_SEPARATE_DS_LAYOUTS == 1` (Word 18`[7]`), `CAP_SHADER_TERMINATE_INVOCATION == 1` (Word 18`[8]`), `CAP_SHADER_DEMOTE_HELPER == 1` (Word 18`[9]`), `CAP_SUBGROUP_SIZE_CONTROL == 1` (Word 18`[23]`), and `CAP_LOAD_EXEC == 1` (Word 18`[26]`). (GHCI 1.0 devices report `Word 18[26:0] == 0` while implementing the underlying 1.0 features unconditionally.)
  - A GHCI 1.0 driver operates unchanged on a GHCI 1.1 device (`CMD_QUERY_CAPS` Words `0..31` and `32..32+FMT_COUNT-1` keep their GHCI 1.0 locations), except that a GHCI 1.0 driver fails device attach on a flat-physical discrete configuration (`CAP_MMU == 0 && CAP_PROT == 0 && MEM_VRAM_SIZE != 0`), which was forbidden in GHCI 1.0 (`ghci-1.0.md`).
- **GHCI 1.1 Driver on a GHCI 1.0 Device (`GHCI_VERSION[15:0] == 0`)**:
  On a GHCI 1.0 device, `Word 18[26:0]` reads `0`. Bits `[27]` `CAP_LOAD_CONST_BUFFER`, `[28]` `CAP_CONST_BASE`, `[29]` `CAP_DISP_UNDERLAY`, `[30]` `CAP_DISP_CURSOR_MONO` and `[31]` `CAP_FS_INPUT_SKIP` may be `1` on a device of either minor version, and the functions they name are then as in this document. A GHCI 1.1 driver MUST interpret `Word 18` as: `CAP_DRAW_INDIRECT_COUNT = CAP_INDIRECT_DRAW`, `CAP_MIRROR_CLAMP_TO_EDGE = CAP_SEPARATE_DS_LAYOUTS = CAP_SHADER_TERMINATE_INVOCATION = CAP_SHADER_DEMOTE_HELPER = CAP_SUBGROUP_SIZE_CONTROL = (NUM_SU > 0)` (note: `CAP_SEPARATE_DS_LAYOUTS` holds on ATG1 only when the driver obeys rule 4 below), `CAP_BUFFER_DEVICE_ADDRESS = (NUM_SU > 0 && VA_BITS > 32)`, Word 18`[30:27]` (and Word 26`[25:21]` `CONST_BANK_LOG2`) as reported, all other Word 18 bits `= 0` (so `CAP_FILL_MODE_NON_SOLID == 0`: the driver reports `fillModeNonSolid = VK_FALSE` and leaves `PSO.raster_state[4:3]` at `FILL`), `MAX_VIEWPORTS = 1`, `MAX_FB_LAYERS = 1`, and `FMT2_FIRST_REG = 0`. A device reporting minor version `0` (`GHCI_VERSION == 0x00010000`, such as ATG1 built with `CAP_MMU == 0 && CAP_PROT == 0 && MEM_VRAM_SIZE != 0`) MAY implement the flat-physical discrete configuration (`CAP_MMU == 0 && CAP_PROT == 0 && MEM_VRAM_SIZE != 0`, subject to the attach invariants of §3.2.0 and the flat physical rules of §11.2 and §11.3), and a GHCI 1.1 driver attaches to it normally.
  On a GHCI 1.0 device the encodings listed in rule 1 are not available. The following Baseline behaviours are also GHCI 1.0 behaviour and may be relied on: the `SUBGROUP_BASIC` instructions (`lane`, `exec.*`, `fence`, `qd*`); an explicit `GhciTextureDescriptor.slice_pitch_bytes` that is a multiple of `64` and `>=` the computed layer size (erratum to GHCI 1.0 §8.3, which says "equal"); `CMD_END_RENDER_PASS` with no render pass open, which is a no-op; and `CMD_COPY_BUFFER` without `FILL_PATTERN`, which accepts byte-granular addresses and sizes on every device including `GHCI_VERSION[15:0] == 0`. Every ATG1 erratum and driver rule in this document (ATG1 is the GHCI 1.0 reference RTL) applies when `GHCI_VERSION[15:0] == 0`. On such a device the driver MUST:
  1. not use any encoding introduced in GHCI 1.1: opcodes `0x2F` and `0x38`; `0x39` unless `CAP_LOAD_CONST_BUFFER == 1`; non-zero `header.flags[15:8]` in `0x27..0x2A`, `0x2E` and `0x30`, and `lwc.rel`, unless `CAP_CONST_BASE == 1`; `lw.x`, `ld.64.x` and `texf.x` unless `CAP_LOAD_EXEC == 1`; non-zero `compute_lds_and_flags[24:21]` unless `CAP_FS_INPUT_SKIP == 1`; `0x58` and `0x59` unless `CAP_DISP_UNDERLAY == 1`; `scanout_format == 1` for Plane 1 unless `CAP_DISP_CURSOR_MONO == 1`; `state_id` `0x05` and `0x11..0x17`; non-zero `header.flags` in `0x24`/`0x25`; `rp_flags != 0`; `StoreOp == 2` (use `Store`); `GhciTextureDescriptor.flags[7:6]`; `CMD_BARRIER flags[7]`; `CMD_COPY_IMAGE dw10[31:10]`; `PSO.dw15[20:19]`; `GhciPipelineStateExt.tess_state_ext`; topology `5`;
  2. fill every table entry that a shader can reach with a valid descriptor (an all-zero `GhciTextureDescriptor` faults);
  3. have the compiler bound-check `texf`, and guard loads and `tex*` that a helper or killed lane could execute with an unmapped address;
  4. clear `depth_write_enable` whenever `depth_test_enable == 0`;
  5. never send a zero or out-of-range `render_area`;
  6. close an open render pass with `CMD_END_RENDER_PASS` before every `CMD_BIND_SESSION` that leaves a client session;
  7. complete a `HOST_FLUSH` fence after `CMD_VM_UNMAP` / `CMD_SESSION_CLOSE` before it reuses the memory, and invalidate the unit caches before it uses a remapped VA (§11.2);
  8. not rely on `GHCI_VM_FLAG_COHERENT`;
  9. treat Word 5 `[31:24]` as `PC_BITS = 16`, limit image dimensions to `2^(MAX_MIP_LEVELS - 1)` when `MAX_MIP_LEVELS > 1` (when `MAX_MIP_LEVELS == 1`, hardware is non-mipmapped and `MAX_TEX_EXTENT` / `MAX_TEX_DEPTH_3D` apply directly), and keep `CMD_DISPATCH` counts `<= 65535` (note: ATG1 does not fault on `CMD_DISPATCH` counts `> 65535`, whereas GHCI 1.1 raises `INVALID_OP`);
  10. not pass overflowing (`addr + size_bytes` wrapping 64 bits) or out-of-range (`> 2^max(VA_BITS, 32)`, `phys + size_bytes > 2^PA_BITS`, or exceeding `MEM_HOST_LIMIT` when `CAP_PROT == 1`) arguments to `CMD_VM_MAP` / `CMD_VM_UNMAP` expecting `INVALID_OP` on a GHCI 1.0 `CAP_MMU == 0` device (on ATG1, its `mmu.c` [`CAP_MMU == 1`] enforces 64-bit overflow, `2^VA_BITS`, and `phys + size_bytes <= 2^PA_BITS` on `CMD_VM_MAP` and overflow + `2^VA_BITS` on `CMD_VM_UNMAP`; `fw/cp/prot.c` [`CAP_PROT == 1`] enforces 64-bit overflow and the hardware `PROT` table aperture `[G0, G1)` bounded by `2^PA_BITS`, but does not independently check `2^max(VA_BITS, 32)` or `MEM_HOST_LIMIT`; and the `CAP_MMU == 0 && CAP_PROT == 0` no-op branch in `fw/cp/ghci_cmd.c` does not check 64-bit overflow or upper address bounds).

### 16.2 Vulkan 1.3 Compliance Profile (`CAP_VK13_PROFILE`, Word 18`[0]`)

An implementation advertising `CMD_QUERY_CAPS` Word 18`[0]` (`CAP_VK13_PROFILE == 1`) MUST satisfy all mandatory GHCI 1.1 baseline requirements (§16.1) plus all hardware requirements and minimum bounds below for Vulkan 1.3 conformance:

| Requirement | Mandatory GHCI 1.1 Condition (`CAP_VK13_PROFILE == 1`) | Reference |
| :--- | :--- | :--- |
| Shader Units & ISA | `NUM_SU >= 1`, `DEVICE_CAPS[7]` (`CAP_GSI1`) `== 1` | §3.2.1, §12 |
| Hardware Blitter | `DEVICE_CAPS[29]` (`CAP_BLT`) `== 1`, `EXT_CAP_FMT0[18]` (`CAP_BLT_TILE`) `== 1` | §3.2.1, §3.2.2, §7.3 (`0x40..0x46`) |
| Indirect Draw / Dispatch | `DEVICE_CAPS[3]` (`CAP_INDIRECT_DRAW`) `== 1` | §3.2.1, §7.3 (`0x29`, `0x2E`) |
| Multisampling (MSAA 1x / 4x) | `DEVICE_CAPS[31]` (`CAP_MSAA`) `== 1` (satisfies Vulkan `VK_SAMPLE_COUNT_1_BIT \| 4_BIT`) | §3.2.1, §12.11 |
| Integer / Float Render Target Packing | `DEVICE_CAPS[26]` (`CAP_ROP_PACK`) `== 1` (required for integer & fp32 color attachments) | §3.2.1, §8.5.1, §12.12 |
| Primitive Polygon Clipping | `EXT_CAP_FEATURE[30]` (`CAP_CLIP_POLY`) `== 1` | §3.2.2, §12.10.3 |
| Texture Dimensions, sRGB, Filtering & Compression | `DEVICE_CAPS[25]` (`CAP_TEX_FFILT`) `== 1`, `EXT_CAP_FMT0[9]` (`CAP_SRGB`) `== 1`, `EXT_CAP_FMT0[10]` (`CAP_FFILT_FP16`) `== 1`, `EXT_CAP_FMT0[16]` (`CAP_TU_BILINEAR`) `== 1`, `EXT_CAP_FMT0[19..22]` (`CAP_TEX_ARRAY`, `CAP_TEX_3D`, `CAP_TEX_CUBE`, `CAP_TEX_TRILINEAR`) `== 1`, and at least one compressed family (`EXT_CAP_FMT0[6:0] == 0x7F` [`CAP_BC == 0x7F`], `CAP_ETC2 != 0`, or `CAP_ASTC != 0`) | §3.2.1, §3.2.2, §8.5.1 |
| Texture Extent, Mip & Address Space Limits | `Word 27[3:0]` (`MAX_MIP_LEVELS`) `>= 13` (and `>= floor(log2(max(MAX_TEX_EXTENT, MAX_TEX_DEPTH_3D))) + 1`), `Word 27[15:4]` (`MAX_ARRAY_LAYERS_M1`) `>= 255` (`>= 256` layers), `Word 27[31:16]` (`MAX_TEX_EXTENT`) `>= 4096`, `Word 31[15:0]` (`MAX_TEX_DEPTH_3D`) `>= 256`, `VA_BITS >= 32` | §3.2.2, §3.2.5, §8.6 |
| Color Attachments (`maxColorAttachments`) | `EXT_CAP_FEATURE[19:16]` (`MAX_MRT`) `>= 4` | §3.2.2, §8.6 |
| Compute Workgroup & LDS | `EXT_CAP_FEATURE[27:20]` (`CAP_LDS_SIZE_KB`) `>= 16` ($\ge 16\,\text{KiB}$), `RESIDENT_WARPS / NUM_SU >= 4` (`>= 128` invocations) | §3.2.2, §8.6 |
| Layered Rendering & Multiview | `Word 31[27:16]` (`MAX_FB_LAYERS_M1`) `>= 255` (`MAX_FB_LAYERS >= 256`), `EXT_CAP_FEATURE2[20]` (`CAP_MULTIVIEW`) `== 1` (`maxMultiviewViewCount >= 6`, `maxMultiviewInstanceIndex = 2^32 - 1`) | §3.2.5, §8.4, §8.6 |
| Separate Depth/Stencil Layouts | `EXT_CAP_FEATURE2[7]` (`CAP_SEPARATE_DS_LAYOUTS`) `== 1` | §3.2.2 |
| Extended Dynamic State 1 & 2 | `CMD_SET_DYNAMIC_STATE` (`0x26` `state_id` `0x05`, `0x11..0x16`), `CMD_SET_VIEWPORT` (`0x24` `SET_COUNT`), `CMD_SET_SCISSOR` (`0x25` `SET_COUNT`), `CMD_BIND_VERTEX_BUFFERS` (`0x21`) | §7.3 |
| Compute Dispatch Base (`vkCmdDispatchBase`) | `CMD_DISPATCH_BASE` (`0x2F`) supported | §7.3, §12.3 |
| Subgroup Basic & Size Control | `SUBGROUP_BASIC` (`subgroupSize = 32`, `lane`, `exec.*`, `fence`, `qd*`) and `computeFullSubgroups` (per §12.2 arbitrary workgroup sizing) | §3.2.2, §12.1, §12.2 |
| Format Feature Flags 2 & Mandatory Formats | `BLOCK_INFO[15:0] >= 2`, `FMT2_FIRST_REG != 0`, Vulkan 1.3 mandatory format set including `OPTIMAL.STORAGE_IMAGE` (with `LINEAR >= OPTIMAL` linear backing, §3.2.5 / §8.5.1), `BUFFER.UNIFORM_TEXEL_BUFFER` (`TEXEL_BUFFER` `flags[6]`), and `FMT2` `TRANSFER_SRC`/`TRANSFER_DST` | §3.2.5, §8.3, §8.5.1 |
| RenderPass2 & Depth/Stencil Resolve | `GhciRenderPassDescExt` (256B, `rp_flags[0] == 1`) with `depth_stencil_resolve` (`NONE`, `SAMPLE_ZERO`, `MIN`, `MAX` all mandatory when `CAP_MSAA == 1`, with independent aspect preservation) | §8.4 |
| Timeline Semaphores | 64-bit `CMD_FENCE` (`0x33`) / `CMD_WAIT_FENCE` (`0x34`) signed 64-bit difference up to `2^63 - 1` (waits scheduled by kernel driver) | §7.3, §9.1 |
| Maintenance 1–4 & Tessellation Domain Origin | Negative viewport height, 3D slice addressing, `FMT2` transfer bits, `GhciPipelineStateExt.tess_state_ext[0]` (`domain_origin` when `CAP_TESSELLATION == 1`), `maxPerSetDescriptors = 8192`, `maxBufferSize = min(2^32 - 1, largest mappable range) >= 2^30` | §7.3, §8.2, §8.6 |

**Driver/Compiler-Provided Mandatory Vulkan 1.1–1.3 Features (No Extra Hardware Bit Required)**:
On any `CAP_VK13_PROFILE == 1` device, the Vulkan driver and shader compiler MUST expose all of the following Vulkan 1.3 mandatory features using the specified GHCI lowering (even when optional hardware acceleration bits in `Word 18` read `0`):
- `robustBufferAccess` / `robustImageAccess`: Compiler clamps/masks UBO, SSBO, texel-buffer, and linear storage-image accesses against `GhciBufferDescriptor.size_bytes` / image extent (suppressing OOB stores via `EXEC`, returning `0` on OOB loads); hardware guarantees VF OOB returns `(0, 0, 0, 1)` (`1.0f` for float/normalized formats, `1` for integer formats), null/OOB `tex*` returns `(0, 0, 0, 1)`, and faults remain session-isolated.
- `imagelessFramebuffer`, `uniformBufferStandardLayout`, `privateData`, `pipelineCreationCacheControl`, `maintenance4`, `texelBufferAlignment` (`16`B), `hostQueryReset` (host writes zero to query pool memory), `shaderSubgroupExtendedTypes` (32-bit/16-bit/64-bit types via `shfl`/`vote`/`ballot` when `CAP_SUBGROUP == 1`, or LDS/lane-loop fallback when `0`), `subgroupBroadcastDynamicId` (`shfl.idx` when `CAP_SUBGROUP == 1`, or LDS/lane-loop fallback when `0`), `computeFullSubgroups` (fixed 32-lane warp).
- `dynamicRendering` (`rp_flags[1] = 0` when `Word 18[3] == 0`; suspend/resume via `StoreOp = Store`/`LoadOp = Load`), `synchronization2` (lowered to `CMD_BARRIER` when `Word 18[1] == 0`), `bufferDeviceAddress` (32-bit short-form `lw`/`sw` when `VA_BITS <= 32`), `vulkanMemoryModel` / `vulkanMemoryModelDeviceScope` (base `OpAtomicLoad` = `atom.or rd, zero` [requires write permission on mapped page], `OpAtomicStore` = `atom.xchg`, `OpMemoryBarrier`/`OpControlBarrier` memory semantics = `fence 1|2` + `wait` [release] and `fence 4` [acquire], workgroup `OpControlBarrier` = `bar` when `Word 18[22] == 0`), `shaderTerminateInvocation` / `shaderDemoteToHelperInvocation` (`kill`), `subgroupSizeControl` (fixed `32`), `shaderZeroInitializeWorkgroupMemory` (prologue `sts zero` loop + `bar` when `Word 18[19] == 0`), `shaderIntegerDotProduct` (scalar `mul`/`add`/`sel` when `Word 18[14] == 0`), and `inlineUniformBlock` (UBO backing when `Word 18[18] == 0`; `maxInlineUniformBlockSize >= 256`, `maxPerStageDescriptorInlineUniformBlocks >= 4`, `maxDescriptorSetInlineUniformBlocks >= 4`, `maxInlineUniformTotalSize >= 256`).
- **Input Attachments (Informative Lowering)**: Mapped to `texf` on a texture descriptor of the attachment with `fcvt.w.s` of `r4`, `r5`, layer from `view_idx` (or flat varying), sample index for MSAA, and `INVAL_TEX` barrier between passes (legal inside a render pass for self-dependencies).
- **Update-After-Bind (Informative Lowering)**: Driver emits `INVAL_DESCRIPTOR` at the start of each submission using an update-after-bind descriptor set.

### 16.3 Vulkan 1.3 Optional Features, Extensions & Properties Mapping *(Informative)*

This table maps GHCI 1.1 hardware capability bits to Vulkan 1.1–1.3 features (`VkPhysicalDeviceVulkan11/12/13Features` and `Properties`). For **mandatory** Vulkan 1.3 features (§16.2), the driver MUST expose `VK_TRUE` using the software lowering when the hardware acceleration bit is `0`; for **optional** Vulkan features, the driver reports `VK_FALSE` when the hardware bit is `0` (unless compiler emulation is noted):

| Vulkan 1.1–1.3 Feature / Extension | Hardware Encoding / Bit | Behavior When Bit is `0` | Driver/Compiler Emulation & Vulkan 1.3 Reporting |
| :--- | :--- | :--- | :--- |
| **Dynamic Rendering** (`VK_KHR_dynamic_rendering`, **Mandatory**) | `EXT_CAP_FEATURE2[3]` (`CAP_DYNAMIC_RENDERING`), `rp_flags[1]` | `rp_flags[1] == 1` raises `KICK_ABSENT` | **Yes**: `rp_flags[1] == 0` has identical execution semantics; **report `VK_TRUE`** |
| **Synchronization2** (`VK_KHR_synchronization2`, **Mandatory**) | `EXT_CAP_FEATURE2[1]` (`CAP_SYNC2`) -> `CMD_BARRIER2` (`0x38`) | `0x38` raises `KICK_ABSENT` | **Yes**: lower to `CMD_BARRIER` (`0x31`) per §7.3; **report `VK_TRUE`** |
| **Descriptor Indexing** (`VK_EXT_descriptor_indexing`, Optional aggregate) | `.idx` (`Word 26[19:16] = 13`, 8192/set); non-uniform gated by `Word 26[20]` (`CAP_NON_UNIFORM_TEX_IDX`) | `.idx` uses first active `EXEC` lane's index (no fault) | Buffer non-uniform always via compiler; sampled/storage non-uniform = `Word 26[20]` (or compiler lane-split); aggregate `descriptorIndexing = VK_FALSE` unless limits `>= 500,000` |
| **Buffer Device Address** (`VK_KHR_buffer_device_address`, **Mandatory**) | `EXT_CAP_FEATURE2[4]` (`CAP_BUFFER_DEVICE_ADDRESS`), `VA_BITS > 32` + `.a64` | `.a64` raises `INVALID_OP` when `VA_BITS <= 32` | **Yes**: use 32-bit short-form `lw`/`sw` on low 32 bits when `VA_BITS <= 32`; **report `VK_TRUE`** |
| **Shader Float16** (`VK_KHR_shader_float16_int8` FP16, Optional) | `DEVICE_CAPS[6]` / `EXT_CAP_FEATURE[28]` (`CAP_FP16`), `custom-2` packed fp16 | Packed fp16 opcodes raise `INVALID_OP` | No (`VK_FALSE` when `0`) |
| **DrawIndirectCount** (`VK_KHR_draw_indirect_count`, Optional) | `EXT_CAP_FEATURE2[5]` (`CAP_DRAW_INDIRECT_COUNT`), `0x29` 8-dw (`== CAP_INDIRECT_DRAW`) | `0x29` `flags[1] == 1` raises `KICK_ABSENT` | No (`VK_FALSE` when `0`) |
| **MirrorClampToEdge** (`VK_KHR_sampler_mirror_clamp_to_edge`, Optional) | `EXT_CAP_FEATURE2[6]` (`CAP_MIRROR_CLAMP_TO_EDGE`), `address_mode_* == 4` (`1` when `NUM_SU > 0`) | Mode `4` raises `INVALID_OP` | No (`VK_FALSE` when `0`) |
| **SeparateDepthStencilLayouts** (`VK_KHR_separate_depth_stencil_layouts`, **Mandatory**) | `EXT_CAP_FEATURE2[7]` (`CAP_SEPARATE_DS_LAYOUTS`, `1` when `NUM_SU > 0`) | Must be `1` on `CAP_VK13_PROFILE` | Required in `CAP_VK13_PROFILE`; **iff the bit is 1 (always 1 on a profile device)** |
| **TerminateInvocation / DemoteToHelper** (**Mandatory**) | `EXT_CAP_FEATURE2[8..9]`, GSI1 `kill` (`1` when `NUM_SU > 0`) | Base `kill` mandatory when `NUM_SU > 0` | **Yes** (`kill`); **report `VK_TRUE`** |
| **Line / Point Polygon Mode** (`fillModeNonSolid`, Optional) | `EXT_CAP_FEATURE2[25]` (`CAP_FILL_MODE_NON_SOLID`), `raster_state[4:3]` | `LINE`/`POINT` raise `INVALID_OP` at `CMD_BIND_PIPELINE` | No (`VK_FALSE` when `0`) |
| **Depth Bounds Test** (`depthBounds`, Optional) | `EXT_CAP_FEATURE2[2]` (`CAP_DEPTH_BOUNDS`), `0x05` `enable = 1` | `enable = 1` raises `KICK_ABSENT` (`0` valid) | No (`VK_FALSE` when `0`) |
| **Extended Subgroup Ops** (`VOTE`/`BALLOT`/`SHUFFLE`, Optional) | `EXT_CAP_FEATURE[29]` (`CAP_SUBGROUP`), `shfl`/`vote.*`/`ballot` | `shfl`/`vote`/`ballot` raise `INVALID_OP` | `BASIC_BIT` & `QUAD_BIT` (`qd*`) always `VK_TRUE` |
| **ZeroInit Workgroup Memory** (**Mandatory**) | `EXT_CAP_FEATURE2[19]` (`CAP_ZERO_INIT_WORKGROUP_MEM`) | Initial LDS undefined | **Yes**: compiler prologue `sts zero` + `bar`; **report `VK_TRUE`** |
| **Subgroup Size Control** (`VK_EXT_subgroup_size_control`, **Mandatory**) | `EXT_CAP_FEATURE2[23]` (`CAP_SUBGROUP_SIZE_CONTROL`, `1` when `NUM_SU > 0`), fixed `32` | Fixed `32` | **Yes**: fixed `32`; **report `VK_TRUE`** |
| **8-bit / 16-bit Storage** (`VK_KHR_{8,16}bit_storage`, Optional) | `EXT_CAP_FEATURE2[11:10]`, `lb`..`stsh` | 8/16-bit opcodes raise `INVALID_OP` | No (`VK_FALSE` when `0`) |
| **Shader Int8** (`shaderInt8`, Optional) | `EXT_CAP_FEATURE2[12]`, `custom-2` `iadd4`..`packb4` | Int8 opcodes raise `INVALID_OP` | No (`VK_FALSE` when `0`) |
| **Int64 Atomics** (`VK_KHR_shader_atomic_int64`, Optional) | `EXT_CAP_FEATURE2[13]`, `atom64`/`atoms64` | `fmt = 01` atomics raise `INVALID_OP` | No (`VK_FALSE` when `0`) |
| **Integer Dot Product** (**Mandatory**) | `EXT_CAP_FEATURE2[14]` (`CAP_SHADER_INT_DOT_PRODUCT`), `custom-2` `sdot*`/`udot*` | `fmt = 01` dot-product ops raise `INVALID_OP` | **Yes**: scalar `mul`/`add`/`sel`; **report `VK_TRUE`** |
| **ASTC LDR / HDR** (`VK_EXT_texture_compression_astc_hdr`, Optional) | `EXT_CAP_FMT0[8]` (`CAP_ASTC`), `EXT_CAP_FEATURE2[15]` (`CAP_ASTC_HDR`) | `FMT[0xA0..0xBB] == 0` when `CAP_ASTC == 0`, `FMT[0xC0..0xCD] == 0` when `CAP_ASTC_HDR == 0`, `INVALID_OP` | No (`VK_FALSE` when `0`) |
| **Sampler Minmax** (`VK_EXT_sampler_filter_minmax`, Optional) | `EXT_CAP_FEATURE2[16]`, `flags[2:1]`, `FMT2[34]`/`[46]` | `FMT2` reads `0`, `reduction_mode != 0` raises `INVALID_OP` | No (`VK_FALSE` when `0`) |
| **Sampler Y'CbCr** (`VK_KHR_sampler_ycbcr_conversion`, Optional) | `EXT_CAP_FEATURE2[17]`, `0xD0..0xD5`, `0x17`, `FMT2[38..41]`/`[50..53]` | `0x17` raises `KICK_ABSENT`; `0xD0..0xD5` raises `INVALID_OP` | No (`VK_FALSE` when `0`) |
| **Inline Uniform Block** (**Mandatory**) | `EXT_CAP_FEATURE2[18]`, `CMD_LOAD_CONST` `flags[0]` | `flags[0] == 1` raises `KICK_ABSENT` | **Yes**: ordinary UBO memory backing; **report `VK_TRUE`** |
| **Multiview** (`VK_KHR_multiview`, **Mandatory**) | `EXT_CAP_FEATURE2[20]` (`CAP_MULTIVIEW`), `view_mask`, `view_idx` (`126`) | Non-zero `view_mask` raises `KICK_ABSENT` | Mandatory `1` in `CAP_VK13_PROFILE`; **iff the bit is 1 (always 1 on a profile device)** |
| **Protected Memory** (`protectedMemory`, Optional) | `EXT_CAP_FEATURE2[21]`, `0x12 flags[0]`, `0x10 flags[5]` (display scanout also `Word 18[24]`) | `0x12 flags[0]` / `0x10 flags[5]` raise `KICK_ABSENT` | No (`VK_FALSE` when `0`) |
| **Vulkan Memory Model** (**Mandatory**) | `EXT_CAP_FEATURE2[22]`, `fence` `imm[7:3]`, `.acq`/`.rel`/`.acq_rel` | Non-zero encodings raise `INVALID_OP` | **Yes**: base `fence 1|2` / `fence 4` + `wait` + `atom*`; **report `VK_TRUE`** |
| **Shader Draw Parameters** (`shaderDrawParameters`, Optional) | Not supported in GHCI 1.1 hardware (`BaseVertex`/`BaseInstance`/`DrawIndex`) | N/A | Report `shaderDrawParameters = VK_FALSE` |
| **Pipeline Creation Cache Control / Maintenance4** (**Mandatory**) | Driver-side (`maxBufferSize = min(2^32 - 1, largest mappable range) >= 2^30`, `compute_local_size`) | N/A | **Yes**; **report `VK_TRUE`** |

Appendix A. Driver initialization (informative)
-----------------------------------------------

A typical start, following the rules above:

1. Read `GHCI_MAGIC` and `GHCI_VERSION`; stop unless major version is 1 (`(GHCI_VERSION >> 16) == 1`). Note `minor = GHCI_VERSION & 0xFFFF` (`0` = GHCI 1.0, `>= 1` = GHCI 1.1; if the minor version is `0`, apply the 1.0-device rules of §16.1).
2. Read `BOOT_CAPS` (`0x008`) to verify `CAP_BOOT_CP == 1`, check `VA_BITS_ENC` / `PA_BITS_ENC`, and detect present control-path windows (`CAP_BOOT_MEM`, `CAP_PROT`, `CAP_BOOT_CPFW`, `CAP_BOOT_BOOT_DISP`).
3. If `BOOT_CAPS.CAP_BOOT_MEM == 1`, read `MEM_VRAM_BASE/SIZE`, `MEM_FW_VRAM_BASE/SIZE`, `MEM_HOST_LIMIT`, and `MEM_WINDOW_SIZE` (`0x100..0x12F`), verify the attach-time VRAM/`MEM_HOST_LIMIT`/`CAP_PROT` invariants (§3.2.0), and set the OS DMA mask to `MEM_HOST_LIMIT` when it is non-zero (else $2^{\text{PA\_BITS}}$; when `CAP_MMU == 0`, also keep Category-1 unit-addressed host allocations below $2^{\max(\text{VA\_BITS}, 32)}$, §11.2, §11.3). If `BOOT_CAPS.CAP_BOOT_BOOT_DISP == 1` (PCIe binding), read `BOOT_DISP_*` if preserving a boot framebuffer before takeover (§13.3).
4. If `STATUS.FAULTED` is asserted, write `CTRL.RESET` and wait for it to clear. Wait for `STATUS.MEM_READY == 1` (memory calibration completed).
5. If `BOOT_CAPS.CAP_PROT == 1` (only when `CAP_MMU == 0` and `MEM_VRAM_SIZE == 0`), read `PROT_CAPS` / `PROT_TABLE_BYTES`, allocate and zero-fill the table in host memory (below `MEM_HOST_LIMIT` when `CAP_BOOT_MEM == 1 && MEM_HOST_LIMIT != 0`, else below $2^{\text{PA\_BITS}}$), and write `PROT_TABLE_HI` then `PROT_TABLE_LO` (with `PROT_TABLE_LO[0] ENABLE = 1`) while `IDLE`; this is required before client sessions can be opened (§11.6).
6. Allocate the primary command ring, 64-bit fence memory, and capability query response buffer (`CMD_QUERY_CAPS` destination) in host memory. Write `RING_BASE_LO`, `RING_BASE_HI` (host DMA physical address or IOVA), and `RING_SIZE`.
7. If `BOOT_CAPS.CAP_BOOT_CPFW == 1`, start the CP firmware (§4.3).
8. Clear `IRQ_STATUS` (write 1 to clear), set `IRQ_ENABLE`, set `CTRL.WDT_EN = 1`, set `CTRL.IRQ_GLOBAL = 1`, and set `CTRL.RUN = 1`.
9. Issue `CMD_QUERY_CAPS` (`0x15`; inspect `Word 1[15:0]` Block Format Version `>= 1` [`1` in GHCI 1.0, `>= 2` in GHCI 1.1, matching §16.1] and `Word 1[31:16]` `CAP_DWORDS`, re-issuing with `roundup(4 * CAP_DWORDS, 64)` bytes if needed to read the complete `FMT[id]` and GHCI 1.1 `FMT2[id]` tables, `Word 18` `EXT_CAP_FEATURE2`, and `Word 14` `MAX_SESSIONS`), `CMD_FAULT_LOG_SETUP` (`0x16`, mandatory before client sessions are opened when `CAP_MMU == 1 || CAP_PROT == 1`, §10), and (if `CAP_MMU == 1`) `CMD_VM_QUERY_PT_MEM` (`0x17`), followed by `CMD_FENCE` to the command ring; ring the doorbell via `RING_WPTR` and wait for fence completion.
10. If `CAP_MMU == 1`, allocate Session 0's initial page table memory (`init_pt_bytes`, `init_pt_align`) from VRAM (outside `MEM_FW_VRAM` in discrete configs) or host memory (UMA), and submit `CMD_MMU_ENABLE` (`0x18`).
11. Begin application workloads: when `CAP_MMU == 1 || CAP_PROT == 1`, open client sessions (`CMD_SESSION_OPEN` `0x12`, driver-chosen 16-bit numbers `0x0001..0xFFFE`, at most `MAX_SESSIONS` at once) and set up mappings (`CMD_VM_MAP` `0x10`); when `CAP_MMU == 0 && CAP_PROT == 0`, execute directly under Session 0 using flat physical addresses in the unit-reachable flat ranges (§11.2, §11.6), and submit graphics/compute/display command packets.

On a fault or timeout: read `STATUS`, `FAULT_INFO`, `FAULT_SESSION`, `FAULT_ADDR`, `RING_RPTR` (before reset, if the faulting ring position is desired), `SESSION_ACTIVE` (and the `0x16` fault log ring).
Reset via `CTRL.RESET`, restart the CP firmware if `CAP_BOOT_CPFW == 1` (§4.3), restore `RING_WPTR = 0`,
re-zero and re-enable the `PROT` table if `CAP_PROT == 1`,
re-initialize `CMD_FAULT_LOG_SETUP` / `CMD_VM_QUERY_PT_MEM` / `CMD_MMU_ENABLE`,
re-map Session 0, re-open client sessions via `CMD_SESSION_OPEN`, and complete outstanding fences by writing the expected 64-bit monotonic sequence `target_seq` to memory (section 10).
