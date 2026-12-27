# GHCI 1.0 Windows WDDM 2.x Display & GPU Driver Architecture (`drivers/wddm2`)

- **Document Status**: Finalized Architecture Design (Aligned with GHCI 1.0 Step 2a Headers & Spec)
- **Target Hardware**: Lumiere / Amaterrace GPU implementing **GHCI Version 1.0** (`0x00010000`, [ghci.md](../../spec/ghci-1.0.md), [include/ghci_regs.h](../../include/ghci_regs.h), [include/ghci_cmd.h](../../include/ghci_cmd.h), [include/gsi1_isa.h](../../include/gsi1_isa.h))
- **Target OS / Driver Model**: Windows 10 / Windows 11 x64 (`DXGKDDI_INTERFACE_VERSION_WDDM2_0` minimum, targeting `WDDM2_4`–`WDDM3_0` optional hooks)
- **Reference Implementations**:
  - Linux DRM/KMS KMD: [drivers/linux-dri/](../linux-dri/) (`ghci_drv.h`, `ghci_hw.c`, `ghci_vm.c`, `ghci_sched.c`, `ghci_disp.c`, `ghci_ioctl.c`)
  - Mesa User-Mode Vulkan (Linux reference only): [drivers/mesa/ghci/](../mesa/ghci/) (`common/ghci_dev.c`, `vulkan/ghcivk_private.h`). Its NIR-based `compiler/gsi1*` is **not** used on Windows.
  - Windows Shader Compiler (ported, zero Mesa/NIR dependency): zedBSD `src/drivers/gpu/compiler/` (`ir.h`, `spirv.c`/`spirv.h` + `spirv-*.inc` lowering, `optimize.c`/`optimize.h`) and `src/drivers/gpu/ghci/compiler/` (`gsi1-compile.c`/`.h`, `gsi1-abi.h`, `gsi1-spill.c`, `gsi1-schedule.c`, `gsi1-encode.c`, `gsi1-texture.c`, `gsi1-image.c`, `gsi1-memory.c`, `gsi1-io.c`) — see §4.1.
  - Command Wire Basis: GHCI 1.0 packet format ([include/ghci_cmd.h](../../include/ghci_cmd.h)) is modeled on **Venus Wire** command serialization — see §1.3.

---

## 1. Scope, Driver Model & Stack Strategy

### 1.1 Why Full WDDM 2.x Instead of KMDOD

GHCI 1.0 exposes a full programmable 3D/Compute Command Processor (`GHCI_BOOT_CAP_CP`), structured ring submission, 64-bit fences, optional autonomous MMU (`GHCI_BOOT_CAP_MMU`), optional physical-range protection table (`GHCI_BOOT_CAP_PROT`), blitter (`GHCI_DEV_CAP_BLT`), and an integrated display subsystem (`GHCI_DEV_CAP_DISP`, Display Service Queue `0x50..0x57`, plus PCIe `GHCI_BOOT_CAP_BOOT_DISP`).

A **KMDOD (Kernel-Mode Display-Only Driver)** is unsuitable because Windows `dxgkrnl` disables `VidMm`, `VidSch`, GPUVA, hardware 3D/compute context creation, monitored fences, and user-mode driver (UMD) loading for KMDODs. Only **Full WDDM 2.x** (`DXGKDDI_INTERFACE_VERSION >= DXGKDDI_INTERFACE_VERSION_WDDM2_0`) provides:

1. **Unified & Discrete Memory Management (`VidMm`)**: Explicit local VRAM vs host aperture segments, CPU cache-coherency tracking, and `D3DKMTCreateAllocation2` / `D3DKMTLock2` zero-copy residency.
2. **GPU Virtual Addressing (`VidMm` GPUVA)**: Native per-process virtual address spaces (`DxgkDdiCreateProcess`, `D3DKMTMapGpuVirtualAddress`, `DxgkDdiSubmitCommandVirtual`) that align with GHCI 1.0's `CAP_MMU` model, while retaining flat physical/aperture DMA fallback (`DxgkDdiRender` / `DxgkDdiPatch`, with optional `CAP_PROT` session isolation) when `CAP_MMU == 0`.
3. **Hardware Scheduling & Monitored Fences (`VidSch`)**: 64-bit monotonic fences (`CMD_FENCE` / `CMD_WAIT_FENCE`), low-overhead user-mode waits, and per-context TDR recovery (`DxgkDdiResetFromTimeout`).
4. **DWM Composition & Modern Display (`VidPn`)**: WDDM 2.x `VidPn` topology, VSync interrupt reporting, hardware cursor, and smooth handoff from UEFI GOP boot display.
5. **Ecosystem Compatibility**: Native loading of both a Windows Vulkan ICD (`ghci_vk.dll`) and D3D11/D3D12 UMDs (`ghci_umd.dll`).

### 1.2 User-Mode Driver Stack Strategy (Path A vs. Path B)

```
+-------------------------------------------------------------------------+
|                       Windows Applications & DWM                        |
|   Vulkan Apps     OpenGL/GLES Apps     D3D11/D3D12 Apps & DWM           |
+--------+-----------------+--------------------+-------------------------+
         |                 |                    |               |
         |         +-------v-------+    +-------v-------+       |
         |         | WGL-on-VK or  |    | DXVK / vkd3d  |       |
         |         | ANGLE (GL->VK)|    | (D3D11/12->VK)|       |
         |         +-------+-------+    +-------+-------+       |
         |                 |                    |               |
         v                 v                    v               v
+--------------------------------------------------------+  +-------------+
|       Path A: Windows Vulkan ICD (ghci_vk.dll)         |  |   Path B:   |
|  ghcivk core + zedBSD spirv.c->ir.h->gsi1-compile      |  | Native UMD  |
|  + ghci_os_win32.c (D3DKMT* Win32k Thunks)             |  | ghci_umd.dll|
+---------------------------+----------------------------+  | OpenAdapter |
                            |                               | 12 (+D3D11- |
                            |                               | On12); DXIL/|
                            |                               | DXBC->ir.h  |
                            |                               +------+------+
                            |                                      |
+---------------------------v--------------------------------------v------+
|                 Windows Graphics Kernel (dxgkrnl.sys)                   |
|                 VidMm (Memory & GPUVA)  |  VidSch (Scheduling & TDR)    |
+-----------------------------------------+-------------------------------+
                                          | DXGKDDI (WDDM 2.x)
+-----------------------------------------v-------------------------------+
|                         GHCI KMD (ghci_kmd.sys)                         |
| Session Virt. (MAX_SESSIONS) | Ring Serializer | DISP2 VidPn | TDR/PM   |
+-----------------------------------------+-------------------------------+
                                          | PCIe BAR0 MMIO + Host DMA
+-----------------------------------------v-------------------------------+
|                    GHCI 1.0 GPU Hardware (KC705 / ASIC)                 |
+-------------------------------------------------------------------------+
```

#### Path A — Fastest GPU Bring-Up: Windows Vulkan ICD + Layered APIs
- **Primary Deliverable**: `ghci_vk.dll`. The ICD core (device/memory/cmd-buffer/descriptor/pipeline objects) is ported from [drivers/mesa/ghci/vulkan/](../mesa/ghci/vulkan/), but its **shader path is the ported zedBSD compiler, not Mesa NIR**: `vkCreateShaderModule`/`vkCreate*Pipelines` hand SPIR-V words directly to `ghci_gsi1_compile()` (SPIR-V -> `spirv.c` `drv_gpu_shader_parse()` -> `ir.h` scalar SSA IR -> `optimize.c` `drv_gpu_shader_optimize()` -> `gsi1-compile.c` `ghci_gsi1_compile_ir()` -> 64-bit GSI1 words). No `nir`, `spirv_to_nir`, or Mesa `compiler/` objects are linked (§4.1). A fully Mesa-free ICD core (replacing Mesa `vk_runtime`/WSI with logic ported from zedBSD `src/drivers/gpu/ghci/vk/` `vk-command.c`/`vk-execute.c`) is an optional follow-up; it does not change the compiler or wire contracts below.
- **OS Abstraction**: Replace [drivers/mesa/ghci/common/ghci_dev.c](../mesa/ghci/common/ghci_dev.c) (`drmIoctl` / `mmap` / `drmSyncobj`) with a thin `ghci_os_win32.c` backend invoking `gdi32.dll` / `D3DKMT*` thunks (`D3DKMTOpenAdapterFromLuid`, `D3DKMTCreateDevice`, `D3DKMTCreateContextVirtual`, `D3DKMTCreateAllocation2`, `D3DKMTMapGpuVirtualAddress`, `D3DKMTLock2`, `D3DKMTSubmitCommand`, `D3DKMTCreateSynchronizationObject2` for Monitored Fences, `D3DKMTPresent`).
- **WSI**: Use Mesa's `vulkan/wsi/wsi_common_win32.c` (`VK_KHR_win32_surface`) backed by `D3DKMTPresent` / DXGI swapchain interop.
- **API Coverage on Day 1**:
  - **Vulkan 1.0–1.2**: Native via `ghci_vk.dll`.
  - **OpenGL / GLES**: GLES/WebGL via **ANGLE**'s Vulkan backend; desktop OpenGL via a separately packaged WGL-on-Vulkan ICD (e.g. Zink as an optional `opengl32.dll` ICD component). Both are *clients* of `ghci_vk.dll` through the public Vulkan API; neither is linked into, nor required to build, `ghci_vk.dll`.
  - **D3D11 / D3D12**: **DXVK** and **vkd3d-proton** for rapid application validation before native D3D UMDs mature. Their DXBC/DXIL -> SPIR-V output reaches the GHCI compiler exactly like native Vulkan SPIR-V (`spirv.c -> ir.h -> gsi1-compile`).
  - **DWM Acceleration**: Windows DWM composes through the D3D11 runtime, which needs a registered D3D10/11 UMD (`UserModeDriverName`) — DXVK cannot serve DWM. Until Path B (`OpenAdapter12` + `D3D11On12`) is registered, `ghci_kmd.sys` supports WDDM BasicDisplay / WARP fallback for DWM while `ghci_vk.dll` exercises full 3D/compute hardware directly.

#### Path B — Native D3D12 UMD (`ghci_umd.dll`) + `D3D11On12`
- **Entrypoints & INF Registration**: `OpenAdapter12` (D3D12 UMD, `D3D12DDI_INTERFACE_VERSION`) is exported from `ghci_umd.dll` and registered in `ghci_gpu.inf` under `UserModeD3D12DriverName` (and `UserModeD3D12DriverNameWow` for 32-bit WOW64 if built). D3D11 (and therefore DWM) is served by Microsoft's **`D3D11On12`** mapping layer — which implements the D3D10/11 UMD DDI on top of D3D12 — registered under `UserModeDriverName` (`d3d11on12.dll`) once Path B's VS/PS/CS and resource/swapchain paths are enabled; during Phase 1–3 bring-up before `ghci_umd.dll` is deployed, `UserModeDriverName` is omitted so Windows DWM falls back cleanly to WARP/BasicDisplay composition over `ghci_kmd.sys`'s VidPn scanout. A direct `OpenAdapter10_2` UMD is not required for DWM and remains an optional later optimization.
- **D3D12-to-GHCI Mapping**:
  - **Command Lists (`ID3D12GraphicsCommandList`)**: Record GHCI secondary command buffer chunks (Venus-Wire-modeled GHCI packets per §1.3, chained with `CMD_EXECUTE_COMMANDS`), identical in structure to `ghcivk_cmd_buffer`, submitted via `pfnSubmitCommandCb` (MMU) or `pfnRenderCb` (Flat).
  - **Root Signatures & Descriptor Heaps** (bound per the zedBSD `gsi1-abi.h` ABI, shared with Path A):
    - 32-bit root constants -> `CMD_LOAD_CONST` into the 512-word constant bank: bytes 0–95 in `c0..c23` (`GSI1_ABI_BANK_PUSH_LOW`), bytes 96–127 in `c32..c39` (`GSI1_ABI_BANK_PUSH_HIGH`; 128 B total = `GSI1_ABI_PUSH_BYTES`); `c28..c31` hold the set-2/set-3 table addresses (`GSI1_ABI_BANK_SET(s) = 24 + 2s`); root-descriptor dynamic offsets go to `c40..c71` (`GSI1_ABI_BANK_DYNAMIC`, up to `GHCI_GSI1_DYNAMIC_OFFSETS = 32`).
    - Texture SRVs -> set-0 texture table (`GhciTextureDescriptor`, 32 B); samplers -> set-0 sampler table (`GhciSamplerDescriptor`, 16 B); CBVs, buffer SRVs/UAVs, typed (texel) buffers and storage-image UAVs -> set-2 **resource table** (16-byte units: buffer = 1 unit, texture = 2 units, `GSI1_ABI_RESOURCE_TABLE_BYTES = 4096`); set 3 = driver table (per-stage scratch addresses for spilling). Tables bound via `CMD_BIND_DESCRIPTOR_TABLE`.
    - Hardware constraint handling: the GSI1 texture-instruction immediates (`tex_field`/`samp_field`, 6 bits each, `gsi1_isa.h`) give **64 texture slots + 64 sampler slots per pipeline** (`GHCI_GSI1_TEXTURE_SLOTS = 64`, `GHCI_GSI1_SAMPLER_SLOTS = 64`, shared by the pipeline's VS/FS) and **128 resource-table entries** (`GHCI_GSI1_RESOURCES = 128`). The compiler records only the slots a program actually references (`struct ghci_gsi1_bindings`), so D3D12 descriptor-heap ranges are compacted at draw time into those slots (mirroring `ghcivk_descriptor_set.c`). FL11 limits of 16 samplers, 14 CBVs/stage and 8 UAVs fit directly; the 128-SRV/stage API slot count is served because only *statically referenced* SRVs consume slots — a PSO referencing >64 distinct sampled textures fails creation with `E_INVALIDARG` and is tracked as an HLK risk item.
  - **PSOs & Shader Compilation** (no Mesa NIR, no `dxil_to_nir`): DXIL (SM6.x) / DXBC (SM4.0–5.1, which `D3D11On12` forwards for D3D11 apps and DWM) -> **`DXIL/DXBC -> ir.h` frontend** (`umd/d3d/compiler/`, §4.1) -> `drv_gpu_shader_optimize()` -> `ghci_gsi1_compile_ir()` -> 64-bit GSI1 code (`struct ghci_gsi1_program`: `used_regs` 1..63, `lds_bytes` ≤ 16384, `varying_count`, `scratch_bytes`, `bindings`) + `GhciPipelineState` (128B) / `GhciPipelineStateExt` (256B when GS/Tess are advertised in `GHCI_CAP_WORD_SHADER_STAGES`).
  - **D3D11On12 / DWM FL11 Requirements**: D3D12 (and so `D3D11On12`) requires **Feature Level 11_0** minimum: VS/PS/CS 5.0, GS, and HS/DS tessellation. The ported `ir.h` has `DRV_GPU_STAGE_VERTEX/FRAGMENT/COMPUTE/GEOMETRY` (GS up to `DRV_GPU_IR_MAX_GEOMETRY_INVOCATIONS = 32`); Path B adds tessellation-control/evaluation stages to the Windows copy of `ir.h` + `gsi1-io.c`, targeting `GhciPipelineStateExt` when `SHADER_STAGES` advertises tessellation, else lowering HS + fixed-function tessellator + DS to a compute pre-pass feeding a VS-only draw. DWM itself only needs VS/PS + sampling, so DWM acceleration is unblocked as soon as VS/PS/CS + `D3D11On12` work; reporting FL11_0 is gated on GS/Tess passing conformance.

### 1.3 GHCI Command Protocol Basis (Venus Wire) & WDDM 2.x Submission Path

- **Wire Basis**: GHCI 1.0's binary command wire ([include/ghci_cmd.h](../../include/ghci_cmd.h), `ghci.md §6`) is derived from / modeled on **Venus Wire** command serialization (the Vulkan command-stream encoding used by Mesa's Venus driver and virglrenderer): a flat, little-endian, 4-byte-granular stream of self-describing commands, each a command-type word followed by fixed-layout, naturally aligned arguments, with no host pointers — only 64-bit GPU addresses and driver-chosen IDs (Venus object IDs ≈ GHCI session IDs / GPU VAs).
- **GHCI Specialization**: The command-type word becomes the single-dword packet header `GHCI_MAKE_HEADER(opcode[7:0], dwords[15:8], flags[31:16])`; arguments are fixed-size structs (`GhciCmd*`) the **CP hardware** decodes directly (no host-side decoder/renderer), forbidden opcodes trap per session (`PROT_FAULT`), and streams are chained with `CMD_EXECUTE_COMMANDS`.
- **What it is NOT on Windows**: This is **not a Virtio-GPU paravirtualized transport**. There is no virtqueue, no `VIRTIO_GPU_CMD_SUBMIT_3D`, no virglrenderer/host Vulkan, and no Venus ring shared with a hypervisor. "Venus Wire" describes only the *encoding* of the packets.
- **WDDM 2.x Flow**:
  1. **UMD records** (`ghci_vk.dll` `ghcivk_cmd_buffer` / `ghci_umd.dll` command lists) GHCI packets via `common/include/ghci_pkt_emit.h` (wrapping `include/ghci_cmd.h`) into GPU-visible command buffers (GPUVA allocations in MMU mode) or into `dxgkrnl`-provided DMA buffers (flat mode).
  2. **UMD submits through `dxgkrnl`**: `pfnSubmitCommandCb` / `D3DKMTSubmitCommand` (MMU, `CAP_MMU == 1`) or `pfnRenderCb` / `D3DKMTRender` (flat, `CAP_MMU == 0`). `VidMm` handles residency; `VidSch` schedules.
  3. **KMD (`ghci_kmd.sys`) executes on the hardware ring**: MMU mode -> `DxgkDdiSubmitCommandVirtual` emits `CMD_BIND_SESSION(S)` + `CMD_EXECUTE_COMMANDS(va, dwords)` + `CMD_FENCE` into the single primary ring (§3.2 Mode B, §3.3); flat mode -> `DxgkDdiRender` copies/validates (`flat_validate.c`), `DxgkDdiPatch` patches addresses, and `DxgkDdiSubmitCommand` writes the validated dwords inline into the ring (§3.2 Mode A). `RING_WPTR` doorbell, `CMD_FENCE` completion -> `DXGK_INTERRUPT_DMA_COMPLETED`.

---

## 2. Proposed Directory Layout under `drivers/wddm2/`

```
drivers/wddm2/
├── DESIGN.md                       # This architecture document
├── CMakeLists.txt                  # Top-level build (host tests, common, UMD)
├── Directory.Build.props           # Shared EWDK / MSBuild properties (x64, WDK_VER)
├── ghci.sln                        # Visual Studio / EWDK solution (KMD + INF + UMD)
│
├── common/                         # OS-independent & Win32/KMD shared code
│   ├── include/
│   │   ├── ghci_kmd_umd_iface.h    # Private driver data structs (AdapterInfo, AllocationInfo,
│   │   │                           #   ContextData, CommandBufferHeader, PatchLoc extensions)
│   │   ├── ghci_pkt_emit.h         # Inline Venus-Wire-modeled GHCI packet builders (wrapping include/ghci_cmd.h)
│   │   └── ghci_os.h               # OS abstraction for the Vulkan ICD core (BO/VM/Sync/Submit)
│   └── src/
│       └── ghci_os_win32.c         # D3DKMT* implementation of ghci_os.h (for Path A Vulkan ICD)
│
├── compiler/                       # Shared shader compiler (Path A + Path B), ported from zedBSD, zero Mesa deps
│   ├── compat/                     # Shims: kern/kcrt.h, kern/kmem.h, uapi/errno.h -> C runtime (kern_calloc/free/memset/memcpy)
│   ├── zed/drivers/gpu/compiler/   # ir.h, spirv.c/.h, spirv-*.inc lowering, optimize.c/.h (Zlib)
│   ├── zed/drivers/gpu/ghci/compiler/ # gsi1-compile.c/.h, gsi1-abi.h, gsi1_isa.h, gsi1-private.h, gsi1-spill.c,
│   │                               #   gsi1-schedule.c, gsi1-encode.c/.h, gsi1-texture.c, gsi1-image.c, gsi1-memory.c, gsi1-io.c
│   └── CMakeLists.txt              # Static lib ghci_compiler.lib (MSVC/clang-cl, also host Linux for tests)
│
├── kmd/                            # Kernel-mode display miniport driver (ghci_kmd.sys)
│   ├── ghci_kmd.vcxproj            # EWDK KMDF/WDDM driver project
│   ├── inc/
│   │   ├── ghci_kmd.h              # GHCI_ADAPTER, GHCI_DEVICE, GHCI_CONTEXT, GHCI_PROCESS_VM
│   │   ├── ghci_hw.h               # MMIO helpers, register init/reset/quiesce, capability query
│   │   ├── ghci_ring.h             # Primary ring allocator, CMD_NOP wrap padding, doorbell
│   │   ├── ghci_session.h          # MAX_SESSIONS-slot HW session virtualizer, 16-bit session IDs & shadow VMA RB/AVL tree
│   │   ├── ghci_sched.h            # VidSch virtual nodes, Monitored Fence & polling fallback
│   │   ├── ghci_vidmm.h            # Memory segments, paging buffers, flat command validator
│   │   └── ghci_disp.h             # Display Service Queue (DSQ 0x50..0x57) VidPn, I2C EDID, cursor, VSync, BOOT_DISP
│   └── src/
│       ├── driver_entry.c          # DriverEntry, DxgkInitialize, AddDevice, StartDevice, StopDevice
│       ├── pnp_power.c             # DxgkDdiSetPowerState (D0/D3), QueryInterface, Unload
│       ├── hw_init.c               # BAR0/BAR2 map, BOOT_CAPS, MEM/BOOT_DISP/PROT windows, reset, CMD_QUERY_CAPS, CMD_MMU_ENABLE
│       ├── hw_irq.c                # DxgkDdiInterruptRoutine, DpcRoutine, polled timer fallback
│       ├── ring.c                  # Ring buffer management, wrap-around NOP padding, WPTR write
│       ├── vidmm_segments.c        # QueryAdapterInfo (segments, VidMm/GpuMmu caps, DriverCaps)
│       ├── vidmm_paging.c          # BuildPagingBuffer (Map/Unmap aperture, UpdatePageTable, Transfer)
│       ├── session_mgr.c           # HW session virtualization (MAX_SESSIONS from Word 14), on-demand LRU eviction, VMA shadow replay
│       ├── flat_validate.c         # Flat-mode packet validator & DxgkDdiPatch address patching
│       ├── submit.c                # SubmitCommand, SubmitCommandVirtual, PreemptCommand, Fence
│       ├── tdr_dbg.c               # ResetFromTimeout, RestartFromTimeout, CollectDbgInfo, WDT
│       └── disp_vidpn.c            # VidPn topology, DSQ (0x50..0x57) modeset/flip/cursor/I2C/events, BOOT_DISP handover
│
├── umd/                            # User-mode drivers (Windows DLLs)
│   ├── vk/                         # Path A: Windows Vulkan ICD build glue
│   │   ├── CMakeLists.txt          # Windows/cross build: ghci_vk_entry.c + ghci_os_win32.c + ghci_compiler
│   │   ├── meson.build             # Windows cross/native Meson build: Mesa ghcivk ICD core + links ghci_compiler.lib (no NIR)
│   │   ├── ghci_vk_entry.c         # Path A ICD entrypoints (vk_icdNegotiateLoaderICDInterfaceVersion, vk_icdGetInstanceProcAddr)
│   │   └── ghci_vk_win32.def       # Exports vk_icdGetInstanceProcAddr / vk_icdNegotiateLoaderICDInterfaceVersion
│   └── d3d/                        # Path B: Native D3D12 UMD (ghci_umd.dll); D3D11 via D3D11On12
│       ├── ghci_umd.vcxproj
│       ├── inc/
│       │   ├── ghci_d3d_adapter.h
│       │   ├── ghci_d3d12_device.h
│       │   └── ghci_dxil_compiler.h  # DXIL/DXBC -> drv_gpu_shader_ir entry points
│       ├── compiler/               # DXIL/DXBC -> ir.h frontend (no Mesa NIR / microsoft/compiler)
│       │   ├── dxbc_container.c    # DXBC container chunks (DXIL, SHEX/SHDR, ISG1/OSG1/PSG1, PSV0, RTS0)
│       │   ├── dxil_bitcode.c      # LLVM 3.7 bitcode subset reader (DXIL)
│       │   ├── dxil_to_ir.c        # dx.op.* intrinsics, resource handles, CFG structurization -> ir.h
│       │   └── dxbc_to_ir.c        # SM4.0-5.1 token stream (D3D11On12/DWM shaders) -> ir.h
│       └── src/
│           ├── d3d12_adapter.c     # OpenAdapter12, GetCaps, CreateDevice
│           ├── d3d12_cmdlist.c     # Graphics/Compute/Copy command list -> GHCI packets
│           ├── d3d12_pso.c         # Root signature, PSO baking, DXIL/DXBC->ir.h->ghci_gsi1_compile_ir()
│           └── d3d12_resource.c    # Heaps, descriptors, pfnAllocateCb / pfnMapGpuVirtualAddressCb
│
├── inf/                            # Driver installation & signing metadata
│   ├── ghci_gpu.inf                # PCI\VEN_10EE&DEV_7024 (KC705) + GHCI generic class IDs, WDDM2 reg keys
│   └── ghci_icd.json               # Windows Vulkan ICD manifest (installed via INF AddReg)
│
└── tests/                          # Pre-hardware host unit & integration tests
    ├── CMakeLists.txt
    ├── mock_dxgkrnl/               # Host/Windows user-space mock of DxgkCb* + software GHCI CP model
    │   ├── mock_dxgkrnl.h
    │   ├── mock_dxgkrnl.c
    │   └── mock_ghci_hw.c          # Simulates BAR0/0x100..0x1DF regs, ring fetch, MAX_SESSIONS (Word 14), MMU_ENABLE, PROT grants, DSQ, fences
    ├── test_session_virt.c         # > MAX_SESSIONS processes stress test (LRU eviction, replay, fault isolation) + no-eviction case
    ├── test_compiler.c             # SPIR-V and DXIL/DXBC corpus -> ghci_compiler.lib (spills, 64/64/128 slot limits)
    ├── test_flat_validator.c       # Fuzz/negative tests for privileged opcode rejection in flat mode
    ├── test_ring_wrap.c            # Ring wrap-around CMD_NOP padding & WPTR/RPTR accounting
    └── test_vidpn_disp2.c          # Mode enumeration, I2C EDID parsing, boot FB handover logic
```

---

## 3. KMD (`ghci_kmd.sys`) Design Mapped to GHCI 1.0 Hardware

### 3.1 Device Bring-Up, BAR Mapping & Memory Segments

#### 3.1.1 Identification & `DxgkDdiStartDevice` Initialization Sequence
Matching [ghci.md §15.2](../../spec/ghci-1.0.md) and [drivers/linux-dri/ghci_hw.c](../linux-dri/ghci_hw.c):
1. **PCIe Matching & Verification**:
   - INF binds PCIe functions (initially `PCI\VEN_10EE&DEV_7024` for Xilinx KC705 Gen2x4, plus vendor-assigned IDs).
   - `DxgkDdiStartDevice` translates PCI resources (`CM_RESOURCE_TYPE_MEMORY` for BAR0, optional BAR2, and `CM_RESOURCE_TYPE_INTERRUPT` for MSI/MSI-X/INTx).
   - Map BAR0 (`>= 0x200` bytes `GHCI_CANONICAL_MMIO_BYTES`; canonical 4 KiB+ page) via `MmMapIoSpaceEx(..., PAGE_READWRITE | PAGE_NOCACHE)`.
   - Verify `GHCI_REG_MAGIC` (`0x000`) == `GHCI_MAGIC_VALUE` (`0x47484349`, `"GHCI"`) and `GHCI_REG_VERSION >> 16` == `1`. Fail start (`STATUS_DEVICE_CONFIGURATION_ERROR`) if mismatched or if `GHCI_BOOT_CAP_CP` (`0x008` bit 0) is `0`.
2. **Control-Path Windows (`0x100..0x1DF`, gated by `GHCI_REG_BOOT_CAPS`)**:
   - `GHCI_BOOT_CAP_MEM` (`bit 3`): read `GHCI_REG_MEM_VRAM_BASE_LO/HI` (`0x100/0x104`), `GHCI_REG_MEM_VRAM_SIZE_LO/HI` (`0x108/0x10C`), `GHCI_REG_MEM_FW_VRAM_BASE_LO/HI` (`0x110/0x114`), `GHCI_REG_MEM_FW_VRAM_SIZE_LO/HI` (`0x118/0x11C`), `GHCI_REG_MEM_HOST_LIMIT_LO/HI` (`0x120/0x124`), `GHCI_REG_MEM_WINDOW_SIZE_LO/HI` (`0x128/0x12C`), and `GHCI_REG_MEM_WINDOW_CTRL` (`0x130`).
   - `GHCI_BOOT_CAP_BOOT_DISP` (`bit 5`, PCIe binding only): read `GHCI_REG_BOOT_DISP_STATUS` (`0x140`); if `GHCI_BOOT_DISP_STATUS_ACTIVE` is set, read `FORMAT` (`0x144`), `WIDTH` (`0x148`), `HEIGHT` (`0x14C`), `STRIDE` (`0x150`), and `FB_OFFSET_LO/HI` (`0x158/0x15C`) **before** any display takeover command.
   - `GHCI_BOOT_CAP_PROT` (`bit 2`, present only when `GHCI_BOOT_CAP_MMU == 0`): read `GHCI_REG_PROT_CAPS` (`0x1D0`) and `GHCI_REG_PROT_TABLE_BYTES` (`0x1D4`).
3. **Reset, Memory Ready, PROT Setup & Ring Bring-Up**:
   - Compute `PA_BITS = 40 + GHCI_BOOT_CAP_PA_BITS(boot_caps)` and `VA_BITS = 30 + GHCI_BOOT_CAP_VA_BITS(boot_caps)`.
   - Compute effective host DMA ceiling: if `MEM_HOST_LIMIT > 0` (e.g., 2 GiB KC705 PCIe window without IOMMU), clamp all host physical DMA allocations (`RING_BASE`, fence page, caps buffer, PT memory, PROT table, aperture pages, scanout buffers) below `MEM_HOST_LIMIT`. Note: `RING_BASE_LO/HI`, `CMD_FENCE`, `CMD_FLIP`, `PROT_TABLE_LO/HI`, and `CMD_VM_MAP.phys` all accept 64-bit addresses up to `PA_BITS` (40–48 bits) when `MEM_HOST_LIMIT == 0`.
   - Issue `GHCI_CTRL_RESET` (`0x014`), poll `GHCI_CTRL_RESET == 0`, and **explicitly wait for `GHCI_STATUS_MEM_READY == 1`** (`0x010` bit 12) before touching memory or starting the ring (`ghci.md §10`).
   - Allocate host DMA buffers (`MmAllocateContiguousMemorySpecifyCache` or `DMA_ADAPTER::AllocateCommonBuffer`):
     - Primary Command Ring: 256 KiB (64-byte aligned, power-of-2 in `4 KiB..16 MiB`).
     - KMD Fence Page: 4 KiB coherent page (`fence_va` / `fence_pa`).
     - Capability Query Buffer: 4 KiB (64B-aligned, `GHCI_CAPS_STD_BYTES = 768` bytes used by `CMD_QUERY_CAPS`).
     - Fault Log Ring (if `CAP_MMU == 1 || CAP_PROT == 1`): 4 KiB (32B-aligned, 128 × 32B `GhciFaultRecord` entries) + 8B writeback.
     - PROT Table (if `CAP_MMU == 0 && CAP_PROT == 1`): `GHCI_REG_PROT_TABLE_BYTES` (4 KiB-aligned, zero-initialized, programmed to `GHCI_REG_PROT_TABLE_LO/HI` with `GHCI_PROT_TABLE_ENABLE` while `IDLE`). The PROT table contents are **CP-owned** (`ghci.md §11.6`).
     - Display Event Ring (if `GHCI_DEV_CAP_DISP == 1`): 4 KiB (64B-aligned, 128 × 32B `GhciDisplayEventRecord` entries) + 8B writeback.
   - Program `RING_BASE_LO/HI`, `RING_SIZE`, `WDT_CYCLES`, `IRQ_ENABLE`, set `CTRL = GHCI_CTRL_RUN | GHCI_CTRL_WDT_EN | (polled ? 0 : GHCI_CTRL_IRQ_GLOBAL)`.
   - Submit `CMD_QUERY_CAPS` (`0x15`) + `CMD_FENCE` (`0x33`) to populate the 192-dword capability block (`GCLK_HZ`, `DEVICE_CAPS`, `EXT_CAP_FEATURE`, `MEM_CACHE_CFG`, `PROT_CAPS`, `GHCI_CAP_WORD_SESSION_LIMITS` Word 14 `MAX_SESSIONS`, `SHADER_STAGES`, `DISP_*`, `FMT_*`).
   - If `CAP_MMU == 1 || CAP_PROT == 1`: submit `CMD_FAULT_LOG_SETUP` (`0x16`).
   - If `CAP_MMU == 1`: submit `CMD_VM_QUERY_PT_MEM` (`0x17`) to read `GhciVmPtMemInfo` (`init_pt_bytes`, `init_pt_align`, `table_page_bytes`, `table_page_align`), allocate Session 0's initial page table memory, and submit `CMD_MMU_ENABLE` (`0x18`) + `CMD_FENCE` (`0x33`).
   - If `GHCI_DEV_CAP_DISP == 1`: submit `CMD_DISP_EVENT_SETUP` (`0x56`) to enable display event delivery.
4. **Boot Local Window Policy**:
   - Per `ghci.md §11.1` & `§13.3`, BAR2 (`MEM_WINDOW_SIZE`) exists **solely** for UEFI GOP boot console access to local VRAM and has **no coherency with GPU L2**.
   - If `BOOT_DISP_STATUS.ACTIVE == 0`, immediately close the local window (`GHCI_MEM_WINDOW_CTRL = 0`). Otherwise keep it open until Windows commits its first `VidPn` / `CMD_FLIP` takeover onto a driver-managed surface, then close `GHCI_MEM_WINDOW_CTRL = 0` and reclaim only `[MEM_VRAM_BASE + BOOT_DISP_FB_OFFSET, ...)` (keeping `MEM_FW_VRAM` reserved).

#### 3.1.2 WDDM Memory Segments & Cache Coherency

`DxgkDdiQueryAdapterInfo` (`DXGKQAITYPE_QUERYSEGMENT4`) exposes segments conditioned on `GHCI_CAP_UMA` and `GHCI_REG_MEM_VRAM_SIZE`:

| Topology | Segment 0 (Aperture) | Segment 1 (Local VRAM) | Staging & Cache Coherency |
| :--- | :--- | :--- | :--- |
| **UMA** (`VRAM_SIZE == 0`) | **Aperture Segment** (`Aperture = 1`, `CpuVisible = 1`, `CacheCoherent = 1` on `_CCA`/snooped platforms, `PopulatedFromSystemMemory = 1`) | None | Zero-copy shared host DRAM. Write-combined (`MmWriteCombined`) for upload/GPU-read-mostly buffers, cached (`MmCached`) for readback when snooped. |
| **Discrete** (`VRAM_SIZE > 0`) | **Aperture Segment** (`Aperture = 1`, `CpuVisible = 1`, `CacheCoherent = 1` on PCIe, size e.g. `min(HOST_LIMIT, 1 GiB)` or `256 MiB..1 GiB`) | **VRAM Memory Segment** (`Aperture = 0`, `CpuVisible = 0`, Base = `MEM_VRAM_BASE`, Size = `MEM_VRAM_SIZE` minus `MEM_FW_VRAM_SIZE`) | **BAR2 is NOT exposed as `CpuVisible` VRAM** (no L2 coherency). CPU uploads/readbacks stage in Segment 0 (Aperture) and transfer to/from Segment 1 via `DxgkDdiBuildPagingBuffer` (`DXGK_OPERATION_TRANSFER`) emitting `CMD_COPY_BUFFER` / `CMD_COPY_IMAGE` under Session 0. |

- **Cache Coherency Assumptions (`ghci.md §11.4`, `§11.5`)**:
  - GHCI 1.0 PCIe endpoints **never set PCIe No-Snoop**; host memory accesses are PCIe-snooped (`CacheCoherent = 1`).
  - On non-coherent embedded/SoC ACPI platforms (missing `_CCA`), KMD clears `CacheCoherent` in segment flags so `VidMm` flushes/invalidates CPU caches on `Lock2`/paging, or maps host-visible allocations `MmWriteCombined` / `MmNonCached`.
  - GPU-side cache maintenance (`ICACHE`, `TEX`, `L1_DATA`, `DESCRIPTOR`, `L2`) is explicit via `CMD_BARRIER` (`0x31`) emitted by UMD in secondary buffers and `GHCI_FENCE_FLAG_HOST_FLUSH` (`bit 2`) on `CMD_FENCE`.

---

### 3.2 Addressing Modes (Flat vs. MMU) & Solving the Hardware Session Limit (`MAX_SESSIONS`)

`GHCI_BOOT_CAP_MMU` (`0x008` bit 1) selects between two WDDM addressing architectures at `DxgkDdiStartDevice` / `DxgkDdiQueryAdapterInfo` time:

#### Mode A: Flat Physical / Aperture Mode (`CAP_MMU == 0`, with Optional `CAP_PROT`)
- **WDDM Capabilities**: `DXGK_VIDMMCAPS::GpuMmuSupported = 0`. Allocations are pinned into Aperture Segment 0 (or VRAM Segment 1) during submission prep, and `VidMm` generates allocation lists + patch location lists.
- **PROT & `CMD_VM_MAP` Behavior (`CAP_MMU == 0`)**:
  - **When `CAP_PROT == 0`**: `CMD_SESSION_OPEN` / `CMD_SESSION_CLOSE` / `CMD_FAULT_LOG_SETUP` are absent (`KICK_ABSENT`); `CMD_BIND_SESSION` accepts only `GHCI_SESSION_KERNEL` (`0x0000`). Per W01, `CMD_VM_MAP` with `GHCI_SESSION_ALL` (`0xFFFF`) and `READ|WRITE` is accepted as a no-op.
  - **When `CAP_PROT == 1`**: The protection table (`0x1D0..0x1DF`) is **CP-owned** — KMD allocates `GHCI_REG_PROT_TABLE_BYTES` (4 KiB-aligned, zeroed), enables `GHCI_REG_PROT_TABLE_LO.ENABLE`, and manages client sessions (`1..MaxSessions`) via `CMD_SESSION_OPEN` (`init_pt_pa = 0`, `init_pt_bytes = 0`). Per W01, `CMD_VM_MAP` with `gpu_va == phys`, `pt_mem_* = 0` records PROT ownership; a `READ`-only map of another session's range consumes a PROT grant entry (returning `GHCI_VM_MAP_NO_GRANT = 4` if grants are exhausted), and `GHCI_SESSION_ALL` `READ`-only marks a range `PUBLIC`. `CMD_VM_UNMAP` removes ownership/grants (`freed_count = 0`).
- **Submission Path (`DxgkDdiRender` / `DxgkDdiPatch` / `DxgkDdiSubmitCommand`)**:
  - **Command Validation**: Because there is no MMU translation, KMD **must copy and validate** user command buffers in `DxgkDdiRender` / `DxgkDdiSubmitCommand` (mirroring `ghci_validate_packets_ctx` in [drivers/linux-dri/ghci_validate.h](../linux-dri/ghci_validate.h)):
    - Verify packet header `dwords > 0` and exact bounds within buffer length.
    - Reject privileged opcodes with `STATUS_INVALID_PARAMETER` / `STATUS_PRIVILEGE_NOT_HELD`: `CMD_VM_MAP` (`0x10`), `CMD_VM_UNMAP` (`0x11`), `CMD_SESSION_OPEN` (`0x12`), `CMD_SESSION_CLOSE` (`0x13`), `CMD_BIND_SESSION` (`0x14`), `CMD_QUERY_CAPS` (`0x15`), `CMD_FAULT_LOG_SETUP` (`0x16`), `CMD_VM_QUERY_PT_MEM` (`0x17`), `CMD_MMU_ENABLE` (`0x18`), `CMD_FENCE` (`0x33`), `CMD_WAIT_FENCE` (`0x34`), all DSQ display commands `0x50..0x57` (`CMD_DISP_SET`..`CMD_DISP_I2C_XFER`), and `CMD_WRITE_TIMESTAMP` (`0x35`) when `flags[0] == 1`.
  - **Address Patching (`DxgkDdiPatch`)**: KMD walks the `DXGKARG_PATCH::pPatchLocationList` to patch `AllocationOffset + PhysicalAddress` (64-bit split `lo`/`hi`) directly into the kernel-copied DMA buffer, then emits the validated dwords inline into the primary ring (or via `CMD_EXECUTE_COMMANDS` when `GHCI_DEV_CAP_SECONDARY_RING == 1` with physical address patching).

#### Mode B: Autonomous MMU / WDDM 2.x GPUVA Mode (`CAP_MMU == 1`)
- **WDDM Capabilities**:
  - `DXGK_VIDMMCAPS::GpuMmuSupported = 1`.
  - `DXGK_GPUMMUCAPS`: `VirtualAddressBitCount` = `32` (default) or `40` (`VA_BITS = 30 + GHCI_BOOT_CAP_VA_BITS`).
- **Bridging WDDM 2.x `GpuMmu` with GHCI's Driver-Backed Autonomous MMU**:
  - **Architectural Mismatch**: WDDM 2.x `VidMm` normally expects to allocate and write raw hardware PTEs itself via `DXGK_OPERATION_UPDATE_PAGE_TABLE` in `DxgkDdiBuildPagingBuffer`. However, GHCI 1.0 **strictly forbids host PTE manipulation** (`ghci.md §11.2`): the CP firmware initializes and walks all root directories and leaf page tables autonomously inside **driver-supplied page table memory** (`CMD_VM_QUERY_PT_MEM`, `CMD_MMU_ENABLE`, `CMD_SESSION_OPEN.init_pt_pa`, `CMD_VM_MAP.pt_mem_pa`, and `CMD_VM_UNMAP` returning freed PT pages in `GhciVmUnmapComp.entries[]`).
  - **Solution — Shadow VMA + Virtualized `BuildPagingBuffer` Translation**:
    1. **Paging-Level Interception**: In `DXGK_GPUMMUCAPS`, KMD configures `PageTableLevelCount = 2` (for 32-bit VA) or `3` (for 40-bit VA) with 4 KiB page tables (`PageSize = 4096`) and sets `DXGK_PAGETABLEUPDATE_CPU_VIRTUAL` / `GPUMMU` update mode (`UpdatePageTable` via `DxgkDdiBuildPagingBuffer`, with `PageTable` allocations placed in a dummy/shadow system segment or `ZeroSize` backing where `VidMm` invokes `DxgkDdiBuildPagingBuffer(DXGK_OPERATION_UPDATE_PAGE_TABLE)` rather than writing VRAM directly).
    2. **Coalescing `UPDATE_PAGE_TABLE` -> `CMD_VM_MAP` / `CMD_VM_UNMAP`**:
       - Inside `DxgkDdiCreateProcess`, KMD creates an unlimited logical `GHCI_PROCESS_VM` struct (owning an AVL/RB-tree of `GHCI_VMA_RANGE { gpu_va, size, phys_or_iova, vm_flags }`, analogous to [drivers/linux-dri/ghci_vm.c](../linux-dri/ghci_vm.c)).
       - When `VidMm` issues `DXGK_OPERATION_UPDATE_PAGE_TABLE` (for a `hContext` or `hProcess` root/leaf update), KMD inspects the `DXGK_BUILDPAGINGBUFFER_UPDATEPAGETABLE` entries (`Flags.Valid`, `PageAddress`, `SegmentId`):
         - Contiguous valid pages with identical attributes (`ReadOnly`, `Executable`, `CacheCoherent -> GHCI_VM_FLAG_COHERENT`, `WriteCombined -> GHCI_VM_FLAG_WC`) are coalesced into `(gpu_va, phys, size, vm_flags)` extents in the process's **Shadow VMA Tree** (target memory type is determined by `phys` per `ghci.md §11.3`).
         - Invalidated pages (`Valid == 0`) remove/split extents in the Shadow VMA Tree.
       - If the process currently holds an open HW session `S` (`HwSessionId != 0`, `0x0001..0xFFFE`), KMD immediately emits `CMD_VM_MAP(S, ...)` (supplying `pt_mem_pa` from KMD's PT page pool, retrying if `GhciVmMapComp.status == GHCI_VM_MAP_NEED_PT_MEM`) / `CMD_VM_UNMAP(S, ...)` (reclaiming freed PT pages from `GhciVmUnmapComp.entries[]`) onto the ring under Session 0. If the process is currently **swapped out** (`HwSessionId == 0`), KMD updates **only** the Shadow VMA Tree in host memory — zero ring traffic!
    3. **TLB Invalidation (`DXGK_OPERATION_FLUSH_TLB`)**: `CMD_VM_UNMAP` already drains in-flight memory traffic and flushes CP/MMU TLBs before `RING_RPTR` advances (`ghci.md §6.4`, `§11.2`). `FLUSH_TLB` becomes a barrier/no-op if preceded by `CMD_VM_UNMAP`.
    4. **Direct `DxgkDdiSubmitCommandVirtual`**: UMD records secondary buffers in its GPUVA space; `DxgkDdiSubmitCommandVirtual` receives `CommandBufferVirtualAddress` + `CommandBufferLength` (in bytes, converted to dwords) and submits `CMD_BIND_SESSION(S)` + `CMD_EXECUTE_COMMANDS(va, dwords)`. Note that GHCI hardware itself traps forbidden opcodes (`KIND=6 PROT_FAULT`), nested `CMD_EXECUTE_COMMANDS` (`KIND=1 INVALID_OP`), and out-of-bounds accesses (`KIND=9 PAGE_FAULT` / `KIND=10 PERM_FAULT`) per-session without crashing the GPU (`ghci.md §6.0`, `§10`).

---

#### 3.2.1 Solving the Hardware Session Limit on Windows (`MAX_SESSIONS`, 16-bit Session IDs)

**Canonical GHCI 1.0 Hardware Contract** (`include/ghci_regs.h`, `include/ghci_cmd.h`, `ghci.md §11.6`):

| Field / Register | GHCI 1.0 Canonical Contract |
| :--- | :--- |
| Session ID width | **16 bits** `session_id[15:0]`, `[31:16]` reserved (`0`; non-zero -> `INVALID_OP`). |
| Fault session | **`GHCI_REG_FAULT_SESSION` (`0x05C`)**: `[15:0]` 16-bit session ID (`0x0000` kernel, `0x0001..0xFFFE` client); `FAULT_INFO[15:8]` is reserved `0`. |
| Kernel / firmware session | `GHCI_SESSION_KERNEL = 0x0000` (created by `CMD_MMU_ENABLE` when `CAP_MMU == 1`, or present from reset when `CAP_MMU == 0`). |
| Client sessions | `0x0001..0xFFFE` (`GHCI_SESSION_CLIENT_MIN..MAX`), **driver-chosen logical names**; CP maps them to internal slots. |
| All sessions | `GHCI_SESSION_ALL = 0xFFFF` (valid only in `CMD_VM_MAP` / `CMD_VM_UNMAP`, per W01). |
| Concurrent open client sessions | `MAX_SESSIONS` reported by `CMD_QUERY_CAPS` Word 14 (`GHCI_CAP_WORD_SESSION_LIMITS[15:0]`, `0` if `!CAP_MMU && !CAP_PROT`); opening more -> `INVALID_OP`. |
| `GHCI_REG_SESSION_ACTIVE` (`0x058`) | `[15:0]` **count** of open, non-faulted client sessions (`0..MAX_SESSIONS`); KMD tracks the active ID set in software. |

A standard Windows 10/11 desktop routinely has **20–40+ concurrent GPU-using processes** (`dwm.exe`, `csrss.exe`, `explorer.exe`, `ShellExperienceHost.exe`, `SearchHost.exe`, `msedgewebview2.exe`, browsers, UWP apps, terminals). Unlike Linux (where [drivers/linux-dri/ghci_vm.c](../linux-dri/ghci_vm.c) returns `-ENOSPC` past the hardware count), `DxgkDdiCreateProcess` must never fail for lack of a session, so KMD implements **Software Session-Slot Virtualization (Demand-Paged LRU Hardware Session Multiplexing)** whose capacity is read from hardware, not hard-coded:

```
  Unlimited Logical Processes (VidMm)       MAX_SESSIONS Open HW Sessions (PT Pool / PROT)
+---------------------------------------+     +-----------------------------------+
| GHCI_PROCESS_VM #1  (dwm.exe)  [S=a]  |---->| open: Active, Pinned/Hot (MRU)    |
| GHCI_PROCESS_VM #2  (app.exe)  [S=b]  |---->| open: Active                      |
| ...                                   |     | ...                               |
| GHCI_PROCESS_VM #N  (edge.exe) [S=n]  |---->| open: Active (LRU tail)           |
| GHCI_PROCESS_VM #N+1 (game.exe) [S=0] |--.  +-----------------------------------+
| GHCI_PROCESS_VM #N+2 (term.exe) [S=0] |  |   N = MAX_SESSIONS (Word 14)
+---------------------------------------+  |
   Each owns an authoritative              |  On SubmitCommandVirtual for VM #N+1, ONLY if
   Shadow VMA RB-Tree in host RAM          |  OpenCount == MAX_SESSIONS:
                                           |  1. Pick LRU victim (session n)
                                           |  2. Emit CMD_SESSION_CLOSE(n) (ring-ordered drain)
                                           |  3. Emit CMD_SESSION_OPEN(S', init_pt) for VM #N+1
                                           |  4. Replay Shadow VMA -> CMD_VM_MAP(S', ...)
                                           |  5. Emit CMD_BIND_SESSION(S') + EXEC
```

1. **Capacity Discovery (`hw_init.c` -> `session_mgr.c`)**:
   - Read `MaxSessions = GHCI_CAP_MAX_SESSIONS(caps[GHCI_CAP_WORD_SESSION_LIMITS])` (Word 14). When `CAP_PROT == 1` (`CAP_MMU == 0`), cross-check against `GHCI_PROT_SLOTS(caps[GHCI_CAP_WORD_PROT_CAPS]) - 1` and take the minimum. Store in `GHCI_ADAPTER::MaxSessions`; nothing in KMD hard-codes `15`.
   - All packet builders write `session_id` as `[15:0]` with `[31:16] = 0`.
2. **Session ID Assignment (stable 16-bit logical name)**:
   - KMD allocates a stable 16-bit ID from `0x0001..0xFFFE` (`GHCI_SESSION_CLIENT_MIN..MAX`) per `GHCI_PROCESS_VM` at `DxgkDdiCreateProcess`. The ID stays with the process for its lifetime even while swapped out, so a late `GHCI_REG_FAULT_SESSION` or `GhciFaultRecord.session_id` always names the correct process and is never confused with a slot's new owner.
   - `0x0000` (`GHCI_SESSION_KERNEL`) is never assigned to a client; `0xFFFF` (`GHCI_SESSION_ALL`) is used only for `CMD_VM_MAP`/`CMD_VM_UNMAP` of KMD-global mappings and never passed to `CMD_SESSION_OPEN` / `CMD_BIND_SESSION` / `CMD_SESSION_CLOSE`; `CMD_SESSION_CLOSE(0x0000)` is never emitted.
   - `Vm->HwSessionOpen` (bool) + `Vm->LogicalSessionId` (`0x0001..0xFFFE`) track identity and residency.
3. **Decoupled Lifecycle (`DxgkDdiCreateProcess` vs. `CMD_SESSION_OPEN`)**:
   - `DxgkDdiCreateProcess` allocates a `GHCI_PROCESS_VM` (Shadow VMA Tree, lock-protected). It **never fails** due to the session cap.
   - `dwm.exe` (or the active primary compositor, identified or promoted dynamically by submission frequency / `PinPriority`) naturally stays at the MRU head and is evicted last.
4. **Slot Acquisition (`GhciAcquireHwSession(Vm)`) Inside the Ring Serializer**:
   - **Hit (session open)**: Promote `Vm` to MRU head, emit any incremental dirty VMA delta, proceed to `CMD_BIND_SESSION`.
   - **Capacity Available (`OpenCount < MaxSessions`) — no eviction**: allocate `init_pt` (`init_pt_bytes`, `init_pt_align` from `GhciVmPtMemInfo` when `CAP_MMU == 1`, else `0`), emit `CMD_SESSION_OPEN(S, flags=0, init_pt_pa, init_pt_bytes)`, replay all ranges in `Vm->VmaTree` via `CMD_VM_MAP(S, ...)` (supplying `pt_mem_pa` from KMD's PT pool as needed), `OpenCount++`.
   - **Eviction Skipped Whenever `MaxSessions >= ActiveProcesses`**: if the number of live `GHCI_PROCESS_VM`s never exceeds `MaxSessions` (e.g. `MAX_SESSIONS = 64` on a 40-process desktop), every process keeps its session from first submission until `DxgkDdiDestroyProcess` (`CMD_SESSION_CLOSE`), `VidMm` page-table updates always go straight to `CMD_VM_MAP`/`CMD_VM_UNMAP`, and the LRU/replay path is never entered (zero replay traffic, no close/open churn). The LRU list is still maintained (O(1)) so the policy switches on automatically if process count later exceeds the cap.
   - **Capacity Exhausted (`OpenCount == MaxSessions`, i.e. concurrent Windows processes > `MAX_SESSIONS`) — LRU Eviction**:
     - Select the least-recently-used open session `S_victim` (never the pinned compositor unless it is the only candidate).
     - **Drain Requirement**: `CMD_SESSION_CLOSE(S_victim)` drains in-flight work for `S_victim` and returns its page tables (`ghci.md §11.6`); emitting it on the serialized ring **in ring order** after `S_victim`'s prior `CMD_EXECUTE_COMMANDS` guarantees all prior victim commands have retired before teardown.
     - Emit `CMD_SESSION_CLOSE(S_victim)` -> mark `VictimVm` not open, reclaim `VictimVm`'s PT pages into KMD's PT pool, `OpenCount--`.
     - Emit `CMD_SESSION_OPEN(S_new, 0, init_pt_pa, init_pt_bytes)` for `Vm`.
     - Walk `Vm->VmaTree` and emit batched `CMD_VM_MAP(S_new, ...)` packets (with `CMD_NOP` wrap awareness).
     - Mark `Vm` open, `ActiveSession = S_new`, emit `CMD_BIND_SESSION(S_new)` + `CMD_EXECUTE_COMMANDS`.
   - **`INVALID_OP` Guard**: KMD never emits a `CMD_SESSION_OPEN` that would exceed `MaxSessions` or reuse an open ID; an `INVALID_OP` on Session 0 from these packets is treated as a KMD bug (whole-device TDR path).
5. **Post-Halt / TDR Reconciliation**: `GHCI_REG_SESSION_ACTIVE` (`0x058`) is a 16-bit count, so recovery compares it with `OpenCount` from KMD's own table. Mismatch -> full reset (§3.5.1).
6. **Driver PT Pool & `GHCI_VM_MAP_NEED_PT_MEM` / `GHCI_VM_MAP_NO_GRANT` Mitigation**:
   - When `CAP_MMU == 1`, KMD maintains a pool of `table_page_bytes` / `table_page_align` blocks (per `CMD_VM_QUERY_PT_MEM`) and `init_pt` blocks. If `CMD_VM_MAP` returns `GhciVmMapComp.status == GHCI_VM_MAP_NEED_PT_MEM` (`1`), KMD allocates `required_bytes` aligned to `required_align` and retries `CMD_VM_MAP`. Freed intermediate PT pages returned in `GhciVmUnmapComp.entries[]` are recycled into the pool. If host PT memory is tight, KMD can evict idle LRU sessions (`CMD_SESSION_CLOSE`) and lower `EffectiveMaxSessions` (<= `MaxSessions`).
   - When `CAP_MMU == 0 && CAP_PROT == 1`, if a shared `READ`-only `CMD_VM_MAP` returns `GhciVmMapComp.status == GHCI_VM_MAP_NO_GRANT` (`4`), KMD promotes the mapping to `GHCI_SESSION_ALL` `READ`-only (for public read buffers) or fails the non-shared map cleanly.

---

### 3.3 Scheduling, Ring Ownership & Monitored Fences

#### 3.3.1 Single Ring & Virtual WDDM Engine Nodes
GHCI 1.0 has **one primary hardware command ring** (`RING_BASE_LO/HI`, `RING_SIZE`, `RING_WPTR`, `RING_RPTR`).
- **Node Topology (`DXGK_DRIVERCAPS::NumberOfPhysicalAdapters = 1`, `NumberOfNodes`)**:
  - **Option 1 (Recommended for Bring-Up — 1 Node)**: Expose **1 Node (`NodeOrdinal = 0`, `DXGK_ENGINE_TYPE_3D`)** handling Graphics, Compute, and VidMm Paging. Eliminates inter-node synchronization overhead in `VidSch` since hardware executes everything serially on one ring anyway.
  - **Option 2 (Phase 4 — 2 Nodes when `GHCI_CAP_BLT == 1`)**: Expose **Node 0 (`3D`)** and **Node 1 (`COPY` / Paging Engine)** so `VidMm` can queue async copy/paging packets independently of 3D contexts. KMD's **Ring Serializer (`RingLock`)** multiplexes both `VidSch` nodes onto the single HW ring, tracking per-node `LastSubmittedFenceId` / `LastCompletedFenceId` mapped onto the global 64-bit `HwRingSeq`.
- **Ring Submission Rules (`ghci.md §6.1–6.3`)**:
  - Ring capacity `N = RING_SIZE / 4` dwords. Empty: `WPTR == RPTR`; Full: `(WPTR + 1) % N == RPTR`.
  - **No Split Packets**: If `N - WPTR < pkt_dwords`, pad slots `[WPTR .. N-1]` with `CMD_NOP` (`0x00000100` or `0x00000000`), set `WPTR = 0`, and write the packet at index `0`.
  - **Doorbell Ordering**: Write packet dwords -> `KeMemoryBarrier()` (plus `KeFlushIoBuffers` on non-coherent platforms) -> `WRITE_REGISTER_ULONG(mmio + GHCI_REG_RING_WPTR, wptr)`.

#### 3.3.2 Monitored Fences (`CMD_FENCE` / `CMD_WAIT_FENCE`)
WDDM 2.0 **Monitored Fences** (`DXGK_MONITOREDFENCE_SUPPORT = 1`) use 64-bit monotonically increasing values in GPU-visible memory, matching GHCI 1.0's 64-bit signed comparison `(int64_t)(current - wait) >= 0` (`ghci.md §9.1`).

- **Critical Hardware Detail**: `CMD_FENCE` (`0x33`, 6 dwords) writes to a **64-bit physical DMA address** (`fence_addr_lo/hi`, bypassing the MMU), whereas WDDM 2.x Monitored Fence objects reside at a **`MonitoredFenceGpuVa`** inside the process GPUVA space!
- **Mapping onto GHCI 1.0**:
  1. **Submission Completion (`DxgkDdiSubmitCommandVirtual` / `DxgkDdiSubmitCommand`)**:
     - KMD tracks a ring table mapping each `HwRingSeq` -> `(NodeOrdinal, SubmissionFenceId)`.
     - After `CMD_EXECUTE_COMMANDS`, KMD emits `CMD_FENCE` targeting KMD's coherent physical `fence_pa` with `HwRingSeq` and `flags = GHCI_FENCE_FLAG_IRQ | GHCI_FENCE_FLAG_MEM_WRITE | GHCI_FENCE_FLAG_HOST_FLUSH`.
     - On `GHCI_IRQ_FENCE`, KMD reads `*fence_cpu` (`CompletedHwSeq`), converts it to the latest completed `SubmissionFenceId`, and notifies `VidSch` via `DxgkCbNotifyInterrupt(DXGK_INTERRUPT_DMA_COMPLETED)` + `DxgkCbNotifyDpc`. `VidSch` automatically updates its internal fence tracking and wakes CPU/GPU waiters.
  2. **Explicit GPU Monitored Fence Signal/Wait (`DxgkDdiSignalMonitoredFence` / `Wait` on `MonitoredFenceGpuVa`)**:
     - **Signal**: Under the context's bound session, KMD emits `CMD_WRITE_MEM` (`0x3C`, 5 dwords) with `GHCI_WRITE_MEM_STAGE_BOTTOM | GHCI_WRITE_MEM_FLAG_64 | GHCI_WRITE_MEM_FLAG_FLUSH_CACHES` targeting `MonitoredFenceGpuVa`, followed by `CMD_FENCE(IRQ | MEM_WRITE | HOST_FLUSH)` so `VidSch` is notified of CPU wakeups.
     - **Wait (`CMD_WAIT_FENCE`)**: Wait packets from `VidSch` (`DxgkDdiSubmitCommand` wait or `VidSch` CPU-to-GPU fence wait) resolve `MonitoredFenceGpuVa` to its backing physical/aperture PA via the Shadow VMA Tree and emit `CMD_WAIT_FENCE` (`0x34`, 5 dwords), which natively blocks CP until `(int64_t)(*pa - wait_val) >= 0` (`wdt_hold` pauses watchdog while waiting, `ghci.md §10`).

#### 3.3.3 Interrupts & Polling Fallback
- **Interrupt-Capable Boards (MSI / MSI-X / INTx)**:
  - `DxgkDdiInterruptRoutine` (at DIRQL) reads `GHCI_REG_IRQ_STATUS` (`0x038`). If `0` (shared INTx), returns `FALSE`.
  - Clears handled bits via W1C write to `GHCI_REG_IRQ_STATUS`.
  - If `GHCI_IRQ_DISPLAY` (`bit 3`), queues a DPC to drain new `GhciDisplayEventRecord` entries from the DSQ event ring (`VSYNC` -> `DXGK_INTERRUPT_CRTC_VSYNC`, `HOTPLUG` / `UNDERFLOW` / `DISP_ERROR`) and `GhciFlipRecord` completions (`DXGK_INTERRUPT_CRTC_VSYNC` / flip retirement).
  - If `GHCI_IRQ_FENCE` (`bit 0`), reads `*fence_cpu`, notifies `DXGK_INTERRUPT_DMA_COMPLETED` for all newly retired fences, and calls `DxgkCbQueueDpc`.
  - If `GHCI_IRQ_FAULT` (`bit 1`) or `GHCI_IRQ_WATCHDOG` (`bit 2`), latches `GHCI_REG_FAULT_INFO`, `GHCI_REG_FAULT_SESSION`, and `GHCI_REG_FAULT_ADDR_LO/HI` and queues DPC for fault isolation / TDR.
- **No-IRQ Boards (e.g., KC705 FPGA PCIe IP without MSI/INTx, or `PollMode` registry override)**:
  - Mirrors `gdev->polled` in [drivers/linux-dri/ghci_drv.c](../linux-dri/ghci_drv.c): keep `GHCI_REG_IRQ_ENABLE = 0`, run a high-resolution `EX_TIMER` / `KeSetTimerEx` (e.g., 500 µs period) that fires a polling DPC to read `*fence_cpu` and call `DxgkCbNotifyInterrupt` at `DISPATCH_LEVEL` (via `KeSynchronizeExecution` / `DxgkCbSynchronizeExecution` as required by WDDM) and poll DSQ events / VSync.

---

### 3.4 Display / `VidPn` / Cursor (Display Service Queue `0x50..0x57` & `BOOT_DISP`)

When `GHCI_DEV_CAP_DISP` (`DEVICE_CAPS[30]`) is set, `ghci_kmd.sys` reads display capabilities from `CMD_QUERY_CAPS` Words 21–25 and 28–29 (`DISP_PCLK_MIN_KHZ`, `DISP_PCLK_MAX_KHZ`, `DISP_PCLK_INFO`, `DISP_LIMITS_H`, `DISP_LIMITS_V`, `DISP_MIN_H_BLANK`, `DISP_MIN_V_BLANK`) and registers `DISPLAY_COUNT` VidPn sources/targets (default 1 source `SourceId = 0`, 1 target `TargetId = 0`, `D3DKMDT_VOT_HDMI`):

1. **Child Enumeration & EDID (`DxgkDdiQueryChildRelations` / `DxgkDdiQueryDeviceDescriptor`)**:
   - Report 1 child (`TypeVideoOutput`, `HpdAwarenessInterruptible` if `GHCI_DISP_INFO_HAS_SENSE` and IRQ enabled, else `HpdAwarenessPolled`).
   - Implement an I2C DDC reader via `CMD_DISP_I2C_XFER` (`0x57`, DSQ) targeting slave `0x50` (128-byte EDID blocks) when `GHCI_DISP_INFO_HAS_I2C` is set. If no EDID responds (e.g., simulation/fixed panel), query fixed modes via `CMD_DISP_QUERY_MODES` (`0x55`, up to `GHCI_DISP_INFO_FIXED_MODE_COUNT` `GhciDisplayModeDesc` records).
2. **VidPn Negotiation & Commit**:
   - `DxgkDdiIsSupportedVidPn` / `DxgkDdiEnumVidPnCofuncModality` / `DxgkDdiRecommendFunctionalVidPn`:
     - Supported pixel formats (`FMT_*` with `GHCI_FMT_FEAT_SCANOUT`): `D3DDDIFMT_A8R8G8B8` / `X8R8G8B8` (`GHCI_FMT_B8G8R8A8_UNORM`), `A8B8G8R8` (`GHCI_FMT_R8G8B8A8_UNORM`), `R5G6B5` (`GHCI_FMT_R5G6B5_UNORM_P16`).
     - Enforce **64-byte row stride alignment** (`stride_bytes % 64 == 0`, `ghci.md §13.2`) and `DISP_LIMITS_H/V` + `DISP_MIN_H/V_BLANK`.
   - `DxgkDdiCommitVidPn`: Emit `CMD_DISP_SET_MODE` (`0x52`) with a 64-byte `GhciDisplayModeDesc`, `CMD_FLIP` (`0x51`, `GHCI_FLIP_FLAG_IMMEDIATE`), and `CMD_DISP_SET` (`0x50`, `GHCI_DISP_SET_FLAG_ENABLE`).
3. **Flip & Scanout (`DxgkDdiSetVidPnSourceAddress` / `SetVidPnSourceAddressWithMultiPlaneOverlay3`)**:
   - `CMD_FLIP` (`0x51`) accepts a 64-bit physical scanout address (`base_lo/hi`, 64-byte aligned, clamped below `MEM_HOST_LIMIT` if non-zero in host memory or in VRAM). Primary scanout allocations are flagged `Primary = 1` (`Contiguous = 1` when no IOMMU).
   - Emit `CMD_FLIP` (`0x51`) with `GHCI_FLIP_FLAG_VSYNC_WAIT` (or `IMMEDIATE` for tearing-enabled flips) and optional `GHCI_FLIP_FLAG_RECORD_ENABLE | GHCI_FLIP_FLAG_RECORD_IRQ` to write the 16-byte `GhciFlipRecord`.
   - **MPO Capability Boundary**: GHCI 1.0 has **only Plane 0 (primary FB) and Plane 1 (64×64 BGRA8 cursor)** — there is no `PLANE2` overlay scaler/blender in hardware. Therefore:
     - Report `MaxPlanes = 1` (plus HW cursor) in `DxgkDdiGetMultiPlaneOverlayCaps`, or return `Supported = FALSE` for multi-plane configs in `DxgkDdiCheckMultiPlaneOverlaySupport3` so DWM composites multiple layers onto a single Plane 0 flip buffer.
     - Single-plane `SetVidPnSourceAddressWithMultiPlaneOverlay3` maps directly to zero-copy `CMD_FLIP` on Plane 0.
4. **Hardware Cursor (`GHCI_DISP_INFO_HAS_CURSOR`)**:
   - `DxgkDdiSetPointerShape` (`64x64` ARGB premultiplied, `GHCI_DISP_CURSOR_SIZE = 64`): upload to a pinned 16 KiB contiguous cursor buffer (`256B` stride) and emit `CMD_FLIP` (`0x51`) with `GHCI_FLIP_FLAG_PLANE_CURSOR`.
   - `DxgkDdiSetPointerPosition`: emit `CMD_DISP_SET_CURSOR` (`0x54`) updating `pos_xy` and `ctrl` (`GHCI_DISP_CURSOR_SHOW`).
5. **VSync Control & Boot Framebuffer Handover (`BOOT_DISP`)**:
   - `DxgkDdiControlInterrupt` (`DXGK_INTERRUPT_CRTC_VSYNC`): emit `CMD_DISP_EVENT_SETUP` (`0x56`) toggling `GHCI_DISP_EVENT_MASK_VSYNC` in `ring_cfg`.
   - `DxgkDdiStopDeviceAndReleasePostDisplayOwnership`: disable scanout or restore linear boot format via `CMD_DISP_SET` / `CMD_DISP_SET_MODE` / `CMD_FLIP` (`DXGK_DISPLAY_INFORMATION`). On attach, if `GHCI_BOOT_CAP_BOOT_DISP` and `BOOT_DISP_STATUS.ACTIVE == 1`, read `BOOT_DISP_*` before takeover, preserve `MEM_FW_VRAM`, execute first Windows `CMD_FLIP` / `CMD_DISP_SET`, then clear `GHCI_MEM_WINDOW_CTRL = 0` and reclaim only the boot FB extent.

---

### 3.5 TDR, Fault Isolation & Power Management

#### 3.5.1 Per-Session Fault Isolation vs. Whole-Device TDR
GHCI 1.0 hardware differentiates client session faults from whole-device faults (`ghci.md §10`):
- **Client Session Fault (`(CAP_MMU || CAP_PROT)`, `GHCI_FAULT_SESSION_ID(FAULT_SESSION) >= 1`, `STATUS.FAULTED == 0`)**:
  - Triggered by `PAGE_FAULT` (`9`), `PERM_FAULT` (`10`), `INVALID_OP` (`1`), `PROT_FAULT` (`6`), or `WATCHDOG` (`4`) inside a client session `S` (`0x0001..0xFFFE`, read from `GHCI_REG_FAULT_SESSION` `0x05C` and `GhciFaultRecord` in the `CMD_FAULT_LOG_SETUP` ring).
  - Hardware closes `S` (decrements `GHCI_REG_SESSION_ACTIVE`), drops remaining commands for `S` as NOPs, **keeps executing `CMD_FENCE`**, and leaves all other sessions + Session 0 running.
  - KMD DPC clears `GHCI_IRQ_FAULT` / `GHCI_IRQ_WATCHDOG`, records `Guilty = TRUE` on `VictimVm`, emits `CMD_SESSION_CLOSE(S)` to reclaim its PT pages / PROT slot, and marks the offending context invalid (subsequent submissions from that `DXGK_CONTEXT` are aborted cleanly or reported to `VidSch` without triggering a full GPU reset unless `VidSch` itself hits a TDR timeout).
- **Whole-Device Fault (`STATUS.FAULTED == 1`) or `VidSch` TDR Timeout**:
  - `DxgkDdiResetFromTimeout`:
    1. Disable interrupts (`CTRL.IRQ_GLOBAL = 0`), log diagnostics.
    2. Issue `GHCI_CTRL_RESET = 1`, poll `CTRL.RESET == 0` AND **`STATUS.MEM_READY == 1`** (`ghci.md §10` mandatory recovery requirement). If `STATUS.AXI_STUCK`, return `STATUS_DEVICE_HUNG` (triggers PCIe FLR / `VIDEO_TDR_FAILURE` bugcheck avoidance).
    3. If `CAP_MMU == 0 && CAP_PROT == 1`, clear `PROT_TABLE_LO.ENABLE`, re-zero the PROT table, and re-enable `PROT_TABLE_LO.ENABLE`.
    4. Re-program `RING_BASE_LO/HI`, `RING_SIZE`, `WDT_CYCLES`, `IRQ_ENABLE`, re-assert `CTRL.RUN = 1`.
    5. If `CAP_MMU == 1`, re-run `CMD_VM_QUERY_PT_MEM` -> `CMD_MMU_ENABLE`; if `CAP_MMU || CAP_PROT`, re-run `CMD_FAULT_LOG_SETUP`.
    6. Note: `DISP` state is **not** reset by `CTRL.RESET` (`ghci.md §13.2`); query `CMD_DISP_QUERY_STATE` (`0x53`) if needed and leave active scanout undisturbed.
    7. Clear all `HwSessionOpen` flags in `GHCI_PROCESS_VM` (lazy replay on next submission).
  - `DxgkDdiRestartFromTimeout`: Re-enable `VidSch` queues and resume normal submissions.
  - `DxgkDdiCollectDbgInfo`: Capture Page 0 registers (`STATUS`, `CTRL`, `FAULT_INFO`, `FAULT_SESSION`, `FAULT_ADDR_LO/HI`, `RING_WPTR`, `RING_RPTR`, `SESSION_ACTIVE`), recent `GhciFaultRecord`s, `GhciDisplayState`, and active session shadow state into the Windows crash/TDR dump buffer (`DXGKARG_COLLECTDBGINFO`).

#### 3.5.2 Power Management (`DxgkDdiSetPowerState`)
Per `ghci.md §15.2`, GHCI 1.0 hardware defines `D0` natively without hardware `D3` clock/power gating registers:
- **D0 -> D3 (`PowerDeviceD3`)**: Drain ring (`RING_RPTR == RING_WPTR`), wait for `STATUS.QUIESCE == 1`, issue `CTRL.HALT`, wait `STATUS.HALTED == 1`, mask all IRQs (`CTRL.IRQ_GLOBAL = 0`), disable display via `CMD_DISP_SET` if monitor power off (`PowerAction` / `VidPn` unpowered).
- **D3 -> D0 (`PowerDeviceD0`)**: Check `GHCI_REG_MAGIC` and `STATUS.RUNNING`. If device lost power (D3cold), run full `hw_init` reset sequence (`MMU_ENABLE` / `PROT_TABLE` / `FAULT_LOG_SETUP` / `DISP_EVENT_SETUP`), mark all shadow VMs for lazy session replay, and re-commit `VidPn`.

---

## 4. UMD & Compiler Integration (`ghci_vk.dll` / `ghci_umd.dll`)

To avoid duplicating packet encoding between Linux ([drivers/mesa/ghci/](../mesa/ghci/)) and Windows (`drivers/wddm2/`), and to keep the Windows shader path free of Mesa NIR, we enforce a strict layer split:

| Layer | Code / Files | Reused As-Is vs. Windows-Specific |
| :--- | :--- | :--- |
| **1. Hardware ABI & Packet Builders** | [include/ghci_regs.h](../../include/ghci_regs.h), [include/ghci_cmd.h](../../include/ghci_cmd.h) (Venus-Wire-modeled packets, §1.3), `common/include/ghci_pkt_emit.h` | **100% Shared** (pure C99 headers, fixed-width types, zero OS deps). |
| **2. Compiler & Binding ABI** | `drivers/wddm2/compiler/` = ported zedBSD `compiler/` (`ir.h`, `spirv.c`, `optimize.c`, `spirv-*.inc`) + `ghci/compiler/` (`gsi1-*.c`, `gsi1-compile.h`, `gsi1-abi.h`); Path B adds `umd/d3d/compiler/` (DXIL/DXBC -> `ir.h`) | **Shared by Path A and Path B; zero Mesa dependency** (no `nir`, `util`, `spirv_to_nir`, `microsoft/compiler`). Pure C + a 3-header `compat/` shim; builds with MSVC/clang-cl and on the Linux host for CI. See §4.1. |
| **3. Vulkan ICD Core** | `drivers/mesa/ghci/vulkan/` (`ghcivk_*.c` incl. `ghcivk_formats.c`, except `ghcivk_wsi.c` & raw `drm` calls) | **Shared with OS shim**: factor `ghci_dev.h` into `common/include/ghci_os.h` (`ghci_os_bo_*`, `ghci_os_vm_*`, `ghci_os_sync_*`, `ghci_os_submit()`); `ghcivk_pipeline.c`'s shader compile call is redirected from Mesa `gsi1_*` (NIR) to `ghci_gsi1_compile()`. |
| **4. OS Kernel Thunk Layer** | Linux: `ghci_dev.c` (`xf86drm` / `ghci_drm.h`)<br>Windows Path A: `drivers/wddm2/common/src/ghci_os_win32.c` (`D3DKMT*`)<br>Windows Path B: `drivers/wddm2/umd/d3d/` (`D3DDDI_DEVICECALLBACKS`) | **OS-Specific**. |

### `ghci_os.h` Abstraction Surface
```c
struct ghci_os_adapter;   /* Linux: fd + ghci_dev | Win32: D3DKMT_HANDLE hAdapter + LUID */
struct ghci_os_device;    /* Linux: vm_id          | Win32: hDevice + hContext + MonitoredFence */
struct ghci_os_bo;        /* Linux: GEM handle     | Win32: hAllocation + gpu_va + cpu_ptr */
struct ghci_os_sync;      /* Linux: drm_syncobj    | Win32: D3DKMT_HANDLE hSyncObj (MonitoredFence) */
```
- **Path A (`ghci_vk.dll`)** links `ghci_os_win32.c` and `ghci_compiler.lib`, allowing `ghcivk_device.c`, `ghcivk_memory.c`, `ghcivk_cmd_buffer.c`, `ghcivk_pipeline.c` (shader call redirected to `ghci_gsi1_compile()`), and `ghcivk_descriptor_set.c` to run on Windows.
- **Path B (`ghci_umd.dll`)** uses WDDM's `D3D12DDI_CORELAYER_DEVICECALLBACKS` (`pfnAllocateCb`, `pfnMapGpuVirtualAddressCb`, `pfnSubmitCommandCb`, `pfnSignalSynchronizationObjectCb`) directly, while calling the exact same `ghci_gsi1_compile_ir()` backend and `ghci_pkt_emit.h` encoders.

### 4.1 Shader Compiler: Port of zedBSD (Zero Mesa Dependency)

**Source** (verified against zedBSD `src/drivers/gpu/`):

| Unit | Files | Role |
| :--- | :--- | :--- |
| Shared IR | `compiler/ir.h` | Scalar, 32-bit-per-channel SSA IR (`struct drv_gpu_shader_ir`); structured control flow if-converted to `SELECT`, loops as `LOOP_BEGIN`/`LOOP_END`, discard as `KILL`; stages `DRV_GPU_STAGE_VERTEX/FRAGMENT/COMPUTE/GEOMETRY`. Types only — the contract every frontend targets. |
| SPIR-V frontend | `compiler/spirv.c`, `spirv.h` + `spirv-compute.inc`, `-descriptor.inc`, `-geometry.inc`, `-image.inc`, `-inline.inc`, `-lower-image.inc`, `-lower-input.inc`, `-math.inc`, `-subgroup.inc` | `drv_gpu_shader_parse()` / `drv_gpu_shader_parse_features()`; pre-passes `drv_gpu_spirv_lower_storage_images()`, `drv_gpu_spirv_lower_input_attachments()`. |
| Optimizer | `compiler/optimize.c`, `optimize.h` | `drv_gpu_shader_optimize()` on `ir.h`. |
| GSI1 backend | `ghci/compiler/gsi1-compile.c` (+ `gsi1-private.h`, `gsi1_isa.h`, `ghci-isa.h`) | `ghci_gsi1_compile()` (SPIR-V in) / `ghci_gsi1_compile_ir()` (`ir.h` in) / `ghci_gsi1_empty_fragment()` / `ghci_gsi1_program_free()`. |
| Register spilling | `ghci/compiler/gsi1-spill.c` | When the per-lane register budget (`ghci_gsi1_options.registers` = `min(63, RESIDENT_WARPS[23:16])`) is exceeded, the furthest-next-use value is spilled to per-warp **scratch memory** (`sw.x` after each definition, reload before each use; non-overlapping lifetimes share a word; up to `GSI1_SPILL_SLOTS_MAX = 16383` words, limited by the 22-bit `lw`/`sw` immediate). The program reports `scratch_bytes` per warp; the UMD allocates the scratch buffer and writes its address into the set-3 driver table (`GSI1_ABI_DRIVER_SCRATCH_VERTEX/FRAGMENT/COMPUTE` = `0x00/0x08/0x10`). |
| Scheduling / encoding | `gsi1-schedule.c`, `gsi1-encode.c`/`.h` | Register-pressure scheduling (pure instructions sunk to their readers when a program does not fit its registers, tried before spilling); 64-bit GSI1 encoding (two 32-bit words per instruction). |
| Resource lowering | `gsi1-texture.c`, `gsi1-image.c`, `gsi1-memory.c`, `gsi1-io.c` | Sampled images via set-0 texture+sampler slots (`gsi1-texture.c`); storage images / storage texel buffers / input attachments as resource-table buffers with `lw`/`sw` and in-program format conversion — GSI1 has no image store (`gsi1-image.c`); UBO/SSBO/shared memory/barriers via the set-2 resource table (`gsi1-memory.c`); stage I/O (≤ `GHCI_GSI1_LOCATIONS = 16` user locations, ≤ 60 VS attribute registers `GSI1_VS_ATTRIBUTE_REGISTERS`, ≤ 8 input attachments) (`gsi1-io.c`). |
| Binding ABI | `gsi1-abi.h`, `gsi1-compile.h` | **64 texture slots** (`GHCI_GSI1_TEXTURE_SLOTS`), **64 sampler slots** (`GHCI_GSI1_SAMPLER_SLOTS`), **128 resource entries** (`GHCI_GSI1_RESOURCES`, 16-byte units, ≤ 4096 B table), 32 dynamic offsets, 128 B push constants in a 512-word constant bank, `lds_bytes` ≤ 16384. Slots are per pipeline: the second program is compiled with the first's `bindings` and extends them. |

**Porting rules**:
- Copied verbatim under `drivers/wddm2/compiler/zed/` (Zlib licence retained), keeping the `drivers/gpu/...` include paths. The only kernel dependencies are `<kern/kcrt.h>`, `<kern/kmem.h>` and `<uapi/errno.h>` (`kern_calloc`, `kern_free`, `kern_memset`, `kern_memcpy`, `EINVAL`/`ENOTSUP`/`ENOMEM`); `compiler/compat/` maps them to the C runtime. No Mesa headers, no LLVM, no C++.
- Shader memory addressing is 32-bit (`lw`/`sw`/`atom` use the low address word; `gsi1-abi.h`): all GPU VAs a shader reaches (resources, descriptor tables, scratch) must be below 4 GiB. KMD reports `VirtualAddressBitCount = 32` by default; with 40-bit VA, UMDs place shader-visible allocations in the low 4 GiB of the process GPUVA space.

**Path A wiring (Vulkan ICD, DXVK, vkd3d-proton, ANGLE, WGL-on-Vulkan)** — every client produces SPIR-V, so there is exactly one frontend:
```
SPIR-V --spirv.c (drv_gpu_shader_parse)--> ir.h --optimize.c--> gsi1-compile.c
       --(gsi1-spill / -schedule / -texture / -image / -memory / -io)--> gsi1-encode.c
       --> struct ghci_gsi1_program --> GhciPipelineState(+Ext) + GPU code buffer
```

**Path B wiring (native D3D12 `OpenAdapter12` + `D3D11On12`)** — a new frontend emits `ir.h` directly, then joins Path A at `ghci_gsi1_compile_ir()`:
```
DXIL (SM6.x)       --dxbc_container.c + dxil_bitcode.c + dxil_to_ir.c--+
DXBC (SM4.0-5.1)   --dxbc_container.c + dxbc_to_ir.c-------------------+--> ir.h --optimize.c--> ghci_gsi1_compile_ir() --> ...
 (D3D11On12 / DWM)
```
- `dxil_to_ir.c`: reads the LLVM-3.7-bitcode subset DXIL uses, maps `dx.op.*` intrinsics to `ir.h` operations (scalarizing as `ir.h` requires), maps resource handles (`createHandle`/`annotateHandle` + `RTS0`/`PSV0`) to `drv_gpu_shader_ir` uniforms so `gsi1` fills `ghci_gsi1_bindings` (SRV -> texture slot / resource entry, sampler -> sampler slot, CBV/UAV -> resource entry), maps signature elements (`SV_Position` -> `DRV_GPU_IR_LOCATION_POSITION`, user semantics -> locations `0..15`), and structurizes the CFG into `ir.h`'s if-converted form (SELECT + `LOOP_BEGIN`/`LOOP_END`).
- `dxbc_to_ir.c`: same targets for SM4/5 token streams — the shaders DWM and D3D11 applications submit through `D3D11On12`.
- Stage gaps for FL11_0 (HS/DS; GS is native in `ir.h`) are handled as in §1.2 Path B; nothing from Mesa (`dxil_to_nir`, `nir`, `microsoft/compiler`, Dozen) is linked. `dxil-spirv` may be used offline in CI only as a cross-check oracle (DXIL -> SPIR-V -> Path A vs. DXIL -> `ir.h` -> Path B), never shipped.

---

## 5. Implementation Milestones & Pre-Hardware Verification Plan

### 5.1 Phased Bring-Up Roadmap

| Phase | Target Deliverables | Exit Criteria |
| :--- | :--- | :--- |
| **Phase 1: KMD Skeleton, INF & DSQ Basic Display** | `ghci_kmd.sys` PnP/Power, BAR0/`MEM`/`BOOT_DISP` discovery, `DxgkDdiStartDevice`, GOP boot FB handover, `VidPn` modeset (`CMD_DISP_SET_MODE`/`CMD_FLIP`/`CMD_DISP_SET`), I2C EDID (`CMD_DISP_I2C_XFER`), HW cursor (`CMD_DISP_SET_CURSOR`), VSync IRQ (`CMD_DISP_EVENT_SETUP`)/poll fallback, `ghci_gpu.inf`. | Windows 10/11 boots to desktop at native resolution over HDMI/VGA, cursor moves smoothly, hotplug & resolution change pass; DWM uses WARP over `ghci_kmd` BasicDisplay/display-only path. |
| **Phase 2: Flat DMA, Monitored Fences & TDR** | Segment query (UMA + Discrete Aperture/VRAM), `DxgkDdiBuildPagingBuffer` (`TRANSFER` via `CMD_COPY_BUFFER`), `DxgkDdiRender` + `flat_validate.c` + `DxgkDdiPatch`, `CMD_FENCE` -> `DXGK_INTERRUPT_DMA_COMPLETED`, `DxgkDdiResetFromTimeout` + `CollectDbgInfo`. | Ring stress test + `D3DKMTSubmitCommand` flat-mode draw/copy passes; forced infinite shader/bad-opcode triggers TDR, resets cleanly with `STATUS.MEM_READY`, and recovers desktop without BSOD. |
| **Phase 3: MMU GPUVA, Session Virtualizer & Path A Vulkan** | `CAP_MMU` `GpuMmu` (`CMD_VM_QUERY_PT_MEM` + `CMD_MMU_ENABLE` + `UPDATE_PAGE_TABLE` -> Shadow VMA coalescing), `MAX_SESSIONS`-driven session virtualizer with on-demand LRU (`session_mgr.c`, 16-bit IDs), `ghci_os_win32.c`, `ghci_compiler.lib` (ported zedBSD `spirv.c -> ir.h -> gsi1-compile`), `ghci_vk.dll` + ANGLE / WGL-on-Vulkan + DXVK/vkd3d-proton. | `vulkaninfo`, `vkcube`, and >25 concurrent Vulkan/OpenGL processes run simultaneously under `MAX_SESSIONS` with full `CAP_MMU`/`CAP_PROT` isolation and per-session fault recovery; with `MAX_SESSIONS` ≥ process count, zero evictions are observed. |
| **Phase 4: Native D3D12 UMD + D3D11On12 (Path B) & Display Polish** | `ghci_umd.dll` (`OpenAdapter12` + `D3D11On12`), `DXIL/DXBC -> ir.h` frontend -> `ghci_gsi1_compile_ir()` (no Mesa NIR), GS/Tess for FL11_0, INF UMD registration, DWM hardware acceleration, single-plane MPO flip-queue optimization. | DWM runs hardware-accelerated through `D3D11On12` on `ghci_umd.dll`; D3D11/D3D12 sample apps and HLK WDDM 2.x conformance tests pass at FL11_0. |

### 5.2 Pre-Hardware & Host-Testable Verification Plan

1. **Mock `dxgkrnl` + Software GHCI CP Harness (`drivers/wddm2/tests/mock_dxgkrnl/`)**:
   - Modeled after [drivers/mesa/ghci/drm-shim/](../mesa/ghci/drm-shim/), compiles KMD core logic (`ring.c`, `session_mgr.c`, `flat_validate.c`, `vidmm_paging.c`, `disp_vidpn.c`, `hw_init.c`, `tdr_dbg.c`) in user space against a mock `DxgkCb*` table and a software GHCI register/ring/CP model.
   - **Unit Test Suites** (runnable in CI before silicon/FPGA):
     - `test_session_virt`: Parameterized by mock `MAX_SESSIONS` (e.g., 15 and 64, 16-bit IDs). Opens 64 logical `GHCI_PROCESS_VM` instances, interleaves `UPDATE_PAGE_TABLE` + `SubmitCommandVirtual`, verifies LRU `CMD_SESSION_CLOSE` -> `CMD_SESSION_OPEN` -> `CMD_VM_MAP` replay order when processes > `MAX_SESSIONS`, **zero** close/open/replay packets when `MAX_SESSIONS` ≥ processes, no packet ever carries `0x0000`/`0xFFFF` in an illegal position or exceeds `MAX_SESSIONS` open sessions, zero PT-page leaks, and per-session fault isolation without touching Session 0 or innocent VMs.
     - `test_compiler`: Runs a SPIR-V corpus and a DXIL/DXBC corpus through `ghci_compiler.lib` + `umd/d3d/compiler/` on the host; checks register-pressure cases that force `gsi1-spill.c` (non-zero `scratch_bytes`), pipelines at the 64-texture / 64-sampler / 128-resource limits, and graceful `ENOTSUP` + diagnostic beyond them.
     - `test_flat_validator`: Fuzzes malformed packet headers (`dwords == 0`, length overrun) and all forbidden opcodes (`0x10..0x18`, `0x33`, `0x34`, `0x50..0x57`, `0x35` with `flags[0]=1`).
     - `test_ring_wrap`: Verifies `CMD_NOP` tail padding across variable packet sizes at ring boundary wrap.
     - `test_vidpn_disp2`: Validates 64-byte stride enforcement, `CMD_DISP_QUERY_MODES` / `CMD_DISP_SET_MODE`, `CMD_DISP_I2C_XFER` EDID checksums, `CMD_DISP_EVENT_SETUP`, and `BOOT_DISP` handover.
2. **WDK / EWDK Build & Static Verification**:
   - Clean x64 Release/Debug build under **EWDK (Enterprise WDK)** with `/WX` (warnings as errors) and strict SAL (`_In_`, `_Out_`, `_IRQL_requires_`) annotations.
   - **CodeQL + Static Driver Verifier (SDV)** + **Driver Verifier** (Pool tracking, IRQL checking, DMA verification) in a Windows VM attached to QEMU/VFIO or FPGA KC705 PCIe passthrough.
3. **Windows HLK (Hardware Lab Kit) Checklist**:
   - WDDM 2.x Device/Display/Render tests (`TDR2`, `VidMm` stress, `VidSch` preemption/monitored fence, `MultiProcess` > `MAX_SESSIONS` process concurrency, `PnP` Surprise Remove / D0-D3 power transitions, `Display` mode-set & hotplug).
