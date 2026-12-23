# ATG1 (Lumiere GPU) Hardware Microarchitecture Specification

> **Document Scope**: Implementation-dependent hardware specification for **Stage 1** XLS (DSLX) generation, synthesizing the `gpu-1.0` RTL (`rtl/gpu-1.0/`), block specifications (`spec/gpu/`), build configuration (`config/`, `Makefile`, `include/atg_config.vh`), and **GHCI 1.1 / Vulkan 1.3** target updates (`ghci-1.1.md`, `ghci-1.1-diff.md`) on top of the GHCI 1.0 baseline (`ghci.md`).
>
> **Version Target**: `GHCI_VERSION = 0x00010001` (GHCI 1.1, strict binary superset of GHCI 1.0 `0x00010000`). Note: current `rtl/gpu-1.0/` implements the GHCI 1.0 baseline (`0x00010000`, `atg_cp_caps` Block Version 1 / `FMT_COUNT=160` without `FMT2` or `EXT_CAP_FEATURE2`), and this document overlays the GHCI 1.1 extensions onto that RTL architecture.

---

## §1 Overview & Top-Level Architecture

### 1.1 `atg_top` Hierarchy

`atg_top` (`rtl/gpu-1.0/top/atg_top.v`) is the top-level GPU IP module. It exposes a 64-bit AXI4/AXI3 host register slave (`s_*`, low 17 address bits), a single AXI4 memory master (`m_*`, `DATA_W` = 64 or 512), optional external DC/JTAG/AMB bridges, and a level interrupt (`irq`).

```
atg_top
├── regs (am_axi_regs)                        Host AXI4/3 slave -> internal 32-bit register bus (17-bit addr)
├── cp (atg_cp)                               Command Processor
│   ├── atg_cp_regs                           Host Control Registers (HCR 0x000..0x1FF; 0x200..0xFFF reserved)
│   ├── atg_cp_caps                           CAPS, EXTCAP, PERF, FMT/FMT2 capability tables (unconditional)
│   ├── atg_cp_state                          STATE[0..767] (10-bit idx; 0x000..0x1FF units, 0x200..0x2FF VS tex slots)
│   ├── atg_cp_ctl                            CP state machine (IDLE/RUNNING/HALTING/HALTED/FAULTED/RESETTING), WDT
│   ├── atg_cp_ring / atg_cp_seq              Primary ring fetch + packet sequencer (class N/V/D/F)
│   ├── atg_cp_indirect / atg_cp_dbg          Secondary ring / indirect fetch + debug port
│   ├── atg_cp_fence / atg_cp_irq             64-bit fence/wait, IRQ_STATUS & IRQ_ENABLE
│   └── atg_cp_disp                           DISP2 DSQ command handler, plane slots, flip records (HAS_DISP=1)
├── g_cpu.cpu (atg_cpu)                       RV32IM firmware processor (HAS_CPU=1): core, mem (IMEM/DMEM), win, dma, fw
├── g_prot.prot (atg_cp_prot)                 Session protection controller (PROT = HAS_PROT && HAS_CPU && !HAS_HW_WALKER)
├── g_mmu.u_cp_mmu (atg_cp_mmu)               MMU sub-bus & fault adapter (HAS_HW_WALKER=1 / CAP_MMU=1)
├── g_mmu.u_mmu (atg_mmu)                     L2 TLB (atg_tlb_l2) + HW walker (atg_mmu_walker) + g_l1[*].u_l1 (atg_tlb_l1)
├── g_mmu_port[*].g_u.g_brg.u_brg             Per-client VA->PA bridge (am_mmu_bridge, instantiated in atg_top)
├── g_blt.blt (atg_blt)                       2D/Resolve Blitter (atg_blt_2d, atg_blt_rsv when MS4=1; HAS_BLT=1; legacy gpu-1.0 RTL uses `gen_blt`)
├── g_vf.vf (atg_vf)                          Vertex Fetcher (index, asm, fetch, conv, vc; HAS_VF=1)
├── g_rx.rx (atg_rx)                          Rasterizer (clip/cpoly, setup, scan/coarse/cov/hiz, frag, order; HAS_RX=1)
├── g_tu.tu (atg_tu)                          Texture Unit (addr, cache, aniso, filter, ffilt; HAS_TU=1)
├── g_rop.rop (atg_rop)                       Render Output (order, ms, ds, occ, blend, wb/wpix/fblend/hazard; HAS_ROP=1)
├── g_sa.sa (atg_sa)                          Systolic Array (reserved stub in v1, HAS_SA=0)
├── g_dc.g_dc_inst[0..NUM_DC-1].dc            Display Controller(s) atg_dc (HAS_DISP=1, NUM_DC=1..7)
├── g_su_legacy_xbar.g_su[0..NSU-1].su        Shader Units when !SU_NOC_ACTIVE (or g_su_noc_fabric.g_fab_n*.u_fab)
│   └── SU Fabric / Spine                     atg_su_pt / atg_warp_dist / atg_pt_exp_rt / atg_tx_rt / atg_ex_rt / atg_atom_rt
└── mc (atg_mc)                               Memory Controller (atg_mc_noc | atg_mc_tree | atg_mc_ring, asm, prot, cnt, l2, am_axi_master)
```

### 1.2 Clock Domains

| Clock | Domain / Usage | CDC Mechanism |
| --- | --- | --- |
| `clk` (`gclk`) | Core GPU clock: `atg_cp`, `atg_cpu`, `atg_mmu`, `atg_mc`, `atg_blt`, `atg_vf`, `atg_rx`, `atg_tu`, `atg_rop`, `atg_su`, `atg_sa`, `atg_dc` (registers, DMA, cursor, I2C). | Primary synchronous domain. |
| `pclk[NUM_DC-1:0]` | Per-DC pixel clock (`25.2 MHz` / `74.25 MHz` or `DC_VGA_PCLK_KHZ` / arbitrary HDMI). | `atg_dc_fifo` (pixel FIFO, `2^DC_FIFO_LOG2` words) + `am_sync` (`ENABLE`, `CTRL.RESET`, event toggles, line number, `dc_urgent`, `dc_panic`). |
| `clk_ddr` (`mclk`) | Board-level memory controller clock (e.g., KC705 MIG DDR3/DDR4 clock). | Crossed outside `atg_top` in board top via `am_afifo` on `m_*` AXI4 port. |
| `clk_pcie` | Board-level PCIe / host root-complex clock. | Crossed outside `atg_top` in board top on `s_*` AXI4/AXI3 slave port. |

### 1.3 Reset Architecture & `atg_cp_st_pipe`

1. **Board Reset (`rst_n`, asynchronous active-low)**:
   - Resets `am_axi_regs`, `atg_mc` (and `atg_mc_l2`, `am_axi_master`), `atg_dc` (and `atg_cp_disp`), `atg_cp_regs` (`MEM_WINDOW_CTRL`, `RING_BASE_LO/HI`, `RING_SIZE`, `IRQ_ENABLE`, `WDT_CYCLES`, `PROT_TABLE_LO[31:12]`/`PROT_TABLE_HI`), `atg_cp_ctl`, and `atg_cp_state`.
   - `prst_n[NUM_DC-1:0]` resets each `atg_dc` `pclk` domain (synchronized by the board; `atg_dc` also generates a 32-cycle `dc_reset` pulse on `CTRL.RESET` to reset both sides of `atg_dc_fifo` together).
2. **Core Software Reset (`core_rst_n`, 1-cycle active-low pulse from `atg_cp_ctl` during `CTRL.RESET`)**:
   - Resets `atg_cp` execution logic (`atg_cp_ring` pointers, `atg_cp_seq`, `atg_cp_fence`, `atg_cp_dbg`, `IRQ_STATUS`), `atg_cpu`, `atg_cp_prot`, `atg_blt`, `atg_vf`, `atg_rx`, `atg_tu`, `atg_rop`, `atg_sa`, and `atg_su[0..NSU-1]`.
   - **RESET Sequence**: `atg_cp_ctl` asserts `mc_quiesce = 1` -> waits for `mc_idle == 1 && !disp_reset_busy` (`mc_idle` ignores `QUIESCE_EXEMPT` clients: CP client 0 and DC `C_DC`) -> pulses `core_rst_n = 0` and `mc_flush = 1` for 1 cycle (`S_RS_PULSE`, which clears `PROT_TABLE_LO.ENABLE` bit 0) -> replays `STATE[0..767]` (`0x000..0x2FF`, 769 cycles default / 770 ASIC / 771 K7+US+) via `st_we/st_idx/st_wdata` -> transitions to `IDLE`.
3. **Per-Block State/Reset Pipeline (`atg_cp_st_pipe`)**:
   - Placed on the `st_we`, `st_idx`, `st_wdata`, `ctrl` broadcast and `core_rst_n` to `blt`, `vf`, `rx`, `tu` (`IDX_W=10`), `rop`, `sa`, and each `su` (`CTRL_W=8`). (When `SU_NOC_ACTIVE=1`, `u_noc_st_pipe` leaves `noc_rst_n_u` unused and passes `core_rst_n` directly to `u_fab`.)
   - Registers a local copy (`r_we`, `r_idx`, `r_wdata`, `r_ctrl`, `r_rst_n` with `clock_buffer_type = "none"`, `max_fanout = 32`) next to each unit to prevent high-fanout combinational state/reset paths.

### 1.4 Pipeline Dataflow

- **3D Graphics Pipeline**:
  1. `CP` (`atg_cp_seq` / `atg_cpu`) broadcasts `STATE` and issues `draw_kick` / `raw_kick`.
  2. `VF` (`atg_vf`) fetches indices/attributes, converts to 32-bit components, requests a vertex warp slot on `SU 0` (or via `atg_warp_dist`), writes attributes (`vl_we/vl_reg/vl_lane/vl_data`), and triggers `vl_go`.
  3. `SU` (shared `atg_su_pt` when `NSU > 1`) executes the Vertex Shader and exports positions + up to 64 varying words (`SU_VARY_WORDS`) to the Primitive Table (`PT`). `atg_top` gates `prim_valid` / `prim_ready` from `VF` to `RX` on `pt_done[prim_vtx[7:5]]` so `RX` never reads `PT` before the vertex warp finishes.
  4. `RX` (`atg_rx`) reads `PT` (`pt_rd/pt_idx/pt_word/pt_rdata`), clips (`atg_rx_clip`/`cpoly`), sets up edges/barycentrics (`atg_rx_setup`), scans quads (`atg_rx_scan` + `atg_rx_coarse` + `atg_rx_cov` + `atg_rx_hiz`), issues sequence numbers (`ord_valid/ord_seq`) to `ROP`, and launches fragment warps (`fl_*`) onto `SU` via `atg_warp_dist` (or direct `dx_*` quads to `ROP` in `DEBUG_COLOR` mode).
  5. `SU` executes Fragment Shaders, issuing texture requests (`tx_*` -> `TU` -> `tr_*`) and exporting shaded quads (`ex_valid/ex_xy/ex_mask/ex_color/ex_depth/ex_aux[154:0]`) to `ROP`.
  6. `ROP` (`atg_rop`) orders quads (`atg_rop_order`), expands MSAA samples (`atg_rop_ms`), performs Depth/Stencil/Depth-Bounds tests (`atg_rop_ds`), updates occlusion counter (`atg_rop_occ`), blends (`atg_rop_blend`/`fblend`), and writes back (`atg_rop_wb`) through `atg_mc`.
- **Compute Pipeline**: `CP` broadcasts `cs_kick` (`CMD_DISPATCH` / `CMD_DISPATCH_BASE` / `CMD_DISPATCH_INDIRECT`) directly to every `atg_su` (each SU strides workgroups internally via `NSU` and `SU_INDEX`; `atg_warp_dist` is graphics-only).
- **2D / Resolve Pipeline**: `CP` issues `blt_kick`; `atg_blt` executes `FILL`, `COPY`, `TILE`, `UNTILE`, or `RESOLVE` directly through `atg_mc`.
- **Display Scanout**: `atg_dc[0..NUM_DC-1]` autonomously reads framebuffer/cursor lines through `atg_mc` (`ROOT_CLIENT` high-priority path), unaffected by `quiesce` or `core_rst_n`.

---

## §2 Complete Configuration Parameter Catalog

Build parameters are defined in `config/*.mk` (base presets in `config/base/*.mk`), translated by `Makefile` into `` `define CFG_* `` macros in `include/atg_config.vh`, and consumed by `atg_top` parameters.

### 2.1 Platform, Top-Level & Address Space Parameters

| `CONFIG_*` (`.mk`) | `` `define CFG_* `` | `atg_top` Parameter | Valid Values / Range | `config.mk.template` / `atg_top` Default | Notes / Dependencies |
| --- | --- | --- | --- | --- | --- |
| `CONFIG_TARGET_PLATFORM` | `CFG_TARGET_ASIC` | — | `fpga` (`0`), `asic` (`1`) | `fpga` (`0`) | Selects ASIC-clean NoC/cells vs FPGA LUT/BRAM primitives. |
| `CONFIG_USE_NOC_FABRIC` | `CFG_USE_NOC_FABRIC` | `USE_NOC_FABRIC` | `0`, `1` | `0` | `1`: `atg_mc_noc` 2D Fat-Tree; `0`: `atg_mc_tree` (or `atg_mc_ring` on US+). Forced active if `NSU > 2`. |
| `CONFIG_NSU` | `CFG_NSU` | `NSU` | `0..128` (`1,2,4,8,16,32,64,128`) | `1` (`0` bare) | Number of Shader Units. FPGA `fpga` platform uses `1..2`. |
| `CONFIG_HAS_VF` | `CFG_HAS_VF` | `HAS_VF` | `0`, `1` | `1` (`0` bare) | Vertex Fetcher present (`0` for compute-only). |
| `CONFIG_HAS_RX` | `CFG_HAS_RX` | `HAS_RX` | `0`, `1` | `1` (`0` bare) | Rasterizer present. |
| `CONFIG_HAS_TU` | `CFG_HAS_TU` | `HAS_TU` | `0`, `1` | `1` (`0` bare) | Texture Unit present. |
| `CONFIG_HAS_ROP` | `CFG_HAS_ROP` | `HAS_ROP` | `0`, `1` | `1` (`0` bare) | Render Output Backend present. |
| `CONFIG_HAS_DISP` | `CFG_HAS_DISP` | `HAS_DISP` | `0`, `1` | `1` (`0` bare) | Internal `atg_dc` + `atg_cp_disp` present (mutually exclusive with `EXT_CLIENT`). |
| `CONFIG_HAS_BLT` | `CFG_HAS_BLT` | `HAS_BLT` | `0`, `1` | `1` (`0` bare) | Hardware 2D/Resolve Blitter (`atg_blt`). Required `1` for `CAP_VK13_PROFILE`. |
| — | — | `NUM_DC`, `EXT_CLIENT`, `HAS_JTAG` | `1..7`, `0..1`, `0..1` | `1`, `0`, `0` | Multi-DC count; external MC client; JTAG second register master. |
| `CONFIG_GPU_VA_BITS` | `CFG_GPU_VA_BITS` | `VA_BITS` | `30, 32, 36, 40` | `32` | GPU VA width. Derived: `CFG_DWORD_ADDR_BITS=VA-2`, `CFG_LINE_ADDR_BITS=VA-6`, `CFG_VPN_BITS=VA-12`. |
| `CONFIG_HOST_PA_BITS` | `CFG_HOST_PA_BITS` | `PA_BITS` | `40, 44, 48` | `40` | Host PA width. Derived: `CFG_PPN_BITS=PA-12`. |
| — | — | `LINE_BYTES` / `LINE_SHIFT` | `32`/`5`, `64`/`6` | `32`/`5` | AMB cache-line width (`64`/`6` on KC705 / ASIC). |
| — | — | `DATA_W` | `64`, `512` | `64` | External AXI4 master `m_wdata`/`m_rdata` width (`512` on KC705 / ASIC). |
| — | — | `S_ID_W` / `S_LEN_W` | `4..12` / `4, 8` | `12` / `4` | Host AXI slave ID width and AxLEN width (4=AXI3, 8=AXI4). |
| `CONFIG_BOARD_LOCAL_DRAM` | `CFG_BOARD_LOCAL_DRAM` | `LOCAL_BASE`, `LOCAL_BYTES`, `WINDOW_BYTES`, `HOST_LIMIT` | `0` or board range | `0` | Local VRAM aperture (e.g. KC705: `0x8000_0000`, `1 GiB`, `64 MiB` BAR2, `HOST_LIMIT=0x8000_0000`). |

### 2.2 Shader Unit (SU) Parameters

| `CONFIG_*` | `` `define CFG_* `` | `atg_top` Parameter | Valid Values | Default | Notes |
| --- | --- | --- | --- | --- | --- |
| `CONFIG_SU_NPHYS` | `CFG_SU_NPHYS` | `SU_NPHYS` | `4, 8, 16, 32` | `8` | Physical SIMD lanes per SU (`32 / NPHYS` cycles/inst). |
| — | `CFG_SU_GRP_W` | `SU_GRP_W` | `1, 2, 3` | `2` | `max(1, log2(32 / SU_NPHYS))` (`1` for 32/16, `2` for 8, `3` for 4). |
| `CONFIG_SU_NWARPS` | `CFG_SU_NWARPS` | `SU_NWARPS` | `2, 4, 8` | `4` | Concurrent resident warp slots per SU (`SU_WARP_W = 2` or `3`). |
| `CONFIG_SU_NREGS` | `CFG_SU_NREGS` | `SU_NREGS` | `32, 64` | `32` | GPRs per thread (`r0..r62`; `r63` is `rq`). `RESIDENT_WARPS[23:16]`. |
| `CONFIG_SU_ENABLE_FP16` | `CFG_ENABLE_FP16` | `SU_PACKED` | `0, 1` | `1` (`0` bare) | Packed FP16x2 arithmetic (`EXT_CAP_FEATURE[28]`, `DEVICE_CAPS[6]`). `SU_PK_SHARED=0`. |
| `CONFIG_SU_ENABLE_SUBGROUP` | `CFG_ENABLE_SUBGROUP` | `SU_SUBGROUP` | `0, 1` | `1` (`0` bare) | Optional `shfl`/`vote`/`ballot` (`EXT_CAP_FEATURE[29]`). `SUBGROUP_BASIC` is always enabled in 1.1. |
| `CONFIG_SU_ENABLE_SFU` | `CFG_ENABLE_SFU` | — | `0, 1` | `1` | Hardware SFU (`rcp`, `rsq`, `sin`, `cos`). Mandatory `1` for GHCI. |
| `CONFIG_SU_LDS_KB` | `CFG_SU_LDS_KB` | `SU_LDS_BYTES` | `0, 1, 2, 4, 16` | `4` (`0` bare) | LDS bytes = `CFG_SU_LDS_KB * 1024`. Must be `>= 16` for `CAP_VK13_PROFILE`. |
| `CONFIG_SU_ENABLE_SA` | `CFG_ENABLE_SA` | `HAS_SA` | `0` (v1) | `0` | Hardcoded `0` in `atg_top.v` (v1). |
| `CONFIG_SU_ENABLE_MESH` | `CFG_ENABLE_MESH` | `HAS_MESH` | `0, 1` | `0` | `VK_EXT_mesh_shader` (`DEVICE_CAPS[28]`). |
| — | `CFG_SU_SKIP_EMPTY` | `SU_SKIP_EMPTY`, `SU_VARY_WORDS`, `SU_SB_ENTRIES`/`SBE_W`, `SU_FRAG_RESERVE` | `0..1`, `16..64`, `4`/`2`, `1..2` | `1`, `64`, `4`/`2`, `1` | Empty-lane skip, varying words (`>= 64` for `CORE1`), scoreboard, fragment reserve. |

### 2.3 Rasterizer (RX), Texture Unit (TU), ROP, Formats & Blitter

| `CONFIG_*` | `` `define CFG_* `` | `atg_top` Parameter | Valid Values | Default | Notes |
| --- | --- | --- | --- | --- | --- |
| `CONFIG_RX_ENABLE_MSAA` | `CFG_ENABLE_MSAA` | `RX_ENABLE_MSAA`, `MS4` | `0, 1` | `1` (`0` bare) | `MS4 = (CFG_ENABLE_MSAA != 0 && CFG_MSAA_SAMPLES == 4)`. |
| `CONFIG_RX_MSAA_SAMPLES` | `CFG_MSAA_SAMPLES` | `RX_MSAA_SAMPLES` | `1, 2, 4` | `4` (`1` bare) | Samples evaluated in parallel. |
| `CONFIG_RX_ENABLE_EARLY_Z` | `CFG_ENABLE_EARLY_Z` | `RX_ENABLE_EARLY_Z` | `0, 1` | `1` (`0` bare) | Hierarchical Hi-Z RAM (`atg_rx_hiz`; `hiz_cull` tied `0` in v1). |
| `CONFIG_RX_COARSE_SCAN` | `CFG_COARSE_SCAN` | `RX_COARSE_SCAN` | `0, 1` | `1` (`0` bare) | 8x8 coarse tile traversal before fine scan. |
| `CONFIG_RX_ENABLE_CPOLY` | `CFG_RX_ENABLE_CPOLY` | `RX_ENABLE_CPOLY` | `0, 1` | `1` | Sutherland-Hodgman polygon clipper (`0` = guard-band bypass). |
| — | `CFG_ENABLE_MULTIVIEWPORT` | `RX_ENABLE_MULTIVIEWPORT` | `0, 1` | `0` | Multi-viewport array support in `atg_rx`. |
| `CONFIG_TU_ENABLE_BC` | `CFG_ENABLE_BC` | `TU_ENABLE_BC` | `0, 1` | `0` (`1` bare) | BC1–BC7 block decompression. |
| `CONFIG_TU_ENABLE_ETC2` | `CFG_ENABLE_ETC2` | `HAS_ETC` | `0, 1` | `0` | ETC2/EAC (`GhciFormat` `0x90..0x99`); requires `CFG_TU_ENABLE_FFILT == 1`. |
| `CONFIG_TU_ENABLE_ANISO` | `CFG_ENABLE_ANISO` | `TU_ENABLE_ANISO` | `0, 1` | `0` (`1` bare) | Up to 16x EWA anisotropic filtering (`atg_tu_aniso`). |
| `CONFIG_TU_ENABLE_SEAMLESS_CUBE` | `CFG_ENABLE_SEAMLESS_CUBE` | `TU_ENABLE_SEAMLESS_CUBE` | `0, 1` | `0` (`1` bare) | Seamless cube-map edge interpolation. |
| `CONFIG_TU_ENABLE_FP_FILTER` | `CFG_ENABLE_FP_FILTER` | — | `0, 1` | `0` | `DEVICE_CAPS[25]` (`CAP_TEX_FFILT`) & `EXT_CAP_FMT0[11:10]` are driven by `HAS_FFILT`. |
| `CONFIG_TU_ENABLE_ARRAY` | `CFG_ENABLE_ARRAY` | `HAS_TEX_ARRAY` | `0, 1` | `0` (`1` bare) | 1D/2D texture arrays. |
| `CONFIG_TU_ENABLE_TRILINEAR` | `CFG_ENABLE_TRILINEAR` | `HAS_TEX_TRILINEAR` | `0, 1` | `1` | Mipmap trilinear filtering. |
| `CONFIG_TU_ENABLE_BILINEAR` | `CFG_TU_ENABLE_BILINEAR` | `TU_BILINEAR` | `0, 1` | `1` (`0` bare) | 4-texel bilinear footprint. |
| `CONFIG_TU_ENABLE_MIPMAP` | `CFG_TU_ENABLE_MIPMAP` | — | `0, 1` | `0` | Mipmap enable in `atg_tu`. |
| `CONFIG_TU_ENABLE_3D_CUBE` | `CFG_ENABLE_3D_CUBE` | `HAS_TEX_3D_CUBE` | `0, 1` | `0` (`1` bare) | 3D & Cube map addressing (`EXT_CAP_FMT0[21]` also requires `SEAMLESS_CUBE`). |
| `CONFIG_TU_L1_BANKS` / `CACHE_KB` | `CFG_TU_L1_BANKS` / `CACHE_KB` | — | `1,2,4` / `2,4,8,16` | `4` / `8` | Texture L1 cache banks and capacity (KB). |
| `CONFIG_TU_ENABLE_MSHR` | `CFG_ENABLE_MSHR` | — | `0, 1` | `1` | Note: `atg_tu_cache.v` uses a blocking 1-miss FSM (`atg_tu_mshr` uninstantiated). |
| `CONFIG_TU_ENABLE_FFILT` | `CFG_TU_ENABLE_FFILT` | `HAS_FFILT`, `TU_NEAREST_ONLY`, `TU_ONE_TAP` | `0, 1` | `0` (`1` menuconfig) | FP32 filter path (`atg_tu_ffilt`); `TU_NEAREST_ONLY=0`, `TU_ONE_TAP=0` default. |
| `CONFIG_FMT_ENABLE_FP16/FP32/SRGB/RGB565` | `CFG_FMT_ENABLE_*` | `HAS_FMT_SRGB`, `HAS_FMT_RGB565` | `0, 1` | `0/0/1/1` | Format family enables. |
| `CONFIG_FMT_ENABLE_DEPTH24_S8/DEPTH32F/DEPTH16` | `CFG_FMT_ENABLE_DEPTH*` | `ROP_ENABLE_DEPTH*`, `ROP_STENCIL` | `0, 1` | `1/0/1`, `0` | Depth/stencil format enables. |
| `CONFIG_ROP_ENABLE_FBLEND` / `PACK` | `CFG_ROP_ENABLE_FBLEND` / `PACK` | `HAS_ROP_FBLEND`, `HAS_ROP_PACK` | `0, 1` | `1` / `1` | Float blend & Path 2 integer/float packing. |
| `CONFIG_ROP_DUAL_SOURCE` / `LOGICOP` / `FAST_CLEAR` | `CFG_ROP_*` | `ROP_DUAL_SOURCE`, `ROP_ENABLE_LOGICOP`, `ROP_FAST_CLEAR` | `0, 1` | `0/0/1` | Note: `atg_cp_caps` hardcodes `EXT_CAP_FEATURE[10]` (`FAST_CLEAR`) to `0`. |
| `CONFIG_ROP_MRT_COUNT` | `CFG_ROP_MRT_COUNT` | `MRT_COUNT` | `1..8` | `1` | Simultaneous MRTs (`>= 4` for `CAP_VK13_PROFILE`). |
| `CONFIG_BLT_ENABLE_SCALE/BLEND/TILE` | `CFG_BLT_ENABLE_*` | `BLT_SCALE`, `BLT_BLEND`, `BLT_TILE` | `0, 1` | `1/1/1` | Blitter blend-over, 4x4 tile/untile (`ENABLE_SCALE` unused in `atg_blt_2d`). |

### 2.4 CP, MMU, Memory Hierarchy & Display Parameters

| `CONFIG_*` | `` `define CFG_* `` | `atg_top` Parameter | Valid Values | Default | Notes |
| --- | --- | --- | --- | --- | --- |
| `CONFIG_CP_AUTONOMOUS_MMU` | `CFG_CP_AUTONOMOUS_MMU` | `HAS_HW_WALKER` | `0, 1` | `1` (`0` bare) | `1` = `CAP_MMU=1` (`atg_mmu` + `am_mmu_bridge`). |
| `CONFIG_CP_USE_RV32_CORE` | `CFG_CP_USE_RV32_CORE` | `HAS_CPU` | `0, 1` | `1` (`0` bare) | `atg_cpu` RV32IM firmware core (`CPU_IMEM_WORDS`, `CPU_DMEM_WORDS`). |
| — | — | `HAS_INDIRECT_DRAW`, `HAS_SECONDARY_RING` | `0, 1` | `0`, `0` | Indirect draw and secondary command buffer support. |
| `CONFIG_MC_ENABLE_PROT` | `CFG_MC_ENABLE_PROT` | `HAS_PROT` | `0, 1` | `0` (`1` menuconfig) | Active only when `PROT = HAS_PROT && HAS_CPU && !HAS_HW_WALKER`. |
| — | — | `PROT_SLOTS`, `PROT_GRANTS`/`GIDX_W`, `PROT_PLB`/`PLB_W` | `31`, `8,64`/`3,6`, `4,16`/`2,4` | `31`, `8`/`3`, `4`/`2` | `PROT` table slots, Grant CAM entries, PLB lines. |
| `CONFIG_MC_L2_CACHE_KB` / `WAYS` | `CFG_MC_L2_CACHE_KB` / `WAYS` | `HAS_L2`, `L2_WAYS`, `L2_SET_W` | `0,4..256` / `4, 16` | `64` / `8` (`16` bare) | Shared L2 cache (`atg_mc_l2` implements 4-way and 16-way Tree-PLRU). |
| `CONFIG_VF_CACHE_LINES` | `CFG_VF_CACHE_LINES` | — | `2, 4, 8` | `8` (`4` caps) | `atg_vf_fetch` hardcodes 4 streams × 8 entries = 32 entries. |
| `CONFIG_DC_ENABLE_CURSOR` | `CFG_DC_ENABLE_CURSOR` | `DC_HAS_CURSOR` | `0, 1` | `1` | Hardware cursor plane (`plane 1`). |
| — | — | `DC_FIFO_LOG2`, `DC_HAS_I2C`, `DC_PX_FMT`, `DC_TEST_MODE`, `DC_FIXED_VGA`, `DC_ARBITRARY_PCLK`, `DC_TMDS_SCRAMBLE`, `DC_HAS_SENSE`, `DC_VGA_PCLK_KHZ` | `11`, `0/1`, `0/1`, `0/1`, `0/1`, `0/1`, `0/1`, `0/1`, `25200/25000` | `11`, `0`, `0`, `0`, `0`, `0`, `0`, `0`, `25200` | `DC_FIXED_VGA=1` locks 640x480@60 and requires `LINE_BYTES=64`, `DC_HAS_CURSOR=0`, `DC_HAS_I2C=0`, `DC_PX_FMT=0`, `DC_TEST_MODE=0`. |

### 2.5 GHCI 1.1 / Vulkan 1.3 Configuration Additions

| `CONFIG_*` | `` `define CFG_* `` | `CMD_QUERY_CAPS` Mapping | `config/base/gfx-vulkan13.mk` & `gfx-all.mk` | `config/base/gfx-vulkan10.mk` & `compute.mk` |
| --- | --- | --- | --- | --- |
| `CONFIG_VK13_PROFILE` | `CFG_VK13_PROFILE` | `Word 18[0]` `CAP_VK13_PROFILE` | `1` | `0` |
| `CONFIG_MAX_VIEWPORTS` | `CFG_MAX_VIEWPORTS` | `Word 15[7:4]` `MAX_VIEWPORTS_M1` (`1..16`) | `16` | `1` |
| `CONFIG_MAX_FB_LAYERS` | `CFG_MAX_FB_LAYERS` | `Word 31[27:16]` `MAX_FB_LAYERS_M1` (`1..4096`) | `256` | `1` |
| `CONFIG_ENABLE_EDS` | `CFG_ENABLE_EDS` | Extended Dynamic State 1 & 2 (`0x24..0x26`) | `1` | `0` |
| `CONFIG_ENABLE_DISPATCH_BASE` | `CFG_ENABLE_DISPATCH_BASE` | `CMD_DISPATCH_BASE` (`0x2F`) | `1` | `0` |
| `CONFIG_ENABLE_TEXEL_BUFFER` | `CFG_ENABLE_TEXEL_BUFFER` | `FMT[id].BUFFER[18]` `UNIFORM_TEXEL_BUFFER` | `1` | `0` |
| `CONFIG_ENABLE_DS_RESOLVE` | `CFG_ENABLE_DS_RESOLVE` | `GhciRenderPassDescExt.depth_stencil_resolve` | `1` | `0` |
| `CONFIG_ENABLE_OPT_STORAGE_IMAGE` | `CFG_ENABLE_OPT_STORAGE_IMAGE` | `FMT[id].OPTIMAL[8],[5]` (linear-backed) | `1` | `0` |
| `CONFIG_ENABLE_SYNC2` | `CFG_ENABLE_SYNC2` | `Word 18[1]` `CAP_SYNC2` (`CMD_BARRIER2` `0x38`) | `1` | `0` |
| `CONFIG_ENABLE_DEPTH_BOUNDS` | `CFG_ENABLE_DEPTH_BOUNDS` | `Word 18[2]` `CAP_DEPTH_BOUNDS` | `1` | `0` |
| `CONFIG_ENABLE_DYNAMIC_RENDERING` | `CFG_ENABLE_DYNAMIC_RENDERING` | `Word 18[3]` `CAP_DYNAMIC_RENDERING` | `1` | `0` |
| `CONFIG_ENABLE_BDA` | `CFG_ENABLE_BDA` | `Word 18[4]` `CAP_BUFFER_DEVICE_ADDRESS` (needs `VA_BITS > 32`) | `1` | `0` |
| `CONFIG_ENABLE_DRAW_INDIRECT_COUNT` | `CFG_ENABLE_DRAW_INDIRECT_COUNT` | `Word 18[5]` `CAP_DRAW_INDIRECT_COUNT` | `1` | `0` |
| `CONFIG_ENABLE_MIRROR_CLAMP_TO_EDGE` | `CFG_ENABLE_MIRROR_CLAMP_TO_EDGE` | `Word 18[6]` `CAP_MIRROR_CLAMP_TO_EDGE` | `1` | `0` |
| `CONFIG_ENABLE_SEPARATE_DS_LAYOUTS` | `CFG_ENABLE_SEPARATE_DS_LAYOUTS` | `Word 18[7]` `CAP_SEPARATE_DS_LAYOUTS` | `1` | `0` |
| `CONFIG_ENABLE_TERMINATE_INVOCATION` | `CFG_ENABLE_TERMINATE_INVOCATION` | `Word 18[8]` `CAP_SHADER_TERMINATE_INVOCATION` | `1` | `0` |
| `CONFIG_ENABLE_DEMOTE_HELPER` | `CFG_ENABLE_DEMOTE_HELPER` | `Word 18[9]` `CAP_SHADER_DEMOTE_HELPER` | `1` | `0` |
| `CONFIG_ENABLE_STORAGE_16BIT` | `CFG_ENABLE_STORAGE_16BIT` | `Word 18[10]` `CAP_STORAGE_16BIT` | `1` | `0` |
| `CONFIG_ENABLE_STORAGE_8BIT` | `CFG_ENABLE_STORAGE_8BIT` | `Word 18[11]` `CAP_STORAGE_8BIT` | `1` | `0` |
| `CONFIG_ENABLE_SHADER_INT8` | `CFG_ENABLE_SHADER_INT8` | `Word 18[12]` `CAP_SHADER_INT8` | `1` | `0` |
| `CONFIG_ENABLE_INT64_ATOMIC` | `CFG_ENABLE_INT64_ATOMIC` | `Word 18[13]` `CAP_SHADER_INT64_ATOMIC` | `1` | `0` |
| `CONFIG_ENABLE_INT_DOT_PRODUCT` | `CFG_ENABLE_INT_DOT_PRODUCT` | `Word 18[14]` `CAP_SHADER_INT_DOT_PRODUCT` | `1` | `0` |
| `CONFIG_ENABLE_ASTC` | `CFG_ENABLE_ASTC` | `Word 4[8]` `CAP_ASTC` | `1` | `0` |
| `CONFIG_ENABLE_ASTC_HDR` | `CFG_ENABLE_ASTC_HDR` | `Word 18[15]` `CAP_ASTC_HDR` (requires `CAP_ASTC=1`) | `1` | `0` |
| `CONFIG_ENABLE_SAMPLER_MINMAX` | `CFG_ENABLE_SAMPLER_MINMAX` | `Word 18[16]` `CAP_SAMPLER_MINMAX` | `1` | `0` |
| `CONFIG_ENABLE_SAMPLER_YCBCR` | `CFG_ENABLE_SAMPLER_YCBCR` | `Word 18[17]` `CAP_SAMPLER_YCBCR` | `1` | `0` |
| `CONFIG_ENABLE_INLINE_UNIFORM_BLOCK` | `CFG_ENABLE_INLINE_UNIFORM_BLOCK` | `Word 18[18]` `CAP_INLINE_UNIFORM_BLOCK` | `1` | `0` |
| `CONFIG_ENABLE_ZERO_INIT_WG_MEM` | `CFG_ENABLE_ZERO_INIT_WG_MEM` | `Word 18[19]` `CAP_ZERO_INIT_WORKGROUP_MEM` | `1` | `0` |
| `CONFIG_ENABLE_MULTIVIEW` | `CFG_ENABLE_MULTIVIEW` | `Word 18[20]` `CAP_MULTIVIEW` | `1` | `0` |
| `CONFIG_ENABLE_PROTECTED_MEMORY` | `CFG_ENABLE_PROTECTED_MEMORY` | `Word 18[21]` `CAP_PROTECTED_MEMORY` (requires `CAP_MMU \|\| CAP_PROT`) | `1` | `0` |
| `CONFIG_ENABLE_VULKAN_MEMORY_MODEL` | `CFG_ENABLE_VULKAN_MEMORY_MODEL` | `Word 18[22]` `CAP_VULKAN_MEMORY_MODEL` | `1` | `0` |
| `CONFIG_ENABLE_SUBGROUP_SIZE_CONTROL` | `CFG_ENABLE_SUBGROUP_SIZE_CONTROL` | `Word 18[23]` `CAP_SUBGROUP_SIZE_CONTROL` | `1` | `0` |
| `CONFIG_ENABLE_NON_UNIFORM_TEX_IDX` | `CFG_ENABLE_NON_UNIFORM_TEX_IDX` | `Word 26[20]` `CAP_NON_UNIFORM_TEX_IDX` | `1` | `0` |

**Derived Invariants**:
- `CORE1 = (HAS_VF != 0) && (HAS_RX != 0) && (HAS_ROP != 0) && (HAS_TU != 0) && (NSU != 0) && (SU_VARY_WORDS >= 64)`.
- `CAP_VK13_PROFILE == 1` requires: `NUM_SU >= 1`, `CAP_GSI1 == 1`, `CAP_BLT == 1`, `CAP_BLT_TILE == 1`, `CAP_INDIRECT_DRAW == 1`, `CAP_MSAA == 1`, `CAP_ROP_PACK == 1`, `CAP_TEX_FFILT == 1`, `CAP_SRGB == 1`, `CAP_FFILT_FP16 == 1`, `CAP_TU_BILINEAR == 1`, `CAP_TEX_ARRAY == 1`, `CAP_TEX_3D == 1`, `CAP_TEX_CUBE == 1` (`EXT_CAP_FMT0[21]`, requires `HAS_TEX_3D_CUBE && HAS_SEAMLESS_CUBE`), `CAP_TEX_TRILINEAR == 1`, `MAX_MIP_LEVELS >= 13`, `MAX_ARRAY_LAYERS_M1 >= 255`, `MAX_TEX_EXTENT >= 4096`, `MAX_TEX_DEPTH_3D >= 256`, `MAX_FB_LAYERS >= 256`, `MAX_MRT >= 4`, `CAP_LDS_SIZE_KB >= 16`, `SUBGROUP_BASIC`, EDS 1/2, `CMD_DISPATCH_BASE`, `FMT2`, `OPTIMAL.STORAGE_IMAGE` / `UNIFORM_TEXEL_BUFFER`, and `tess_state_ext.domain_origin` (when `CAP_TESSELLATION == 1`).

---

## §3 Bus Widths, AXI4, & AMBA NoC Architecture

### 3.1 External AXI4 Interfaces

| Interface | Signal Group | Widths & Encoding | Notes |
| --- | --- | --- | --- |
| **Host Slave (`s_*`)** | `am_axi_regs` | Addr: `17` bits (`s_awaddr[16:0]`, `s_araddr[16:0]`), Data: `64` bits (`s_wdata[63:0]`, `s_wstrb[7:0]`, `s_rdata[63:0]`), ID: `S_ID_W` (`4` or `12`), Len: `S_LEN_W` (`4` AXI3 or `8` AXI4) | Maps BAR0 GHCI registers (`0x000..0x1FF`, `0x200..0xFFF` reserved) and optional windows. |
| **Memory Master (`m_*`)** | `am_axi_master` | Addr: `64` bits (`m_awaddr[63:0]`, `m_araddr[63:0]`, zero-extended from `MC_ADDR_W = PA_BITS`), Data: `DATA_W` (`64` or `512`), `m_wstrb[DATA_W/8-1:0]`, ID: `1` bit (`m_awid`, `m_arid`, `m_bid`, `m_rid`), Len: `8` bits (`m_awlen`, `m_arlen`), `m_awsize`/`m_arsize` (`3` bits), `m_awburst`/`m_arburst` (`2` bits) | `ID = 0` for local VRAM `[LOCAL_BASE, LOCAL_BASE + LOCAL_BYTES)`; `ID = 1` for host/PCIe memory. `OUTSTANDING_LOG2 = 2` (up to 4 outstanding per ID/direction). |

### 3.2 Internal AMBA (Amaterrace Memory Bus, AMB) & Client Numbering

Every memory-issuing unit connects to `atg_mc` via an AMB client port (`c_req_*` / `rsp_*`):
- **Client Ordering in `atg_top`**:
  - `0`: `CP` (ring, fence, dbg, disp record writer via `am_amb_mux`) — `HIGH_MASK[0] = 1`, `QUIESCE_EXEMPT[0] = 1`.
  - `1`: `BLT` (present when `HAS_BLT=1`; slot `1` still reserved in `atg_top` indexing).
  - `C_CPU = 2`: `atg_cpu` (when `HAS_CPU=1`).
  - `C_VF`: `atg_vf` (when `HAS_VF=1`).
  - `C_TU`: `atg_tu` (when `HAS_TU=1`).
  - `C_ROP`: `atg_rop` (when `HAS_ROP=1`).
  - `C_ATOM`: `atg_mc_atom` (when `NSU > 0`; `RMW_MASK[C_ATOM] = 1`).
  - `C_SA`: `atg_sa` (when `HAS_SA=1`).
  - `C_EXT` / `C_DC`: `NUM_DC` Display Controllers (`C_DC + 0 .. C_DC + NUM_DC - 1`) when `HAS_DISP=1`, or `EXT_CLIENT` when `HAS_DISP=0 && EXT_CLIENT=1`. `HIGH_MASK` & `QUIESCE_EXEMPT` set for all DC clients; `ROOT_CLIENT = C_EXT`, `ROOT_KEEP = (HAS_DISP != 0)`.
  - `C_SU`: Shader Units (`2 * NSU` clients for `D$` and `I$+const` when `!SU_NOC_ACTIVE`, or `SU_TRUNKS` trunks when `SU_NOC_ACTIVE=1`: `1` trunk for `NSU <= 4`, `2` for `NSU == 8`, `4` for `NSU in 16..64`, `8` for `NSU >= 128`).
- **AMB Client Port Signals**:
  - **Request (`AmbReq`)**: `c_req_valid` (1), `c_req_ready` (1), `c_req_write` (1), `c_req_line` (`LA_W = ADDR_W - LINE_SHIFT`, `UNIT_LA_W = UNIT_ADDR_W - LINE_SHIFT` before MMU), `c_req_be` (`LINE_BYTES`), `c_req_wdata` (`LINE_BYTES*8`), `c_req_tag` (8), `c_req_chk` (1), `c_req_tbl` (1), `c_req_slot` (6), `c_req_session` (4), `c_req_exec_type` (2: `0`=Read, `1`=Write, `2`=Exec).
  - **Response (`AmbRsp`)**: `rsp_valid` (1, 1-cycle pulse, no backpressure), `rsp_write` (1), `rsp_tag` (8), `rsp_rdata` (`LINE_BYTES*8`), `rsp_error` (1).

### 3.3 NoC Interconnect Variants & Flit Encoding (`atg_mc_amb2rt`)

1. **`atg_mc_noc` (`SU_NOC_ACTIVE = (NSU > 0) && ((USE_NOC_FABRIC != 0) || (NSU > 2))`)**:
   - 2D Fat-Tree NoC with strict flop-to-flop boundaries (`am_skid` inside every `atg_rt2`/`atg_rt3`/`atg_rt4`).
   - `ROOT_CLIENT` (`DC`) uses dedicated root channel `s_*` (`route[0] = 0`).
   - Top `atg_rt4` (`u_rt_root`) merges: `c0` = Client 0 (`CP`, `PRIO=1`, 1 hop), `c1` = Fixed-Function subtree (`atg_noc_sub16`), `c2` = SU West trunk subtree (`atg_noc_sub16`), `c3` = SU East trunk subtree (`atg_noc_sub16`).
2. **`atg_mc_tree` (`!SU_NOC_ACTIVE`, default for `SYNTH_ASIC`, `SYNTH_KINTEX7`, and sim)**: 2-stage flat matrix crossbar + QoS arbiter (2-cycle roundtrip).
3. **`atg_mc_ring` (`!SU_NOC_ACTIVE` under `` `ifdef SYNTH_KINTEX_ULTRASCALE ``)**: Unidirectional registered token ring for non-root clients (`s_*` dedicated to `DC`).
4. **Header Flit (`atg_mc_amb2rt`)**:
   - `EXTHW = 20 + RW + LAW + LINE_BYTES + 7 + 10` bits packed into 1 line (`FW = LINE_BYTES * 8`):
     `{req_exec_type[1:0], req_session[3:0], CLIENT_HI[3:0], req_slot[5:0], req_tbl, req_be[LINE_BYTES-1:0], req_line[LAW-1:0], ROUTE[RW-1:0], CLIENT[7:0], req_tag[7:0], req_chk, outside, req_write, PRIO}`.
   - Write requests send 1 header flit + 1 data flit (`t_req_last` on data); reads send 1 header flit (`t_req_last=1`).
   - Response flit (`RFW = LINE_BYTES * 8 + 10 + RW`, MSB-to-LSB): `{rdata[LINE_BYTES*8-1:0], route[RW-1:0], rsp_tag[7:0], rsp_error, rsp_write}`.
5. **Arbitration, QoS & Preemption**:
   - `HIGH_MASK` sets `PRIO = 1`, winning every router hop.
   - **DC Watermark Preemption**: `dc_urgent` (`px_fifo_count < 40%`, 819 words for 2048-word FIFO) holds all non-DC / non-CP leaves (`~((1 << RC) | 1)` when `c_req_valid[RC]` is high); `dc_panic` (`px_fifo_count < 20%`, 409 words) additionally suppresses non-DC grant at the MC root for zero-bubble preemption.
   - **L2 Cache (`atg_mc_l2`)**: Configurable `HAS_L2` (`CFG_MC_L2_CACHE_KB` 4..256 KB, `L2_WAYS` 4 or 16 Tree-PLRU, `L2_SET_W`).

---

## §4 MMU Hardware Design (`CAP_MMU=1`) & Non-MMU `PROT` Implementation (`CAP_PROT=1`)

`BOOT_CAPS[1]` (`CAP_MMU`) and `BOOT_CAPS[2]` (`CAP_PROT`, mirrored in `DEVICE_CAPS[24]`) are mutually exclusive: `CAP_PROT == 1` is permitted only when `CAP_MMU == 0`.

### 4.1 Hardware MMU (`CAP_MMU=1`, `HAS_HW_WALKER=1`)

- **Top-Level Integration**: `atg_mmu` + `atg_cp_mmu` + per-client `am_mmu_bridge` (`g_mmu_port[*].g_u.g_brg.u_brg`, placed on `MMU_NCLIENTS` unit clients: `BLT`, `VF`, `TU`, `ROP`, `ATOM`, `SA`, `SU` trunks; `CP` (`0`), `CPU` (`C_CPU`), and `DC`/`EXT` (`C_EXT`) bypass the MMU).
- **Per-Client L1 TLB (`atg_tlb_l1`, instantiated inside `atg_mmu`)**:
  - 16-entry, **2-way set-associative** (`8 sets x 2 ways`), **1-cycle** combinational hit.
  - Tag: `{req_session[3:0], req_vpn[VPN_BITS-1:3]}`.
  - Data: `PPN[PPN_BITS-1:0]` + `flags[5:0]` (`[0]=V`, `[1]=R` [Read permission], `[2]=W`, `[3]=X`, `[4]=D`, `[5]=A`).
- **Shared L2 TLB (`atg_tlb_l2`)**:
  - 256-entry, **4-way set-associative** (`64 sets x 4 ways`), **2-cycle** hit latency, backed by `atg_ram64x1d_array`.
  - Tag: `{session_id[3:0], vpn[VPN_BITS-1:6]}`. Refills L1 on L2 hit.
- **Hardware Page Table Walker (`atg_mmu_walker`)**:
  - Walks `session_root_pt[session_id]` (`0..15` in `atg_mmu`) on L2 miss via `walker_mem_req_*` / `walker_mem_rsp_*` (MC key `MMU_WALK_KEY = 8'hFE`).
  - **Table Levels & Entry Format**:
    - `PA_BITS <= 32` (`ENTRY_SHIFT = 2`, 4-byte entries): `LEVELS = 2` (`vpn[19:10]` + `vpn[9:0]`).
    - `PA_BITS > 32` (`ENTRY_SHIFT = 3`, 8-byte entries, 9 bits/level): `LEVELS = 2` (`VA_BITS <= 30`), `3` (`VA_BITS 31..39`), or `4` (`VA_BITS = 40`, `VPN_BITS = 28`).
    - **PTE/PDE Bits**: `[0]=V` (Valid), `[1]=R` (Read permission, wire `pte_local`), `[2]=W` (Write), `[3]=X` (Execute), `[PPN_BITS+11:12]=PPN`.
- **CP Control Interface (`atg_cp_mmu`, sub-bus `0x36..0x3F`)**:
  - `0x36 HW_BOOT_CAPS`, `0x37 HW_MMU_FAULT_VA_HI`, `0x38 HW_MMU_SESSION`, `0x39 HW_MMU_ROOT_PT`, `0x3A HW_MMU_FLUSH` (`[0]` trigger, `[1]` all, `[7:4]` session), `0x3B HW_MMU_INFLIGHT` (sum of all `am_mmu_bridge` in-flight counters), `0x3C HW_MMU_STATUS` (`RW1C`: `[0]` valid, `[4:1]` kind, `[8:5]` sess, `[12:9]` client, `[13]` write), `0x3D HW_MMU_FAULT_VA`, `0x3E HW_DEVICE_CAPS`, `0x3F HW_MMU_ROOT_PT_HI` (write-only; reads return `{24'd0, UNITS}`).
- **Fault Isolation**:
  - Translation misses/invalid PTEs raise `FAULT_PAGE_FAULT` (`kind = 9`); permission violations raise `FAULT_PERM_VIOLATION` (`kind = 10`); walker bus errors raise `FAULT_AXI_ERROR` (`kind = 5`).
  - Faulting requests are suppressed from reaching `atg_mc` / external AXI4. Client session faults (`0x0001..0xFFFE`) are logged to `GhciFaultRecord` (`0x16`) without asserting `STATUS.FAULTED`.
- **GHCI 1.1 `CAP_PROTECTED_MEMORY` (`Word 18[21]`)**:
  - `CMD_SESSION_OPEN.flags[0]` (`GHCI_SESSION_FLAG_PROTECTED`) marks a protected session; `CMD_VM_MAP.flags[5]` (`GHCI_VM_FLAG_PROTECTED`) marks protected VRAM pages.
  - Unidirectional isolation: non-protected accesses to protected pages raise `PERM_FAULT` (`CAP_MMU=1`) or `PROT_FAULT` (`CAP_PROT=1`); protected sessions are forbidden from writing/copying to non-protected or host-visible pages. On session switch, `atg_cp_mmu` / `atg_cp_prot` triggers SU memory `scrub` (`scrub_busy`) to clear GPR/LDS/cache remnants.

### 4.2 Non-MMU Physical Protection (`CAP_PROT=1`, `CAP_MMU=0`)

Active when `PROT = (HAS_PROT != 0) && (HAS_CPU != 0) && (HAS_HW_WALKER == 0)`:
- **Hardware Components**: `atg_cp_prot` (CP side, HCR `0x1D0..0x1DF` `PROT_CAPS`, `PROT_TABLE_LO/HI`, `PROT_TABLE_BYTES`, sub-bus `0x28..0x33`) and `atg_mc_prot` (MC root grant: `atg_mc_plb` + `atg_mc_grant` CAM + `atg_mc_aper`).
- **`PROT_TABLE`**: Host-allocated 4 KiB-aligned table (`PROT_TABLE_BYTES = ceil((G1 - G0) / 4096) * 4096`, `G0 = aperture_base >> 12`, `G1 = ceil(aperture_limit / 4096)`), 1 byte per 4 KiB granule:
  - `byte[5:0]`: owning protection `slot` (`1..PROT_SLOTS`, `0` = unowned).
  - `byte[6]`: read-only flag (`1` = writes refused).
  - `byte[7]`: public-read flag (`1` = readable by any slot; writes remain allowed if `owner_slot == slot && RO == 0`, refused otherwise).
  - Writes to `[tbase, tbase + PROT_TABLE_BYTES)` without `req_tbl=1` are refused (`PROT_FAULT`).
- **J (Judge) & P (Park) Pipeline in `atg_mc_prot`**:
  - Requests with `req_chk=1` enter **J** (1-cycle lookup of `atg_mc_plb` [`PROT_PLB` lines] and `atg_mc_grant` [`PROT_GRANTS` CAM entries] in parallel; `RMW_MASK` judges atomic-unit reads as writes).
  - On PLB + CAM miss, request moves to **P** and issues a line walk (`client = 0xFF`) to `tbase + (g - G0)` while other clients continue in A/J.
  - Per-client ordering is preserved (`A` waits if `J` or `P` holds the same client). Refused reads return `rsp_rdata = 0`, `rsp_error = 1`, and pulse `fault_prot = 1` (`GHCI_FAULT_KIND_PROT_FAULT = 6`).
- **Register Locking & Reset**:
  - `PROT_TABLE_LO/HI` is writable only in `IDLE` when no client session is open (`(st == S_IDLE) && !prot_sess_open`, where `prot_sess_open = (|tag_v[63:1]) || (n_slots != 0)`); otherwise raises `GHCI_FAULT_KIND_LOCKED_REG` (`7`).
  - `CTRL.RESET` clears `PROT_TABLE_LO.ENABLE` (`bit 0`) to `0` at `S_RS_PULSE` while preserving `PROT_TABLE_LO[31:12]` and `PROT_TABLE_HI`.

---

## §5 Block-by-Block Microarchitecture Specifications

### 5.1 `CP` — Command Processor (`atg_cp`, `atg_cpu`, `atg_cp_disp`)

- **Host Interface & State**: 4 KiB BAR0 (`0x000..0x1FF` active HCR; `0x200..0xFFF` reserved). `atg_cp_ctl` implements `IDLE -> RUNNING -> HALTING -> HALTED / FAULTED / RESETTING`. `atg_cp_state` stores `STATE[0..767]` (`0x200..0x2FF` routed to `atg_tu` only). `atg_cp_caps` reports `CAPS`, `EXTCAP`, `PERF`, and `FMT`/`FMT2` tables.
- **RV32IM Firmware (`atg_cpu`)**: `IMEM` up to `32768` words (128 KiB, `0x0000_0000..0x0001_FFFF`), `DMEM` up to `16384` words (64 KiB, `0x0002_0000..0x0002_FFFF`), control window `0xF000_0000..0xF000_00FF` (`PKT_*`, `UOP*`, `STATE_*`, `DMA_*`, `FW_STATUS`, `MBOX0..3`). Decodes class V packets (`CMD_BIND_PIPELINE`, `CMD_BIND_DESCRIPTOR_TABLE`, `CMD_BEGIN_RENDER_PASS`, `CMD_VM_MAP`, etc.).
- **GHCI 1.1 Overlays**:
  - `CMD_QUERY_CAPS` (`0x15`): Block Format Version `2`, `CAP_DWORDS = FMT2_FIRST_REG + 2 * FMT_COUNT` (Word `15[31:16]`), `Word 18` (`EXT_CAP_FEATURE2`), `Word 15[7:4]` (`MAX_VIEWPORTS_M1`), `Word 31[27:16]` (`MAX_FB_LAYERS_M1`).
  - `CMD_SET_VIEWPORT` (`0x24`, `1+6N` dw) & `CMD_SET_SCISSOR` (`0x25`, `1+4N` dw): Variable-length via `header.flags` (`[3:0]` first, `[7:4]` `count_m1`, `[8]` `SET_COUNT`).
  - `CMD_SET_DYNAMIC_STATE` (`0x26`, 6 dw): Adds `0x05` (`DEPTH_BOUNDS`), `0x11` (`RASTER_EXT`), `0x12` (`PRIMITIVE_EXT`), `0x13` (`DEPTH_EXT`), `0x14` (`STENCIL_EXT`), `0x15` (`VERTEX_STRIDE`), `0x16` (`VIEWPORT_SCISSOR_COUNT`), `0x17` (`YCBCR_TABLE`, 16 × 64B).
  - `CMD_LOAD_CONST` (`0x2D`): `header.flags[0]` (`INLINE_UNIFORM_BLOCK`) supports up to 64 dw (256B) inline transfers.
  - `CMD_DISPATCH_BASE` (`0x2F`, 7 dw): Supplies `base_group_x/y/z` + `group_count_x/y/z`; validates `(uint64_t)base + count <= 65535` on all 3 axes.
  - `CMD_BARRIER2` (`0x38`, 10 dw, `CAP_SYNC2`): 64-bit `src_stage_mask`, `dst_stage_mask`, `src_access_mask`, `dst_access_mask`, `cache_flags` (`[6:0]` explicit + `[7]` `AUTO_CACHE_OPS`).
  - `GhciPipelineStateExt` (256B): `0xB4` (`dw45`) `tess_state_ext[0]` (`domain_origin`: `0=UPPER_LEFT`, `1=LOWER_LEFT`).
  - `GhciRenderPassDescExt` (256B): `0xA7` `rp_flags` (`[0] HAS_EXT`, `[1] DYNAMIC_RENDERING`), `0xC0..0xCF` `depth_stencil_resolve`, `0xD0..0xFB` layer strides, `0xFC..0xFF` `view_mask`.

### 5.2 `VF` — Vertex Fetcher (`atg_vf`)

- **Submodules**: `atg_vf_index` (index buffer walk + primitive restart), `atg_vf_asm` (warp/primitive assembly, `prim_vtx[25:24]` kind `0=point, 1=line, 2=trig`, `prim_free[2:0]`, `prim_last`), `atg_vf_fetch` (4 streams × 8 entries = 32-entry cache), `atg_vf_conv` (format unpack to 32-bit via `atg_fmt_cvt`), `atg_vf_vc` (vertex cache, `commit_valid=0`).
- **GHCI 1.1 Overlays**: `CMD_SET_DYNAMIC_STATE` `0x15` (`VERTEX_STRIDE`, `binding[3:0]`, `stride_bytes 0..4095`); `CMD_DRAW_INDIRECT` `0x29` `flags[1]==1` 8-dw count buffer (`CAP_DRAW_INDIRECT_COUNT`, `Word 18[5]`).

### 5.3 `RX` — Rasterizer (`atg_rx`)

- **Submodules**: `atg_rx_clip` + `atg_rx_cpoly` (Sutherland-Hodgman clipper or guard-band bypass), `atg_rx_setup` (edge equations, depth slopes, wide lines, point sprites, multi-viewport), `atg_rx_scan` (with `atg_rx_coarse` 8x8 tile scan, `atg_rx_cov` coverage, and `atg_rx_hiz` Early-Z [`hiz_cull` tied `0` in v1]), `atg_rx_frag` (fragment warp assembly, `fl_pw_*` primitive table writes, `fl_info[63:0]`), `atg_rx_order` (16-bit sequence numbers `ord_seq`).
- **GHCI 1.1 Overlays**: Multi-viewport/scissor (`1..MAX_VIEWPORTS`), Layered Rendering (`layers = 1..MAX_FB_LAYERS`, `>= 256` in `CAP_VK13_PROFILE`, `LAYER` `0x005` with `LAYER >= layers` strictly discarded), `CAP_MULTIVIEW` (`view_mask` iteration + `view_idx`), `RASTER_EXT` (`0x11`) / `PRIMITIVE_EXT` (`0x12`).

### 5.4 `SU` — Shader Unit (`atg_su`)

- **Organization**: `NPHYS` (`4/8/16/32`) physical SIMD lanes executing 32-thread warps over `32/NPHYS` cycles; `NWARPS` (`2/4/8`) warp slots (`FRAG_RESERVE` reserved for fragment warps on SU 0); `NREGS` (`32/64`) GPRs/thread (`r63` = `rq`); `UOP_W = 113` (`ATG_UOP_W`); `SHORT_LAT = 9` cycles; `SB_ENTRIES = 4/8`.
- **Execution Units**: `atg_su_alu`, `atg_su_fpu`, `atg_su_pk` (FP16x2), `atg_su_lane`, `atg_su_lda` (varying interpolation), `atg_su_exec` (warp control/divergent stack), `atg_su_lsu` + `atg_su_dcache`, `atg_su_lds` (`SU_LDS_BYTES`), `atg_su_cbank`, `atg_su_tex` + `atg_su_tex_ret`, `atg_su_xu` (SFU), `atg_su_div`, `atg_su_exp` (PT/ROP export), `atg_su_pt` (`64/128/256` entries, `SU_VARY_WORDS=64`), `atg_su_wb`.
- **GHCI 1.1 Overlays**:
  - `SUBGROUP_BASIC` mandatory for all `NSU > 0` (`lane` `102`, `exec.*`, `fence`, `qd*`); `CAP_SUBGROUP` (`EXT_CAP_FEATURE[29]`) gates only `shfl`/`vote.*`/`ballot`.
  - `CMD_DISPATCH_BASE`: `wgx/wgy/wgz` (`106..108`) = `base_group_* + g_*`, `nwgx/nwgy/nwgz` (`115..117`) = `group_count_*`.
  - **Optional ISA Extensions**: 8/16-bit storage (`lb/lbu/lh/lhu/sb/sh`, `ldsb/ldsbu/ldsh/ldshu/stsb/stsh`), Int8 SIMD (`iadd4..umax4`, `icmp4.*`, `sext.b`/`zext.b`/`packb4`), Int64 atomics (`atom64`/`atoms64`), Integer dot product (`sdot4..sudot2` + `sat`), Multiview operand `126` (`view_idx`), Vulkan Memory Model (`fence imm[7:3]` + `.acq`/`.rel`/`.acq_rel`), `NON_UNIFORM_TEX_IDX` (`.idx` per-lane), `TEXEL_BUFFER` (`texf`/`texsz` only; `texl/texb/texg/texqlod` or non-0 offset -> `INVALID_OP`), `ZERO_INIT_WORKGROUP_MEM`, `TERMINATE_INVOCATION`, `DEMOTE_HELPER`.

### 5.5 `TU` — Texture Unit (`atg_tu`)

- **Submodules**: `atg_tu_addr` (`atg_tu_desc`, `atg_tu_cube`, `atg_tu_lod`, `atg_tu_fx32`, `atg_tu_cube_edge`, `atg_tu_tcrd`/`coord`, `atg_tu_layer`, `atg_tu_foot`), `atg_tu_aniso` (instantiated in `atg_tu`, `req_valid=1'b0`), `atg_tu_cache` (blocking 1-miss FSM; `atg_tu_mshr` uninstantiated), and two **decoupled** filter pipelines: `atg_tu_filter` (8-bit UNORM/SNORM) and `atg_tu_ffilt` (FP32 path: FP16/32, INT, sRGB, `atg_tu_ffront`/`atg_tu_etc` ETC2/EAC, BC1–7) retired in dispatch order via a 16-entry `order_fifo` and 4-entry `u_ffilt_outq`. Vertex-stage texture slots use `STATE[0x200..0x2FF]` (`st_idx[9] = 1`, `tx_vs = 1`).
- **GHCI 1.1 Overlays**: `CAP_ASTC` (`0xA0..0xBB`) / `CAP_ASTC_HDR` (`0xC0..0xCD`), `CAP_SAMPLER_MINMAX` (`reduction_mode` `1=MIN, 2=MAX`), `CAP_SAMPLER_YCBCR` (`0xD0..0xD5` + `GhciYcbcrConversionDesc` table), `CAP_MIRROR_CLAMP_TO_EDGE` (`address_mode == 4`), `TEXEL_BUFFER` (`GhciTextureDescriptor.flags[6]`, 32-bit `texel_count` in `{height, width}`, OOB -> `(0,0,0,1)`).

### 5.6 `ROP` — Render Output Backend (`atg_rop`)

- **Submodules**: `atg_rop_order` (16-bit sequence retirement), `atg_rop_ms` (2x/4x MSAA sample mask, alpha-to-coverage, alpha-to-one), `atg_rop_ds` (depth/stencil test), `atg_rop_occ` (40-bit occlusion counter), `atg_rop_blend` / `atg_rop_fblend` (MRT 1..8, dual-source blend, 16 LogicOps), `atg_rop_wb` / `atg_rop_wpix` (with inline 2-line write-combining buffer and `atg_rop_hazard_pipe` 16-entry 33-bit CAM `{RT[2:0], Y[15:1], X[15:1]}`; `atg_rop_cache` uninstantiated).
- **GHCI 1.1 Overlays**: `DEPTH_BOUNDS` (`0x05`: closed interval `min <= z_stored <= max`, NaN/`min > max` rejects all), `DEPTH_EXT` (`0x13`), `STENCIL_EXT` (`0x14`), `DS_RESOLVE` (`NONE/SAMPLE_ZERO/MIN/MAX`), Layered Rendering (`LAYER` `0x005` + `*_layer_stride_bytes`), `OPTIMAL.STORAGE_IMAGE` linear backing (`TILED == 0`).

### 5.7 `FMT` — Format Table & Conversions (`atg_fmt_*`, `include/atg_fmt_info.vh`)

- **Hardware Modules & Functions**: `atg_fmt_comp` / `atg_fmt_cvt` (unpack), `atg_fmt_pack` (placement + `keep[127:0]` mask), `atg_fmt_unorm` / `atg_fmt_f2unorm`, `am_fp_h2f` / `am_fp_f2h` (`rtl/library/fp/`), `atg_fmt_srgbenc`, plus Verilog functions `atg_srgb_dec` / `atg_srgb_thr` (`include/atg_srgb.vh`).
- **GHCI 1.1 Overlays**:
  - 64-bit `FMT2[id]` table (`FMT2[id][31:0] == FMT[id]`; `[43:32]` OPTIMAL ext, `[55:44]` LINEAR ext, `[59:56]` BUFFER ext).
  - Enables `OPTIMAL.STORAGE_IMAGE` (`[8]`), `OPTIMAL.STORAGE_IMAGE_ATOMIC` (`[5]`), and `BUFFER.UNIFORM_TEXEL_BUFFER` (`[18]`), enforcing `LINEAR >= OPTIMAL` on `[8:0]` (4/8/16B elements, linear-backed).
  - Adds ASTC LDR (`0xA0..0xBB`) / HDR (`0xC0..0xCD`) (`0xBC..0xBF` unassigned) and Y'CbCr (`0xD0..0xD5`) formats and `CAP_VK13_PROFILE` mandatory format set.

### 5.8 `BLT` — 2D & MSAA Resolve Blitter (`atg_blt`)

- **Submodules**: `atg_blt_2d` (`FILL`, `COPY`, `TILE`, `UNTILE`, `atg_blt_cfg`, `atg_blt_acc`, `atg_blt_align` byte-aligned window selector, `atg_blt_blend` blend-over, `atg_blt_seg` line segmentation, `atg_blt_port` AMB port) and `atg_blt_rsv` (`MS4=1` MSAA `RESOLVE` with `atg_blt_rsv_px` wrapping `atg_blt_avg` / `atg_blt_favg` FP16/FP32/sRGB/UNORM averages).
- **GHCI 1.1 Overlay**: `CAP_BLT == 1` and `CAP_BLT_TILE == 1` are mandatory when `CAP_VK13_PROFILE == 1`.

### 5.9 `DC` — Display Controller (`atg_dc[0..NUM_DC-1]`)

- **Submodules**: `atg_dc_regs`, `atg_dc_mode`, `atg_dc_dma`, `atg_dc_cursor` (`DC_HAS_CURSOR=1`), `atg_dc_fifo` (`2^DC_FIFO_LOG2`, default 2048 words), `atg_dc_tgen` (with VRR), `atg_dc_plane2` (NV12 YUV420 overlay), `atg_dc_hdr` (BT.709->BT.2020 + SMPTE ST 2084 PQ LUT), `atg_dc_tmds`, `atg_dc_ycc` (`DC_PX_FMT=1` YCbCr 4:2:2), `atg_dc_i2c` (`DC_HAS_I2C=1`).
- **Multi-DC (`NUM_DC = 1..7`)**: `atg_top` instantiates `NUM_DC` independent `atg_dc` blocks (`C_DC + gdi`, `pclk[gdi]`, `prst_n[gdi]`, `dc_urgent_v[gdi]`, `dc_panic_v[gdi]`), addressed via `display_id` (`0 <= display_id < DISPLAY_COUNT`) in GHCI display commands (`0x50..0x57`).
- **`DC_FIXED_VGA=1`**: Locks mode to 640x480@60 32-bpp (`640/16/96/48`, `480/10/2/33`, `DC_VGA_PCLK_KHZ`), omits `atg_dc_mode`, `plane2`, `hdr`, `vrr`, RGB565 DMA, cursor, and I2C (requires `LINE_BYTES=64`, `DC_HAS_CURSOR=0`, `DC_HAS_I2C=0`, `DC_PX_FMT=0`, `DC_TEST_MODE=0`).

### 5.10 `MC` — Memory Controller (`atg_mc`)

- **Submodules**: Interconnect (`atg_mc_noc` | `atg_mc_tree` | `atg_mc_ring`), `atg_mc_asm` (root header+data assembly + `ROOT_SPLIT` dedicated DC entry), `atg_mc_prot` (aperture + `PROT` grant/walk), `atg_mc_cnt` (in-flight tracking for `axi_idle` / `unit_idle` / `chk_idle`), `atg_mc_l2` (optional shared L2), `atg_mc_atom` (RMW atomic unit, `C_ATOM`), `am_axi_master` (AXI4 master with `m_awid`/`m_arid` destination ID ordering).

### 5.11 `SA` — Systolic Array (`atg_sa`)

- **Status**: Reserved port-only stub in `gpu-1.0` (`HAS_SA = 0`). Exposes `atg_top` / `atg_su` `rq` interface (`push_*`, `pop_*` of `NPHYS*32` bits, `ctl_*`, `qstat`, `sastat`, `qtag`), HCR `0x140..0x14F`, STATE `0x1B0..0x1BF`, and an AMB client port (`C_SA`); all outputs tied to `0`.
