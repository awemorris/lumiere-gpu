Hardware Microarchitecture Specification for Lumiere GPU ATG3
=============================================================

> **Document Scope**: Implementation-dependent hardware specification of the Lumiere GPU ATG3: the top level, the configuration parameters, the buses, the MMU and protection hardware, and the microarchitecture of every unit. The host interface and the shader ISA are in `ghci-1.1.md` (GHCI 1.1 / Vulkan 1.3, a strict binary superset of GHCI 1.0, `ghci-1.0.md`). Where this document and `ghci-1.1.md` disagree, `ghci-1.1.md` is right.
>
> **Version Target**: `GHCI_VERSION = 0x00010001` (`GHCI_MINOR = 1`) for all full-feature presets (`atg3-gfx-asic.mk`, `CFG_VK13_PROFILE=1`). Trimmed FPGA/minimal presets (`atg3-gfx-vk10-fpga-xcku5p.mk`, `atg3-compute-asic.mk`) may disable individual GHCI 1.1 baseline options to fit the XCKU5P area and resources and then report `GHCI_VERSION = 0x00010000` (`GHCI_MINOR = 0`, §2.5).

---

## §1 Overview & Top-Level Architecture

### 1.1 `atg_top` Hierarchy

`atg_top` (`top/atg_top.v` in the RTL directory of each target: `rtl/gpu/atg3-asic/`, `rtl/gpu/atg3-xilinx7/`, and, at the tag `atg3-final`, `rtl/gpu/atg3-ultrascale+/`) is the top-level GPU IP module. It exposes a 64-bit AXI4/AXI3 host register slave (`s_*`, low 17 address bits), a single AXI4 memory master (`m_*`, `DATA_W` = 64 or 512), optional external DC/JTAG/AMB bridges, and a level interrupt (`irq`).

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
├── g_prot.prot (atg_cp_prot)                 Session protection controller (PROT = HAS_PROT && HAS_CPU && !HAS_HW_WALKER && LOCAL_BYTES == 0)
├── g_mmu.u_cp_mmu (atg_cp_mmu)               MMU sub-bus & fault adapter (HAS_HW_WALKER=1 / CAP_MMU=1)
├── g_mmu.u_mmu (atg_mmu)                     L2 TLB (atg_tlb_l2) + HW walker (atg_mmu_walker) + g_l1[*].u_l1 (atg_tlb_l1)
├── g_mmu_port[*].g_u.g_brg.u_brg             Per-client VA->PA bridge (am_mmu_bridge, instantiated in atg_top)
├── g_blt.blt (atg_blt)                       2D/Resolve Blitter (atg_blt_2d, atg_blt_rsv when MS4=1; HAS_BLT=1)
├── g_vf.vf (atg_vf)                          Vertex Fetcher (index, asm, fetch, conv, vc; HAS_VF=1)
├── g_rx.rx (atg_rx)                          Rasterizer (clip/cpoly, setup, scan/coarse/cov/hiz, frag, order; HAS_RX=1)
├── g_tu.tu (atg_tu)                          Texture Unit (addr, cache, aniso, filter, ffilt; HAS_TU=1)
├── g_rop.rop (atg_rop)                       Render Output (order, ms, ds, occ, blend, wb/wpix/fblend/hazard; HAS_ROP=1)
├── g_dc.g_dc_inst[0..NUM_DC-1].dc            Display Controller(s) atg_dc (HAS_DISP=1, NUM_DC=1..7; DC_CURSOR, DC_LANES)
├── g_su_legacy_xbar.g_su[0..NSU-1].su        Shader Units when !SU_NOC_ACTIVE (or g_su_noc_fabric.g_fab_n*.u_fab)
│   └── SU Fabric / Spine                     atg_su_pt / atg_warp_dist / atg_pt_exp_rt / atg_tx_rt / atg_ex_rt / atg_atom_rt
├── g_atom.atom (atg_mc_atom)                 RMW atomic unit (NSU > 0; AMB client C_ATOM in atg_top)
└── mc (atg_mc)                               Memory Controller (atg_mc_noc | atg_mc_tree | atg_mc_ring, asm, prot, cnt, l2, am_axi_master)
```

### 1.2 Clock Domains

| Clock | Domain / Usage | CDC Mechanism |
| --- | --- | --- |
| `clk` (`gclk`) | Core GPU clock: `atg_cp`, `atg_cpu`, `atg_mmu`, `atg_mc`, `atg_blt`, `atg_vf`, `atg_rx`, `atg_tu`, `atg_rop`, `atg_su`, `atg_dc` (registers, DMA, cursor, I2C). | Primary synchronous domain. |
| `pclk[NUM_DC-1:0]` | Per-DC pixel clock (one frequency for a `FIXED_*` `DC_MODE`, the range of the board for `FREE_*`). | `atg_dc_fifo` (pixel FIFO, `2^DC_FIFO_LOG2` words) + `am_sync` (`ENABLE`, `dc_reset`, event toggles, line number, `dc_urgent`, `dc_panic`). |
| `clk_ddr` (`mclk`) | Board-level memory controller clock (e.g., KC705 MIG DDR3/DDR4 clock). | Crossed outside `atg_top` in board top via `am_afifo` on `m_*` AXI4 port. |
| `clk_pcie` | Board-level PCIe / host root-complex clock. | Crossed outside `atg_top` in board top on `s_*` AXI4/AXI3 slave port. |

### 1.3 Reset Architecture & `atg_cp_st_pipe`

1. **Board Reset (`rst_n`, asynchronous active-low)**:
   - Resets `am_axi_regs`, `atg_mc` (and `atg_mc_l2`, `am_axi_master`), `atg_dc` (and `atg_cp_disp`), `atg_cp_regs` (`MEM_WINDOW_CTRL`, `RING_BASE_LO/HI`, `RING_SIZE`, `IRQ_ENABLE`, `WDT_CYCLES`, `PROT_TABLE_LO[31:12]`/`PROT_TABLE_HI`), `atg_cp_ctl`, and the control of `atg_cp_state` (the `STATE` RAM content is undefined after `rst_n` until written, and `CTRL.RESET` replays it as it is).
   - `prst_n[NUM_DC-1:0]` resets each `atg_dc` `pclk` domain (synchronized by the board; `atg_dc` also generates a 32-cycle `dc_reset` pulse on the DC's own reset [`CMD_DISP_SET`]; `CTRL.RESET` never resets `atg_dc`).
2. **Core Software Reset (`core_rst_n`, 1-cycle active-low pulse from `atg_cp_ctl` during `CTRL.RESET`; also low during `rst_n`)**:
   - Resets `atg_cp` execution logic (`atg_cp_ring` pointers, `atg_cp_seq`, `atg_cp_fence`, `atg_cp_dbg`, `IRQ_STATUS`), `atg_cpu`, `atg_cp_prot`, `atg_cp_mmu`, `atg_mmu` (session roots, L1 and L2 TLBs, walker), every `am_mmu_bridge`, `atg_mc_atom`, the SU spine and fabric routers (`atg_su_pt`, `atg_warp_dist`, `atg_pt_exp_rt`, `atg_tx_rt`, `atg_ex_rt`, `atg_atom_rt`), `atg_blt`, `atg_vf`, `atg_rx`, `atg_tu`, `atg_rop`, and `atg_su[0..NSU-1]`.
   - **RESET Sequence**: `atg_cp_ctl` asserts `mc_quiesce = 1` -> `atg_cp_disp` receives `disp_reset_wait`, cancels its queued flips, and then drops `disp_reset_busy` -> `S_RS_WAIT` waits for `mc_idle == 1 && l2_idle == 1 && !disp_reset_busy` (`mc_idle` counts every client except the kept root client, the DC; Client 0 is exempt from the quiesce hold but is counted; waiting for `l2_idle` guarantees no pre-reset L2 eviction write is open on AXI, and DC bypass reads take a bypass path outside `atg_mc_l2`'s FSM [or `l2_idle` ignores DC bypass states] so active display scanout never delays `S_RS_WAIT` or `IDLE`; `STATUS.AXI_STUCK` [`4 x WDT_CYCLES`] covers `!(mc_idle && l2_idle && !disp_reset_busy)`, including any active L2 flush scan and display queue cancel writes) -> pulses `core_rst_n = 0` and `mc_flush = 1` for 1 cycle (`S_RS_PULSE`, which clears `PROT_TABLE_LO.ENABLE` bit 0 and synchronously flash-clears all L2 valid and dirty bits without writeback per §3.4) -> replays `STATE[0..767]` (`0x000..0x2FF`, 769 cycles default / 770 ASIC / 771 K7+US+) via `st_we/st_idx/st_wdata` -> transitions to `IDLE` once `!replay_busy && l2_idle`. The **10,000 core `clk` cycles** count from the moment `mc_idle && l2_idle && !disp_reset_busy` are all true; from the write of `CTRL.RESET = 1`, the driver waits at most `4 x WDT_CYCLES + 10,000` cycles.
3. **Per-Block State/Reset Pipeline (`atg_cp_st_pipe`)**:
   - Placed on the `st_we`, `st_idx`, `st_wdata`, `ctrl` broadcast and `core_rst_n` to `blt`, `vf`, `rx`, `tu` (`IDX_W=10`), `rop`, and each `su` (`CTRL_W=8`). All units except `tu` use `IDX_W = 9` and receive `st_we && !st_idx[9]`. (When `SU_NOC_ACTIVE=1`, `u_noc_st_pipe` leaves `noc_rst_n_u` unused and passes `core_rst_n` directly to `u_fab`.)
   - Registers a local copy (`r_we`, `r_idx`, `r_wdata`, `r_ctrl`, `r_rst_n` with `clock_buffer_type = "none"`, `max_fanout = 32`) next to each unit to prevent high-fanout combinational state/reset paths.
4. **Session Abort (Watchdog Expiry)**:
   - When the watchdog expires with a client session bound, `atg_cp_ctl` asserts `sess_abort` until every unit reports idle. `atg_vf`, `atg_rx`, `atg_su`, `atg_tu`, `atg_rop`, and `atg_blt` drop the work of that session (warps are killed, queues emptied, outstanding memory responses received and discarded). Writes that were already issued stay. The MC is not flushed, no other session's state changes, and the ring advances. When the abort ends, nothing stays allocated to the aborted work, and the next packet of any session executes as if the aborted command had completed; no `CTRL.RESET` is needed. (`atg_cpu` asserts `wdt_hold` during valid firmware software-transfer loops [`CMD_BLIT`, `DS_RESOLVE`, `CMD_COPY_BUFFER`, protected-page zeroing]; this hold applies in addition to the pause cases of `ghci-1.1.md` §10, so a valid `CMD_BLIT`, `CMD_COPY_BUFFER`, or resolve of any size completes without a watchdog fault.)

### 1.4 Pipeline Dataflow

- **3D Graphics Pipeline**:
  1. `CP` (`atg_cp_seq` / `atg_cpu`) broadcasts `STATE` and issues `draw_kick` / `raw_kick`.
  2. `VF` (`atg_vf`) fetches indices/attributes, converts to 32-bit components, requests a vertex warp slot on `SU 0` (or via `atg_warp_dist`), writes attributes (`vl_we/vl_reg/vl_lane/vl_data`), and triggers `vl_go`.
  3. `SU` (shared post-transform buffer `PT`, `atg_su_pt`, when `NSU > 1`) executes the Vertex Shader and exports positions + up to 64 varying words (`SU_VARY_WORDS`) plus per-vertex 32-bit `LAYER`, `VIEWPORT_INDEX`, and `PRIMITIVE_ID` (words 68, 69, 70) to `atg_su_pt`. `atg_top` gates `prim_valid` / `prim_ready` from `VF` to `RX` on `pt_done[prim_vtx[7:5]]` so `RX` never reads `atg_su_pt` before the vertex warp finishes.
  4. `RX` (`atg_rx`) reads `atg_su_pt` (`pt_rd/pt_idx/pt_word/pt_rdata`), clips (`atg_rx_clip`/`cpoly`), sets up edges/barycentrics (`atg_rx_setup`), scans quads (`atg_rx_scan` + `atg_rx_coarse` + `atg_rx_cov` + `atg_rx_hiz`), issues sequence numbers (`ord_valid/ord_seq`) to `ROP`, and launches fragment warps (`fl_*`, writing raw vertex words into the fragment warp's primitive table `atg_su_lda` via `fl_pw_*`) onto `SU` via `atg_warp_dist` (or direct `dx_*` quads to `ROP` in `DEBUG_COLOR` mode).
  5. **Early Fragment Tests (`PSO.dw15[20] == 1`)**: After `atg_rx_bary` inside `atg_rx_frag` computes per-sample MSAA depths (`q_sdepth`), and before launching a fragment warp (`fl_go`), `atg_rx_frag` routes each covered quad through `atg_rop_ds` (depth-bounds, stencil, and depth tests, depth/stencil writes, and `atg_rop_occ` occlusion count). `atg_rop_ds` returns the surviving `d_smask` to `atg_rx_frag`: only when `d_smask == 0` across all 4 pixels of a 2×2 quad is the quad culled before `fl_go`. When 1..3 pixels pass and others fail, the failed pixels are NOT dropped from `EXEC` (preserving quad derivatives `texb`/`qd*`); their coverage/color-write mask is cleared (running as helper lanes with `r6 = 0` and emitting no colour writes at late ROP). `kill`, exported `SAMPLE_MASK`, and alpha-to-coverage then remove only colour writes at late ROP export. Depth, stencil, and occlusion results are those of primitive order across draws, in every mix of pipelines with and without `fs_force_early_tests` (CP firmware waits until `RX`, `SU`, and `ROP` are idle before it changes `EARLY_Z` between two draws); each sample is tested and counted once, and the driver inserts no barrier. When `PSO.dw15[20] == 0 && fs_side_effects == 1` (`PSO.dw15[19]`), no early rejection may suppress the fragment program. When both are `0`, early rejection is not performed (preserving GHCI 1.0 compatibility; early depth/stencil/bounds rejection runs only when `fs_force_early_tests == 1`). `fs_force_early_tests == 1 && fs_depth_export == 1` raises `INVALID_OP` at `CMD_BIND_PIPELINE`.
  6. `SU` executes Fragment Shaders, issuing texture requests (`tx_*` -> `TU` -> `tr_*`) and draining shaded quads from the fragment export buffer (`atg_su_exp`: `ex_valid/ex_xy/ex_mask/ex_color/ex_depth/ex_aux[166:0]`) to `ROP`.
  7. `ROP` (`atg_rop`) orders quads (`atg_rop_order`), expands MSAA samples (`atg_rop_ms`), performs late Depth/Stencil/Depth-Bounds tests (`atg_rop_ds`) and occlusion updates (`atg_rop_occ`) when early fragment tests did not run, blends (`atg_rop_blend`/`fblend`), and writes back (`atg_rop_wb`) through `atg_mc`.
- **Compute Pipeline**: `CP` broadcasts `cs_kick` (`CMD_DISPATCH` / `CMD_DISPATCH_BASE` / `CMD_DISPATCH_INDIRECT`) directly to every `atg_su` (each SU strides workgroups internally via `NSU` and `SU_INDEX`; `atg_warp_dist` is graphics-only).
- **2D / Resolve Pipeline**: `CP` issues `blt_kick`; `atg_blt` executes `FILL`, `COPY`, `TILE`, `UNTILE`, or `RESOLVE` directly through `atg_mc`.
- **Display Scanout**: `atg_dc[0..NUM_DC-1]` autonomously reads framebuffer, underlay and cursor lines through `atg_mc` (`ROOT_CLIENT` high-priority path), unaffected by `quiesce` or `core_rst_n`.

---

## §2 Configuration Parameter Catalog

Build parameters are defined in `config/*.mk` (base presets in `config/base/*.mk`), translated by `Makefile` into `` `define CFG_* `` macros in `include/atg_config.vh`, and consumed by `atg_top` parameters. Fixed/derived device parameters (`MEM_CACHE_CFG`, `GCLK_HZ`, `DEVICE_VERSION`, `MAX_SESSIONS`, aperture defaults, and display limits) follow `atg_cp_caps.v` and `ghci-1.1.md` §3.2.5.

### 2.1 Platform, Top-Level & Address Space Parameters

| `CONFIG_*` (`.mk`) | `` `define CFG_* `` | `atg_top` Parameter | Valid Values / Range | `config.mk.template` / `atg_top` Default | Notes / Dependencies |
| --- | --- | --- | --- | --- | --- |
| `CONFIG_TARGET_PLATFORM` | `CFG_TARGET_ASIC` | — | `fpga` (`0`), `asic` (`1`) | `fpga` (`0`) | Selects ASIC-clean NoC/cells vs FPGA LUT/BRAM primitives. |
| `CONFIG_USE_NOC_FABRIC` | `CFG_USE_NOC_FABRIC` | `USE_NOC_FABRIC` | `0`, `1` | `0` (`1` for `asic` in `Makefile`) | `1`: `atg_mc_noc` 2D Fat-Tree; `0`: `atg_mc_tree` (or `atg_mc_ring` on US+). Forced active if `NSU > 2`. |
| `CONFIG_NSU` | `CFG_NSU` | `NSU` | `0..128` (`1,2,4,8,16,32,64,128`) | `1` (`0` bare) | Number of Shader Units. FPGA `fpga` platform uses `1..2`. |
| `CONFIG_HAS_VF` | `CFG_HAS_VF` | `HAS_VF` | `0`, `1` | `1` (`0` bare) | Vertex Fetcher present (`0` for compute-only). |
| `CONFIG_HAS_RX` | `CFG_HAS_RX` | `HAS_RX` | `0`, `1` | `1` (`0` bare) | Rasterizer present. |
| `CONFIG_HAS_TU` | `CFG_HAS_TU` | `HAS_TU` | `0`, `1` | `1` (`0` bare) | Texture Unit present. |
| `CONFIG_HAS_ROP` | `CFG_HAS_ROP` | `HAS_ROP` | `0`, `1` | `1` (`0` bare) | Render Output Backend present. |
| `CONFIG_HAS_DISP` | `CFG_HAS_DISP` | `HAS_DISP` | `0`, `1` | `1` (`0` bare) | Internal `atg_dc` + `atg_cp_disp` present (mutually exclusive with `EXT_CLIENT`). |
| `CONFIG_HAS_BLT` | `CFG_HAS_BLT` | `HAS_BLT` | `0`, `1` | `1` (`0` bare) | Hardware 2D/Resolve Blitter (`atg_blt`). Required `1` for `CAP_VK13_PROFILE`. |
| `CONFIG_DC_NUM` | `CFG_DC_NUM` | `NUM_DC` | `1..7` | `1` | Number of display controllers. Needs `HAS_DISP = 1`. |
| — | — | `EXT_CLIENT`, `HAS_JTAG` | `0..1`, `0..1` | `0`, `0` | External MC client; JTAG second register master. |
| `CONFIG_GPU_VA_BITS` | `CFG_GPU_VA_BITS` | `VA_BITS` | `30, 32, 40` | `32` | GPU VA width. Derived: `CFG_DWORD_ADDR_BITS=VA-2`, `CFG_LINE_ADDR_BITS=VA-6`, `CFG_VPN_BITS=VA-12`. |
| `CONFIG_HOST_PA_BITS` | `CFG_HOST_PA_BITS` | `PA_BITS` | `40, 48` | `40` | Host PA width (`8`-byte PTE/PDE entries only). Derived: `CFG_PPN_BITS=PA-12`. |
| — | — | `LINE_BYTES` / `LINE_SHIFT` | `32`/`5`, `64`/`6` | `32`/`5` | AMB cache-line width (`64`/`6` on KC705 / ASIC). |
| — | — | `DATA_W` | `64`, `512` | `64` | External AXI4 master `m_wdata`/`m_rdata` width (`512` on KC705 / ASIC). |
| — | — | `S_ID_W` / `S_LEN_W` | `4..12` / `4, 8` | `12` / `4` | Host AXI slave ID width and AxLEN width (4=AXI3, 8=AXI4). |
| `CONFIG_BOARD_LOCAL_DRAM` | `CFG_BOARD_LOCAL_DRAM` | `LOCAL_BASE`, `LOCAL_BYTES`, `WINDOW_BYTES`, `HOST_LIMIT` | `0`, `1` | `0` | `1` attaches the board's local DRAM as the local VRAM aperture: the board's range in the four parameters (nothing in `rtl/` reads `CFG_BOARD_LOCAL_DRAM`; board wrapper sets the four parameters, e.g. KC705: `0x8000_0000`, `1 GiB`, `64 MiB` BAR2, `HOST_LIMIT=0x8000_0000`). |

### 2.2 Shader Unit (SU) Parameters

| `CONFIG_*` | `` `define CFG_* `` | `atg_top` Parameter | Valid Values | Default | Notes |
| --- | --- | --- | --- | --- | --- |
| `CONFIG_SU_NPHYS` | `CFG_SU_NPHYS` | `SU_NPHYS` | `4, 8, 16, 32` | `8` | Physical SIMD lanes per SU (`32 / NPHYS` cycles/inst). |
| — | `CFG_SU_GRP_W` | `SU_GRP_W` | `1, 2, 3` | `2` | `max(1, log2(32 / SU_NPHYS))` (`1` for 32/16, `2` for 8, `3` for 4). |
| `CONFIG_SU_NWARPS` | `CFG_SU_NWARPS` | `SU_NWARPS` | `2, 4, 8` | `4` | Concurrent resident warp slots per SU (`SU_WARP_W = 2` or `3`). |
| `CONFIG_SU_NREGS` | `CFG_SU_NREGS` | `SU_NREGS` | `32, 64` | `32` | GPRs per thread (`r0..r62`). Reported in caps `Word 5[23:16]`. |
| `CONFIG_SU_ENABLE_FP16` | `CFG_ENABLE_FP16` | `SU_PACKED` | `0, 1` | `1` (`0` bare) | Packed FP16x2 arithmetic (`EXT_CAP_FEATURE[28]`, `DEVICE_CAPS[6]`). `SU_PK_SHARED=0`. |
| `CONFIG_SU_ENABLE_SUBGROUP` | `CFG_ENABLE_SUBGROUP` | `SU_SUBGROUP` | `0, 1` | `1` (`0` bare) | Optional `shfl`/`vote`/`ballot` (`EXT_CAP_FEATURE[29]`). `SUBGROUP_BASIC` is always enabled in 1.1. |
| `CONFIG_SU_ENABLE_SFU` | `CFG_ENABLE_SFU` | — | `0, 1` | `1` | Hardware SFU (`rcp`, `rsq`, `sin`, `cos`, `exp2`, `log2`, `fsqrt`). Mandatory `1` for GHCI. |
| `CONFIG_SU_LDS_KB` | `CFG_SU_LDS_KB` | `SU_LDS_BYTES` | `0, 1, 2, 4, 16` | `4` (`0` bare) | LDS bytes = `CFG_SU_LDS_KB * 1024`. Must be `>= 16` for `CAP_VK13_PROFILE`. |
| `CONFIG_SU_ENABLE_MESH` | `CFG_ENABLE_MESH` | `HAS_MESH` | `0, 1` | `0` | `VK_EXT_mesh_shader` (`DEVICE_CAPS[28]`). |
| — | — | `SU_SKIP_EMPTY`, `SU_VARY_WORDS`, `SU_SB_ENTRIES`/`SBE_W`, `SU_FRAG_RESERVE` | `0..1`, `16..64`, `4`/`2`, `1..2` | `1`, `64`, `4`/`2`, `1` | Empty-lane skip (`Makefile` never emits `CFG_SU_SKIP_EMPTY`), varying words (`>= 64` for `CORE1`), scoreboard, fragment reserve. |

### 2.3 Rasterizer (RX), Texture Unit (TU), ROP, Formats & Blitter

| `CONFIG_*` | `` `define CFG_* `` | `atg_top` Parameter | Valid Values | Default | Notes |
| --- | --- | --- | --- | --- | --- |
| `CONFIG_RX_ENABLE_MSAA` | `CFG_ENABLE_MSAA` | `RX_ENABLE_MSAA`, `MS4` | `0, 1` | `1` (`0` bare) | `0`: RX ignores the sample count and sample shading in `MS_CTRL`; `fs_centroid` and `SAMPLE_KILL[0]` still work. `MS4 = (CFG_ENABLE_MSAA != 0 && CFG_MSAA_SAMPLES == 4)`. `CAP_MSAA` is `1` only when `MS4 == 1` (`0` for 2-sample builds). |
| `CONFIG_RX_MSAA_SAMPLES` | `CFG_MSAA_SAMPLES` | `RX_MSAA_SAMPLES` | `1, 2, 4` | `4` (`1` bare) | Samples evaluated in parallel. |
| `CONFIG_RX_ENABLE_EARLY_Z` | `CFG_ENABLE_EARLY_Z` | `RX_ENABLE_EARLY_Z` | `0, 1` | `1` (`0` bare) | Hierarchical Hi-Z RAM (`atg_rx_hiz`; `hiz_cull` is tied to `0`). |
| `CONFIG_RX_COARSE_SCAN` | `CFG_COARSE_SCAN` | `RX_COARSE_SCAN` | `0, 1` | `1` (`0` bare) | 8x8 coarse tile traversal before fine scan. |
| `CONFIG_RX_ENABLE_CPOLY` | `CFG_RX_ENABLE_CPOLY` | `RX_ENABLE_CPOLY` | `0, 1` | `1` | Sutherland-Hodgman polygon clipper (`0` = lines and triangles that are not trivially accepted are dropped, §5.3). |
| `CONFIG_RX_ENABLE_POLYGON_MODE` | `CFG_RX_ENABLE_POLYGON_MODE` | `RX_ENABLE_POLYGON_MODE` | `0, 1` | `0` | `LINE` and `POINT` polygon modes (`Word 18[25]` `CAP_FILL_MODE_NON_SOLID`). Needs `HAS_RX` and `GHCI_MINOR == 1`. A tree without the circuit stops the elaboration at `1`. |
| — | — | `RX_ENABLE_MULTIVIEWPORT` | `0, 1` | `0` | Derived as `RX_ENABLE_MULTIVIEWPORT = (CFG_MAX_VIEWPORTS > 1)` (`Makefile` never emits `CFG_ENABLE_MULTIVIEWPORT`). |
| `CONFIG_TU_ENABLE_BC` | `CFG_ENABLE_BC` | `TU_ENABLE_BC` | `0, 1` | `0` (`1` bare) | BC1–BC5 block decompression (`GhciFormat` `0x80..0x8B`, `EXT_CAP_FMT0[4:0]`); requires `CFG_TU_ENABLE_FFILT == 1`, otherwise capability and `FMT` bits are `0`. |
| `CONFIG_TU_ENABLE_BC6H` | `CFG_ENABLE_BC6H` | `TU_ENABLE_BC6H` | `0, 1` | `0` | BC6H (`0x8C..0x8D`, `EXT_CAP_FMT0[5]`); requires `CFG_ENABLE_BC == 1`. The decoder is not complete (no mode, partition, endpoint or weight decode), so the values are wrong. |
| `CONFIG_TU_ENABLE_BC7` | `CFG_ENABLE_BC7` | `TU_ENABLE_BC7` | `0, 1` | `0` | BC7 (`0x8E..0x8F`, `EXT_CAP_FMT0[6]`); requires `CFG_ENABLE_BC == 1`. The decoder is not complete (every block is read as mode 6), so the values are wrong. |
| `CONFIG_TU_ENABLE_ETC2` | `CFG_ENABLE_ETC2` | `HAS_ETC` | `0, 1` | `0` | ETC2/EAC (`GhciFormat` `0x90..0x99`); requires `CFG_TU_ENABLE_FFILT == 1`. |
| `CONFIG_TU_ENABLE_ANISO` | `CFG_ENABLE_ANISO` | `TU_ENABLE_ANISO` | `0, 1` | `0` (`1` bare) | Up to 16x EWA anisotropic filtering (`atg_tu_aniso`). |
| `CONFIG_TU_ENABLE_SEAMLESS_CUBE` | `CFG_ENABLE_SEAMLESS_CUBE` | `TU_ENABLE_SEAMLESS_CUBE` | `0, 1` | `0` (`1` bare) | Seamless cube-map edge interpolation. |
| `CONFIG_TU_ENABLE_ARRAY` | `CFG_ENABLE_ARRAY` | `HAS_TEX_ARRAY` | `0, 1` | `0` (`1` bare) | 1D/2D texture arrays. |
| `CONFIG_TU_ENABLE_TRILINEAR` | `CFG_ENABLE_TRILINEAR` | `HAS_TEX_TRILINEAR` | `0, 1` | `1` | Mipmap trilinear filtering. |
| `CONFIG_TU_ENABLE_BILINEAR` | `CFG_TU_ENABLE_BILINEAR` | `TU_BILINEAR` | `0, 1` | `1` (`0` bare) | 4-texel bilinear footprint. |
| `CONFIG_TU_ENABLE_MIPMAP` | `CFG_TU_ENABLE_MIPMAP` | `HAS_TEX_MIPMAP` | `0, 1` | `0` | Mipmap enable in `atg_tu`. |
| `CONFIG_TU_ENABLE_3D_CUBE` | `CFG_ENABLE_3D_CUBE` | `HAS_TEX_3D_CUBE` | `0, 1` | `0` (`1` bare) | 3D & Cube map addressing (`EXT_CAP_FMT0[21]` also requires `SEAMLESS_CUBE`). |
| `CONFIG_TU_L1_BANKS` / `CACHE_KB` | `CFG_TU_L1_BANKS` / `CACHE_KB` | —, `TU_L1_CACHE_KB` | `1,2,4` / `2,4,8,16` | `4` / `8` | Texture L1 cache banks and capacity (KB). |
| `CONFIG_TU_ENABLE_FFILT` | `CFG_TU_ENABLE_FFILT` | `HAS_FFILT`, `TU_NEAREST_ONLY`, `TU_ONE_TAP` | `0, 1` | `0` (`1` menuconfig) | FP32 filter path (`atg_tu_ffilt`; `HAS_FFILT` drives `DEVICE_CAPS[25]` `CAP_TEX_FFILT` and `EXT_CAP_FMT0[11:10]`); `TU_NEAREST_ONLY=0`, `TU_ONE_TAP=0` default. |
| `CONFIG_FMT_ENABLE_SRGB/RGB565` | `CFG_FMT_ENABLE_*` | `HAS_FMT_SRGB`, `HAS_FMT_RGB565` | `0, 1` | `1/1` | Format family enables. `SRGB = 0` clears every bit of the sRGB formats, compressed ones and scanout included; `RGB565 = 0` clears `0x01..0x03`. The bits of the 16- and 32-bit float formats follow `HAS_FFILT`, `HAS_ROP_FBLEND`, and `HAS_ROP_PACK` (§5.7). |
| `CONFIG_FMT_ENABLE_DEPTH24_S8/DEPTH32F/DEPTH16` | `CFG_FMT_ENABLE_DEPTH*` | `ROP_ENABLE_DEPTH*` | `0, 1` | `1/0/1` | Depth/stencil format enables: `0x71` and `0x74` follow `DEPTH24_S8`, `0x72` follows `DEPTH32F`, `0x70` follows `DEPTH16`. An option that is `0` clears every bit of its formats. `0x73` needs `ROP_STENCIL` and `FMT_ENABLE_STENCIL8`, `0x75` needs `DEPTH32F`, `ROP_STENCIL`, and `FMT_ENABLE_DEPTH32F_S8`, and the `DEPTH_STENCIL` bit of `0x74` needs `ROP_STENCIL` in addition to `DEPTH24_S8`. `CFG_VK13_PROFILE` does not set these options; a build of the profile must set `DEPTH32F = 1`. |
| `CONFIG_FMT_ENABLE_DEPTH32F_S8` | `CFG_FMT_ENABLE_DEPTH32F_S8` | `ROP_ENABLE_DEPTH32F_S8` | `0, 1` | `0` | `D32_SFLOAT_S8_UINT` (`0x75`). Needs `FMT_ENABLE_DEPTH32F`, `ROP_STENCIL`, `GHCI_MINOR == 1`, and 64-byte lines. A tree without the circuit stops the elaboration at `1`. |
| `CONFIG_FMT_ENABLE_STENCIL8` | `CFG_FMT_ENABLE_STENCIL8` | `ROP_ENABLE_STENCIL8` | `0, 1` | `0` | `S8_UINT` (`0x73`). Needs `ROP_STENCIL` and `GHCI_MINOR == 1`. A tree without the circuit stops the elaboration at `1`. |
| `CONFIG_ROP_STENCIL` | `CFG_ROP_STENCIL` | `ROP_STENCIL` | `0, 1` | `1` (`0` for `asic`) | Stencil test and stencil writes. The board tops pass `ROP_STENCIL = 1`, `atg_top` alone has `0`, and nothing in `rtl/` reads `CFG_ROP_STENCIL`, so only the default can be chosen. |
| `CONFIG_ROP_ENABLE_FBLEND` / `PACK` | `CFG_ROP_ENABLE_FBLEND` / `PACK` | `HAS_ROP_FBLEND`, `HAS_ROP_PACK` | `0, 1` | `1` / `1` | Float blend & Path 2 integer/float packing. |
| `CONFIG_ROP_DUAL_SOURCE` / `LOGICOP` | `CFG_ROP_*` | `ROP_DUAL_SOURCE`, `ROP_ENABLE_LOGICOP` | `0, 1` | `0/0` | `atg_cp_caps` hardcodes `EXT_CAP_FEATURE[10]` (`FAST_CLEAR`) to `0`. |
| `CONFIG_ROP_MRT_COUNT` | `CFG_ROP_MRT_COUNT` | `MRT_COUNT` | `1..8` | `1` | Simultaneous MRTs (`>= 4` for `CAP_VK13_PROFILE`). |
| `CONFIG_BLT_ENABLE_SCALE/BLEND/TILE` | `CFG_BLT_ENABLE_*` | `BLT_SCALE`, `BLT_BLEND`, `BLT_TILE` | `0, 1` | `1/1/1` | Blitter blend-over, 4x4 tile/untile (`BLT_SCALE` enables CP firmware scaled `CMD_BLIT` and `EXT_CAP_FEATURE[31]`). |

### 2.4 CP, MMU, Memory Hierarchy & Display Parameters

| `CONFIG_*` | `` `define CFG_* `` | `atg_top` Parameter | Valid Values | Default | Notes |
| --- | --- | --- | --- | --- | --- |
| `CONFIG_CP_AUTONOMOUS_MMU` | `CFG_CP_AUTONOMOUS_MMU` | `HAS_HW_WALKER` | `0, 1` | `1` (`0` bare) | `1` = `CAP_MMU=1` (`atg_mmu` + `am_mmu_bridge`). |
| `CONFIG_CP_USE_RV32_CORE` | `CFG_CP_USE_RV32_CORE` | `HAS_CPU` | `0, 1` | `1` (`0` bare) | `atg_cpu` RV32IM firmware core (`CPU_IMEM_WORDS`, `CPU_DMEM_WORDS`). |
| `CONFIG_CP_ENABLE_INDIRECT_DRAW` | `CFG_CP_ENABLE_INDIRECT_DRAW` | `HAS_INDIRECT_DRAW` | `0, 1` | `0` | Indirect draw support (`1` in `atg3-gfx-asic.mk`; requires `HAS_CPU = 1`). |
| `CONFIG_CP_ENABLE_SECONDARY_RING` | `CFG_CP_ENABLE_SECONDARY_RING` | `HAS_SECONDARY_RING` | `0, 1` | `0` | Secondary command buffer ring (`HAS_CPU = 1`). |
| `CONFIG_MC_ENABLE_PROT` | `CFG_MC_ENABLE_PROT` | `HAS_PROT` | `0, 1` | `0` (`1` menuconfig) | Active only when `PROT = HAS_PROT && HAS_CPU && !HAS_HW_WALKER && (LOCAL_BYTES == 0)` (`CAP_PROT` uses this same expression; UMA-only). |
| — | — | `PROT_SLOTS`, `PROT_GRANTS`/`GIDX_W`, `PROT_PLB`/`PLB_W` | `31`, `8,64`/`3,6`, `4,16`/`2,4` | `31`, `8`/`3`, `4`/`2` | `PROT` table slots, Grant CAM entries, PLB lines. |
| `CONFIG_MC_L2_CACHE_KB` / `WAYS` | `CFG_MC_L2_CACHE_KB` / `WAYS` | `HAS_L2`, `L2_WAYS`, `L2_SET_W` | `0,4,8,16,32,64,128,256` / `4, 16` | `64` / `4` (`16` for `atg_top` alone) | Shared L2 cache (`atg_mc_l2` implements 4-way and 16-way Tree-PLRU; `2` and `8` are unsupported). `L2_SET_W = clog2(KB * 1024 / (LINE_BYTES * L2_WAYS))`. |
| `CONFIG_DC_MODE` | `CFG_DC_MODE` | `DC_MODE` | `FIXED_640x480` (`0`), `FIXED_1280x720` (`1`), `FIXED_1920x1080` (`2`), `FREE_1280x720` (`3`), `FREE_1920x1080` (`4`) | `FIXED_640x480` (`FREE_1920x1080` for `asic`) | Display modes (§5.9). |
| `CONFIG_DC_CURSOR` | `CFG_DC_CURSOR` | `DC_CURSOR` | `NONE` (`0`), `1BIT` (`1`), `ALPHA` (`2`) | `1BIT` (`ALPHA` for `asic`) | Cursor (`plane 1`): `1BIT` = `CAP_DISP_CURSOR_MONO`, `ALPHA` = `HAS_CURSOR` (BGRA8). |
| `CONFIG_DC_LANES` | `CFG_DC_LANES` | `DC_LANES` | `0, 1` | `1` | NV12 video underlay (`CAP_DISP_UNDERLAY`). Needs `NUM_DC = 1`. |
| `CONFIG_DC_LANE_BLEND` | `CFG_DC_LANE_BLEND` | `DC_LANE_BLEND` | `NONE` (`0`), `ALPHA` (`1`) | `NONE` (`ALPHA` for `asic`) | How the alpha of the primary plane acts on the underlay: `NONE` selects one of the two, `ALPHA` mixes them. Needs `DC_LANES = 1`. |
| `CONFIG_DC_LANE_STRETCH` | `CFG_DC_LANE_STRETCH` | `DC_LANE_STRETCH` | `0, 1` | `0` (`1` for `asic`) | Scaling of the underlay. Needs `DC_LANES = 1`. A tree without the circuit of a value of these five options stops the elaboration at that value. |
| — | — | `DC_FIFO_LOG2`, `DC_HAS_I2C`, `DC_PX_FMT`, `DC_TEST_MODE`, `DC_TMDS_SCRAMBLE`, `DC_HAS_SENSE`, `DC_PCLK_KHZ`, `DC_MAX_PCLK_KHZ` | `11`, `0/1`, `0/1`, `0/1`, `0/1`, `0/1`, `25000..148500`, `25000..148500` | `11`, `0`, `0`, `0`, `0`, `0`, `25200`, `25200` | Given by the board top, not by the configuration. `DC_PCLK_KHZ` is the frequency the board makes for a `FIXED_*` mode, `DC_MAX_PCLK_KHZ` the highest one for `FREE_*`. `FREE_*` needs `DC_HAS_I2C = 1`. |

### 2.5 GHCI 1.1 / Vulkan 1.3 Configuration Additions

Full-feature GHCI 1.1 / Vulkan 1.3 presets (`config/base/atg3-gfx-asic.mk`, and any build with `CFG_VK13_PROFILE == 1`) set `GHCI_MINOR = 1` (`GHCI_VERSION = 0x00010001`, `BLOCK_INFO[15:0] = 2`, `FMT2_FIRST_REG != 0`, `CAP_DWORDS = FMT2_FIRST_REG + 2 * FMT_COUNT`) and enable all GHCI 1.1 Baseline (`ghci-1.1.md` §16.1) options unconditionally. To fit the area and resources of the **XCKU5P FPGA**, the GHCI 1.1 baseline functions are individual `CONFIG_ENABLE_*` / `CFG_ENABLE_*` build options so trimmed/minimal presets (`atg3-gfx-vk10-fpga-xcku5p.mk`, `atg3-compute-asic.mk`) can set them to `0`; any build that disables a §16.1 Baseline option sets `GHCI_MINOR = 0` (`GHCI_VERSION = 0x00010000`, `BLOCK_INFO[15:0] = 1`, `FMT2_FIRST_REG = 0`, `Word 18[26:0] = 0`, `CAP_DWORDS = 32 + FMT_COUNT`), so a driver never assumes 1.1 Baseline features are present.
- **Exact `GHCI_MINOR == 1` Condition**: `GHCI_MINOR == 1` iff `CONFIG_ENABLE_EDS == 1`, `CONFIG_ENABLE_DISPATCH_BASE == 1`, `CONFIG_ENABLE_TEXEL_BUFFER == 1`, `CONFIG_ENABLE_DS_RESOLVE == 1` (when `CAP_MSAA == 1`), `CONFIG_ENABLE_OPT_STORAGE_IMAGE == 1`, `CONFIG_ENABLE_SEPARATE_DS_LAYOUTS == 1`, and the early-fragment-test path (`PSO.dw15[20:19]`) is enabled (`Word 18[4]` and `Word 18[5]` may be `0` on a valid `GHCI_MINOR == 1` device, when `VA_BITS <= 32` and when `CAP_INDIRECT_DRAW == 0`). When `GHCI_MINOR == 1`, `Word 18[4] == (NSU > 0 && VA_BITS > 32)`, `Word 18[5] == DEVICE_CAPS[3]` (`CAP_INDIRECT_DRAW`), and (when `NSU > 0`) `Word 18[6,7,8,9,23,26] == 1`.
- **`GHCI_MINOR == 0` Rules**: A build with `GHCI_MINOR == 0` has no L2 (`HAS_L2 == 0`) or has `LOCAL_BYTES != 0` (`ghci-1.1.md` §11.2), and reports `Word 4[8] = 0`, `Word 5[31:24] = 0`, `Word 18[26:0] = 0`, `FMT_COUNT = 160`, `FMT2_FIRST_REG = 0` (`Word 18[30:27]` report what the build has, for either minor version); packets `0x2F` and `0x38` raise `INVALID_OP`, and `PSO.dw15[20] == 1` raises `INVALID_OP` at `CMD_BIND_PIPELINE`. With `GHCI_MINOR == 0`, buffer device addresses, the indirect draw count and separate depth/stencil layouts are reported as `0` in `Word 18`; the functions stay as on a GHCI 1.0 device (`ghci-1.1.md` §16.1). (`TERMINATE_INVOCATION` / `DEMOTE_HELPER` map to base `kill` and `MIRROR_CLAMP_TO_EDGE` is `address_mode == 4` from GHCI 1.0, so they remain implemented when `NSU > 0` / `HAS_TU`.)
- **ASTC / BC Gate**: `CONFIG_ENABLE_ASTC` (and `CONFIG_TU_ENABLE_BC`) require `CFG_TU_ENABLE_FFILT == 1`; otherwise their capability and `FMT` bits are `0`. `CONFIG_TU_ENABLE_BC6H` and `CONFIG_TU_ENABLE_BC7` also require `CONFIG_TU_ENABLE_BC`. A build without BC6H or BC7 reports `EXT_CAP_FMT0[5]` or `[6]` and the `FMT` words of that format as `0`, and a descriptor of the format raises `GHCI_FAULT_KIND_INVALID_OP`; such a build does not have the BC family (`EXT_CAP_FMT0[6:0] == 0x7F`).

| `CONFIG_*` | `` `define CFG_* `` | `CMD_QUERY_CAPS` Mapping | `config/base/atg3-gfx-asic.mk` | `config/base/atg3-compute-asic.mk` |
| --- | --- | --- | --- | --- |
| `CONFIG_GHCI_MINOR` (or derived) | `CFG_GHCI_MINOR` | `GHCI_VERSION = 0x00010000 \| GHCI_MINOR` (`1` iff all §16.1 Baseline options `== 1`, else `0`) | `1` | `0` |
| `CONFIG_VK13_PROFILE` | `CFG_VK13_PROFILE` | `Word 18[0]` `CAP_VK13_PROFILE` | `1` | `0` |
| `CONFIG_MAX_VIEWPORTS` | `CFG_MAX_VIEWPORTS` | `Word 15[7:4]` `MAX_VIEWPORTS_M1` (option `1..16`, field `value - 1`) | `16` | `1` |
| `CONFIG_MAX_FB_LAYERS` | `CFG_MAX_FB_LAYERS` | `Word 31[27:16]` `MAX_FB_LAYERS_M1` (option `1..4096`, field `value - 1`) | `256` | `1` |
| `CONFIG_ENABLE_EDS` | `CFG_ENABLE_EDS` | Extended Dynamic State 1 & 2 (`0x24..0x26`) | `1` | `0` |
| `CONFIG_ENABLE_DISPATCH_BASE` | `CFG_ENABLE_DISPATCH_BASE` | `CMD_DISPATCH_BASE` (`0x2F`) | `1` | `0` |
| `CONFIG_ENABLE_TEXEL_BUFFER` | `CFG_ENABLE_TEXEL_BUFFER` | `FMT[id].BUFFER[18]` `UNIFORM_TEXEL_BUFFER` | `1` | `0` |
| `CONFIG_ENABLE_DS_RESOLVE` | `CFG_ENABLE_DS_RESOLVE` | `GhciRenderPassDescExt.depth_stencil_resolve` | `1` | `0` |
| `CONFIG_ENABLE_OPT_STORAGE_IMAGE` | `CFG_ENABLE_OPT_STORAGE_IMAGE` | `FMT[id].OPTIMAL[8],[5]` (linear-backed) | `1` | `0` |
| `CONFIG_ENABLE_SYNC2` | `CFG_ENABLE_SYNC2` | `Word 18[1]` `CAP_SYNC2` (`CMD_BARRIER2` `0x38`) | `1` | `0` |
| `CONFIG_ENABLE_DEPTH_BOUNDS` | `CFG_ENABLE_DEPTH_BOUNDS` | `Word 18[2]` `CAP_DEPTH_BOUNDS` | `1` | `0` |
| `CONFIG_ENABLE_DYNAMIC_RENDERING` | `CFG_ENABLE_DYNAMIC_RENDERING` | `Word 18[3]` `CAP_DYNAMIC_RENDERING` | `1` | `0` |
| *(derived: `NSU > 0`, `VA_BITS > 32`)* | — | `Word 18[4]` `CAP_BUFFER_DEVICE_ADDRESS` | `1` | `0` |
| *(derived: `CAP_INDIRECT_DRAW`)* | — | `Word 18[5]` `CAP_DRAW_INDIRECT_COUNT` | `1` | `0` |
| *(derived: `NSU > 0`)* | — | `Word 18[6]` `CAP_MIRROR_CLAMP_TO_EDGE` (GHCI 1.0 base) | `1` | `0` (reads `0` when `GHCI_MINOR == 0`; base feature present when `HAS_TU`) |
| `CONFIG_ENABLE_SEPARATE_DS_LAYOUTS` | `CFG_ENABLE_SEPARATE_DS_LAYOUTS` | `Word 18[7]` `CAP_SEPARATE_DS_LAYOUTS` | `1` | `0` |
| *(derived: `NSU > 0`)* | — | `Word 18[8]` `CAP_SHADER_TERMINATE_INVOCATION` (base `kill`) | `1` | `0` (reads `0` when `GHCI_MINOR == 0`; base `kill` present when `NSU > 0`) |
| *(derived: `NSU > 0`)* | — | `Word 18[9]` `CAP_SHADER_DEMOTE_HELPER` (base `kill`) | `1` | `0` (reads `0` when `GHCI_MINOR == 0`; base `kill` present when `NSU > 0`) |
| *(derived: `NSU > 0`)* | — | `Word 18[26]` `CAP_LOAD_EXEC` (`lw.x`, `ld.64.x`, `texf.x`) | `1` | `0` (reads `0` when `GHCI_MINOR == 0`, where the three encodings raise `INVALID_OP`) |
| `CONFIG_ENABLE_STORAGE_16BIT` | `CFG_ENABLE_STORAGE_16BIT` | `Word 18[10]` `CAP_STORAGE_16BIT` | `1` | `0` |
| `CONFIG_ENABLE_STORAGE_8BIT` | `CFG_ENABLE_STORAGE_8BIT` | `Word 18[11]` `CAP_STORAGE_8BIT` | `1` | `0` |
| `CONFIG_ENABLE_SHADER_INT8` | `CFG_ENABLE_SHADER_INT8` | `Word 18[12]` `CAP_SHADER_INT8` | `1` | `0` |
| `CONFIG_ENABLE_INT64_ATOMIC` | `CFG_ENABLE_INT64_ATOMIC` | `Word 18[13]` `CAP_SHADER_INT64_ATOMIC` | `1` | `0` |
| `CONFIG_ENABLE_INT_DOT_PRODUCT` | `CFG_ENABLE_INT_DOT_PRODUCT` | `Word 18[14]` `CAP_SHADER_INT_DOT_PRODUCT` | `1` | `0` |
| `CONFIG_ENABLE_ASTC` | `CFG_ENABLE_ASTC` | `Word 4[8]` `CAP_ASTC` (the decoder is not complete) | `0` | `0` |
| `CONFIG_ENABLE_ASTC_HDR` | `CFG_ENABLE_ASTC_HDR` | `Word 18[15]` `CAP_ASTC_HDR` (requires `CAP_ASTC=1`; the decoder is not complete) | `0` | `0` |
| `CONFIG_ENABLE_SAMPLER_MINMAX` | `CFG_ENABLE_SAMPLER_MINMAX` | `Word 18[16]` `CAP_SAMPLER_MINMAX` | `1` | `0` |
| `CONFIG_ENABLE_SAMPLER_YCBCR` | `CFG_ENABLE_SAMPLER_YCBCR` | `Word 18[17]` `CAP_SAMPLER_YCBCR` | `1` | `0` |
| `CONFIG_ENABLE_INLINE_UNIFORM_BLOCK` | `CFG_ENABLE_INLINE_UNIFORM_BLOCK` | `Word 18[18]` `CAP_INLINE_UNIFORM_BLOCK` | `1` | `0` |
| `CONFIG_ENABLE_ZERO_INIT_WG_MEM` | `CFG_ENABLE_ZERO_INIT_WG_MEM` | `Word 18[19]` `CAP_ZERO_INIT_WORKGROUP_MEM` | `1` | `0` |
| `CONFIG_ENABLE_MULTIVIEW` | `CFG_ENABLE_MULTIVIEW` | `Word 18[20]` `CAP_MULTIVIEW` | `1` | `0` |
| `CONFIG_ENABLE_PROTECTED_MEMORY` | `CFG_ENABLE_PROTECTED_MEMORY` | `Word 18[21]` `CAP_PROTECTED_MEMORY` (requires `CAP_MMU == 1 && LOCAL_BYTES != 0`; `0` otherwise) | `1` (`0` if UMA) | `0` |
| `CONFIG_ENABLE_VULKAN_MEMORY_MODEL` | `CFG_ENABLE_VULKAN_MEMORY_MODEL` | `Word 18[22]` `CAP_VULKAN_MEMORY_MODEL` | `1` | `0` |
| *(derived: `NSU > 0`)* | — | `Word 18[23]` `CAP_SUBGROUP_SIZE_CONTROL` (fixed 32-lane warp) | `1` | `0` (reads `0` when `GHCI_MINOR == 0`; fixed 32-lane warp when `NSU > 0`) |
| `CONFIG_ENABLE_DISP_PROTECTED` | `CFG_ENABLE_DISP_PROTECTED` | `Word 18[24]` `CAP_DISP_PROTECTED` (requires `CAP_DISP && CAP_PROTECTED_MEMORY`; fixed `0` in ATG3) | `0` | `0` |
| `CONFIG_RX_ENABLE_POLYGON_MODE` (§2.3) | `CFG_RX_ENABLE_POLYGON_MODE` | `Word 18[25]` `CAP_FILL_MODE_NON_SOLID` (needs `HAS_RX`) | `0` | `0` |
| `CONFIG_ENABLE_NON_UNIFORM_TEX_IDX` | `CFG_ENABLE_NON_UNIFORM_TEX_IDX` | `Word 26[20]` `CAP_NON_UNIFORM_TEX_IDX` | `1` | `0` |
| *(none)* | — | `Word 26[25:21]` `CONST_BANK_LOG2` | `0` | `0` (the constant bank of a Shader Unit has 512 words; `lwc` addresses wrap there) |
| *(none)* | — | `Word 18[27]` `CAP_LOAD_CONST_BUFFER`, `Word 18[28]` `CAP_CONST_BASE` | `0` | `0` (no `CMD_LOAD_CONST_BUFFER`, no constant base and no `lwc.rel`) |

**Derived Invariants**:
- `CORE1 = (HAS_VF != 0) && (HAS_RX != 0) && (HAS_ROP != 0) && (HAS_TU != 0) && (NSU != 0) && (SU_VARY_WORDS >= 64)`.
- `CAP_VK13_PROFILE == 1` requires: `NUM_SU >= 1`, `CAP_GSI1 == 1`, `CAP_BLT == 1`, `CAP_BLT_TILE == 1`, `CAP_INDIRECT_DRAW == 1`, `CAP_MSAA == 1`, `CAP_ROP_PACK == 1`, `CAP_TEX_FFILT == 1`, `CAP_SRGB == 1`, `CAP_FFILT_FP16 == 1`, `CAP_TU_BILINEAR == 1`, `CAP_TEX_ARRAY == 1`, `CAP_TEX_3D == 1`, `CAP_TEX_CUBE == 1` (`EXT_CAP_FMT0[21]`, requires `HAS_TEX_3D_CUBE && HAS_SEAMLESS_CUBE`), `CAP_TEX_TRILINEAR == 1`, `CAP_CLIP_POLY == 1`, at least one compressed family (all of BC1–BC7, `EXT_CAP_FMT0[6:0] == 0x7F`; ETC2; or ASTC), the format options `CFG_FMT_ENABLE_RGB565`, `CFG_ROP_ENABLE_FBLEND`, `CFG_FMT_ENABLE_DEPTH16`, `CFG_FMT_ENABLE_DEPTH32F`, and `CFG_FMT_ENABLE_DEPTH24_S8` with `ROP_STENCIL == 1`, `VA_BITS >= 32`, `SU_NWARPS >= 4`, `CAP_MULTIVIEW == 1`, `CAP_SEPARATE_DS_LAYOUTS == 1`, depth/stencil resolve with all four modes (`NONE`, `SAMPLE_ZERO`, `MIN`, `MAX`), `MAX_MIP_LEVELS >= floor(log2(max(MAX_TEX_EXTENT, MAX_TEX_DEPTH_3D))) + 1` (e.g. `MAX_MIP_LEVELS = 15` for `MAX_TEX_EXTENT = 16384`), `MAX_ARRAY_LAYERS_M1 >= 255`, `MAX_TEX_EXTENT >= 4096`, `MAX_TEX_DEPTH_3D >= 256`, `MAX_FB_LAYERS >= 256`, `MAX_FB_LAYERS_M1 <= MAX_ARRAY_LAYERS_M1`, `MAX_MRT >= 4`, `CAP_LDS_SIZE_KB >= 16`, `SUBGROUP_BASIC`, EDS 1/2, `CMD_DISPATCH_BASE`, `FMT2`, `OPTIMAL.STORAGE_IMAGE` / `UNIFORM_TEXEL_BUFFER`, and `tess_state_ext.domain_origin` (when `CAP_TESSELLATION == 1`). The normative list is `ghci-1.1.md` §16.2; a build that sets `CFG_VK13_PROFILE = 1` and violates any row is a configuration error.

---

## §3 Bus Widths, AXI4, & AMBA NoC Architecture

### 3.1 External AXI4 Interfaces

| Interface | Signal Group | Widths & Encoding | Notes |
| --- | --- | --- | --- |
| **Host Slave (`s_*`)** | `am_axi_regs` | Addr: `17` bits (`s_awaddr[16:0]`, `s_araddr[16:0]`), Data: `64` bits (`s_wdata[63:0]`, `s_wstrb[7:0]`, `s_rdata[63:0]`), ID: `S_ID_W` (`4` or `12`), Len: `S_LEN_W` (`4` AXI3 or `8` AXI4) | Maps BAR0 GHCI registers (`0x000..0x1FF`, `0x200..0xFFF` reserved) and optional windows. |
| **Memory Master (`m_*`)** | `am_axi_master` | Addr: `64` bits (`m_awaddr[63:0]`, `m_araddr[63:0]`, zero-extended from `MC_ADDR_W = PA_BITS`), Data: `DATA_W` (`64` or `512`), `m_wstrb[DATA_W/8-1:0]`, ID: `1` bit (`m_awid`, `m_arid`, `m_bid`, `m_rid`), Len: `8` bits (`m_awlen`, `m_arlen`), `m_awsize`/`m_arsize` (`3` bits), `m_awburst`/`m_arburst` (`2` bits) | `ID = 0` for local VRAM `[LOCAL_BASE, LOCAL_BASE + LOCAL_BYTES)`; `ID = 1` for host/PCIe memory. With `LOCAL_BYTES == 0`, every request uses `ID = 0`. One request is one aligned INCR burst of `LINE_BYTES * 8 / DATA_W` beats. The requests of one client stay in order across the two IDs. `OUTSTANDING_LOG2 = 2` (up to 4 outstanding per ID/direction). |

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
  - `C_EXT` / `C_DC`: A single `ROOT_CLIENT` port (`C_DC`) on `atg_mc` when `HAS_DISP=1` (when `NUM_DC > 1`, `atg_top` merges the `NUM_DC` `atg_dc` AMB ports via a round-robin `am_amb_mux` into `C_DC`), or `EXT_CLIENT` when `HAS_DISP=0 && EXT_CLIENT=1`. Because all DCs share `C_DC`, `RC`, `HIGH_MASK`, `QUIESCE_EXEMPT`, `KEEP_MASK`, `ROOT_SPLIT`, and `~((1 << RC) | 1)` cover all DCs automatically; their MMU/PROT side-band signals (`c_req_chk`, `c_req_tbl`, `c_req_slot`, `c_req_session`, `c_req_exec_type`, `c_req_prot`) are driven to `0`.
  - `C_SU`: Shader Units (`2 * NSU` clients for `D$` and `I$+const` when `!SU_NOC_ACTIVE`, or `SU_TRUNKS` trunks when `SU_NOC_ACTIVE=1`: `1` trunk for `NSU <= 4`, `2` for `NSU == 8`, `4` for `NSU in 16..64`, `8` for `NSU >= 128`).
- **AMB Client Port Signals**:
  - **Request (`AmbReq`)**: `c_req_valid` (1), `c_req_ready` (1), `c_req_write` (1), `c_req_line` (`LA_W = ADDR_W - LINE_SHIFT`, `UNIT_LA_W = UNIT_ADDR_W - LINE_SHIFT` before MMU), `c_req_be` (`LINE_BYTES`), `c_req_wdata` (`LINE_BYTES*8`), `c_req_tag` (8), `c_req_chk` (1), `c_req_tbl` (1), `c_req_slot` (6), `c_req_session` (4), `c_req_exec_type` (2: `0`=Read, `1`=Write, `2`=Exec), `c_req_nocache` (1: `COHERENT` / L2-bypass flag), `c_req_prot` (1: protected-session request tag from `am_mmu_bridge` or `C_CPU` DMA).
  - **Response (`AmbRsp`)**: `rsp_valid` (1, 1-cycle pulse, no backpressure), `rsp_write` (1), `rsp_tag` (8), `rsp_rdata` (`LINE_BYTES*8`), `rsp_error` (1), `rsp_nocache` (1: returned through `atg_mc`, SU NoC fabric, and `am_mmu_bridge` to `atg_su_dcache` so L1D does not allocate `COHERENT` lines).

### 3.3 NoC Interconnect Variants & Flit Encoding (`atg_mc_amb2rt`)

1. **`atg_mc_noc` (`SU_NOC_ACTIVE = (NSU > 0) && ((USE_NOC_FABRIC != 0) || (NSU > 2))`)**:
   - 2D Fat-Tree NoC with strict flop-to-flop boundaries (`am_skid` inside every `atg_rt2`/`atg_rt3`/`atg_rt4`).
   - `ROOT_CLIENT` (`DC`) uses dedicated root channel `s_*` (`route[0] = 0`).
   - Top `atg_rt4` (`u_rt_root`) merges: `c0` = Client 0 (`CP`, `PRIO=1`, 1 hop), `c1` = Fixed-Function subtree (`atg_noc_sub16`), `c2` = SU West trunk subtree (`atg_noc_sub16`), `c3` = SU East trunk subtree (`atg_noc_sub16`).
2. **`atg_mc_tree` (`!SU_NOC_ACTIVE`, default for `SYNTH_ASIC`, `SYNTH_KINTEX7`, and sim)**: 2-stage flat matrix crossbar + QoS arbiter (2-cycle roundtrip).
3. **`atg_mc_ring` (`!SU_NOC_ACTIVE` under `` `ifdef SYNTH_KINTEX_ULTRASCALE ``)**: Unidirectional registered token ring for non-root clients (`s_*` dedicated to `DC`).
4. **Header Flit (`atg_mc_amb2rt`)**:
   - `LAW = MC_ADDR_W - LINE_SHIFT`. `RW = HAS_ROOT + 6` with `atg_mc_noc`, else `max(1, TREE_L + HAS_ROOT)`. Route bit `0` is `0` for `ROOT_CLIENT`. The header sits in the low `EXTHW` bits of a 1-line flit (`FW = LINE_BYTES * 8`); upper bits are `0`.
   - `EXTHW = 22 + RW + LAW + LINE_BYTES + 7 + 10` bits:
     `{req_exec_type[1:0], req_session[3:0], CLIENT_HI[3:0], req_slot[5:0], req_tbl, req_be[LINE_BYTES-1:0], req_line[LAW-1:0], ROUTE[RW-1:0], CLIENT[7:0], req_tag[7:0], req_prot, req_nocache, req_chk, outside, req_write, PRIO}`.
   - Write requests send 1 header flit + 1 data flit (`t_req_last` on data); reads send 1 header flit (`t_req_last=1`).
   - Response flit (`RFW = LINE_BYTES * 8 + 11 + RW`, MSB-to-LSB): `{rdata[LINE_BYTES*8-1:0], route[RW-1:0], rsp_tag[7:0], rsp_nocache, rsp_error, rsp_write}`.
5. **Arbitration, QoS & Preemption**:
   - `HIGH_MASK` sets `PRIO = 1`, winning every router hop.
   - **DC Watermark Preemption**: `dc_urgent` (`|dc_urgent_v`, `px_fifo_count < 40%`, 819 words for 2048-word FIFO) holds all non-DC / non-CP leaves (`~((1 << RC) | 1)` when `c_req_valid[RC]` is high); `dc_panic` (`|dc_panic_v`, `px_fifo_count < 20%`, 409 words) additionally suppresses non-DC grant at the MC root for zero-bubble preemption.
   - **L2 Cache (`atg_mc_l2`)**: Configurable `HAS_L2` (`CFG_MC_L2_CACHE_KB` `0,4,8,16,32,64,128,256` KB, `L2_WAYS` `4` or `16` Tree-PLRU, `L2_SET_W = clog2(KB * 1024 / (LINE_BYTES * L2_WAYS))`). `MEM_CACHE_CFG` (Word 12): `[15:0]` (L2 KiB = `(L2_WAYS * (1 << L2_SET_W) * LINE_BYTES) >> 10`) and `[23:16]` (L2 ways) are `0` iff `HAS_L2 == 0`; `[27:24] = min(TU_L1_CACHE_KB, 15)` and `[31:28] = 8` (`atg_vf_fetch` fixed 8 entries per stream) remain populated even when `HAS_L2 == 0`.
   - **L2 Bypass Rules**: `atg_mc` computes `l2_req_nc = g_host || req_nocache || is_dc` (where `g_host` is a host address in a build with `LOCAL_BYTES != 0`), bypassing L2 (no lookup, no allocation, no snoop/invalidation of L2 lines; `atg_mc_l2` performs no speculative prefetch and allocates only on non-bypassing requests; driver L2 coherence rules follow `ghci-1.1.md` §11.5) when any of these holds: (a) CP PA-addressed accesses on Client 0 (**primary** ring fetch, `CMD_WAIT_FENCE` reads, `CMD_FENCE` writes, and `atg_cp_disp` PA reads/writes of `mode_pa`, `buf_pa`, `comp_pa`, `record_pa`, `dst_pa`, and `event_ring_pa` — `CP` drives `c_req_nocache = 1`), or `C_CPU` PA-addressed writes (`CMD_QUERY_CAPS`, `CMD_VM_QUERY_PT_MEM`, `CMD_WRITE_TIMESTAMP(flags[0]==1)`, completion/fault records — `C_CPU` drives `DMA_GO[19]` = `c_req_nocache = 1`), or protected-bitmap/`PROT_TABLE` accesses (`req_tbl == 1` or `atg_mc_prot` `client == 0xFF` walks); every other CP read or write of session memory—by hardware (`atg_cp_indirect`, secondary command buffers, indirect arguments, descriptor/PSO prefetches) or firmware (`C_CPU` page-table writes `DMA_GO[19]=0`, and `C_CPU` session GPU-VA accesses `DMA_GO[19]=PTE.C`)—follows the `COHERENT` bit of the page (and `atg_mmu_walker` reads use `l2_req_nc = g_host`); (b) `DC` scanout, underlay or cursor reads (`is_dc == 1`); (c) `g_host == 1`; (d) `COHERENT` page (`c_req_nocache == 1`).

### 3.4 L2 Control (`atg_mc_l2`)

| Request | Dirty lines | All lines afterwards | Completion |
| --- | --- | --- | --- |
| Reset (`mc_flush` in `S_RS_PULSE`) | discarded, never written back | invalid (synchronous flash-clear) | `S_RS_WAIT` waits for `mc_idle && l2_idle && !disp_reset_busy` before `S_RS_PULSE` (no pre-reset L2 write open on AXI; DC bypass reads stay outside `atg_mc_l2`'s FSM so scanout never delays `l2_idle`); `CTRL.RESET` self-clears after `STATE` replay and `l2_idle` |
| `HOST_FLUSH` / `FLUSH_L2` | written back | clean or invalid | after the last write response |
| `INVAL_L2` | written back, then discarded | invalid | after the last write response and the end of the scan |

On `mc_flush` in `S_RS_PULSE`, `atg_mc_l2` synchronously flash-clears all valid and dirty bits without issuing AXI writes (and never drops the reset clear if a DC bypass request is active, since DC bypasses L2). For `FLUSH_L2` and `INVAL_L2`, one clean-scan engine writes the dirty lines back and clears the valid bit of every line; `CMD_BARRIER flags[7]` and `CMD_BARRIER2 cache_flags[8]` start it. `INVAL_L2` is mandatory in every GHCI 1.1 build (`HAS_L2 == 0` -> no-op).

---

## §4 MMU Hardware Design (`CAP_MMU=1`) & Non-MMU `PROT` Implementation (`CAP_PROT=1`)

`BOOT_CAPS[1]` (`CAP_MMU`) and `BOOT_CAPS[2]` (`CAP_PROT`, mirrored in `DEVICE_CAPS[24]`) are mutually exclusive: `CAP_PROT == 1` is permitted only when `CAP_MMU == 0` and `LOCAL_BYTES == 0` (`MEM_VRAM_SIZE == 0`, UMA-only).

### 4.1 Hardware MMU (`CAP_MMU=1`, `HAS_HW_WALKER=1`)

- **Top-Level Integration**: `atg_mmu` + `atg_cp_mmu` + per-client `am_mmu_bridge` (`g_mmu_port[*].g_u.g_brg.u_brg`, placed on `MMU_NCLIENTS` unit clients: `BLT`, `VF`, `TU`, `ROP`, `ATOM`, `SU` trunks; `CP` (`0`), `CPU` (`C_CPU`), and `DC`/`EXT` (`C_EXT`) bypass the MMU).
- **Per-Client L1 TLB (`atg_tlb_l1`, instantiated inside `atg_mmu`)**:
  - 16-entry, **2-way set-associative** (`8 sets x 2 ways`), **1-cycle** combinational hit.
  - Tag: `{req_session[3:0], req_vpn[VPN_BITS-1:3]}`.
  - Data: `PPN[PPN_BITS-1:0]` + `flags[6:0]` (`[0]=V`, `[1]=R` [Read permission], `[2]=W`, `[3]=X`, `[4]=C` [`COHERENT`], `[5]=WC` [no hardware effect], `[6]=P` [`PROTECTED`]).
- **Shared L2 TLB (`atg_tlb_l2`)**:
  - 256-entry, **4-way set-associative** (`64 sets x 4 ways`), **2-cycle** hit latency, backed by `atg_ram64x1d_array`.
  - Tag: `{session_id[3:0], vpn[VPN_BITS-1:6]}`. Refills L1 on L2 hit.
- **Hardware Page Table Walker (`atg_mmu_walker`)**:
  - Walks `session_root_pt[session_id]` (`0..15` in `atg_mmu`) on L2 miss via `walker_mem_req_*` / `walker_mem_rsp_*` (MC key `MMU_WALK_KEY = 8'hFE`). Page-table writes by `atg_cpu` (`C_CPU`) and page-table reads by `atg_mmu_walker` both traverse `atg_mc` (and `atg_mc_l2` when `HAS_L2=1`) on the same memory path, so the walker never reads a stale entry.
  - **Table Levels & Entry Format**:
    - 8-byte entries only (`ENTRY_SHIFT = 3`, 9 bits/level): `LEVELS = 2` (`VA_BITS = 30`), `3` (`VA_BITS = 32`), or `4` (`VA_BITS = 40`, `VPN_BITS = 28`).
    - **PTE/PDE Bits**: `[0]=V` (Valid), `[1]=R` (Read permission, wire `pte_local`), `[2]=W` (Write), `[3]=X` (Execute), `[4]=C` (`COHERENT`), `[5]=WC` (no hardware effect), `[11:6]` = hardware session slot written by the firmware and ignored by the walker, `[PPN_BITS+11:12]=PPN`, `[56]=P` (`PROTECTED` on leaf PTEs). The walker never writes an entry; there are no dirty or accessed bits.
- **COHERENT Propagation**: `am_mmu_bridge` drives `c_req_nocache = 1` on `AmbReq` when `flags[4] == 1` (`COHERENT`), bypassing L2 in `atg_mc_l2`. `atg_mc` returns `rsp_nocache` in `RFW`, and the SU NoC fabric / `am_mmu_bridge` forwards `rsp_nocache = 1` with `AmbRsp` so unit L1D caches (`atg_su_dcache`), which sit before `am_mmu_bridge`, do not allocate `COHERENT` lines.
- **CP Control Interface (`atg_cp_mmu`, sub-bus `0x36..0x3F`)**:
  - `atg_cp` answers reads of `0x36 HW_BOOT_CAPS`, `0x3E HW_DEVICE_CAPS`, and `0x3F` (`{24'd0, UNITS}`); `atg_cp_mmu` decodes: `0x37 HW_MMU_FAULT_VA_HI`, `0x38 HW_MMU_SESSION` (`[3:0]` slot, `[8]` `OPEN` [slot active, `[31:16]` = session ID, `0` means the slot number], `[9]` `CLOSE`, `[10]` `PROTECTED` [latched into `sess_protected[slot]` on `OPEN`, cleared on `CLOSE` and `CTRL.RESET`]; a write with `[9:8] == 0` selects the slot for `0x39`/`0x3F`), `0x39 HW_MMU_ROOT_PT` (PPN low), `0x3A HW_MMU_FLUSH` (`[0]` trigger, `[1]` all, `[7:4]` session), `0x3B HW_MMU_INFLIGHT` (sum of all `am_mmu_bridge` in-flight counters), `0x3C HW_MMU_STATUS` (`RW1C`: `[0]` valid, `[4:1]` kind, `[8:5]` sess, `[12:9]` MMU client index [not MC client number], `[13]` write), `0x3D HW_MMU_FAULT_VA`, `0x3F HW_MMU_ROOT_PT_HI` (W). `atg_cp_mmu` supplies `SESSION_ACTIVE` (number of active slots `1..15`) and the session ID of client faults; a faulted slot leaves the count on `fault_session_clear`.
  - `CTRL.RESET` clears the session roots, all TLB entries, the active-session bits and IDs, `sess_protected[15:0]`, and `HW_MMU_STATUS`.
- **`CMD_BIND_SESSION` & Post-Reset Drain, Cache Invalidation & Scrub**:
  - On `CMD_BIND_SESSION` (before switching the active session for any session, regardless of `CAP_PROTECTED_MEMORY`) and after `CTRL.RESET` before the first start of any unit (even for Session 0 without `CMD_BIND_SESSION`; `atg_cp_mmu` initializes `r_resid_dirty` to `1` on `core_rst_n`, matching `atg_cp_prot`, so the hardware switch FSM automatically runs `drain_ok -> sw_inv -> scrub` before the first unit start `u_req[0]`), CP firmware drains all units (`drain_ok`) and `atg_cp_mmu` (via a `sw_inv` output ORed into `inv`, `occ_clear`, and `desc_inval`, matching `atg_cp_prot.sw_inv`) invalidates all unit caches (`TU`, `VF`, `ROP`, `SU` `I$`/`L1D`/`C$`, CP descriptor/PSO buffers) and the occlusion counter, and then asserts `scrub` until `scrub_busy == 0` (register file, LDS, constant bank, export buffer, `atg_su_pt`, `atg_su_lda`).
- **Fault Isolation**:
  - Translation misses/invalid PTEs raise `FAULT_PAGE_FAULT` (`kind = 9`); permission violations raise `FAULT_PERM_VIOLATION` (`kind = 10`); walker bus errors raise `FAULT_AXI_ERROR` (`kind = 5`).
  - Faulting requests are suppressed from reaching `atg_mc` / external AXI4. Client session faults (`0x0001..0xFFFE`) are logged to the fault log ring (`CMD_FAULT_LOG_SETUP`, `0x16`) via `GhciFaultRecord` without asserting `STATUS.FAULTED`.
- **GHCI 1.1 `CAP_PROTECTED_MEMORY` (`Word 18[21]`)**:
  - `CAP_PROTECTED_MEMORY == 1` requires `CAP_MMU == 1 && LOCAL_BYTES != 0` (discrete VRAM; `0` on UMA `LOCAL_BYTES == 0` and `0` when `CAP_PROT == 1`). `CMD_SESSION_OPEN.flags[0]` (`GHCI_SESSION_FLAG_PROTECTED`) marks a protected session; `CMD_VM_MAP.flags[5]` (`GHCI_VM_FLAG_PROTECTED`) marks protected VRAM pages. `PROTECTED` mappings must reside in local VRAM (outside `MEM_FW_VRAM`); host-visible/PCIe pages never have `P == 1` and protected sessions cannot write to host memory.
  - **MMU Check**: Leaf `PTE[56] = P` is carried by TLBs as `flags[6]`. `atg_cp_mmu` holds `sess_protected[15:0]`, set via `0x38 HW_MMU_SESSION[10]`. `am_mmu_bridge` drives `c_req_prot = sess_protected[sess]` (and for `C_ATOM`, treats atomic reads as writes so a protected session attempting an atomic on an unprotected page faults without reading) and raises `FAULT_PERM_VIOLATION` (`kind = 10`) for any access with `P == 1` from a session with `sess_protected[sess] == 0`, and for any write/atomic with `P == 0` from a session with `sess_protected[sess] == 1`.
  - **PA-Level Protected Structure in `atg_mc_prot`**: Active whenever `CAP_PROTECTED_MEMORY == 1`. `atg_mc_prot` maintains an in-VRAM 1-bit-per-4KiB-granule protected bitmap in `MEM_FW_VRAM` (cached in `atg_mc_prot`'s PLB, indexed by `(PA - LOCAL_BASE) >> 12`; writes to the bitmap range without `req_tbl = 1` are refused), programmed by CP firmware via sub-bus registers (`0x28..0x31, 0x33`; `0x32` is write-reserved for `atg_cpu_win.W_UOP_SELF` and `0x34..0x35` belong to `atg_cp`), and every bitmap access bypasses L2. `atg_mc_prot` refuses any request with `c_req_prot == 0` (including `CP` client 0 when not bound to a protected session, `C_CPU` untagged, and `DC`) to a protected PA, and refuses any write with `c_req_prot == 1` to an unprotected PA; non-DC refusals return `rsp_rdata = 0`, `rsp_error = 1`, and report `GHCI_FAULT_KIND_PERM_FAULT` (`kind = 10`; `DC` refusals never raise a CP fault per §5.9). CP hardware reads of protected session memory on client 0 (`atg_cp_indirect`, secondary command buffers, indirect args) drive `c_req_prot = sess_protected[bound_sess]` alongside `c_req_nocache = PTE.C` (§3.3). For a protected session, CP firmware sets `DMA_GO[20] = 1` (`c_req_prot = 1`) on every access made through the address space of that protected session (both reads and writes: `CMD_WRITE_MEM`, `CMD_WRITE_TIMESTAMP(flags[0]==0)`, query writes, indirect/secondary reads, and `ghci_sw_blit` / `ghci_sw_resolve` / `ghci_sw_copy_va` with destination also verified protected), while `DMA_GO[19]` (`c_req_nocache`) follows the page's `COHERENT` bit (§3.3); fence values, completion records, and fault records, which are written by physical address, are not tagged (`c_req_prot = 0`).
  - **Zeroing, L2 Ordering & Session-0 Scrub**: PA-level protected entries reset on POR `rst_n` only (not `core_rst_n`). `CMD_VM_MAP` never changes the contents of the pages; the `PROTECTED` status is set in memory (and its `atg_mc_prot` PLB entry invalidated) before `CMD_VM_MAP` retires. On `CMD_VM_UNMAP` and `CMD_SESSION_CLOSE` (when a page's **last** protected mapping is removed), and after `CTRL.RESET`, in this order: (1) the work of the session is drained; (2) the L2 lines of the pages are written back or discarded, and this has finished; (3) the pages are written with zero, with L2 bypassed (`DMA_GO[20] = 1`, `DMA_GO[19] = 1`), and the writes have completed; (4) the `PROTECTED` status is cleared, and no cached copy of it remains (`atg_mc_prot` PLB and TLB invalidated). The command retires after (4). After `CTRL.RESET`, the firmware reports that it runs (`CPFW_STATUS.STOPPED == 0` and `CPFW_STATUS[15:8] != 0`) **before** it zeroes retained protected pages; `atg_cp_ring` / `atg_cp_seq` holds primary-ring packet retirement (all classes, including class N) until `atg_cpu` signals `fw_prot_zero_done` (via sub-bus/control bit, with `wdt_hold = 1` during zeroing) so zeroing finishes via `C_CPU` physical DMA before `CMD_MMU_ENABLE` and **before the first packet of the primary ring retires** (`CTRL.RUN` to that first retirement takes at most **2,000 ms** worst-case across FPGA/ASIC, or **<= 50 ms** on ASIC). With `CAP_PROTECTED_MEMORY == 1`, `CMD_BIND_SESSION` cache invalidation and `scrub` also apply when the target is Session 0 (`slot 0`) and the data belongs to a protected session.

### 4.2 Non-MMU Physical Protection (`CAP_PROT=1`, `CAP_MMU=0`, `LOCAL_BYTES=0`)

Active when `PROT = (HAS_PROT != 0) && (HAS_CPU != 0) && (HAS_HW_WALKER == 0) && (LOCAL_BYTES == 0)`:
- **Hardware Components**: `atg_cp_prot` (CP side, HCR `0x1D0..0x1DF` `PROT_CAPS`, `PROT_TABLE_LO/HI`, `PROT_TABLE_BYTES`, sub-bus `0x28..0x33`) and `atg_mc_prot` (MC root grant: `atg_mc_plb` + `atg_mc_grant` CAM + `atg_mc_aper`).
- **`PROT_TABLE`**: Host-allocated 4 KiB-aligned table (`PROT_TABLE_BYTES = ceil((G1 - G0) / 4096) * 4096`, `G0 = aperture_base >> 12`, `G1 = ceil(aperture_limit / 4096)`), 1 byte per 4 KiB granule:
  - `byte[5:0]`: owning protection `slot` (`0` = Session 0 only unless `PUBLIC`; `1..PROT_SLOTS-1` = client slot).
  - `byte[6]`: read-only flag (`1` = writes refused).
  - `byte[7]`: public-read flag (`1` = readable by any slot; writes remain allowed if `owner_slot == slot && RO == 0`, refused otherwise).
  - Writes to `[tbase, tbase + PROT_TABLE_BYTES)` without `req_tbl=1` are refused (`PROT_FAULT`); `PROT_TABLE` accesses (`req_tbl == 1` and `atg_mc_prot` `client == 0xFF` walks) bypass L2, and `atg_mc_prot` PLB entries are invalidated when `PROT_TABLE` is updated.
  - `CAP_PROTECTED_MEMORY == 0` when `CAP_PROT == 1` (`CAP_PROTECTED_MEMORY == 1` requires `CAP_MMU == 1 && LOCAL_BYTES != 0` per §4.1). A checked request is also refused when the table is disabled or the granule is outside `[G0, G1)`. On `CMD_BIND_SESSION` / session switch and after `CTRL.RESET` before first unit start, `atg_cp_prot` follows the same drain + `sw_inv` cache invalidation + `scrub` rule as §4.1.
- **J (Judge) & P (Park) Pipeline in `atg_mc_prot`**:
  - Requests with `req_chk=1` enter **J** (1-cycle lookup of `atg_mc_plb` [`PROT_PLB` lines] and `atg_mc_grant` [`PROT_GRANTS` CAM entries] in parallel; `RMW_MASK` judges atomic-unit reads as writes).
  - On PLB + CAM miss, request moves to **P** and issues a line walk (`client = 0xFF`) to `tbase + (g - G0)` while other clients continue in A/J.
  - Per-client ordering is preserved (`A` waits if `J` or `P` holds the same client). Refused reads return `rsp_rdata = 0`, `rsp_error = 1`, and pulse `fault_prot = 1` (`GHCI_FAULT_KIND_PROT_FAULT = 6`).
- **Register Locking & Reset**:
  - `PROT_TABLE_LO/HI` is writable only in `IDLE` when no client session is open (`(st == S_IDLE) && !prot_sess_open`, where `prot_sess_open = (|tag_v[63:1]) || (n_slots != 0)`); otherwise raises `GHCI_FAULT_KIND_LOCKED_REG` (`7`). `PROT_TABLE_HI` takes effect with the next `PROT_TABLE_LO` write.
  - `CTRL.RESET` clears `PROT_TABLE_LO.ENABLE` (`bit 0`) to `0` at `S_RS_PULSE` while preserving `PROT_TABLE_LO[31:12]` and `PROT_TABLE_HI`.

---

## §5 Block-by-Block Microarchitecture Specifications

### 5.1 `CP` — Command Processor (`atg_cp`, `atg_cpu`, `atg_cp_disp`)

- **Host Interface & State**: 4 KiB BAR0 (`0x000..0x1FF` active HCR; `0x200..0xFFF` reserved). `atg_cp_ctl` implements `IDLE -> RUNNING -> HALTING -> HALTED / FAULTED / RESETTING`. `atg_cp_state` stores `STATE[0..767]` (`0x200..0x2FF` routed to `atg_tu` only). `atg_cp_caps` reports `CAPS`, `EXTCAP`, `PERF`, and `FMT`/`FMT2` tables; `FMT_COUNT` is `214` if Y'CbCr (`CAP_SAMPLER_YCBCR`), else `206` if ASTC HDR (`CAP_ASTC_HDR`), else `188` if ASTC (`CAP_ASTC`), else `160` (`CAP_DWORDS` is `674`, `650`, `596`, or `512` when `GHCI_MINOR == 1`, and the ROM depth in `atg_cp_caps` is `CAP_DWORDS` rounded up to a power of two; `r_idx` / `caps_index` is 10 bits wide when `CAP_DWORDS > 512`, else 9 bits). For every build with `HAS_TU && NSU > 0`, `atg_cp_caps` reports `MAX_MIP_LEVELS = 15` (with `MAX_TEX_EXTENT = 16384`; `1` when `MAX_TEX_EXTENT == 0`).
- **RV32IM Firmware (`atg_cpu`)**: `IMEM` up to `32768` words (128 KiB, `0x0000_0000..0x0001_FFFF`), `DMEM` up to `16384` words (64 KiB, `0x0002_0000..0x0002_FFFF`), control window `0xF000_0000..0xF000_00FF` (`PKT_*`, `UOP*`, `STATE_*`, `DMA_*`, `FW_STATUS`, `MBOX0..3`). Decodes class V packets (`CMD_BIND_PIPELINE`, `CMD_BEGIN_RENDER_PASS`, `CMD_VM_MAP`, `CMD_DISPATCH_BASE`, `CMD_BARRIER2`, etc.; `CMD_BIND_DESCRIPTOR_TABLE` `0x23` is handled by the sequencer `atg_cp_seq`).
- **Packet Classification & Length Checks (`atg_cp_ring` / `atg_cp_seq`)**:
  - The opcode recogniser accepts `0x38` (`CMD_BARRIER2`). `0x2F` and `0x38` are class V (firmware) packets.
  - Expected lengths in dwords: `0x24` = `1 + 6 * (count_m1 + 1)`, `0x25` = `1 + 4 * (count_m1 + 1)` with `count_m1 = header.flags[7:4]`; `0x29` = `8` when `flags[1] == 1`, else `7`; `0x2F` = `7`; `0x38` = `10`. The length comparator is at least 8 bits wide.
- **GHCI 1.1 Functions**:
  - `CMD_QUERY_CAPS` (`0x15`): Writes `min(dst_bytes, 4 * CAP_DWORDS)` bytes (`CAP_DWORDS` = `192` when `GHCI_MINOR == 0`, or `512`/`596`/`650`/`674` when `GHCI_MINOR == 1`). When `GHCI_MINOR == 1`: `Word 1 = {CAP_DWORDS, 16'd2}` (`CAP_DWORDS = FMT2_FIRST_REG + 2 * FMT_COUNT`), `Word 15[31:16] = FMT2_FIRST_REG = 32 + ((FMT_COUNT + 1) & ~1)`, `Word 15[7:4] = MAX_VIEWPORTS_M1`, `Word 18 = EXT_CAP_FEATURE2`, `Word 31[27:16] = MAX_FB_LAYERS_M1`. When `GHCI_MINOR == 0`: `Word 1 = {32 + FMT_COUNT, 16'd1}`, `FMT2_FIRST_REG = 0`, `Word 18 = {1'b0, EXT_CAP_FEATURE2[30:27], 27'd0}`, `Word 26[20] = 0`, `MAX_VIEWPORTS_M1 = 0`, `MAX_FB_LAYERS_M1 = 0`.
  - `CMD_SET_VIEWPORT` (`0x24`, `1+6N` dw) & `CMD_SET_SCISSOR` (`0x25`, `1+4N` dw): Variable-length via `header.flags` (`[3:0]` first, `[7:4]` `count_m1`, `[8]` `SET_COUNT`).
  - `CMD_SET_DYNAMIC_STATE` (`0x26`, 6 dw): Includes `0x05` (`DEPTH_BOUNDS`), `0x11` (`RASTER_EXT`), `0x12` (`PRIMITIVE_EXT`), `0x13` (`DEPTH_EXT`), `0x14` (`STENCIL_EXT`), `0x15` (`VERTEX_STRIDE`), `0x16` (`VIEWPORT_SCISSOR_COUNT`), `0x17` (`YCBCR_TABLE`, 16 × 64B).
  - `CMD_LOAD_CONST` (`0x2D`): Accepts `header.flags[0] == 1` (`INLINE_UNIFORM_BLOCK`) with `count_dwords` `1..64` (256B) when `CAP_INLINE_UNIFORM_BLOCK == 1`, and raises `KICK_ABSENT` when `0`; with `flags[0] == 0`, `count_dwords` is `1..32`; `flags[15:1] != 0`, out-of-range `count_dwords`, or `offset_dwords + count_dwords > 512` raises `INVALID_OP` (`header.dwords != 3 + count_dwords` raises `BAD_REG`).
  - `CMD_DISPATCH_BASE` (`0x2F`, 7 dw): Supplies `base_group_x/y/z` + `group_count_x/y/z`; validates `(uint64_t)base + count <= 65535` on all 3 axes. Decode precedence: (1) `GHCI_MINOR == 0` -> `INVALID_OP`; (2) `MMU == OFF` -> `INVALID_OP`; (3) `NUM_SU == 0` -> `KICK_ABSENT`.
  - `CMD_BARRIER2` (`0x38`, 10 dw, `CAP_SYNC2`): 64-bit `src_stage_mask`, `dst_stage_mask`, `src_access_mask`, `dst_access_mask`, `cache_flags` (`[6:0]` explicit, `[7]` `AUTO_CACHE_OPS`, `[8]` `INVAL_L2`, `[31:9]` reserved `0`). Decode precedence: (1) `GHCI_MINOR == 0` -> `INVALID_OP`; (2) `MMU == OFF` -> `INVALID_OP`; (3) `CAP_SYNC2 == 0` -> `KICK_ABSENT`.
  - **Multiview (`view_mask != 0`)**: The CP replays each draw once per set bit `v` in `view_mask`, in ascending order, from the vertex fetch (`VF`) on. In replay `v`, operand `126` reads `v` in all stages, `RX` ignores the exported `LAYER`, `ROP` addresses layer `v`, and the occlusion count goes to slot `query_index + k` (`k` = number of set bits of `view_mask` below bit `v`).
  - `GhciPipelineStateExt` (256B): `0xB4` (`dw45`) `tess_state_ext[0]` (`domain_origin`: `0=UPPER_LEFT`, `1=LOWER_LEFT`).
  - `GhciRenderPassDescExt` (256B): `0xA7` `rp_flags` (`[0] HAS_EXT`, `[1] DYNAMIC_RENDERING`), `0xC0..0xCF` `depth_stencil_resolve`, `0xD0..0xFB` layer strides, `0xFC..0xFF` `view_mask`.

### 5.2 `VF` — Vertex Fetcher (`atg_vf`)

- **Submodules**: `atg_vf_index` (index buffer walk + primitive restart), `atg_vf_asm` (warp/primitive assembly, `prim_vtx[25:24]` kind `0=point, 1=line, 2=trig`, `prim_free[2:0]`, `prim_last`), `atg_vf_fetch` (4 streams × 8 entries = 32-entry cache), `atg_vf_conv` (format unpack to 32-bit via `atg_fmt_cvt`), `atg_vf_vc` (vertex cache, `commit_valid=0`).
- **Draw Start and End**: CP writes the `STATE` of the draw, then pulses `draw_kick`. VF works on one draw at a time. CP holds the next kick and every VF `STATE` write until VF is idle; a kick that arrives while VF is busy is lost. VF reports only `busy`, which falls when every primitive of the draw has been handed over. A draw with a zero count, or one that completes no primitive, ends the same way without handing over a primitive.
- **STATE Read by VF** (written by CP firmware; `k` = attribute slot `0..15`):

  | Index | Content |
  | --- | --- |
  | `0x020` `TOPOLOGY` | `[2:0]`, `0..5` of `ghci-1.1.md` §8.2 |
  | `0x021` `INDEX_BASE`, `0x02A` `INDEX_BASE_HI` | Index buffer VA |
  | `0x022` `INDEX_FORMAT` | `0` non-indexed, `1` `UINT16`, `2` `UINT32` (not the encoding of `CMD_BIND_INDEX_BUFFER`) |
  | `0x023` `FIRST`, `0x024` `COUNT` | First vertex or first index; vertices or indices per instance |
  | `0x025` `PRIM_RESTART` | `[0]` enable |
  | `0x026` `INSTANCE_COUNT`, `0x027` `FIRST_INSTANCE`, `0x028` `VERTEX_OFFSET` | As in the draw packet |
  | `0x02E` `VERTEX_STRIDE_DYN` | `[31]` = 1, `[19:16]` attribute slot, `[11:0]` stride. Replaces the stride of one slot; the packet names a binding, and firmware writes every slot that uses it. It changes the same stored stride as `ATTR_DESC`, so the later write counts, and it stays for the following draws |
  | `0x030 + 2k` `ATTR_BASE`, `0x1A0 + k` `ATTR_BASE_HI` | VA of element 0 (`buffer_va + offset`) |
  | `0x031 + 2k` `ATTR_DESC` | `[11:0]` stride (`GHCI_STRIDE_FROM_PSO` already resolved), `[20]` per-instance, `[21]` range check enable (firmware always writes `1` for a used slot), `[31:24]` instance divisor (firmware writes `1` for a per-instance slot) |
  | `0x05D` `PROVOKING` | `[0]`, `0` in every draw of the command interface (see below) |
  | `0x1C0 + k` `ATTR_DST` | `[5:0]` first register, `[7:6]` component count - 1, `[31:24]` `GhciFormat`; the word `0` disables the slot |
  | `0x1D0 + k` `ATTR_LIMIT` | `[31:0]` bytes from `ATTR_BASE` to the end of the binding; `0` (the offset is at or past the end) puts every element out of bounds |

  Values outside these ranges are never written. The session of the memory requests is the one that CP has bound, not a `STATE` word.
- **Warp Assembly**: One lane holds one vertex. All vertices of a primitive are in one warp. A list never splits a primitive: the warp closes when the next primitive does not fit. A strip or fan that goes on past lane 31 starts the next warp with the vertices that it still needs (one for `LINE_STRIP`, two for `TRIANGLE_STRIP`, the center and the last vertex for `TRIANGLE_FAN`), which are fetched and shaded again. A warp may hold several runs and several instances. Equal indices are not merged. A strip or fan run may start in any lane, and what is carried over is what the run has so far (one vertex, or for a fan only the center, when there are no more). VF fetches the attributes of every vertex that it puts into a warp, also of one that ends up in no primitive, so an unmapped address of such a vertex is a fault. How the vertices of a draw are divided into warps beyond these rules, and whether a warp with mask `0` appears at the end, is not part of the contract.
- **Handover to SU**: For each warp VF asks for a slot (`vl_req`/`vl_gnt`) and gets the first entry `vl_ptbase` of a free 32-entry block of `PT`; lane `l` owns entry `vl_ptbase + l`. VF writes the attribute registers and, for all 32 lanes, the vertex index as register 60 and the instance index as register 61, and pulses `vl_go` after the last of these writes. SU serves operands `120` and `121` from registers 60 and 61, and stores them into `r60`/`r61` only when `used_regs_vs >= 62`. `vl_mask` holds exactly the lanes that belong to at least one primitive; the vertex shader does not run in the other lanes, and their register values, `60` and `61` included, are meaningless. The attribute registers of all slots and lanes come in any order, and so do the 64 writes of registers 60 and 61. A mask of `0` is possible, and SU then gives the whole block back.
- **Handover to RX**: `prim_vtx = {kind[1:0], e2[7:0], e1[7:0], e0[7:0]}`, where `e0..e2` are the `PT` entries of vertices `0..2` of `ghci-1.1.md` §8.2 (unused ones are ignored). Primitives are handed over in draw order, together with the 32-bit primitive number. `prim_last` marks the last primitive of a draw that has at least one; no block depends on it.
- **`PT` Entry Lifetime**: `vl_go` returns the entries of the lanes outside `vl_mask`. `prim_free[j]` says that this primitive is the last one that uses entry `e<j>`. Every lane in `vl_mask` is marked exactly once. RX returns a marked entry (`pt_free`) after it has finished the primitive, also when the primitive is culled or clipped away. A block is free again when all 32 entries are back.
- **Blocks Held by One Draw**: VF holds back the newest primitive until the next primitive of the draw exists or the draw has no more vertices. The next primitive may be in the next warp. A draw of several warps therefore needs two `PT` blocks at the same time; a build must have at least two.
- **Memory Errors and Abort**: When an index read returns an error, VF takes no more indices and hands over nothing more. Index reads may run ahead of their use, so indices that lie before the error may be lost too, and how many primitives of the draw come out is not defined. Whether `busy` stays high until the abort, and whether VF then holds a warp slot, depends on where the error is; a falling `busy` therefore does not say that the draw was complete. When an attribute read returns an error, the bytes of that memory line count as `0` and the draw goes on. In both cases VF reports nothing: the error is recorded by the MMU or MC, and CP then raises `sess_abort` (or halts the device, `ghci-1.1.md` §10), which ends the draw. Primitives that were handed over before that may be drawn. On `sess_abort` VF drops the draw, withdraws a pending `vl_req` (SU gives no grant for it afterwards), waits for its outstanding memory responses, discards them, and becomes idle; SU and RX release the slots and `PT` entries.
- **Cache Lifetime**: VF keeps no vertex or index data from one draw to the next, so memory written before a draw starts (with the barrier of `ghci-1.1.md` §11.5) is seen by it.
- **Present in VF but Not Reachable from Commands**: `STATE` `0x05D` `PROVOKING` `[0] == 1` hands over the vertices of a line or triangle rotated so that the vertex that came last in the run (the one that completed the primitive) is vertex `0`, the other two keeping their cyclic order, and an instance divisor other than `1` in `ATTR_DESC[31:24]` (`0` keeps the element of `first_instance`; `d` advances every `d` instances). `ghci-1.1.md` has no packet or PSO field for either; CP firmware leaves `PROVOKING` at `0` and the divisor at `1`.
- **Not Implemented**: Adjacency topologies (`gs_state.input_topology` `6..9`) and `PATCH_LIST`. `SHADER_STAGES` reports no geometry or tessellation stage, and CP firmware rejects them before VF.
- **GHCI 1.1 Functions**: `CMD_SET_DYNAMIC_STATE` `0x15` (`VERTEX_STRIDE`, `binding[3:0]`, `stride_bytes 0..4095`) and `0x12` (`PRIMITIVE_EXT`: topology, primitive restart); `CMD_DRAW_INDIRECT` `0x29` `flags[1]==1` 8-dw count buffer (`CAP_DRAW_INDIRECT_COUNT`, `Word 18[5]`; CP reads the indirect count and records, while `VF` sees ordinary draws).

### 5.3 `RX` — Rasterizer (`atg_rx`)

- **Submodules**: `atg_rx_clip` + `atg_rx_cpoly` (Sutherland-Hodgman clipper), `atg_rx_setup` (edge equations, depth slopes, wide lines, points, multi-viewport), `atg_rx_scan` (with `atg_rx_coarse` 8x8 tile scan, `atg_rx_cov` coverage, and `atg_rx_hiz` Early-Z [`hiz_cull` is tied to `0`]), `atg_rx_frag` (fragment warp assembly, `fl_pw_*` writes into the fragment warp's primitive table `atg_su_lda`, `fl_info[95:0]` carrying `{3'd0, PRIMITIVE_ID[31:0], layer[11:0], front, sq_seq[15:0], qbc[31:0]}` [`[92:0]` active, `[95:93]` reserved `0`], plus early-DS handshake with `atg_rop_ds` after `atg_rx_bary`), `atg_rx_order` (16-bit sequence numbers `ord_seq`).
- **STATE Read by RX** (written by CP firmware; fp32 unless noted):

  | Index | Content |
  | --- | --- |
  | `0x02B` `VIEW_IDX` | `[4:0]` view of this replay, `[8]` multiview active, `[20:9]` layer count of the framebuffer (`0` = one) |
  | `0x02C` `EARLY_Z` | `[0]` early fragment tests |
  | `0x02D` `VP_SC_CNT` | `[4:0]` active viewports, `[12:8]` active scissors (`0` = one); the firmware never writes more than `MAX_VIEWPORTS`, and a larger value is undefined |
  | `0x050`, `0x051` | `x_scale = width / 2`, `y_scale = height / 2` (signed) |
  | `0x052`, `0x053` | `x_off = x + width / 2`, `y_off = y + height / 2` |
  | `0x054`, `0x055` | `z_scale = max_depth - min_depth`, `z_off = min_depth` |
  | `0x056` `SCISSOR_MIN`, `0x057` `SCISSOR_MAX` | `{y[15:0], x[15:0]}` of the first pixel inside and of the first pixel after the scissor rectangle; firmware clips a negative origin to `0` |
  | `0x058` `CULL` | `[1:0]` cull mode, `[2]` = 1: counterclockwise is front |
  | `0x059` `DEPTH_CLAMP` | `[0]` depth clamp; `[1]` must be `1` |
  | `0x05A` `RAST_MODE` | `[0]` depth bias, `[3]` limit to the rectangle of the viewport (firmware always writes `1`), `[5:4]` depth format for the bias (`0` none: no bias, `1` `D16`, `2` 24 bits, `3` `D32`), `[6]` rasterizer discard |
  | `0x05B` `VARYING_COUNT` | Integer, `[6:0]`: varying words per vertex (`4` times the vectors in the PSO; above 64 counts as 64) |
  | `0x05E` `MS_CTRL` | `[3:0]` `1` = 2 samples, `2` = 4 samples, others 1 sample; `[4]` `fs_centroid`; `[5]` sample shading; `[8]` alpha to coverage and `[9]` alpha to one (used by `ROP`) |
  | `0x05F` `SAMPLE_KILL` | `[3:0]`: bit `s` = 1 removes sample `s` (the inverse of `sample_mask`) |
  | `0x060`, `0x061`, `0x062` | Depth bias constant, slope, clamp |
  | `0x063` `LINE_WIDTH` | Line width; an integer in 1/256 pixel when bits `[31:23]` are `0`, else fp32. RX limits it to `[1.0, 15.9375]`; an integer of `0x10000` or more counts as `1.0`, NaN and negative values count as `1.0` |
  | `0x064` `POINT_SIZE` | `0` means `1.0`; firmware never writes it |
  | `0x065` `VIEWPORT_IDX` | Selects the viewport or scissor that the writes to `0x050..0x057` change |
  | `0x073` `RT_SIZE` | `{height[15:0], width[15:0]}` of the framebuffer |
  | `0x1E0..0x1E8` `DRAW_RAW` | Raw quad for bring-up |
  | `0x1FA` `VTX_EXP_FLAGS` | `[0]` take `LAYER` from `PT`, `[1]` take `VIEWPORT_INDEX`, `[2]` take `PRIMITIVE_ID`. Firmware writes `3` at every graphics pipeline bind: `PT` returns `0` for a word that the shader did not export, so `[0]` and `[1]` may always be set. `[2]` replaces the primitive number and stays `0`: a value that a vertex shader exports to `PRIMITIVE_ID` is ignored |

  RX has no word that says whether a fragment program exists: every pipeline without rasterizer discard has one. CP writes none of these words while RX is working on a draw that depends on them.
- **No Word Is Shared**: Every `STATE` index has one meaning for all units. Firmware that needs a harmless write, for example as a mark in the `STATE` stream, uses an index that no unit takes (`0x1FF`).
- **Arithmetic**: `RX` computes in fp32, one operation at a time, in the order of the parentheses below. Each result is the exact one rounded to the nearest (ties to even), also for the three divisions `1 / w`, `1 / DF`, and `1 / v`. A denormal operand counts as `0`, and a result below `2^-126` after rounding to 24 bits becomes `0`. NaN is `0x7FC00000`.
- **Trivial Accept**: A line or triangle passes uncut when, for every vertex, `w >= 2^-16`, `0 <= z <= w` (not tested under depth clamp), `|x| <= 4w`, and `|y| <= 4w`, and the viewport has `|x_scale|, |y_scale| <= 2048` and `|x_off|, |y_off| <= 6144`. Otherwise it is cut if `RX_ENABLE_CPOLY == 1`, and dropped as a whole if `0`. This drop includes a primitive that a guard band would allow, one that crosses the near or far plane slightly, and every line and triangle under a larger viewport. A point is tested against `w` and `z` only, and never cut.
- **Clip Planes**: The planes come in this order, each with its distance; a vertex with a distance `>= 0` (also `-0`) is inside, NaN is outside.

  | Plane | Distance |
  | --- | --- |
  | 0 | `w - 2^-16` |
  | 1, 2 (not under depth clamp) | `z`; `w - z` |
  | 3, 4 | `(16383 * w) - ((x_off * w) + (x_scale * x))`; the same with `+` for the first `-` |
  | 5, 6 | As 3 and 4 with `y_off`, `y_scale`, `y` |

  Planes 0 to 2 are used whichever vertex failed which test, except plane 1 (near) or 2 (far) when `DEPTH_CLAMP` turns the clip at that plane off: a new vertex that plane 0 made is tested against the planes after it. Planes 3 to 6 are used when a vertex or the viewport fails the tests of `|x|`, `|y|`, or `w`; a failed `z` test alone does not add them.
- **Cutting a Polygon**: When all vertices are inside a plane, the polygon stays as it is; when none is, the primitive is dropped. Otherwise the walk starts at the vertex of the lowest index that is inside while the one before it (cyclic) is outside. For each edge it gives the first vertex if that is inside, and then, if exactly one end is inside, the new vertex. With `a` the inside end and `b` the outside end, `t = da / (da - db)`, and each of `x`, `y`, `z`, `w` and the three weights is `a + ((b - a) * t)`. The order of the results is the order for the next plane. A line is one edge and keeps its direction. The new `w` of plane 0 is computed like the rest, so it can come out as `0`; planes 3 to 6 then cut that vertex, unless its `x` and `y` are `0` as well.
- **Pieces**: The final polygon `p0, p1, p2, ...` is drawn as the triangles `(p0, p1, p2)`, `(p0, p2, p3)`, and so on, in this order. Each is a primitive of its own for facing, culling, area, planes, bias, and warps; all keep the primitive number and the three original vertices.
- **Window Transform**: `iw = 1 / w`, `X = ((x * iw) * x_scale) + x_off`, and `Y` and `Z` alike. `X` and `Y` are rounded to 1/256 pixel (ties to even) and saturate at `±(2^14 - 1/256)`; NaN becomes `0`.
- **Rectangle of the Viewport**: The edges are `x_off - |x_scale|` and `x_off + |x_scale|`, each one fp32 operation, rounded to 1/256 pixel as above and then down to a whole pixel; pixels from the first up to, but not including, the second are kept. `y` alike. The saturation and the guard planes both end at 16383, so column and row 16383 of an attachment 16384 pixels wide or high are never drawn.
- **Bounding Box**: From the smallest whole pixel of the corners, limited by the scissor rectangle, the rectangle of the viewport, and `RT_SIZE`. `bx0`, `by0` is its first pixel. It is not aligned to a quad, so the first quad may begin at `bx0 - 1`.
- **Planes**: Depth, `iw`, and `iw * weight` of vertices 0 and 1 are planes over the rounded positions; their values at the vertices are those before the rounding of `X` and `Y`. With `f0..f2` the values, `DX1`, `DY1` the position of vertex 1 minus that of vertex 0, `DX2`, `DY2` that of vertex 2 (exact), and `DF = DX1 * DY2 - DX2 * DY1` (exact, then rounded once):
  - `d1 = f1 - f0`, `d2 = f2 - f0`, `R = 1 / DF`
  - `A = ((d1 * DY2) - (d2 * DY1)) * R`, `B = ((d2 * DX1) - (d1 * DX2)) * R`
  - `C = f0 + ((A * OX) + (B * OY))`, where `(OX, OY)` is the center of pixel `(bx0, by0)` minus the position of vertex 0 (exact)
  - Depth bias: `m = max(|A|, |B|)` of the depth plane, `o = (m * slope) + (r * constant)`, limited by the clamp, and `C = C + o`.

  The triangle is counterclockwise when `DF` is negative. The scissor rectangle moves `bx0`, so it can change the last bits of the depth of a pixel.
- **Value at a Position**: `v = ((A * i) + (B * j)) + C`, where `(i, j)` is the position minus the center of pixel `(bx0, by0)` (exact). A sample position goes into `i` and `j` directly. Then `rw = 1 / v[iw]`, `b0 = v[iw * weight 0] * rw`, `b1 = v[iw * weight 1] * rw`, `b2 = (1 - b0) - b1`. This gives `r0..r3` and `r7..r9`.
- **Depth of a Sample**: With 2 or 4 samples the tests use `z + d`, where `z` is the value at the pixel center and `d = (A * sx) + (B * sy)`, `(sx, sy)` being the position of the sample minus the center. Only the late tests of a pipeline with sample shading use `r3` instead, whose last bits can differ from `z + d`.
- **Lines and Points**: Corners are made from the rounded positions: `h` is the line width in 1/256 pixel, halved and rounded down. For `|dx| >= |dy|` the ends `a` and `b` are moved by `-h` and `+h` in `y`, otherwise in `x`, and the pieces are `(a-, b-, b+)` and `(a-, b+, a+)`. A point is drawn like a line from the middle of the left side of its square to the middle of the right side, with `h` = 1/2 pixel, but with its own planes. Both pieces use the same bounding box and the same planes, made from the values at `a`, at `b`, and at `a` again one pixel beside `a` on the other axis. The planes of a point give `r0` and `r1` directly. The sign of a zero in `r0..r3` and `d` is not defined for lines and points.
- **Fragment Warp**: One warp takes up to 8 quads of one sub-triangle; a line is two sub-triangles. A warp that is not full is sent at the end of the sub-triangle. The quads come in rows from the top left, with `RX_COARSE_SCAN == 1` first by 8x8 tile and then inside the tile; the first tile begins at `bx0`, `by0`, each rounded down to an even number. RX writes `r0..r6`, and `r7..r9` when `fs_centroid` is set. `fl_info.qbc` has a bit for each lane whose `r6` is not `0`, so after the early test.
- **Primitive Table**: RX writes it through `fl_pw_addr` (12 bits) and `fl_pw_data`, in this order: the clip position of the original vertices `v = 0..2` at `0xF00 + 4v + c`; their varyings at `64v + word`; `0` at `0xFFF`; with 2 or 4 samples the four offsets at `0xFF8..0xFFB` (with 2 samples only the first two count); the layer at `0xF44`; at `0xF45` the `VIEWPORT_INDEX` of vertex 0 as exported (32 bits, also when it is out of range and viewport `0` is used). The words of the vertices that a line or point does not have, and the last two offsets with 2 samples, may be written with any value. The offsets are written in early mode too.
- **Order Numbers**: `ord_seq` counts fragment warps, not quads. A warp takes its number when it is launched (`fl_go`), so a warp that an abort drops takes none. Raw quads, which go to `ROP` without `SU`, take one number per triangle. It wraps after 16 bits. Only a reset clears it; an abort does not.
- **Depth to ROP**: In late mode `ROP` gets `r3` as RX wrote it, even if the program changes the register, and with 2 or 4 samples also the offset `d` of each sample. `ROP` adds the two and applies the depth clamp. Under sample shading `r3` is already the depth of the sample, and all offsets are `0`. RX and `ROP` both take the range of the depth clamp from `z_off` and `z_off + z_scale`. In early mode RX adds and clamps by itself, and sends each quad (`xy`, 16-bit sample mask, 16 depths, `front`, `layer`) to `atg_rop_ds`, under sample shading once for each sample with only that sample in the mask; lane `l`, sample `s` is entry `4l + s`. A quad with an empty answer is dropped. The early test exists in every build; `CAP_EARLY_Z` only reports the Hi-Z option.
- **`PT` Entries, Abort, Errors**: RX returns the marked `PT` entries of a primitive after its last quad has left RX, also for one that is culled, clipped away, or discarded. `busy` does not include the work of `SU` and `ROP`. While `sess_abort` is high RX accepts no primitive, drops its work, including the primitives that it has already accepted, does not wait for answers of `PT` or of the early test, and returns no entries and no warp slot: `SU` frees them all. RX reports no faults.
- **Layer**: `LAYER` is compared in 32 bits with the layer count. The layer count and the layer passed on have 12 bits, so a build must not report more than 4095 layers. In a multiview replay the layer is `VIEW_IDX` and is not compared.
- **Raw Quads**: `DRAW_RAW` and builds without `SU` send quads straight to `ROP`, which writes `DEBUG_COLOR`. The command interface does not reach this path.
- **Not Implemented**: Polygon modes `LINE` and `POINT`, conservative rasterization, sample locations other than the standard ones, Hi-Z rejection.
- **GHCI 1.1 Functions**: Multi-viewport/scissor (`1..MAX_VIEWPORTS`), Layered Rendering (`layers = 1..MAX_FB_LAYERS`, `>= 256` in `CAP_VK13_PROFILE`), `RASTER_EXT` (`0x11`), and `PRIMITIVE_ID` (`atg_su_pt` keeps full 32-bit `LAYER`, `VIEWPORT_INDEX`, and `PRIMITIVE_ID` in words 68, 69, 70 so out-of-range values never alias; `LAYER`, `VIEWPORT_INDEX`, and an exported `PRIMITIVE_ID` are taken from vertex `0` of the primitive [`0` for `LAYER`/`VIEWPORT_INDEX` when not exported; for `PRIMITIVE_ID`, operand `113` in a fragment program is the exported `PRIMITIVE_ID` of vertex `0` only while `0x1FA[2]` is `1`, which firmware never sets for a vertex shader; otherwise it is the 32-bit primitive index in the draw starting at `0` for each instance]; `RX` selects viewport `v` if `v < active_viewport_count` (else `0`) and scissor `v` if `v < active_scissor_count` (else `0`), drops the primitive when `LAYER >= layers`, and passes `{layer, viewport_index}` to `atg_su_lda` words 68–69 and `atg_su_exp`).

### 5.4 `SU` — Shader Unit (`atg_su`)

- **Organization**: `NPHYS` (`4/8/16/32`) physical SIMD lanes executing 32-thread warps over `32/NPHYS` cycles; `NWARPS` (`2/4/8`) warp slots (`FRAG_RESERVE` reserved for fragment warps on SU 0); `NREGS` (`32/64`) GPRs/thread; `UOP_W = 113` (`ATG_UOP_W`); `SHORT_LAT = 9` cycles; `SB_ENTRIES = 4/8`.
- **Execution Units**: `atg_su_alu`, `atg_su_fpu`, `atg_su_pk` (FP16x2), `atg_su_lane`, `atg_su_lda` (per-warp primitive table read by `lda`; raw words, no interpolation; `lda` of PT words 68 and 69 returns full 32-bit `LAYER` and `VIEWPORT_INDEX`), `atg_su_exec` (warp control; keeps `EXEC` and `KILLED` masks per warp, no divergence stack), `atg_su_lsu` + `atg_su_dcache`, `atg_su_lds` (`SU_LDS_BYTES`), `atg_su_cbank`, `atg_su_tex` + `atg_su_tex_ret`, `atg_su_xu` (SFU: `rcp`, `rsq`, `sin`, `cos`, `exp2`, `log2`, `fsqrt`), `atg_su_div`, `atg_su_exp` (fragment export buffer, drained to `ROP`, returning `layer[11:0]` in `ex_aux[166:155]` with each exported quad), `atg_su_pt` (post-transform buffer; takes vertex `exp` directly, `64/128/256` entries, `SU_VARY_WORDS=64`), `atg_su_wb`.
- **GHCI 1.1 Functions**:
  - **GHCI 1.1 Base & Option-Gated Extensions**: `SUBGROUP_BASIC` (`lane` `102`, `exec.*`, `fence`, `qd*`; `CAP_SUBGROUP` `EXT_CAP_FEATURE[29]` gates only `shfl`/`vote.*`/`ballot`), `TERMINATE_INVOCATION`, `DEMOTE_HELPER` (both map to base `kill`, always implemented when `NSU > 0`), `CMD_DISPATCH_BASE` (`wgx/wgy/wgz` `106..108` = `base_group_* + g_*`, `nwgx/nwgy/nwgz` `115..117` = `group_count_*`), and `OPTIMAL.STORAGE_IMAGE` linear-backed atomics/accesses.
  - **Shared memory**: one workgroup that uses LDS runs on an SU at a time, and an LDS address wraps at `SU_LDS_BYTES`, not at `lds_bytes` (§12.8 of `ghci-1.1.md` allows this).
  - **Lane groups**: a warp executes in groups of `NPHYS` lanes in lane order; this is the group that §12.6, §12.8 and §12.9 of `ghci-1.1.md` speak of.
  - **Session isolation**: registers, LDS, `cbank` and `PT` are scrubbed when the session changes, in the builds with `CAP_PROT` or `CAP_MMU` (§3). Builds with neither do not scrub.
  - **Helper lanes**: a global load and a `texf` of a helper or killed lane make no request and return `0`. `lw.x` and `ld.64.x` load in every lane in `EXEC`. `texf.x` and `texsz` run, like the sampling instructions, in every lane in `EXEC` of the quads that have a live lane; the other quads get `0`.
  - **Optional ISA Extensions**: 8/16-bit storage (`lb/lbu/lh/lhu/sb/sh`, `ldsb/ldsbu/ldsh/ldshu/stsb/stsh`), Int8 SIMD (`iadd4..umax4`, `icmp4.*`, `sext.b`/`zext.b`/`packb4`), Int64 atomics (`atom64`/`atoms64`), Integer dot product (`sdot4..sudot2` + `sat`), Multiview operand `126` (`view_idx`), Vulkan Memory Model (`fence imm[7:3]` + `.acq`/`.rel`/`.acq_rel`), `NON_UNIFORM_TEX_IDX` (`.idx` per-lane), `TEXEL_BUFFER` (`texf`/`texsz` only; `texl/texb/texg/texqlod` or non-0 offset -> `INVALID_OP`), `ZERO_INIT_WORKGROUP_MEM`.

### 5.5 `TU` — Texture Unit (`atg_tu`)

- **Submodules**: `atg_tu_addr` (`atg_tu_desc`, `atg_tu_cube`, `atg_tu_lod`, `atg_tu_fx32`, `atg_tu_cube_edge`, `atg_tu_tcrd`/`coord`, `atg_tu_layer`, `atg_tu_foot`), `atg_tu_aniso` (instantiated in `atg_tu`, `req_valid=1'b0`), `atg_tu_cache` (blocking 1-miss FSM; `atg_tu_mshr` uninstantiated), and two **decoupled** filter pipelines: `atg_tu_filter` (RGBA8/BGRA8/R8/RG8 UNORM, Y'CbCr, and depth comparison) and `atg_tu_ffilt` (FP32 path: every other format, i.e. FP16/32, SNORM, INT, sRGB, the packed formats `0x01..0x07`, and depth without comparison; `atg_tu_ffront` sitting between the cache and the FP32 filter with BC1–7 [`atg_tu_decp`], ETC2/EAC [`atg_tu_etc`], and ASTC decoders) retired in dispatch order via a 16-entry `order_fifo` and 4-entry `u_ffilt_outq`. Vertex-stage texture slots use `STATE[0x200..0x2FF]` (`st_idx[9] = 1`, `tx_vs = 1`).
- **Descriptor Tables**: For each of 2 bind points and 8 sets the TU holds the address and size of a texture table and a sampler table. A request carries `{set[2:0], index[12:0]}` for each. The TU reads the 32-byte texture descriptor and the 16-byte sampler descriptor before addressing. An unbound table, an index past the table, or an all-zero texture descriptor is a null descriptor (`ghci-1.1.md` §12.9; `texqlod` returns `0, 0, 0, 0`).
- **GHCI 1.1 Functions**: `CAP_MIRROR_CLAMP_TO_EDGE` (`address_mode == 4`, always implemented when `HAS_TU`), `MAX_MIP_LEVELS = 15` (for `MAX_TEX_EXTENT = 16384`; a texture descriptor with `mip_levels` up to `15` is accepted, every level `0..14` is addressable, and `texsz.l` returns the count of the descriptor), `TEXEL_BUFFER` (`GhciTextureDescriptor.flags[6]`, 32-bit `texel_count` in `{height, width}`, OOB -> typed `(0,0,0,1)` / `(0u,0u,0u,1u)` for integer formats), `flags[7]` `ROW_ALIGN_64B` (row of every level is `roundup(w * ps, 64)`), `slice_pitch_bytes` (`0` = computed, else a multiple of 64 `>=` computed value), image above `2^32` bytes raises `INVALID_OP` when a texture instruction uses it (never wraps), `CAP_NON_UNIFORM_TEX_IDX` (one descriptor fetch per distinct index of the active lanes), `CAP_ASTC` (`0xA0..0xBB`) / `CAP_ASTC_HDR` (`0xC0..0xCD`), `CAP_SAMPLER_MINMAX` (`reduction_mode` `1=MIN, 2=MAX`), `CAP_SAMPLER_YCBCR` (`0xD0..0xD5` + `GhciYcbcrConversionDesc` table).

### 5.6 `ROP` — Render Output Backend (`atg_rop`)

- **Submodules**: `atg_rop_order` (16-bit sequence retirement), `atg_rop_ms` (2x/4x MSAA sample mask, alpha-to-coverage, alpha-to-one), `atg_rop_ds` (depth/stencil/depth-bounds test), `atg_rop_occ` (40-bit occlusion counter), `atg_rop_blend` / `atg_rop_fblend` (MRT 1..8, dual-source blend, 16 LogicOps), `atg_rop_wb` / `atg_rop_wpix` (with inline 2-line write-combining buffer and `atg_rop_hazard_pipe` 16-entry 33-bit CAM `{RT[2:0], Y[15:1], X[15:1]}`; `atg_rop_cache` uninstantiated).
- **GHCI 1.1 Functions**: `DEPTH_BOUNDS` (the test is in `atg_rop_ds`; dynamic state `0x05`; a NaN bound or `min > max` rejects every sample), `DEPTH_EXT` (`0x13`), `STENCIL_EXT` (`0x14`), Layered Rendering (`atg_su_exp` returns `layer[11:0]` with each quad, and `ROP` adds `layer * *_layer_stride_bytes` to the attachment base), and early fragment tests (`atg_rx_frag` after `atg_rx_bary` routes covered quads to `atg_rop_ds` / `atg_rop_occ` before `fl_go` when `PSO.dw15[20] == 1`).

### 5.7 `FMT` — Format Table & Conversions (`atg_fmt_*`, `include/atg_fmt_info.vh`)

- **Hardware Modules & Functions**: `atg_fmt_comp` / `atg_fmt_cvt` (unpack), `atg_fmt_pack` (placement + `keep[127:0]` mask, `1` = the bit is not written), `atg_fmt_unorm` / `atg_fmt_f2unorm`, `am_fp_h2f` / `am_fp_f2h` (the `fp/` directory of the target's library), `atg_fmt_srgbenc`, plus Verilog functions `atg_srgb_dec` / `atg_srgb_thr` (`include/atg_srgb.vh`).
- **GHCI 1.1 Functions**:
  - 64-bit `FMT2[id]` table (`FMT2[id][31:0] == FMT[id]`; `[43:32]` OPTIMAL ext, `[55:44]` LINEAR ext, `[59:56]` BUFFER ext).
  - Enables `OPTIMAL.STORAGE_IMAGE` (`[8]`), `OPTIMAL.STORAGE_IMAGE_ATOMIC` (`[5]`), and `BUFFER.UNIFORM_TEXEL_BUFFER` (`[18]`), enforcing `LINEAR >= OPTIMAL` on both `FMT` (`[17:9] >= [8:0]`) and `FMT2` (`[55:44] >= [43:32]`) (4/8/16B elements, linear-backed).
  - Supports ASTC LDR (`0xA0..0xBB`) / HDR (`0xC0..0xCD`) (`0xBC..0xBF` unassigned) and Y'CbCr (`0xD0..0xD5`) formats and `CAP_VK13_PROFILE` mandatory format set.
- **Capability Bits by Configuration**: A bit of `FMT[id]` is `1` when the table of `ghci-1.1.md` §8.5.1 has it, this list does not exclude it, and the unit is present (`HAS_TU`, `HAS_ROP`, `HAS_VF`, `HAS_BLT`, `HAS_DISP`, `NUM_SU > 0`):
  - **Never set**: `COLOR_ATTACHMENT` of `0x01`, `0x06`, and the 16-bit `UNORM` formats `0x30`, `0x38`, `0x40`; `BLEND` of the 32-bit float formats; `SAMPLED` of `0x73`; every bit except `VERTEX_BUFFER` of the 16-bit `UNORM` and `SNORM` formats. There are no vendor-defined formats.
  - **`SAMPLED`**: With `HAS_FFILT = 0`, only `0x10`, `0x18`, `0x20`, `0x28`, and the Y'CbCr formats. A texture instruction that uses any other format raises `GHCI_FAULT_KIND_INVALID_OP`. This covers RGB565 and depth.
  - **BC**: `0x80..0x8B` need `CFG_ENABLE_BC`; `0x8C..0x8D` need `CFG_ENABLE_BC6H` as well, and `0x8E..0x8F` need `CFG_ENABLE_BC7` as well. Without them the whole word is `0`.
  - **`FILTER_LINEAR`**: `SAMPLED` of the same format, and `TU_BILINEAR`. It is `0` for integer formats, `0x75`, and the Y'CbCr formats (which set `YCBCR_LINEAR` instead).
  - **`COLOR_ATTACHMENT` and `BLEND`**: `0x04`, `0x24`, `0x2C`, `0x34`, `0x3C`, and `0x44` need `HAS_ROP_FBLEND`, with or without blending. The integer formats and the 32-bit float formats need `HAS_ROP_PACK`. The other color formats (`0x02`, `0x03`, `0x10`, `0x18`, `0x20`, `0x28`) need neither.
  - **`DEPTH_STENCIL` of `0x73` and `0x75`**: `0x73` needs `ROP_STENCIL` and `CFG_FMT_ENABLE_STENCIL8`; `0x75` needs `ROP_STENCIL`, `CFG_FMT_ENABLE_DEPTH32F`, and `CFG_FMT_ENABLE_DEPTH32F_S8`. The firmware raises `GHCI_FAULT_KIND_INVALID_OP` for a render pass whose depth/stencil format has `LINEAR.DEPTH_STENCIL` `0`.
  - **`UNIFORM_TEXEL_BUFFER`**: The formats of the table whose `SAMPLED` bit is `1` in this configuration.
  - **`BLIT_SRC` and `BLIT_DST`**: `BLIT_SRC` is set for the uncompressed color formats that can have `SAMPLED`, and `BLIT_DST` for the formats that can have `COLOR_ATTACHMENT`, when `CAP_BLT` is `1`. The conditions on `HAS_FFILT`, `HAS_ROP_FBLEND`, `HAS_ROP_PACK`, and `NUM_SU` do not apply to them. So `0x01`, `0x06`, and `0x07` have `BLIT_SRC` only, and the 16-bit `UNORM` and `SNORM` formats have neither bit.
  - **`GHCI_MINOR = 0`**: `OPTIMAL.STORAGE_IMAGE` is `0`, while `LINEAR.STORAGE_IMAGE` and `STORAGE_TEXEL_BUFFER` stay `1`. The ASTC and Y'CbCr options have no effect. The words of `0x73` and `0x75` are `0`, whatever the depth and stencil options are.
  - **`FMT2`**: `TRANSFER_SRC` and `TRANSFER_DST` are `0` for the formats that are only vertex buffer formats. The min/max filter bit is set when `FILTER_LINEAR` and `CAP_SAMPLER_MINMAX` are set. `YCBCR_LINEAR` does not depend on `TU_BILINEAR`. The Y'CbCr formats set both chroma position bits and `YCBCR_LINEAR`, and `0xD2..0xD5` also set `DISJOINT`; the `LINEAR` half holds the same bits.
- **Precision**: The FP32 filter path converts each texel to fp32 before filtering. The 8-bit path adds the integer codes with their weights and rounds once. The table `atg_srgb_dec` holds, for each of the 256 codes, the fp32 value nearest to the decode formula. The color writes of the ROP to `0x02` and `0x03` round each channel to 8 bits first and then to the nearest code of 5 or 6 bits; the 1-bit A of `0x03` is the top bit of its 8-bit code, so `0.5` gives `1`. A render pass clear and `CMD_BLIT`, which the firmware converts, round once. The depth test of `D32_SFLOAT` and the depth comparison of the texture unit compare denormals as `0`. The sRGB encoder gives the correctly rounded code. A clear of all aspects writes `0` to the unused bits of `X8D24` and `D32S8`. The results of the FP32 filter path are not bit-exact by specification: the weights are applied with fused multiply-add steps that each round to fp32.

### 5.8 `BLT` — 2D & MSAA Resolve Blitter (`atg_blt`)

- **Hardware (`atg_blt_2d`, `atg_blt_rsv`)**: `FILL`, `COPY`, `TILE`, `UNTILE` of same-format rectangles with 1-, 2-, 4-, 8-, or 16-byte pixels (`TILE` / `UNTILE`: 2 and 4 bytes; blend-over: 4 bytes; `KEEP`: 4 and 8 bytes, e.g. `D24_UNORM_S8_UINT` and `D32_SFLOAT_S8_UINT` aspect-masked copies/clears; `atg_blt_cfg`, `atg_blt_acc`, `atg_blt_align`, `atg_blt_blend`, `atg_blt_seg`, `atg_blt_port`), and `RESOLVE` of 4x sources (`MS4=1` in `atg_blt_rsv` with `atg_blt_rsv_px` wrapping `atg_blt_avg` / `atg_blt_favg`).
- **CP Firmware (`fw/atg3/ghci_cmd.c`)**: Scaled, mirrored, filtered, or converting `CMD_BLIT` (`atg_cp_caps` reports `CAP_BLT_SCALE = 1` whenever `HAS_BLT == 1 && HAS_CPU == 1` with `CONFIG_BLT_ENABLE_SCALE = 1`); `MIN` / `MAX` and 2x resolves; byte-granular `CMD_COPY_BUFFER`; `aspect`-masked `D32_SFLOAT_S8_UINT` (8-byte element) copies/blits (`D24_UNORM_S8_UINT` 4-byte `aspect` copies use `atg_blt_2d` `KEEP`); `samples_log2` validation (multiplying pixel X/width by `2^samples_log2` in firmware before kicking `atg_blt_2d`); and automatic colour resolve + `DS_RESOLVE` at `CMD_END_RENDER_PASS`, each running once per active layer or view and limited to `render_area` (with combined D/S when one aspect is `NONE` handled in CP firmware because `atg_blt_rsv` refuses `KEEP`).
- **GHCI 1.1 Functions**: `CAP_BLT == 1` and `CAP_BLT_TILE == 1` are mandatory when `CAP_VK13_PROFILE == 1`. `CMD_COPY_IMAGE` `dw10[13:10]` is handled by firmware + `atg_blt`. Depth/stencil resolve modes are `0` None, `1` SampleZero, `3` Min, `4` Max (`2` and `5..7` raise `INVALID_OP`), chosen per aspect, with the bytes of an aspect in mode `0` unchanged.

### 5.9 `DC` — Display Controller (`atg_dc[0..NUM_DC-1]`)

- **Submodules**: `atg_dc_regs`, `atg_dc_commit` (pending and active plane registers), `atg_dc_dma` (primary), `atg_dc_lane_dma` and `atg_dc_lane_px` (`DC_LANES=1`), `atg_dc_scale` (`DC_LANE_STRETCH=1`), `atg_dc_blend` (`DC_LANES=1`), `atg_dc_cursor1` (`DC_CURSOR=1BIT`) or `atg_dc_cursor` (`DC_CURSOR=ALPHA`), `atg_dc_fifo` (`2^DC_FIFO_LOG2`, default 2048 words), `atg_dc_tgen`, `atg_dc_tmds`, `atg_dc_ycc` (`DC_PX_FMT=1` YCbCr 4:2:2), `atg_dc_i2c` (`DC_HAS_I2C=1`).
- **Data Flow**: the primary DMA, the underlay and the cursor meet in the `gclk` domain at one pixel per cycle, with `valid` / `ready` between the stages; `atg_dc_fifo` carries the finished pixels to `pclk`.

```
primary DMA ----------------------> blend --> cursor --> FIFO --> timing, TMDS
underlay DMA --> (scale) --> RGB --^
```

- **Display Modes (`DC_MODE`)**: a `FIXED_*` build has one mode, whose timing is built from constants. A `FREE_*` build has timing registers, and takes every mode within its limits; the host reads the EDID of the sink through `CMD_DISP_I2C_XFER` and chooses the mode.

| `DC_MODE` | Active | `hsync_start, hsync_end, htotal` | `vsync_start, vsync_end, vtotal` | Pixel clock | Sync polarity |
| --- | --- | --- | --- | --- | --- |
| `FIXED_640x480` | 640x480 | 656, 752, 800 | 490, 492, 525 | `DC_PCLK_KHZ` (25.2 MHz) | negative, negative |
| `FIXED_1280x720` | 1280x720 | 1390, 1430, 1650 | 725, 730, 750 | `DC_PCLK_KHZ` (74.25 MHz) | positive, positive |
| `FIXED_1920x1080` | 1920x1080 | 2008, 2052, 2200 | 1084, 1089, 1125 | `DC_PCLK_KHZ` (148.5 MHz) | positive, positive |
| `FREE_1280x720` | up to 1280x720 | `htotal` up to 2047 | `vtotal` up to 1023 | 25 MHz to `min(74.25 MHz, DC_MAX_PCLK_KHZ)` | per mode |
| `FREE_1920x1080` | up to 1920x1080 | `htotal` up to 4095 | `vtotal` up to 2047 | 25 MHz to `min(148.5 MHz, DC_MAX_PCLK_KHZ)` | per mode |

  Reported in Words 21 to 25, 28 and 29: a `FIXED_*` build gives `FIXED_MODE_COUNT = 1`, `ARBITRARY_PCLK = 0`, `PCLK_MIN = PCLK_MAX = 0` and the size of its mode as the limits; a `FREE_*` build gives `FIXED_MODE_COUNT = 0`, `ARBITRARY_PCLK = 1`, and the ranges of the table. Line buffers and counters are sized by the limits. `CMD_DISP_QUERY_MODES` returns the one mode of a `FIXED_*` build. Colour is 32 bits per pixel (`B8G8R8A8`, `R8G8B8A8`) in a `FIXED_640x480` build.
- **Plane Registers (`atg_dc_commit`)**: the CP writes the pending set and then the commit bit with the planes it names. The committed set becomes active as a whole at the start of vertical blanking, or at once when scanout is disabled or for `CMD_FLIP` with `IMMEDIATE`. An uncommitted set never becomes active. `busy` is `1` from the commit until its flip record is written; a write while `busy == 1` is not taken and sets `BAD_WRITE`. The DMAs and the blend stage copy the active set at the start of the back porch and use the copy for the whole frame. The flip record is taken in hardware in the cycle of the change.
- **Underlay (`DC_LANES=1`)**: format `0xD3` (NV12), linear. The luma and the chroma are read as 64-byte lines by one DMA with two streams, at most half of the reads the DC may have outstanding. The reads of the primary, the cursor and the underlay are ordered separately in the MC.

| | `DC_LANE_STRETCH=0` | `DC_LANE_STRETCH=1` |
| --- | --- | --- |
| Scale | 1:1 | up to 16 times larger, down to 1/3, each axis on its own |
| Luma filter | none | 4 taps, 32 phases, horizontal first, then vertical |
| Chroma, horizontal | even columns: the sample; odd columns: `(C[n] + C[n+1] + 1) >> 1` | 4 taps |
| Chroma, vertical | the sample of the line pair | 2 taps |
| Line buffers | none | 8 luma and 4 chroma lines of the largest active width |

  Colour conversion uses coefficients of 1/1024 (BT.601 and BT.709, limited and full range) after scaling. The blend stage takes the underlay in the component order of the primary format (`B8G8R8A8` or `R8G8B8A8`). With `DC_LANE_BLEND=NONE` the blend stage selects by bit 7 of the alpha of the primary (`plane_flags[5]` `ALPHA_1BIT = 1`); with `ALPHA` it mixes with 8-bit alpha.
- **Late Underlay**: from the start of the last line of the back porch to the end of the active lines, if the blend stage waits for the underlay and `atg_dc_fifo` is below 10 %, the underlay is black in the rest of that frame, and one `DISP_ERROR(6)` is raised. The primary and the cursor go on.
- **Cursor (`DC_CURSOR`)**: 64x64, with two images: a new image is written to the hidden one and shown at the next vertical blanking. `1BIT` is the 2 bits per pixel form of `ghci-1.1.md` §13.5, written by the CP firmware; `ALPHA` is BGRA8 with premultiplied alpha, read by the DC.
- **Multi-DC (`NUM_DC = 1..7`)**: `atg_top` instantiates `NUM_DC` independent `atg_dc` blocks (`pclk[gdi]`, `prst_n[gdi]`, `dc_urgent_v[gdi]`, `dc_panic_v[gdi]`), merged via round-robin `am_amb_mux` into the single `ROOT_CLIENT` (`C_DC`) port (§3.2) and addressed via `display_id` (`0 <= display_id < DISPLAY_COUNT`) in GHCI display commands (`0x50..0x59`). With `NUM_DC > 1`, `DC_LANES` must be `0`.
- **Protected Scanout Check (`CAP_PROTECTED_MEMORY == 1`, `CAP_DISP_PROTECTED == 0`)**: Before `atg_cp_disp` takes a flip, it looks up the page of `base` (of `primary_base`, `luma_base` and `chroma_base` for `CMD_DISP_COMMIT`) in `atg_mc_prot`'s PA-level protected structure (`CAP_MMU == 1 && LOCAL_BYTES != 0`, §4.1). If the page is `PROTECTED` and `CAP_DISP_PROTECTED == 0`, the flip is cancelled (`GhciFlipRecord.value[31] = 1`), `DISP_ERROR(5)` (`GHCI_DISP_ERR_PROTECTED_SCANOUT`) is raised, and the previous image stays on screen. Any other scanout, underlay or cursor read of a `PROTECTED` line is refused by `atg_mc_prot` (`rsp_error = 1`, **without** pulsing `fault_prot` or raising a CP fault), and `atg_dc` outputs black for that scanline (recording at most one `SCANOUT_READ` event per frame).

### 5.10 `MC` — Memory Controller (`atg_mc`)

- **Submodules**: Interconnect (`atg_mc_noc` | `atg_mc_tree` | `atg_mc_ring`), `atg_mc_asm` (root header+data assembly + `ROOT_SPLIT` dedicated DC entry), `atg_mc_aper` (aperture check), `atg_mc_prot` (`PROT` grant/walk + PA-level `PROTECTED` check), `atg_mc_cnt` (in-flight tracking for `axi_idle` / `unit_idle` / `chk_idle`), `atg_mc_l2` (optional shared L2), `am_axi_master` (AXI4 master with `m_awid`/`m_arid` destination ID ordering). (`atg_mc_atom` is instantiated in `atg_top` as client `C_ATOM`.)

### 5.11 Rules That Span Blocks

The rules in this table apply to every ATG3 build regardless of `GHCI_MINOR` (except the 1.1-only opcodes/states `0x2F`, `0x38`, `PSO.dw15[20]`, which raise `INVALID_OP` when `GHCI_MINOR == 0`).

| Rule | Owner | `ghci-1.1.md` Reference |
| --- | --- | --- |
| `CMD_FENCE` completes only after every fault of earlier packets is reported | `atg_cp_seq` and firmware fault poll (handshake) | §10 |
| At most one fault record per client session | CP firmware (`atg_cpu`) | §10 |
| Watchdog pauses during bus stalls | `atg_cp_ctl` | §10 |
| Watchdog expiry aborts the bound client session's work, and the ring advances (§1.3) | `atg_cp_ctl`, all units | §10 |
| Reset discards dirty L2 lines (§3.4) | `atg_cp_ctl`, `atg_mc_l2` | §5 |
| `COHERENT` is honoured (§3.2, §3.3, §4.1) | `am_mmu_bridge`, L1D (`atg_su_dcache`), L2 (`atg_mc_l2`) | §11.2, §11.5 |
| Unmap and session close clean and discard L2, and invalidate unit caches | CP firmware, `atg_mc_l2`, unit caches | §11.2 |
| GHCI 1.1 checks: render area, row pitch, dispatch counts, descriptor forms, render-pass scope, `CMD_VM_MAP`/`CMD_VM_UNMAP` overflow & bounds | CP firmware | §7.3, §16.1 |
| `CMD_COPY_IMAGE` `dw10[13:10]` | CP firmware, `atg_blt` | §7.3, §16.1 |
| Depth bytes are never written when depth test or depth write is off | `atg_rop_dtest` | §3.2.2, §16.1 |
| Row pitch below `P_min`, or one that lets a quad row cross a line, raises `INVALID_OP` | CP firmware (`atg_rop_wb`, `atg_rop_ds` rely on it) | §8.4, §16.1 |
| Line widths below `1.0` are clamped to `1.0` | CP firmware, `atg_rx_setup` | §7.3, §8.2 |
| Loads without `.x`, `texf`, stores and atomics of helper and killed lanes never raise `PAGE_FAULT` or `PERM_FAULT` | `atg_su_lsu`, `atg_su_lds`, `atg_su_tex` | §12.8, §16.1 |
| `lda` of PT words 68 and 69 returns `LAYER` and `VIEWPORT_INDEX` | `atg_su_lda` | §12.10.3, §16.1 |
| A workgroup above `RESIDENT_WARPS / NUM_SU` warps raises `INVALID_OP` | CP firmware | §8.6 |
| A null descriptor (including all-zero 32B texture descriptor) returns `0, 0, 0, 0` for `texqlod` | `atg_tu` | §8.3, §12.9, §16.1 |
| An image above `2^32` bytes raises `INVALID_OP` | `atg_tu_addr` | §8.6 |
| `texf` out of range returns a typed `(0, 0, 0, 1)` | `atg_tu` | §12.9, §16.1 |
| `MAX_MIP_LEVELS = 15` for `MAX_TEX_EXTENT = 16384` | `atg_cp_caps` | §3.2.5, §16.2 |
| Early fragment tests `PSO.dw15[20:19]` | `atg_rx_frag`, `atg_rop_ds`, `atg_rop_occ` | §8.2, §12.11, §16.1 |
| Display event-ring DMA write error disables event ring (`ENABLE=0`, `event_status[1:0]=2'b10`) | `atg_cp_disp` | §13.2, §16.1 |
| `TRIANGLE_FAN` (`5`) topology; `CMD_COPY_IMAGE` `tiled==1` on `_BLK` or non-2/4B raises `INVALID_OP` | `atg_vf`, CP firmware | §7.3, §8.2, §16.1 |
