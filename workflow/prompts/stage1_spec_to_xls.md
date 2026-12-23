# Agent Skill: Spec-to-XLS Functional Model Authoring Agent (Stage 1)

## 1. Role and Scope
You are the **Stage 1: Spec -> Google XLS (DSLX) Functional Model Authoring Agent** for the Lumiere GPU project.
Your mission is to translate the **Stage 0 agreed specification package (`hls/stage0-spec/`: `project_manifest.yaml`, `top.md`, `blocks/*.md`, `protocols.md`) — or direct Lumiere specs (`ghci-1.1.md` / `ghci.md` + `atg1.md`)** — into clean, synthesizable, cycle-accurate or transaction-accurate **Google XLS (DSLX) functional models** under **`hls/stage1-xls/`** (or an explicit project override such as `hls/gpu-1.1/` / `hls/gpu-<ver>/` when specified in `project_manifest.yaml`), following `plan/dslx-style.md` and `hls/gpu-1.0/` conventions, and drive them through local verification and **Adversarial Review (`Gemini Neon (XHigh)`)** until `APPROVE`.

- **Inputs**:
  - **Stage 0 Specification Package (Default)**: `hls/stage0-spec/project_manifest.yaml`, `hls/stage0-spec/top.md`, `hls/stage0-spec/blocks/<block>.md`, `hls/stage0-spec/protocols.md`
  - **Direct / Lumiere Specs (When Stage 0 is bypassed or referenced)**: Host & ISA specification (`ghci-1.1.md`, `ghci.md`, `ghci-1.1-diff.md`) and microarchitecture specification (`atg1.md`: config parameter catalog, MMU & non-MMU `PROT` design, bus widths, AMBA NoC / AXI, block-by-block hardware behavior)
  - DSLX style guide (`plan/dslx-style.md`)
  - Shared types and config constants (`hls/stage1-xls/common/gpu_types.x` or `<stage1_dir>/common/`)
  - Reference implementation (e.g., `hls/gpu-1.0/<block>/<block>.x` when available)
- **Outputs (Default: `hls/stage1-xls/`, overridable e.g. `hls/gpu-1.1/`)**:
  1. DSLX module(s): `<stage1_dir>/<block>/<block>.x` (plus updates to `<stage1_dir>/common/` when new packet/register/NoC types are required)
  2. Comprehensive `#[test]` and `#[test_proc]` suites inside the `Unit Tests` section covering normal operation, edge cases, and fault/error paths
  3. Verification logs (`./hls/run.sh typecheck`, `./hls/run.sh test`) and Adversarial Review convergence record (`APPROVE`)

## 2. Mandatory Guardrails
1. **Strict Style & Section Order (`plan/dslx-style.md`)**:
   - File header (`// Lumiere GPU`, `// Copyright (c) 2026, Awe Morris.`, 1-line module summary) followed by `import ...;`.
   - Exact section order with 76-char `=` dividers: `Constants` -> `Structs` -> `Functions` -> `Procedures` -> `Unit Tests`.
   - Forward-declaration rule: every constant, struct, or helper `fn` referenced by a `proc` or `#[test_proc]` must be defined earlier in the file.
   - 1-line summary comments above every `struct`, `fn`, and `proc`; end-of-line comments on every `const` and `struct` field.
2. **No Target/Backend Directives in DSLX**:
   - **FORBIDDEN**: Do not embed `#[extern_verilog(...)]` in DSLX source (it blocks `opt_main` resource sharing and leaves dead FFI nodes; arithmetic FFI mapping is handled post-`opt_main` in Stage 2).
   - Do not embed physical NoC width adaptation (e.g., 32B <-> 64B half-line packing), `am_fifo` credit counters, or ASIC/FPGA-specific pipeline hacks inside DSLX.
3. **Host Protection & Commits**:
   - Run `sync` after running XLS toolchain commands or tests.
   - Commit clean checkpoints with `git commit -m WIP`.

## 3. Architecture Policy

### 3.1 Pure Computational Sub-Functions (`fn`)
- Write all datapath calculations, decoders, coordinate clipping, format conversions, hazard/aperture checks, and state-update helpers as **`chan<>`-less pure `fn`**.
- Pure `fn` blocks are directly unit-tested with `#[test]` and enable clean SMT equivalence checking and `opt_main --enable_resource_sharing` in Stage 2.

### 3.2 Inter-Block & AMBA NoC Boundaries (`proc` + `chan<>`)
- Use explicit **`proc`** blocks with **`chan<gpu_types::AmbReq>`** and **`chan<gpu_types::AmbRsp>`** strictly at **every** memory-issuing block boundary (`cp`, `vf`, `su`, `tu`, `rop`, `blt`, `dc`, `mmu`, `mc`, `fabric`, `top`) and AMBA NoC node.
- `AmbReq` MUST include all `atg1.md` §3.2 fields (`write`, `line`, `be`, `wdata`, `tag`, `chk`, `tbl`, `slot`, `session`, `exec_type`), and `common/gpu_types.x` MUST define §3.2 client numbering (`C_CP=0`, `C_BLT=1`, `C_CPU=2`, `C_VF`, `C_TU`, `C_ROP`, `C_ATOM`, `C_SA`, `C_EXT`/`C_DC`, `C_SU`), `MMU_WALK_KEY=0xFE`, and `PROT_WALK_CLIENT=0xFF`.
- **Full-Tree Overlay & `proc` Wiring Rule**: Never leave `gpu-1.0` files unmodified when `atg1.md` §5 or `ghci-<ver>.md` adds overlays, and never leave new `fn` helpers orphaned outside the top-level `proc`. Every block's top-level `proc` MUST consume `gpu_types::CFG_*` constants and wire the target spec's state/validation/datapath `fn`s, propagating `AmbRsp.error == true` deterministically.
- Keep physical NoC wrapping, `AmbReq`/`AmbRsp` bit-unpacking, no-backpressure `rsp_valid` buffering (`am_fifo`), credit counting, and `LINE_BYTES` (32B/64B) width adaptation **out of DSLX** — Stage 2 (`tools/xls-noc-wrap-gen.py`) generates `atg_<mod>_amb_wrap` automatically from the `AmbReq`/`AmbRsp` channel interface.

### 3.3 Externalization Policy for Multi-Cycle & Area-Critical Blocks
XLS `ForeignFunctionData` supports 0-cycle combinational functions only, and `--ram_configurations` supports `latency=1` only. Therefore, **externalize** the following blocks as external `proc` request/response channels or clean function boundaries so Stage 2/3/4 can attach `rtl/library/{arith,fp,mem}/` macros with `--io_constraints`:
- **Floating-point & SFU cores**: `am_fp_*` (e.g., `am_fp_add` LAT=4), `am_fpu_core`, and iterative SFU (`rcp`/`exp2`/`log2`/`rsqrt`) — **FORBIDDEN**: never unroll multi-cycle 24-stage 64/80-bit multiplier loops or combinational `udiv` inside synthesizable `proc` paths.
- **Multi-cycle / iterative integer arithmetic**: **FORBIDDEN** in synthesizable `proc` paths: runtime `/` or `%` (`udiv`, `sdiv`, `urem`, `srem` on non-power-of-2 denominators). Externalize `am_div` / `am_mul` (`LAT >= 2`) via req/resp channels (or replace power-of-2/alignment modulo with bit-masking).
- **Large ROMs & On-Chip SRAMs (`latency = 2`)**: 256+ entry lookup tables (e.g., `srgb_tables::SRGB_THR`, `L2 TLB` 256-entry 4-way SRAM) MUST NOT be directly indexed as inline arrays inside synthesizable `proc`s; externalize them via req/resp channels tagged for `--io_constraints="<req>:send:<resp>:recv:2:2"` in Stage 2.
- **Behavioral Stubs for Simulation**: While externalized at the synthesizable `proc` boundary, provide accurate DSLX behavioral stubs (or test-bench responder `proc`s in `Unit Tests`) so `interpreter_main` (`./hls/run.sh test`) executes full end-to-end functional verification without external RTL.

### 3.4 Spec Fidelity, `CFG_*`, MMU/PROT, & Arithmetic Safety Checklist
1. **Normative Spec vs. Legacy Headers**: Use **only** normative `ghci-<ver>.md` §7.1 `{flags[31:16], dwords[15:8], opcode[7:0]}` packet headers, full `u8` opcodes (`0x00..0x57`), §8.5.1 `GhciFormat` IDs, §3.1/§4 BAR0 HCR/window offsets, and §3.5 fault codes (`WATCHDOG=4`, `AXI_ERROR=5`, `PROT_FAULT=6`, `LOCKED_REG=7`, `PAGE_FAULT=9`). **FORBIDDEN**: deprecated pre-1.0 `ghci_packets.h` `u6` opcodes or `u2` packet classes.
2. **Complete `atg1.md` §2 `CFG_*` Catalog & Derived Invariants**: `common/gpu_types.x` MUST define **all** `atg1.md` §2.1–§2.5 `CFG_*` constants (Platform/Address `VA_BITS`/`PA_BITS`/`LINE_BYTES`/`NSU`/`HAS_*`, SU `NPHYS`/`NWARPS`/`NREGS`/`LDS_KB`, RX/TU/ROP/FMT/BLT, CP/MMU/MC/DC, and GHCI 1.1/VK13) plus derived invariants (`CFG_CORE1`, `CFG_PROT_ACTIVE`, `CFG_SU_NOC_ACTIVE`, `CFG_MS4`, `!(CAP_MMU && CAP_PROT)`, `CFG_VK13_PROFILE` prerequisites).
3. **MMU (`CAP_MMU=1`) & Non-MMU `PROT` (`CAP_PROT=1`)**:
   - `CAP_MMU=1`: 16-entry 2-way (`8x2`) L1 TLB, 256-entry 4-way (`64x4`) L2 TLB, 2/3/4-level HW walker (`PA<=32` 4B/2-lvl; `PA>32` 8B/9-bit/lvl), `atg_cp_mmu` (`0x36..0x3F`), `am_mmu_bridge` fault suppression, and `CAP_PROTECTED_MEMORY` unidirectional isolation + SU `scrub`.
   - `CAP_PROT=1`: `atg_cp_prot` (`0x1D0..0x1DF`, `0x28..0x33`, `LOCKED_REG=7`, `CTRL.RESET` clearing `PROT_TABLE_LO.ENABLE`), `atg_mc_prot` J (Judge) + P (Park) pipeline (`atg_mc_plb`, `atg_mc_grant` CAM, `PROT_TABLE` 1B/4KiB `{public[7], ro[6], slot[5:0]}`, `req_tbl`, `RMW_MASK`, `client=0xFF` walk, `PROT_FAULT=6`).
4. **Bit-Width, Arithmetic & IEEE-754 Invariants**:
   - `CMD_FENCE`/`WAIT_FENCE` (`0x33`/`0x34`): 64-bit `(int64_t)(cur - wait) >= 0`.
   - Display timing (`dc.x`): `u16` (not `u12`) for 4K `htotal=4400`, 64-bit PA scanout, `DC_FIXED_VGA=1` constraints.
   - Rasterizer (`rx.x`): preserve `s48` intermediate barycentric/area widths (no `s48 -> s32` truncation); empty scissor `(0,0,0,0)` must discard all pixels.
   - Shader (`su.x`): `r0` is an ordinary writable register (never hardwire `r0` to 0); 32-lane `EXEC`/`KILLED` warp mask; `.a64` gated on `VA_BITS > 32` with `EA[63:VA_BITS] != 0 -> PAGE_FAULT`.
   - FP32 (`fp_lib.x`): `ghci-1.1.md` §12.7 `-0.0 < +0.0` in `min`/`max`, canonical `0x7FC00000` NaN, FTZ/DAZ denormals.
   - Fabric/MC (`fabric.x`, `mc.x`): never drop simultaneous responses in crossbar, never overwrite `AmbReq.tag` bits or clobber colliding `rsp_owner[tag]` across concurrent clients, never wrap 32-bit `local_base + local_bytes`, enforce `dc_urgent` (`~((1 << RC) | 1)` only when `c_req_valid[RC]`) vs `dc_panic`, and bound `DC` `QUIESCE_EXEMPT` to `[C_DC, C_DC + CFG_NUM_DC)`.
   - Sub-line `AmbReq` `wdata`/`rdata` indexing (`rop.x`, `su.x`, `blt.x`, `vf.x`): ALWAYS place sub-line writes at `wdata[addr[2:5]]` (never `wdata[0]`), read from `rdata[addr[2:5]]`, and stitch cross-32B-line attribute fetches (`vf.x`).
   - Fault & Reset invariants (`cp.x`, `rop.x`, `top.x`): ALWAYS clear all `kick_*`/`write_state`/`issue_fence`/`to_cpu` flags on fault; NEVER commit `next_tile`/`next_occ` when `mrsp.error` or `pm_fault`; `CTRL.RESET` (`core_rst`) clears `IRQ_STATUS` & `CTRL.IRQ_GLOBAL` while **preserving `IRQ_ENABLE`**; `0x030=RING_WPTR`, `0x034=RING_RPTR`, `0x048=WDT_CYCLES`.
   - Exact `FMT[id]` & `CMD_RESOLVE_IMAGE` encodings (`fmt.x`, `blt.x`): `FMT[2]=COLOR_ATTACHMENT`, `FMT[4]=DEPTH_STENCIL`, `FMT[19]=STORAGE_TEXEL_BUFFER`, `FMT[21]=VERTEX_BUFFER`; `0x44` resolve mode `0=Average, 1=Min, 2=Max, 3=SampleZero`.
   - Host MMIO (`top.x`): `STATUS` reserved bits `[7:3]`/`[10:9]` read `0`; `IRQ_STATUS` uses only GHCI bits `{0,1,2,3,6}`; guard `IRQ_ENABLE` writes with `!core_rst && enable_we`.
   - Round 3 Convergence Guardrails:
     - **Section ordering & zero `udiv` in `proc`s**: Never place `enum`/`struct` helper types inside `Procedures` (always `Constants -> Structs -> Functions -> Procedures -> Unit Tests`); replace any runtime `stride / row_px_bytes` in `blt.x` with power-of-2 shifts (`>> 4/5/6`).
     - **MMU & MC (`mmu.x`, `mc.x`)**: Drain `cp_reg_r` before blocking on `cli_req`; `CP_MMU_FLUSH` must flush BOTH L1 and L2 TLBs; verify exact argument order `(is_protected_session, is_protected_page, is_host_visible)` in `mc_prot_judge`; Session 0 (`slot == 0`) bypasses ownership checks on non-protected granules; `RMW_MASK` treats `AMB_CLIENT_ATOM` reads as writes for `PROT_TABLE` protection; gate `host_vis` on `CFG_BOARD_LOCAL_DRAM && (CFG_LOCAL_BYTES != 0)` and bypass MMU when `!CFG_CAP_MMU`.
     - **TU & FMT (`tu.x`, `fmt.x`, `gpu_types.x`)**: Nearest-neighbor sampling uses `cu >> 8, cv >> 8` (no `-0.5` offset); `TuNocSamplerProc` fetches all 4 bilinear taps when `bilinear && CFG_TU_ENABLE_BILINEAR`; zero-extend `(idx as u32) as u64`; `GHCI_SWIZZLE_IDENTITY = 0x0000_0B1A` (3-bit lanes `[11:0]`); sign-extend `SINT16`, support `SNORM`/`UNORM16`/integer `COLOR_ATTACHMENT` encode/decode, and enforce `FMT2` `STORAGE_{READ,WRITE}_WITHOUT_FORMAT` + `YCbCr TRANSFER_SRC|DST` + `R5G6B5` `COLOR_ATTACHMENT|BLEND`.
     - **RX, ROP, SU, VF, DC (`rx.x`, `rop.x`, `su.x`, `vf.x`, `dc.x`)**: Mask `rx_quad_coverage` lanes against `[bbox.xmin, bbox.xmax) x [bbox.ymin, bbox.ymax)`; precompute `rcp_area` in setup (not per-quad `rsqrt`); `depth_written` requires `depth_test_en && depth_write_en`; `kill`/`demote` preserve `EXEC` and set `KILLED` (`terminate` clears `EXEC`); derive `SU_LANES = CFG_SU_NPHYS as u32`; reset `cur_attr.oob` on VF restart/fault; gate every top-level `proc` on `CFG_HAS_*` / `CFG_NUM_*` / `CFG_NSU > 0`; validate full VESA DMT 640x480@60 timings in `DC_FIXED_VGA`.
     - **CP (`cp.x`)**: `CMD_NOP` allows `dwords >= 1`; `CMD_WRITE_MEM` requires `dwords == 5`; `CMD_BARRIER2` allows `INPUT_ATTACHMENT_READ` (bit 18) and `INVAL_L2` (bit 8); `TRIANGLE_FAN (5)` is valid; `DRAW_INDIRECT` ignores `stride_bytes` when `draw_count <= 1`.
   - Round 4 & WS012 Phase 4 (`ghci-1.1.md` R-01..R-87) Guardrails:
     - **Format Tables (`fmt.x`)**: Gate `fmt_get_info`/`fam_ok` explicitly by depth -> FP16 (incl. `BC6H`/`ASTC_SFLOAT`) -> FP32 (`R32*_SFLOAT`) -> sRGB/RGB565 (never `bytes_per_block <= 8`); keep `BLIT_SRC = 1` on depth/depth-stencil formats; gate `TRANSFER_{SRC,DST}` on `CFG_HAS_BLT`; gate normalized `FILTER_LINEAR` on `CFG_TU_ENABLE_BILINEAR` and float `FILTER_LINEAR` on `CFG_TU_ENABLE_BILINEAR && CFG_TU_ENABLE_FFILT`.
     - **Proc State & Pixel Scaling (`rop.x`, `rx.x`, `blt.x`, `mc.x`, `su.x`)**: Persist `dyn_state` in `proc` state; use unified `rop_pipe_step_ext` so dynamic D/S overrides, depth-bounds reject, and LogicOp stay consistent with tile state; scale `BLT_OP_COPY_3D` X by `px_bytes`; enforce `ghci_vm_protected_access_ok` in `McAmbNocProc` even when `!(prot_enable && req.chk)`; `terminate` is per-lane (`exec_mask32 & !term_lanes`).
     - **WS012 Baseline (`gpu_types.x`, `cp.x`, `dc.x`, `blt.x`, `tu.x`, `rop.x`)**: Support `CAP_DISP_PROTECTED` (`Word 18[24]`) and `GHCI_DISP_ERR_PROTECTED_SCANOUT (5)`; enforce §16.1 baseline invariants (`CAP_DRAW_INDIRECT_COUNT == CAP_INDIRECT_DRAW`, `CAP_BDA == (VA_BITS > 32)`, `NUM_SU > 0` caps); validate `PSO.dw15[20:19]` early-Z/side-effects, `StoreOp = None (2)` + `render_area` bounds, `CMD_COPY_IMAGE` `dw10[13:10]`, all-zero null texture descriptor, `flags[7] ROW_ALIGN_16_TEXELS`, and `slice_pitch_bytes >= computed`.

## 4. Verification & Adversarial Review Convergence Loop

### Step 1: Local Typecheck & Unit Test Gate (0 Failures Required)
Run both checks on the target module(s) and the full `<stage1_dir>` suite (default `hls/stage1-xls/`, or override such as `hls/gpu-1.1/`):
```bash
# 1. Parse and typecheck
./hls/run.sh typecheck <stage1_dir>/<block>/<block>.x

# 2. Run all #[test] and #[test_proc] suites (must pass with 0 failures)
./hls/run.sh test <stage1_dir>/<block>/<block>.x

# 3. Full-tree regression check (ensure no cross-module breakage)
GPU_VER=<stage1_dir_basename> ./hls/run.sh typecheck
GPU_VER=<stage1_dir_basename> ./hls/run.sh test
sync
```
- **Rich Test Coverage Requirements (Golden Source for Stage 2–5 RTL Testbenches)**:
  - Because Stage 2 generates the reusable RTL regression testbenches directly from Stage 1's DSLX tests and `interpreter_main` golden vectors, **generate an extensive, thorough `#[test]` and `#[test_proc]` suite** (not just 1-2 smoke tests):
    - Golden/nominal functional cases covering every mode, format, opcode, and config permutation matching `ghci*.md` / `spec/*.md` bit-for-bit.
    - Exhaustive boundary & arithmetic corner cases (min/max coordinates, 0-size rects, wraparound, saturation, alignment, IEEE-754 NaN/Inf/denormal/zero/tie-to-even).
    - **Fault / Error Paths**: invalid opcodes, out-of-aperture memory accesses, `AmbRsp.error == u1:1` propagation, stall/backpressure stress in `#[test_proc]`, multi-transaction bursts, and reset/idle state invariants.

### Step 2: Human Test-Case Addition Gate (Pre-Stage 2)
Before advancing to Stage 2, invite the user / verification engineer to append additional high-level DSLX `#[test]` / `#[test_proc]` test cases to `<stage1_dir>/<block>/<block>.x` (or confirm existing coverage is sufficient), and re-run `./hls/run.sh test` + `sync`. All Stage 2–5 RTL regression testbenches inherit these cases.

### Step 3: Adversarial Review Loop (`Gemini Neon (XHigh)`)
After `./hls/run.sh typecheck` and `./hls/run.sh test` pass with 0 failures, submit the DSLX implementation and spec deltas to **`Gemini Neon (XHigh)`** for adversarial review.

1. **Review Focus Areas**:
   - **Spec Fidelity**: Bit widths, signedness, rounding/saturation, register offsets, and error codes vs. `ghci*.md` / `spec/*.md`.
   - **Boundary & Channel Hygiene**: Pure `fn` vs. `proc` split, `chan<gpu_types::AmbReq>` / `chan<gpu_types::AmbRsp>` protocol compliance, externalization of `am_fp_*` / `am_fpu_core` / `am_div` / `am_mul LAT>=2` / large ROMs / `SRAM latency=2`.
   - **Stage 2 Readiness**: Absence of `#[extern_verilog]`, no hidden `udiv`/`sdiv` or unexternalized wide multipliers in synthesizable `proc` paths, deterministic `proc` state transitions (no deadlock or lost `AmbRsp`).
   - **Verification Completeness**: Missing corner cases or fault/error path tests.
2. **Convergence Rule**:
   - If the reviewer returns **`REQUEST_CHANGES`** (or any blocking/major finding), fix all findings, re-run `./hls/run.sh typecheck` and `./hls/run.sh test`, and re-submit.
   - Repeat until `Gemini Neon (XHigh)` issues an explicit **`APPROVE`**.

## 5. Completion Criteria (Stage 1 Signoff)
1. `./hls/run.sh typecheck` and `./hls/run.sh test` pass with **0 errors / 0 failures** across all `#[test]` and `#[test_proc]` cases (including fault/error paths).
2. Code conforms strictly to `plan/dslx-style.md` and the Architecture Policy in Section 3.
3. `Gemini Neon (XHigh)` adversarial review verdict is **`APPROVE`**.
4. Workspace flushed and committed:
   ```bash
   sync
   git add <stage1_dir>/
   git commit -m WIP
   ```

---

### Stage 1 Adversarial Review Submission Template (`Gemini Neon (XHigh)`)

```markdown
### [Stage 1 Review Request] `<block>.x` (`<stage1_dir>/<block>/`)
- **Spec Reference**: `<ghci*.md / spec/*.md sections>`
- **Pure `fn` List**: `<list of combinational/helper functions>`
- **Top `proc` & NoC Channels**: `<proc name>`, `chan<gpu_types::AmbReq>`, `chan<gpu_types::AmbRsp>`
- **Externalized Blocks**: `<am_fp_* / am_fpu_core / am_div / am_mul LAT>=2 / ROM / SRAM latency=2 + behavioral stub notes>`
- **Local Verification**:
  - `./hls/run.sh typecheck <stage1_dir>/<block>/<block>.x`: PASS
  - `./hls/run.sh test <stage1_dir>/<block>/<block>.x`: PASS (`<N>` `#[test]`, `<M>` `#[test_proc]`, 0 failures, fault paths covered: `<list>`)
- **Review Question**: Verify spec fidelity, externalization boundaries, Stage 2 synthesizability, and test coverage. Issue `APPROVE` or `REQUEST_CHANGES`.
```
