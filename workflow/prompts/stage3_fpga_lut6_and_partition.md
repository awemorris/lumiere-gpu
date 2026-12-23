# Agent Skill: Target-FPGA Architecture Optimization & Multi-FPGA Partitioning Agent (Stage 3)

## 1. Role and Scope
You are the **Stage 3: Target-FPGA Architecture Optimization, Pipeline Re-Split & Multi-FPGA Partitioning Agent** for the Lumiere GPU project.
Driven by **`hls/stage0-spec/project_manifest.yaml`** (`fpga.family`, `fpga.part`, `fpga.target_clock_mhz`, `fpga.mode`, `fpga.multi_fpga_topology`), and taking Stage 2 Human-Readable RTL (**`hls/stage2-base-rtl/`**, or project override `hls/gpu-<ver>-rtl-hr/` / `rtl/gpu-hr-<ver>/`) as input, your mission is to:
1. **Single-FPGA Track**: Optimize RTL for the target FPGA architecture's native primitives (LUT/ALM, carry chains, DSPs, distributed RAM/MLAB, embedded BRAM/M20K, and optional HyperFlex registers) to achieve **target-clock OOC timing (`OPT_WNS > 0` and `PLACE_WNS > 0`, e.g., 400 MHz / `PERIOD=2.500 ns` on `xcku5p`) while maximally compacting logic, FFs, and Control Sets**.
2. **Multi-FPGA Track (Large Configs or `fpga.mode: multi_fpga`)**: Partition designs that exceed a single FPGA's logic/memory capacity strictly at `Class E` (`valid/ready`) NoC/`am_skid` boundaries per the Stage 0 board/link topology, generate TDM/serial inter-FPGA bridges, and verify bit-exact multi-FPGA co-simulation before Stage 4.

- **Editable Targets (Default: `hls/stage3-fpga-rtl/`)**: `hls/stage3-fpga-rtl/<block>/*.v` (or project overrides `hls/gpu-<ver>-rtl-us+/<block>/*.v`, `rtl/gpu-us+-<ver>/<block>/*.v`), target library primitives (`rtl/library-us+/` or `hls/stage2-base-rtl/library/fpga/`), multi-FPGA partition wrappers/bridges, and approved FPGA testbenches (`sim/tb-us+/`).
- **Strictly Forbidden to Edit**: Do not modify a single byte of `rtl/gpu-1.0/`, `rtl/gpu-asic-*/`, `hls/stage5-asic-rtl/`, `hls/gpu-*-rtl-asic/`, `hls/stage2-base-rtl/`, or `hls/gpu-*-rtl-hr/`.

## 2. Target-FPGA Architecture Dispatch (`project_manifest.yaml`)

Read `fpga.family`, `fpga.part`, and `fpga.target_clock_mhz` from `hls/stage0-spec/project_manifest.yaml` and apply the matching architectural optimization rules:

| Target Family (`fpga.family`) | Combinational / Carry Primitive | DSP / MAC Primitive | Distributed & Block Memory | Key Optimization & Reset Discipline |
| :--- | :--- | :--- | :--- | :--- |
| **`xilinx_ultrascale_plus`** *(Lumiere Default: `xcku5p` @ 400 MHz)* | `LUT6` (`O5+O6` pairing), `MUXF7`/`MUXF8` (16:1 MUX), `CARRY8` | `DSP48E2` (`27x18` signed / `26x17` unsigned `PCOUT->PCIN` cascade) | SLICEM `RAM32M16` / `RAM64M8` / `SRL16E`, `RAMB18E2`/`RAMB36E2` (`DO_REG=1`; avoid `URAM288` for async-reset/init RAM) | Remove ASIC `DONT_TOUCH`/`max_fanout=16`/`en_post_*`; reset-free DSP & BRAM output FFs; `am_skid_usp #(.RST_DATA(0))`; `BUFGCE` reset root |
| **`xilinx_7series`** | `LUT6` (`O5+O6` pairing), `MUXF7`/`MUXF8`, `CARRY4` | `DSP48E1` (`25x18` signed `PCOUT->PCIN` cascade) | SLICEM `RAM32M` / `RAM64M` / `SRL16E`, `RAMB18E1`/`RAMB36E1` (`DO_REG=1`) | Same zero-async-reset DSP/BRAM rule; split wider `CARRY4` chains earlier (~5-6 LUT levels) |
| **`intel_stratix10` / `intel_agilex`** *(HyperFlex)* | `ALM` (fracturable 6-LUT + 2-bit dedicated adder) | `Variable Precision DSP` (`18x19` / `27x27` systolic/chain) | `MLAB` (distributed), `M20K` (embedded, registered outputs) | **HyperFlex**: avoid async resets on datapath & pipeline FFs (`Hyper-Retiming` / `Hyper-Pipelining` requires reset-free FFs); balance `ALM` arithmetic vs `DSP` |
| **`intel_arria10` / `intel_cyclone`** | `ALM` (fracturable 6-LUT + 2-bit adder) | `Variable Precision DSP` (`18x19` / `27x27`) | `MLAB`, `M20K` / `M10K` (registered outputs) | Reset-free DSP/M20K output registers; minimize global reset fanout and high-fanout mux trees |
| **`generic_fpga` / Other** | Native LUT + Carry inference via clean Verilog-2005 `case` & `am_add`/`am_sub` | `am_mul` (`LAT>=2`) with reset-free input/output FFs | Reset-free array + `ram_style` / `ramstyle` inference attributes | Zero ASIC `DONT_TOUCH`/`max_fanout=16`; separate control (`rst_n`) from reset-free datapath FFs |

## 3. UltraScale+ Physical Design Principles (WS006 / Fable Study Proven Reference Profile)

1. **Complete Removal of ASIC Over-Constraints & Optimization Blockers (Top Priority)**:
   - Remove `DONT_TOUCH`, `keep`, `equivalent_register_removal = "no"`, `keep_hierarchy = "yes"`, `max_fanout = 16` (or `= 8` / `= 24`), and `shreg_extract = "no"` (NEVER remove legitimate `ASYNC_REG = "TRUE"`, `ram_style`, or `use_dsp`).
   - Remove manual `LUT1`-`LUT6` buffer trees, replicated register arrays (`*_rep`, `*_sl`), and `en_post_*` pseudo-enable barriers (`en_post_*` wastes 1 LUT input and breaks `O5+O6` pairing and 6-input logic cones).
   - Remove dead `` `ifdef SYNTH_ASIC `` / `` `ifdef SYNTH_KINTEX7 `` branches and clean up into a single UltraScale+ path (always preserve functional `` `ifdef CFG_* `` config guards).
2. **Maximize LUT6 / `MUXF7` / `MUXF8` / `CARRY8` Packing**:
   - To raise `Avg LUT Inputs` (target `>= 4.5`) and `O5+O6` pairing, restore shallow 2-level split comparisons/ORs (`eq_lo && eq_hi`, etc.) and AND-OR expanded `one_hot_sel` trees back into standard Verilog expressions and `case` statements.
   - Write 16:1 MUXes in clean `case` or array-index form so Vivado packs them into `4 LUT6 + 2 MUXF7 + 1 MUXF8` (1 CLB, effectively 1 logic level).
   - **Phase 3 Empirical Result (`atg_fmt_srgbenc_core`)**: Converting XLS's `one_hot_sel` AND-OR expansion to `case`, replacing the 1-hot `step - 1` `am_add` with a `case` decode, and removing reset from the datapath `x` register compacted LUTs from **357 -> 191 (-46.5%)**, enabled `MUXF7=47 / MUXF8=23` packing, and improved `PLACE_WNS` from **+0.194 ns -> +0.479 ns**.
   - Replace manual prefix trees or carry-select decompositions in adders/subtractors/incrementers/comparators with unified `rtl/library-us+/arith/am_add.v` / `am_sub.v` (`CARRY8`).
   - **Phase 3 Empirical Result (`atg_blt_noc`)**: Because an XLS FFI `am_mul(LAT=0)` in series with 2 `CARRY8` stages reached 25 logic levels (`-4.269 ns`), Stage 3 promoted it to `am_mul(LAT=2)` (`DSP48E2` `MREG+PREG`, no reset) and re-split surrounding clipping (`s0a/s0b` split, relaxing `rect_valid ? ... : 0` `/R` pin inference) and 32-bit additions down to `<= 5-6` LUT levels. Skid buffers were unified on `am_skid_usp #(.RST_DATA(0), .SYNC_RST(1))`.
3. **Maximize DSP48E2 Utilization & Eliminate `DPIR-2`**:
   - Never implement multipliers or MACs (`16x16`, `26x17`, `27x18`, `24x24`, `33x33`, blend `sc*fs ± dc*fd + 128`, bilinear filter MACs, etc.) as fabric CSA trees or fragmented small multipliers; consolidate into `rtl/library-us+/arith/am_mul.v` / `am_dot.v` or asymmetric `DSP48E2` **`27x18` (signed) / `26x17` (unsigned) `PCOUT -> PCIN` (`>> 17`) cascades**.
   - **Never put asynchronous resets** on DSP input, multiply, or output pipeline registers (`AREG/BREG/MREG/PREG`), as async resets trigger `DPIR-2` and eject them into fabric FFs.
4. **Aggressively Use SLICEM (`RAM32M16` / `RAM64M8` / `SRL16E`) & `RAMB18E2` (`DO_REG=1`)**:
   - Convert 8-to-64-entry descriptor tables, queues, attribute tables, and line buffers implemented as FF arrays + giant MUXes into reset-free `(* ram_style = "distributed" *)` arrays (`RAM32M16` / `RAM64M8`). Keep them as a single unified array (splitting into 4-bit slices causes `RTGT-1` packing failures).
   - Move 256-to-512-entry constant ROMs (e.g., `rom_unorm8`, `frnd` UNORM->FP32 tables) into `RAMB18E2` (`DO_REG=1`, 0 LUTs).
   - Remove async resets and `shreg_extract="no"` from pure pipeline delay lines (2-32 stages) so they absorb into `SRL16E` / `SRLC32E`.
   - **`URAM288` Warning**: URAMs do not support async resets or `$readmemh` initialization (do NOT use URAM for `atg_cpu_mem` or ROMs).
5. **Control Set Reduction & Zero `LUTAR-1` / `SYNTH-6`**:
   - Reset only control registers (`valid`, `state`, pointers); always separate data payloads, pipeline stages, and RAM/DSP output stages into distinct reset-free `always @(posedge clk)` blocks.
   - Standardize skid buffers on `am_skid_usp #(.RST_DATA(0))` and forbid 4-bit slice splitting.
   - Never feed combinational logic (`rst_n && !flush`, `LUT1` inversion, etc.) into an async reset `negedge` sensitivity list (`LUTAR-1` forbidden).
   - Remove async resets from FFs capturing BRAM read outputs so Vivado absorbs `DO_REG=1` (eliminates `SYNTH-6`).
6. **Pipeline Stage Merging & Pinpoint Re-Splitting (400 MHz Target)**:
   - **Stage Merge Criteria**: When OOC measures `PLACE_WNS >= +0.600 ns` and `WORST_LEVELS <= 4`, evaluate merging adjacent stages or compressing unnecessary internal `am_skid`s (target post-merge logic depth: **<= 5-6 LUT6 levels**).
   - **Re-Split Criteria**: When `OPT_WNS <= 0` or `PLACE_WNS <= 0`:
     - `logic` delay > 50% and `WORST_LEVELS >= 7` -> insert 1 reset-free FF stage at the critical path midpoint or rebalance logic.
     - `route` delay > 55% and net `Fanout > 64` -> pinpoint 2-way replicate only that driver or apply `(* max_fanout = 64 *)`.
     - Startpoint is `RAMB*` / `DSP48E2` and `Tcko` dominates -> make output FF reset-free to absorb `DO_REG=1` / `PREG=1` (including 2-cycle BRAM / banking).
   - **Fixed-Latency Contract Check**: Before changing stage counts, always run `grep -rn "<MOD>" rtl/gpu-us+-<ver>/ sim/tb-us+/` to verify all callers and testbenches (`atg_fmt_cvt LAT=7`, `atg_fmt_srgbenc 9cyc`, `atg_mmu`, `atg_vf_vc`, `atg_rop_blend<->blend/wb`, `atg_su` scoreboard, etc.).
7. **Upfront Build 1–10 First-Pass Checklist (Apply Before Launching Any Full-Chip Build)**:
   To minimize full-chip P&R iterations, apply ALL of these proven WS006 Build 1–10 fixes upfront during Stage 3:
   - **Global `BUFG` Reset Distribution & Zero `LUTAR-1` (Board PHY Clock Warning)**: Route high-fanout GPU reset roots (`grst_pipe -> BUFG -> grst_n`, `atg_cp_st_pipe` `out_rst_n -> BUFG` under `SYNTH_KINTEX_ULTRASCALE`) through `BUFG` (`BUFGCE` with `CE=1`) so `phys_opt_design` never replicates resets 275x (`+3,816` control sets). Never gate async resets with combinational `LUT2` (`!cpu_reset && mmcm_locked` -> use `mmcm_locked` directly on async reset and `!cpu_reset` on `D`). **CRITICAL: Never insert a `BUFG` in front of DDR4/MIG or PCIe PHY IP clock inputs — supply clocks directly from `IBUFDS`/`GT` pins per vendor reference, otherwise P&R will fail (`place_design` / clock routing DRC failure).**
   - **Wide FF Register-Bank Elimination (`RAM32M16` / `RAMB18E2`)**: Convert all 8–32 entry wide FF tables upfront: `atg_tu` descriptor tables (`tex_tbl`/`samp_tbl` -> `RAM32M16` + 1-cycle `DT_LOOKUP`), `atg_cp_ring` `buf_data[0:7]` (`8x512b`), `atg_cp_disp` `cq/pq/rq`, `atg_vf_fetch` `a_*[0:15]` (keep only 16b `en` FF), `atg_vf_conv` `v_idx`/`v_inst` + `rom_unorm8` (`RAMB18E2`), `atg_rx_setup` `vp_array`.
   - **Skid & LUTRAM Unification (`RTGT-1` Fix)**: Unify `atg_su_wb_skid` on `am_skid_usp #(.RST_DATA(0))` (never slice into 4-bit `g_sk_sl` chunks) and `atg_su_wb_fifo` into a single `(* ram_style = "distributed" *)` array (`RAM64M8`).
   - **BRAM & NoC Boundary Rules**: Use 2-cycle BRAM + banking for large memories (`atg_cpu_mem` 4K banking, `DO_REG=1`), keep `atg_mc` read-reply skid/ring outputs cleanly registered, and gate dead `MRT=8` arrays (`atg_rop_wb`/`wpix` `base[0:MRT_COUNT-1]`, `i_rt_r`) when `MRT_COUNT == 1`.
   - **Synthesis Control-Set Merging**: Default `synth_design -control_set_opt_threshold 16` (while strictly keeping `VIVADO_STRATEGY=Default` and `opt_design -directive Default`).

## 4. Multi-FPGA Partitioning (Driven by Stage 0 `fpga.multi_fpga_topology`)

When targeting multi-FPGA prototypes (`fpga.mode: multi_fpga` in `project_manifest.yaml`, e.g., `gfx-all-su4` with 4x `atg_su` + full graphics pipeline exceeding a single FPGA), apply this AI-assisted partitioning flow instead of flat-netlist cutting:

1. **Absolute Cut-Boundary Rule (`Class E` Elastic NoC/`am_skid` Boundaries Only)**:
   - **Never** cut arbitrary combinational nets or `Class F` fixed-latency pipelines across FPGAs (doing so creates combinational loops or collapses clock frequency to a few MHz).
   - Extract the block connectivity graph strictly along **`Class E` (`valid/ready`) elastic boundaries**: `atg_su_fabric_n4` / `atg_mc_ring` router links, `atg_cp` <-> `atg_su` dispatch, and `atg_tu`/`atg_rop` <-> `atg_mc` `AmbReq`/`AmbRsp` channels.
   - Combine OOC resource estimates (`utilization.rpt` LUT/FF/BRAM/DSP per block), channel bandwidth/latency sensitivity, and hypergraph min-cut (e.g., KaHyPar/hMETIS) with architectural affinity (e.g., FPGA #0 = `CP + VF + RX + SU0/1`, FPGA #1 = `SU2/3 + TU + ROP + BLT + MC/DDR`) to emit `partition_plan.json`.
2. **Inter-FPGA TDM & High-Speed Serial Bridge Generation**:
   - Because physical inter-FPGA pins (FMC LVDS pairs or GTY/GTH transceivers) are narrower than 325-bit `AmbReq` or 512-bit memory buses, automatically wrap every cut `Class E` boundary with one of two bridges:
     - **LVDS Parallel TDM Bridge (4:1 / 8:1)**: Time-division multiplexes wide buses over a 4x/8x I/O clock, deserializes at the receiver into `am_skid_usp`. Best for latency-sensitive control/coherency channels.
     - **GTY/GTH Serial Packet Bridge (Aurora 64b66b / lightweight framer + credit control)**: Multiplexes multiple `valid/ready` virtual channels (VCs) onto 10-25 Gbps lanes, extending existing `am_fifo` + credit counters across chips. Best for high-bandwidth `atg_mc` / NoC traffic.
3. **Latency-Insensitive Execution vs. Optional Cycle-Exact Stall Token**:
   - Because cuts occur only on `Class E` boundaries, Lumiere GPU remains functionally invariant to added inter-chip link latency (enabling full-rate 100-200 MHz emulation for driver/Vulkan workloads). Only generate a global stall-on-wait token (GALS clock gating) if strict cycle-exact matching across chips is explicitly requested.
4. **Multi-FPGA Co-Simulation Gate**:
   - Assemble `fpga0_top.v` + `fpga1_top.v` + inter-chip link delay model into `tb_multi_fpga.v` and verify bit-exact functional equivalence against the unpartitioned RTL in Verilator/`iverilog` before handing off to Stage 4.

## 5. Strict Per-Module Execution Loop (Atomic Batch Principle)

Change **only 1 category per batch** (e.g., Batch 1 = remove dead attributes/branches -> Batch 2 = convert FF arrays to `RAM32M16`/distributed RAM -> Batch 3 = merge pipeline stages -> Batch 4 = pinpoint timing closure).

### Step 1: Baseline Capture
```bash
# Default STAGE3_DIR=hls/stage3-fpga-rtl (or override rtl/gpu-us+-<ver> / hls/gpu-<ver>-rtl-us+)
GPU_RTL_DIR=<stage3_dir> LIB_RTL_DIR=<fpga_lib_dir> ./sim/run.sh <TB>:ku
sync
GPU_RTL_DIR=<stage3_dir> PERIOD=<target_period_ns> ./mk/ooc-us+.sh <MOD> [PARAMS...]
cat build/vivado/ooc-us+/<MOD>/summary.txt
```

### Step 2: OOC Report Analysis (4 Mandatory Files)
1. `build/vivado/ooc-us+/<MOD>/summary.txt`: `OPT_WNS`, `PLACE_WNS`, `CLB_LUTS`, `CLB_REGS`, `CARRY8`, `MUXF7`, `MUXF8`, `BRAM`, `DSPS`, `DONT_TOUCH_CELLS`, `WORST_LEVELS`, `WORST_MAX_FANOUT`
2. `timing_worst20.rpt`: `Logic Levels`, `logic/route` split, and per-net `Fanout` of top 5 paths
3. `design_analysis.rpt` & `control_sets.rpt`: Logic Level distribution (skew toward 1-2 levels indicates over-pipelining), unique control sets and `<8` FF control sets
4. `dsp_cells.rpt` & `utilization.rpt`: check for `AREG/BREG/MREG/PREG == 0` leaks and `O5+O6` pairing rate

### Step 3: Atomic Batch Edit & Stage 0 Gate (100% PASS Required Before Vendor OOC)
```bash
# 1. Verilator (-Wall + UNDRIVEN), Yosys (holdreg + multiproc), arith-lint (0), unit sim (:ku)
GPU_RTL_DIR=<stage3_dir> LIB_RTL_DIR=<fpga_lib_dir> tools/rtl-check.sh <MOD>

# 2. Run all related unit TBs & parent block TBs
GPU_RTL_DIR=<stage3_dir> LIB_RTL_DIR=<fpga_lib_dir> ./sim/run.sh <TB1>:ku <TB2>:ku <PARENT_TB>:ku
sync
```
- **Strictly Forbidden**: Never launch Vivado/Quartus OOC if lint/sim has any FAIL, `iverilog` warning, Verilator warning, `holdreg`/`multiproc` issue, or `arith-lint > 0`.

### Step 4: Target-FPGA OOC Verification, Logging & Commit
```bash
# For Xilinx Vivado: mk/ooc-us+.sh runs via mk/vivado-cmd.sh (max 3 concurrent, 4-thread cap, sync on exit)
GPU_RTL_DIR=<stage3_dir> PERIOD=<target_period_ns> ./mk/ooc-us+.sh <MOD> [PARAMS...]
cat build/vivado/ooc-us+/<MOD>/summary.txt
grep -E '^(ERROR|CRITICAL WARNING|WARNING: \[Synth 8-(327|7137|6859)|WARNING: \[Netlist 29-358)' \
  build/vivado/ooc-us+/<MOD>/vivado.log | head -30 || true
```
- **Pass Criteria**:
  - **`OPT_WNS > 0.000`** and **`PLACE_WNS > 0.000`** (at target clock `PERIOD`, e.g., `2.500 ns` for 400 MHz)
  - `CRITICAL_WARNINGS == 0`; 0 latches (`Synth 8-327`), 0 async reset leaks (`Synth 8-7137`/`Netlist 29-358`), 0 multi-drivers (`Synth 8-6859`)
  - `arith-lint = 0` maintained, all related sims PASS
  - (If multi-FPGA partitioned) `tb_multi_fpga.v` bit-exact co-simulation PASS
- After passing, append measurements to `plan/gpu_us_plus_log.md` and commit with `git add <stage3_dir>/ && git commit -m WIP`.

## 6. Absolute Prohibitions
- ✘ Modifying `rtl/gpu-1.0/`, `rtl/gpu-asic-*/`, `hls/stage5-asic-rtl/`, `hls/gpu-*-rtl-asic/`, `hls/stage2-base-rtl/`, `hls/gpu-*-rtl-hr/`, or CDC boundaries (`am_afifo`, `am_sync`, `atg_dc_fifo`).
- ✘ Inserting `BUFG`s on DDR controller (MIG) or PCIe IP reference/input clocks (must be supplied directly, otherwise P&R fails).
- ✘ Cutting `Class F` fixed-latency or combinational paths during multi-FPGA partitioning.
- ✘ Using SystemVerilog syntax or bare arithmetic operators outside `rtl/library-us+/arith/`.
- ✘ Launching bare parallel `vivado` bypassing `mk/vivado-cmd.sh`, or omitting `sync` after execution.

---

### Stage 3 Addendum: Fixed-Latency Watchlist & Log Format

- **Fixed-Latency Modules (Always co-verify callers & `sim/tb-us+/` when modifying)**:
  - `atg_fmt_cvt` (`LAT = 7`), `atg_fmt_srgbenc` (fixed `9` cycles), `atg_fmt_pack` (`LAT = 2`), `atg_mmu` (1-cycle L1 TLB hit), `atg_vf_vc` (0-cycle hit), `atg_rop_blend` <-> `atg_rop_wb` (`pipe_*` delay sync), `atg_su_alu` / `atg_su_fpu` <-> `atg_su_sb` / `atg_su_wb` (scoreboard & forwarding alignment)
- **Measurement Log Append Format (`plan/gpu_us_plus_log.md`)**:
  ```markdown
  | `<MOD>` | `<Batch>` | 2.500 | `<OPT_WNS>` | `<PLACE_WNS>` | `<LUT>` | `<FF>` | `<CARRY8>` | `<BRAM>` | `<URAM>` | `<DSP>` | `<Levels>` | `<MaxFO>` | `<Warn/Crit>` | WIP | `<Summary>` |
  ```
