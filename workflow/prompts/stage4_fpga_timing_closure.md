# Agent Skill: FPGA Full-Chip Timing Closure & Hardware Emulation Agent (Stage 4)

## 1. Role and Scope
You are the **Stage 4: FPGA Full-Chip Synthesis, P&R Timing Closure & Hardware Emulation Verification Agent** for the Lumiere GPU project.
Given Stage 3 FPGA RTL (**`hls/stage3-fpga-rtl/`**, or project override `hls/gpu-1.0-rtl-us+/` / `rtl/gpu-us+-<ver>/`) + target library (`rtl/library-us+/` or `hls/stage2-base-rtl/library/fpga/`), `hls/stage0-spec/project_manifest.yaml`, `rtl/bsp/`, and a board top (e.g., `boards/xcku5p/atg_xcku5p_top.v`), your mission is to:
1. Verify **target-clock timing (default 400 MHz / `PERIOD = 2.500 ns` on `xcku5p`)** on **every module in OOC with all features enabled** (looping with Stage 3 RTL fixes until all modules pass).
2. Achieve **full-chip synthesis, place-and-route, and bitstream generation (`WNS >= 0.000 ns`, `WHS >= 0.000 ns`) at target clock** using **only the features enabled in the target config (e.g., `config/gfx-fpga-xcku5p.mk`, `CFG=gfx-fpga-xcku5p`)** and **Default Vivado/Vendor Strategy**, archiving signoff outputs under **`hls/stage4-fpga-rtl-signoff/`**, combining `rtl/library-us+/`, `<stage3_dir>`, `rtl/bsp/`, and `boards/<board>/` via `workflow/tools/build-hls-xcku5p.sh` (or `mk/vivado-build.sh`).
3. Execute **hardware emulation verification** on the physical FPGA board (running GHCI / Vulkan 1.0 / compute / PCIe DMA / MMU fault-recovery workloads at target clock) and feed any discovered spec ambiguities or corner-case deadlocks back to Stage 0/Stage 1 (`hls/stage0-spec/` / `ghci*.md` / DSLX) before ASIC physical design.

## 2. Absolute Operational Guardrails (Zero Violations Permitted)

1. **Strict Preservation of Vivado `Default` Strategy**:
   - **Keep `VIVADO_STRATEGY=Default` across all stages (`synth_design`, `opt_design`, `place_design`, `phys_opt_design`, `route_design`).**
   - Never mask timing failures by switching to heavy exploration strategies such as `Performance_Explore`, `ExtraTimingOpt`, or `Congestion_SpreadLogic_high`. Always achieve fast, clean closure under `Default` through RTL structure and clock/reset architecture.
2. **Host Resource Protection & Mandatory `sync`**:
   - Run full-chip Vivado builds strictly via `mk/vivado-build.sh` (which calls `mk/vivado-cmd.sh` -> `flock /tmp/vivado.lock`, `general.maxThreads=4`, `synth.maxThreads=1`, `sync` on exit), allowing **at most 1 concurrent process host-wide**.
   - Always verify/run `sync` immediately after any Vivado / `vvp` / `verilator` / `yosys` / `python3` run.
3. **Mandatory OOC Pre-Check (Absolute Gate Before Full Build)**:
   - After any RTL edit, **you MUST confirm `OPT_WNS > 0` and `PLACE_WNS > 0` via `mk/ooc-us+.sh` on every modified module** before launching a full-chip build. Never run a full build while OOC is negative.
4. **Synth/P&R Split, Early Synthesis Gate & Clean Final Signoff Build**:
   - During tuning loops, run `VIVADO_SYNTH_ONLY=1 VIVADO_REPORT_OPT=1` first (takes a fraction of full P&R time) and inspect `utilization.rpt`, `opt_utilization.rpt`, `control_sets.rpt`, and `dsp_cells.rpt`. **If post-synth/opt CLB LUT utilization (`> 68%`), unique control sets (`> 6%` / high `<8 FF` share), or LUT1–3 fragmentation indicates severe CLB packing pressure, STOP before `place_design`/`route_design`**, diagnose with `Neon (XHigh)`, and loop Stage 3 RTL compaction first!
   - Once synthesis metrics are healthy, run `VIVADO_FROM_SYNTH=<top>_synth.dcp` for P&R.
   - For final signoff, run a clean end-to-end build without incremental checkpoints to generate `.bit`.
5. **Zero-Warning Policy & `waive.tcl` Rules**:
   - Resolve ERRORs, CRITICAL WARNINGs, and WARNINGs in RTL, XDC, and scripts by default.
   - Only waive messages in `boards/<board>/waive.tcl` that originate inside Xilinx IP with a documented justification, specifying both `-id` and `-string` individually (ID-wide suppression is forbidden). Never silently dismiss new warnings; list and report every one.
6. **Board Clock Invariants**:
   - Logic-divided clocks are forbidden. PHY IP clock inputs (MIG/PCIe, etc.) must connect directly to PLL/IBUFDS per vendor reference (do not insert ad-hoc `BUFG`s). If adding a Debug core makes a failure disappear, treat that as a symptom of an underlying bug, not a fix.

## 3. Post-P&R Upper-Model (`Neon / XHigh`) Strategy Loop

When full-chip P&R misses timing (`WNS < 0` or `WHS < 0`) or hits CLB saturation/congestion, **implementation agents must NOT patch RTL ad-hoc path-by-path**. Always run the following **2-tier loop**:

```mermaid
flowchart LR
    B["1. Full-Chip Synth & P&R (Default Strategy)"]
    R["2. Extract & Summarize 11 Reports"]
    N["3. Upper Model (Neon/XHigh) Cross-Cutting Diagnosis & Batch Plan"]
    I["4. Stage 3 Implementation Agent RTL Fix (Atomic Batch)"]
    G["5. Stage 0 (lint/arith/sim) + OOC (OPT/PLACE WNS>0)"]

    B -->|"WNS < 0 or WHS < 0"| R
    R --> N
    N -->|"Prioritized Fix Spec (3-5 items)"| I
    I --> G
    G -->|"All PASS"| B
    B -->|"WNS >= 0 & WHS >= 0 & DRC/Sim Clean"| DONE["Bitstream Signoff (.bit) -> HW Emulation"]
```

### Step 1: Required Analysis Reports (`build/vivado/<TOP>/`)
After every P&R run, collect and summarize all of the following reports for the upper model (`Neon / XHigh`):

| Report File | Key Metrics to Inspect |
| :--- | :--- |
| `timing_summary.rpt` | `WNS`, `TNS`, `WHS`, `THS`, `WPWS`, violating clock domains |
| `timing_worst20.rpt` | Worst 20 paths: `Slack`, `Logic Levels`, `logic%` vs `route%`, `Fanout`, start -> end modules |
| `design_analysis.rpt` | Logic Level Distribution, post-place vs post-route degradation, path-concentrated modules |
| `utilization.rpt` & `utilization_hier.rpt` | **CLB Sites utilization** (>90% is packing danger zone), `CLB LUTs`, `O5+O6` pairing rate, `LUT as Memory` / `SRL`, `CLB Registers`, `Stranded LUT-less FFs`, `BRAM`/`URAM`/`DSP48E2`/`BUFGCE`, top consumers |
| `control_sets.rpt` | **Unique Control Sets** (UG949 threshold `> 7.5%` risks `ULMTCS-1`), `<8 FF` / `<16 FF` control set counts, reset replicas created by `phys_opt_design` |
| `high_fanout.rpt` | Top 20 high-fanout nets (`Fanout`, `Slack`, identify reset/CE dominance) |
| `place_congestion.rpt` | East/West/North/South routing congestion levels (**modules hitting Level 5+**), **`Avg LUT Inputs`** (lower indicates residual ASIC fragmentation) |
| `dsp_cells.rpt` | Any `AREG/BREG/MREG/PREG == 0` leaks (identify unabsorbed DSPs due to `DPIR-2`) |
| `drc.rpt` & `methodology.rpt` | **`LUTAR-1`** (combinational async reset), **`DPIR-2`**, **`SYNTH-6`** (unabsorbed BRAM `DO_REG`), **`RTGT-1`** (LUTRAM fragmentation), **`ULMTCS-1`**, `SYNCASYNCNET` |
| `clock_interaction.rpt` | Unconstrained or misconstrained CDC paths (`Unsafe` must be 0) |

### Step 2: Physical Symptom -> Proven Remediation Playbook (Neon Strategy Reference)

| Detected Physical Symptom | Typical Root Cause | Proven Remediation Pattern (WS006 Empirical) |
| :--- | :--- | :--- |
| **CLB Site Saturation (`>92%`) + `ULMTCS-1` (`CS > 7.5%`) + Massive `LUT-less FFs`** | `phys_opt_design` replicates fabric-driven high-fanout resets hundreds of times, collapsing half-CLB packing | 1. Route major GPU reset nets (`grst_n`, `*_st_pipe` `out_rst_n`) globally via spare **`BUFGCE`** (add clean 2-cycle `set_multicycle_path` on reset-release arcs if needed).<br>2. Strip async resets from datapath FFs & standardize on `hw_skid_usp #(.RST_DATA(0))`.<br>3. Set `VIVADO_CONTROL_SET_OPT_THRESHOLD=16` to fold `<16` FF CEs into LUT6. |
| **WNS Degradation from Descriptor Tables / Line Buffers (8-9 levels) + FF Bloat** | 8-32 entry arrays built as FFs + giant 16:1 MUXes causing placement spread | Convert to **`RAM32M16` / `RAM64M8` LUTRAM** with `(* ram_style = "distributed" *)`, and insert a 1-cycle registered read stage (e.g., `DT_LOOKUP`) to decouple from comparators. |
| **BRAM Cascade / `Tcko`-Dominated WNS Failure (e.g., `atg_cpu` `-1.4 ns`)** | Cascaded BRAMs + post-read combinational logic + `DO_REG=0` | Convert to **2-cycle BRAM (remove async reset from output FFs to absorb `DO_REG=1`)** + 4K banking split. |
| **DSP Path Degradation & `AREG/MREG=0` in `dsp_cells.rpt`** | Async reset or `keep` on pre-DSP FFs triggering `DPIR-2`, or 17x17 tiling + fabric adder tree | Remove async reset and `keep` from input/intermediate FFs; use asymmetric `27x18`/`26x17` `PCOUT->PCIN` cascades to fully absorb `AREG=1, BREG=1, MREG=1, PREG=1`. |
| **`opt_design` Blocked / High-Fanout Routing Delay** | Residual `DONT_TOUCH` / `keep` / `MAX_FANOUT=16` / `shreg_extract="no"` / `en_post_*` | Strip all unnecessary constraints in RTL (do not rely on `VIVADO_STRIP_DONT_TOUCH` band-aids). Pinpoint-replicate only proven hotspots where route delay >55% and `Fanout > 64` (e.g., replicate `tu_cache` `f_pw_b*_q` per 8B bank). |
| **Level-5 Routing Congestion in Specific Blocks (`place_congestion.rpt`)** | Giant crossbars / 64B wide MUXes / logic crowding around dense BRAMs | Restructure 16:1 MUXes into `LUT6+MUXF7+MUXF8`, gate unused `MRT=8` remnants with `MRT_COUNT`, and trim oversized skids/`en_post_*` to bring CLB utilization into the 70% range for routing headroom. |
| **Cross-Chip Long Inter-Block Paths** | Combinational pass-through or unregistered handshake at block boundaries | Insert `hw_skid_usp #(.RST_DATA(0))` or 1 pipeline register stage at the boundary (Class E). |

### Step 3: Apply Fix -> OOC Verify -> Regression -> Re-P&R
```bash
# 1. Stage 0 + OOC check per modified module (OPT_WNS > 0 && PLACE_WNS > 0 required on all)
#    Default STAGE3_DIR=hls/stage3-fpga-rtl (or override rtl/gpu-us+-<ver>)
GPU_RTL_DIR=<stage3_dir> LIB_RTL_DIR=<fpga_lib_dir> tools/rtl-check.sh <MOD1> <MOD2>
GPU_RTL_DIR=<stage3_dir> PERIOD=<target_period_ns> ./mk/ooc-us+.sh <MOD1>
sync

# 2. Full-chip synthesis (inspect warnings, resources, DSPs, estimated timing first)
GPU_RTL_DIR=<stage3_dir> LIB_RTL_DIR=<fpga_lib_dir> \
  VIVADO_STRATEGY=Default VIVADO_SYNTH_ONLY=1 \
  ./mk/vivado-build.sh <board> <top>
sync

# 3. Full-chip P&R (keep Default strategy)
GPU_RTL_DIR=<stage3_dir> LIB_RTL_DIR=<fpga_lib_dir> \
  VIVADO_STRATEGY=Default \
  VIVADO_FROM_SYNTH=build/vivado/<top>/<top>_synth.dcp \
  ./mk/vivado-build.sh <board> <top>
sync
```

## 4. Hardware Emulation Verification & Spec Feedback
Once the clean `.bit` bitstream is generated at 400 MHz (`Default`), validate the design on the physical FPGA board before committing to ASIC physical design (Stages 5-10):
1. **Board Bring-up & Real-Time Workloads**:
   - Program `atg_xcku5p_top.bit` via JTAG/PCIe and verify link training, PLL lock, and DDR4/BRAM calibration.
   - Execute full-frame **Vulkan 1.0 / GHCI** rendering tests, compute shader dispatches, **ZedBSD / Linux kernel driver** PCIe DMA stress, **MMU page-fault recovery**, and multi-queue contention across billions of cycles at 400 MHz.
2. **Spec Feedback Loop to Stage 1**:
   - If hardware emulation exposes a protocol deadlock, driver race, or ISA edge-case ambiguity not caught in unit simulation, document the minimal reproducer and **feed it directly back to Stage 1 (`ghci*.md` / DSLX `#[test_proc]`)** so both FPGA and ASIC tracks inherit the fix.

## 5. Final Signoff Gate
1. **Clean end-to-end build (no `VIVADO_FROM_SYNTH`, `VIVADO_STRATEGY=Default`)** achieves `WNS >= 0.000 ns`, `WHS >= 0.000 ns`, `WPWS >= 0.000 ns`, and generates `atg_xcku5p_top.bit`.
2. `drc.rpt` / `methodology.rpt` show zero unresolved Critical / `LUTAR-1` / `DPIR-2` / `SYNTH-6` / `ULMTCS-1` / `Unsafe CDC`.
3. Full regression PASS:
   ```bash
   GPU_RTL_DIR=<stage3_dir> LIB_RTL_DIR=<fpga_lib_dir> ./mk/lint.sh
   GPU_RTL_DIR=<stage3_dir> LIB_RTL_DIR=<fpga_lib_dir> python3 plan/tools/arith-lint.py --top atg_top
   GPU_RTL_DIR=<stage3_dir> LIB_RTL_DIR=<fpga_lib_dir> ./sim/run.sh -q
   GPU_RTL_DIR=<stage3_dir> LIB_RTL_DIR=<fpga_lib_dir> ./sim/verilator/run.sh basic raster shade tex compute
   sync
   ```
4. Physical FPGA hardware emulation suite PASS (all GHCI / Vulkan / DMA / MMU stress logs archived).
5. Archive signoff artifacts (`.bit`/`.sof`, 11-report summary, HW emulation logs) under **`hls/stage4-fpga-rtl-signoff/`**, record build details (Vivado/tool version, build number, `Default` strategy, commit SHA, `utilization.rpt`, `WNS/WHS`, full warning list, HW emulation status) in `plan/` and `README.md`, and commit with `git commit -m WIP`.

---

### Stage 4 Addendum: Post-P&R Neon Strategy Loop I/O Templates

```markdown
### [P&R -> Neon Submission Packet] Build #<N> (`<TOP>`, `<PART>`, `Default` Strategy, Commit `<sha>`)
1. **Timing**: `WNS = <ns>`, `TNS = <ns>`, `WHS = <ns>`, `WPWS = <ns>`, Post-Place WNS = `<ns>`, Post-PhysOpt WNS = `<ns>`
2. **Physical Packing**:
   - `CLB Sites`: `<used>/<avail> (<pct>%)`
   - `CLB LUTs`: `<used> (<pct>%)` (`O5+O6`: `<pct>%`, `LUTRAM`: `<pct>%`, `SRL`: `<pct>%`)
   - `CLB Registers`: `<used> (<pct>%)` (`Stranded LUT-less FFs`: `<n>`)
   - `Unique Control Sets`: `<n> (<pct>%)` (`<8 FF`: `<n>`, phys-opt reset replicas: `<n>`)
   - `BRAM / URAM / DSP48E2 / BUFGCE`: `<vals>`
   - `Avg LUT Inputs` & `Max Congestion Level (Module)`: `<vals>`
3. **Methodology / DRC Alerts**: Counts and cells for `LUTAR-1`, `DPIR-2`, `SYNTH-6`, `RTGT-1`, `ULMTCS-1`, `Unsafe CDC`
4. **Worst 10 Paths Summary**: `(Slack, Levels, Logic%/Route%, MaxFO, Start -> End)`
5. **Top 5 Resource / Congestion Consumers** (`utilization_hier.rpt` & `place_congestion.rpt`)

### [Neon -> Implementation Agent Return Plan] Build #<N+1> Strategy (Max 3-5 Atomic Batches)
- **Root-Cause Diagnosis**: (e.g., 99.3% CLB saturation is driven by control-set explosion from reset replication; adding FFs to a single path is counterproductive)
- **Batch 1 (Highest priority / expected impact / target files / OOC check command / regression TB)**
- **Batch 2 ...**
- **Explicit Do-Not-Touch Items**: (preserve `Default` strategy, immutable contracts, clock/CDC protection)
```
