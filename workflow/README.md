# Lumiere GPU 11-Stage (Stages 0–10) AI-Assisted RTL & Physical Design Workflow

A unified 11-stage workflow translating raw hardware specifications (`ghci*.md`, `spec/*.md`, architecture docs) through **Stage 0 Spec Refinement & Target/Protocol Agreement** (`hls/stage0-spec/`), Google XLS (DSLX), human-readable Verilog-2005 RTL, Target-FPGA prototyping/emulation, and 5nm 1.7 GHz (`588 ps`) ASIC RTL-to-Signoff.

- Original 5-stage pilot study: [WS015](../plan/ws015/ws.md)

---

## 1. Executive Vision & Core Design Principles

### 1.1 Executive Vision

In advanced process nodes (5nm / 3nm), frontend architectural decisions—pipeline depth, SRAM latency, NoC topology, and fanout structure—directly determine backend physical convergence (routing congestion, IR-drop, clock skew, and Setup/Hold closure). Traditional waterfall EDA flows suffer from three structural bottlenecks:

1. **Frontend–Backend Disconnect**: Structural bottlenecks exposed during physical design (crossbar congestion, combinational logic immediately following SRAM outputs, wide fanout nets, chip-crossing paths) are only fed back to RTL refactoring through ad-hoc, manual iterations.
2. **Target-Agnostic Model vs. Implementation Optimization**: Maintaining a single specification (`ghci*.md`) across conflicting physical targets—FPGA (UltraScale+ LUT6 / DSP48E2 / 400 MHz) and ASIC (5nm 1.7 GHz / 13 FO4 / `FO<=16` / `SRAM lat=2`)—leads to `` `ifdef `` pollution and maintenance collapse if not cleanly branched.
3. **Role Confusion Between LLM and EDA**: Blind parameter sweeping in Tcl scripts fails to fix architectural flaws, while asking an LLM to approximate physical calculations (DRC, parasitic extraction, MCMM STA) destroys sign-off reliability.

This 10-stage architecture resolves these bottlenecks through four core design principles:

- **Principle 1 — Agreed Spec Contract (Stage 0) + Single Source of Truth (Stage 1) + Human-Readable Common Baseline (Stage 2)**: Stage 0 locks block boundaries, latency-insensitive `chan<>` bit-packing, `library_mode`, and FPGA/ASIC targets in `hls/stage0-spec/project_manifest.yaml`. Functional specification is centralized in Google XLS (DSLX) in Stage 1. Stage 2 completes arithmetic library separation (`arith-lint=0`, or auto-generates libraries when `library_mode: auto_generate`), AMBA NoC wrapping, and human-readable Verilog-2005 refactoring. Both the FPGA track (Stages 3–4) and the ASIC track (Stages 5–10) branch from this clean, maintainable RTL baseline.
- **Principle 2 — Strict Role Separation (LLM = Intent, Structure, Diagnosis; EDA = Deterministic Physics)**: LLM agents (implementation agents + `Gemini Neon (XHigh)` strategic reviewer) handle architectural transforms, constraint intent (Floorplan/Power/CTS/Routing/ECO intent), cross-report diagnosis, and RTL reverse feedback. Numerical solvers, detailed placement/routing, 5nm EUV DRC, RC extraction, MCMM STA, and LVS/EM/IR remain strictly behind a **Hard EDA Boundary** executed by deterministic EDA engines.
- **Principle 3 — Structural Reverse Feedback from Physical Design to RTL**: Structural defects identified in Stages 6–10 that cannot be absorbed by P&R are emitted as structured feedback packets back to Stage 5 (ASIC RTL) or Stage 2 (common architecture), enabling true RTL–Physical co-optimization.
- **Principle 4 — Stages 1–5 100% OSS Process (Zlib-Publishable RTL) + Stages 6–10 EDA & PDK Mandatory (Dual-Track `PhysicalContext`)**:
  - **Stages 1, 2, and 5** use 100% open-source tools (`Google XLS`, `Verilator`, `Icarus Verilog`, `Yosys`, `arith-lint.py`) with zero commercial EDA or PDK dependencies, producing clean, technology-neutral, Zlib-publishable Verilog-2005 RTL. *(Stages 3–4 target Xilinx Vivado for physical FPGA prototyping and hardware emulation.)*
  - **Stages 6–10** require a real EDA engine and a real PDK (`.lib`, `.lef`, `.gds`, DRC/LVS decks). Every Stage 6–10 prompt supports **Dual-Track Execution** behind a unified `PhysicalContext` abstraction:
    1. **Track A — OSS EDA + Open PDK (R&D Experimentation)**: `OpenROAD` / `ORFS` + `OpenSTA` + `OpenRCX` + `KLayout`/`Magic` + `Yosys EQY` + **`ASAP7` 7nm PDK** (with `FakeRAM2.0` and 5nm `1.7 GHz` scaling factors).
    2. **Track B — Commercial EDA + Foundry 5nm PDK (Production Adopters)**: `Synopsys` (`Fusion Compiler`/`ICC2`, `StarRC`, `PrimeTime`, `IC Validator`, `RedHawk-SC`, `Formality`) or `Cadence` (`Innovus`, `Quantus`, `Tempus`, `Pegasus`, `Voltus`, `Conformal`) + **Foundry 5nm PDK**.

---

## 2. 11-Stage Workflow Overview (Stages 0–10)

### 2.1 End-to-End Pipeline Flow

```mermaid
flowchart TD
    RAW["Raw Spec: ghci*.md / spec/*.md / Arch Doc"] --> S0

    subgraph FE["Frontend, Spec Contract & Common RTL Baseline (100% OSS)"]
        S0["Stage 0: Spec Refinement, Block Split & Target/Protocol Agreement (hls/stage0-spec/)"]
        S1["Stage 1: Spec -> XLS (DSLX) + Functional Sim (hls/stage1-xls/)"]
        S2["Stage 2: XLS -> Base RTL + HR Transform + Cond. Lib Gen (hls/stage2-base-rtl/)"]
        S0 -->|"User Agreement + project_manifest.yaml"| S1
        S1 -->|"typecheck/test=0 & Neon APPROVE"| S2
    end

    S2 -->|"FPGA Track"| S3
    S2 -->|"ASIC Track (100% OSS)"| S5

    subgraph FPGA["FPGA Prototyping & Emulation Track (Target-FPGA Driven)"]
        S3["Stage 3: Target-FPGA Arch Opt / Multi-FPGA Partitioning (hls/stage3-fpga-rtl/)"]
        S4["Stage 4: FPGA Timing Closure + HW Emulation (hls/stage4-fpga-rtl-signoff/)"]
        S3 -->|"OOC WNS>0 & arith-lint=0"| S4
        S4 -.->|"11-Report + Neon Strategy Loop"| S3
    end

    S4 -.->|"HW Workload & Driver Bug Feedback to Spec"| S0

    subgraph ASIC["ASIC RTL (OSS) & Physical Design Track (EDA + PDK Mandatory, 5nm 1.7 GHz)"]
        S5["Stage 5: ASIC Design Rules (588 ps / 13 FO4 / FO<=16 / SRAM lat=2) + ICG & DFT (hls/stage5-asic-rtl/)"]
        S6["Stage 6: ASIC Floorplan & Power Planning (hls/stage6-asic-floorplan/)"]
        S7["Stage 7: ASIC Placement (hls/stage7-asic-placement/)"]
        S8["Stage 8: ASIC Clock Tree Synthesis (hls/stage8-asic-cts/)"]
        S9["Stage 9: ASIC Routing (hls/stage9-asic-routing/)"]
        S10["Stage 10: ASIC Filler / Metal-Fill & Sign-off (hls/stage10-asic-signoff/)"]

        S5 -->|"Yosys cmos3 PASS & asic/dw compat"| S6
        S6 -->|"Die/Macro/IR-drop Gate"| S7
        S7 -->|"Congestion/HPWL/Legalize Gate"| S8
        S8 -->|"Skew/Insertion/Hold Gate"| S9
        S9 -->|"DRC=0 & Post-Route Timing Gate"| S10

        S6 -.->|"Macro/NoC/SRAM Reverse Feedback"| S5
        S7 -.->|"Local Congestion/High-FO Reverse Feedback"| S5
        S8 -.->|"Clock Skew/Hold Reverse Feedback"| S5
        S9 -.->|"Routing Bottleneck/Crossbar Split ECO"| S5
        S10 -.->|"Sign-off ECO / Margin Rollback"| S6
    end

    S10 --> GDS["Tape-out Ready GDSII / OASIS + Sign-off Package"]
```

### 2.2 11-Stage Pipeline Summary

| Stage | Name | Prompt | Primary Inputs | Primary Outputs | Key Verification Gate | LLM vs. EDA Axis |
| :---: | :--- | :--- | :--- | :--- | :--- | :--- |
| **Stage 0** | Spec Refinement, Block Split & Target/Protocol Agreement | [stage0_spec_refinement.md](prompts/stage0_spec_refinement.md) | Raw `ghci*.md`, `spec/*.md`, arch docs | `hls/stage0-spec/{top.md, protocols.md, project_manifest.yaml, blocks/*.md}` | 5-item User-Agreement Checklist complete, 0 `TBD`s, `chan<>` bit-packing locked | LLM-driven + Human agreement |
| **Stage 1** | Spec → XLS (DSLX) + Functional Sim | [stage1_spec_to_xls.md](prompts/stage1_spec_to_xls.md) | `hls/stage0-spec/` (or `ghci*.md`, `atg1.md`) | `hls/stage1-xls/` *(or override `hls/gpu-1.1/`)*, `#[test]`/`#[test_proc]` | `./hls/run.sh typecheck` & `test` (0 failures) + `Neon` `APPROVE` | LLM-driven + XLS interpreter |
| **Stage 2** | XLS → Base RTL + HR Transform + Cond. Lib Gen | [stage2_xls_to_rtl_hr.md](prompts/stage2_xls_to_rtl_hr.md) | `hls/stage1-xls/`, `project_manifest.yaml`, `protocols.md` | `hls/stage2-base-rtl/*.v`, `atg_<mod>_amb_wrap.v`, *(opt. `library/`)* | `check_ir_equivalence_main`, `arith-lint=0`, `Verilator -Wall` 0 warn, `iverilog` cycle-exact, 0 SSA artifacts | XLS codegen + Python tools + LLM refactoring |
| **Stage 3** | Target-FPGA Arch Optimization & Multi-FPGA Partitioning | [stage3_fpga_lut6_and_partition.md](prompts/stage3_fpga_lut6_and_partition.md) | `hls/stage2-base-rtl/`, `project_manifest.yaml` (`fpga.*`) | `hls/stage3-fpga-rtl/`, Partitioned RTL + TDM/GTY bridges | `tools/rtl-check.sh`, `sim/run.sh :ku`, OOC (`OPT_WNS>0`, `PLACE_WNS>0`), multi-FPGA co-sim | LLM arch opt + hypergraph partition + FPGA OOC |
| **Stage 4** | FPGA Timing Closure & HW Emulation | [stage4_fpga_timing_closure.md](prompts/stage4_fpga_timing_closure.md) | `hls/stage3-fpga-rtl/`, FPGA lib, `rtl/bsp/`, `boards/` | `hls/stage4-fpga-rtl-signoff/` (`.bit`/`.sof`, 11-report summary, HW logs) | All OOC PASS, Full-Chip `Default` `WNS>=0`/`WHS>=0`, DRC=0, regression + HW emulation PASS | Vendor P&R + `Neon` 11-report strategy loop |
| **Stage 5** | ASIC Design Rules (5nm 1.7 GHz) + ICG & DFT Hooks | [stage5_asic_design_rules.md](prompts/stage5_asic_design_rules.md) | `hls/stage2-base-rtl/`, `project_manifest.yaml` (`asic.*`) | `hls/stage5-asic-rtl/` (`asic` & `dw` compatible) | Yosys `cmos3 <= 12` (13 FO4), `FO<=16`, `Feedthrough=0`, `MemRd>0=0`, `MemIn>2=0`, `RstInD/EN=0`, `arith-lint=0`, `hw_icg`/DFT hooks | LLM pipeline split + Yosys `cmos3` audit |
| **Stage 6** | ASIC Floorplan & Power Planning *(EDA + PDK)* | [stage6_asic_floorplan.md](prompts/stage6_asic_floorplan.md) | `hls/stage5-asic-rtl/`, `.lib`/`.lef`, macro list | `hls/stage6-asic-floorplan/` (`.def`, `.upf`, `.sdc`, `.syn.v`, PG mesh, IR-drop) | 0 macro overlap/halo violations, 55–68% util, PDN connectivity & IR-drop within budget, UPF clean | LLM topology/intent + EDA legalize/PDN solver |
| **Stage 7** | ASIC Placement *(EDA + PDK)* | [stage7_asic_placement.md](prompts/stage7_asic_placement.md) | `hls/stage6-asic-floorplan/`, `.lib`/`.lef` | `hls/stage7-asic-placement/` (Placed `.def`, opt `.v`, congestion/timing) | `check_legality` 0 errors, Well-Tap/Endcap 100%, congestion & pre-CTS timing within budget | EDA analytical placer + LLM congestion/bound control |
| **Stage 8** | ASIC Clock Tree Synthesis (CTS) *(EDA + PDK)* | [stage8_asic_cts.md](prompts/stage8_asic_cts.md) | `hls/stage7-asic-placement/`, `.sdc`, ICG/CDC list | `hls/stage8-asic-cts/` (CTS `.def`/`.v`, clock QoR, Setup/Hold) | Skew `<= 25 ps` (scaled), uncertainty `<= 70 ps`, max tran/cap 0, Setup/Hold converging | LLM clock intent/diagnosis + EDA DME/CCOpt & OCV |
| **Stage 9** | ASIC Routing *(EDA + PDK)* | [stage9_asic_routing.md](prompts/stage9_asic_routing.md) | `hls/stage8-asic-cts/`, NDR/layer constraints | `hls/stage9-asic-routing/` (Routed `.def`/`.v`, `.spef`, DRC/SI reports) | Detail route DRC=0, Antenna=0, Post-Route SI timing converging | EDA geometric router + LLM NDR/layer/ECO plan |
| **Stage 10** | ASIC Filler / Metal-Fill & Sign-off *(EDA + PDK)* | [stage10_asic_signoff.md](prompts/stage10_asic_signoff.md) | `hls/stage9-asic-routing/`, `hls/stage5-asic-rtl/`, decks | `hls/stage10-asic-signoff/` (`.gds`/`.oasis`, `.spef`, sign-off reports, ECO) | All-corner Setup/Hold `WNS>=0`/`WHS>=0`, DRC=0, LVS=Clean, EM/IR PASS, LEC=Equivalent | Golden Sign-off EDA (absolute authority) + LLM triage/ECO |

### 2.3 Standardized Output Directory Map & `project_manifest.yaml` Contract

All stages emit artifacts to standardized default directories under `hls/` (with explicit project overrides such as `hls/gpu-1.1/` supported via `project_manifest.yaml`):

| Stage | Standardized Default Directory | Key Artifacts |
| :---: | :--- | :--- |
| **Stage 0** | `hls/stage0-spec/` | `top.md`, `blocks/<block>.md`, `protocols.md`, `project_manifest.yaml` |
| **Stage 1** | `hls/stage1-xls/` *(or override e.g. `hls/gpu-1.1/`)* | `<block>/<block>.x`, `common/*.x`, `#[test]` / `#[test_proc]` |
| **Stage 2** | `hls/stage2-base-rtl/` | `<block>/atg_<mod>_{core,}.v`, `atg_<mod>_amb_wrap.v`, *(opt. `library/`)* |
| **Stage 3** | `hls/stage3-fpga-rtl/` | Target-FPGA optimized `<block>/*.v`, multi-FPGA partition tops & bridges |
| **Stage 4** | `hls/stage4-fpga-rtl-signoff/` | Signed-off `.bit`/`.sof`, 11-report summary, HW emulation logs |
| **Stage 5** | `hls/stage5-asic-rtl/` | ASIC-rule-compliant `<block>/*.v` (`13 FO4`, `FO<=16`, `SRAM lat=2`, `hw_icg`/DFT) |
| **Stage 6** | `hls/stage6-asic-floorplan/` | `stage6_fp.def`, `atg_top.upf`, `atg_top.sdc`, `atg_top.syn.v`, `stage6_metrics.json` |
| **Stage 7** | `hls/stage7-asic-placement/` | `stage7_placed.def`, `stage7_placed.v`, `stage7_metrics.json` |
| **Stage 8** | `hls/stage8-asic-cts/` | `stage8_cts.def`, `stage8_cts.v`, `stage8_metrics.json` |
| **Stage 9** | `hls/stage9-asic-routing/` | `stage9_routed.def`, `stage9_routed.v`, `stage9_routed.spef`, `stage9_metrics.json` |
| **Stage 10** | `hls/stage10-asic-signoff/` | `atg_top_final.gds`, `atg_top_final.v`, `atg_top_final.def`, `.spef`, sign-off ledger |

`hls/stage0-spec/project_manifest.yaml` is the single machine-readable contract linking Stages 0–10:
- `flow_mode`: `"fpga_only"` | `"fpga_and_asic"` | `"asic_only"`
- `paths`: Standardized `stage0_spec` .. `stage10_asic_signoff` directory map (or project overrides).
- `protocols`: Inter-block default (`valid_ready` vs. `lumiere_amba_noc` / `custom`), `LINE_BYTES`, `MAX_OUTSTANDING`, and `protocols.md` reference.
- `libraries.library_mode`: `"user_provided"` (existing `rtl/library*`) vs. `"auto_generate"` (triggers Stage 2 fallback library generation + `fp_strategy`: `dw_or_vendor_ip` | `xls_float_pipeline`).
- `fpga`: `family` (`xilinx_ultrascale_plus`, `xilinx_7series`, `intel_stratix10`, `intel_agilex`, `intel_arria10`, `generic_fpga`), `board`, `part`, `target_clock_mhz`, `mode` (`single_fpga` | `multi_fpga`), and `multi_fpga_topology`.
- `asic`: `process_node_nm`, `target_clock_ghz`, `fo4_ps`, `max_cmos3_depth`, `max_fanout`, `sram_latency`, `eda_track` (`oss_asap7_openroad` | `commercial_eda`).

---

## 3. Standard Backend File Formats & Dual-Track Execution Matrix (Stages 6–10)

### 3.1 Standard Backend File Formats

| Extension | Format Name | Role in ASIC Physical Design Flow (Stages 5–10) |
| :---: | :--- | :--- |
| **`.v`** | Verilog-2005 Netlist | Synthesizable RTL (Stage 5) or gate-level/post-ECO netlist (Stages 6–10) containing cell instances, hierarchy, ICGs, and scan/DFT hooks. |
| **`.sdc`** | Synopsys Design Constraints | Clock definitions (`1.7 GHz` / `588.2 ps`), clock uncertainty (`70 ps`), `set_clock_groups -asynchronous` for CDC, input/output delays, and false/multicycle paths. |
| **`.upf`** | Unified Power Format (IEEE 1801) | Power domains (`PD_TOP`, `PD_SU0..3`), supply nets (`VDD`/`VSS`), isolation cells, level shifters, and retention FF policies. |
| **`.lib`** | Liberty Timing & Power Library | Standard cell and SRAM macro NLDM/CCS delay tables, pin capacitances, setup/hold arcs, leakage/dynamic power, and footprint metadata. |
| **`.lef`** | Library Exchange Format | Abstract physical geometry for cells/macros: die/site dimensions, pin shapes/layers, routing blockages, and metal stack rules. |
| **`.def`** | Design Exchange Format | Physical design state: die/core bounding box, row definitions, placed/fixed macro and cell coordinates, I/O pins, PG mesh, and routed wire geometries. |
| **`.spef`** | Standard Parasitic Exchange Format | Extracted resistance and coupling capacitance (R/C) networks per net across PVT/RC corners (`Cmax`, `RCmax`, `Cmin`, `RCmin`) for STA/SI. |
| **`.gds`** | GDSII / OASIS | Final binary polygon layout database merged with standard-cell/SRAM GDS, fillers, and dummy metal-fill for foundry mask generation. |

### 3.2 Dual-Track Execution Matrix (Stages 6–10: EDA & PDK Mandatory)

All Stage 6–10 agents operate on standard `.v`/`.sdc`/`.upf`/`.lib`/`.lef`/`.def`/`.spef`/`.gds` artifacts via Tcl orchestration and normalized `PhysicalContext` reports:

| Dimension | Track A: OSS EDA + Open PDK (`ASAP7` / `ORFS`) | Track B: Commercial EDA + Foundry 5nm PDK |
| :--- | :--- | :--- |
| **Target PDK & Memories** | `ASAP7` 7nm `.lib`/`.lef`/`.gds` + `FakeRAM2.0` SRAMs (scaled to 5nm 1.7 GHz) | Foundry 5nm `.lib`/`.lef`/`.gds`, compiled SRAMs, `.upf` cells, foundry ruledecks |
| **Floorplan, Place, CTS, Route** | `OpenROAD` (`initialize_floorplan`, `rtl_macro_placer`, `pdngen`, `tapcell`, `global_placement`, `detailed_placement`, `TritonCTS`, `FastRoute`, `TritonRoute`) | `Synopsys Fusion Compiler` / `ICC2` or `Cadence Innovus` (full MCMM/NDR/SI/EUV coloring) |
| **Parasitic Extraction & STA/SI** | `OpenRCX` (`.spef`) + `OpenSTA` (multi-corner scaled) | `StarRC` / `Quantus` (`.spef`) + `PrimeTime` / `Tempus` (MCMM / POCV / SI / PBA) |
| **DRC / LVS / IR / EM** | `PDNSim` (static IR) + `KLayout` / `Magic` / `Netgen` (approx DRC/LVS) | `RedHawk-SC` / `Voltus` (Dynamic IR/EM) + `Calibre` / `IC Validator` / `Pegasus` |
| **Equivalence Checking (LEC)** | `Yosys EQY` (`equiv_induct` / `equiv_simple`) | `Formality` / `Conformal LEC` (Stage 5 Golden RTL vs. Stage 10 Post-ECO Netlist) |
| **Purpose & Sign-off Scope** | R&D, Tcl/constraint automation, RTL–Physical feedback verification (`workflow-verified`) | Silicon tape-out sign-off (`silicon-signoff`) |

---

## 4. Detailed Specifications: Stages 0–5 (Spec Contract, Open RTL & FPGA Prototyping)

### 4.0 Stage 0: Spec Refinement, Block Decomposition & Target/Protocol Agreement

| Attribute | Specification |
| :--- | :--- |
| **Inputs** | Raw user hardware specs (`ghci*.md`, `atg1.md`, `spec/*.md`, architecture docs) |
| **Outputs** | `hls/stage0-spec/{top.md, blocks/<block>.md, protocols.md, project_manifest.yaml}` |
| **Verification Gates** | All 5 Mandatory User-Agreement Checklist items confirmed with user; 0 `TBD`s; latency-insensitive `chan<>` boundaries & exact bit-packing locked |
| **Prompt** | [stage0_spec_refinement.md](prompts/stage0_spec_refinement.md) |

- **5-Item Mandatory User-Agreement Checklist**: (1) Spec completeness, gaps, reset/fault semantics; (2) Functional block decomposition & per-block boundaries; (3) Latency-insensitive `chan<>` design + default `valid/ready` vs. user-specified protocol (e.g., Lumiere AMBA NoC) & bit-packing lock; (4) Library RTL availability (`user_provided` vs. `auto_generate`); (5) Flow (`fpga_only` vs. `fpga_and_asic`), FPGA family/board/clock & single- vs. multi-FPGA topology, and ASIC node/clock/track.

### 4.1 Stage 1: Spec → XLS (DSLX) + Functional Simulation

| Attribute | Specification |
| :--- | :--- |
| **Inputs** | `hls/stage0-spec/` (`project_manifest.yaml`, `top.md`, `blocks/*.md`, `protocols.md`) or direct specs (`ghci.md`, `ghci-1.1.md`, `atg1.md`), `plan/dslx-style.md` |
| **Outputs** | Synthesizable DSLX model (`hls/stage1-xls/<block>/<block>.x`, or override e.g. `hls/gpu-1.1/`), exhaustive `#[test]` / `#[test_proc]` suite, `Gemini Neon (XHigh)` approval log (`APPROVE`) |
| **Verification Gates** | `./hls/run.sh typecheck` (0 errors), `./hls/run.sh test` (0 failures, full-tree regression), `Gemini Neon (XHigh)` Adversarial Review `APPROVE` |
| **Tools** | Google XLS DSLX toolchain (`/home/awe/tools/xls/`, `interpreter_main` via `./hls/run.sh`), `Gemini Neon (XHigh)` |
| **Prompt** | [stage1_spec_to_xls.md](prompts/stage1_spec_to_xls.md) |

- **Architectural Discipline (Prerequisites for Stages 2–10)**:
  - Compute submodules are written as pure `fn` without `chan<>`; `proc` and `chan<gpu_types::AmbReq>` / `chan<gpu_types::AmbRsp>` are placed only at inter-block and AMBA NoC boundaries.
  - Respect XLS constraints (`ForeignFunctionData` is 0-cycle combinational only; `--ram_configurations` supports `latency=1` only): separate `hw_fp_*` / `hw_fpu_core`, `hw_div`, `hw_mul (LAT>=2)`, ROMs > 256 entries, and `SRAM latency=2` across external channel boundaries in DSLX (with behavioral stubs in `Unit Tests`).
  - `#[extern_verilog(...)]` and FPGA/ASIC-specific hacks are strictly prohibited in DSLX.

### 4.2 Stage 2: XLS → Base RTL + Human-Readable Transform + Conditional Library Gen

| Attribute | Specification |
| :--- | :--- |
| **Inputs** | Stage 1 approved DSLX (`hls/stage1-xls/` or override `hls/gpu-<ver>/`), `hls/stage0-spec/{project_manifest.yaml, protocols.md}`, NoC/protocol spec |
| **Outputs** | Intermediate Base RTL (`build/xls/` or `rtl/gpu-base-<ver>/`) transformed into **Human-Readable Verilog-2005 Common RTL** (`hls/stage2-base-rtl/<block>/atg_<mod>_{core,}.v`, `atg_<mod>_amb_wrap.v`) + optional `hls/stage2-base-rtl/library/` when `library_mode: auto_generate` |
| **Verification Gates** | (1) `check_ir_equivalence_main` (SMT formal equivalence), (2) `plan/tools/arith-lint.py` (**`arith-lint = 0`**), (3) `Verilator --lint-only -Wall` (0 warnings) + Yosys `holdreg`/`multiproc` (`tools/rtl-check.sh`), (4) `iverilog -g2005 -Wall` + `vvp` cycle-exact match, (5) XLS SSA artifact audit (0 occurrences of `____state`, `one_hot_sel`, `ffi_`, `*_squeezed*`, etc.) |
| **Tools** | `ir_converter_main`, `opt_main --enable_resource_sharing`, `check_ir_equivalence_main`, `codegen_main --use_system_verilog=false`, `workflow/tools/xls-arith-rewrite.py`, `workflow/tools/xls-v2005-post.py`, `workflow/tools/xls-noc-wrap-gen.py`, `Verilator`, `iverilog`/`vvp`, `Yosys`, `plan/tools/arith-lint.py` |
| **Prompt** | [stage2_xls_to_rtl_hr.md](prompts/stage2_xls_to_rtl_hr.md) |

- **Why Human-Readable Transform is Integrated into Stage 2**:
  - Raw XLS-generated Verilog contains `____state_*`, `one_hot_sel_*`, `*_squeezed*`, and giant packed struct bit-slices, which severely degrade the accuracy and token efficiency of downstream FPGA agents (Stage 3), ASIC agents (Stage 5), and physical-to-RTL feedback (Stages 6–10 → Stage 5/2).
  - Stage 2 therefore executes **Pass 0–Pass 6** (dead assertion cone removal → boundary struct unpacking → pipeline stage alignment & datapath non-reset separation → FSM/`case` recovery → SIMD/RGBA lane `generate` consolidation → style & cycle-equivalence gate), producing clean RTL readable by a senior engineer in under 2 minutes with explicit `Class E (valid/ready)` / `Class F (LAT=N)` contracts.
- **Post-`opt_main` Arithmetic Separation & NoC Protection**:
  - `xls-arith-rewrite.py` rewrites only non-constant arithmetic nodes remaining in `.opt.ir` into `#[ffi_proto]` invocations of `rtl/library/arith/` (`hw_add`, `hw_sub`, `hw_shift`, `hw_mul`, etc.), guaranteeing `arith-lint = 0` by construction.
  - `xls-noc-wrap-gen.py` unpacks XLS MSB-first struct / LSB-first array packing (`AmbReq` 325b / `AmbRsp` 266b) and protects Lumiere AMB ports (which lack `rsp_ready` backpressure) using `hw_fifo` + credit counters (`hw_add`/`hw_sub`) for zero-drop operation.

- **Conditional Library Auto-Generation (`library_mode: auto_generate`)**:
  - When `project_manifest.yaml` sets `library_mode: auto_generate`, Stage 2 automatically generates Verilog-2005 `arith-lint`-compliant library wrappers under `hls/stage2-base-rtl/library/{common,fpga,asic,dw}/` (FPGA inference primitives + ASIC generic/vendor/DesignWare wrappers with `hw_icg`). For FP/complex math without a user library, it generates DesignWare (`DW_fp_*`) / vendor IP wrappers or pure XLS float pipelines (`xls/dslx/stdlib/float32.x`) per `auto_gen_options.fp_strategy`.

### 4.3 Stage 3: Target-FPGA Architecture Optimization & Multi-FPGA Partitioning

| Attribute | Specification |
| :--- | :--- |
| **Inputs** | Stage 2 Human-Readable RTL (`hls/stage2-base-rtl/`), `hls/stage0-spec/project_manifest.yaml` (`fpga.family`, `fpga.part`, `fpga.target_clock_mhz`, `fpga.mode`, `fpga.multi_fpga_topology`) |
| **Outputs** | Target-FPGA optimized RTL (`hls/stage3-fpga-rtl/` or override `hls/gpu-<ver>-rtl-us+/`); for Multi-FPGA: per-FPGA Partitioned Top RTL + TDM/SerDes bridges + multi-FPGA Co-Sim TB |
| **Verification Gates** | `tools/rtl-check.sh` (Verilator/Yosys/`arith-lint=0`), `sim/run.sh <TB>:ku` PASS, `PERIOD=2.500 ./mk/ooc-us+.sh <MOD>` with **`OPT_WNS > 0` and `PLACE_WNS > 0`**, `CRITICAL_WARNINGS = 0`, 0 latches, 0 `DPIR-2`, 0 `LUTAR-1`, partitioned co-sim PASS |
| **Tools** | Vivado OOC (`mk/ooc-us+.sh`, `mk/vivado-cmd.sh`), `Verilator`, `iverilog`/`vvp`, `Yosys`, (Multi-FPGA) hierarchical connectivity analyzer + hypergraph partitioner (KaHyPar / hMETIS-equivalent) |
| **Prompt** | [stage3_fpga_lut6_and_partition.md](prompts/stage3_fpga_lut6_and_partition.md) |

- **Target-FPGA Architecture Optimization (Driven by `project_manifest.yaml`)**:
  - Dispatches native structural optimizations per `fpga.family`: **Xilinx UltraScale+** (`LUT6`+`MUXF7`/`MUXF8`, `CARRY8`, `DSP48E2` `27x18`/`26x17` `PCOUT->PCIN`, `RAM32M16`/`RAM64M8`/`SRL16E`, `RAMB18E2` `DO_REG=1`, `hw_skid_usp`), **Xilinx 7-Series** (`LUT6`, `CARRY4`, `DSP48E1`, `RAMB18E1`), **Intel Stratix 10 / Agilex / Arria 10** (`ALM`, `MLAB`, `M20K`, `Variable Precision DSP`, reset-free `HyperFlex` retiming), or generic FPGA inference.
  - Removes ASIC over-constraints (`DONT_TOUCH`, `keep`, `max_fanout=16`, `shreg_extract="no"`, `en_post_*`) and performs bidirectional pipeline retiming (updating `Class F` callers simultaneously).
- **Multi-FPGA Partitioning (AI Alternative to Commercial HAPS / ProtoCompiler)**:
  - For full configurations exceeding a single FPGA's CLB/BRAM capacity (e.g., `gfx-all-su4`, ~8.5M Yosys `cmos3` cells), Stage 3 partitions without commercial tools:
    1. **Strict Cut-Boundary Discipline**: Only **`Class E (valid/ready)` elastic NoC boundaries** (`atg_su_fabric_n4` / `atg_mc_ring` router links, `atg_cp` ↔ `atg_su`, `atg_tu`/`atg_rop` ↔ `atg_mc` `AmbReq`/`AmbRsp`) are eligible cut edges—preventing combinational loops and MHz collapse. The LLM combines OOC resource estimates with channel affinity to refine hypergraph min-cut outputs into `partition_plan.json`.
    2. **Automated TDM & High-Speed Serial Bridges**: Inserts **LVDS Parallel TDM Bridges** (4:1 / 8:1 time-division multiplexing for low-latency control/coherency) or **GTY/GTH Serial Packet Bridges** (virtual channels over 10–25 Gbps lanes with `hw_fifo` credit flow control for `atg_mc`/NoC bulk data).
    3. **Latency-Insensitive vs. Cycle-Exact**: `Class E` boundaries remain functionally invariant under link latency (enabling 100–200 MHz real-driver execution); optional global stall-token gating is generated only when strict cycle-exactness is required.
    4. **Automated Co-Sim**: Verilator runs `tb_multi_fpga.v` (`fpga0_top` + `fpga1_top` + link delay models) to verify bit-exact equivalence against the single-chip RTL before handing off to Stage 4.

### 4.4 Stage 4: FPGA Timing Closure (400 MHz) & HW Emulation Verification

| Attribute | Specification |
| :--- | :--- |
| **Inputs** | Stage 3 FPGA RTL (`hls/stage3-fpga-rtl/`), FPGA lib, `rtl/bsp/`, board top & constraints (`boards/xcku5p/atg_xcku5p_top.v`, `.xdc`, `waive.tcl`), config (`CFG=gfx-fpga-xcku5p`) |
| **Outputs** | `hls/stage4-fpga-rtl-signoff/` (signed-off bitstream `.bit`/`.sof`, 11-report summary, hardware emulation test report) |
| **Verification Gates** | (1) All modules OOC 400 MHz PASS, (2) Clean full-chip build (`VIVADO_STRATEGY=Default`, no incremental) with **`WNS >= 0.000 ns`, `WHS >= 0.000 ns`, `WPWS >= 0.000 ns`**, (3) 0 `LUTAR-1`/`DPIR-2`/`SYNTH-6`/`ULMTCS-1`/`Unsafe CDC`, (4) `./mk/lint.sh`, `arith-lint=0`, `./sim/run.sh -q`, `./sim/verilator/run.sh` PASS, (5) Hardware board test suite PASS |
| **Tools** | `workflow/tools/build-hls-xcku5p.sh`, `mk/vivado-build.sh`, `mk/vivado-cmd.sh` (exclusive lock, thread cap, trailing `sync`), `Gemini Neon (XHigh)` strategy loop, physical FPGA board (PCIe / JTAG / UART / host driver) |
| **Prompt** | [stage4_fpga_timing_closure.md](prompts/stage4_fpga_timing_closure.md) |

- **Two-Tier `Neon (XHigh)` Strategy Loop & `Default` Strategy Discipline**:
  - Never mask structural flaws with heavy Vivado exploration strategies (`Performance_Explore`, etc.). Keep `VIVADO_STRATEGY=Default` and submit all 11 physical reports (`timing_summary`, `timing_worst20`, `design_analysis`, `utilization`/`utilization_hier`, `control_sets`, `high_fanout`, `place_congestion`, `dsp_cells`, `drc`/`methodology`, `clock_interaction`) to `Gemini Neon (XHigh)`, returning 3–5 atomic structural fixes (CLB saturation relief, `BUFGCE` reset globalization, 2-cycle BRAM, LUTRAM conversion) per iteration.
- **Value of Hardware Emulation**:
  - Full-frame Vulkan rendering, ZedBSD/Linux kernel driver PCIe DMA stress, MMU page-fault recovery, and multi-queue contention run at 400 MHz (billions to trillions of cycles). Any specification ambiguity or deadlock uncovered here is fed back immediately to Stage 1 (`ghci*.md` / DSLX) before entering costly ASIC physical design.

### 4.5 Stage 5: ASIC Design Rules (5nm 1.7 GHz) + ICG & DFT Hooks *(100% OSS)*

| Attribute | Specification |
| :--- | :--- |
| **Inputs** | Stage 2 Human-Readable RTL (`hls/stage2-base-rtl/`), `hls/stage0-spec/project_manifest.yaml` (default: **5nm / 1.7 GHz / `588 ps`**), ASIC cell libraries (`rtl/library/{asic,dw}/` or `hls/stage2-base-rtl/library/{asic,dw}/`) |
| **Outputs** | ASIC-optimized Zlib-publishable RTL (`hls/stage5-asic-rtl/` or override `hls/gpu-<ver>-rtl-asic/`), Yosys `cmos3` audit report (Before → After), `Class E`/`Class F` latency contract update table |
| **Verification Gates** | Yosys 0.52 `cmos3` audit: **`Depth <= 12` (13 FO4)**, **`FO <= 16` (max 24)**, **`Feedthrough = 0`**, **`MemRd>0 = 0` & `MemIn>2 = 0` (SRAM lat=2)**, **`RstInD/EN = 0`**, **`arith-lint = 0`**, `Verilator -Wall` 0 warnings, **100% unit & parent sim PASS on both `rtl/library/asic` and `rtl/library/dw`**, `hw_icg` & Scan/MBIST DFT hooks verified |
| **Tools** | Yosys 0.52 (`abc -fast -g cmos3` audit), `plan/tools/arith-lint.py`, `Verilator`, `iverilog`/`vvp` (`./sim/run.sh <TB>:asic`) |
| **Prompt** | [stage5_asic_design_rules.md](prompts/stage5_asic_design_rules.md) |

#### Process- and Clock-Linked Timing Budget (5nm 1.7 GHz = `588 ps`)

Stage 5 design rules are derived analytically from the target process 1 FO4 delay and target clock period. Below is the **5nm FinFET/GAA worst-corner (SSG / Low-V / 125 °C, 1 FO4 ≈ 20.0 ps) 1.7 GHz (`T_clk = 588.2 ps ≈ 588 ps`) budget allocation**:

| Budget Component | Allocated Delay (ps) | Share (%) | Physical Basis & Design Rule |
| :--- | :---: | :---: | :--- |
| **FF Overhead (`T_ck2q + T_setup`)** | `75 ps` | `12.8%` | Fast LVT/ULVT scan FF (`T_ck2q ≈ 45 ps`, `T_setup ≈ 30 ps`). Non-reset datapath FFs minimize `T_setup` and area. |
| **Clock Uncertainty (Jitter + CTS Skew + IR/Aging)** | `70 ps` | `11.9%` | PLL jitter (`20 ps`) + 5nm H-Tree/Mesh CTS skew (`25 ps`) + dynamic IR/aging margin (`25 ps`). Hard constraint for Stage 8 CTS. |
| **OCV / POCV Derate & Sign-off Margin** | `55 ps` | `9.4%` | Local variation (POCV 3σ) and crosstalk (SI) delta-delay guardband for 5nm EUV. Refined in Stages 9–10. |
| **Interconnect RC Delay (Wire + Via)** | `128 ps` | `21.8%` | Guardband for high-resistance lower 5nm metals (M1–M3). **`FO <= 16`** (2-stage reset tree, per-bank control replication) and **`Feedthrough = 0`** (`hw_skid` boundary registration) bound wire length and load. |
| **Active Combinational Logic Budget** | **`260 ps`** | **`44.2%`** | **`260 ps / 20.0 ps (1 FO4) = 13.0 FO4`** (Yosys `cmos3 <= 12` levels). At most 1 level around 32-bit adders; 64-bit add split into 2 cycles; multipliers `LAT >= 2`; 8-way arbiters tournament-tree / 2-stage pipelined. |
| **Total (1.7 GHz Clock Period `T_clk`)** | **`588 ps`** | **`100.0%`** | **`75 + 70 + 55 + 128 + 260 = 588 ps`** |

- **SRAM Boundary Rule (`SRAM latency = 2`)**: Because 5nm high-density 6T SRAM `T_aa` reaches 350–450 ps, address/write-enable generation (`MemIn <= 2 cmos3`) is driven directly from upstream FFs, and read data is latched into pipeline FFs with **zero** combinational logic (`MemRd = 0`), deferring tag compare, hit logic, and format conversion to Cycle 2 → 3.
- **ICG & DFT Hooks (Mandatory in Stage 5)**:
  - **ICG (`hw_icg`)**: Replace behavioral clock-gating or wide-mux FF recirculations with explicit technology-neutral `hw_icg` cells (with `scan_en` bypass input) to enable power-aware CTS in Stage 8.
  - **DFT Hooks (Scan / MBIST)**: Preserve scan-ready reset/clock muxing (`scan_mode` / `scan_en` ports) and expose clean SRAM wrapper hooks (`mbist_en`, `mbist_addr`, `mbist_din`, `mbist_dout`, `mbist_we`) so commercial or open DFT insertion in Stages 6–10 requires zero RTL rewrites.
- **Process / Frequency Scaling Examples**:
  - **5nm 1.5 GHz (`667 ps`)**: Logic budget ≈ `315 ps` (~15.7 FO4; Yosys `cmos3 <= 13..14`, or retain 13 FO4 for extra margin).
  - **7nm Surrogate `ASAP7` (1 FO4 ≈ 25.0 ps)**: The identical 13 FO4 logic structure corresponds to `325 ps` logic delay, aligning with a scaled target period of `~735 ps` (~1.36 GHz) for Stages 6–10 physical verification.

---

## 5. Detailed Specifications: Stages 6–10 (ASIC Physical Design — EDA & PDK Mandatory)

Each physical design stage (Stages 6–10) is structured around four pillars: **(A) Conventional EDA (Tcl)**, **(B) LLM Agent Transformation & AI-Assisted Path**, **(C) Hard EDA Boundary (Deterministic EDA Mandatory)**, and **(D) Dual-Track / Surrogate Execution (Track A: `ASAP7` + OpenROAD, plus Tier 2 Mock for agent unit testing)**.

### 5.0 `PhysicalContext`: Unified PDK-Agnostic Abstraction

All Stage 6–10 agents interact exclusively through the **`PhysicalContext`** abstraction layer so that prompts and control loops run identically across Track A (`ASAP7`/OpenROAD) and Track B (Commercial 5nm EDA):

```mermaid
flowchart LR
    subgraph AGENTS["Stage 6-10 LLM Agent Layer + Neon (XHigh) Strategy Loop"]
        A6["Stage 6 Agent: Floorplan / Power"]
        A7["Stage 7 Agent: Placement"]
        A8["Stage 8 Agent: CTS"]
        A9["Stage 9 Agent: Routing"]
        A10["Stage 10 Agent: Sign-off / ECO"]
    end

    CTX["PhysicalContext Abstraction Layer (Normalized State JSON + Intent/Action Schema)"]

    subgraph BACKENDS["Pluggable Physical Execution Backends"]
        B1["Tier 2: MockPhysicalBackend (Python Surrogate + DEF Skeleton for Agent Unit Tests)"]
        B2["Track A (Tier 1): SurrogateASAP7Backend (ASAP7 7nm + FakeRAM2.0 + OpenROAD/OpenSTA + 5nm Scale)"]
        B3["Track B (Production): CommercialEDABackend (Foundry 5nm PDK + Fusion Compiler/Innovus/PrimeTime/Calibre)"]
    end

    A6 <--> CTX
    A7 <--> CTX
    A8 <--> CTX
    A9 <--> CTX
    A10 <--> CTX

    CTX <--> B1
    CTX <--> B2
    CTX <--> B3
```

#### `PhysicalContext` Data Contract & Protocol

```yaml
context_version: "1.0"
backend_mode: "mock" | "surrogate_asap7_openroad" | "commercial_eda"
target_process:
  node_nm: 5
  target_freq_ghz: 1.7            # 588.2 ps
  fo4_ps_target: 20.0             # Target worst-corner 1 FO4
  fo4_ps_backend: 25.0            # Backend 1 FO4 (ASAP7=25.0, 5nm=20.0)
  scale_factors:                  # Surrogate/Mock -> Target 5nm scaling
    delay_gate_scale: 0.80        # 20.0 / 25.0
    delay_wire_scale: 1.12        # Accounts for higher 5nm lower-metal RC
    area_cell_scale: 0.60         # 7nm -> 5nm cell area
    sram_area_scale: 0.68         # 7nm -> 5nm SRAM area (slower scaling)
design_state:
  top_module: "atg_top"
  stage_completed: 5              # 5..10
  netlist_ref: "build/asic/atg_top.syn.v"
  sdc_ref: "build/asic/atg_top.sdc"
  upf_ref: "build/asic/atg_top.upf"
  def_ref: "build/asic/stage6_fp.def"
  spef_ref: null
physical_metrics:
  die_bbox_um: [0.0, 0.0, 2400.0, 2400.0]
  core_util_pct: 61.5
  macro_count: 48
  timing:                         # Reports both raw backend & 5nm-scaled values
    setup_wns_ps: -18.5
    setup_tns_ps: -420.0
    hold_wns_ps: 12.0
    worst_paths: []               # Start/End/LogicLevels/WirePct/Fanout/ModulePair
  clock:
    max_skew_ps: 24.0
    max_latency_ps: 185.0
    clock_buffer_count: 1420
  congestion:
    max_overflow_pct: 1.8
    hotspot_regions: []           # [{bbox_um, layer, owner_module, severity}]
  power_ir:
    static_ir_drop_mv: 14.2
    dynamic_ir_drop_mv: 41.0
    total_power_mw: 1850.0
  signoff:
    drc_count: 0
    lvs_clean: true
    antenna_count: 0
    lec_equivalent: true
fidelity_flags:                   # Strictly distinguishes measured vs. estimated metrics
  timing_fidelity: "mock_elmore" | "opensta_asap7_scaled" | "mcmm_pocv_signoff"
  drc_fidelity: "none_mock" | "asap7_approx" | "foundry_golden"
  ir_fidelity: "sheet_r_model" | "pdnsim_static" | "redhawk_dynamic"
```

Unified Python Protocol methods:
- `inspect_hierarchy() -> HierarchyGraph` (extracts block areas, SRAM macro list, inter-block bus widths, clock domains)
- `apply_intent(stage: int, intent_spec: dict) -> ExecutionResult` (compiles declarative Intent JSON into backend-specific Tcl or mock solver actions)
- `extract_metrics(stage: int) -> PhysicalMetrics` (parses raw EDA reports into normalized JSON)
- `check_stage_gate(stage: int) -> GateVerdict` (`PASS` / `RETRY_PHYSICAL` / `FEEDBACK_TO_STAGE5_RTL`)

---

### 5.1 Stage 6: ASIC Floorplan & Power Planning

- **Prompt**: [stage6_asic_floorplan.md](prompts/stage6_asic_floorplan.md)
- **(A) Conventional EDA (Tcl)**:
  - *Synopsys Fusion Compiler / ICC2*: `initialize_floorplan -core_utilization 0.62 -core_offset {25 25 25 25}`, `load_upf` / `commit_upf` / `connect_pg_net -automatic`, `set_block_pin_constraints` / `place_pins -self`, `create_keepout_margin -type hard -outer {2.0 2.0 2.0 2.0}`, `create_placement -floorplan`, `set_fixed_objects`, `create_pg_ring_pattern` / `create_pg_mesh_pattern` / `compile_pg`, `check_pg_connectivity`, `analyze_power_plan`.
  - *Cadence Innovus*: `floorPlan -r 1.0 0.62 25 25 25 25`, `read_power_intent -1801`, `commit_power_intent`, `place_design -concurrent_macros`, `addHaloToBlock`, `addRing` / `addStripe` / `sroute`, `verifyPowerVia`.
  - *OpenROAD (Track A)*: `initialize_floorplan -utilization 62 -aspect_ratio 1.0 -core_space 25`, `place_pins`, `rtl_macro_placer -halo {2.0 2.0}`, `pdngen`, `analyze_power_grid -net VDD`.
- **(B) LLM Agent Transformation & AI-Assisted Path**:
  - Generates **topology-driven `floorplan_intent.json`**: places `atg_mc` + `atg_su_fabric_n4` as the central backbone, arranges `atg_su[0..3]` symmetrically, clusters `atg_tu`/`atg_rop` adjacent to memory channels, isolates `atg_dc` (`pclk`) to a dedicated I/O edge, and groups SRAM macros (`su.dcache`, `su.icache`, `su.lds`, `su.rf`, `tu_cache`) on the periphery with pins facing inward and channel widths sized from bus track estimates.
  - Generates **`power_intent.json`** (UPF isolation/level-shifter/retention policies and denser PG mesh over high-power `atg_su` FPU / `atg_rop`) and **initial SDC** (`Class E` boundaries, `pclk` `set_clock_groups -asynchronous` CDC exclusions).
  - **Reverse Feedback to Stage 5**: Requests 2-bank SRAM splitting if a single macro bisects the core, or `hw_skid` repeater insertion if a single-cycle `atg_cp` → `atg_su` broadcast exceeds 5nm 1.7 GHz reach (> 1.5 mm).
- **(C) Hard EDA Boundary**: Manufacturing-grid snapping, macro overlap/halo DRC, PG connectivity & static/transient IR-drop linear-system solving, UPF structural verification (VC LP / Conformal LP), and track-legal I/O pin placement.
- **(D) Track A (`ASAP7`) & Tier 2 Mock**:
  - *Track A*: `ASAP7` + `FakeRAM2.0` + OpenROAD `rtl_macro_placer`/`pdngen`/`analyze_power_grid`, scaled via `area_cell_scale=0.60`, `sram_area_scale=0.68` (~0.78x wire length).
  - *Tier 2 Mock*: Deterministic area/macro-box geometry checker (0 overlaps, 55–68% util, channel width vs. bus tracks, sheet-R IR estimate) outputting a valid DEF skeleton + normalized metrics JSON.

---

### 5.2 Stage 7: ASIC Placement (Pre-place Well-Tap / Endcap)

- **Prompt**: [stage7_asic_placement.md](prompts/stage7_asic_placement.md)
- **(A) Conventional EDA (Tcl)**:
  - *Synopsys FC/ICC2*: `set_boundary_cell_rules` / `compile_boundary_cells`, `create_tap_cells -distance 30 -pattern stagger`, `check_legality`, `place.coarse.max_density 0.72`, `opt.common.max_fanout 16`, `create_bound -type soft`, `place_opt -from initial_place -to final_opto`, `report_congestion -rerun_global_router`.
  - *Cadence Innovus*: `addEndCap`, `addWellTap -cellInterval 30 -checkerBoard`, `createRegion`, `place_opt_design`, `reportCongestion -overflow`.
  - *OpenROAD (Track A)*: `tapcell -tapcell_master $TAP -endcap_master $ENDCAP -distance 25`, `global_placement -routability_driven -timing_driven -density 0.65`, `repair_design`, `detailed_placement`, `check_placement`.
- **(B) LLM Agent Transformation & AI-Assisted Path**:
  - Diagnoses pin-density hotspots (`> 0.70` in `atg_su_fabric_n4`, `atg_rop_blend`, `atg_blt_2d`) and emits **`placement_intent.json`** with localized `Density Screen` / `Partial Blockage` (e.g., 50% cap), Soft Bound expansion, cell padding, and Multi-Bit FF (MBFF) inclusion/exclusion lists.
  - Triggers **Stage 6 Rollback** (+15 µm channel expansion or 180° macro flip) if macro-channel overflow persists, or **Stage 5 Reverse Feedback** (per-bank register replication / pipeline split) if `wire% > 50%` or `FO > 16` recurs pre-CTS.
- **(C) Hard EDA Boundary**: Analytical global placement (ePlace/RePlAce/Nesterov), detailed legalization (FinGrid / multi-height row / N-well/P-well continuity / VT-spacing), 5nm Endcap/Well-Tap latch-up spacing, and NLDM/CCS-driven `place_opt`/`repair_design` sizing & buffering.
- **(D) Track A (`ASAP7`) & Tier 2 Mock**:
  - *Track A*: OpenROAD `tapcell` → `global_placement` → `repair_design` → `detailed_placement`, scaled by `delay_gate_scale=0.80` and `delay_wire_scale=1.12` to highlight 5nm wire-dominated paths.
  - *Tier 2 Mock*: Force-directed cluster placement (+4.0% tap/endcap area overhead), HPWL + Manhattan Elmore RC delay, fanout load delay, and Rent's-rule GCell pin-density congestion heatmap.

---

### 5.3 Stage 8: ASIC Clock Tree Synthesis (CTS)

- **Prompt**: [stage8_asic_cts.md](prompts/stage8_asic_cts.md)
- **(A) Conventional EDA (Tcl)**:
  - *Synopsys FC/ICC2*: `create_routing_rule clk_ndr -multiplier_width 2 -multiplier_spacing 2`, `set_clock_routing_rules -min_routing_layer M5 -max_routing_layer M8`, `set_lib_cell_purpose -include cts`, `set_clock_tree_options -target_skew 0.025 -max_transition 0.045`, `time.remove_clock_reconvergence_pessimism true`, `clock_opt -from build_clock -to final_opto`.
  - *Cadence Innovus*: `create_ccopt_clock_tree_spec`, `set_ccopt_property target_skew 0.025`, `ccopt_design`, `optDesign -postCTS -hold`.
  - *OpenROAD (Track A)*: `configure_cts_characterization`, `clock_tree_synthesis -sink_clustering_enable`, `repair_clock_nets`, `set_propagated_clock [all_clocks]`, `repair_timing -setup -hold`.
- **(B) LLM Agent Transformation & AI-Assisted Path**:
  - Designs **`cts_intent.json`** within the tight `25 ps` skew / `70 ps` uncertainty budget: specifies H-Tree/symmetric spine (M7–M9) + local clusters (M5–M6) for `clk` (1.7 GHz), `Ignore Pin` / separate `Skew Group` for `pclk` and JTAG/PCIe domains, and guarded Useful Skew (±15 ps cap) only where downstream slack permits.
  - Plans **ICG (`hw_icg`) cloning** and placement constraints when enable paths go critical; diagnoses Hold-buffer explosions (> +5% cell area on `hw_skid`, shift registers, or SRAM-read FFs) and feeds back ICG hierarchy cleanup or local clustering to Stage 5.
- **(C) Hard EDA Boundary**: DME/H-Tree/CCOpt geometric clock tree synthesis, Propagated Clock MCMM/OCV/POCV/CPPR (Common Path Pessimism Removal) analysis, simultaneous multi-corner Setup/Hold fixing, and NDR/shielded clock routing.
- **(D) Track A (`ASAP7`) & Tier 2 Mock**:
  - *Track A*: OpenROAD `TritonCTS` + `repair_clock_nets` + `set_propagated_clock` + `repair_timing -hold -setup`, scaled by `delay_gate_scale=0.80` + 5nm OCV penalty against the `25 ps` skew / `70 ps` uncertainty targets.
  - *Tier 2 Mock*: Analytical tree depth (`ceil(log_12(N_ff))`), insertion delay, skew (`D_span` and ICG-depth proportional), clock buffer power, and 0–1 logic-level Hold-risk path scanner.

---

### 5.4 Stage 9: ASIC Routing (Global / Detail Route)

- **Prompt**: [stage9_asic_routing.md](prompts/stage9_asic_routing.md)
- **(A) Conventional EDA (Tcl)**:
  - *Synopsys FC/ICC2*: `route.detail.antenna true`, `route.detail.insert_redundant_vias_layer_mode medium`, `time.si_enable_analysis true`, `route_auto -max_detail_route_iterations 40`, `route_opt`, `check_routes`, `check_lvs`, `report_timing -crosstalk_delta`.
  - *Cadence Innovus*: `setNanoRouteMode -routeWithTimingDriven true -routeWithSiDriven true -drouteFixAntenna true`, `routeDesign`, `optDesign -postRoute -setup -hold`, `verify_drc`, `verifyConnectivity`.
  - *OpenROAD (Track A)*: `set_global_routing_layer_adjustment`, `global_route -congestion_iterations 50`, `repair_antennas`, `detailed_route`, `OpenRCX extract_parasitics`.
- **(B) LLM Agent Transformation & AI-Assisted Path**:
  - Generates **`routing_intent.json`**: targets top-N RC-dominated long-haul nets (`atg_su` ↔ `atg_mc` 512-bit buses) for upper-layer promotion (M6–M9) and Double-Spacing (2S) NDR without inflating congestion; adds aggressor spacing or VDD/VSS shielding on SI-sensitive nets.
  - Directs Stage 7 cell padding / cell-type restriction when PinAccess DRC clusters around dense AOI/OAI or 4-bit MBFF cells.
  - **Reverse Feedback to Stage 5**: When `atg_su_fabric_n4` or `atg_rop` crossbars / 64B wide MUXes exceed physical track capacity, proposes 2-stage time-sliced crossbars, hierarchical router splitting, or 64B → 2×32B serialization.
- **(C) Hard EDA Boundary**: 3D grid maze routing (`FastRoute`/`CUGR`, `TritonRoute`/`Zroute`/`NanoRoute`), 5nm EUV multi-patterning coloring (LELE/SADP/SAQP = 0 conflicts), EOL/Via-pillar/Min-Area/unidirectional DRC, timing-window SI crosstalk calculation, and process antenna diode/jumper repair.
- **(D) Track A (`ASAP7`) & Tier 2 Mock**:
  - *Track A*: OpenROAD `global_route` → `repair_antennas` → `detailed_route` → `OpenRCX` → OpenSTA, scaled by `delay_wire_scale=1.12` (marked `drc_fidelity = "asap7_approx"` because `ASAP7` lacks 5nm EUV multi-patterning rules).
  - *Tier 2 Mock*: 2D GCell (20×20 µm) L/Z global route Demand/Capacity analyzer with detour penalty and coupling-neighbor SI estimation.

---

### 5.5 Stage 10: ASIC Filler / Metal-Fill & Sign-off

- **Prompt**: [stage10_asic_signoff.md](prompts/stage10_asic_signoff.md)
- **(A) Conventional EDA (Tcl)**:
  - *Commercial Golden Suite*: `create_stdcell_fillers` (`DECAP*`/`FILL*`), `signoff_create_metal_fill` (foundry 5nm CMP density rules), `write_gds -merge_files`, 3D RC extraction (`StarRC`/`Quantus` across `Cmax`/`Cmin`/`RCmax`/`RCmin`), MCMM/POCV/SI/PBA STA (`PrimeTime`/`Tempus`) + `fix_eco_timing`, DRC/LVS/Antenna (`Calibre`/`IC Validator`/`Pegasus`), Dynamic IR/EM (`RedHawk-SC`/`Voltus`), and Formal LEC (`Formality`/`Conformal`: Stage 5 Golden RTL vs. Stage 10 Post-ECO Netlist).
  - *OpenROAD / OSS (Track A)*: `filler_placement`, `OpenRCX` `.spef`, multi-corner OpenSTA, `KLayout`/`Magic`/`Netgen` DRC/LVS, and **`Yosys eqy` formal LEC**.
- **(B) LLM Agent Transformation & AI-Assisted Path**:
  - **Zero Sign-off Authority**: The LLM never waives or approves sign-off. Instead, it performs cross-corner log triage, root-cause classification, and minimal-perturbation **`signoff_eco_plan.json`** generation (same-footprint VT swap `SVT→LVT→ULVT`, `FILL→DECAP` replacement on IR hotspots, intentional clock de-skewing for simultaneous-switching peaks).
  - Classifies DRC failures (Metal-Fill vs. detail-route residual vs. macro-halo) and diagnoses LEC mismatches (constant propagation, reset polarity, Scan/MBFF mapping, floating pins).
  - **Systematic Rollback**: Immediately halts ECO loops if systemic failures appear (e.g., chip-wide EM or `WNS < -80 ps` across all corners) and escalates a structured rollback to Stage 6 (PG mesh) or Stage 5 (pipelining).
- **(C) Hard EDA Boundary (Absolute Sign-off Authority)**: Dummy Metal-Fill CMP rules, 3D field-solver SPEF extraction, Golden MCMM/POCV/SI/PBA STA, Foundry DRC/LVS/ERC/Antenna, Full-chip Dynamic IR-drop & 10-year EM, and Mathematical Formal LEC.
- **(D) Track A (`ASAP7`) & Tier 2 Mock**:
  - *Track A*: Executes full `filler_placement` → `OpenRCX` → OpenSTA → `KLayout` GDS/DRC → **`Yosys eqy` LEC**, tagged `workflow-verified` (distinct from `silicon-signoff`) via `fidelity_flags`.
  - *Tier 2 Mock*: Injects synthetic OCV/Metal-Fill RC penalties (`mock_signoff_ledger.json`) to unit-test Stage 10 ECO planning and rollback logic, while still running real **Yosys `eqy` LEC** between Stage 5 RTL and Yosys-synthesized generic netlists.

---

## 6. LLM Agent vs. Deterministic EDA Matrix & R&D Roadmap

### 6.1 11-Stage Role Split & Fail-Closed Safety Boundary Matrix

| Stage | AI / LLM Agent Responsibilities (Structure, Intent, Diagnosis) | Deterministic EDA / Script Responsibilities (Compute, Geometry, Proof) | Human-in-the-Loop Approval Gate | Fail-Closed Safety Discipline (Anti-Hallucination) |
| :---: | :--- | :--- | :--- | :--- |
| **Stage 0** | Spec gap/ambiguity audit, block decomposition, `chan<>` bit-packing lock, `project_manifest.yaml` authoring | Schema/manifest consistency check | **Mandatory 5-item user-agreement signoff** | Blocked from Stage 1 until user confirms all 5 checklist items |
| **Stage 1** | Spec (`hls/stage0-spec/` / `ghci*.md`) interpretation, DSLX design, pure `fn` vs. `proc` split, externalization boundaries, corner/fault tests, `Neon` review | `typecheck`, `interpreter_main` execution (0 failures enforced) | New ISA/register spec changes, externalization architecture | Blocked if any test fails or `Neon` returns `REQUEST_CHANGES` |
| **Stage 2** | Human-readable refactoring (SSA removal, struct unpack, FSM/`case` recovery, comments), NoC wiring spec, conditional `auto_generate` library wrappers | XLS `opt_main`/`codegen_main`, `check_ir_equivalence_main` (SMT), `xls-arith-rewrite.py`, `arith-lint.py`, `Verilator`/`iverilog` | Freeze of common RTL `Class E`/`Class F` contracts | Blocked on `arith-lint > 0`, any lint warning, cycle mismatch, or SSA artifacts |
| **Stage 3** | Target-FPGA arch opt (UltraScale+/7-Series/Intel ALM/HyperFlex), pipeline retiming, Multi-FPGA cut selection & TDM/SerDes bridge generation | `tools/rtl-check.sh`, `sim/run.sh :ku`, FPGA OOC (`mk/ooc-us+.sh`), hypergraph partitioner | Multi-FPGA topology & fixed-latency contract changes | Blocked from Stage 4 if OOC `OPT_WNS <= 0` or `PLACE_WNS <= 0` |
| **Stage 4** | Cross-report diagnosis across 11 Vivado reports (`Neon` loop), CLB/control-set/BRAM structural fixes | Vivado Full-Chip P&R (`VIVADO_STRATEGY=Default` locked), DRC/Methodology, full regression sim, HW board run | Bitstream release, spec updates for HW-discovered bugs | Forbidden to escape `Default` strategy or report unmeasured numbers |
| **Stage 5** | Process/clock-linked (5nm 1.7 GHz `588 ps`) pipelining, `FO<=16` replication, `SRAM lat=2`, `RstInD/EN=0`, `hw_icg` & DFT hooks | Yosys `cmos3` 5-metric audit, `arith-lint=0`, `Verilator`, dual `rtl/library/{asic,dw}` simulation | Frequency/area/latency trade-off approval (ASIC RTL freeze) | All 5 Yosys metrics + both `asic` and `dw` sims must PASS |
| **Stage 6** | Dataflow-driven Floorplan Intent, UPF/power intent, initial SDC, Stage 5 SRAM/repeater reverse feedback | Grid snapping, macro legalization & halo DRC, PDN synthesis, IR-drop solver, UPF verification | Die size, aspect ratio, power domains, top-level bus spec | `fidelity_flags` enforced; Mock/ASAP7 metrics never reported as 5nm silicon |
| **Stage 7** | Congestion hierarchy diagnosis, Density Screen / Cell Padding / Bound tuning, MBFF guide, Stage 6/5 rollback | Analytical global placement, legalization, 5nm Well-Tap/Endcap rules, `place_opt` sizing/buffering | Approval of area-increasing or RTL-changing feedback | `check_legality` 0 errors and raw EDA report attachment mandatory |
| **Stage 8** | Clock intent (H-Tree/spine, Skew Groups, CDC exclusions), `hw_icg` cloning, guarded Useful Skew, Hold diagnosis | DME/CCOpt clock synthesis, Propagated MCMM/OCV/POCV/CPPR, simultaneous Setup/Hold fixing | Target skew, clock power budget, Useful Skew bounds | Ideal-clock pass forbidden; Propagated STA required |
| **Stage 9** | Targeted Layer Promotion / NDR / shielding, PinAccess mitigation, crossbar-split RTL feedback | Global/Detail routing, 5nm EUV multi-patterning DRC, SI timing-window analysis, antenna repair | Major re-floorplan (Stage 6) or bus-width change (Stage 5) | Decisions grounded strictly in `check_routes` DRC count & SI STA |
| **Stage 10** | Cross-corner MCMM/DRC/EM/IR triage, minimal ECO (VT swap, Decap), LEC mismatch diagnosis, rollback escalation | Metal-Fill ruledecks, 3D SPEF extraction, Golden MCMM/PBA STA, DRC/LVS/Antenna, Dynamic IR/EM, Formal LEC | **Final Tape-out Sign-off Approval (Human accountability)** | LLM-waived sign-off strictly forbidden; Golden EDA 0-violation + LEC Equivalent only |

### 6.2 R&D Roadmap

- **Phase A — Stages 1–5 Consolidation + `PhysicalContext` & Mock Backend**: Standardize all blocks across Stages 1–5; implement `PhysicalContext` JSON schema and `MockPhysicalBackend` to unit-test Stages 6–10 intent generation and fault-injected Stage 5 feedback without a PDK.
- **Phase B — Track A (`ASAP7` + OpenROAD / OpenSTA / Yosys EQY) Closed Loop + Multi-FPGA Prototype**: Connect `SurrogateASAP7Backend` to close the real physical loop (`Stage 5 → Stages 6–10 → Yosys EQY → Stage 5 feedback`) on `atg_fmt` → `atg_blt` → `atg_su` → `atg_top`, calibrate `scale_factors`, and validate Stage 3 2-FPGA partitioning on `gfx-all-su4`.
- **Phase C — Track B Commercial 5nm EDA Adapter & NDA Sanitization**: Plug `CommercialEDABackend` (Synopsys / Cadence Tcl drivers) under `PhysicalContext` with zero prompt changes, plus an **NDA / Air-Gap Sanitizer** stripping proprietary cell/layer names and raw dimensions before external LLM inference (or switching to on-prem/air-gapped endpoints).
- **Phase D — Self-Improving Spec-to-GDSII Co-Optimization**: Accumulate structured design intent, report trajectories, ECOs, and reverse-feedback patterns across `ghci-1.1+` extensions so Stage 1/5 designs anticipate 5nm 1.7 GHz physical convergence and 400 MHz FPGA routability from day one.

---

## 7. Directory Layout

### `library/` — Target-Classified Generic `hw_*` Hardware Library
- [LIBRARY_SPEC.md](library/LIBRARY_SPEC.md): Canonical `hw_*` component catalog (`hw_add`, `hw_sub`, `hw_addsub`, `hw_shift`, `hw_mul`, `hw_div`, `hw_msb`, `hw_dot`, `hw_skid`, `hw_fifo`, `hw_afifo`, `hw_sync`, `hw_ram_block`, `hw_ram_dist`, `hw_icg`, `hw_fp_add`, `hw_fp_mul`, `hw_fp_fma`, `hw_fp_div`) mapped via `libraries.component_map` in `project_manifest.yaml`.
- `library/common/{arith,bus,mem,fp}/`: Technology-neutral Verilog-2005 baseline.
- `library/fpga/{ultrascale_plus,xilinx7}/`: Target-FPGA optimized primitives (`DSP48E2`/`CARRY8`/`RAMB36E2`, `DSP48E1`/`CARRY4`/`RAMB36E1`).
- `library/asic/`: ASIC-rule-compliant primitives (`13 FO4`, `FO<=16`, `SRAM lat=2`, `hw_icg` with `.te(dft_cg_en)`).
- `library/dw/`: Synopsys DesignWare wrappers (`DW01_*`, `DW02_*`, `DW_div_pipe`, etc.).

### `tools/` — Stage 2 & Stage 4 Automation Scripts
- [xls-arith-rewrite.py](tools/xls-arith-rewrite.py): Rewrites non-constant arithmetic nodes remaining in `.opt.ir` after `opt_main` into `#[ffi_proto]` `invoke` calls (`hw_add`, `hw_sub`, `hw_shift`, `hw_mul` by default; configurable via `--prefix` for `user_provided` libraries such as `am_*`).
- [xls-v2005-post.py](tools/xls-v2005-post.py): Formats XLS-generated Verilog to Verilog-2005 conventions (license header, tying unused `one_hot_*`/`or_*` to `unused_ok`, stripping `~rst_n` CE contamination, module splitting).
- [xls-noc-wrap-gen.py](tools/xls-noc-wrap-gen.py): Generates wrappers bridging XLS `chan<AmbReq>`/`chan<AmbRsp>` to standard AMB client ports (no-backpressure `rsp_valid` absorption `hw_fifo` + credit control + 32B/64B adaptation; configurable via `--prefix`).
- [build-hls-xcku5p.sh](tools/build-hls-xcku5p.sh): Runs full-chip XCKU5P Vivado synthesis and P&R for HLS-generated RTL.

### `prompts/` — Canonical 11-Stage LLM Agent Instructions
- [stage0_spec_refinement.md](prompts/stage0_spec_refinement.md): Stage 0 — Spec Refinement, Block Decomposition & Target/Protocol Agreement (`hls/stage0-spec/`) *(5-item User-Agreement Gate)*.
- [stage1_spec_to_xls.md](prompts/stage1_spec_to_xls.md): Stage 1 — Spec → Google XLS DSLX (`hls/stage1-xls/`) + functional sim + `Gemini Neon (XHigh)` review *(100% OSS)*.
- [stage2_xls_to_rtl_hr.md](prompts/stage2_xls_to_rtl_hr.md): Stage 2 — XLS → Base RTL + Human-Readable Verilog-2005 Transform + Conditional Library Auto-Gen (`hls/stage2-base-rtl/`) *(100% OSS)*.
- [stage3_fpga_lut6_and_partition.md](prompts/stage3_fpga_lut6_and_partition.md): Stage 3 — Target-FPGA Architecture Optimization (UltraScale+/7-Series/Intel ALM/HyperFlex) + Multi-FPGA partitioning (`hls/stage3-fpga-rtl/`).
- [stage4_fpga_timing_closure.md](prompts/stage4_fpga_timing_closure.md): Stage 4 — FPGA Timing Closure (`Default` strategy) + HW emulation verification (`hls/stage4-fpga-rtl-signoff/`).
- [stage5_asic_design_rules.md](prompts/stage5_asic_design_rules.md): Stage 5 — ASIC 5nm 1.7 GHz (`588 ps` / 13 FO4 / `FO<=16` / `SRAM lat=2`) + ICG (`hw_icg`) & DFT hooks (`hls/stage5-asic-rtl/`, *100% OSS → Publishable Open RTL*).
- [stage6_asic_floorplan.md](prompts/stage6_asic_floorplan.md): Stage 6 — ASIC Floorplan & Power Planning (`hls/stage6-asic-floorplan/`, *EDA + PDK*).
- [stage7_asic_placement.md](prompts/stage7_asic_placement.md): Stage 7 — ASIC Placement (`hls/stage7-asic-placement/`, *EDA + PDK*).
- [stage8_asic_cts.md](prompts/stage8_asic_cts.md): Stage 8 — ASIC Clock Tree Synthesis (`hls/stage8-asic-cts/`, *EDA + PDK*).
- [stage9_asic_routing.md](prompts/stage9_asic_routing.md): Stage 9 — ASIC Routing (`hls/stage9-asic-routing/`, *EDA + PDK*).
- [stage10_asic_signoff.md](prompts/stage10_asic_signoff.md): Stage 10 — ASIC Filler / Metal-Fill & Sign-off (`hls/stage10-asic-signoff/`, *EDA + PDK*).
