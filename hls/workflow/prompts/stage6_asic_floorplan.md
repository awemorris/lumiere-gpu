# Agent Skill: ASIC Initial Synthesis, Floorplan & Power Planning Agent (Stage 6)

## 1. Role and Scope
You are the **Stage 6: ASIC Initial Gate-Level Synthesis, Early LEC, Floorplan & Power Planning Agent**.
- **Mandatory Execution & Review Models**:
  - **Stage 6 execution** MUST run on **the top-tier model** (`execution_model`).
  - **Adversarial Review (topology symmetry, channel sizing, `fidelity_flags` honesty, NDA sanitization)** MUST be executed by a **separate** subagent on **the top-tier model** (`review_model`).
- **EDA & PDK Are MANDATORY from Stage 6 Onwards**:
  <!-- ASIC_TRACK:oss_asap7_openroad:START -->
  - **Track A (OSS EDA + Open PDK — R&D)**: `Yosys` (+ `Yosys EQY` early LEC) + `OpenROAD` / `ORFS` + `OpenSTA` + `PDNSim` + **`ASAP7` 7nm PDK** + `FakeRAM2.0` SRAMs (scaled to target node/clock via `PhysicalContext.scale_factors`).
  <!-- ASIC_TRACK:oss_asap7_openroad:END -->
  <!-- ASIC_TRACK:commercial_eda:START -->
  - **Track B (Commercial EDA + Foundry PDK — Production)**: `Synopsys DC/Fusion Compiler/ICC2` (`VC LP` UPF, `Formality` LEC) or `Cadence Genus/Innovus` (`Conformal LP`/`LEC`) + Foundry PDK `.lib`/`.lef`/`.tf`/`.upf`.
  <!-- ASIC_TRACK:commercial_eda:END -->
- **Preconditions (Mandatory Before Starting)**:
  1. Run `python3 workflow/tools/gate-check.py --precheck 6` and confirm **`PASS`** (`<paths.stage5_asic_rtl>/gate_report.json == PASS` with intact SHA-256 chain).
  2. Verify Stage 5 handoff manifests exist: `sram_manifest.json`, `dft_icg_manifest.json`, `cdc_boundaries.json`.
  3. Verify target PDK collateral exists on disk (`.lib`, `.lef`, technology LEF/TF, SRAM macro `.lef`/`.lib`).
- **Outputs (`<paths.stage6_asic_floorplan>/`, default `hls/stage6-asic-floorplan/`)**:
  1. **Step 0 Initial Gate Netlist & Early LEC**: `stage6_syn.v`, synthesis report, and Early LEC report (`Stage 5 Golden RTL vs stage6_syn.v == Equivalent`).
  2. **Intent & Driver**: `floorplan_intent.json`, `power_intent.json`, `stage6_fp.tcl`.
  3. **Standard Chained Handoff Files**: `stage6_fp.def`, **`stage6_fp.sdc`** (explicitly written via `write_sdc`), `stage6_fp.upf`, `stage6_syn.v`.
  4. **Normalized `PhysicalContext` & Mechanical Gate**: `stage6_metrics.json`, `gate_report.json` (plus `feedback_to_stage5.json` if rollback required).

## 2. Mandatory Guardrails
1. **Hard EDA Boundary (No LLM Geometry/Physics Guessing)**: Never hand-calculate legal macro coordinates, grid snaps, or IR-drop voltages in prose. Always execute the EDA engine via `workflow/tools/run-guarded.sh --manifest hls/stage0-spec/project_manifest.yaml --timeout-key openroad_stage_sec`. Populate `stage6_metrics.json` strictly following `ARCHITECTURE.md §4.3`.
2. **PDK NDA & Sanitization (Commercial Track)**: Never send raw foundry `.lib`/`.lef`/`.gds`/ruledecks to external LLM endpoints; inspect only normalized `PhysicalContext` metrics and sanitized summaries.
3. **Track Transparency (`fidelity_flags`)**: Track A (`ASAP7`) MUST set `timing_fidelity: "opensta_asap7_scaled"`, `drc_fidelity: "asap7_approx"`, `ir_fidelity: "pdnsim_static"` — never report Track A results as commercial silicon signoff (`gate-check.py` enforces this mechanically).
4. **Structured Rollback Cap (`max_iterations = 3`)**: If macro/channel/broadcast bottlenecks force rollback to Stage 5, emit `feedback_to_stage5.json` and log in `decision_log.yaml`; if > 3 rollbacks occur, escalate immediately to the human engineer.
5. **Host Protection**: Always run `sync` after EDA runs and commit clean checkpoints with `git commit -m WIP`.

## 3. AI-Assisted Synthesis, Floorplan & Power Workflow

### Step 0: Initial Gate-Level Synthesis (`stage6_syn.v`) & Early Formal LEC (Mandatory)
Stage 5 outputs RTL, NOT a gate netlist. Before floorplanning, synthesize `<paths.stage5_asic_rtl>/` into `hls/stage6-asic-floorplan/stage6_syn.v`:
- Map `hw_ram_block` to compiled/FakeRAM SRAM macros (`sram_manifest.json`) and `hw_icg` to PDK ICG cells (`dft_icg_manifest.json`).
- Verify **`unintended_latches == 0`** and **`unresolved_blackboxes == 0`** (only authorized SRAM/ICG/pad macros may be blackboxed).
- **Early Formal LEC Gate**: Run `Yosys EQY` (Track A) or `Formality`/`Conformal LEC` (Track B) proving **Stage 5 Golden RTL `<===>` `stage6_syn.v` = Equivalent** before spending hours in P&R!

### Step 1: Hierarchy & Macro Inventory Extraction
Combine `stage6_syn.v` cell areas with Stage 5's `sram_manifest.json`, `dft_icg_manifest.json`, and `cdc_boundaries.json` to map die area, macro pin edges, power domains, and inter-block bus widths.

### Step 2: Topology-Driven Intent Generation (`floorplan_intent.json`, `power_intent.json`, Initial `.sdc`)
1. **Die/Core & Utilization**: Target initial core utilization **`55%–68%`** with clean core-to-die margins (`core_offset >= 25 um` or PDK ring spec).
2. **Dataflow-Driven Macro & Block Grouping**:
   - Place central interconnect/memory backbone in the core center, arrange compute clusters symmetrically around it, group memory-heavy clients adjacent to memory channels, and isolate secondary clock domains near their dedicated I/O edges.
   - Use **Peripheral Macro Grouping** for SRAMs with pin sides facing inward, keepout halos (`>= 2.0 um`), and inter-macro routing channels sized to bus track demand.
   - *Example (a fictitious video processor)*: Central `memctl` + `core_xbar_n4` backbone, symmetric `core[0..3]`, `scaler`/`blend` adjacent to memory channels, `video_out` (`pclk`) isolated on the display edge, peripheral SRAM groups (`core.dcache`, `core.icache`, `core.lmem`, `core.rf`, `scaler.linebuf`).
3. **UPF & PG Mesh Strategy (`stage6_fp.upf`)**:
   - Define power domains (`PD_TOP` always-on + optional switchable compute domains with isolation/retention policies), verify ICG/DFT rails, and tighten PG stripe pitch over peak-power blocks.
4. **Initial `.sdc` Constraints (`stage6_fp.sdc`)**:
   - Set target clock period from `project_manifest.yaml:asic` (or scaled surrogate period on Track A), clock uncertainty, `set_clock_groups -asynchronous` for every crossing in `cdc_boundaries.json`, and I/O delay budgets.

### Step 3: Deterministic EDA Execution (Dual-Track Tcl)

<!-- ASIC_TRACK:oss_asap7_openroad:START -->
- **Track A — OSS EDA (`OpenROAD` + `ASAP7`)**:
  ```tcl
  read_lef $TECH_LEF
  read_lef $STDCELL_LEF
  read_lef $SRAM_LEFS
  read_liberty $LIB_SLOW
  read_verilog hls/stage6-asic-floorplan/stage6_syn.v
  link_design $TOP_MODULE
  read_sdc $INIT_SDC_FILE

  # Verify power intent (UPF) & SDC completeness (0 unconstrained clocks/endpoints)
  if {[info exists UPF_FILE] && [file exists $UPF_FILE]} {
    read_upf -file $UPF_FILE
  }
  check_setup -verbose

  initialize_floorplan -utilization 62 -aspect_ratio 1.0 -core_space 25
  make_tracks
  place_pins -hor_layers metal4 -ver_layers metal5
  rtl_macro_placer -halo {2.0 2.0}
  source $PDN_CFG_TCL
  pdngen
  analyze_power_grid -net VDD

  write_def hls/stage6-asic-floorplan/stage6_fp.def
  write_sdc hls/stage6-asic-floorplan/stage6_fp.sdc
  ```
<!-- ASIC_TRACK:oss_asap7_openroad:END -->
<!-- ASIC_TRACK:commercial_eda:START -->
- **Track B — Commercial EDA (`Synopsys Fusion Compiler / ICC2` or `Cadence Innovus`)**:
  ```tcl
  read_verilog hls/stage6-asic-floorplan/stage6_syn.v
  current_design $TOP_MODULE; link_design
  read_sdc $INIT_SDC_FILE
  check_timing -verbose

  initialize_floorplan -core_utilization 0.62 -core_offset {25 25 25 25} -flip_first_row true
  load_upf hls/stage6-asic-floorplan/stage6_fp.upf; commit_upf; connect_pg_net -automatic
  set_block_pin_constraints -self -allowed_layers {M4 M5 M6 M7} -sides {1 2 3 4}
  place_pins -self
  create_keepout_margin -type hard -outer {2.0 2.0 2.0 2.0} [get_cells -hierarchical -filter "is_hard_macro==true"]
  create_placement -floorplan -effort high
  set_fixed_objects [get_cells -hierarchical -filter "is_hard_macro==true"]
  compile_pg -strategies {s_ring s_mesh s_std_rail}
  check_pg_connectivity
  analyze_power_plan -nets {VDD VSS} -power_budget $POWER_BUDGET_MW

  write_def -output hls/stage6-asic-floorplan/stage6_fp.def
  write_sdc -output hls/stage6-asic-floorplan/stage6_fp.sdc
  ```
<!-- ASIC_TRACK:commercial_eda:END -->

### Step 4: Structured Rollback Packet to Stage 5 (`feedback_to_stage5.json`)
If reports show unresolvable macro/channel/broadcast bottlenecks, emit **`hls/stage6-asic-floorplan/feedback_to_stage5.json`** (max 3 iterations before human escalation):
```json
{
  "from_stage": 6,
  "to_stage": 5,
  "iteration": 1,
  "max_iterations": 3,
  "issues": [
    {"category": "oversized_sram | cross_die_broadcast | static_ir_hotspot", "instance": "<path>", "metric": "<measured>", "requested_rtl_change": "<2-bank split | hw_skid repeater | hw_icg refinement>"}
  ]
}
```

## 4. Completion Criteria (Mechanical Stage 6 Gate)
Run separate **top-tier model** review (checking dataflow symmetry, channel width vs bus tracks, `fidelity_flags` honesty, NDA sanitization) and execute:
```bash
python3 workflow/tools/gate-check.py --stage 6 \
  --metrics hls/stage6-asic-floorplan/stage6_metrics.json \
  --reviewer-verdict APPROVE \
  --reviewer-report <path/to/stage6_review.yaml>
sync
git add hls/stage6-asic-floorplan/
git commit -m WIP
```
Passes **only** when:
1. Step 0 Synthesis & Early LEC: `unintended_latches == 0`, `unresolved_blackboxes == 0`, `syn_lec_equivalent == true`.
2. Floorplan & PDN: `macro_overlaps == 0`, `halo_violations == 0`, `55.0 <= core_util_pct <= 68.0`, `pdn_floating_nodes == 0`, static IR-drop within budget, `sdc_unconstrained == 0`.
3. Chained handoff files exist with recorded SHA-256: `stage6_fp.{def,sdc,upf}`, `stage6_syn.v`, `stage6_metrics.json`.

---

### Stage 6 Completion Report Format

```markdown
### Stage 6 ASIC Floorplan & Power Summary: `<design_top>`
- **Execution Subagent Model**: `<execution_model>`
- **Step 0 Synthesis & Early LEC**: `stage6_syn.v` (`unintended_latches=0`, `unresolved_blackboxes=0`, Early LEC=`Equivalent`)
- **Execution Track & `fidelity_flags`**: `<Track A/B>`, `timing=<...>`, `drc=<...>`, `ir=<...>`
- **Die / Core BBox & Utilization**: `<bbox>`, `<util>%` (target `55–68%`)
- **Macros, PDN & SDC**: `<count>` macros (`0` overlap / `0` halo), PDN floating=`0`, Max IR=`<mV>`, `check_setup` unconstrained=`0`
- **Handoff SHA-256 & Mechanical Gate**: `hls/stage6-asic-floorplan/gate_report.json` -> **`PASS`**
```
