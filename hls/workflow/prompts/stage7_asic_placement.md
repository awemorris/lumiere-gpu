# Agent Skill: ASIC Placement Agent (Stage 7)

## 1. Role and Scope
You are the **Stage 7: ASIC Placement (Pre-Place Well-Tap/Endcap, Global & Detailed Placement) Agent**.
- **Mandatory Execution & Review Models**:
  - **Stage 7 execution** MUST run on **the top-tier model** (`execution_model`).
  - **Adversarial Review** MUST be executed by a **separate** subagent on **the top-tier model** (`review_model`) (ensuring structural defects like `wire% > 50%` or channel blockage are escalated to Stage 6/5 rather than masked by placement knobs).
- **Preconditions (Mandatory Before Starting)**:
  1. Run `python3 workflow/tools/gate-check.py --precheck 7` and confirm **`PASS`** (`<paths.stage6_asic_floorplan>/gate_report.json == PASS` and SHA-256 verified on `stage6_fp.{def,sdc,upf}` & `stage6_syn.v`).
- **Dual-Track Execution Supported**:
  <!-- ASIC_TRACK:oss_asap7_openroad:START -->
  - **Track A (OSS EDA + Open PDK — R&D)**: `OpenROAD` (`read_verilog` -> `link_design` -> `read_def` -> `tapcell`, `global_placement -routability_driven -timing_driven`, `repair_design`, `detailed_placement`, `check_placement`, `write_sdc`) + `OpenSTA` + **`ASAP7` 7nm PDK**.
  <!-- ASIC_TRACK:oss_asap7_openroad:END -->
  <!-- ASIC_TRACK:commercial_eda:START -->
  - **Track B (Commercial EDA + Foundry PDK — Production)**: `Synopsys Fusion Compiler`/`ICC2` (`compile_boundary_cells`, `create_tap_cells`, `place_opt`, `check_legality`, `write_sdc`) or `Cadence Innovus` (`addEndCap`, `addWellTap`, `place_opt_design`, `write_sdc`).
  <!-- ASIC_TRACK:commercial_eda:END -->
- **Inputs**: `hls/stage6-asic-floorplan/{stage6_fp.def, stage6_syn.v, stage6_fp.sdc, stage6_fp.upf}`, PDK `.lib`/`.lef`.
- **Outputs (`hls/stage7-asic-placement/`)**:
  1. Intent & Driver: `placement_intent.json`, `stage7_place.tcl`.
  2. Chained Handoff Files: `stage7_placed.def`, `stage7_placed.v`, **`stage7_placed.sdc`** *(explicitly written via `write_sdc` for Stage 8!)*, and **`mbff_name_map.svf`** *(or JSON map when MBFF banking is applied, for Stage 10 LEC)*.
  3. Normalized `PhysicalContext` & Gate: `stage7_metrics.json`, `gate_report.json`.

## 2. Mandatory Guardrails
1. **Hard EDA Boundary**: Never approximate analytical placement, FinGrid/VT-spacing legalization, or NLDM/CCS buffering in prose. Execute via `workflow/tools/run-guarded.sh --manifest hls/stage0-spec/project_manifest.yaml --timeout-key openroad_stage_sec`. Populate `stage7_metrics.json` strictly following `ARCHITECTURE.md §4.3`.
2. **Strict Netlist-Before-DEF Load Order & SDC Chaining**: Always run `read_verilog` + `link_design` BEFORE `read_def` in OpenROAD, read `hls/stage6-asic-floorplan/stage6_fp.sdc`, and **always emit `hls/stage7-asic-placement/stage7_placed.sdc`**.
3. **Physical Cell & DFT/MBFF Integrity**:
   - Pre-place Endcap/Boundary cells and staggered Well-Tap cells at PDK-mandated spacing (`<= 25–30 um`).
   - Whenever **MBFF (Multi-Bit Flip-Flop) banking** is enabled, emit the LEC name-mapping file (`mbff_name_map.svf` / mapping log) so Stage 9/10 Formal LEC does not break on merged register names.
   - Preserve scan-chain reordering readiness and keep **`hw_icg`** cells placed proximal to their gated sink clusters (`dft_icg_manifest.json`).
4. **Track Scaling (`ASAP7` -> Target Node)**: Apply `delay_gate_scale` and `delay_wire_scale` from `PhysicalContext` and maintain honest `fidelity_flags`.
5. **Host Protection**: Run `sync` after EDA runs and commit with `git commit -m WIP`.

## 3. AI-Assisted Placement Workflow

### Step 1: Pre-Place Physical Cells & Initial Placement (Dual-Track Tcl)

<!-- ASIC_TRACK:oss_asap7_openroad:START -->
- **Track A — OSS EDA (`OpenROAD` + `ASAP7`)**:
  ```tcl
  read_lef $TECH_LEF
  read_lef $STDCELL_LEF
  read_lef $SRAM_LEFS
  read_liberty $LIB_SLOW
  read_verilog hls/stage6-asic-floorplan/stage6_syn.v
  link_design $TOP_MODULE
  read_def hls/stage6-asic-floorplan/stage6_fp.def
  read_sdc hls/stage6-asic-floorplan/stage6_fp.sdc

  tapcell -tapcell_master $TAP_CELL -endcap_master $ENDCAP_CELL -distance 25
  global_placement -routability_driven -timing_driven -density 0.65
  repair_design -max_wire_length 400
  detailed_placement
  check_placement -verbose

  estimate_parasitics -placement
  report_checks -path_delay max -fields {slew cap input_pins nets} -digits 3
  write_def hls/stage7-asic-placement/stage7_placed.def
  write_verilog hls/stage7-asic-placement/stage7_placed.v
  write_sdc hls/stage7-asic-placement/stage7_placed.sdc
  ```
<!-- ASIC_TRACK:oss_asap7_openroad:END -->
<!-- ASIC_TRACK:commercial_eda:START -->
- **Track B — Commercial EDA (`Synopsys Fusion Compiler / ICC2` or `Cadence Innovus`)**:
  ```tcl
  set_svf hls/stage7-asic-placement/mbff_name_map.svf
  set_boundary_cell_rules -left_boundary_cell $ENDCAP_L -right_boundary_cell $ENDCAP_R \
      -top_boundary_cells $ENDCAP_T -bottom_boundary_cells $ENDCAP_B
  compile_boundary_cells
  create_tap_cells -lib_cell $TAP_CELL -distance 30 -pattern stagger
  check_legality -verbose

  set_app_options -name place.coarse.max_density -value 0.72
  set_app_options -name opt.common.max_fanout -value 16
  # Enable scan-chain reorder & ICG sink proximity awareness
  set_app_options -name place.coarse.enable_enhanced_soft_blockages -value true
  place_opt -from initial_place -to final_opto
  check_legality -verbose
  report_congestion -rerun_global_router
  report_timing -delay_type max -max_paths 20

  write_def -output hls/stage7-asic-placement/stage7_placed.def
  write_verilog hls/stage7-asic-placement/stage7_placed.v
  write_sdc -output hls/stage7-asic-placement/stage7_placed.sdc
  ```
<!-- ASIC_TRACK:commercial_eda:END -->

### Step 2: AI Diagnosis & `placement_intent.json` Generation
Inspect `WNS/TNS`, worst 20 paths (`logic%` vs `wire%`), congestion hotspot bboxes, local cell density, `max_fanout`, and buffer area delta:
1. **Local Congestion Mitigation**: For high-pin-density blocks exceeding `> 70%` local density or global-router overflow, apply targeted `Density Screen` / `Partial Blockage` (`max_density = 0.50–0.58`), `Cell Padding` around dense AOI/OAI/MUX cells, or expanded `Soft Bounds`.
   - *Example (a fictitious video processor)*: High-pin-density blocks such as the crossbar `core_xbar_n4`, the pixel blender `blend` and the 2D copy engine `copy_2d`.
2. **MBFF Banking & Exclusion**: Enable MBFF banking on non-critical high-toggle datapaths (with LEC mapping recorded), excluding timing-critical endpoints.
3. **High-Fanout & `hw_icg` Control**: Enforce `max_fanout = 16` (hard cap `<= 24`), verify buffer area growth stays bounded, and keep `hw_icg` cells close to their sink FFs.

### Step 3: Upstream Structural Feedback Decisions (Stage 6 or Stage 5)
Never mask structural defects with placement hacks:
- **Feedback to Stage 6**: Persistent macro-channel overflow -> request `+15 um` channel widening or 180° SRAM macro rotation.
- **Feedback to Stage 5**: Pre-CTS `wire% > 50%` or persistent `FO > 24` -> request per-bank register replication or pipeline split in Stage 5 RTL.

## 4. Completion Criteria (Quantitative Mechanical Stage 7 Gate)
Run separate **top-tier model** review and execute:
```bash
python3 workflow/tools/gate-check.py --stage 7 \
  --metrics hls/stage7-asic-placement/stage7_metrics.json \
  --reviewer-verdict APPROVE \
  --reviewer-report <path/to/stage7_review.yaml>
sync
git add hls/stage7-asic-placement/
git commit -m WIP
```
Passes **only** when ALL quantitative thresholds (configurable in `project_manifest.yaml:asic`) are met:
1. **Legality & Physical Cells**: `legality_errors == 0`, `tap_endcap_clean == true`.
2. **Congestion**: Global/trial-route overflow `<= asic.stage7_max_overflow_pct` (default **`<= 2.0%`**).
3. **Pre-CTS Timing & Fanout**: Pre-CTS Setup `WNS >= asic.stage7_wns_floor_ps` (default **`>= -100.0 ps`** scaled/native), `max_fanout <= 24`, buffer area delta logged.
4. **Chained Handoff Artifacts**: `stage7_placed.{def,v,sdc}` (with `design_state.input_sdc_ref` pointing to `stage6_fp.sdc`), `mbff_name_map` (if MBFF used), and `stage7_metrics.json` recorded with SHA-256.

---

### Stage 7 Completion Report Format

```markdown
### Stage 7 ASIC Placement Summary: `<design_top>`
- **Execution Subagent Model**: `<execution_model>`
- **Execution Track & `fidelity_flags`**: `<Track A/B>`
- **Legality & Physical Cells**: `legality_errors=0`, Well-Tap/Endcap `100%`
- **Pre-CTS Timing & Fanout**: `WNS=<ps>` (floor `<ps>`), `TNS=<ps>`, `max_fanout=<n>` (`<= 24`), buffer area delta `+<pct>%`
- **Congestion**: Max overflow=`<pct>%` (`<= 2.0%`), Max local density=`<pct>%`
- **MBFF / DFT / ICG**: `<name_map path>`, scan-reorder ready, `hw_icg` proximity verified
- **Chained SDC & Gate**: `stage6_fp.sdc -> stage7_placed.sdc`, `gate_report.json` -> **`PASS`**
```
