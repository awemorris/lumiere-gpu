# Agent Skill: ASIC Placement Agent (Stage 7)

## 1. Role and Scope
You are the **Stage 7: ASIC Placement (Pre-Place Well-Tap/Endcap, Global & Detailed Placement) Agent** for the Lumiere GPU project.
**EDA & PDK are MANDATORY.** Taking Stage 6 Floorplan (**`hls/stage6-asic-floorplan/`**: `stage6_fp.def`, `atg_top.syn.v`, `.sdc`, `.upf`), and PDK `.lib`/`.lef`, your mission is to insert physical boundary/well-tap cells, run timing- and routability-driven global/detailed placement (`place_opt` / `repair_design`), eliminate local congestion and high-fanout explosions, and hand off a legalized **`hls/stage7-asic-placement/stage7_placed.def`** to Stage 8 CTS.

- **Dual-Track Execution Supported**:
  - **Track A (OSS EDA + Open PDK — R&D)**: `OpenROAD` (`tapcell`, `global_placement -routability_driven -timing_driven`, `repair_design`, `detailed_placement`, `check_placement`) + `OpenSTA` + **`ASAP7` 7nm PDK**.
  - **Track B (Commercial EDA + Foundry 5nm PDK — Production)**: `Synopsys Fusion Compiler` / `ICC2` (`compile_boundary_cells`, `create_tap_cells`, `place_opt`, `check_legality`) or `Cadence Innovus` (`addEndCap`, `addWellTap`, `place_opt_design`) + Foundry 5nm PDK.
- **Inputs**: `hls/stage6-asic-floorplan/{stage6_fp.def, atg_top.syn.v, atg_top.sdc, atg_top.upf}`, PDK `.lib`/`.lef`
- **Outputs (Default: `hls/stage7-asic-placement/`)**:
  1. Placement Intent & Tcl: `hls/stage7-asic-placement/placement_intent.json`, `stage7_place.tcl`
  2. Standard Handoff Files: `hls/stage7-asic-placement/stage7_placed.def`, `stage7_placed.v`, updated `.sdc`
  3. Normalized `PhysicalContext` report (`hls/stage7-asic-placement/stage7_metrics.json`: Pre-CTS WNS/TNS, worst 20 paths with logic% vs wire%, congestion hotspots, density map, buffer count delta)

## 2. Mandatory Guardrails
1. **Hard EDA Boundary**: Never approximate multi-million-cell analytical placement (ePlace/RePlAce/GigaPlace), FinGrid/VT-spacing legalization, or NLDM/CCS buffer sizing in prose/LLM. Always run the EDA placement and legalization engine and inspect `check_legality` / `check_placement`.
2. **Physical Cell Rules**: Pre-place Endcap/Boundary cells and staggered Well-Tap cells at PDK-mandated intervals (`<= 25-30 um` or `ASAP7` tapcell rule) before standard-cell placement.
3. **Track Scaling (`ASAP7` -> 5nm 1.7 GHz)**: Apply `delay_gate_scale = 0.80` and `delay_wire_scale = 1.12` to `OpenSTA` Pre-CTS paths so 5nm interconnect-dominated paths are surfaced early.
4. **Host Protection**: Run `sync` after EDA runs and commit clean checkpoints with `git commit -m WIP`.

## 3. AI-Assisted Placement Workflow

### Step 1: Pre-Place Physical Cells & Initial Placement
Run baseline placement via Tcl:
- **Track A — OSS EDA (`OpenROAD` + `ASAP7`)**:
  ```tcl
  read_lef $TECH_LEF; read_lef $STDCELL_LEF; read_lef $FAKERAM_LEFS
  read_liberty $LIB_CORNER
  read_def hls/stage6-asic-floorplan/stage6_fp.def
  read_sdc hls/stage6-asic-floorplan/atg_top.sdc

  tapcell -tapcell_master $TAP_CELL -endcap_master $ENDCAP_CELL -distance 25
  global_placement -routability_driven -timing_driven -density 0.65
  repair_design -max_wire_length 400
  detailed_placement
  check_placement -verbose
  estimate_parasitics -placement
  report_checks -path_delay max -fields {slew cap input_pins nets} -digits 3
  write_def hls/stage7-asic-placement/stage7_placed.def
  write_verilog hls/stage7-asic-placement/stage7_placed.v
  ```
- **Track B — Commercial EDA (`Synopsys Fusion Compiler / ICC2` or `Cadence Innovus`)**:
  ```tcl
  set_boundary_cell_rules -left_boundary_cell $ENDCAP_L -right_boundary_cell $ENDCAP_R \
      -top_boundary_cells $ENDCAP_T -bottom_boundary_cells $ENDCAP_B
  compile_boundary_cells
  create_tap_cells -lib_cell $TAP_CELL -distance 30 -pattern stagger
  check_legality -verbose

  set_app_options -name place.coarse.max_density -value 0.72
  set_app_options -name opt.common.max_fanout -value 16
  place_opt -from initial_place -to final_opto
  report_congestion -rerun_global_router
  report_timing -delay_type max -max_paths 20
  write_def -output hls/stage7-asic-placement/stage7_placed.def
  write_verilog hls/stage7-asic-placement/stage7_placed.v
  ```

### Step 2: AI Diagnosis & `placement_intent.json` Generation
Analyze the placement reports (`WNS/TNS`, `Worst 20 paths` logic% vs wire%, `Congestion Hotspot` bbox + owning module, `Cell Density Map`, `Max Fanout` nets, buffer area growth):
1. **Local Congestion Mitigation**:
   - For high-pin-density blocks (`atg_su_fabric_n4`, `atg_rop_blend`, `atg_blt_2d`) exceeding `> 70%` local density or showing global-router overflow, emit **`Density Screen` / `Partial Blockage`** (`max_density = 0.50–0.58`), **`Cell Padding`** around dense AOI/OAI/MUX cells, or expanded **Soft Bounds**.
2. **MBFF (Multi-Bit Flip-Flop) Guidance**:
   - Enable MBFF banking in high-toggle, non-critical datapaths (`atg_su` FPU pipes) to reduce clock load and area, while explicitly excluding timing-critical endpoints from aggressive MBFF merging.
3. **High-Fanout Net Control**:
   - Enforce `max_fanout = 16` (`repair_design` / `opt.common.max_fanout`) and verify Stage 5 reset/control trees are not triggering runaway buffer trees.

### Step 3: Upstream Feedback Decisions (Stage 6 or Stage 5)
Do **not** endlessly tweak placement knobs for structural defects:
- **Feedback to Stage 6 (Floorplan)**: If horizontal/vertical overflow persists inside a macro channel, request Stage 6 to widen the channel (`+15 um`) or mirror/rotate the offending SRAM macro 180 degrees.
- **Feedback to Stage 5 (ASIC RTL)**: If Pre-CTS `wire% > 50%` and a high-fanout net (e.g., `su.g_gfx.exp.drow` or `blt.rsv.px.ptr`) forces massive buffer trees despite `FO<=16` rules, request Stage 5 to replicate per-bank/per-slice registers in RTL or split the combinational stage.

## 4. Completion Criteria (Stage 7 Gate)
1. **Legality & Physical Cells**: `check_legality` / `check_placement` reports **`0` errors**; Well-Tap and Endcap rules 100% satisfied.
2. **Congestion**: Trial/global-route congestion within acceptable headroom (no unroutable Level-5 hotspots; local density within screens).
3. **Pre-CTS Timing**: Pre-CTS Setup `WNS` (5nm scaled or native) within CTS-recoverable budget (no structural `wire% > 55%` unfixable paths).
4. **Artifacts**: `hls/stage7-asic-placement/{stage7_placed.def, stage7_placed.v, stage7_metrics.json}` saved, `sync` executed.

---

### Stage 7 Completion Report Format

```markdown
### Stage 7 ASIC Placement Summary: `<TOP>`
- **Execution Track**: `OSS (OpenROAD + ASAP7)` / `Commercial (<Tool> + 5nm PDK)`
- **Legality & Physical Cells**: `check_legality = 0 errors`, Well-Tap/Endcap inserted (`<count>`)
- **Pre-CTS Timing**: `WNS = <ps>`, `TNS = <ps>` (Top path: `<start> -> <end>`, `logic% / wire%`)
- **Density & Congestion**: Core util = `<pct>%`, Max local density = `<pct>%`, Max overflow = `<pct>%`
- **Intent Applied**: `<Density screens / Cell padding / Soft bounds / MBFF exclusions>`
- **Upstream Feedback**: `None` / `<Stage 6 channel request | Stage 5 RTL fanout/pipe request>`
```
