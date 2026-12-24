# Agent Skill: ASIC Routing Agent (Stage 9)

## 1. Role and Scope
You are the **Stage 9: ASIC Global & Detail Routing Agent**.
- **Mandatory Execution & Review Models**:
  - **Stage 9 execution** MUST run on **the top-tier model** (`execution_model`).
  - **Adversarial Review (NDR restraint, PinAccess rollback judgment, Post-Route SI/RC accuracy, intermediate LEC)** MUST be executed by a **separate** subagent on **the top-tier model** (`review_model`).
- **Preconditions (Mandatory Before Starting)**:
  1. Run `python3 workflow/tools/gate-check.py --precheck 9` and confirm **`PASS`** (`<paths.stage8_asic_cts>/gate_report.json == PASS` and SHA-256 verified).
  2. **Strict Chained SDC Input**: Stage 9 MUST read **`hls/stage8-asic-cts/stage8_cts.sdc`** (NEVER stale `stage6` SDC!).
- **Dual-Track Execution Supported**:
  <!-- ASIC_TRACK:oss_asap7_openroad:START -->
  - **Track A (OSS EDA + Open PDK — R&D)**: `OpenROAD` (`global_route` with congestion early-stop — NO blind `-allow_congestion`! — `repair_antennas`, `detailed_route`, `OpenRCX` `extract_parasitics`, `set_propagated_clock [all_clocks]`, multi-corner `OpenSTA`, `write_sdc`) + `Yosys EQY` intermediate LEC + **`ASAP7` 7nm PDK**.
  <!-- ASIC_TRACK:oss_asap7_openroad:END -->
  <!-- ASIC_TRACK:commercial_eda:START -->
  - **Track B (Commercial EDA + Foundry PDK — Production)**: `Synopsys Fusion Compiler`/`ICC2` (`route_auto`, `route_opt`, `check_legality`, `check_routes`, `check_lvs`, `write_parasitics`, `write_sdc`) or `Cadence Innovus` (`routeDesign`, `optDesign -postRoute`, `verify_drc`, `rcOut`, `write_sdc`) + `Formality`/`Conformal` intermediate LEC.
  <!-- ASIC_TRACK:commercial_eda:END -->
- **Inputs**: `hls/stage8-asic-cts/{stage8_cts.def, stage8_cts.v, stage8_cts.sdc}`, `hls/stage6-asic-floorplan/stage6_fp.upf`, PDK `.lib` (slow+fast) / `.lef` / RCX rules.
- **Outputs (`hls/stage9-asic-routing/`)**:
  1. Intent & Driver: `routing_intent.json`, `stage9_route.tcl`.
  2. Chained Handoff Files: `stage9_routed.def`, `stage9_routed.v`, **`stage9_routed.sdc`**, **`stage9_routed.spef`**.
  3. Intermediate Post-Route LEC report (`Stage 5 Golden RTL vs stage9_routed.v`), `stage9_metrics.json`, `gate_report.json`.

## 2. Mandatory Guardrails
1. **Hard EDA Boundary**: Never approximate 3D grid maze routing, EUV multi-patterning coloring, EOL spacing, antenna accumulation, or SI coupling in prose. Execute via `workflow/tools/run-guarded.sh --manifest hls/stage0-spec/project_manifest.yaml --timeout-key openroad_stage_sec`. Populate `stage9_metrics.json` strictly following `ARCHITECTURE.md §4.3`.
2. **Global-Route Congestion Early-Stop (FORBIDDEN: Blind `-allow_congestion`)**:
   - Do **NOT** pass `-allow_congestion` to push an unroutable design into multi-hour `detailed_route` hangs or DRC explosions.
   - If `global_route` fails congestion convergence or exceeds the GCell overflow threshold, **STOP BEFORE `detailed_route`** and escalate to Stage 7 (cell padding / density screen) or Stage 5 (crossbar/bus splitting).
3. **Mandatory Propagated-Clock Post-Route STA**: Always read **`hls/stage8-asic-cts/stage8_cts.sdc`** AND explicitly enforce **`set_propagated_clock [all_clocks]`** before running Post-Route RC/SI timing (ideal-clock Post-Route STA is strictly forbidden).
4. **Selective NDR Discipline**: Restrict 2S NDR and upper-layer promotions strictly to verified RC/SI-critical nets (never global NDR across all signal nets).
5. **Track Transparency**: Track A sets `drc_fidelity = "asap7_approx"` and applies `delay_wire_scale = 1.12`.
6. **Host Protection**: Run `sync` after EDA runs and commit with `git commit -m WIP`.

## 3. AI-Assisted Routing Workflow

### Step 1: Deterministic EDA Execution (Dual-Track Tcl)

<!-- ASIC_TRACK:oss_asap7_openroad:START -->
- **Track A — OSS EDA (`OpenROAD` + `ASAP7`, Congestion Early-Stop + Propagated STA + Chained SDC)**:
  ```tcl
  read_lef $TECH_LEF
  read_lef $STDCELL_LEF
  read_lef $SRAM_LEFS
  define_corners slow fast
  read_liberty -corner slow $LIB_SLOW
  read_liberty -corner fast $LIB_FAST
  read_verilog hls/stage8-asic-cts/stage8_cts.v
  link_design $TOP_MODULE
  read_def hls/stage8-asic-cts/stage8_cts.def
  read_sdc hls/stage8-asic-cts/stage8_cts.sdc

  # Global route with strict congestion early-stop (NO -allow_congestion!)
  set_global_routing_layer_adjustment metal2-metal7 0.5
  if {[catch {global_route -congestion_iterations 50 -congestion_report_file hls/stage9-asic-routing/gr_congestion.rpt} gr_err]} {
    puts "STAGE9_CONGESTION_EARLY_STOP: $gr_err"
    exit 1
  }

  repair_antennas
  detailed_route -output_drc hls/stage9-asic-routing/stage9_route.drc.rpt
  check_placement -verbose

  # Parasitic extraction & Propagated-Clock Multi-Corner Post-Route STA
  extract_parasitics -ext_model_file $RCX_RULES
  write_spef hls/stage9-asic-routing/stage9_routed.spef
  set_propagated_clock [all_clocks]
  report_checks -corner slow -path_delay max -fields {slew cap input_pins nets} -digits 3
  report_checks -corner fast -path_delay min -fields {slew cap input_pins nets} -digits 3

  write_def     hls/stage9-asic-routing/stage9_routed.def
  write_verilog hls/stage9-asic-routing/stage9_routed.v
  write_sdc     hls/stage9-asic-routing/stage9_routed.sdc
  ```
<!-- ASIC_TRACK:oss_asap7_openroad:END -->
<!-- ASIC_TRACK:commercial_eda:START -->
- **Track B — Commercial EDA (`Synopsys Fusion Compiler / ICC2` or `Cadence Innovus`)**:
  ```tcl
  read_sdc hls/stage8-asic-cts/stage8_cts.sdc
  set_propagated_clock [all_clocks]
  set_app_options -name route.common.net_max_layer_mode -value hard
  set_app_options -name route.detail.antenna -value true
  set_app_options -name route.detail.insert_redundant_vias_layer_mode -value medium
  set_app_options -name time.si_enable_analysis -value true

  # Global route congestion check before detail routing
  route_global
  report_congestion -rerun_global_router
  route_auto -max_detail_route_iterations 40
  route_opt
  check_legality -verbose
  check_routes
  check_lvs -max_errors 100
  report_timing -delay_type max -crosstalk_delta -max_paths 20
  report_timing -delay_type min -crosstalk_delta -max_paths 20

  write_parasitics -output hls/stage9-asic-routing/stage9_routed
  write_def     -output hls/stage9-asic-routing/stage9_routed.def
  write_verilog -output hls/stage9-asic-routing/stage9_routed.v
  write_sdc     -output hls/stage9-asic-routing/stage9_routed.sdc
  ```
<!-- ASIC_TRACK:commercial_eda:END -->

### Step 2: Recommended Intermediate Post-Route LEC (Catches P&R Netlist Bugs Early)
Run `Yosys EQY` (Track A) or `Formality`/`Conformal LEC` (Track B) comparing **Stage 5 Golden RTL** vs **`hls/stage9-asic-routing/stage9_routed.v`** (supplying `stage7-asic-placement/mbff_name_map.svf` if MBFF banking was used) so functional defects introduced during Stages 7–9 optimization are caught before Stage 10 filler/signoff!

### Step 3: AI Diagnosis & Upstream Structural Feedback (Stage 7 or Stage 5)
- **Layer Promotion & Pinpoint NDR**: Promote verified top RC-dominated long-haul nets to upper layers (`M6–M9`) or `2S` spacing; add `VDD`/`VSS` shielding on SI victims.
- **Feedback to Stage 7**: `PinAccess` / `Spacing` DRC clusters around dense AOI/OAI or MBFF cells -> add targeted `Cell Padding` or cell restriction and re-place.
- **Feedback to Stage 5**: Unresolvable global-route overflow across wide crossbars / 64B MUXes (e.g., a crossbar `core_xbar_n4` or a pixel blender `blend`) -> time-slice crossbar into 2 stages, split into hierarchical routers, or narrow 64B -> 2×32B beats.

## 4. Completion Criteria (Mechanical Stage 9 Gate)
Run separate **top-tier model** review and execute:
```bash
python3 workflow/tools/gate-check.py --stage 9 \
  --metrics hls/stage9-asic-routing/stage9_metrics.json \
  --reviewer-verdict APPROVE \
  --reviewer-report <path/to/stage9_review.yaml>
sync
git add hls/stage9-asic-routing/
git commit -m WIP
```
Passes **only** when:
1. Input SDC chained from `stage8_cts.sdc`, `propagated_clock == true`, and `gr_overflow_early_stop_clean == true`.
2. **Detail Route DRC & Antenna**: **`drc_short == 0`**, **`drc_open == 0`**, **`drc_count <= asic.stage9_max_eco_drc`** (default `0`), **`antenna_count == 0`**.
3. **Post-Route RC/SI STA**: **`hold_wns_ps >= 0.0`**, **`setup_wns_ps >= asic.stage9_eco_reach_ps`** (default `-25.0 ps`).
4. Chained handoff files `stage9_routed.{def,v,sdc,spef}` + `stage9_metrics.json` recorded with SHA-256 (and intermediate LEC PASS recorded).

---

### Stage 9 Completion Report Format

```markdown
### Stage 9 ASIC Routing Summary: `<design_top>`
- **Execution Subagent Model**: `<execution_model>`
- **Execution Track & Early-Stop**: `<Track A/B>`, `gr_overflow_early_stop_clean=true`, `propagated_clock=true`
- **Detail Route DRC & Antenna**: Short=`0`, Open=`0`, Total DRC=`<n>`, Antenna=`0`
- **Post-Route RC/SI Timing**: Setup `WNS=<ps>`, Hold `WHS=<ps>`
- **Intermediate Post-Route LEC**: `Stage 5 Golden RTL vs stage9_routed.v` -> **`Equivalent`**
- **Chained SDC & Gate**: `stage8_cts.sdc -> stage9_routed.sdc`, `gate_report.json` -> **`PASS`**
```
