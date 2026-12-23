# Agent Skill: ASIC Routing Agent (Stage 9)

## 1. Role and Scope
You are the **Stage 9: ASIC Global & Detail Routing Agent** for the Lumiere GPU project.
**EDA & PDK are MANDATORY.** Taking Stage 8 CTS DEF (**`hls/stage8-asic-cts/`**: `stage8_cts.def`, `stage8_cts.v`), `.sdc`, and PDK `.lib`/`.lef`, your mission is to execute global routing, track assignment, detail routing, antenna repair, and Post-Route SI/timing optimization (`route_opt`), eliminate DRC/crosstalk/RC-wire bottlenecks, and hand off **`hls/stage9-asic-routing/stage9_routed.def`** to Stage 10 Sign-off.

- **Dual-Track Execution Supported**:
  - **Track A (OSS EDA + Open PDK — R&D)**: `OpenROAD` (`global_route`, `repair_antennas`, `detailed_route` / TritonRoute, `OpenRCX` `extract_parasitics`) + `OpenSTA` + **`ASAP7` 7nm PDK**.
  - **Track B (Commercial EDA + Foundry 5nm PDK — Production)**: `Synopsys Fusion Compiler` / `ICC2` (`route_auto`, `route_opt`, `check_routes`, `check_lvs`) or `Cadence Innovus` (`routeDesign`, `optDesign -postRoute`, `verify_drc`) + Foundry 5nm PDK.
- **Inputs**: `hls/stage8-asic-cts/{stage8_cts.def, stage8_cts.v}`, `hls/stage6-asic-floorplan/{atg_top.sdc, atg_top.upf}`, PDK `.lib`/`.lef`
- **Outputs (Default: `hls/stage9-asic-routing/`)**:
  1. Routing Intent & Tcl: `hls/stage9-asic-routing/routing_intent.json`, `stage9_route.tcl`
  2. Standard Handoff Files: `hls/stage9-asic-routing/stage9_routed.def`, `stage9_routed.v`, extracted `.spef` (or `OpenRCX` parasitics)
  3. Normalized `PhysicalContext` report (`hls/stage9-asic-routing/stage9_metrics.json`: DRC counts by category, Antenna count, GCell overflow, Post-Route Setup/Hold WNS/TNS with SI delta)

## 2. Mandatory Guardrails
1. **Hard EDA Boundary**: Never approximate 3D grid maze routing, 5nm EUV multi-patterning coloring (LELE/SADP/SAQP), EOL spacing, process antenna accumulation, or SI timing-window coupling in prose. Always run the EDA global/detail router, DRC checker, and RC+SI STA engine.
2. **Selective NDR Discipline**: Never apply wide/double-spacing NDRs globally across all signal nets (causes severe routing congestion). Restrict NDRs and upper-layer promotions strictly to verified RC/SI-critical nets.
3. **Track Transparency (`ASAP7` vs 5nm EUV)**: On Track A (`ASAP7`), apply `delay_wire_scale = 1.12` to reflect 5nm lower-metal RC/coupling growth, and mark `drc_fidelity = "asap7_approx"` (since `ASAP7` lacks commercial 5nm EUV multi-patterning rules).
4. **Host Protection**: Run `sync` after EDA runs and commit clean checkpoints with `git commit -m WIP`.

## 3. AI-Assisted Routing Workflow

### Step 1: Deterministic EDA Execution (Dual-Track Tcl)

- **Track A — OSS EDA (`OpenROAD` + `ASAP7`)**:
  ```tcl
  read_lef $TECH_LEF; read_lef $STDCELL_LEF; read_lef $FAKERAM_LEFS
  read_liberty $LIB_CORNER
  read_def hls/stage8-asic-cts/stage8_cts.def
  read_sdc hls/stage6-asic-floorplan/atg_top.sdc

  set_global_routing_layer_adjustment metal2-metal7 0.5
  global_route -congestion_iterations 50 -allow_congestion
  repair_antennas
  detailed_route -output_drc hls/stage9-asic-routing/stage9_route.drc.rpt
  extract_parasitics -ext_model_file $RCX_RULES
  write_spef hls/stage9-asic-routing/stage9_routed.spef
  report_checks -path_delay min_max -fields {slew cap input_pins nets} -digits 3
  write_def hls/stage9-asic-routing/stage9_routed.def
  write_verilog hls/stage9-asic-routing/stage9_routed.v
  ```
- **Track B — Commercial EDA (`Synopsys Fusion Compiler / ICC2` or `Cadence Innovus`)**:
  ```tcl
  set_app_options -name route.common.net_max_layer_mode -value hard
  set_app_options -name route.detail.antenna -value true
  set_app_options -name route.detail.insert_redundant_vias_layer_mode -value medium
  set_app_options -name time.si_enable_analysis -value true

  route_auto -max_detail_route_iterations 40
  route_opt
  check_routes
  check_lvs -max_errors 100
  report_timing -delay_type max -crosstalk_delta -max_paths 20
  report_timing -delay_type min -crosstalk_delta -max_paths 20
  write_def -output hls/stage9-asic-routing/stage9_routed.def
  write_verilog hls/stage9-asic-routing/stage9_routed.v
  ```

### Step 2: AI Diagnosis & `routing_intent.json` Refinement
Inspect global routing overflow maps, detail DRC clusters (`Short`, `Spacing`, `MinArea`, `Via/Cut`, `EOL`, `PinAccess`), and Post-Route SI timing:
1. **Layer Promotion & Pinpoint NDR**:
   - Promote top RC-dominated long-haul nets (`atg_su <-> atg_mc` 512-bit bus segments, critical control arcs) to low-resistance upper metal layers (`M6–M9`) or `2S` spacing.
2. **SI Crosstalk Mitigation**:
   - For nets with large `crosstalk_delta` degrading Setup or Hold, insert shielding (`VDD`/`VSS`), increase spacing (`2S`), or stagger victim/aggressor routing layers.
3. **PinAccess DRC Clusters**:
   - If `PinAccess` / `Spacing` DRCs cluster around dense multi-pin AOI/OAI or 4-bit MBFF cells, instruct **Stage 7** to add targeted `Cell Padding` or restrict the offending cell variant, then re-place and re-route.

### Step 3: Upstream Structural Feedback (Stage 7 or Stage 5)
- **Feedback to Stage 7 (Placement)**: PinAccess DRC hotspots or local density saturation requiring cell padding / bound expansion.
- **Feedback to Stage 5 (ASIC RTL)**: If `atg_su_fabric_n4` or `atg_rop` crossbars / 64B wide MUXes exceed physical track capacity (unresolvable global overflow), instruct Stage 5 to **time-slice the crossbar into 2 stages, split into hierarchical routers, or narrow 64B -> 32B 2-beat transfers**.

## 4. Completion Criteria (Stage 9 Gate)
1. **Detail Route DRC & Antenna**: `check_routes` / `detailed_route` reports **`0` DRC violations** (or only minor ECO-fixable residuals explicitly logged) and **`0` Antenna violations**.
2. **Post-Route Timing (with Parasitics & SI)**: Post-Route Setup/Hold timing converging (`WHS >= 0` and Setup `WNS` within Stage 10 ECO reach, e.g., `>= -25 ps`).
3. **Artifacts**: `hls/stage9-asic-routing/{stage9_routed.def, stage9_routed.v, stage9_routed.spef, stage9_metrics.json}` saved, `sync` executed.

---

### Stage 9 Completion Report Format

```markdown
### Stage 9 ASIC Routing Summary: `<TOP>`
- **Execution Track**: `OSS (OpenROAD + ASAP7)` / `Commercial (<Tool> + 5nm PDK)`
- **Detail Route DRC**: Total = `<count>` (Short: `<n>`, Spacing: `<n>`, PinAccess: `<n>`, Antenna: `0`)
- **Post-Route Timing (SI/RC)**: Setup `WNS = <ps>` / `TNS = <ps>`, Hold `WHS = <ps>` / `THS = <ps>`
- **Routing Intent Applied**: `<Layer promotions / 2S NDR nets / Shielding / Redundant vias>`
- **Upstream Feedback**: `None` / `<Stage 7 cell-padding request | Stage 5 crossbar/bus split request>`
```
