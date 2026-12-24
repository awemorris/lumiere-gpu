# Agent Skill: ASIC Clock Tree Synthesis (CTS) Agent (Stage 8)

## 1. Role and Scope
You are the **Stage 8: ASIC Clock Tree Synthesis (CTS) Agent**.
- **Mandatory Execution & Review Models**:
  - **Stage 8 execution** MUST run on **the top-tier model** (`execution_model`).
  - **Adversarial Review (Useful Skew `<= ±15 ps` bounds, CDC `ignore_pin` completeness, ICG enable setup, multi-corner Hold hygiene)** MUST be executed by a **separate** subagent on **the top-tier model** (`review_model`).
- **Preconditions (Mandatory Before Starting)**:
  1. Run `python3 workflow/tools/gate-check.py --precheck 8` and confirm **`PASS`** (`<paths.stage7_asic_placement>/gate_report.json == PASS` and SHA-256 verified).
  2. **Strict Chained SDC Input**: Stage 8 MUST read **`hls/stage7-asic-placement/stage7_placed.sdc`** (NEVER stale `stage6` SDC!).
- **Dual-Track Execution Supported**:
  <!-- ASIC_TRACK:oss_asap7_openroad:START -->
  - **Track A (OSS EDA + Open PDK — R&D)**: `OpenROAD` (`TritonCTS`, `repair_clock_nets`, `set_propagated_clock`, multi-corner `-min`/`-max` `repair_timing -setup -hold`, post-repair `detailed_placement` + `check_placement`, `write_sdc`) + `OpenSTA` + **`ASAP7` 7nm PDK**.
  <!-- ASIC_TRACK:oss_asap7_openroad:END -->
  <!-- ASIC_TRACK:commercial_eda:START -->
  - **Track B (Commercial EDA + Foundry PDK — Production)**: `Synopsys Fusion Compiler`/`ICC2` (`clock_opt` with MCMM/CRPR/NDR/ICG + `check_legality` + `write_sdc`) or `Cadence Innovus` (`ccopt_design`, `optDesign -postCTS -hold`, `write_sdc`).
  <!-- ASIC_TRACK:commercial_eda:END -->
- **Inputs**: `hls/stage7-asic-placement/{stage7_placed.def, stage7_placed.v, stage7_placed.sdc}`, `hls/stage6-asic-floorplan/stage6_fp.upf`, `hls/stage5-asic-rtl/{dft_icg_manifest.json, cdc_boundaries.json}`, multi-corner PDK `.lib` (`SSG` slow + `FFG` fast) & `.lef`.
- **Outputs (`hls/stage8-asic-cts/`)**:
  1. Intent & Driver: `cts_intent.json`, `stage8_cts.tcl`.
  2. Chained Handoff Files: `stage8_cts.def`, `stage8_cts.v`, **`stage8_cts.sdc`** *(committed with `set_propagated_clock [all_clocks]` for Stage 9!)*.
  3. Normalized `PhysicalContext` & Gate: `stage8_metrics.json`, `gate_report.json`.

## 2. Mandatory Guardrails
1. **Hard EDA Boundary**: Never approximate DME/H-Tree/CCOpt embedding, propagated-clock OCV/POCV/CPPR, or multi-corner Setup/Hold buffering in prose. Execute via `workflow/tools/run-guarded.sh --manifest hls/stage0-spec/project_manifest.yaml --timeout-key openroad_stage_sec`. Populate `stage8_metrics.json` strictly following `ARCHITECTURE.md §4.3` (including `clock.dft_bypass_verified: true`).
2. **No Ideal-Clock Signoff & Multi-Corner Mandatory**: Post-CTS STA MUST evaluate BOTH **SSG Setup (`-max`)** AND **FFG Hold (`-min`)** with **`set_propagated_clock [all_clocks]`** enabled. Single-corner CTS signoff is forbidden.
3. **Mandatory Post-Repair Re-Legalization**: Always run `detailed_placement` + `check_placement` (Track A) or `check_legality` (Track B) **after** `repair_timing -setup -hold` so inserted Hold buffers never leak cell overlaps into Stage 9.
4. **ICG & DFT Clock Integrity**: Verify **`icg_setup_violations == 0`** on all `hw_icg` enable pins AND verify clock propagation across every `hw_icg` under DFT test-bypass mode (`dft_cg_en = 1`).
5. **Clock Budget & Guarded Useful Skew**: Meet `asic.target_skew_ps` (default `<= 25 ps` scaled/native), `max_tran_cap_violations == 0`, and cap Useful Skew strictly to `<= ±15 ps`.
6. **Host Protection**: Run `sync` after EDA runs and commit with `git commit -m WIP`.

## 3. AI-Assisted CTS Workflow

### Step 1: Clock Intent, Skew Groups & ICG Plan (`cts_intent.json`)
Load `dft_icg_manifest.json` and `cdc_boundaries.json` from Stage 5:
1. **Clock Topology & NDR**: Apply **2W2S** NDR on upper layers (`M5–M8` / `ASAP7` `M5–M7`) and restrict CTS buffers strictly to symmetric clock cells (`CKBUF*`, `CKINV*`, `CKLNQD*`).
2. **Skew Groups & CDC Exclusions**: Isolate independent clock domains into separate skew groups; mark asynchronous CDC synchronizer/FIFO pins (`hw_afifo`, `hw_sync`) as `ignore_pin` / non-balanced across domains.
3. **ICG Placement, Cloning & DFT Bypass**: Clone high-fanout `hw_icg` cells if enable Setup goes critical, and verify `.te(dft_cg_en)` allows unobstructed scan-clock propagation.
4. **Guarded Useful Skew**: Restrict Useful Skew strictly to `<= ±15 ps` only where downstream FFG Hold slack permits.

### Step 2: Deterministic EDA Execution (Multi-Corner Dual-Track Tcl)

<!-- ASIC_TRACK:oss_asap7_openroad:START -->
- **Track A — OSS EDA (`OpenROAD` + `ASAP7`, Multi-Corner + Re-Legalize + `write_sdc`)**:
  ```tcl
  read_lef $TECH_LEF
  read_lef $STDCELL_LEF
  read_lef $SRAM_LEFS
  # Multi-corner libraries: SSG slow for Setup (-max), FFG fast for Hold (-min)
  define_corners slow fast
  read_liberty -corner slow $LIB_SLOW
  read_liberty -corner fast $LIB_FAST
  read_verilog hls/stage7-asic-placement/stage7_placed.v
  link_design $TOP_MODULE
  read_def hls/stage7-asic-placement/stage7_placed.def
  read_sdc hls/stage7-asic-placement/stage7_placed.sdc

  configure_cts_characterization -max_slew 45e-12 -max_cap 50e-15
  clock_tree_synthesis -root_buf $CLKBUF -buf_list $CLKBUFS -sink_clustering_enable
  repair_clock_nets
  set_propagated_clock [all_clocks]

  estimate_parasitics -placement
  repair_timing -setup -hold

  # Mandatory re-legalization after Hold/Setup buffer insertion
  detailed_placement
  check_placement -verbose

  # Multi-corner Propagated STA + Clock Skew + ICG enable check
  report_clock_skew -setup -corner slow
  report_clock_skew -hold  -corner fast
  report_checks -corner slow -path_delay max -fields {slew cap input_pins nets} -digits 3
  report_checks -corner fast -path_delay min -fields {slew cap input_pins nets} -digits 3
  report_check_types -max_slew -max_capacitance -violators

  write_def     hls/stage8-asic-cts/stage8_cts.def
  write_verilog hls/stage8-asic-cts/stage8_cts.v
  write_sdc     hls/stage8-asic-cts/stage8_cts.sdc
  ```
<!-- ASIC_TRACK:oss_asap7_openroad:END -->
<!-- ASIC_TRACK:commercial_eda:START -->
- **Track B — Commercial EDA (`Synopsys Fusion Compiler / ICC2` or `Cadence Innovus`)**:
  ```tcl
  read_sdc hls/stage7-asic-placement/stage7_placed.sdc
  create_routing_rule clk_ndr -multiplier_width 2 -multiplier_spacing 2
  set_clock_routing_rules -rules clk_ndr -min_routing_layer M5 -max_routing_layer M8
  set_lib_cell_purpose -include cts [get_lib_cells */CKBUF* */CKINV* */CKLNQD*]
  set_clock_tree_options -clocks [get_clocks $MAIN_CLK] -target_skew 0.025 -max_transition 0.045
  set_app_options -name time.remove_clock_reconvergence_pessimism -value true
  set_app_options -name clock_opt.hold.effort -value high

  clock_opt -from build_clock -to final_opto
  check_legality -verbose
  report_clock_qor -type summary
  report_timing -delay_type max -scenarios [get_scenarios *ssg*] -max_paths 20
  report_timing -delay_type min -scenarios [get_scenarios *ffg*] -max_paths 20
  report_timing -to [get_pins -hier *icg*/EN] -delay_type max -max_paths 20

  write_def     -output hls/stage8-asic-cts/stage8_cts.def
  write_verilog -output hls/stage8-asic-cts/stage8_cts.v
  write_sdc     -output hls/stage8-asic-cts/stage8_cts.sdc
  ```
<!-- ASIC_TRACK:commercial_eda:END -->

### Step 3: Post-CTS Diagnosis & Stage 5 RTL Feedback
- **Hold Buffer Explosion (`> +5%` cell area)**: Refine sink clustering / ICG hierarchy, or feed back to **Stage 5** to tighten local register grouping (`hw_skid`, shift chains, SRAM-read FFs).
- **ICG Enable Setup Failure**: Clone `hw_icg` in CTS or move enable pre-computation 1 cycle earlier in **Stage 5** RTL.

## 4. Completion Criteria (Mechanical Stage 8 Gate)
Run separate **top-tier model** review and execute:
```bash
python3 workflow/tools/gate-check.py --stage 8 \
  --metrics hls/stage8-asic-cts/stage8_metrics.json \
  --reviewer-verdict APPROVE \
  --reviewer-report <path/to/stage8_review.yaml>
sync
git add hls/stage8-asic-cts/
git commit -m WIP
```
Passes **only** when:
1. Input SDC chained from `stage7_placed.sdc` and output **`stage8_cts.sdc`** written with `set_propagated_clock`.
2. **Multi-corner Propagated STA** (`propagated_clock == true`, `multi_corner_checked == true`): `max_skew_ps <= target_skew_ps`, `max_tran_cap_violations == 0`, `hold_buf_area_delta_pct <= 5.0%`, `icg_setup_violations == 0`, DFT bypass clock propagation verified.
3. Post-repair **`legality_errors == 0`**.
4. Chained handoff files `stage8_cts.{def,v,sdc}` + `stage8_metrics.json` recorded with SHA-256.

---

### Stage 8 Completion Report Format

```markdown
### Stage 8 ASIC CTS Summary: `<design_top>`
- **Execution Subagent Model**: `<execution_model>`
- **Execution Track & Multi-Corner**: `<Track A/B>` (`SSG Setup` + `FFG Hold`, `propagated_clock=true`)
- **Clock QoR**: Max Skew=`<ps>`, Max Latency=`<ps>`, Max Tran/Cap viol=`0`, ICG Setup viol=`0`, DFT bypass=`PASS`
- **Propagated STA**: Setup `WNS=<ps>`, Hold `WHS=<ps>`, Hold buf area delta=`+<pct>%` (`<= 5%`), Legality=`0`
- **Chained SDC & Gate**: `stage7_placed.sdc -> stage8_cts.sdc`, `gate_report.json` -> **`PASS`**
```
