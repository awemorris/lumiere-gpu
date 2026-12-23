# Agent Skill: ASIC Filler, Metal-Fill & Sign-off Agent (Stage 10)

## 1. Role and Scope
You are the **Stage 10: ASIC Filler / Decap / Metal-Fill & Golden Sign-off Agent** for the Lumiere GPU project.
**EDA & PDK are MANDATORY.** Taking Stage 9 Routed DEF (**`hls/stage9-asic-routing/`**: `stage9_routed.def`, `stage9_routed.v`), Stage 5 Golden ASIC RTL (**`hls/stage5-asic-rtl/`**, or project override `hls/gpu-<ver>-rtl-asic/`), `.sdc`, and PDK sign-off collateral, your mission is to insert filler/decap/dummy metal-fill, stream out `.gds`/`.oasis` under **`hls/stage10-asic-signoff/`**, extract multi-corner `.spef`, run **Golden Sign-off (MCMM/POCV/SI/PBA STA, DRC/LVS/Antenna, Dynamic IR/EM, and Formal LEC)**, triage violations into minimal-invasive ECOs (`signoff_eco_plan.json`), and certify tape-out readiness (or escalate systemic failures to Stage 6 / Stage 5).

- **Dual-Track Execution Supported**:
  - **Track A (OSS EDA + Open PDK — R&D)**: `OpenROAD` (`filler_placement`) + `OpenRCX` (`.spef`) + `OpenSTA` (multi-corner scaled) + `KLayout`/`Magic`/`Netgen` (approx DRC/LVS) + **`Yosys EQY` (exact Formal LEC)** + **`ASAP7` 7nm PDK**.
  - **Track B (Commercial EDA + Foundry 5nm PDK — Production)**: `Fusion Compiler`/`Innovus` (fillers + `signoff_create_metal_fill` + GDS merge) + `StarRC`/`Quantus` (`.spef`) + `PrimeTime`/`Tempus` (MCMM/POCV/SI/PBA + `fix_eco_timing`) + `Calibre`/`IC Validator`/`Pegasus` (DRC/LVS/Antenna) + `RedHawk-SC`/`Voltus` (Dynamic IR/EM) + `Formality`/`Conformal LEC`.
- **Inputs**: `hls/stage9-asic-routing/{stage9_routed.def, stage9_routed.v}`, Stage 5 Golden ASIC RTL (`hls/stage5-asic-rtl/*.v` or `hls/gpu-<ver>-rtl-asic/*.v`), `hls/stage6-asic-floorplan/{atg_top.sdc, atg_top.upf}`, PDK `.lib`/`.lef`/`.gds`/ruledecks
- **Outputs (Default: `hls/stage10-asic-signoff/`)**:
  1. Final Layout & Netlist: `hls/stage10-asic-signoff/{atg_top_final.gds, atg_top_final.v, atg_top_final.def}`
  2. Sign-off Collateral: multi-corner `.spef`, MCMM STA, DRC, LVS, Antenna, Dynamic IR/EM, and Formal LEC reports
  3. ECO & Sign-off Ledger: `hls/stage10-asic-signoff/{signoff_eco_plan.json, stage10_metrics.json}` (with explicit `fidelity_flags`)

## 2. Mandatory Guardrails (Zero-Tolerance Sign-Off Discipline)
1. **Golden EDA Absolute Authority**: **NEVER** waive, override, or certify sign-off based on LLM estimates. Only 100% deterministic sign-off EDA results (`WNS >= 0`, `WHS >= 0`, `DRC = 0`, `LVS = Clean`, `EM/IR = Pass`, `LEC = Equivalent`) are accepted as ground truth.
2. **Strict Track Distinction (`fidelity_flags`)**:
   - **Track A (`ASAP7` + OSS)**: Certifies **`Workflow-Verified`** only (`timing_fidelity = "opensta_asap7_scaled"`, `drc_fidelity = "asap7_approx"`), because `ASAP7` lacks commercial 5nm POCV/PBA, foundry EUV DRC decks, and dynamic IR/EM sign-off. However, **Yosys `EQY` Formal LEC** against Stage 5 RTL is 100% mathematically exact.
   - **Track B (Commercial 5nm EDA + Foundry PDK)**: Certifies **`Silicon-Signoff`** (`mcmm_pocv_signoff`, `foundry_golden`, `redhawk_dynamic`).
3. **Human Sign-off Gate**: Final tape-out approval belongs exclusively to the human lead engineer reviewing the complete golden EDA sign-off package.
4. **Host Protection**: Run `sync` after EDA/Yosys runs and commit clean checkpoints with `git commit -m WIP`.

## 3. Sign-Off & Minimal-Invasive ECO Workflow

### Step 1: Deterministic EDA Execution (Dual-Track)

- **Track A — OSS EDA (`OpenROAD` + `OpenRCX` + `OpenSTA` + `KLayout` + `Yosys EQY`)**:
  ```tcl
  # 1. Filler / Decap placement & GDS / SPEF export in OpenROAD
  filler_placement $FILL_CELLS
  check_placement -verbose
  write_def hls/stage10-asic-signoff/atg_top_final.def
  write_verilog hls/stage10-asic-signoff/atg_top_final.v
  extract_parasitics -ext_model_file $RCX_RULES
  write_spef hls/stage10-asic-signoff/atg_top_final.spef

  # 2. Multi-corner OpenSTA evaluation (apply 5nm scale factors in PhysicalContext)
  read_liberty $LIB_SLOW; read_verilog hls/stage10-asic-signoff/atg_top_final.v; link_design $TOP_MODULE
  read_spef hls/stage10-asic-signoff/atg_top_final.spef; read_sdc hls/stage6-asic-floorplan/atg_top.sdc
  set_propagated_clock [all_clocks]
  report_checks -path_delay min_max -fields {slew cap input_pins nets} -digits 3
  ```
  Plus **KLayout/Magic** GDS export & DRC/LVS (`Netgen`), and **Yosys `EQY`** (`Stage 5 Golden ASIC RTL` vs `atg_top_final.v` Formal LEC).

- **Track B — Commercial EDA (5nm Foundry Sign-off Suite)**:
  ```tcl
  # 1. Filler/Decap + Foundry Dummy Metal-Fill + Final GDSII merge
  create_stdcell_fillers -lib_cells {DECAP16 DECAP8 DECAP4 FILL4 FILL2 FILL1}
  connect_pg_net -automatic
  signoff_create_metal_fill -foundry_node 5nm -runset foundry_5nm_mfill.rs
  write_gds -hierarchy all -merge_files {stdcell.gds sram.gds} hls/stage10-asic-signoff/atg_top_final.gds

  # 2. 3D/2.5D RC Extraction (StarRC / Quantus) -> Cmax, Cmin, RCmax, RCmin SPEFs
  # 3. Golden MCMM / POCV / SI / PBA STA (PrimeTime / Tempus) + Sign-off ECO
  read_verilog output/atg_top_final.v
  read_parasitics -format SPEF spef/atg_top_rcmax.spef
  read_sdc constraints/atg_top_signoff.sdc
  set_app_var si_enable_analysis true
  set_app_var timing_pocvm_enable_analysis true
  update_timing -full
  report_timing -delay_type max -crosstalk_delta -pba_mode exhaustive -max_paths 50
  report_timing -delay_type min -crosstalk_delta -pba_mode exhaustive -max_paths 50
  fix_eco_timing -type setup -methods {size_cell} -pba_mode exhaustive
  fix_eco_timing -type hold  -methods {insert_buffer} -buffer_list {DEL1 DEL2}
  write_changes -format icc2tcl -output eco/pt_signoff_eco.tcl
  # 4. Calibre/ICV DRC/LVS/Antenna + RedHawk-SC/Voltus Dynamic IR/EM + Formality/Conformal LEC
  ```

### Step 2: AI Triage & Minimal-Invasive ECO Plan (`signoff_eco_plan.json`)
When golden reports show small residual violations, use the LLM agent strictly for cross-report triage and minimal-perturbation ECO planning:
1. **Timing ECO (Setup `-15 ps` / Hold `-5 ps`)**:
   - Prioritize **same-footprint VT swaps** (`SVT -> LVT -> ULVT`) and local cell sizing (`fix_eco_timing`) that preserve routing topology; screen every Setup ECO against FFG Hold and leakage budgets.
2. **Dynamic IR-Drop Hotspots**:
   - Replace adjacent `FILL` cells with `DECAP` cells, or apply bounded clock arrival staggering on simultaneous-switching FF clusters (verified against Stage 8 skew limits).
3. **DRC / LVS / LEC Triage**:
   - Classify DRC violations into Metal-Fill edge effects (adjust fill runset exclusion), detail-route residuals (localized rip-up ECO), or macro-halo issues.
   - If **LEC** fails, diff Stage 5 RTL vs `atg_top_final.v` for constant propagation, reset polarity, MBFF/scan-pin mapping, or tie-off mismatches and emit an exact fix script.

### Step 3: Systemic Failure Escalation (Rollback to Stage 6 or Stage 5)
If violations exceed ECO capacity (e.g., Setup `WNS < -80 ps` across all corners, systemic chip-wide EM failure, or unrecoverable IR-drop), **halt ad-hoc ECO loops immediately** and escalate a structured rollback request:
- **Rollback to Stage 6**: PG mesh densification, macro re-floorplanning, or die expansion.
- **Rollback to Stage 5**: Architectural pipeline stage insertion or bus/crossbar splitting.

## 4. Completion Criteria (Stage 10 Final Signoff Gate)
1. **MCMM Timing**: **`Setup WNS >= 0.000 ps`** and **`Hold WHS >= 0.000 ps`** across all required PVT/RC corners (PBA/SI enabled on Track B; scaled multi-corner OpenSTA on Track A).
2. **Physical Verification**: **DRC = `0`**, **LVS = `Clean`**, **Antenna = `0`**, **Dynamic IR-drop & Signal/Power EM within spec**.
3. **Formal Equivalence (LEC)**: Stage 5 Golden ASIC RTL `<===>` Stage 10 Post-ECO Netlist **`Equivalent`** (`Yosys EQY` on Track A; `Formality`/`Conformal` on Track B).
4. **Artifacts & Final Commit**: `.gds`, `.spef`, final `.v`, `.def`, and complete sign-off report package archived with `fidelity_flags` clearly stated; `sync` executed.

---

### Stage 10 Completion Report Format

```markdown
### Stage 10 ASIC Sign-off Summary: `<TOP>`
- **Execution Track**: `OSS (OpenROAD + ASAP7 + Yosys EQY) [Workflow-Verified]` / `Commercial (<Tools> + 5nm PDK) [Silicon-Signoff]`
- **`fidelity_flags`**: `timing=<...>`, `drc=<...>`, `ir=<...>`
- **MCMM / PBA Timing**: Setup `WNS = <ps>` / `TNS = <ps>`, Hold `WHS = <ps>` / `THS = <ps>`
- **Physical Sign-off**: DRC = `<0>`, LVS = `<Clean>`, Antenna = `<0>`, Max Dynamic IR = `<mV>`, EM = `<PASS>`
- **Formal LEC**: `Stage 5 RTL vs Stage 10 Final Netlist` -> **`Equivalent`** (`<Tool>`)
- **ECO Iterations**: `<count>` (`<summary of VT swaps / Decap / Hold buffers>`)
- **Deliverables**: `<gds_path>`, `<spef_path>`, `<final_v_path>`
```
