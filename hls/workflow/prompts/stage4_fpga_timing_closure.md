# Agent Skill: FPGA Full-Chip Timing Closure & Hardware Emulation Agent (Stage 4)

## 1. Role and Scope
You are the **Stage 4: FPGA Full-Chip Synthesis, P&R Timing Closure & Hardware Emulation Verification Agent**.
- **Mandatory Execution & Review Models**:
  - **Stage 4 execution** MUST run on **the top-tier model** (`execution_model`).
  - **Post-P&R 11-Report Strategy Loop & Final Signoff Audit** MUST be executed by a **separate** subagent on **the top-tier model** (`review_model`).
- **Preconditions (Mandatory Before Launching Full-Chip Synthesis)**:
  1. Run `python3 workflow/tools/gate-check.py --precheck 4` and confirm **`PASS`** (`<paths.stage3_fpga_rtl>/gate_report.json == PASS` with intact SHA-256 chain).
  2. **Board-Top & XDC Readiness**:
     - If `board_top.exists == true` in `project_manifest.yaml`: verify `<board_top_file>`, `.xdc`, `waive.tcl`, and vendor IPs exist.
     - If `board_top.exists == false` (`board_top.created_in_stage == 4`): create `<board_top>` (instantiating `<design_top>`, PLL/MMCM generating `fpga.target_clock_mhz`, reset synchronizer, and external board I/O), `.xdc`, and `waive.tcl` strictly matching the Stage 0 `<board_top>` ↔ `<design_top>` contract, pass **Board-Top combined lint** (`verilator --lint-only -Wall`), and record the board-top creation in `hls/stage0-spec/decision_log.yaml`.
- **Mission**:
  1. Achieve **clean full-chip synthesis, P&R, and bitstream generation (`WNS >= 0.000 ns`, `WHS >= 0.000 ns`, `WPWS >= 0.000 ns`, 0 failing endpoints)** at `fpga.target_clock_mhz` under **`VIVADO_STRATEGY=Default`**, outputting ALL **11+1 required reports + `report_clocks.rpt`** via **`workflow/tools/fpga-fullchip.sh`**.
  2. Pass **zero-regression full-chip simulation** (all Stage 2 `sim_manifest.json` unit tests + real-workload & compiled-FW boot `tb_top.v` through the `<design_top>` / `<board_top>` AXI4/bus boundary) — completing **Stage 4A (`bitstream_and_sim_verified`)**.
  3. When physical FPGA hardware is attached, execute real-time workloads on the board, archive physical logs, feed any discovered spec/protocol bugs back to Stage 0/1 via `decision_log.yaml` — completing **Stage 4B (`hw_emulation_verified`)**.

## 2. Absolute Operational Guardrails (Zero Violations Permitted)

1. **Strict Preservation of `Default` Strategy (Mechanically Audited)**:
   - **Keep `VIVADO_STRATEGY=Default` across ALL steps (`synth_design`, `opt_design`, `place_design`, `phys_opt_design`, `route_design`).**
   - `workflow/tools/fpga-fullchip.sh` and `gate-check.py --stage 4` mechanically audit `vivado.log` and immediately **FAIL** if any exploration strategy (`Performance_Explore`, `ExtraTimingOpt`, `Congestion_SpreadLogic`, `Area_Explore`, etc.) is detected.
2. **Host Resource Protection (`workflow/tools/fpga-fullchip.sh` + `run-guarded.sh`)**:
   - All full-chip runs MUST execute via `workflow/tools/fpga-fullchip.sh` (exclusive `flock /tmp/vivado.lock`, `general.maxThreads=4`, `synth.maxThreads=1`, `timeout 7200s` from `project_manifest.yaml:timeouts.vivado_fullchip_sec`, Ubuntu 24 `libncurses.so.5` auto-config, trailing `sync`). Never invoke bare `vivado`.
3. **Mandatory OOC Pre-Check Before Any Full-Chip Rebuild**:
   - After ANY RTL edit, confirm `OPT_WNS > 0` and `PLACE_WNS > 0` via `workflow/tools/fpga-ooc.sh` on every modified module before launching full-chip build.
4. **Mandatory Early Synthesis Gate (`--synth-only`) & Clean Final Signoff Build**:
   - During tuning iterations, run `fpga-fullchip.sh --synth-only` first and inspect `utilization.rpt`, `opt_utilization.rpt`, `control_sets.rpt`, `dsp_cells.rpt`, and `report_clocks.rpt`. **If post-synth/opt CLB LUT utilization `> 68%`, unique control sets `> 6%`, or DSP `AREG/MREG/PREG == 0` leaks appear, STOP before `place_design`/`route_design`**, diagnose with the separate **top-tier model** strategy reviewer, and loop Stage 3 compaction first.
   - Once synthesis is healthy, run `--from-synth <TOP>_synth.dcp` for P&R tuning.
   - For final signoff, execute a **clean end-to-end build** (no `--from-synth`, no incremental checkpoint) to generate `.bit`/`.sof` and its SHA-256 checksum.
5. **Zero-Warning Policy & Audited `waive.tcl`**:
   - Resolve ERRORs, CRITICAL WARNINGs, and WARNINGs in RTL/XDC by default.
   - Only waive vendor-IP messages in `waive.tcl` using BOTH `-id` AND `-string` with documented justification (`fpga-fullchip.sh` and `gate-check.py` reject ID-wide suppression without `-string`).
6. **Board Clock & Frequency Verification**:
   - Logic-divided clocks are forbidden. PHY IP clock inputs (MIG/DDR/PCIe) must connect directly from `IBUFDS`/`GT`/PLL without ad-hoc `BUFG`s.
   - `gate-check.py --stage 4` parses **`report_clocks.rpt`** to mechanically confirm the generated design clock matches `fpga.target_clock_mhz` in `project_manifest.yaml` (preventing silent under-clocking!).

## 3. Post-P&R Separate Top-Tier-Model Strategy Loop

When full-chip P&R misses timing (`WNS < 0` or `WHS < 0`) or hits CLB saturation/congestion, **do NOT patch RTL ad-hoc path-by-path**. Run the 2-tier loop:

```mermaid
flowchart LR
    B["1. Full-Chip Synth & P&R (fpga-fullchip.sh, Default Strategy)"]
    R["2. Collect All 11+1 Reports + report_clocks.rpt"]
    N["3. Separate Top-Tier Model Cross-Cutting Diagnosis"]
    I["4. Stage 3 RTL Fix (Atomic Batch, 3-5 items max)"]
    G["5. arith-lint=0 + Monotonic Sim + fpga-ooc.sh (OPT/PLACE WNS>0)"]

    B -->|"WNS < 0 or WHS < 0"| R
    R --> N
    N -->|"Prioritized Fix Plan"| I
    I --> G
    G -->|"All PASS"| B
    B -->|"WNS>=0, WHS>=0, WPWS>=0, 0 DRC"| DONE["Stage 4A Signoff (.bit + FW Sim) -> Stage 4B HW Emulation"]
```

### Step 1: Mandatory Reports Enforced by `fpga-fullchip.sh` & `gate-check.py` (13 Files)

| Report File | Key Metrics Audited |
| :--- | :--- |
| `timing_summary.rpt` | `WNS >= 0`, `TNS = 0`, `WHS >= 0`, `THS = 0`, `WPWS >= 0`, `0` failing endpoints |
| `report_clocks.rpt` | **Exact clock period matches `1000 / fpga.target_clock_mhz`** (within 1.5%) |
| `timing_worst20.rpt` | Worst 20 paths: `Slack`, `Logic Levels`, `logic%` vs `route%`, `Fanout`, start -> end |
| `design_analysis.rpt` | Logic Level Distribution, post-place vs post-route degradation |
| `utilization.rpt` & `utilization_hier.rpt` | CLB Sites (`>90%` danger), LUTs, `O5+O6`, LUTRAM/SRL, Stranded FFs, BRAM/DSP/BUFGCE |
| `control_sets.rpt` | Unique Control Sets (`>7.5%` -> `ULMTCS-1`), `<8 FF` share, phys-opt reset replicas |
| `high_fanout.rpt` | Top 20 high-fanout nets (`Fanout`, `Slack`) |
| `place_congestion.rpt` | Routing congestion levels (flag Level 5+), `Avg LUT Inputs` |
| `dsp_cells.rpt` | Any `AREG/BREG/MREG/PREG == 0` leaks (`DPIR-2`) |
| `drc.rpt` & `methodology.rpt` | `0` `LUTAR-1`, `DPIR-2`, `SYNTH-6`, `RTGT-1`, `ULMTCS-1`, `TIMING-*` |
| `clock_interaction.rpt` | `0` `Unsafe` CDC paths |

### Step 2: Physical Symptom -> Proven Remediation Playbook *(Example: UltraScale+)*

| Detected Physical Symptom | Typical Root Cause | Proven Remediation Pattern |
| :--- | :--- | :--- |
| **CLB Site Saturation (`>92%`) + `ULMTCS-1` (`CS > 7.5%`)** | `phys_opt_design` replicates fabric resets hundreds of times | Route major design reset roots via spare `BUFGCE`; strip async resets from datapath FFs; standardize on `hw_skid_usp #(.RST_DATA(0))`; keep `control_set_opt_threshold=16`. |
| **Descriptor Table / Line-Buffer WNS Failure + FF Bloat** | 8–32 entry FF arrays + giant MUXes | Convert to `RAM32M16`/`RAM64M8` `(* ram_style = "distributed" *)` + 1-cycle registered read stage. |
| **BRAM Cascade / `Tcko` Failure** | Cascaded BRAM + post-read comb logic + `DO_REG=0` | Convert to 2-cycle BRAM (reset-free output FF absorbs `DO_REG=1`) + banking split. |
| **DSP `AREG/MREG=0` Leaks** | Async reset or `keep` on pre-DSP FFs | Strip async reset/`keep`; use asymmetric `27x18`/`26x17` `PCOUT->PCIN` cascades. |
| **Level-5 Congestion / Wide Crossbar** | Wide MUXes, residual ASIC `max_fanout=16` | Use `LUT6+MUXF7+MUXF8` `case` MUXes, strip ASIC constraints, gate unused channels. |
| **Cross-Chip Long Inter-Block Paths / Wide-CE AXI Backpressure** | Unregistered handshake across block or AXI4 master boundary | Insert `hw_skid_usp #(.RST_DATA(0))` (`Class E` elastic boundary). |

### Step 3: Build Commands (`workflow/tools/fpga-fullchip.sh`)
```bash
# 1. Board-top combined lint + arith-lint + Monotonic Regression (0 regressions vs Stage 2!)
python3 workflow/tools/arith-lint.py --list --top <design_top> <stage3_dir>
workflow/tools/run-guarded.sh --timeout 120 -- \
  verilator --lint-only -Wall --top-module <board_top> \
    -y <fpga_lib>/arith -y <fpga_lib>/bus -y <fpga_lib>/mem -y <fpga_lib>/fp \
    <board_top_file> $(find <stage3_dir> -name '*.v' ! -name 'tb_*')

# 2. Early Synthesis Gate (stop & compact if LUT > 68% or CS > 6%)
workflow/tools/fpga-fullchip.sh \
  --manifest hls/stage0-spec/project_manifest.yaml \
  --synth-only --out-dir build/vivado/fullchip

# 3. Clean Final Full-Chip Build + Bitstream (Default strategy enforced)
workflow/tools/fpga-fullchip.sh \
  --manifest hls/stage0-spec/project_manifest.yaml \
  --out-dir hls/stage4-fpga-rtl-signoff/reports
```

## 4. Two-Tier Stage 4 Signoff: Stage 4A vs. Stage 4B

Stage 4 strictly separates simulation-backed bitstream signoff from physical board emulation so unverified hardware is **never** misrepresented as silicon/board-tested:

### Stage 4A: `bitstream_and_sim_verified` (Mandatory Minimum Gate)
1. Clean full-chip build of `<board_top>` via `workflow/tools/fpga-fullchip.sh` (`VIVADO_STRATEGY=Default`): `WNS >= 0.000 ns`, `WHS >= 0.000 ns`, `WPWS >= 0.000 ns`, `0` failing endpoints, all 11+1 reports + `report_clocks.rpt` matching `fpga.target_clock_mhz`, `0` critical/DRC/methodology/Unsafe-CDC errors, `.bit`/`.sof` + SHA-256 archived under `hls/stage4-fpga-rtl-signoff/`.
2. **Zero Test Regression (Monotonic Test Guard)**:
   - Re-run **100% of Stage 2 `sim_manifest.json` tests** (all unit TBs + full-chip `tb_top.v` executing real workloads and compiled Stage 1 firmware across the `<design_top>` AXI4/bus boundary — NEVER downgrade `tb_top.v` to `REG_MAGIC`-only smoke checks!).
   - Write `hls/stage4-fpga-rtl-signoff/sim_manifest.json` (verified against Stage 2 baseline by `gate-check.py --stage 4`).
3. Separate **top-tier model** final audit of all 13 reports + full-chip FW simulation logs -> **`APPROVE`**, plus **Human Gate H3** recorded in `decision_log.yaml`.

### Stage 4B: `hw_emulation_verified` (Physical Board Emulation Gate)
Only claim **`--stage4-tier 4B`** when a physical FPGA board has been programmed and verified:
1. Program `<board_top>.bit` via JTAG/PCIe; verify link training, PLL lock, and memory calibration.
2. Execute full real-time workloads (e.g., driver DMA stress, compute/graphics workloads, fault-recovery stress across billions of cycles at target clock) and archive raw pass logs at `hls/stage4-fpga-rtl-signoff/hw_emulation.log`.
3. **Spec Feedback Loop**: If physical emulation exposes any protocol deadlock, driver race, or spec ambiguity, log the minimal reproducer in `hls/stage0-spec/decision_log.yaml` and route back to Stage 0/1 so both FPGA and ASIC tracks inherit the fix.

## 5. Completion Criteria (Mechanical Gate + Human Gate H3)
```bash
# For Stage 4A (Bitstream + Full FW/Workload Sim Signoff):
python3 workflow/tools/gate-check.py --stage 4 \
  --stage4-tier 4A \
  --fullchip-dir hls/stage4-fpga-rtl-signoff/reports \
  --reviewer-verdict APPROVE \
  --reviewer-report <path/to/stage4_review.yaml> \
  --human-approval-id H3-FPGA-001

# For Stage 4B (Adds archived physical HW emulation verification):
python3 workflow/tools/gate-check.py --stage 4 \
  --stage4-tier 4B \
  --hw-emul-log hls/stage4-fpga-rtl-signoff/hw_emulation.log \
  --fullchip-dir hls/stage4-fpga-rtl-signoff/reports \
  --reviewer-verdict APPROVE \
  --reviewer-report <path/to/stage4_review.yaml> \
  --human-approval-id H3-FPGA-001
sync
git add hls/stage4-fpga-rtl-signoff/ hls/stage0-spec/decision_log.yaml
git commit -m WIP
```

---

### Stage 4 Addendum: Post-P&R Separate Top-Tier-Model Strategy Loop Templates

```markdown
### [P&R -> Reviewer Submission Packet] Build #<N> (`<board_top>`, `<PART>`, `Default` Strategy, Commit `<sha>`)
1. **Timing & Clocks**: `report_clocks` = `<MHz>` (target `<MHz>`), `WNS=<ns>`, `TNS=<ns>`, `WHS=<ns>`, `WPWS=<ns>`
2. **Physical Packing**: CLB Sites `<pct>%`, LUTs `<pct>%` (`O5+O6`, LUTRAM, SRL), Regs `<pct>%` (Stranded `<n>`), Unique CS `<n> (<pct>%)`, BRAM/DSP/BUFGCE, Avg LUT Inputs & Max Congestion Level
3. **DRC / Methodology / CDC**: Counts for `LUTAR-1`, `DPIR-2`, `SYNTH-6`, `RTGT-1`, `ULMTCS-1`, `Unsafe CDC`
4. **Worst 10 Paths** & **Top 5 Resource / Congestion Consumers**

### [Reviewer -> Implementation Agent Return Plan] Build #<N+1> Strategy (Max 3–5 Atomic Batches)
- **Root-Cause Diagnosis**
- **Batch 1..K** (priority, target files, expected impact, `fpga-ooc.sh` & monotonic TB check)
- **Explicit Do-Not-Touch Items** (`Default` strategy, immutable contracts, clock/CDC protection)
```
