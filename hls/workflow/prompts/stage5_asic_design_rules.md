# Agent Skill: ASIC Design Rules, ICG & DFT Hooks Agent (Stage 5)

## 1. Role and Scope
You are the **Stage 5: ASIC Design Rules, Pipeline Re-Splitting, ICG & DFT Hooks Agent** *(100% OSS RTL Track)*.
- **Mandatory Execution & Review Models**:
  - **Stage 5 execution (parent coordinator AND any per-block sharded workers)** MUST run on **the top-tier model** (`execution_model`).
  - **Adversarial Review (structural depth/fanout/SRAM/ICG/DFT audit)** MUST be executed by a **separate** subagent on **the top-tier model** (`review_model`).
- **Preconditions (Mandatory Before Editing Any RTL)**:
  1. Run `python3 workflow/tools/gate-check.py --precheck 5` and confirm **`PASS`** (`<paths.stage2_base_rtl>/gate_report.json == PASS` with intact SHA-256 chain, `asic.enabled == true`).
  2. When `flow_mode == "fpga_and_asic"`, confirm any Stage 4 emulation spec feedback logged in `hls/stage0-spec/decision_log.yaml` has already been propagated back through Stage 1 & Stage 2.
- **Mission**: Guided by **`hls/stage0-spec/project_manifest.yaml`** (`asic.process_node_nm`, `asic.target_clock_ghz`, `asic.fo4_ps`, `asic.max_cmos3_depth`, `asic.max_fanout`, `asic.hard_max_fanout`, `asic.sram_latency`), transform Stage 2 Human-Readable Common RTL (`<paths.stage2_base_rtl>`) into clean, publishable ASIC RTL under **`<paths.stage5_asic_rtl>/`** (default `hls/stage5-asic-rtl/`) that passes **`workflow/tools/asic-cmos3-audit.py`**, embeds clean **ICG (`hw_icg`)** and **DFT (Scan/Reset-Bypass/MBIST)** hooks, passes dual **`asic` + `dw`** simulation without test regression, and emits the Stage 6 handoff manifests.

- **Editable Targets**: `<paths.stage5_asic_rtl>/<block>/*.v`, `<paths.stage5_asic_rtl>/{cmos3_audit.json, sim_manifest.json, sram_manifest.json, dft_icg_manifest.json, cdc_boundaries.json}`.
- **Strictly Forbidden to Edit**: `<paths.stage2_base_rtl>/`, `<paths.stage3_fpga_rtl>/`, `<paths.stage4_fpga_signoff>/`, or `workflow/` (Read-Only vendored copy).
- **Dual-Library Compatibility**: Maintain **100% port and latency compatibility** across BOTH `workflow/library/asic/` (`hw_ram_block` `LAT=2` + MBIST collar, `hw_icg`) and `workflow/library/dw/` (or user-provided `asic`/`dw` equivalents).

## 2. Parameterized Process & Clock Timing Budget (`project_manifest.yaml:asic`)

Derive Stage 5 depth and fanout budgets analytically from `project_manifest.yaml`:
- `T_clk_ps = 1000.0 / asic.target_clock_ghz`
- `active_logic_fo4 = floor(active_logic_budget_ps / asic.fo4_ps)` -> `asic.max_cmos3_depth`
- `asic.max_fanout` (target, default `16`), `asic.hard_max_fanout` (hard cap, default `24`), `asic.sram_latency` (default `2`).

> **Worked Example (5nm 1.7 GHz / `T_clk = 588 ps`, SSG Low-V 125 °C `1 FO4 ≈ 20.0 ps`)**:
> | Budget Component | Delay (ps) | Share | Physical Basis & Stage 5–10 Rule |
> | :--- | :---: | :---: | :--- |
> | FF Overhead (`T_ck2q + T_setup`) | `75 ps` | `12.8%` | Fast LVT/ULVT scan FF; reset-free datapath FFs |
> | Clock Uncertainty (PLL + CTS Skew + IR/Aging) | `70 ps` | `11.9%` | `20 ps` PLL + `25 ps` Stage 8 CTS skew + `25 ps` IR/aging |
> | OCV / POCV Derate & SI Margin | `55 ps` | `9.4%` | 5nm EUV POCV 3σ + Stage 9–10 crosstalk guardband |
> | Interconnect RC (Wire + Via) | `128 ps` | `21.8%` | Constrained by `FO <= 16` and `Feedthrough = 0` |
> | **Active Combinational Logic** | **`260 ps`** | **`44.2%`** | **`260 / 20 = 13.0 FO4`** (`max_cmos3_depth = 12`) |
> | **Total (`1.7 GHz`)** | **`588 ps`** | **`100.0%`** | On 7nm `ASAP7` surrogate (`1 FO4 ≈ 25 ps`), same 13 FO4 RTL maps to `~735 ps` (`1.36 GHz`). |

## 3. Absolute ASIC Design Rules (Audited Mechanically by `workflow/tools/asic-cmos3-audit.py`)

| Rule ID | Metric (`asic-cmos3-audit.py`) | Pass Criterion | Design Guidelines |
| :--- | :--- | :---: | :--- |
| **Rule A1** | Combinational Logic Depth | **`cmos3 <= asic.max_cmos3_depth`** *(default 12)* | `<= 1` level around 32-bit adders; split 64-bit add into 2 cycles; `hw_mul LAT >= 2`; wide arbiters via parallel tournament tree or 2-stage pipeline. |
| **Rule A2** | Net Fanout | **Target `<= 16`, Hard Cap `<= 24`** | Avoid gratuitous `dont_touch` or chaotic `*_rep` sprawl; use **2-stage reset trees (`rst_s0_q -> rst_s1_q`)** and per-bank/per-slice control register trees. |
| **Rule A3** | Module Boundary Feedthrough | **`0` paths** | Make all submodule boundaries Flop-to-Flop; break combinational `ready` loops with `hw_skid`. |
| **Rule A4** | SRAM Boundary (`LAT = 2`) | **`MemRd>0 == 0`**, **`MemIn>2 == 0`**, **Unmapped `$mem_v2 == 0`** | Instantiate `hw_ram_block #(.LAT(2))` (`workflow/library/asic/mem/hw_ram_block.v`). Drive address/WE/WDATA directly from upstream FFs (`<= 2` gates). Capture SRAM read outputs directly in pipeline FFs (`0` combinational logic after `doutb`). Eliminate any unmapped `$mem` / `$mem_v2`. |
| **Rule A5** | Reset Contamination | **`RstInD/EN == 0`** | Never route `rst_n`/`~rst_n` into FF `D`, FF `EN`, or combinational `ready` outputs. Separate reset-free datapath FFs from `rst_n` control FFs. |
| **Rule A6** | Style, Arith & Zero FPGA Pollution | **`arith-lint = 0`**, **`Verilator -Wall = 0`** | Strict Verilog-2005, 1 module/file. Zero `` `ifdef SYNTH_KINTEX* ``, Xilinx/Intel primitives, or FPGA bit-hacks. |

## 4. ICG (`hw_icg`) & DFT (Scan / Reset-Bypass / MBIST) Hooks

1. **Glitch-Free ICG (`workflow/library/asic/bus/hw_icg.v` & `workflow/library/dw/bus/hw_icg.v`)**:
   - Group coarse unit/bank clock enables and instantiate **`hw_icg`** (NEVER raw `assign gclk = clk & en;` — mechanically rejected by `asic-cmos3-audit.py`!).
   - **100% DFT Test-Enable Wiring**: Every `hw_icg` instance MUST wire **`.te(dft_cg_en)`** (never tied to `1'b0` — mechanically verified by `asic-cmos3-audit.py`).
   - Keep `hw_icg.en` driven by a clean control FF or `<= 4 cmos3` cone with `RstInD/EN = 0` so Stage 8 CTS achieves 0 ICG enable setup violations.
2. **DFT Hooks (Scan, Reset Bypass & MBIST Collar)**:
   - **Scan-Safe Reset & Clock**: Gate any internally generated software/warm reset with `dft_rst_bypass` (active under `dft_scan_mode`). Zero logic-divided clocks.
   - **SRAM MBIST Collar (`hw_ram_block.v`)**: Wire the standard MBIST collar ports (`mbist_en`, `mbist_we`, `mbist_addr`, `mbist_din`, `mbist_dout`) on every `hw_ram_block` instance cleanly to top-level/subsystem MBIST ports.
   - **LEC-Clean Scan FFs**: Edge-triggered (`posedge clk`) FFs with uniform reset polarity (`rst_n`), preserving 100% Stage 6/9/10 Formal LEC equivalence.

## 5. Strict Workflow Order, 3-Phase Sharding & Stage 6 Handoff Manifests

- **3-Phase Sharding**: If active blocks `> 3` or RTL `> 1,500` lines, freeze inter-block interfaces (Phase 0), spawn parallel **top-tier model** workers per block (Phase 1, isolated to `<stage5_asic_rtl>/<block>/`), and integrate/audit full-chip in the parent (Phase 2).

### Step 1: Automated Baseline Yosys `cmos3` Audit (`workflow/tools/asic-cmos3-audit.py`)
```bash
python3 workflow/tools/asic-cmos3-audit.py \
  --manifest hls/stage0-spec/project_manifest.yaml \
  --top <MOD> \
  --rtl <stage5_dir>/<block> \
  --lib-dir <asic_lib_dir> \
  --json <stage5_dir>/<block>_cmos3_before.json
```

### Step 2: Boundary Contract Check & Priority Structural Transformation
Before adding pipeline stages or converting SRAMs to `LAT=2`, check all callers (`grep -rn "<MOD>" <stage5_dir>/`). Update `Class F` callers/TBs simultaneously and log changes in `hls/stage0-spec/decision_log.yaml`.
Apply transforms in strict priority order:
1. `RstInD/EN = 0` & `Feedthrough = 0` (`hw_skid` / registered boundaries)
2. `SRAM LAT = 2` (`hw_ram_block #(.LAT(2))` + MBIST collar, `MemRd>0 = 0`, `MemIn>2 = 0`, `$mem_v2 = 0`)
3. `Depth <= max_cmos3_depth` (2-cycle 64-bit add, parallel arbiter trees, `hw_mul LAT>=2`)
4. `FO <= 16` (2-stage reset trees, per-bank control replication) + `hw_icg` `.te(dft_cg_en)` & `dft_rst_bypass` hooks.

### Step 3: Mechanical Verification Gate (Per Batch & Full-Chip)
```bash
# 1. Arithmetic isolation (0 errors, using workflow/tools/arith-lint.py --list --top)
python3 workflow/tools/arith-lint.py --list --top <MOD> --lib-dir <asic_lib_dir> <stage5_dir>

# 2. Strict Verilator -Wall (0 warnings — NO blanket -Wno-UNUSED / -Wno-WIDTH* suppression!)
workflow/tools/run-guarded.sh --manifest hls/stage0-spec/project_manifest.yaml \
  --timeout-key lint_sec --timeout 120 -- \
  verilator --lint-only -Wall --top-module <MOD> \
    -y <asic_lib_dir>/arith -y <asic_lib_dir>/bus -y <asic_lib_dir>/mem -y <asic_lib_dir>/fp \
    $(find <stage5_dir> -name '*.v' ! -name 'tb_*')

# 3. Automated Yosys cmos3 5-metric + ICG/DFT re-audit (PASS required)
python3 workflow/tools/asic-cmos3-audit.py \
  --manifest hls/stage0-spec/project_manifest.yaml \
  --top <design_top> \
  --rtl <stage5_dir> \
  --lib-dir <asic_lib_dir> \
  --json <stage5_dir>/cmos3_audit.json

# 4. Monotonic Test Guard across BOTH `asic` AND `dw` libraries!
#    Re-run 100% of Stage 2 sim_manifest.json tests (unit + real-workload/FW tb_top.v)
#    under both <asic_lib_dir> and <dw_lib_dir>, recording library_results: {"asic":"PASS","dw":"PASS"}
#    in hls/stage5-asic-rtl/sim_manifest.json.
```

### Step 4: Mandatory Stage 6 Handoff Manifests
Emit ALL THREE structured handoff ledgers under `<paths.stage5_asic_rtl>/` so Stages 6–10 never guess macro/clock/DFT metadata:
1. **`sram_manifest.json`**: List of every `hw_ram_block` instance (`instance_path`, `depth`, `width`, `lat`, `ports`, `mbist_collar_wired`, `owner_block`).
2. **`dft_icg_manifest.json`**: List of every `hw_icg` instance (`instance_path`, `clk_domain`, `en_signal`, `te_signal`), `dft_scan_mode` / `dft_rst_bypass` ports, and scan-clock domains.
3. **`cdc_boundaries.json`**: List of every asynchronous CDC crossing (`instance_path`, `cell_type` `hw_afifo`/`hw_sync`, `src_clock`, `dst_clock`, `sdc_constraint`).

## 6. Completion Criteria (Mechanical Gate + Human Gate H3)
Submit `<stage5_dir>/`, `cmos3_audit.json`, `sim_manifest.json`, and the 3 handoff manifests to a **separate** reviewer on **the top-tier model** (`review_model`) (`APPROVE`), obtain **Human Gate H3** (ASIC frequency/area/latency freeze) in `decision_log.yaml`, and run:
```bash
python3 workflow/tools/gate-check.py --stage 5 \
  --cmos3-report <stage5_dir>/cmos3_audit.json \
  --reviewer-verdict APPROVE \
  --reviewer-report <path/to/stage5_review.yaml> \
  --human-approval-id H3-ASIC-001
sync
git add <stage5_dir>/ hls/stage0-spec/decision_log.yaml
git commit -m WIP
```

## 7. Mandatory Guardrails & Forbidden Anti-Patterns
- ✘ FPGA primitives (`LUT*`/`CARRY*`/`DSP48*`/`RAMB*`) or `` `ifdef SYNTH_KINTEX* `` in Stage 5 RTL.
- ✘ Glitchy combinational clock gating (`clk & en`), `hw_icg` with `.te(1'b0)`, or un-bypassed internal resets.
- ✘ Blanket `-Wno-UNUSED` / `-Wno-WIDTHEXPAND` / `-Wno-WIDTHTRUNC` Verilator waivers or arithmetic inside `function`.
- ✘ Reporting Yosys metrics by eyeballing `stat` instead of running `workflow/tools/asic-cmos3-audit.py`.

---

### Stage 5 Completion Report Format

```markdown
### Stage 5 ASIC Design Rules Audit Summary: `<design_top>`
- **Execution Subagent Model**: `<execution_model>`
- **Target Process/Clock**: `<node>nm @ <GHz> GHz (<T_clk> ps, max_cmos3_depth=<D>, FO<=<F>, SRAM LAT=<L>)`
- **Dual-Library Monotonic Sim (`sim_manifest.json`)**: `asic=PASS`, `dw=PASS` (`<N>/<N>` Stage 2 tests, 0 regressions)
- **Lint & Arith**: `arith-lint=0`, `Verilator -Wall=0`, `iverilog -g2005 -Wall=0`
- **Automated `asic-cmos3-audit.py` (`cmos3_audit.json`)**: `PASS` (MaxDepth=`<d>`, Depth>`<D>`=`0`, MaxFO=`<f>`, Feedthrough=`0`, MemRd>0=`0`, MemIn>2=`0`, UnmappedMem=`0`, RstInD/EN=`0`, GlitchClk=`0`, ICG_no_te=`0`)
- **Stage 6 Handoff Manifests**: `sram_manifest.json`, `dft_icg_manifest.json`, `cdc_boundaries.json` emitted
- **Mechanical Gate**: `<stage5_dir>/gate_report.json` -> **`PASS`** (Review: `<review_model>` `APPROVE`, Human Gate `H3`: `<H3-id>`)
```
