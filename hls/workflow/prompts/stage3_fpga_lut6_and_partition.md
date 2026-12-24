# Agent Skill: Target-FPGA Architecture Optimization & Multi-FPGA Partitioning Agent (Stage 3)

## 1. Role and Scope
You are the **Stage 3: Target-FPGA Architecture Optimization, Pipeline Re-Split & Multi-FPGA Partitioning Agent**.
- **Mandatory Execution & Review Models**:
  - **Stage 3 execution (parent coordinator AND any per-block sharded OOC workers)** MUST run on **the top-tier model** (`execution_model`).
  - **Adversarial Review** MUST be executed by a **separate** subagent on **the top-tier model** (`review_model`).
- **Preconditions (Mandatory Before Editing Any RTL)**:
  1. Run `python3 workflow/tools/gate-check.py --precheck 3` and confirm **`PASS`** (`<paths.stage2_base_rtl>/gate_report.json == PASS` with intact SHA-256 chain, `fpga.enabled == true`).
  2. Verify target FPGA toolchain availability (e.g., `vivado` in `PATH`; on Ubuntu 24 hosts `workflow/tools/fpga-ooc.sh` automatically prepends `$XILINX_VIVADO/lib/lnx64.o/Ubuntu/24` to `LD_LIBRARY_PATH` for `libncurses.so.5`).
- **Mission**: Driven by **`hls/stage0-spec/project_manifest.yaml`** (`fpga.family`, `fpga.part`, `fpga.target_clock_mhz`, `fpga.mode`, `fpga.multi_fpga_topology`) and taking Stage 2 Human-Readable Common RTL (`<paths.stage2_base_rtl>`) as immutable input:
  1. **Single-FPGA Optimization**: Optimize RTL for the target FPGA's native primitives (LUT/ALM, carry chains, DSPs, distributed RAM/MLAB, embedded BRAM/M20K, HyperFlex) to pass **target-clock OOC timing (`OPT_WNS > 0.000` and `PLACE_WNS > 0.000`)** on **every active block** while compacting LUTs, FFs, and Control Sets.
  2. **Multi-FPGA Partitioning** *(when `fpga.mode == "multi_fpga"`)*: Partition designs strictly at `Class E` (`valid/ready`) boundaries, emit **`partition_plan.json`**, generate TDM/SerDes bridges, and pass bit-exact `tb_multi_fpga.v` co-simulation.

- **OOC Configuration Policy (Aligned With Stage 4)**:
  - Run Stage 3 OOC on every active block using the project's full enabled feature set from `project_manifest.yaml:configs` (or an explicit all-features superset if Stage 4 targets multiple FPGA SKUs — record any OOC config override in `hls/stage0-spec/decision_log.yaml`).
- **Editable Targets**: `<paths.stage3_fpga_rtl>/<block>/*.v` (default `hls/stage3-fpga-rtl/`), target FPGA library overrides (if `library_mode == auto_generate`), multi-FPGA partition wrappers/bridges, and `hls/stage3-fpga-rtl/{ooc_log.md, sim_manifest.json, partition_plan.json}`.
- **Strictly Forbidden to Edit**: `<paths.stage2_base_rtl>/`, `<paths.stage5_asic_rtl>/`, `workflow/` (Read-Only vendored copy), or CDC primitives (`hw_afifo`, `hw_sync`).

## 2. Target-FPGA Architecture Dispatch (`project_manifest.yaml`)

Apply the rules matching `fpga.family` in `project_manifest.yaml`:

| Target Family (`fpga.family`) | Combinational / Carry Primitive | DSP / MAC Primitive | Distributed & Block Memory | Key Optimization & Reset Discipline |
| :--- | :--- | :--- | :--- | :--- |
| **`xilinx_ultrascale_plus`** | `LUT6` (`O5+O6`), `MUXF7`/`MUXF8` (16:1 MUX), `CARRY8` | `DSP48E2` (`27x18` signed / `26x17` unsigned `PCOUT->PCIN`) | SLICEM `RAM32M16` / `RAM64M8` / `SRL16E`, `RAMB18E2`/`RAMB36E2` (`DO_REG=1`; avoid `URAM288` for async-reset/init RAM) | Strip ASIC `DONT_TOUCH`/`max_fanout=16`/`en_post_*`; reset-free DSP & BRAM output FFs; **`hw_skid_usp #(.RST_DATA(0))`** (`workflow/library/fpga/ultrascale_plus/bus/hw_skid_usp.v`); `BUFGCE` reset root |
| **`xilinx_7series`** | `LUT6` (`O5+O6`), `MUXF7`/`MUXF8`, `CARRY4` | `DSP48E1` (`25x18` signed `PCOUT->PCIN`) | SLICEM `RAM32M` / `RAM64M` / `SRL16E`, `RAMB18E1`/`RAMB36E1` (`DO_REG=1`) | Zero-async-reset DSP/BRAM rule; split wider `CARRY4` chains earlier (~5–6 LUT levels) |
| **`intel_stratix10` / `intel_agilex`** *(HyperFlex)* | `ALM` (fracturable 6-LUT + 2-bit dedicated adder) | `Variable Precision DSP` (`18x19` / `27x27`) | `MLAB` (distributed), `M20K` (registered outputs) | **HyperFlex**: reset-free datapath/pipeline FFs (`Hyper-Retiming` requires reset-free FFs); balance `ALM` arithmetic vs `DSP` |
| **`intel_arria10` / `intel_cyclone`** | `ALM` (fracturable 6-LUT + 2-bit adder) | `Variable Precision DSP` (`18x19` / `27x27`) | `MLAB`, `M20K` / `M10K` (registered outputs) | Reset-free DSP/M20K output registers; minimize global reset fanout |
| **`generic_fpga`** | Native LUT + Carry inference via Verilog-2005 `case` & `hw_add`/`hw_sub` | `hw_mul` (`LAT>=2`) with reset-free input/output FFs | Reset-free array + `ram_style` / `ramstyle` hints | Zero ASIC `DONT_TOUCH`/`max_fanout=16`; separate control (`rst_n`) from reset-free datapath FFs |

<!-- FPGA_FAMILY:xilinx_ultrascale_plus:START -->
## 3. UltraScale+ Physical Design Principles (`xilinx_ultrascale_plus`)

1. **Complete Removal of ASIC Over-Constraints & Optimization Blockers**:
   - Strip `DONT_TOUCH`, `keep`, `equivalent_register_removal = "no"`, `keep_hierarchy = "yes"`, `max_fanout = 16`, and `shreg_extract = "no"` (NEVER strip legitimate `ASYNC_REG = "TRUE"`, `ram_style`, or `use_dsp`).
   - Remove manual `LUT*` buffer trees, replicated register arrays (`*_rep`, `*_sl`), `en_post_*` pseudo-enable barriers, and dead `` `ifdef SYNTH_ASIC `` branches.
2. **Maximize LUT6 / `MUXF7` / `MUXF8` / `CARRY8` Packing**:
   - Raise `Avg LUT Inputs` (target `>= 4.5`) and `O5+O6` pairing by converting AND-OR expanded `one_hot_sel` trees into clean `case` statements (16:1 MUX -> `4 LUT6 + 2 MUXF7 + 1 MUXF8` = 1 CLB).
   - Use unified `workflow/library/fpga/ultrascale_plus/arith/hw_add.v` / `hw_sub.v` (`CARRY8`).
   - *Example (measured on one UltraScale+ design; your numbers will differ)*: Converting `one_hot_sel` to `case` and removing datapath reset cut LUTs by 46.5% (`357 -> 191`) and improved `PLACE_WNS` from `+0.194 ns` to `+0.479 ns`; promoting XLS `hw_mul(LAT=0)` to `hw_mul(LAT=2)` (`DSP48E2` `MREG+PREG`) cut 25 levels (`-4.269 ns`) down to `<= 5–6` LUT levels.
3. **Maximize `DSP48E2` Utilization & Eliminate `DPIR-2`**:
   - Consolidate multipliers/MACs into `hw_mul.v` / `hw_dot.v` (`27x18` signed / `26x17` unsigned).
   - **Never put asynchronous resets** on DSP input/multiply/output registers (`AREG/BREG/MREG/PREG` — causes `DPIR-2`).
4. **Aggressively Use SLICEM (`RAM32M16` / `RAM64M8` / `SRL16E`) & `RAMB18E2` (`DO_REG=1`)**:
   - Convert 8–64 entry descriptor tables, queues, and line buffers from FF arrays into unified reset-free `(* ram_style = "distributed" *)` arrays (never slice into 4-bit chunks -> `RTGT-1`).
   - Move 256–512 entry constant ROMs into `RAMB18E2` (`DO_REG=1`). Strip async resets & `shreg_extract="no"` from delay lines so they map to `SRL16E`/`SRLC32E`.
   - Do **not** map async-reset or `$readmemh`-initialized RAMs to `URAM288`.
5. **Control Set Reduction & Zero `LUTAR-1` / `SYNTH-6`**:
   - Separate reset-free datapath FFs from `rst_n` control FFs. Standardize skid buffers on **`hw_skid_usp #(.RST_DATA(0))`** (`workflow/library/fpga/ultrascale_plus/bus/hw_skid_usp.v`).
   - Never feed combinational logic (`rst_n && !flush`) into an async reset `negedge` sensitivity list (`LUTAR-1` forbidden).
   - Remove async resets from BRAM read output FFs to absorb `DO_REG=1` (eliminates `SYNTH-6`).
6. **Pipeline Stage Merging & Pinpoint Re-Splitting**:
   - **Merge** when `PLACE_WNS >= +0.600 ns` and `WORST_LEVELS <= 4` (target `<= 5–6` LUT6 levels post-merge).
   - **Re-split** when `OPT_WNS <= 0` or `PLACE_WNS <= 0`: insert reset-free FF midpoint if `logic% > 50%` & `WORST_LEVELS >= 7`; pinpoint 2-way replicate if `route% > 55%` & `Fanout > 64`; make BRAM/DSP output FF reset-free for `DO_REG=1`/`PREG=1`.
   - **400 MHz XLS-to-FPGA Lesson**: Wide 512-bit barrel shifters, multi-adder chains, regfile+ALU, and wide-CE skid enables frequently exceed 2.5 ns under `--pipeline_stages=2`; insert `Class E` splits or `hw_skid_usp #(.RST_DATA(0))` cleanly.
   - **`Class F` Contract Discipline**: Before changing any `Class F` fixed-latency module, `grep -rn "<MOD>" <stage3_dir>/`, update ALL callers and TBs simultaneously, and record the latency change in `hls/stage0-spec/decision_log.yaml`.
7. **Upfront First-Pass Checklist (Before Any Full-Chip Build)**:
   - Route high-fanout design reset roots via spare `BUFGCE` (`CE=1`) — **CRITICAL: NEVER insert a `BUFG` in front of DDR/MIG or PCIe PHY IP reference clocks (connect directly from `IBUFDS`/`GT` per vendor reference)**.
   - Convert 8–32 entry wide FF tables to `RAM32M16`/`RAMB18E2` upfront; unify skids on `hw_skid_usp #(.RST_DATA(0))`; use 2-cycle `DO_REG=1` BRAM + banking for large memories; default `synth_design -control_set_opt_threshold 16` under `Default` strategy.
<!-- FPGA_FAMILY:xilinx_ultrascale_plus:END -->

<!-- MULTI_FPGA:START -->
## 4. Multi-FPGA Partitioning (`fpga.mode == "multi_fpga"`)

1. **Absolute Cut-Boundary Rule (`Class E` Elastic Boundaries Only)**:
   - **Never** cut combinational nets or `Class F` fixed-latency paths across FPGAs. Cut exclusively on `Class E` (`valid/ready`) NoC/`hw_skid` boundaries.
2. **Mandatory `hls/stage3-fpga-rtl/partition_plan.json` Schema**:
   Verify every FPGA's LUT/FF/BRAM/DSP capacity, I/O pin budget, GTY lane budget, link bandwidth, and latency budget before generating bridge RTL:
   ```json
   {
     "schema_version": "1.0",
     "board_count": 2,
     "fpgas": [
       {"id": "fpga0", "part": "<part>", "blocks": ["..."], "est_lut_pct": 62.0, "est_bram_pct": 55.0, "io_pins_used": 120, "io_pins_max": 200, "gty_lanes_used": 4, "gty_lanes_max": 8}
     ],
     "cuts": [
       {"channel": "<ch_name>", "src_fpga": "fpga0", "dst_fpga": "fpga1", "interface_class": "Class E", "width_bits": 620, "bridge_type": "gty_serial", "est_bw_gbps": 24.0, "link_bw_gbps": 40.0, "added_latency_cycles": 12}
     ],
     "co_sim_pass": true
   }
   ```
3. **Inter-FPGA Bridges**: Wrap cut `Class E` channels with **LVDS Parallel TDM Bridges** (4:1 / 8:1 -> `hw_skid_usp`) for low-latency control or **GTY/GTH Serial Packet Bridges** (credit-controlled virtual channels over `hw_fifo`) for bulk NoC traffic.
4. **Multi-FPGA Co-Simulation Gate**: Assemble `fpga0_top.v` + `fpga1_top.v` + link delay model into `tb_multi_fpga.v` (with `MAX_CYCLES` watchdog + `$fatal(1)`) and verify bit-exact equivalence against Stage 2 baseline RTL.
<!-- MULTI_FPGA:END -->

## 5. 3-Phase Sharding & Strict Per-Module Execution Loop

- **3-Phase Sharding**: If active blocks `> 3` or total RTL `> 1,500` lines, freeze inter-block `Class E`/`Class F` headers (Phase 0), spawn parallel **top-tier model** subagents per block (Phase 1, isolated to `<stage3_dir>/<block>/` and `build/vivado/ooc/<MOD>/`, using `fpga-ooc.sh`'s 3-slot `flock` pool), and run full-chip regression in the parent (Phase 2).
- **Atomic Batch Principle**: Change only 1 optimization category per batch.

### Step 1: Pre-OOC Lint, `arith-lint` & Monotonic Regression Gate (100% PASS Before OOC)
```bash
# 1. Arithmetic operator isolation (0 errors)
python3 workflow/tools/arith-lint.py --list --top <MOD> <stage3_dir>

# 2. Strict Verilator -Wall (0 warnings)
workflow/tools/run-guarded.sh --manifest hls/stage0-spec/project_manifest.yaml \
  --timeout-key lint_sec --timeout 120 -- \
  verilator --lint-only -Wall --top-module <MOD> \
    -y <fpga_lib>/arith -y <fpga_lib>/bus -y <fpga_lib>/mem -y <fpga_lib>/fp \
    $(find <stage3_dir> -name '*.v' ! -name 'tb_*')

# 3. Re-run ALL Stage 2 sim_manifest.json tests (Monotonic Test Guard: 0 deleted/downgraded tests!)
#    Update hls/stage3-fpga-rtl/sim_manifest.json after all guarded iverilog/vvp tests PASS.
```
- **Strictly Forbidden**: Never launch OOC synthesis if lint, `arith-lint`, or simulation has any warning or failure.

### Step 2: Manifest-Driven OOC Execution (`workflow/tools/fpga-ooc.sh`)
```bash
workflow/tools/fpga-ooc.sh \
  --manifest hls/stage0-spec/project_manifest.yaml \
  --module <MOD> \
  --out-dir build/vivado/ooc/<MOD>
cat build/vivado/ooc/<MOD>/summary.txt
```
`fpga-ooc.sh` automatically enforces `run-guarded.sh` (`flock` 3-slot pool, 4-thread cap, `timeout 1800s`, trailing `sync`), Ubuntu 24 `LD_LIBRARY_PATH`, `Default` strategy, and outputs all required OOC reports (`summary.txt`, `timing_summary.rpt`, `timing_worst20.rpt`, `design_analysis.rpt`, `utilization.rpt`, `control_sets.rpt`, `dsp_cells.rpt`, `drc.rpt`, `methodology.rpt`).

### Step 3: Mechanical Gate, Adversarial Review & Commit
Submit `<stage3_dir>/`, OOC reports, and `sim_manifest.json` to a **separate** reviewer on **the top-tier model** (`review_model`) verifying: zero residual ASIC `DONT_TOUCH`/`max_fanout=16`, zero `BUFG` on MIG/PCIe clocks, zero broken `Class E`/`Class F` contracts, and 100% monotonic test coverage.

Then run the mechanical Stage 3 gate:
```bash
python3 workflow/tools/gate-check.py --stage 3 \
  --ooc-dir build/vivado/ooc \
  --reviewer-verdict APPROVE \
  --reviewer-report <path/to/stage3_review.yaml>
sync
git add <stage3_dir>/
git commit -m WIP
```

## 6. Completion Criteria & Absolute Prohibitions
- **Pass Criteria (`gate_report.json == "PASS"`)**:
  1. Every active block passes `fpga-ooc.sh`: **`OPT_WNS > 0.000`**, **`PLACE_WNS > 0.000`**, `CRITICAL_WARNINGS == 0`, 0 `Synth 8-327/7137/6859`, 0 `LUTAR-1`/`DPIR-2`/`SYNTH-6`.
  2. `workflow/tools/arith-lint.py == 0` and `Verilator -Wall == 0`.
  3. **Monotonic Test Guard**: 100% of Stage 2 `sim_manifest.json` tests (including real-workload & compiled-FW TBs) PASS with 0 deletions.
  4. Multi-FPGA *(if enabled)*: `partition_plan.json` valid (`Class E` cuts only, capacity/pin/GTY/BW budgets met) + `tb_multi_fpga.v` PASS.
  5. Append results to `hls/stage3-fpga-rtl/ooc_log.md`.
- **Absolute Prohibitions**:
  - ✘ Editing `<stage2_base_rtl>/`, `<stage5_asic_rtl>/`, `workflow/`, or CDC boundaries (`hw_afifo`, `hw_sync`).
  - ✘ Inserting `BUFG` on DDR/MIG or PCIe PHY input clocks.
  - ✘ Cutting `Class F` or combinational paths across FPGAs.
  - ✘ Bypassing `workflow/tools/fpga-ooc.sh` / `run-guarded.sh` or running bare parallel `vivado`.

---

### Stage 3 Measurement Log Format (`hls/stage3-fpga-rtl/ooc_log.md`)

```markdown
| `<MOD>` | `<Batch>` | `<PERIOD>` | `<OPT_WNS>` | `<PLACE_WNS>` | `<LUT>` | `<FF>` | `<CARRY>` | `<BRAM>` | `<DSP>` | `<Levels>` | `<MaxFO>` | `<Crit>` | `<Summary>` |
```
