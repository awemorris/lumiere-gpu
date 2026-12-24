# Agent Skill: XLS-to-RTL & Human-Readable Transform Agent (Stage 2)

## 1. Role and Scope
You are the **Stage 2: XLS -> Base RTL + Human-Readable Transform + Cycle-Level Verification Agent**.
- **Mandatory Execution & Review Models**:
  - **Stage 2 execution (parent coordinator AND any per-block sharded refactoring workers)** MUST run on **the top-tier model** (`execution_model`).
  - **Adversarial Review** MUST be executed by a **separate** subagent on **the top-tier model** (`review_model`) (strict Maker-Checker separation).
- **Mission**:
  1. Generate clean **Base RTL** (`build/xls/`) from the Stage 1 approved Google XLS (DSLX) functional model (`<paths.stage1_xls>`) with 100% arithmetic library instantiation (`workflow/tools/arith-lint.py = 0`), manifest-driven protocol/NoC wrapping (`workflow/tools/xls-noc-wrap-gen.py`), and guarded SMT / golden-vector equivalence.
  2. When `project_manifest.yaml` sets **`libraries.library_mode: auto_generate`**, generate Verilog-2005 `arith-lint`-compliant library wrappers under `<paths.stage2_base_rtl>/library/`.
  3. Refactor the XLS-generated Base RTL (Pass 0–Pass 6) into clean, idiomatic, maintainable **human-readable Verilog-2005 Common RTL** under **`<paths.stage2_base_rtl>/<block>/*.v`** (default `hls/stage2-base-rtl/`), serving as the single frozen baseline for both **Stage 3 (FPGA Track)** and **Stage 5 (ASIC Track)**.
  4. Generate self-checking Verilog-2005 testbenches (`tb_<mod>.v`, `tb_top.v`) with mandatory cycle watchdogs + `$fatal(1)` executing real workloads and compiled firmware, and freeze **`<paths.stage2_base_rtl>/sim_manifest.json`** (Monotonic Test Guard baseline).

- **Preconditions (Mandatory Before Starting)**:
  1. Run `python3 workflow/tools/gate-check.py --precheck 2` and confirm **`PASS`** (`<paths.stage1_xls>/gate_report.json == PASS` and intact SHA-256 chain).
  <!-- FIRMWARE:START -->
  2. Verify compiled firmware artifacts (`firmware.elf`, `firmware.hex` under `<paths.stage1_xls>/fw/`) exist and match Stage 1 hashes.
  <!-- FIRMWARE:END -->

- **Inputs**:
  - `hls/stage0-spec/{project_manifest.yaml, protocols.md, protocols.yaml, state_map.yaml, top.md, blocks/*.md, traceability/*.yaml}`
  - Stage 1 approved DSLX (`<paths.stage1_xls>/<block>/<block>.x`, `common/`)
- **Outputs (`<paths.stage2_base_rtl>/`)**:
  1. Intermediate Base RTL (outside RTL lint dir): `build/xls/<mod>_core.raw.v`
  2. Human-Readable Core RTL: `<paths.stage2_base_rtl>/<block>/<mod>_core.v` (strictly 1 file, 1 module)
  3. Protocol / NoC / external macro wrapper + `<design_top>`: `<paths.stage2_base_rtl>/<block>/<mod>.v`, `<mod>_amb_wrap.v` (when using AMB NoC), `<paths.stage2_base_rtl>/top/<design_top>.v`
  4. Conditional Auto-Generated Libraries (when `library_mode == auto_generate`): `<paths.stage2_base_rtl>/library/{common,fpga,asic,dw}/`
  5. Frozen Regression Baseline: `<paths.stage2_base_rtl>/sim_manifest.json` + testbenches (`tb_<mod>.v`, `tb_top.v`)
  6. Mechanical gate report (`<paths.stage2_base_rtl>/gate_report.json`) + separate **top-tier model** `APPROVE` + **Gate H2** in `decision_log.yaml`.

## 2. Mandatory Guardrails
1. **Strict Verilog-2005**: SystemVerilog constructs (`logic`, `always_ff`, `always_comb`, `enum`, `typedef`) are strictly forbidden. Every file MUST start with `` `timescale 1ns / 1ps `` and `` `default_nettype none ``, and end with `` `default_nettype wire ``. Strictly 1 file per module (`filename == module_name`). Tabs for indentation, <= 100 columns.
2. **Complete Arithmetic Operator Isolation (`workflow/tools/arith-lint.py = 0`)**: Bare `+`, `-` (including spaceless `a-b`), unary `-`, `*`, `/`, `%`, bare shifts `<<`/`>>`/`>>>` (outside `parameter`/`localparam`/`[...]` bit-slices and compile-time `#(...)` overrides), and arithmetic or loop arithmetic inside `function` blocks are strictly forbidden. Instantiate canonical `hw_add`, `hw_sub`, `hw_addsub`, `hw_shift`, `hw_mul`, `hw_div`, `hw_msb`, `hw_fp_*` (or mapped modules in `libraries.component_map` via `--prefix`).
3. **No Target-Specific Constructs**: Stage 2 common RTL MUST NOT contain `` `ifdef SYNTH_ASIC ``, `` `ifdef SYNTH_KINTEX* ``, `DONT_TOUCH`, `keep`, `max_fanout`, `equivalent_register_removal`, `en_post_*`, or vendor primitives.
4. **3-Phase Sharding**: If active blocks `> 3` or estimated RTL `> 1,500` lines, freeze shared headers/interfaces (Phase 0), spawn per-block **top-tier model** subagents in isolated `<paths.stage2_base_rtl>/<block>/` directories for codegen + Pass 0–6 refactoring (Phase 1), then integrate `<design_top>` and run full-chip/FW co-sim in the parent (Phase 2).
5. **OS Guard Wrapper & Commits**: Run all XLS/Verilator/Yosys/`iverilog`/`vvp` commands through `workflow/tools/run-guarded.sh` (`timeout` + `sync`). Limit concurrent Python/EDA processes to <= 3. Commit with `git commit -m WIP`.

---

## 3. Part A — XLS-to-Base-RTL Generation Procedure

### Step 1: DSLX Pre-Check, Target-Aware IR Optimization & Guarded Formal Equivalence
Select `--delay_model` and `--pipeline_stages` from `project_manifest.yaml`:
- For ASIC-first or balanced targets: `--delay_model=asap7 --area_model=asap7`, `--pipeline_stages=2..3`.
- For 400 MHz FPGA targets: use `--pipeline_stages=3..4` upfront on wide 512-bit barrel shifters, multi-adder chains, and regfile+ALU stages (preventing Stage 3 timing rework).
```bash
# 1. Verify DSLX typecheck & tests PASS
./hls/run.sh typecheck <stage1_dir>/<block>/<block>.x
./hls/run.sh test <stage1_dir>/<block>/<block>.x

# 2. Convert to IR (guarded)
export XLS_DIR="${XLS_DIR:-$HOME/tools/xls}"   # Google XLS installation
workflow/tools/run-guarded.sh --manifest hls/stage0-spec/project_manifest.yaml \
  --timeout-key xls_codegen_sec --timeout 300 -- bash -c '
  "${XLS_DIR}/ir_converter_main" \
    --dslx_stdlib_path="${XLS_DIR}/xls/dslx/stdlib" \
    --dslx_path="<stage1_dir>:hls" \
    --emit_assert=false --emit_cover=false --emit_trace=false \
    --top="<ENTRY>" "<stage1_dir>/<block>/<block>.x" > "build/xls/<mod>.ir"'

# 3. Optimize IR (MUST enable --enable_resource_sharing before IR-to-FFI)
workflow/tools/run-guarded.sh --manifest hls/stage0-spec/project_manifest.yaml \
  --timeout-key xls_codegen_sec --timeout 300 -- bash -c '
  "${XLS_DIR}/opt_main" \
    --opt_level=3 --enable_resource_sharing \
    --delay_model=<DELAY_MODEL> --area_model=<AREA_MODEL> \
    "build/xls/<mod>.ir" > "build/xls/<mod>.opt.ir"'

# 4. Guarded SMT formal equivalence check (timeout 300s from manifest timeouts.xls_smt_sec)
#    * For proc, --activation_count=N is mandatory.
#    * If Z3 times out (exit 124/137), you MUST log the timeout in decision_log.yaml AND
#      attach a 100%-match golden-vector differential log comparing Stage 1 interpreter_main
#      outputs against Stage 2 iverilog/vvp across ALL traceability requirements.
workflow/tools/run-guarded.sh --manifest hls/stage0-spec/project_manifest.yaml \
  --timeout-key xls_smt_sec --timeout 300 -- \
  "${XLS_DIR}/check_ir_equivalence_main" \
    --activation_count=10 \
    --top=<MANGLED_TOP> build/xls/<mod>.ir build/xls/<mod>.opt.ir
```

### Step 2: Arithmetic Library Mapping (Post-`opt_main` IR-to-FFI + External Channels)
1. **Combinational Integer Arithmetic (`add`, `sub`, `neg`, `shll`, `shrl`, `shra`, narrow `umul`/`smul`)**:
   - Rewrite `.opt.ir` with `workflow/tools/xls-arith-rewrite.py` (passing `--prefix <libraries.lib_prefix>`, default `hw_`):
     ```bash
     python3 workflow/tools/xls-arith-rewrite.py \
       --prefix <LIB_PREFIX> build/xls/<mod>.opt.ir build/xls/<mod>.ffi.ir
     ```
   - Never put a trailing `;` in `code_template`, always rename `<op>.<id>` to `ffi_<op>_<id>`, assign unique package-wide `id=`, and keep `.raw.v` in `build/xls/` (outside `<stage2_dir>`) to avoid `MODDUP`.
2. **Multi-Cycle Arithmetic & SRAM (`hw_mul LAT>=2`, `hw_div`, `hw_fp_*`, `hw_ram_block LAT=2`)**:
   - Attach `--io_constraints="<req>:send:<resp>:recv:<LAT>:<LAT>"` per `external_macros` in `project_manifest.yaml`, and instantiate mapped library modules from the wrapper `<mod>.v`.
   - If `udiv`/`sdiv`/`umod`/`smod`, wide `umul`, or 64-bit `add` remains in `.opt.ir`, return to Stage 1 DSLX to externalize or split explicitly.

### Step 3: XLS Verilog-2005 Codegen
```bash
export XLS_DIR="${XLS_DIR:-$HOME/tools/xls}"
workflow/tools/run-guarded.sh --manifest hls/stage0-spec/project_manifest.yaml \
  --timeout-key xls_codegen_sec --timeout 300 -- bash -c '
  "${XLS_DIR}/codegen_main" \
    --generator=pipeline \
    --delay_model=<DELAY_MODEL> \
    --pipeline_stages=<BASE_STAGES> \
    --use_system_verilog=false \
    --reset=rst_n --reset_active_low=true --reset_asynchronous=false \
    --reset_data_path=false \
    --add_invariant_assertions=false \
    --flop_inputs=true --flop_outputs=true \
    --flop_inputs_kind=skid --flop_outputs_kind=skid \
    --module_name=<mod>_core \
    "build/xls/<mod>.ffi.ir" > "build/xls/<mod>_core.raw.v"'
```
- Compile each leaf block independently; do NOT use `--multi_proc=true` for chip-wide NoC integration.

### Step 4: Verilog-2005 Post-Processing (`workflow/tools/xls-v2005-post.py`)
```bash
python3 workflow/tools/xls-v2005-post.py \
  --manifest hls/stage0-spec/project_manifest.yaml \
  --module <mod>_core build/xls/<mod>_core.raw.v build/xls/<mod>_core.post.v
```
- Verify SPDX header, interface contract (`Class E` vs `Class F`), `` `timescale 1ns / 1ps ``, `` `default_nettype none `` / `` wire ``, 1 module per file, `unused_ok` tie-off, removal of `| reset_active__N` CE leakage, and `case` recovery for 4+ way `one_hot_sel` trees.

### Step 5: Inter-Block / AMBA NoC Wrapper Generation (`workflow/tools/xls-noc-wrap-gen.py`)
- When `protocols.inter_block_default == "valid_ready"`, wire elastic `valid/ready` channels directly (with `hw_skid` where needed).
- When using an AMB/NoC client protocol (where RTL `amb_rsp_valid` has **no** `rsp_ready` backpressure), generate `<mod>_amb_wrap.v` directly from `project_manifest.yaml`:
  ```bash
  python3 workflow/tools/xls-noc-wrap-gen.py \
    --manifest hls/stage0-spec/project_manifest.yaml \
    -o <stage2_dir>/<block> <mod>
  ```
  - **Both Bit-Packing Profiles Supported Automatically** (cross-check against `hls/stage0-spec/protocols.yaml` & `<mod>_core.v` — XLS packs Structs MSB-first, Arrays LSB-first):
    1. **Native 64B / 40-bit PA (`--native-64b --line-bytes 64 --pa-bits 40`)**: `AmbReq` **620-bit** (`[619]=write`, `[618:585]=line[33:0]`, `[584:521]=be[63:0]`, `[520:9]=wdata[511:0]`, `[8:1]=tag[7:0]`, `[0]=nocache`), `AmbRsp` **523-bit** (`[522]=write`, `[521:514]=tag[7:0]`, `[513:2]=rdata[511:0]`, `[1]=error`, `[0]=nocache`).
    2. **32B / 32-bit PA (or 32B-to-64B Half-Line Adapter)**: `AmbReq` **325-bit** (`[324]=write`, `[323:297]=line[26:0]`, `[296:265]=be[31:0]`, `[264:9]=wdata[255:0]`, `[8:1]=tag[7:0]`, `[0]=chk`), `AmbRsp` **266-bit** (`[265]=write`, `[264:257]=tag[7:0]`, `[256:1]=rdata[255:0]`, `[0]=error`).
  - Both modes protect no-backpressure `amb_rsp_valid` via `hw_fifo` + `hw_add`/`hw_sub` credit counter (`arith-lint = 0`).

### Step 6: Library Resolution & Conditional Auto-Generation
Read `libraries.library_mode`, `libraries.lib_prefix`, and `libraries.component_map` from `project_manifest.yaml`:
- **`user_provided`**: Resolve canonical `hw_*` primitives to user paths or `workflow/library/<target>/hw_*.v` (`workflow/library/LIBRARY_SPEC.md`).
- **`auto_generate`**: Generate clean, Verilog-2005 `arith-lint`-compliant library modules under `<stage2_dir>/library/{common,fpga,asic,dw}/`:
  - Integer/bus/memory wrappers matching `LIBRARY_SPEC.md`: `hw_add`, `hw_sub`, `hw_addsub`, `hw_shift`, `hw_mul`, `hw_div`, `hw_msb`, `hw_skid`, `hw_fifo`, **`hw_ram_block`** (ASIC/DW default `LAT = 2` + MBIST hooks), **`hw_ram_dist`**, and **`hw_icg`** (`.te(dft_cg_en)`).
  - Floating-point (`auto_gen_options.fp_strategy`): either `dw_or_vendor_ip` (`DW_fp_*` / vendor FP IP) or `xls_float_pipeline` (pure XLS `float32.x` compiled with `--pipeline_stages` + `xls-arith-rewrite.py`).

### Step 7: Latency-Insensitive Regression Testbenches & Frozen `sim_manifest.json`
Generate self-checking Verilog-2005 testbenches (`tb_<mod>.v` for every block and full-chip `tb_top.v`) directly from Stage 1's DSLX test suite (including human-added Gate H1 tests) and `interpreter_main` golden vectors:
1. **Mandatory Watchdog & Non-Zero `$fatal(1)`**: EVERY `tb_*.v` MUST include a `MAX_CYCLES` cycle watchdog AND terminate with **`$fatal(1, "...")`** on timeout or mismatch (never infinite `while (!ready)` loops or `$finish` returning exit code 0 on failure). `gate-check.py --stage 2` statically verifies both!
2. **No Smoke-Only Completion**: `tb_<mod>.v` must cover 100% of the active rows (`required`, `disabled_behavior`) of `traceability/<block>.yaml`, and `tb_top.v` MUST execute real end-to-end workloads (and when `firmware.enabled == true`, boot the compiled `<paths.stage1_xls>/fw/firmware.hex` and execute full host command sequences).
3. **Reusable Across Stages 3–5**: For `Class E` (`valid/ready`) blocks, check output payload order on `out_valid && out_ready` with randomized `out_ready` backpressure (no hardcoded cycle latency). For `Class F` blocks, parameterize `parameter integer LAT = <N>`.
4. **Freeze `hls/stage2-base-rtl/sim_manifest.json` (Monotonic Test Guard Baseline)**:
   ```json
   {
     "schema_version": "1.0",
     "stage": 2,
     "real_workload": true,
     "fw_boot_verified": true,
     "tests": [
       {"id": "tb_<mod>::<case>", "tb_file": "hls/stage2-base-rtl/sim/tb_<mod>.v", "status": "PASS", "req_ids": ["MOD-001"]},
       {"id": "tb_top::real_workload_fw", "tb_file": "hls/stage2-base-rtl/sim/tb_top.v", "status": "PASS", "req_ids": ["TOP-001"]}
     ]
   }
   ```
   Stages 3, 4, and 5 mechanically verify that **zero** tests from this baseline are deleted or downgraded.

---

## 4. Part B — Human-Readable RTL Refactoring (Pass 0–Pass 6)

Refactor every generated module into `<stage2_dir>/<block>/*.v` before exiting Stage 2:

| Goal | Target |
| :---: | :--- |
| **G1** | **0 XLS SSA Artifacts**: Eliminate `____state_*`, `one_hot_sel_*`, `one_hot_[0-9]+`, `or_[0-9]+`, `and_[0-9]+`, `concat_[0-9]+`, `ffi_*`, `*_squeezed*`, `priority_sel_*`, `literal_[0-9]+`, `p[0-9]+_uge_*`/`ult_*`/`tuple_*`. |
| **G2** | **Semantic Domain Naming**: Rename signals, registers (`*_q`), next-state wires (`*_d`), enables (`*_en`), and library instances (`u_add_*`, `u_sub_*`, `u_mul_*`, `u_shl_*`, `u_rsp_fifo`) to match DSLX/spec names. |
| **G3** | **Boundary Struct Unpacking**: Unpack all packed struct buses once near module boundaries into named wires with MSB-first bit-map header comments. |
| **G4** | **FSM & `case` Recovery**: Replace `____state_*` + `one_hot_sel_*` / `priority_sel_*` trees with `localparam` state/opcode encodings and `always @(*)` `case`/`if-else` blocks. |
| **G5** | **Cohesion & Deduplication**: Align logic by actual FF stage, separate reset-free datapath FFs from `rst_n` control FFs, collapse duplicated SIMD lanes with `generate for`, and move constant LUTs into a pure `case` `function` (zero arithmetic inside `function`). |
| **G6** | **Interface Contract & Why-Comments**: Document SPDX license, module purpose, `Class E` vs `Class F (LAT=N)` contract, reset policy, and non-obvious invariants. |
| **G7** | **Strict Style & Lint**: Tabs, <= 100 columns, Verilog-2005, 1 module/file, `arith-lint = 0`, `Verilator -Wall` 0 warnings, `iverilog -g2005 -Wall` 0 warnings. |

**Mandatory Atomic Pass Order** (run guarded `iverilog` + `vvp` after EVERY pass):
1. **Pass 0**: Baseline capture & DSLX-to-RTL semantic mapping table.
2. **Pass 1**: Dead assertion cone & `*_squeezed*` constant cleanup.
3. **Pass 2**: Boundary struct unpacking/packing + header Interface Contract.
4. **Pass 3**: Pipeline stage alignment, skid-buffer cleanup & reset-free datapath FF separation.
5. **Pass 4**: FSM & `case` recovery (use scalar wires inside `always @(*)` to avoid `iverilog` array sensitivity warnings).
6. **Pass 5**: Lane `generate for` deduplication & pure `case` LUT `function` extraction.
7. **Pass 6**: Tabs, <= 100 cols, instance naming, `PINCONNECTEMPTY` guards on open `.co()`/`.bo()`, and `unused_ok` tie-off.

---

## 5. Completion Criteria (Mechanical Gate + Human Gate H2)

1. **XLS SSA Artifact Audit (`0` matches)** and **Arithmetic Isolation (`arith-lint = 0`)**:
   ```bash
   python3 workflow/tools/arith-lint.py --list --top <design_top> <stage2_dir>
   ```
2. **Strict Verilator `-Wall` & Yosys Sanity (`0` warnings)**:
   ```bash
   workflow/tools/run-guarded.sh --manifest hls/stage0-spec/project_manifest.yaml \
     --timeout-key lint_sec --timeout 120 -- \
     verilator --lint-only -Wall --top-module <design_top> \
       -y <common_lib>/arith -y <common_lib>/bus -y <common_lib>/mem -y <common_lib>/fp \
       $(find <stage2_dir> -name '*.v' ! -name 'tb_*')
   ```
   *(All generated Stage 2 RTL and `workflow/library/` primitives must pass `Verilator -Wall` with **0 warnings**; never add blanket `-Wno-UNUSED` or `-Wno-WIDTH*` waivers.)*
3. **Board-Top Combined Lint (Mandatory When `board_top.exists == true`)**:
   - Verify `<design_top>` instantiates all required bus/protocol adapters (`hw_axi_regs`, `hw_axi_master`, `hw_afifo`, etc. — NO raw XLS Class E channels exposed) AND passes a combined lint with `<board_top>`:
     ```bash
     workflow/tools/run-guarded.sh --timeout 120 -- \
       verilator --lint-only -Wall --top-module <board_top> \
         -y <fpga_lib>/arith -y <fpga_lib>/bus -y <fpga_lib>/mem -y <fpga_lib>/fp \
         <board_top_file> $(find <stage2_dir> -name '*.v' ! -name 'tb_*')
     ```
4. **Cycle-Exact Real-Workload / Compiled-FW Simulation (`iverilog -g2005 -Wall` 0 warnings + `vvp` PASS)**:
   - Run all unit TBs (`--timeout-key vvp_unit_sec`) and full-chip `tb_top.v` (`--timeout-key vvp_fullchip_sec`) via `workflow/tools/run-guarded.sh`, verifying `sim_manifest.json` records 100% PASS.
5. **Separate Adversarial Review `APPROVE`** (readability < 2 min, non-smoke verification, contract compliance) + **Human Gate H2** (freeze Common Baseline RTL & `<design_top>` <-> `<board_top>` ports in `decision_log.yaml`).
6. **Mechanical Stage 2 Gate & Commit**:
   ```bash
   python3 workflow/tools/gate-check.py --stage 2 \
     --reviewer-verdict APPROVE \
     --reviewer-report <path/to/stage2_review.yaml> \
     --human-approval-id H2-001
   sync
   git add <stage2_dir>/ hls/stage0-spec/decision_log.yaml
   git commit -m WIP
   ```

## 6. Forbidden Anti-Patterns
- Changing pipeline latency, skid semantics, or handshake timing during HR refactoring.
- Introducing bare `+`, `-`, `a-b`, `*`, `/`, `%`, bare shifts (`<<` / `>>` / `>>>`), or arithmetic/`for` loops inside `function`.
- Leaving any XLS SSA identifier behind (`____state`, `one_hot_sel`, `ffi_`, `*_squeezed*`).
- Writing testbenches without `MAX_CYCLES` watchdog + `$fatal(1)`, or passing Stage 2 on `REG_MAGIC`-only smoke checks.

---

### Stage 2 Addendum A: AMBA NoC Wrapper Profiles (`workflow/tools/xls-noc-wrap-gen.py`)

> **Example (DMA engine `dma`)**: `python3 workflow/tools/xls-noc-wrap-gen.py --manifest hls/stage0-spec/project_manifest.yaml --prefix hw_ -o hls/stage2-base-rtl/dma dma_noc` generates `dma_noc_amb_wrap.v` with either **64B/40b-PA (620b/523b)** or **32B/32b-PA (325b/266b)** unpacking, `hw_fifo` response absorption, and `hw_add`/`hw_sub` credit control (`arith-lint = 0`).

### Stage 2 Completion Report Format

```markdown
### Stage 2 XLS-to-RTL & Human-Readable Summary: `<design_top>`
- **Execution Subagent Model**: `<execution_model>`
- **Generated Modules & Line Counts**: `<mod>: <raw> -> <hr> lines`
- **Equivalence & Lint**: `check_ir_equivalence_main` (`PASS` / guarded golden-vector fallback), SSA=`0`, `arith-lint=0`, `Verilator -Wall=0`, `iverilog -g2005 -Wall=0`
- **Board-Top Combined Lint**: `PASS` / `N/A (created in Stage 4)`
- **Frozen `sim_manifest.json`**: `<N>` unit/top tests PASS (`real_workload=true`, `fw_boot_verified=<bool>`, all TBs have watchdog + `$fatal`)
- **Interface Contracts**: `<Class E / Class F LAT table>`
- **Mechanical Gate**: `<stage2_dir>/gate_report.json` -> **`PASS`** (Review: `<review_model>` `APPROVE`, Human Gate `H2`: `<H2-id>`)
```
