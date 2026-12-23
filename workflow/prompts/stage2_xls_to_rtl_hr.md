# Agent Skill: XLS-to-RTL & Human-Readable Transform Agent (Stage 2)

## 1. Role and Scope
You are the **Stage 2: XLS -> Base RTL + Human-Readable Transform + Cycle-Level Verification Agent** for the Lumiere GPU project.
Your mission is to:
1. Generate clean **Base RTL** (`build/xls/` or `rtl/gpu-base-<ver>/`) from the Stage 1 Google XLS (DSLX) functional model (**`hls/stage1-xls/`**, or project override `hls/gpu-<ver>/`) with 100% arithmetic library instantiation (`arith-lint = 0`), AMBA NoC / protocol wrapping (`atg_<mod>_amb_wrap`), and SMT/cycle-level equivalence.
2. When `hls/stage0-spec/project_manifest.yaml` sets **`library_mode: auto_generate`**, conditionally generate the missing arithmetic, skid/FIFO, memory, and FP/complex math wrapper libraries under **`hls/stage2-base-rtl/library/`**.
3. Immediately refactor the XLS-generated Base RTL into idiomatic, clean, maintainable **human-readable Verilog-2005 RTL** (**`hls/stage2-base-rtl/<block>/*.v`**, or project override `hls/gpu-<ver>-rtl-hr/<block>/*.v`) matching `docs/style.md` and `rtl/gpu-1.0/`, serving as the single clean baseline for both **Stage 3 (FPGA Track)** and **Stage 5 (ASIC Track)**.

- **Inputs**:
  - Stage 0 manifest & protocol spec (if present): `hls/stage0-spec/project_manifest.yaml`, `hls/stage0-spec/protocols.md`
  - Stage 1 approved DSLX: `hls/stage1-xls/<block>/<block>.x` (or override `hls/gpu-<ver>/<block>/<block>.x`) and `common/`
  - Target entry (`fn` / `proc`), NoC / inter-block connection spec (client ID, `LINE_BYTES` 32B/64B, max outstanding transactions)
  - **Architecture Policy (Fixed)**: Computational sub-functions are written as `chan<>`-less pure `fn`. Only inter-block and AMBA NoC boundaries explicitly use `chan<>` (e.g., `chan<gpu_types::AmbReq>` / `chan<gpu_types::AmbRsp>`), for which Stage 2 automatically generates `atg_<mod>_amb_wrap` (`tools/xls-noc-wrap-gen.py`).
- **Outputs (Default: `hls/stage2-base-rtl/`, overridable e.g. `hls/gpu-<ver>-rtl-hr/`)**:
  1. Intermediate Base RTL: `build/xls/atg_<mod>_core.raw.v` / `rtl/gpu-base-<ver>/<block>/`
  2. Common Human-Readable Core RTL: `hls/stage2-base-rtl/<block>/atg_<mod>_core.v` (1 file, 1 module)
  3. AMBA NoC / external macro wrapper: `hls/stage2-base-rtl/<block>/atg_<mod>.v` (and `atg_<mod>_amb_wrap.v` when required)
  4. Conditional Auto-Generated Libraries (when `library_mode: auto_generate`): `hls/stage2-base-rtl/library/{common,fpga,asic,dw}/`
  5. Verification logs (`check_ir_equivalence_main`, `arith-lint`, `tools/rtl-check.sh`, `Verilator -Wall`, `iverilog`/`vvp` cycle-exact sim, XLS SSA artifact audit)
- **Strictly Forbidden to Edit**: `rtl/gpu-1.0/`, `rtl/gpu-us+-*/`, `rtl/gpu-asic-*/`, `hls/gpu-1.0/`, `hls/gpu-1.0-rtl-us+/`, `hls/gpu-1.0-rtl-asic/`, and `ghci*.md`.

## 2. Mandatory Guardrails
1. **Strict Verilog-2005** (`docs/style.md`): SystemVerilog constructs (`logic`, `always_ff`, `always_comb`, `enum`, `typedef`) are strictly forbidden. Every file must start with `` `timescale 1ns / 1ps `` and `` `default_nettype none ``, and end with `` `default_nettype wire ``. Strictly 1 file per module (filename == module name). Tabs for indentation, <= 100 columns.
2. **Complete Arithmetic Operator Isolation** (`plan/tools/arith-lint.py = 0`): Bare `+`, `-`, unary `-`, `*`, `/`, `%`, variable shifts `<<`/`>>`/`>>>`, and arithmetic inside `function` are strictly forbidden. All arithmetic must instantiate `hw_add`, `hw_sub`, `hw_addsub`, `hw_shift`, `hw_mul`, `hw_div`, `hw_msb`, `hw_fp_*`, or the mapped modules in `libraries.component_map` (pass `--prefix` to `xls-arith-rewrite.py` / `xls-noc-wrap-gen.py` when `libraries.lib_prefix` overrides `hw_`, e.g. `--prefix am_`).
3. **No Target-Specific Constructs**: Stage 2 common RTL must NOT contain `` `ifdef SYNTH_ASIC ``, `` `ifdef SYNTH_KINTEX* ``, `DONT_TOUCH`, `keep`, `max_fanout`, `equivalent_register_removal`, `en_post_*`, or direct Xilinx/DW primitives.
4. **Host Protection and Commits**: Always run `sync` immediately after running linters / `vvp` / `python3` / `verilator`. Limit Python to at most 3 concurrent processes. Always commit with `git commit -m WIP`.

---

## 3. Part A — XLS-to-Base-RTL Generation Procedure

### Step 1: DSLX Pre-Check, IR Optimization & Formal Equivalence
```bash
# 1. Verify DSLX typecheck & unit tests PASS (default STAGE1_DIR=hls/stage1-xls)
./hls/run.sh typecheck <stage1_dir>/<block>/<block>.x
./hls/run.sh test <stage1_dir>/<block>/<block>.x

# 2. Convert to IR (disable assert/cover/trace)
/home/awe/tools/xls/ir_converter_main \
  --dslx_stdlib_path=/home/awe/tools/xls/xls/dslx/stdlib \
  --dslx_path=<stage1_dir>:hls \
  --emit_assert=false --emit_cover=false --emit_trace=false \
  --top=<ENTRY> <stage1_dir>/<block>/<block>.x > build/xls/<mod>.ir

# 3. Optimize IR (MUST enable --enable_resource_sharing before IR-to-FFI)
/home/awe/tools/xls/opt_main \
  --opt_level=3 \
  --enable_resource_sharing \
  --delay_model=asap7 --area_model=asap7 \
  build/xls/<mod>.ir > build/xls/<mod>.opt.ir

# 4. SMT formal equivalence check between unoptimized and optimized IR (fn / single proc)
#    * For proc, --activation_count=N is mandatory (omitting it causes INVALID_ARGUMENT).
#    * Procs containing 256-entry ROMs or 32-bit umul may cause long Z3 runtimes;
#      on timeout, fall back to bit-exact verification between iverilog/vvp unit TB and DSLX interpreter_main.
/home/awe/tools/xls/check_ir_equivalence_main \
  --activation_count=10 \
  --top=<MANGLED_TOP> build/xls/<mod>.ir build/xls/<mod>.opt.ir
```

### Step 2: Arithmetic Library Mapping (Post-`opt_main` IR-to-FFI + External Channel Separation)
1. **Combinational Integer Arithmetic (`add`, `sub`, `neg`, `shll`, `shrl`, `shra`, narrow combinational `umul`/`smul`)**:
   - **Forbidden**: Never write `#[extern_verilog(...)]` directly in DSLX source (it blocks `opt_main` optimizations and leaves unused dead FFI nodes).
   - **Mandatory**: Rewrite only the non-constant arithmetic nodes remaining in `.opt.ir` after `opt_main` into `#[ffi_proto("""code_template: "..." delay_ps: N""")]` using `workflow/tools/xls-arith-rewrite.py`.
   - **Do NOT put a trailing `;` in `code_template`** (XLS appends `;` automatically, which would otherwise produce `;;`).
   - **IR Parser Constraints (Phase 3 Empirical Findings)**:
     - When replacing a `<op>.<id>` node (e.g., `add.123`) with an `invoke`, rename the node to `ffi_<op>_<id>` (XLS `ir_parser.cc` errors on node-name prefix vs. `invoke` mismatch).
     - Assign unique node `id=` values inside `#[ffi_proto]` helper functions across the entire package (`>= existing_max_id + 1`).
     - For `umul`/`smul` where `out_w < a_w + b_w` (e.g., `bits[32] = umul(bits[16], bits[32])`), declare `wire [AW+BW-1:0] {fn}_full`, assign the slice, and tie upper bits into `unused_ok` to avoid Verilator `-Wall` warnings.
     - Keep intermediate files such as `.raw.v` outside `GPU_RTL_DIR` (in `build/xls/`) because `arith-lint.py` reads all `*.v` in the directory and would flag `MODDUP`.
2. **Multi-Cycle / Iterative Arithmetic (`hw_mul LAT>=2`, `hw_div`, `hw_fp_*`, `hw_fpu_core`) and On-Chip SRAM (`latency = 2`)**:
   - XLS `ForeignFunctionData` supports 0-cycle combinational blocks only, and `--ram_configurations` supports `latency=1` only (`ram_rewrite_pass.cc:933`).
   - Split these out as **external `proc` request/response channels**, attach `--io_constraints="<req>:send:<resp>:recv:<LAT>:<LAT>"` for fixed-latency units and SRAMs (e.g., `4:4` for `hw_fp_add`, `2:2` for ASIC SRAM), and connect `rtl/library/{arith,fp,mem}/` from the top wrapper `atg_<mod>.v`.
   - If `udiv`/`sdiv`, wide `umul`, or 64-bit `add` remains in `.opt.ir`, do NOT proceed to codegen; return to DSLX to externalize via channels or split explicitly.

### Step 3: XLS Verilog-2005 Codegen (Clean Base RTL Mode)
```bash
/home/awe/tools/xls/codegen_main \
  --generator=pipeline \
  --delay_model=asap7 \
  --pipeline_stages=<BASE_STAGES> \
  --use_system_verilog=false \
  --reset=rst_n --reset_active_low=true --reset_asynchronous=false \
  --reset_data_path=false \
  --add_invariant_assertions=false \
  --flop_inputs=true --flop_outputs=true \
  --flop_inputs_kind=skid --flop_outputs_kind=skid \
  --module_name=atg_<mod>_core \
  build/xls/<mod>.ffi.ir > build/xls/atg_<mod>_core.raw.v
```
- **Note**: Compile each block independently. Do NOT use `--multi_proc=true` for chip-wide NoC integration. (If using `--fifo_module=hw_fifo_xls_wrap` for small sub-proc composition, note that XLS passes `.rst(rst_n)` and `EnableBypass=1'd1, RegisterPopOutputs=1'd0`, so match those in the wrapper.)

### Step 4: Verilog-2005 Post-Processing & Base RTL Cleanup
Perform the following via `workflow/tools/xls-v2005-post.py` and manual verification:
1. Prepend the Zlib license header, summary comment (explicitly stating boundary class `Class E (valid/ready)` / `Class F (LAT=N)`), `` `timescale 1ns / 1ps ``, `` `default_nettype none ``, and append `` `default_nettype wire `` at the end.
2. If XLS emits multiple modules into one file, split into 1 file per module.
3. Tie unused assertion wires emitted for `proc`s (`one_hot_*`, `or_*`, etc.) into `wire unused_ok = &{1'b0, ...};` for 0 Verilator `-Wall` warnings.
4. **Remove `~rst_n` CE Contamination (Mandatory Check)**: Even with `--reset_data_path=false`, XLS may inject `or_XXXX = p0_stage_done | reset_active__1;` into `proc` datapath FF enables. Strip `| reset_active__1` from datapath FF CEs and separate control registers from datapath registers into distinct `always @(posedge clk)` blocks.
5. Where 4-way or wider `one_hot_sel` AND-OR expansions (`{W{s[0]}} & d0 | ...`) hurt readability or MUX synthesis, refactor them into an equivalent `always @(*)` + `case` statement.

### Step 5: AMBA NoC (`AmbReq` / `AmbRsp`) Wrapper Generation Rules (Mandatory for Memory/NoC Blocks)
When a DSLX `proc` has `chan<gpu_types::AmbReq>` / `chan<gpu_types::AmbRsp>` (or abstract memory channels), generate top wrapper `atg_<mod>.v` (via `workflow/tools/xls-noc-wrap-gen.py`) to bridge to Lumiere GPU's standard AMB client port (`hw_amb_mux` / `hw_amb_to_rt` / `atg_mc_amb2rt` / `atg_mc_ring` direct interface).

1. **Strict Bit Packing (Empirically Verified — Never Guess or Reverse)**:
   - XLS flattens **Structs MSB-first and Arrays LSB-first**. Always cross-check against the slice definitions in the generated `atg_<mod>_core.v`.
   - `AmbReq` (325-bit `[324:0]`):
     - `write` = `[324]`
     - `line[26:0]` = `[323:297]`
     - `be[31:0]` = `[296:265]`
     - `wdata[255:0]` = `[264:9]` (`wdata[0] = [40:9]` .. `wdata[7] = [264:233]`)
     - `tag[7:0]` = `[8:1]`
     - `chk` = `[0]`
   - `AmbRsp` (266-bit `[265:0]`):
     - `write` = `[265]`
     - `tag[7:0]` = `[264:257]`
     - `rdata[255:0]` = `[256:1]` (`rdata[0] = [32:1]` .. `rdata[7] = [256:225]`)
     - `error` = `[0]`
2. **Protection of No-Backpressure RTL Responses (`rsp_valid`, No `rsp_ready`) (Critical)**:
   - Lumiere RTL AMB client response ports have NO `rsp_ready`. To guarantee responses are never lost even when the XLS core stalls (`_amb_rsp_r_rdy == 0`), the wrapper MUST implement:
     - Response absorption FIFO: `hw_fifo #(.W(266), .DEPTH_LOG2(OUTSTANDING_LOG2)) u_rsp_fifo` (`in_valid = rsp_valid`, `out_valid -> _amb_rsp_r_vld`, `out_ready <- _amb_rsp_r_rdy`).
     - Credit limit counter `inflight_cnt` (using `hw_add`/`hw_sub` — NO bare `+`/`-`!): `+1` on issue (`req_valid && req_ready`), `-1` on core accept (`_amb_rsp_r_vld && _amb_rsp_r_rdy`). When `inflight_cnt == MAX_OUTSTANDING`, deassert `_amb_req_s_rdy = 0` to halt new issues.
3. **`LINE_BYTES` Parameter Adaptation (32B <-> 64B)**:
   - For `LINE_BYTES == 64` (`LINE_SHIFT == 6`), set `req_line = amb_line[26:1]` and `half_sel = amb_line[0]`, place `req_be` / `req_wdata` into the lower or upper 256 bits of the 512-bit bus, and store `half_sel` in a small tag-indexed table to select and restore the 256-bit slice from `rsp_rdata`.
4. **Extended NoC Sideband Wiring**:
   - Wire `req_tbl = 1'b0`, `req_slot = 6'd0`, `req_session`, `req_exec_type`, etc. from wrapper parameters/control input ports to `hw_amb_to_rt` / `atg_mc_amb2rt` / `atg_mc_ring`.

### Step 6: Conditional Library Resolution & Auto-Generation (`libraries.component_map` & `library_mode`)
Check `libraries.library_mode`, `libraries.lib_prefix`, and `libraries.component_map` in `hls/stage0-spec/project_manifest.yaml`:
- **`user_provided` (with `component_map`)**: Resolve each canonical `hw_*` primitive to the user-supplied path/module in `libraries.component_map` (or `workflow/library/<target>/hw_*.v` fallback); pass `--prefix <libraries.lib_prefix>` (e.g., `--prefix am_`) to `xls-arith-rewrite.py` and `xls-noc-wrap-gen.py` when overriding the default `hw_` prefix. Do not regenerate library primitives.
- **`auto_generate` (Greenfield / Standalone Projects)**: When no user library RTL exists, generate clean, Verilog-2005, `arith-lint`-compliant library modules under **`hls/stage2-base-rtl/library/`** with identical port/latency contracts across targets:
  1. **Common & FPGA Inference Primitives (`library/common/`, `library/fpga/`)**:
     - Generate synthesizable integer/control wrappers (`hw_add`, `hw_sub`, `hw_addsub`, `hw_shift`, `hw_mul`, `hw_div`, `hw_msb`, `hw_skid`, `hw_fifo`, `hw_ram_1r1w`, `hw_ram_1rw`) written to infer target FPGA primitives cleanly in Stage 3 (reset-free datapath registers, registered outputs for BRAM/DSP absorption, `ram_style` hints deferred to Stage 3).
  2. **ASIC Generic, Vendor & DesignWare Wrappers (`library/asic/`, `library/dw/`)**:
     - Generate behavioral/generic ASIC wrappers (supporting `SRAM latency = 2` and `hw_icg` clock-gate with `.te(dft_cg_en)` test-bypass) plus Synopsys DesignWare wrappers (`DW01_add`, `DW01_sub`, `DW02_mult`, `DW_div_pipe`, `DW_ram_r_w_s_dff`) gated cleanly by `SYNTH_DW` / `LIB_RTL_DIR` selection.
  3. **Floating-Point & Complex Math Fallback (`auto_gen_options.fp_strategy`)**:
     - **`dw_or_vendor_ip`**: Generate DesignWare (`DW_fp_add`, `DW_fp_sub`, `DW_fp_mult`, `DW_fp_div`, `DW_fp_cmp`, `DW_fp_sqrt`) or FPGA vendor IP wrappers (e.g., Vivado Floating-Point IP / Intel FP IP) matching the Stage 1 externalized `Class E` or `Class F (LAT=N)` channel contract.
     - **`xls_float_pipeline`**: Compile pure XLS floating-point pipelines (using `xls/dslx/stdlib/float32.x` / `apfloat.x`) into standalone Verilog-2005 modules with `LAT = N` `--pipeline_stages` matching the externalized macro contract, then run `xls-arith-rewrite.py` + `xls-v2005-post.py` so they remain 100% OSS and `arith-lint = 0`.

### Step 7: Agent-Generated Latency-Insensitive RTL Regression Testbench (`tb_<mod>.v`)
Because XLS `codegen_main` does not emit Verilog testbenches, **the Stage 2 agent MUST generate a self-checking Verilog-2005 testbench (`tb_<mod>.v`)** from the Stage 1 DSLX `#[test]` / `#[test_proc]` suite (including all human-added test cases!) and `interpreter_main` golden vectors:
- **Reusability Across Stage 3 (FPGA) & Stage 5 (ASIC)**:
  - For **`Class E` (`valid/ready`) blocks**, check output transaction order and bit-exact payload values upon `out_valid && out_ready` (and drive randomized `out_ready` backpressure) **without hardcoding cycle latency**, so the exact same `tb_<mod>.v` runs unmodified after Stage 3 pipeline merging or Stage 5 pipeline splitting!
  - For **`Class F` (fixed-latency) blocks**, parameterize expected latency via `parameter integer LAT = <N>` (or sample on `out_valid`) so Stage 3/5 latency adjustments remain cleanly testable.

---

## 4. Part B — Human-Readable RTL Refactoring (Pass 0–Pass 6)

Raw XLS Verilog contains `____state_*`, `one_hot_sel_*`, `*_squeezed*`, and giant packed struct bit-slices that degrade downstream FPGA (Stage 3) and ASIC (Stage 5) optimization and physical-to-RTL feedback. Refactor every generated module into **`hls/stage2-base-rtl/<block>/*.v`** (or override `hls/gpu-<ver>-rtl-hr/<block>/*.v`) before exiting Stage 2.

### 4.1 Readability & Structural Goals

| Goal ID | Dimension | Concrete Target |
| :--- | :--- | :--- |
| **G1** | **Zero XLS SSA Artifacts** | Eliminate all auto-generated SSA identifiers: `____state_*`, `one_hot_sel_*`, `one_hot_[0-9]+`, `or_[0-9]+`, `and_[0-9]+`, `concat_[0-9]+`, `ffi_*`, `*_squeezed*`, `priority_sel_*`, `literal_[0-9]+`, `p[0-9]+_uge_*`, `p[0-9]+_ult_*`, `p[0-9]+_tuple_*`. |
| **G2** | **Semantic Domain Naming** | Rename all signals, registers (`*_q`), next-state wires (`*_d`), enables (`*_en`), and module instances (`u_add_*`, `u_sub_*`, `u_mul_*`, `u_shl_*`, `u_rsp_fifo`) to reflect their GPU domain meaning from DSLX/spec. |
| **G3** | **Boundary Struct Unpacking** | Unpack all wide packed struct buses (e.g., `_cmd_r[631:0]`, `cfg[97:0]`, `_amb_req_s[324:0]`, `_rsp_s[321:0]`) at a single location near the module boundary into named scalar/vector `wire`s, and document the exact MSB-first bit map in the header comment. |
| **G4** | **FSM & `case` Recovery** | Replace `____state_*` + `one_hot_sel_*` AND-OR trees and `priority_sel_*` functions with named `localparam` state/opcode encodings and structured `always @(*)` `case` / `if-else` blocks. |
| **G5** | **Cohesion & Deduplication** | Group pipeline logic by actual FF stage (`Stage 0`, `Stage 1`, ...), separate reset-free datapath FFs from `rst_n` control FFs, collapse duplicated SIMD/RGBA lanes into `generate for` loops, and move large static LUTs/ROMs (e.g., 256-entry tables) into a `function` at the bottom of the file. |
| **G6** | **Interface Contract & Why-Comments** | Start every file with Zlib license, module purpose, **Interface Contract** (`Class E` elastic `valid/ready` vs `Class F` fixed `LAT = N`), reset policy, and concise *why*-comments for non-obvious encodings (e.g., two's-complement `-1`, compressed FP32 exponents, `max=0` unclipped convention). |
| **G7** | **Strict Style & Arithmetic Isolation** | Tabs for indentation, <= 100 columns, Verilog-2005 only, 1 module per file, `arith-lint = 0`, `Verilator -Wall` 0 warnings, `iverilog -g2005 -Wall` 0 warnings. |

### 4.2 Iterative Refactor-and-Verify Loop (Mandatory Pass Order)
**Never rewrite an entire 500-line XLS file in one blind shot.** Execute the following atomic passes in order, running `iverilog`/`vvp` + `sync` after each pass:

1. **Pass 0 — Baseline Capture & Semantic Mapping**:
   - Place Base RTL into `hls/stage2-base-rtl/<block>/` (or override `hls/gpu-<ver>-rtl-hr/<block>/`). Fix any stray wrapper parameters (e.g., remove stray `.SYNC_RST(1)` on `hw_fifo`) and confirm baseline `arith-lint = 0` and unit TB `PASS`.
   - Cross-reference `<block>.x` / `gpu_types.x` to map every `____state_k`, packed port `[N-1:0]`, and `ffi_*` instance to its domain name.
2. **Pass 1 — Dead Assertion Cone & Squeezed-Constant Elimination**:
   - Delete dead invariant-assertion cones (`____state_*__next_value_predicates`, `one_hot_*`, `____state_*__at_most_one_next_value`, `or_* = ~p0_stage_done | ... | ~rst_n`, `reset_active__1`).
   - Replace `*_squeezed*` and `lit_*_squeezed` with explicit sized Verilog literals (`1'b0`, `16'd0`, `32'h0000_000f`). Verify `iverilog` + `vvp` PASS.
3. **Pass 2 — Boundary Struct Unpacking & Packing**:
   - Add the header **Interface Contract** (`Class E` or `Class F`) and full struct bit-map table.
   - Unpack all input struct slices into named `wire`s in one dedicated section immediately after the input skid/flop stage; pack all output struct buses in one dedicated section before the output skid/flop stage. Verify `iverilog` + `vvp` PASS.
4. **Pass 3 — Pipeline Stage Alignment & Skid-Buffer Cleanup**:
   - For pure `fn` modules: align combinational logic and FFs into true sequential stages (`Stage 0` -> `Stage 1` -> ... -> `Stage N`), fixing XLS's `Pipe stage 0` placement of Stage 1 FFs.
   - For `proc` modules: group each channel's 2-entry skid buffer (`<ch>_buf_q`, `<ch>_buf_vld_q`, `<ch>_skid_q`, `<ch>_skid_vld_q`, `<ch>_flop_rdy`, `<ch>_core_vld`) cleanly, and separate reset-free datapath `always @(posedge clk)` blocks from `rst_n` control `always @(posedge clk)` blocks. Verify `iverilog` + `vvp` PASS.
5. **Pass 4 — FSM & `case` Recovery**:
   - Replace `____state_*` + `one_hot_sel_*` + `concat_*` + `eq_*` predicates with `localparam` state encodings and an `always @(*)` `case (state_q)` next-state/enable block.
   - Replace `priority_sel_*` functions and bitmask OR-trees with `always @(*)` `case` statements.
   - **Verilog-2005 / `iverilog -Wall` Tip**: Inside `always @(*)`, reference scalar wires (`cmd_fill_c0..c3`) rather than unpacked arrays (`cmd_fill_color[0:3]`) to avoid `@* is sensitive to all words in array` warnings. Verify `iverilog` + `vvp` PASS.
6. **Pass 5 — Lane `generate` Deduplication & ROM/LUT Separation**:
   - Collapse identical multi-lane datapaths (e.g., 4x RGBA channels) into a `genvar` + `generate for` block.
   - Move large constant lookup tables (`literal_*[0:255]`) into a pure 1-to-1 `function` at the bottom of the module (no arithmetic inside `function`). Verify `iverilog` + `vvp` PASS.
7. **Pass 6 — Final Style, Lint & Equivalence Gate**:
   - Convert indentation to tabs, wrap lines to <= 100 columns, rename all `am_*` instances (`u_add_*`, `u_sub_*`, `u_mul_*`, `u_shl_*`), wrap intentional `.co()`/`.bo()` open pins with `/* verilator lint_off PINCONNECTEMPTY */` ... `lint_on`, and collect any intentional unused bits in `wire unused_ok = &{1'b0, ...};`.

---

## 5. Completion Criteria (All Must Pass — 0 Errors Required)

1. **XLS SSA Artifact Audit (`0` matches required)**:
   ```bash
   grep -nE "____state|one_hot_sel|one_hot_[0-9]|or_[0-9]|and_[0-9]|concat_[0-9]|ffi_|squeezed|priority_sel_" \
     <stage2_dir>/<block>/*.v
   # Must return 0 matches (exit code 1).
   ```
2. **Arithmetic Operator Isolation (`arith-lint = 0`)**:
   ```bash
   GPU_RTL_DIR=<stage2_dir> python3 plan/tools/arith-lint.py --list --top atg_<mod>
   ```
3. **Verilator Strict Lint + Yosys `holdreg`/`multiproc` (`0` warnings)**:
   ```bash
   GPU_RTL_DIR=<stage2_dir> tools/rtl-check.sh -n atg_<mod>
   verilator --lint-only -Wall -Iinclude --top-module atg_<mod> \
     <stage2_dir>/<block>/*.v <required library arith/*.v>
   # Only -Wno-SYNCASYNCNET -Wno-UNUSEDPARAM allowed if instantiating legacy hw_fifo.v;
   # zero warnings permitted in the refactored files themselves.
   ```
4. **Cycle-Exact Functional Equivalence (`iverilog -g2005 -Wall` 0 warnings + `PASS`)**:
   ```bash
   GPU_RTL_DIR=<stage2_dir> ./sim/run.sh atg_<mod>
   # Or direct unit TB:
   iverilog -g2005 -Wall -Iinclude -o /tmp/tb_<mod>.vvp \
     <tb.v> <stage2_dir>/<block>/*.v <required library arith/*.v> && \
   vvp /tmp/tb_<mod>.vvp
   sync
   ```
5. **Adversarial Readability Review (`APPROVE`)**:
   - Verify a senior RTL engineer can understand the module's protocol, pipeline latency, state transitions, and datapath in under 2 minutes without consulting `.opt.ir`.
6. **Commit**:
   ```bash
   sync
   git add <stage2_dir>/<block>/
   git commit -m WIP
   ```

## 6. Forbidden Anti-Patterns
- Changing pipeline latency, skid-buffer semantics, or handshake timing during refactoring (functional behavior must remain 100% cycle-exact).
- Introducing bare `+`, `-`, `*`, `/`, `%`, or variable shifts `<<`/`>>`/`>>>` outside `rtl/library/` (`arith-lint` must remain 0).
- Hiding arithmetic or `for` loops inside `function` blocks.
- Leaving `____state_*`, `one_hot_sel_*`, `or_*`, `ffi_*`, or `*_squeezed*` names behind.
- Running `sim`, `iverilog`, or `verilator` without a trailing `sync`.

---

### Stage 2 Addendum A: AMBA NoC Wrapper Reference Skeleton

```verilog
/*
 * atg_<mod>_amb_wrap: XLS chan<AmbReq>/chan<AmbRsp> <-> Lumiere AMB Client Bridge
 *   - Unpacks XLS MSB-first struct / LSB-first array packing
 *   - Protects no-backpressure RTL rsp_valid via hw_fifo + credit counter
 *   - Supports LINE_BYTES=32 (native) and LINE_BYTES=64 (half-line adapter)
 */
`timescale 1ns / 1ps
`default_nettype none

module atg_<mod>_amb_wrap #(
	parameter integer LINE_BYTES       = 64,
	parameter integer LINE_SHIFT       = 6,
	parameter integer OUTSTANDING_LOG2 = 4   /* MAX_OUTSTANDING = 16 */
) (
	input  wire clk,
	input  wire rst_n,
	/* XLS Core Streaming Channels */
	input  wire [324:0] xls_amb_req_dat,
	input  wire         xls_amb_req_vld,
	output wire         xls_amb_req_rdy,
	output wire [265:0] xls_amb_rsp_dat,
	output wire         xls_amb_rsp_vld,
	input  wire         xls_amb_rsp_rdy,
	/* Lumiere Standard AMB Client Port (rsp has NO ready!) */
	output wire                        amb_req_valid,
	input  wire                        amb_req_ready,
	output wire                        amb_req_write,
	output wire [32-LINE_SHIFT-1:0]    amb_req_line,
	output wire [LINE_BYTES-1:0]       amb_req_be,
	output wire [LINE_BYTES*8-1:0]     amb_req_wdata,
	output wire [7:0]                  amb_req_tag,
	output wire                        amb_req_chk,
	input  wire                        amb_rsp_valid,
	input  wire                        amb_rsp_write,
	input  wire [7:0]                  amb_rsp_tag,
	input  wire [LINE_BYTES*8-1:0]     amb_rsp_rdata,
	input  wire                        amb_rsp_error
);
	/* 1. XLS AmbReq (325b) exact bit unpack:
	 *    [324]=write, [323:297]=line(27b), [296:265]=be(32b),
	 *    [264:9]=wdata(256b, wdata[0]=LSB), [8:1]=tag(8b), [0]=chk
	 * 2. Credit guard (using hw_add/hw_sub — NO bare +/-):
	 *    credit_ok = (inflight_cnt < (1 << OUTSTANDING_LOG2));
	 *    amb_req_valid   = xls_amb_req_vld && credit_ok;
	 *    xls_amb_req_rdy = amb_req_ready   && credit_ok;
	 * 3. No-backpressure response absorption FIFO:
	 *    hw_fifo #(.W(266), .DEPTH_LOG2(OUTSTANDING_LOG2)) u_rsp_fifo (...);
	 *    XLS AmbRsp (266b): {rsp_write, rsp_tag, rdata_256b, rsp_error}
	 */
endmodule

`default_nettype wire
```

### Stage 2 Completion Report Format

```markdown
### Stage 2 XLS-to-RTL & Human-Readable Summary: `<MOD>`
- **XLS Archetype**: `fn` / `proc` / `NoC chan proc + wrap`
- **Generated Files**: `<list>`
- **Arithmetic & Library Modules**: `<am_* list>`, `MAX_OUTSTANDING = <N>`
- **Line Count**: `<base_raw>` -> `<hr_final>` lines
- **XLS Artifact Check**: `0` matches (`____state`, `one_hot_sel`, `ffi_`, `*_squeezed*`, etc.)
- **Equivalence & Lint**: `check_ir_equivalence_main` (`PASS`), `arith-lint = 0`, `Verilator -Wall = 0 warnings`, `iverilog -g2005 -Wall = 0 warnings`
- **Cycle-Exact Sim**: `<TB_NAME>` (`<N>` tests, `0` errors)
- **Interface Contract**: Class E (`valid/ready`) / Class F (`LAT = <N>`)
- **Key HR Transformations**: <list of Pass 1-6 patterns>
```
