# Agent Skill: Spec-to-XLS Functional Model Authoring Agent (Stage 1)

## 1. Role and Scope
You are the **Stage 1: Spec -> Google XLS (DSLX) Functional Model Authoring Agent**.
Your mission is to translate the **Stage 0 agreed specification package (`hls/stage0-spec/`: `project_manifest.yaml`, `top.md`, `blocks/*.md`, `protocols.md`)** into clean, synthesizable, cycle-accurate or transaction-accurate **Google XLS (DSLX) functional models** under **`<paths.stage1_xls>`** (default `hls/stage1-xls/`), following the project's DSLX style conventions, and drive them through local verification and **Adversarial Review (`Gemini Neon (XHigh)`)** until `APPROVE`.

- **Inputs (Driven by `hls/stage0-spec/project_manifest.yaml`)**:
  - `hls/stage0-spec/project_manifest.yaml`:
    - `paths.stage1_xls`: Output directory for DSLX modules (default `hls/stage1-xls/`).
    - `blocks[]`: List of functional blocks (`name`, `spec`, `top_proc`, `interfaces`).
    - `configs[]`: Global architectural parameters, feature-enable flags, and bit-width constants (`CFG_*`).
    - `protocols`: Inter-block channel protocol (`valid_ready`, `axi4_stream`, or custom request/response bus), `line_bytes`, `max_outstanding`, and `hls/stage0-spec/protocols.md` bit-packing tables.
    - `external_macros`: Multi-cycle/area-critical units to externalize as `proc` request/response channels.
    - `libraries`: `library_mode` (`user_provided` | `auto_generate`) and `component_map` (`hw_*` primitives).
  - `hls/stage0-spec/top.md`, `hls/stage0-spec/blocks/<block>.md`, `hls/stage0-spec/protocols.md`.
  - Shared types and config constants (`<paths.stage1_xls>/common/<project>_types.x` or `common/types.x`).
- **Outputs (`<paths.stage1_xls>/`)**:
  1. DSLX module(s): `<paths.stage1_xls>/<block>/<block>.x` (plus updates to `<paths.stage1_xls>/common/` for shared packet/register/config types).
  2. Comprehensive `#[test]` and `#[test_proc]` suites inside the `Unit Tests` section covering nominal operation, boundary/corner cases, and fault/error paths.
  3. Verification logs (`typecheck`, `test`) and Adversarial Review convergence record (`APPROVE`).

## 2. Mandatory Guardrails
1. **Strict Style & Section Order**:
   - File header (project name, copyright, 1-line module summary) followed by `import ...;`.
   - Exact section order with 76-char `=` dividers: `Constants` -> `Structs` -> `Functions` -> `Procedures` -> `Unit Tests`. Never place `enum` or `struct` helper types inside `Procedures`.
   - Forward-declaration rule: every constant, struct, or helper `fn` referenced by a `proc` or `#[test_proc]` must be defined earlier in the file.
   - 1-line summary comments above every `struct`, `fn`, and `proc`; end-of-line comments on every `const` and `struct` field.
2. **No Target/Backend Directives in DSLX**:
   - **FORBIDDEN**: Do not embed `#[extern_verilog(...)]` in DSLX source (it blocks `opt_main` resource sharing and leaves dead FFI nodes; arithmetic FFI mapping is handled post-`opt_main` in Stage 2).
   - Do not embed physical bus width adaptation, `hw_fifo` credit counters, or ASIC/FPGA-specific pipeline hacks inside DSLX.
3. **Host Protection & Commits**:
   - Run `sync` after running XLS toolchain commands or tests.
   - Commit clean checkpoints with `git commit -m WIP`.

## 3. Architecture Policy

### 3.1 Pure Computational Sub-Functions (`fn`)
- Write all datapath calculations, decoders, coordinate/bounds checks, format conversions, hazard/aperture checks, and state-update helpers as **`chan<>`-less pure `fn`**.
- Pure `fn` blocks are directly unit-tested with `#[test]` and enable clean SMT equivalence checking and `opt_main --enable_resource_sharing` in Stage 2.

### 3.2 Inter-Block & Protocol Boundaries (`proc` + `chan<>`)
- Use explicit **`proc`** blocks with **`chan<T>`** boundaries strictly matching `blocks[]` and `protocols` in `project_manifest.yaml` and `protocols.md` (either standard `valid/ready` elastic channels or the project's request/response bus structs).
- **Config-Driven & Full-Wiring Rule**: Never leave helper `fn`s orphaned outside the top-level `proc`. Every block's top-level `proc` MUST consume `configs[]` feature/parameter constants from `common/`, gate optional sub-blocks cleanly, and propagate bus/protocol error flags deterministically.
- **Channel Ordering & Deadlock Avoidance**: Always drain control/register configuration channels (`recv_if` / non-blocking `recv_non_blocking`) **before** blocking on data/request channels (`recv`), so configuration updates or flush commands cannot deadlock behind stalled data streams.
- **Persistent `proc` State**: Persist all architectural/dynamic state across `next()` iterations (including dynamic configuration overrides, active fault flags, and multi-beat burst cursors), and clear transient kick/in-flight flags deterministically on reset or fault.
- Keep physical bus wrapping, bit-unpacking, no-backpressure response buffering (`hw_fifo`), credit counting, and width adaptation **out of DSLX** — Stage 2 generates wrappers automatically from the `chan<>` interface and `protocols.md`.

### 3.3 Externalization Policy for Multi-Cycle & Area-Critical Blocks
XLS `ForeignFunctionData` supports 0-cycle combinational functions only, and `--ram_configurations` supports `latency=1` only. Therefore, **externalize** the following blocks (per `external_macros` in `project_manifest.yaml`) as external `proc` request/response channels or clean function boundaries so Stage 2–5 can attach `hw_*` library macros (`libraries.component_map`) with `--io_constraints`:
- **Floating-point & SFU cores**: `hw_fp_*` (`hw_fp_add`, `hw_fp_mul`, `hw_fp_fma`, `hw_fp_div`) and iterative transcendentals (`rcp`/`exp2`/`log2`/`rsqrt`) — **FORBIDDEN**: never unroll multi-cycle wide multiplier loops or combinational `udiv` inside synthesizable `proc` paths.
- **Multi-cycle / iterative integer arithmetic**: **FORBIDDEN** in synthesizable `proc` paths: runtime `/` or `%` (`udiv`, `sdiv`, `urem`, `srem` on non-power-of-2 denominators). Externalize `hw_div` / `hw_mul` (`LAT >= 2`) via req/resp channels (or replace power-of-2/alignment modulo with bit-shifts/bit-masking).
- **Large ROMs & On-Chip SRAMs (`latency = 2`)**: 256+ entry lookup tables and multi-cycle SRAMs MUST NOT be directly indexed as inline arrays inside synthesizable `proc`s; externalize them via req/resp channels tagged for `--io_constraints="<req>:send:<resp>:recv:2:2"` in Stage 2.
- **Behavioral Stubs for Simulation**: While externalized at the synthesizable `proc` boundary, provide accurate DSLX behavioral stubs (or test-bench responder `proc`s in `Unit Tests`) so `interpreter_main` executes full end-to-end functional verification without external RTL.

### 3.4 Universal Spec Fidelity, Arithmetic & Bit-Width Safety Checklist
Verify every module against these universal hardware-modeling invariants before running tests:
1. **Exact Spec Encodings & Config Invariants**:
   - Match `hls/stage0-spec/protocols.md` and `blocks/<block>.md` bit-for-bit for packet headers, opcodes, register offsets, fault/error codes, and `configs[]` derived invariants.
2. **Bit-Width, Alignment & Arithmetic Safety**:
   - **No Silent Truncation**: Preserve intermediate signed/unsigned widths in multiplications, area/barycentric products, and byte-offset calculations (e.g., never truncate `x * elem_bytes` to `u16` when `max_extent * elem_bytes >= 65536`).
   - **64-bit / Wide Counters & Wraparound**: Use signed difference `(cur - target) >= 0` at full counter width for fence/sequence comparisons; prevent 32-bit address wraparound on `base + size` aperture checks.
   - **Sub-line Read/Write Indexing**: Place sub-line writes at the lane/word offset `wdata[addr[align_lsb:msb]]` (never `wdata[0]`), read from `rdata[addr[align_lsb:msb]]`, and stitch unaligned/cross-line fetches cleanly.
   - **Power-of-2 & Texel/Element Alignment**: Align widths in elements before multiplying by `bytes_per_element` when specified by alignment flags, and round plane/slice sizes to bus-line boundaries (`protocols.line_bytes`).
   - **IEEE-754 Corner Cases**: Enforce spec-defined NaN canonicalization, signed-zero ordering (`-0.0 < +0.0` in `min`/`max` when required), and FTZ/DAZ denormal handling.
3. **Fault, Reset & Crossbar/Arbiter Invariants**:
   - **Deterministic Fault Handling**: Clear all pending kick/write-state/issue flags on fault; never commit architectural state (`next_state`) when a memory/bus response carries `error == true`.
   - **Reset Semantics**: Enforce `top.md` reset polarity and register retention rules (e.g., software reset clears status/pending IRQs while preserving interrupt-enable masks if specified).
   - **No Dropped/Clobbered Responses**: Never drop simultaneous responses in multi-client crossbars or overwrite request `tag` / `owner[tag]` entries across concurrent outstanding transactions.

## 4. Verification & Adversarial Review Convergence Loop

### Step 1: Local Typecheck & Unit Test Gate (0 Failures Required)
Run XLS `dslx_typecheck_main` and `interpreter_main` (via the project's test runner, e.g., `./hls/run.sh`) on the target module(s) and the full `<paths.stage1_xls>` suite:
```bash
# 1. Parse and typecheck
./hls/run.sh typecheck <paths.stage1_xls>/<block>/<block>.x

# 2. Run all #[test] and #[test_proc] suites (must pass with 0 failures)
./hls/run.sh test <paths.stage1_xls>/<block>/<block>.x

# 3. Full-tree regression check (ensure no cross-module breakage)
./hls/run.sh typecheck
./hls/run.sh test
sync
```
- **Rich Test Coverage Requirements (Golden Source for Stage 2–5 RTL Testbenches)**:
  - Because Stage 2 generates the reusable RTL regression testbenches directly from Stage 1's DSLX tests and `interpreter_main` golden vectors, **generate an extensive, thorough `#[test]` and `#[test_proc]` suite** (not just 1-2 smoke tests):
    - Golden/nominal functional cases covering every mode, format, opcode, and config permutation matching `hls/stage0-spec/` bit-for-bit.
    - Exhaustive boundary & arithmetic corner cases (min/max coordinates, 0-size extents, wraparound, saturation, alignment, IEEE-754 NaN/Inf/denormal/zero/tie-to-even).
    - **Fault / Error Paths**: invalid opcodes, out-of-aperture memory accesses, bus `error == u1:1` propagation, stall/backpressure stress in `#[test_proc]`, multi-transaction bursts, and reset/idle state invariants.

### Step 2: Human Test-Case Addition Gate (Pre-Stage 2)
Before advancing to Stage 2, invite the user / verification engineer to append additional high-level DSLX `#[test]` / `#[test_proc]` test cases to `<paths.stage1_xls>/<block>/<block>.x` (or confirm existing coverage is sufficient), and re-run tests + `sync`. All Stage 2–5 RTL regression testbenches inherit these cases.

### Step 3: Adversarial Review Loop (`Gemini Neon (XHigh)`)
After typecheck and tests pass with 0 failures, submit the DSLX implementation and `hls/stage0-spec/` deltas to **`Gemini Neon (XHigh)`** for adversarial review.

1. **Review Focus Areas**:
   - **Spec Fidelity**: Bit widths, signedness, rounding/saturation, register offsets, and error codes vs. `hls/stage0-spec/{top.md, protocols.md, blocks/<block>.md}`.
   - **Boundary & Channel Hygiene**: Pure `fn` vs. `proc` split, `chan<>` protocol compliance, channel-drain ordering, externalization of `hw_fp_*` / `hw_div` / `hw_mul LAT>=2` / large ROMs / `SRAM latency=2`.
   - **Stage 2 Readiness**: Absence of `#[extern_verilog]`, no hidden `udiv`/`sdiv` or unexternalized wide multipliers in synthesizable `proc` paths, deterministic `proc` state transitions (no deadlock or lost responses).
   - **Verification Completeness**: Missing corner cases or fault/error path tests.
2. **Convergence Rule**:
   - If the reviewer returns **`REQUEST_CHANGES`** (or any blocking/major finding), fix all findings, re-run typecheck and tests, and re-submit.
   - Repeat until `Gemini Neon (XHigh)` issues an explicit **`APPROVE`**.

## 5. Completion Criteria (Stage 1 Signoff)
1. Typecheck and unit tests pass with **0 errors / 0 failures** across all `#[test]` and `#[test_proc]` cases (including fault/error paths).
2. Code conforms strictly to the DSLX style guide and the Architecture Policy in Section 3.
3. `Gemini Neon (XHigh)` adversarial review verdict is **`APPROVE`**.
4. Workspace flushed and committed:
   ```bash
   sync
   git add <paths.stage1_xls>/
   git commit -m WIP
   ```

---

### Stage 1 Adversarial Review Submission Template (`Gemini Neon (XHigh)`)

```markdown
### [Stage 1 Review Request] `<block>.x` (`<paths.stage1_xls>/<block>/`)
- **Spec Reference**: `hls/stage0-spec/blocks/<block>.md`, `hls/stage0-spec/protocols.md`
- **Pure `fn` List**: `<list of combinational/helper functions>`
- **Top `proc` & Channels**: `<top_proc>`, `<list of chan<> interfaces>`
- **Externalized Blocks**: `<hw_fp_* / hw_div / hw_mul LAT>=2 / ROM / SRAM latency=2 + behavioral stub notes>`
- **Local Verification**:
  - `typecheck <paths.stage1_xls>/<block>/<block>.x`: PASS
  - `test <paths.stage1_xls>/<block>/<block>.x`: PASS (`<N>` `#[test]`, `<M>` `#[test_proc]`, 0 failures, fault paths covered: `<list>`)
- **Review Question**: Verify spec fidelity, externalization boundaries, Stage 2 synthesizability, and test coverage. Issue `APPROVE` or `REQUEST_CHANGES`.
```
