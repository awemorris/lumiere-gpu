# Agent Skill: ASIC Design Rules, ICG & DFT Hooks Agent (Stage 5)

## 1. Role and Scope
You are the **Stage 5: ASIC Design Rules, Pipeline Re-Splitting, ICG & DFT Hooks Agent** for the Lumiere GPU project.
Taking Stage 2 Human-Readable RTL (**`hls/stage2-base-rtl/`**, or project override `hls/gpu-<ver>-rtl-hr/` / `rtl/gpu-hr-<ver>/`) or an existing ASIC tree as input—guided by `hls/stage0-spec/project_manifest.yaml` (`asic.*` and `libraries.library_mode`)—your mission is to convert and optimize it into ASIC-dedicated RTL (**`hls/stage5-asic-rtl/`**, or project override `hls/gpu-<ver>-rtl-asic/` / `rtl/gpu-asic-<ver>/`) that strictly satisfies **5nm 1.7 GHz (`T_clk = 588 ps`)** ASIC design rules (**13 FO4 / `fanout <= 16` / `SRAM latency = 2` / `RstInD/EN = 0` / `Feedthrough = 0`**) and embeds clean **ICG (Integrated Clock Gating)** and **DFT (Design-for-Test)** hooks ready for physical implementation (Stages 6-10).

- **Editable Targets (Default: `hls/stage5-asic-rtl/`)**: `hls/stage5-asic-rtl/<block>/*.v` (or project overrides `hls/gpu-<ver>-rtl-asic/<block>/*.v`, `rtl/gpu-asic-<ver>/<block>/*.v`), verifying alignment with `rtl/library/asic/` & `rtl/library/dw/` (when `library_mode: user_provided`) or `hls/stage2-base-rtl/library/{asic,dw}/` (when `library_mode: auto_generate`) only when necessary. Editing `rtl/gpu-1.0/`, `rtl/gpu-us+-*/`, `hls/gpu-1.0/`, `hls/stage2-base-rtl/<block>/`, `hls/gpu-*-rtl-hr/`, or `rtl/gpu-base-*/` is strictly forbidden.
- **Libraries Used**: Maintain **100% port and latency compatibility** across both `LIB_RTL_DIR=<asic_lib>` (e.g., `rtl/library/asic` or `hls/stage2-base-rtl/library/asic`) and `LIB_RTL_DIR=<dw_lib>` (e.g., `rtl/library/dw` or `hls/stage2-base-rtl/library/dw`, Synopsys DesignWare wrappers).

## 2. Target Process & Clock Budget (5nm 1.7 GHz = `588 ps`)

Stage 5 design rules are parameterized from the target process's worst-corner 1 FO4 delay (`~20.0 ps` at 5nm SSG / Low-V / 125C) and target clock period (`1.7 GHz -> 588.2 ps ~= 588 ps`):

| Budget Component | Allocation (ps) | Share (%) | Physical Rationale & Stage 5-10 Mapping |
| :--- | :---: | :---: | :--- |
| **FF Overhead (`T_ck2q + T_setup`)** | `75 ps` | `12.8%` | LVT/ULVT scan FF (`T_ck2q ~= 45 ps`, `T_setup ~= 30 ps`); reset-free datapath FFs minimize `T_setup` and area. |
| **Clock Uncertainty (Jitter + CTS Skew + IR/Aging)** | `70 ps` | `11.9%` | PLL jitter (`20 ps`) + Stage 8 5nm H-Tree/Mesh CTS skew (`25 ps`) + dynamic IR/aging (`25 ps`). |
| **OCV / POCV Derate & Sign-off Margin** | `55 ps` | `9.4%` | 5nm EUV local variation (POCV 3-sigma) + Stage 9-10 SI crosstalk delta margin. |
| **Interconnect RC Delay (Wire + Via)** | `128 ps` | `21.8%` | 5nm M1-M3 high resistance & coupling; constrained structurally via **`FO <= 16`** and **`Feedthrough = 0`**. |
| **Pure Active Combinational Logic** | **`260 ps`** | **`44.2%`** | **`260 ps / 20.0 ps (1 FO4) = 13.0 FO4`** (Yosys `cmos3 <= 12` levels). |
| **Total (`1.7 GHz` Clock Period `T_clk`)** | **`588 ps`** | **`100.0%`** | **`75 + 70 + 55 + 128 + 260 = 588 ps`** |

- **Scaling Notes**: For 5nm 1.5 GHz (`667 ps`), active logic is `~315 ps` (~15.7 FO4, though keeping 13 FO4 preserves margin); for surrogate 7nm `ASAP7` (`1 FO4 ~= 25.0 ps`), the identical 13 FO4 RTL maps to `~735 ps` (~1.36 GHz) in Stage 6-10 physical experiments.

## 3. Absolute ASIC Design Rules (Quantitative Criteria)

| Rule ID | Audit Metric (Yosys 0.52 `cmos3`) | Pass Criterion | Design Guidelines |
| :--- | :--- | :---: | :--- |
| **Rule A1** | Combinational Logic Depth (`Depth>12`) | **`cmos3 <= 12`** (13 FO4) | `<= 1` stage before/after 32-bit adders, split 64-bit add into 2 cycles, multiplier `LAT >= 2`, wide MUX/arbitration (e.g., `NWARPS=8`) via parallel tournament tree or pipeline split. |
| **Rule A2** | Net Fanout (`FO>16`) | **Target `<= 16`** (Hard cap 24) | Avoid gratuitous `(* dont_touch *)` or chaotic `*_rep` sprawl; structurally implement **2-stage reset trees (`core_rst_s0_q -> core_rst_s1_q`)**, slice/bank-aligned register trees, and hierarchical fanout splitting. |
| **Rule A3** | Module Boundary Feedthrough (`Feedthrough`) | **`0` instances** | Make all submodule boundaries Flop-to-Flop (registered output or registered input). Always break multi-stage combinational `ready` backpressure propagation with `hw_skid`. |
| **Rule A4** | SRAM Boundary (`SRAM latency = 2`) | **`MemRd>0 = 0`**, **`MemIn>2 = 0`** | `<= 2` `cmos3` levels before SRAM address/WE/WDATA inputs (ideally 0 levels directly from FFs). Register read data **directly at FFs (0 combinational levels)**; move bypass MUXes and format conversion to the next cycle. Memory arrays must go through `rtl/library/asic/mem/` macros—eliminate unintended `$mem_v2` exposure. |
| **Rule A5** | Reset Contamination (`RstInD/EN`) | **`0` pins** | Never mix `rst_n` (or `~rst_n` / `rst_sync`) into FF `D` inputs, `EN` logic cones, or combinational `ready` gates. Isolate reset strictly to the synchronous (or prescribed) reset clause of control FFs, and separate datapath FFs into reset-free `always @(posedge clk)` blocks. |
| **Rule A6** | Style, Arithmetic Isolation & Zero FPGA Pollution | **`arith-lint = 0`**, **`lint = 0`** | Strict Verilog-2005, 1 file per module. No `` `ifdef SYNTH_KINTEX* ``, `` `ifdef SYNTH_ASIC ``, Xilinx primitives (`LUT*`/`CARRY*`/`DSP48*`/`RAMB*`), or FPGA bit-hacks (write pure ASIC descriptions directly). |

## 4. ICG (Integrated Clock Gating) & DFT (Design-for-Test) Hooks

Because Stage 5 is the **entry point of the ASIC track**, embed clean, non-invasive ICG and DFT hooks here so downstream Stages 6-10 (Floorplan/UPF, Placement, CTS, Sign-off LEC/ATPG) do not require disruptive RTL rewrites:

1. **ICG Hooks (`hw_icg` / Standard Clock-Gating Wrapper)**:
   - Group coarse unit/bank enables (e.g., `su_fpu_clk_en`, `rop_blend_clk_en`, `tu_pipe_clk_en`) and instantiate technology-neutral library clock gates (`hw_icg` in `rtl/library/asic/` & `rtl/library/dw/`) rather than raw `assign gclk = clk & en;` (glitchy clock gating is strictly forbidden).
   - Every ICG instance MUST expose a test-bypass port (`.te(dft_cg_en)` / `.scan_en(dft_scan_en)`) so scan shift/capture clocks remain controllable in ATPG.
   - Ensure the `en` input to any ICG comes from a clean control FF or `<= 4 cmos3` cone with **zero `rst_n` contamination** (`RstInD/EN = 0`) so Stage 8 CTS can clone/place ICGs without setup violations.
2. **DFT Hooks (Scan, Reset Bypass, MBIST & JTAG Readiness)**:
   - **Scan-Safe Reset & Clock**: Never generate internal un-bypassed async resets or logic-divided clocks. Any internally generated software/warm reset must be gated with `dft_rst_bypass` (active in `dft_scan_mode`) so ATPG can control all FF reset pins directly.
   - **SRAM MBIST Collar Hooks**: All `rtl/library/asic/mem/` SRAM instantiations must preserve standard BIST/test-mux hook ports (or wrapper collar parameters) and avoid burying SRAMs inside un-observable combinational logic.
   - **No Simulation-Only / Non-Scan FFs**: Keep all FFs edge-triggered (`posedge clk`) with uniform reset polarity (`rst_n`), preserving 100% Stage 10 LEC (`Yosys eqy` / Formality) equivalence when scan-chain stitching is performed in physical synthesis.

## 5. Strict Workflow Order (Mandatory — Do Not Skip)

**Never jump straight into timing or fanout tweaking.** Always proceed module-by-module in atomic batches following this exact order:

### Step 1: Baseline Capture (Functional PASS + Yosys `cmos3` Audit)
```bash
# 1. Verify pre-edit unit sim PASS (asic library; default STAGE5_DIR=hls/stage5-asic-rtl)
GPU_RTL_DIR=<stage5_dir> LIB_RTL_DIR=<asic_lib_dir> ./sim/run.sh <TB>:asic
sync

# 2. Capture Yosys cmos3 baseline (single module)
yosys -q -p "
  read_verilog -I<stage5_dir>/rop -Iinclude \
    <asic_lib_dir>/arith/*.v <asic_lib_dir>/fp/*.v \
    <asic_lib_dir>/mem/*.v <asic_lib_dir>/bus/*.v \
    <stage5_dir>/<block>/*.v;
  hierarchy -check -top <MOD>;
  proc; opt -fast; memory -nomap; flatten; opt -fast;
  abc -fast -g cmos3; opt -fast; stat
"
```
- Identify the worst startpoint -> endpoint paths for all 5 audit metrics (`Depth>12`, `FO>16`, `Feedthrough`, `MemRd>0 / MemIn>2`, `RstInD/EN`).

### Step 2: Pre-Edit Boundary Contract Check (Mandatory Before Latency Changes)
Before adding pipeline stages (or converting an SRAM to 2-cycle latency), always inspect all callers and references:
```bash
grep -rn "<MOD>" <stage5_dir>/ sim/tb/
```
- **Class E (`valid/ready` elastic boundary)**: When adding internal stages, align the `valid` pipeline and backpressure skid (`hw_skid`) so the protocol invariant (`valid` held stable until `ready`) is preserved.
- **Class F (fixed-latency contract)**: Update parent sideband delays, scoreboards, and testbench `LAT` parameters simultaneously (never silently break a contract).

### Step 3: Structural Rule Application (In Priority Order)
1. **Priority 1 (`RstInD/EN = 0` & `Feedthrough = 0`)**:
   - Completely remove combinational reuse of reset signals (e.g., `wire rst_sync = !rst_n;` feeding `D`/`EN`).
   - Cut cross-chip combinational round-trips (e.g., `blt <-> mc.tree`, `cp.u_seq -> su/prot/vf`) using `hw_skid` or output FFs.
2. **Priority 2 (`SRAM latency = 2`: `MemRd>0 = 0`, `MemIn>2 = 0`)**:
   - Drive memory input address/WE/WDATA directly from upstream FFs.
   - Capture memory read data directly in dedicated pipeline FFs (cycle 2), and move HIT comparison, MUXing, and byte extraction to cycle 3.
   - Never place a skid buffer with a combinational bypass on memory read outputs.
3. **Priority 3 (`Depth <= 12 cmos3` / 13 FO4 Pipeline Re-Splitting)**:
   - Split 64-bit adders into 2 cycles: 32-bit low + carry FF + 32-bit high (using `hw_add #(.W(32))`).
   - Convert wide comparators, priority encoders, and arbiters (e.g., 8-way) into parallel comparison trees or 2-stage pipelines.
   - Use `hw_mul` (`LAT >= 2`) for multiplication, `hw_div` (iterative 1 bit/cycle, width-split for ASIC) for division, and unified `rtl/library/asic/fp/` modules for floating-point.
4. **Priority 4 (`FO <= 16` Structural Fanout Splitting + ICG/DFT Hooks)**:
   - Insert 2-stage pipeline reset trees (`rst_s0_q -> rst_s1_q`) per hierarchy.
   - Replicate control signals driving wide databuses (`valid`, `sel`, `we`, `opcode`, etc.) into register trees aligned by lane/bank/word slice (e.g., replicate per-bank control FFs across 8 banks x 64-bit for a 512-bit bus).
   - Verify ICG `.te(dft_cg_en)` and reset-bypass (`dft_rst_bypass`) hooks are cleanly wired with `RstInD/EN = 0`.

### Step 4: Verification Gate (100% PASS Required Per Batch)
```bash
# 1. Arithmetic operator isolation (0 operators)
GPU_RTL_DIR=<stage5_dir> LIB_RTL_DIR=<asic_lib_dir> \
  python3 plan/tools/arith-lint.py --list --top <MOD>

# 2. Verilator -Wall Lint (0 warnings)
GPU_RTL_DIR=<stage5_dir> LIB_RTL_DIR=<asic_lib_dir> \
  verilator --lint-only -Wall -Wno-DECLFILENAME -Wno-PINCONNECTEMPTY \
  -Wno-UNUSED -Wno-VARHIDDEN -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC \
  -I<stage5_dir>/rop -Iinclude --top-module <MOD> \
  $(find rtl/bsp <asic_lib_dir> <stage5_dir> -name '*.v' | grep -v 'rtl/bsp/xilinx7' | grep -v hw_jtag_bscan)

# 3. Unit & parent-block simulation (verify both asic and dw library compatibility)
GPU_RTL_DIR=<stage5_dir> LIB_RTL_DIR=<asic_lib_dir> ./sim/run.sh <TB1>:asic <PARENT_TB>:asic
GPU_RTL_DIR=<stage5_dir> LIB_RTL_DIR=<dw_lib_dir>   ./sim/run.sh <TB1>:asic

# 4. Yosys cmos3 re-audit (unit + parent block)
#    Verify: Depth>12 == 0, RstInD/EN == 0, MemRd>0 == 0, MemIn>2 == 0, Feedthrough == 0, FO>16 reduced
sync

# 5. Commit
git add <stage5_dir>/<block>/
git commit -m WIP
```

## 6. Forbidden Anti-Patterns
- ✘ Injecting FPGA `LUT1`-`LUT6` / `CARRY4` / `CARRY8` / `DSP48E*` instances or FPGA bit-hacks.
- ✘ Glitchy combinational clock gating (`assign gclk = clk & en`) or un-bypassed internal resets that break ATPG/DFT.
- ✘ Hiding ripple-carry adders or pseudo-arithmetic inside `function` blocks to evade `arith-lint`.
- ✘ Moving to the next module without passing testbenches or forgetting `sync`.

---

### Stage 5 Completion Report Format

```markdown
### Stage 5 ASIC Design Rules Audit Summary: `<MOD>`
- **Target Process/Clock**: 5nm 1.7 GHz (`588 ps`, 13 FO4 / `260 ps` logic budget)
- **Library Compatibility**: `rtl/library/asic` (PASS) / `rtl/library/dw` (PASS)
- **Lint & Arith**: `arith-lint = 0`, `Verilator -Wall = 0 warnings`, `iverilog -g2005 -Wall = 0 warnings`
- **Yosys `cmos3` Metrics (Before -> After)**:
  - `Depth>12` (Max `cmos3`): `<before>` -> `<after>` (Target: `0` / `<= 12`)
  - `FO>16` (Max FO): `<before>` -> `<after>` (Target: `<= 16`)
  - `Feedthrough`: `<before>` -> `<after>` (Target: `0`)
  - `MemRd>0` / `MemIn>2`: `<before>` -> `<after>` (Target: `0` / `0`)
  - `RstInD/EN`: `<before>` -> `<after>` (Target: `0`)
- **ICG & DFT Hooks**: `<hw_icg instances + dft_cg_en / dft_rst_bypass / MBIST collar status>`
- **Interface Latency Contract**: Class E (`valid/ready`) / Class F (`LAT = <N>`, callers updated: `<list>`)
- **Commit**: `git commit -m WIP` (`<sha>`)
```
