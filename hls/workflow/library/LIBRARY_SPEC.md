# Generic Hardware Library Specification (`hw_*` Catalog)

This directory (`workflow/library/`) provides target-classified, Verilog-2005-compliant hardware primitives using the project-agnostic **`hw_*`** naming convention. Projects select or override these primitives via `libraries.component_map` in `hls/stage0-spec/project_manifest.yaml`.

---

## 1. Directory Classification by Target

| Target Directory | Description | Macro / Synthesis Defines |
| :--- | :--- | :--- |
| `common/{arith,bus,mem,fp}/` | Technology-neutral Verilog-2005 behavioral & structural baseline | *(none)* |
| `fpga/ultrascale_plus/{arith,bus,mem,fp}/` | Xilinx UltraScale+ optimized (`DSP48E2`, `CARRY8`, `RAMB36E2`, `LUTRAM`) | `-DSYNTH_KINTEX_ULTRASCALE` / `-DSYNTH_ZYNQ_ULTRASCALE` |
| `fpga/xilinx7/{arith,bus,mem,fp}/` | Xilinx 7-Series optimized (`DSP48E1`, `CARRY4`, `RAMB36E1`, `SLICEM`) | `-DSYNTH_KINTEX7` |
| `asic/{arith,bus,mem,fp}/` | ASIC-rule-compliant (`13 FO4`, `FO<=16`, `SRAM lat=2`, `hw_icg`) | `-DSYNTH_ASIC` |
| `dw/{arith,bus,mem,fp}/` | Synopsys DesignWare wrappers (`DW01_*`, `DW02_*`, `DW_div_pipe`, etc.) | `-DSYNTH_DW` |

---

## 2. Canonical `hw_*` Component Catalog

### 2.1 Integer Arithmetic (`arith/`)

| Module | Category | Key Parameters | Ports | Role / Notes |
| :--- | :--- | :--- | :--- | :--- |
| **`hw_add`** | Adder | `W=32`, `USE_DSP=0` | `a[W]`, `b[W]`, `ci` -> `s[W]`, `co` | Combinational carry-in/carry-out adder (`{co, s} = a + b + ci`). |
| **`hw_sub`** | Subtractor | `W=32`, `USE_DSP=0` | `a[W]`, `b[W]`, `bi` -> `d[W]`, `bo` | Combinational borrow-in/borrow-out subtractor (`d = a - b - bi`). |
| **`hw_addsub`** | Add/Sub | `W=32`, `USE_DSP=0` | `a[W]`, `b[W]`, `sub` -> `s[W]`, `co` | Dynamic add/subtract (`sub=0`: `a+b`, `sub=1`: `a-b`). |
| **`hw_shift`** | Barrel Shifter | `W=32`, `SW=5`, `DIR=0`, `USE_DSP=0` | `a[W]`, `amt[SW]`, `left`, `arith` -> `y[W]` | Combinational logical/arithmetic shifter (`DIR=0` dynamic, `1` right, `2` left). |
| **`hw_mul`** | Multiplier | `AW=18`, `BW=18`, `SIGNED=0`, `LAT=0` | `clk`, `en`, `a[AW]`, `b[BW]` -> `p[AW+BW]` | Combinational (`LAT=0`) or pipelined (`LAT>=1`) multiplier. |
| **`hw_div`** | Divider | `W=32`, `CW=6` | `clk`, `rst_n`, `start`, `a[W]`, `b[W]` -> `busy`, `done`, `q[W]`, `r[W]` | Multi-cycle iterative integer divider (`q = a/b`, `r = a%b`). |
| **`hw_msb`** | Priority Enc. | `W=32`, `SW=5` | `a[W]` -> `n[SW]`, `nz` | Leading-one / MSB index detector (`nz=1` when `a != 0`). |
| **`hw_dot`** | Dot Product | `AW=24`, `BW=24`, `CW=48`, `PW=48`, `SIGNED=1`, `LAT=3`, `SUB1=0` | `clk`, `en`, `a0`, `b0`, `a1`, `b1`, `c` -> `p[PW]` | 2-lane multiply-accumulate (`a0*b0 +/- a1*b1 + c`). |

### 2.2 Bus, Elastic Handshake, CDC & Clocking (`bus/`)

| Module | Category | Key Parameters | Ports | Role / Notes |
| :--- | :--- | :--- | :--- | :--- |
| **`hw_skid`** | Skid Buffer | `W=32`, `WIDTH=W`, `RST_DATA=1` | `clk`, `rst_n`, `in_{valid,ready,data}`, `out_{valid,ready,data}` | 2-entry elastic `valid/ready` register slice (breaks combinational ready/valid paths). |
| **`hw_fifo`** | Sync FIFO | `W=8`, `DEPTH_LOG2=2` | `clk`, `rst_n`, `in_{valid,ready,data}`, `out_{valid,ready,data}`, `count` | Synchronous `valid/ready` FIFO (`2^DEPTH_LOG2` entries). |
| **`hw_afifo`** | Async FIFO | `W=8`, `DEPTH_LOG2=3` | `w_{clk,rst_n,valid,ready,data}`, `r_{clk,rst_n,valid,ready,data}` | Dual-clock Gray-coded CDC FIFO. |
| **`hw_sync`** | Synchronizer | `W=1`, `RESET_VALUE=0` | `clk`, `rst_n`, `d[W]` -> `q[W]` | 2-FF CDC synchronizer for single/multi-bit control signals. |
| **`hw_icg`** | Clock Gate | *(none)* | `clk`, `en`, `te` -> `gclk` | ASIC glitch-free latch-based ICG with DFT test-enable bypass (`.te(dft_cg_en)`). |

### 2.3 Memory Primitives (`mem/`)

| Module | Category | Key Parameters | Ports | Role / Notes |
| :--- | :--- | :--- | :--- | :--- |
| **`hw_ram_block`** *(role: `hw_ram_1r1w`)* | Block SRAM | `W=32`, `ADDR_W=8`, `DEPTH=1<<ADDR_W` | `clk`, `ena`, `wea`, `addra`, `dina`, `enb`, `addrb` -> `doutb` | Simple Dual-Port (1R1W) synchronous block RAM (FPGA BRAM / ASIC SRAM). |
| **`hw_ram_dist`** | Dist RAM | `W=32`, `ADDR_W=5`, `DEPTH=1<<ADDR_W`, `PIPE=0` | `clk`, `we`, `waddr`, `wdata`, `raddr` -> `rdata` | Small distributed RAM / register file (`PIPE=0` async read, `PIPE=1` sync read). |

### 2.4 Floating-Point Units (`fp/`)

| Module | Category | Key Parameters | Ports | Role / Notes |
| :--- | :--- | :--- | :--- | :--- |
| **`hw_fp_add`** | FP32 Add/Sub | `LAT=4` | `clk`, `rst_n`, `i_valid`, `i_a[32]`, `i_b[32]`, `i_sub` -> `o_valid`, `o_r[32]` | IEEE-754 single-precision pipelined adder/subtractor. |
| **`hw_fp_mul`** | FP32 Mul | `LAT=4` | `clk`, `rst_n`, `i_valid`, `i_a[32]`, `i_b[32]` -> `o_valid`, `o_r[32]` | IEEE-754 single-precision pipelined multiplier. |
| **`hw_fp_fma`** | FP32 FMA | `TW=16`, `LAT=10` | `clk`, `rst_n`, `i_vld`, `i_tag`, `i_a`, `i_b`, `c_{vld,tag,val}`, `rm`, `noc` -> `r_{vld,tag,val}`, `o_busy` | Tagged IEEE-754 fused multiply-add (`a * b + c`). |
| **`hw_fp_div`** | FP32 Div | *(none)* | `clk`, `rst_n`, `i_start`, `i_a[32]`, `i_b[32]` -> `busy`, `o_done`, `o_r[32]` | Multi-cycle IEEE-754 single-precision divider. |

---

## 3. Mapping via `project_manifest.yaml` (`libraries.component_map`)

In `hls/stage0-spec/project_manifest.yaml`, each canonical `hw_*` component can be mapped to either:
1. A **`workflow/library/<target>/hw_*.v`** implementation (default generic naming), or
2. A **`user_provided`** module name and file path (e.g., `am_add` in `rtl/library/arith/am_add.v`).

Tools (`xls-arith-rewrite.py`, `xls-noc-wrap-gen.py`) default to `--prefix hw_` and can be configured via `--prefix am_` (or per-component map) when integrating into projects with custom naming conventions.
