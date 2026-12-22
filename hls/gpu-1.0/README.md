# Lumiere GPU Google XLS (DSLX) Functional Models (`hls/gpu-1.0/`)

Google XLS (DSLX) functional and cycle-level reference models for Lumiere GPU.

## Toolchain

- Installed at `/home/awe/tools/xls` (`v0.0.0-11549-g6b2aa64ce`, Linux x64 release)
- Tools: `interpreter_main`, `parse_and_typecheck_dslx_main`, `ir_converter_main`, `opt_main`, `codegen_main`, `dslx_fmt`

## Usage

```bash
# Run all DSLX #[test] unit tests
./hls/run.sh test

# Run tests for a specific block
./hls/run.sh test hls/gpu-1.0/fmt

# Convert DSLX to IR, optimize, and generate Verilog
./hls/run.sh codegen hls/gpu-1.0/fmt/fmt.x fmt_unorm8_to_fp32 combinational
```

## Directory Layout

- `common/` — Shared constants, packet/command definitions, FP32/FP16 & arithmetic helpers
- `fmt/` — Pixel format conversion & sRGB/linear helpers
- `vf/` — Vertex Fetch
- `rx/` — Rasterizer & triangle setup
- `su/` — Shader Unit (GSI-1 ALU/SFU/control)
- `tu/` — Texture Unit (addressing, filtering, format decode)
- `rop/` — Raster Operations (depth/stencil, alpha blend, color format)
- `blt/` — 2D Blitter / Clear / Copy
- `mc/` — Memory Controller / arbitration
- `mmu/` — Memory Management Unit (page walk, TLB)
- `cp/` — Command Processor (ring buffer, packet decode)
- `dc/` — Display Controller (CRTC timing, scanout, PQ LUT)
- `fabric/` — NoC / Crossbar interconnect
- `top/` — Top-level GPU tile/pipeline integration
