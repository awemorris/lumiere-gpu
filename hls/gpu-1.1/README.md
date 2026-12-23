# Lumiere GPU Google XLS (DSLX) Functional Models (`hls/gpu-1.1/`)

Google XLS (DSLX) functional and cycle-level reference models for Lumiere GPU (GHCI 1.1 / Vulkan 1.3, including all mandatory and optional Vulkan 1.1–1.3 features: 8/16-bit Storage, Shader Int8, Int64 Atomics, Integer Dot Product, ASTC LDR/HDR, Sampler Minmax, Sampler Y'CbCr, Inline Uniform Block, Multiview, Protected Memory, and Vulkan Memory Model).

## Toolchain

- Installed at `/home/awe/tools/xls` (`v0.0.0-11549-g6b2aa64ce`, Linux x64 release)
- Tools: `interpreter_main`, `parse_and_typecheck_dslx_main`, `ir_converter_main`, `opt_main`, `codegen_main`, `dslx_fmt`

## Usage

```bash
# Typecheck all GHCI 1.1 DSLX files
./hls/run.sh typecheck hls/gpu-1.1

# Run all GHCI 1.1 DSLX #[test] unit tests
./hls/run.sh test hls/gpu-1.1

# Run tests for a specific block
./hls/run.sh test hls/gpu-1.1/cp

# Convert DSLX to IR, optimize, and generate Verilog
./hls/run.sh codegen hls/gpu-1.1/fmt/fmt.x fmt_unorm8_to_fp32 combinational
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
