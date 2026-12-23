# Project-Tailored Stage 3 Prompt: `lumiere-gpu-atg1-xcku5p` (`xilinx_ultrascale_plus`)

> **Tailored from**: `workflow/prompts/stage3_fpga_lut6_and_partition.md`
> **Manifest**: `hls/stage0-spec/project_manifest.yaml` (`fpga_only`, `single_fpga`)

## Project-Pinned Target
- **Family**: `xilinx_ultrascale_plus` (`LUT6` O5+O6, `MUXF7`/`MUXF8`, `CARRY8`, `DSP48E2` 27x18/26x17, `RAM32M16`/`RAM64M8`/`SRL16E`, `RAMB18E2`/`RAMB36E2` `DO_REG=1`; avoid `URAM288` for async-reset/init RAM).
- **Part & Clock**: `xcku5p-ffvb676-2-i`, **`PERIOD = 2.500 ns` (`400.0 MHz`)**.
- **Mode**: `single_fpga` (multi-FPGA partitioning skipped).
- **Output Path**: `hls/stage3-fpga-rtl/`
- **Library**: `workflow/library/fpga/ultrascale_plus/` + `workflow/library/common/` (`hw_*`, `hw_skid #(.RST_DATA(0))`).
- **Mandatory OOC Gate**: Every active module (`cp`, `cpu`, `vf`, `rx`, `su`, `tu`, `rop`, `blt`, `mc`, `dc`) must achieve `OPT_WNS > 0.000` and `PLACE_WNS > 0.000` at `PERIOD=2.500`, `arith-lint = 0`, 0 `LUTAR-1`/`DPIR-2`/`SYNTH-6`.

*(Follow `workflow/prompts/stage3_fpga_lut6_and_partition.md` Sections 3, 5, and 6.)*
