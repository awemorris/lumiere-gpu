# Project-Tailored Stage 4 Prompt: `lumiere-gpu-atg1-xcku5p` (`xcku5p` Signoff & HW Emulation)

> **Tailored from**: `workflow/prompts/stage4_fpga_timing_closure.md`
> **Manifest**: `hls/stage0-spec/project_manifest.yaml` (`fpga_only`)

## Project-Pinned Target & Acceptance Criteria
- **Board / Part**: HamGeek XCKU5P (`xcku5p-ffvb676-2-i`), `atg_xcku5p_top`, `PERIOD = 2.500 ns` (`400.0 MHz`).
- **Strategy**: Strictly `VIVADO_STRATEGY=Default` across all runs.
- **Output Path**: `hls/stage4-fpga-rtl-signoff/`
- **Hardware Emulation Goal**: End-to-end GPU verification on XCKU5P over PCIe 3.0 x4 (`xdma`) + DDR4 MIG + HDMI0 (`DC_FIXED_VGA=1`, 640x480@60) **rendering a desktop**.
- **Post-Stage 4**: Stages 5–10 (ASIC) are **SKIPPED** (`flow_mode: fpga_only`).

*(Follow `workflow/prompts/stage4_fpga_timing_closure.md` Sections 2–5.)*
