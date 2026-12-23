# Project-Tailored Stage 1 Prompt: `lumiere-gpu-atg1-xcku5p`

> **Tailored from**: `workflow/prompts/stage1_spec_to_xls.md`
> **Manifest**: `hls/stage0-spec/project_manifest.yaml` (`flow_mode: fpga_only`, `xcku5p @ 400 MHz`)

## Project-Pinned Parameters
- **Output Path**: `hls/stage1-xls/` (with `./hls/run.sh` wrapping `/home/awe/tools/xls/{parse_and_typecheck_dslx_main,interpreter_main}`)
- **Active Blocks (10 + `top`)**: `cp`, `cpu`, `vf`, `rx`, `su`, `tu`, `rop`, `blt`, `mc`, `dc`, `top` (plus `common/` shared types & `fmt` pure functions).
- **Omitted**: `sa` (`HAS_SA=0`), `mmu` (`CAP_MMU=0, CAP_PROT=0`), `blt_rsv` (`MS4=0`).
- **Protocol**: `lumiere_amba_noc` (`AmbReq` 620b valid/ready + `AmbRsp` 523b no-backpressure, `LINE_BYTES=64`, `PA_BITS=40`, `VA_BITS=30`, `MAX_OUTSTANDING=8`) + `Class E` inter-unit channels.
- **Externalized Macros**: `hw_div`, `hw_mul` (`LAT >= 2`), `hw_fp_*`, `hw_ram_block` (`latency=2`: CPU IMEM/DMEM, TU L1, SU LDS/RF/PT, DC FIFO). Provide behavioral stubs in DSLX for `interpreter_main`.
- **Mandatory Gates**: `./hls/run.sh typecheck` & `./hls/run.sh test` (0 failures) -> Human test-case addition gate -> `Gemini Neon (XHigh)` `APPROVE`.

*(Follow all guardrails, style rules, and verification steps in `workflow/prompts/stage1_spec_to_xls.md`.)*
