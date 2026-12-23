# Project-Tailored Stage 2 Prompt: `lumiere-gpu-atg1-xcku5p`

> **Tailored from**: `workflow/prompts/stage2_xls_to_rtl_hr.md`
> **Manifest**: `hls/stage0-spec/project_manifest.yaml`

## Project-Pinned Parameters
- **Output Path**: `hls/stage2-base-rtl/`
- **Library Mode**: `user_provided` pointing to `workflow/library/common/` and `workflow/library/fpga/ultrascale_plus/` (`--prefix hw_` for `xls-arith-rewrite.py` and `xls-noc-wrap-gen.py`).
- **NoC Wrapper Spec**: `lumiere_amba_noc` (`atg_mc_ring` + `DC` `ROOT_CLIENT`), `LINE_BYTES = 64`, `PA_BITS = 40`, `MAX_OUTSTANDING = 8`. Wrap every `AmbRsp` channel with `hw_fifo` + credit counter (`atg_<mod>_amb_wrap.v`).
- **External Macros**: Attach `hw_fp_*`, `hw_div`, `hw_mul` (`LAT >= 2`), and `hw_ram_block` (`latency=2`, `--io_constraints="<req>:send:<resp>:recv:2:2"`) in `atg_<mod>.v`.
- **Mandatory Gates**: `check_ir_equivalence_main`, `arith-lint = 0`, `Verilator -Wall` 0 warnings, cycle-exact `iverilog` (`-g2005`) sim PASS.

*(Follow all rules and passes in `workflow/prompts/stage2_xls_to_rtl_hr.md`.)*
