# sim/archive

Testbenches kept for reference but left out of the test suite
(`sim/run.sh`, `make sim`, `make sim-quick`) because they run too long.

- `atg_su_tb.v`: the shader unit running every GSI1 program of `sim/tb/su`
  on four SUs (NPHYS 4, 8, 16 and 32) against the gsi1model results.  The
  full run takes hours (even `+quick` does not finish within the default
  timeout on a busy host).  To run it, copy it back to `sim/tb/` and use
  `sim/run.sh atg_su` (or `atg_su:+quick`), with `SIM_TIMEOUT` raised; or
  build a short run of one program with `P_FIRST` and one NPHYS.

Short checks of the shader unit stay in `sim/tb/` (`atg_su_gfx`,
`atg_su_opd_skip`, `atg_su_dec`, `atg_su_xu`, `atg_su_pk`, `atg_su_fpu` and
the others).
