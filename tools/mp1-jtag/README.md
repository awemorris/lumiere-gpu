# `mp1-jtag` — Moonphaser SoC v1 Host JTAG Debug Tool

Host CLI for the `BSCANE2` `USER3` (`mp_jtag_debug`) bridge on Moonphaser SoC v1.

## Build

```sh
make -C tools/mp1-jtag
```

Requires `libusb-1.0` development headers (`-lusb-1.0`).

## Error Register Inspection (`errs`)

```sh
mp1-jtag errs               # Check error registers while the CPU is running
mp1-jtag errs --held        # Check MEMERR_* while the CPU is held in reset
mp1-jtag errs --clear       # Single-shot clear of MEMERR_* while held in reset
```

Exit codes (priority `1 > 4 > 3 > 5 > 0`):
- `0`: clean (no errors; for `errs` without `--held`, CPU is running)
- `1`: JTAG link error, unstable register read, or mid-read reset/hold state change
- `2`: invalid CLI usage (e.g. `--held` or `--clear` while CPU is not held)
- `3`: one or more error flags recorded (`MMIO_FAULT`, `MEMERR_*`, `axi_err`, `stream_err`, `uart_ovf`)
- `4`: bitstream does not support `ERR_STAT` / `MEMERR_*`
- `5`: CPU is held in reset (`errs` without `--held`)

`errs` (as well as `--held` and `--clear`) re-reads both `CAPS` (word 0) and reset/hold status (word 5) at the end of the sequence and exits `1` if either changed mid-read.
Residual window: a peripheral reset occurring after the final word 5 read completes (or a peripheral reset occurring while the CPU is already held in `--held`/`--clear` mode, where word 5 remains `0x3`) cannot be distinguished by the word 5 re-read alone.
