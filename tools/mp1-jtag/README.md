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

## Peripheral-Reset Overlap Protection (`poke`, `peek`, `uart-tx`)

On bitstreams that support `ERR_STAT`, `poke`, `peek`, and `uart-tx` guard against peripheral-reset overlap (which can drop an in-flight command while `rst_sync_q` clears `busy` on reset release):

- **`poke` and `uart-tx`**: before issuing the command, `mp1-jtag` waits for `busy == 0`, records `ERR_STAT` word 5 (`cpu_hold` / `soc_rst`), and primes `rdata32_p` with non-zero `CAPS` (word 0) as a peripheral-reset canary. Because neither `OP_WRITE32` nor `OP_UART_RX_PUSH` modifies `rdata32_p` while `!rst_n` clears `rdata32_p` to `0`, a trailing `GET_DATA` + word 5 check detects any overlapping peripheral reset regardless of whether the CPU was running or already held. On detection, `mp1-jtag` reports on `stderr` that completion is uncertain / cannot be verified, exits `1`, and **never silently retries** (to avoid duplicating non-idempotent side effects).
- **`peek`**: verifies `busy == 0` and the `CAPS` canary before `READ32`, and checks `cpu_hold`, `ERR_STAT` word 5, and `CAPS` after `GET_DATA`. When the CPU is already held (`word5 == 0x3`) and the read returns `0x00000000`, `peek` performs one read-only DDR4 consistency read and exits `1` on mismatch (never silently returning the second value).
- **Residual window**: on current RTL without a peripheral-reset epoch counter, a `peek` of a DDR4 word whose true value is `0x00000000` while the CPU is already held (`word5 == 0x3`) cannot distinguish a single reset-cleared read from a genuine zero word. On older bitstreams without `ERR_STAT`, reset detection relies on `busy` and `cpu_hold` transitions only.
