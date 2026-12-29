# GHCI Linux KMS Hardware Test Suite

This directory contains `ghci_kms_test.c` and `run-kms.sh` for verifying the
`ghci` Linux DRM atomic KMS driver on target hardware.

`ghci_kms_test` uses Linux DRM ioctls directly and does not require `libdrm`.

## Prerequisites

- A target system with a GHCI GPU that exposes `CAP_DISP` and the `ghci` kernel
  module loaded.
- No compositor holding DRM master on the target card (switch to a text console
  or stop the display manager before running).
- Read access to `/dev/dri/cardN` (and `/sys/kernel/debug/dri/N/ghci_display`
  for reset scanout verification and debugfs diffs).
- Kernel console support (`DRM_FBDEV_TTM_DRIVER_OPS`) requires `drm_ttm_helper`
  and `ttm` modules to be available.

## Building

From `drivers/linux-dri/`:

```sh
make kms-test
```

This builds `tests/ghci_kms_test` with `-std=c11 -Wall -Wextra -Werror`. It is
intentionally separate from `make test`, which runs host-only unit and model
tests without hardware.

## Running

Run the full suite with debugfs and `dmesg` collection:

```sh
./tests/run-kms.sh -d /dev/dri/card0
```

For a shorter smoke run (for example, a 30-second flip soak):

```sh
./tests/run-kms.sh -d /dev/dri/card0 -t 30 -T 300
```

To also run 10 module unload/reload cycles (requires root):

```sh
./tests/run-kms.sh -d /dev/dri/card0 -t 30 --reload
```

Individual tests can also be invoked directly:

```sh
./tests/ghci_kms_test -d /dev/dri/card0 objects dumb addfb2_reject modeset_cycle
```

## Test Coverage

| Test | Description |
| --- | --- |
| `objects` | Verifies driver identity, CRTC/plane/connector discovery, and required atomic properties (`ACTIVE`, `MODE_ID`, `OUT_FENCE_PTR`, `FB_ID`, `IN_FORMATS`, `IN_FENCE_FD`, `link-status`). |
| `dumb` | Creates a dumb buffer, verifies 64-byte pitch alignment, maps and fills it, creates a linear framebuffer, and performs a modeset. |
| `addfb2_reject` | Verifies `AddFB2` rejects non-linear modifiers, unaligned pitch, and GHCI BOs created without `DRM_GHCI_BO_SCANOUT`. |
| `modeset_cycle` | Runs 20 consecutive CRTC enable/disable cycles with event delivery. |
| `flip_same_fb` | Runs 10 consecutive page flips to the same framebuffer and verifies vblank event delivery and advancing sequence numbers. |
| `flip_soak` | Continuously page-flips between two framebuffers for `-t` seconds (default 1800 s), checking event count, continuous `sequence` numbers, and non-zero monotonic timestamps. |
| `fences` | Requests an explicit out-fence (`OUT_FENCE_PTR`), chains it as `IN_FENCE_FD` into the next flip, and verifies the resulting out-fence signals. |
| `reset_scanout` | Triggers GPU fault recovery while display output is active and checks via debugfs `ghci_display` that `frame_count` keeps advancing across the reset. |
| `reset_flip_race` | Interleaves GPU reset triggers with 200 page flips and verifies flips continue completing. |
| `cursor` | Tests 64x64 ARGB8888 cursor set, move, image swap, and disable. |
| `hotplug_edid` | Reads and validates the connector `EDID` blob when present. |
| `vt_switch` | Verifies `DROP_MASTER` and `SET_MASTER` handoff. |

## Expected Skips and Log Notes

- Hardware without a cursor plane (`HAS_CURSOR == 0`) reports `SKIP cursor`.
- Hardware without DDC/I2C (`HAS_I2C == 0`) or without an attached EDID reports
  `SKIP hotplug_edid`.
- On hosts where inline fault submission is disabled, `reset_scanout` and
  `reset_flip_race` report `SKIP`.
- During long hardware resets (for example, protected VRAM scrub), DRM atomic
  helpers may log a 10-second flip-done wait warning in `dmesg`; this is
  expected behavior as long as scanout references remain intact and subsequent
  flips recover cleanly.
