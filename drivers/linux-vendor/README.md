# Lumiere GPU Vendor Driver for Linux (IKVF and GHCI)

This directory builds two out-of-tree Linux kernel modules from a mechanical
mirror of the zedBSD GPU subsystem with Linux-specific patches applied
mechanically from `patches/`:

- `ikvf.ko`: the GPU core framework, display helpers, SPIR-V compiler,
  Vulkan wire codec, Linux kapi shim (`shim/`), and built-in self-test suite.
- `ikvf_ghci.ko`: the GHCI backend driver and Linux bus glue (`ghci/`).

## Directory Layout

- `zed/`: read-only mechanical mirror of upstream zedBSD sources (with
  `patches/` applied by `tools/zed-sync.py`), tracked by `zed/FILES` and
  `zed/MANIFEST`. Do not edit files under `zed/` by hand.
- `patches/`: Linux-specific patches applied mechanically to the mirror by
  `tools/zed-sync.py` in numerical order (`NNNN-<name>.patch`).
- `tools/zed-sync.py`: synchronizes `zed/` from upstream git objects, applies
  `patches/` strictly without fuzz, and verifies file integrity, `#include`
  closure, kapi compatibility, and patch host tests.
- `compat/`: minimal freestanding C headers (`stdint.h`, `stddef.h`,
  `stdbool.h`, `limits.h`, `stdarg.h`, `errno.h`, `sys/ioctl.h`) used by the
  mirrored sources without pulling in Linux kernel type headers.
- `kapi/drivers/kapi/`: kapi headers that redirect mirrored driver calls to
  `ikvf_*` symbols declared in `shim/ikvf-abi.h`.
- `shim/`: Linux implementation of the kapi layer, shared ABI header
  (`shim/ikvf-abi.h`), symbol exports, and `ikvf.ko` module entry point.
- `ghci/`: bridge (`bridge.c`), non-devm attach/teardown (`glue.c`), Open Firmware
  platform driver (`platform.c`), and PCI driver (`pci.c`) for `ikvf_ghci.ko`.
- `tests/`: kernel self-test (`selftest.c`), header compatibility checker
  (`kapi-check/`), sync tool test suite (`zed-sync/`), patched `gpu_mmap` host
  and mutation tests (`mmap-admission/`), DMA subrange mmap host unit test
  (`pmem-mmap/`), export reply ioctl audit and unit test (`reply-ioctls/`),
  software GPU test backend (`backend/`), guest verification suite (`user/`),
  symbol audit (`check-symbols.py`), SPDX audit (`check-spdx.py`), RISC-V QEMU
  runner (`qemu/`), x86_64 Intel IOMMU QEMU runner (`qemu-iommu/`), QEMU
  platform attach/reset runner (`attach/`), and standalone user-space SPIR-V
  to GSI1 compile-time benchmark (`compile-time/`).

## Two-World Compilation Model

Mirrored sources under `zed/` and `ghci/bridge.c` are compiled without Linux
kernel headers (`-DIKVF_WORLD_ZED=1`), receiving only `kapi/`, `zed/`, and
`compat/`. Linux-side files (`shim/*.c`, `ghci/glue.c`, `tests/selftest.c`)
compile against ordinary Linux kernel headers and never include `kapi/` or
`zed/`. All shared structures, constants, and function signatures live in the
single header `shim/ikvf-abi.h`.

Because neither `__ZEDBSD__` nor `KERN_UAPI_NATIVE` is defined, errno values
and ioctl encodings follow Linux kernel numbers directly, matching Linux
user-space clients compiled against the same UAPI headers.

## Building

Build against a prepared 64-bit Linux kernel build tree:

```sh
make -j4 W=1 KDIR=/path/to/kernel-build ARCH=riscv CROSS_COMPILE=riscv64-linux-gnu-
```

Direct Kbuild invocation also runs the mirror integrity check automatically:

```sh
make -j4 -C /path/to/kernel-build M=$(pwd) W=1 ARCH=riscv CROSS_COMPILE=riscv64-linux-gnu- modules
```

### Kernel Configuration Notes

- **dma-buf support (required)**: `CONFIG_DMA_SHARED_BUFFER=y` is required
  for exported image and allocation descriptors (on kernels without DRM,
  enable `CONFIG_SYNC_FILE=y`, which selects `CONFIG_DMA_SHARED_BUFFER`).
  Kbuild fails immediately if `CONFIG_DMA_SHARED_BUFFER` is not enabled.
- **Preemption**: `CONFIG_PREEMPT_LAZY` is recommended so long shader
  compilations inside ioctls do not stall other tasks. The modules also run
  on `CONFIG_PREEMPT_NONE`, where a core stays occupied during shader
  compilation.
- **Stack protection**: `CONFIG_VMAP_STACK`, `CONFIG_DEBUG_STACK_USAGE`, and
  `CONFIG_SCHED_STACK_END_CHECK` are recommended on target kernels.
- **Coexistence with `drivers/linux-dri`**: both drivers match the same GHCI
  device identifiers. Do not bind both drivers to the same device; blacklist
  the unused module (for example `blacklist ghci` or `blacklist ikvf_ghci`)
  or build a kernel configuration without `CONFIG_DRM_GHCI`.
- **Security**: `/dev/gpu0` is created with mode `0600` and open currently
  requires `CAP_SYS_RAWIO` on systems without a hardware page walker.
  `/dev/gpu0` and exported GPU buffer handles grant direct device access; do
  not pass open `/dev/gpu0` file descriptors or GPU buffer handle descriptors
  to untrusted processes.
- **dma-buf synchronization**: exported image and allocation handles are
  backed by `dma-buf` descriptors whose internal `dma_resv` carries no fences
  yet, so polling a buffer `dma-buf` fd or invoking
  `DMA_BUF_IOCTL_EXPORT_SYNC_FILE` reports immediate readiness and cross-driver
  `dma_buf_attach()` returns `-EOPNOTSUPP`. Perform synchronization using the
  exported GPU fence descriptors (`GPU_FENCE_*`).
- **Uncached memory**: on non-coherent targets where host-visible GPU memory
  is mapped uncached, CPU read-modify-write atomics on `vkMapMemory` regions
  may fault. Use plain loads, stores, and barriers on mapped GPU buffers.

## Updating and Checking the Mirror

Never edit files under `zed/` manually; Kbuild runs `tools/zed-sync.py --check`
before compiling mirrored objects and fails on any mismatch in `zed/`,
`zed/MANIFEST`, or `patches/`.

Update the mirror from a local zedBSD git checkout (reading from git objects
only, never the working tree), apply `patches/` in a temporary directory,
atomically update `zed/`, and run `tests/mmap-admission/run.sh`:

```sh
/usr/bin/python3 -I tools/zed-sync.py --from /path/to/zedBSD --commit <sha>
```

Verify local mirror and patch integrity without an upstream checkout:

```sh
/usr/bin/python3 -I tools/zed-sync.py --check
```

Verify against upstream git objects (checking pre-patch upstream digests,
re-applying `patches/` in a temporary directory, and running both
`tests/kapi-check/` and `tests/mmap-admission/run.sh`):

```sh
/usr/bin/python3 -I tools/zed-sync.py --check --from /path/to/zedBSD
```

Verify `#include` closure across `kapi/`, `compat/`, and `zed/`:

```sh
/usr/bin/python3 -I tools/zed-sync.py --deps
```

List mirrored files whose pre-patch upstream contents differ from upstream
`main`:

```sh
/usr/bin/python3 -I tools/zed-sync.py --behind --from /path/to/zedBSD
```

## Patches applied to the mirror

Linux-only adjustments that do not apply to upstream zedBSD live under
`patches/` as `NNNN-<name>.patch` files and are applied mechanically by
`tools/zed-sync.py` in numerical order. Never edit files under `zed/` by hand.

During synchronization, `tools/zed-sync.py` extracts every file listed in
`zed/FILES` from upstream git objects into a temporary directory, applies each
patch strictly without fuzz (`git apply` with whitespace and CRLF overrides),
verifies that every declared target file changed, no undeclared file changed,
no files were added, removed, renamed, or chmodded, and reverse application
restores the exact pre-patch bytes, then atomically replaces only changed
files in `zed/` (writing `zed/MANIFEST` last) and runs
`tests/mmap-admission/run.sh`. `zed/MANIFEST` records the post-patch SHA-256
of every mirrored file, an `upstream` pre-patch SHA-256 for each patched file,
and a `patch` SHA-256 for each file under `patches/`.

Current patches:

- `patches/0001-gpu-mmap-without-session-admission.patch`
  (`zed/src/drivers/gpu/gpu.c`): validates device/session health under
  `gpu_registry_lock`, looks up the mapping token and increments
  `mapping_count` under `session->table_lock`, publishes mapping tokens under
  `session->table_lock` in `gpu_map_ioctl`, and rechecks `mapping_count` under
  `session->table_lock` in `gpu_destroy_ioctl` before unlinking. Linux holds
  `mmap_lock` for write when calling driver `mmap` while user copies inside
  ioctls fault on `mmap_lock` for read, so waiting on session admission in
  `gpu_mmap` would deadlock with a concurrent ioctl; upstream zedBSD calls
  driver `mmap` before locking the address space, so this change is needed on
  Linux only.

Maintenance policy:

- If upstream changes cause a patch to stop applying, synchronization fails
  immediately instead of skipping or fuzz-applying; regenerate the patch
  against the new upstream commit and re-run synchronization and its host
  tests.
- Changes that are also needed in zedBSD do not belong in `patches/`; fix
  upstream zedBSD first and then synchronize the mirror.

## Testing

Run the host test suites (mirror sync tool, patched `gpu_mmap` admission test,
DMA subrange mmap unit test, and export reply ioctl audit/unit test):

```sh
make test
make test-mmap-admission-mutations
```

Build without test-only modules (default, `IKVF_TESTS=0`):

```sh
make -j4 W=1 KDIR=/path/to/kernel-build ARCH=riscv CROSS_COMPILE=riscv64-linux-gnu- IKVF_TESTS=0 modules
```

Build with test-only artifacts (`IKVF_TESTS=1`), which additionally produces
`ikvf_test_thread.ko` and the software GPU test backend `ikvf_test.ko`, and
enables test-only fault-injection hooks:

```sh
make -j4 W=1 KDIR=/path/to/kernel-build ARCH=riscv CROSS_COMPILE=riscv64-linux-gnu- IKVF_TESTS=1 modules
```

Load `ikvf.ko` with `selftest=1` to run the built-in self-test suite on load
(load fails with `-EIO` if any item fails). Pass `selftest=2` only when
deliberately exercising warning-emitting paths (reference-count saturation and
`waitq_sleep` inside `IKVF_CALL_MMAP`). In `IKVF_TESTS=1` builds, pass
`selftest=1 selftest_fail=1` to force one failure after thread cleanup and
verify `-EIO` module teardown safety.

For detached external-thread lifecycle tests (built only when `IKVF_TESTS=1`),
load `ikvf_test_thread.ko` after `ikvf.ko`:

- `insmod ikvf_test_thread.ko count=1000`: spawns and drains 1000 short-lived
  detached threads once during init, plus 8 persistent workers stopped on `rmmod`.
- `insmod ikvf_test_thread.ko`: launches 8 persistent detached workers stopped
  on `rmmod` (suitable for repeated load/unload stress).
- `insmod ikvf_test_thread.ko fail_init=1`: launches 8 persistent detached
  workers, drains them with `ikvf_driver_wait_threads()`, and returns `-EIO`.

Verify module symbol resolution (including weak `U`/`w`/`v` references):

```sh
/usr/bin/python3 tests/check-symbols.py \
  --nm riscv64-linux-gnu-nm \
  --kdir-symvers /path/to/kernel-build/Module.symvers \
  --mod-symvers Module.symvers \
  --core ikvf.ko \
  --ghci ikvf_ghci.ko
```

Assemble a QEMU test initramfs or run the full QEMU test suite (pass
`--thread-ko ikvf_test_thread.ko`, `--test-ko ikvf_test.ko`, and
`--user-bin /path/to/ikvf-test` when built with `IKVF_TESTS=1`):

```sh
/usr/bin/python3 tests/qemu/run.py \
  --sbi /path/to/sbi.bin \
  --image /path/to/Image \
  --ramdisk /path/to/rootfs.cpio.gz \
  --cpio-tool /path/to/gen_init_cpio \
  --core-ko ikvf.ko \
  --ghci-ko ikvf_ghci.ko \
  --thread-ko ikvf_test_thread.ko \
  --test-ko ikvf_test.ko \
  --user-bin /path/to/ikvf-test \
  --work /path/to/work-dir
```

Verify the x86_64 Intel IOMMU `dma_mmap_attrs()` path (`IOMMU_DOMAIN_DMA`
with vmalloc-mapped physically discontiguous pages) against QEMU's virtual
PCI `edu` device:

```sh
/usr/bin/python3 tests/qemu-iommu/run.py \
  --kernel /path/to/x86_64/bzImage \
  --cpio-tool /path/to/gen_init_cpio \
  --init-bin /path/to/iommu-init-x86 \
  --user-bin /path/to/ikvf-test-x86 \
  --core-ko /path/to/x86_64/ikvf.ko \
  --test-ko /path/to/x86_64/ikvf_test.ko \
  --work /path/to/work-dir
```

Run the QEMU platform attach, boot-cap magic probe, and sysregs reset-polarity
tests (`no-magic` and `magic-bootcaps` modes):

```sh
/usr/bin/python3 tests/attach/run.py \
  --sbi /path/to/sbi.bin \
  --image /path/to/Image \
  --ramdisk /path/to/rootfs.cpio.gz \
  --cpio-tool /path/to/gen_init_cpio \
  --core-ko ikvf.ko \
  --ghci-ko ikvf_ghci.ko \
  --work /path/to/work-dir
```

Build and run the standalone user-space SPIR-V to GSI1 compiler benchmark and
two-run bytewise determinism test:

```sh
make -C tests/compile-time ZEDBSD=/path/to/zedBSD MP1_CC=mp1-linux-cc host mp1 test
```

## Licensing

See [LICENSES.md](LICENSES.md) for source license terms and Linux kernel module
licensing (`GPL and additional rights`).
