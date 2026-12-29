# Licensing

## Original and Mirrored Driver Sources

All original files in `drivers/linux-vendor/` and all mirrored zedBSD GPU
driver sources under `zed/src/` and `zed/include/drivers/` and
`zed/include/uapi/` are Copyright (C) 2026 Awe Morris and licensed under the
**Zlib** license (`SPDX-License-Identifier: Zlib`).

## Linux Kernel Module Distribution

Linux kernel modules that use `EXPORT_SYMBOL_GPL` kernel interfaces must
declare a GPL-compatible module license. The copyright holder (Awe Morris)
authorizes using and distributing the compiled `ikvf.ko` and `ikvf_ghci.ko`
modules under either the **Zlib** license or the **GNU General Public License
version 2 (`GPL-2.0`)**, expressed via:

```c
MODULE_LICENSE("GPL and additional rights");
```

## Mirrored Vulkan Declaration Headers

The mirrored Vulkan API declaration headers under `zed/include/libc/vulkan/`:

- `vulkan_core.h`
- `vulkan_core11.h`
- `vulkan_core12.h`
- `vulkan_external.h`

are generated from the pinned Khronos Vulkan XML API registry (`vk.xml`,
offered under `Apache-2.0 OR MIT`), selecting the **MIT** license
(`SPDX-License-Identifier: MIT`; see `zed/include/libc/vulkan/LICENSE-API` and
`zed/include/libc/vulkan/API-PROVENANCE.md`). The zedBSD selection and
formatting of those files, as well as the platform wrapper `vk_platform.h`,
are licensed under the **Zlib** license (`SPDX-License-Identifier: Zlib`).

Both the MIT and Zlib licenses are compatible with `GPL-2.0`, matching the
`GPL and additional rights` module license declared by `ikvf.ko` and
`ikvf_ghci.ko`.
