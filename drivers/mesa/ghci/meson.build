# GHCI GPU Driver
# Copyright (C) 2026 Awe Morris
# SPDX-License-Identifier: Zlib
#
# The GHCI driver inside Mesa's build.  drivers/mesa/Makefile links this
# directory in as src/ghci, the kernel's ghci_drm.h as
# include/drm-uapi/ghci_drm.h and the GHCI headers as include/ghci.

inc_ghci = include_directories('common')

subdir('common')
subdir('compiler')

if with_ghci_vk
  subdir('vulkan')

  # The loader picks Zink (GL on Vulkan) for the ghci kernel driver.
  install_data(
    'drirc/00-ghci-loader.conf',
    install_dir : join_paths(get_option('datadir'), 'drirc.d'),
    install_tag : 'runtime',
  )
endif

if with_tools.contains('drm-shim')
  subdir('drm-shim')
endif

# The Vulkan driver against the drm-shim's GHCI device.
if with_ghci_vk and with_tools.contains('drm-shim') and with_tests
  test(
    'ghcivk_enum',
    executable(
      'ghcivk_enum_test',
      files('vulkan/tests/ghcivk_enum_test.c'),
      include_directories : [inc_include],
      dependencies : [dep_dl],
    ),
    args : [libvulkan_ghci.full_path()],
    env : ['LD_PRELOAD=' + libghci_noop_drm_shim.full_path()],
    depends : [libvulkan_ghci, libghci_noop_drm_shim],
    suite : ['ghci'],
  )

  ghcivk_submit_test = executable(
    'ghcivk_submit_test',
    files('vulkan/tests/ghcivk_submit_test.c'),
    include_directories : [inc_include],
    dependencies : [dep_dl],
  )
  test(
    'ghcivk_submit_flat',
    ghcivk_submit_test,
    args : [libvulkan_ghci.full_path()],
    env : ['LD_PRELOAD=' + libghci_noop_drm_shim.full_path()],
    depends : [libvulkan_ghci, libghci_noop_drm_shim],
    suite : ['ghci'],
  )
  test(
    'ghcivk_submit_mmu',
    ghcivk_submit_test,
    args : [libvulkan_ghci.full_path()],
    env : [
      'LD_PRELOAD=' + libghci_noop_drm_shim.full_path(),
      'GHCI_SHIM_MMU=1',
    ],
    depends : [libvulkan_ghci, libghci_noop_drm_shim],
    suite : ['ghci'],
  )
  test(
    'ghcivk_submit_small_ring',
    ghcivk_submit_test,
    args : [libvulkan_ghci.full_path()],
    env : [
      'LD_PRELOAD=' + libghci_noop_drm_shim.full_path(),
      'GHCI_SHIM_MAX_INLINE_DW=512',
    ],
    depends : [libvulkan_ghci, libghci_noop_drm_shim],
    suite : ['ghci'],
  )

  ghcivk_v13_test = executable(
    'ghcivk_v13_test',
    files('vulkan/tests/ghcivk_v13_test.c'),
    include_directories : [inc_include],
    dependencies : [dep_dl],
  )
  test(
    'ghcivk_v13_flat_vram',
    ghcivk_v13_test,
    args : [libvulkan_ghci.full_path()],
    env : [
      'LD_PRELOAD=' + libghci_noop_drm_shim.full_path(),
      'GHCI_SHIM_V11=1',
      'GHCI_SHIM_VRAM=1',
    ],
    depends : [libvulkan_ghci, libghci_noop_drm_shim],
    suite : ['ghci'],
  )
  test(
    'ghcivk_v13_mmu_vram',
    ghcivk_v13_test,
    args : [libvulkan_ghci.full_path()],
    env : [
      'LD_PRELOAD=' + libghci_noop_drm_shim.full_path(),
      'GHCI_SHIM_V11=1',
      'GHCI_SHIM_MMU=1',
      'GHCI_SHIM_VRAM=1',
    ],
    depends : [libvulkan_ghci, libghci_noop_drm_shim],
    suite : ['ghci'],
  )
  test(
    'ghcivk_v13_mmu_nosec',
    ghcivk_v13_test,
    args : [libvulkan_ghci.full_path()],
    env : [
      'LD_PRELOAD=' + libghci_noop_drm_shim.full_path(),
      'GHCI_SHIM_V11=1',
      'GHCI_SHIM_MMU=1',
      'GHCI_SHIM_VRAM=1',
      'GHCI_SHIM_NO_SECONDARY_RING=1',
    ],
    depends : [libvulkan_ghci, libghci_noop_drm_shim],
    suite : ['ghci'],
  )
  test(
    'ghcivk_v13_mmu_uma',
    ghcivk_v13_test,
    args : [libvulkan_ghci.full_path()],
    env : [
      'LD_PRELOAD=' + libghci_noop_drm_shim.full_path(),
      'GHCI_SHIM_V11=1',
      'GHCI_SHIM_MMU=1',
      'GHCI_SHIM_UMA=1',
    ],
    depends : [libvulkan_ghci, libghci_noop_drm_shim],
    suite : ['ghci'],
  )
  test(
    'ghcivk_v13_no_profile',
    ghcivk_v13_test,
    args : [libvulkan_ghci.full_path()],
    env : [
      'LD_PRELOAD=' + libghci_noop_drm_shim.full_path(),
      'GHCI_SHIM_V11=1',
      'GHCI_SHIM_MMU=1',
      'GHCI_SHIM_VRAM=1',
      'GHCI_SHIM_NO_PROFILE=1',
    ],
    depends : [libvulkan_ghci, libghci_noop_drm_shim],
    suite : ['ghci'],
  )
  test(
    'ghcivk_v13_flat_high_vram',
    ghcivk_v13_test,
    args : [libvulkan_ghci.full_path()],
    env : [
      'LD_PRELOAD=' + libghci_noop_drm_shim.full_path(),
      'GHCI_SHIM_V11=1',
      'GHCI_SHIM_HIGH_FLAT_VRAM=1',
    ],
    depends : [libvulkan_ghci, libghci_noop_drm_shim],
    suite : ['ghci'],
  )
endif
