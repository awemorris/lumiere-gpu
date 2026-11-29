project('ghci_vk_win32', 'c',
  version : '1.0.0',
  default_options : ['c_std=c11', 'warning_level=2']
)

cc = meson.get_compiler('c')

inc_common = include_directories(
  '../../common/include',
  '../../../../include',
  '../../compiler/compat',
  '../../compiler/zed',
  '../../compiler/zed/drivers/gpu/ghci/compiler',
)

compiler_srcs = files(
  '../../compiler/zed/drivers/gpu/compiler/spirv.c',
  '../../compiler/zed/drivers/gpu/compiler/optimize.c',
  '../../compiler/zed/drivers/gpu/ghci/compiler/gsi1-compile.c',
  '../../compiler/zed/drivers/gpu/ghci/compiler/gsi1-encode.c',
  '../../compiler/zed/drivers/gpu/ghci/compiler/gsi1-image.c',
  '../../compiler/zed/drivers/gpu/ghci/compiler/gsi1-io.c',
  '../../compiler/zed/drivers/gpu/ghci/compiler/gsi1-memory.c',
  '../../compiler/zed/drivers/gpu/ghci/compiler/gsi1-schedule.c',
  '../../compiler/zed/drivers/gpu/ghci/compiler/gsi1-spill.c',
  '../../compiler/zed/drivers/gpu/ghci/compiler/gsi1-texture.c',
)

shared_library('ghci_vk',
  files('ghci_vk_entry.c', '../../common/src/ghci_os_win32.c') + compiler_srcs,
  include_directories : inc_common,
  vs_module_defs : 'ghci_vk_win32.def',
  install : true,
)
