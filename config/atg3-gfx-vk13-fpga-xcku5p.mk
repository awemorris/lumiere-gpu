# ==============================================================================
# Preset: atg3-gfx-vk13-fpga-xcku5p (XCKU5P FPGA, Flat Crossbar, NSU=1, Graphics)
# For testing only: the smallest configuration with EDS.  It does not meet all
# of Vulkan 1.3.
# ==============================================================================

include config/atg3-gfx-vk10-fpga-xcku5p.mk

# 7. GHCI 1.1: the minor version is 1 only with all of these
CONFIG_ENABLE_EDS              = 1
CONFIG_ENABLE_DISPATCH_BASE    = 1
CONFIG_ENABLE_TEXEL_BUFFER     = 1
CONFIG_ENABLE_OPT_STORAGE_IMAGE = 1
CONFIG_ENABLE_SEPARATE_DS_LAYOUTS = 1
CONFIG_ENABLE_MIRROR_CLAMP_TO_EDGE = 1
