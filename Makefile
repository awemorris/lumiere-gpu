# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# SPDX-License-Identifier: Zlib

#
# Builds and loads the GPU's bitstream for the KC705, with openXC7 or
# Vivado, and runs the RTL checks.  The tools are expected on PATH:
# yosys, nextpnr-himbaechel, bbasm, fpga-as (openXC7), vivado, and
# openFPGALoader; verilator and iverilog for the checks.  `make` alone
# prints the targets.
#

# Configuration (CFG=<preset> or CFG=<path of a .mk file>, otherwise config.mk
# if present, otherwise config.mk.template)
CFG ?=
KC705_LATER := there is no KC705 configuration at present; it will be added after the Xilinx 7-Series optimization
ifneq ($(findstring kc705,$(CFG)),)
$(error CFG=$(CFG): $(KC705_LATER))
endif
ifneq ($(CFG),)
CONFIG_MK_SRC := $(if $(findstring /,$(CFG)),$(CFG),config/$(CFG).mk)
include $(CONFIG_MK_SRC)
else ifneq ($(wildcard config.mk),)
include config.mk
CONFIG_MK_SRC := config.mk
else
include config.mk.template
CONFIG_MK_SRC := config.mk.template
endif

CONFIG_TARGET_PLATFORM ?= fpga
CONFIG_USE_NOC_FABRIC ?= $(if $(filter asic,$(CONFIG_TARGET_PLATFORM)),1,0)
CONFIG_NSU ?= 1
CONFIG_HAS_VF ?= 1
CONFIG_HAS_RX ?= 1
CONFIG_HAS_TU ?= 1
CONFIG_HAS_ROP ?= 1
CONFIG_HAS_DISP ?= 1
CONFIG_VK13_PROFILE ?= 0
CONFIG_MAX_VIEWPORTS ?= $(if $(filter 1,$(CONFIG_VK13_PROFILE)),16,1)
CONFIG_MAX_FB_LAYERS ?= $(if $(filter 1,$(CONFIG_VK13_PROFILE)),256,1)
CONFIG_ENABLE_EDS ?= $(CONFIG_VK13_PROFILE)
CONFIG_ENABLE_DISPATCH_BASE ?= $(CONFIG_VK13_PROFILE)
CONFIG_ENABLE_TEXEL_BUFFER ?= $(CONFIG_VK13_PROFILE)
CONFIG_ENABLE_DS_RESOLVE ?= $(CONFIG_VK13_PROFILE)
CONFIG_ENABLE_OPT_STORAGE_IMAGE ?= $(CONFIG_VK13_PROFILE)
CONFIG_ENABLE_SYNC2 ?= 0
CONFIG_ENABLE_DEPTH_BOUNDS ?= 0
CONFIG_ENABLE_DYNAMIC_RENDERING ?= 0
CONFIG_ENABLE_MIRROR_CLAMP_TO_EDGE ?= 0
CONFIG_ENABLE_SEPARATE_DS_LAYOUTS ?= 0
CONFIG_ENABLE_NON_UNIFORM_TEX_IDX ?= 0
CONFIG_ENABLE_ZERO_INIT_WG_MEM ?= 0
CONFIG_ENABLE_STORAGE_8BIT ?= 0
CONFIG_ENABLE_STORAGE_16BIT ?= 0
CONFIG_ENABLE_SHADER_INT8 ?= 0
CONFIG_ENABLE_INT64_ATOMIC ?= 0
CONFIG_ENABLE_INT_DOT_PRODUCT ?= 0
CONFIG_ENABLE_ASTC ?= 0
CONFIG_ENABLE_ASTC_HDR ?= 0
CONFIG_ENABLE_SAMPLER_MINMAX ?= 0
CONFIG_ENABLE_SAMPLER_YCBCR ?= 0
CONFIG_ENABLE_INLINE_UNIFORM_BLOCK ?= 0
CONFIG_ENABLE_MULTIVIEW ?= 0
CONFIG_ENABLE_PROTECTED_MEMORY ?= 0
CONFIG_ENABLE_VULKAN_MEMORY_MODEL ?= 0
CONFIG_RX_ENABLE_POLYGON_MODE ?= 0
CONFIG_FMT_ENABLE_DEPTH32F_S8 ?= 0
CONFIG_FMT_ENABLE_STENCIL8 ?= 0
CONFIG_CP_ENABLE_INDIRECT_DRAW ?= 0
CONFIG_CP_ENABLE_SECONDARY_RING ?= 0
# Stencil: an ASIC build leaves it out, the FPGA board tops build with it
ROP_STENCIL_DEFAULT := $(if $(filter asic,$(CONFIG_TARGET_PLATFORM)),0,1)
CONFIG_ROP_STENCIL ?= $(ROP_STENCIL_DEFAULT)

# Display controller.  Only CONFIG_DC_CURSOR reaches the header; the board top
# passes DC_FIXED_VGA to atg_top itself.
CONFIG_DC_NUM ?= 1
CONFIG_DC_MODE ?= $(if $(filter fpga-xcku5p,$(CONFIG_TARGET_PLATFORM)-$(TARGET_PRESET)),FIXED_640x480,FREE_1920x1080)
# CONFIG_DC_ENABLE_CURSOR changed to CONFIG_DC_CURSOR (1: ALPHA, 0: NONE).  A
# configuration that still has it is built only when both mean the same.
ifneq ($(origin CONFIG_DC_ENABLE_CURSOR),undefined)
DC_OLD_CURSOR := $(if $(filter 1,$(CONFIG_DC_ENABLE_CURSOR)),ALPHA,$(if $(filter 0,$(CONFIG_DC_ENABLE_CURSOR)),NONE))
ifeq ($(DC_OLD_CURSOR),)
$(error CONFIG_DC_ENABLE_CURSOR changed to CONFIG_DC_CURSOR (1: ALPHA, 0: NONE))
endif
ifeq ($(origin CONFIG_DC_CURSOR),undefined)
CONFIG_DC_CURSOR := $(DC_OLD_CURSOR)
endif
ifneq ($(strip $(CONFIG_DC_CURSOR)),$(DC_OLD_CURSOR))
$(error CONFIG_DC_ENABLE_CURSOR changed to CONFIG_DC_CURSOR: it says $(DC_OLD_CURSOR), CONFIG_DC_CURSOR says $(strip $(CONFIG_DC_CURSOR)))
endif
$(warning CONFIG_DC_ENABLE_CURSOR changed to CONFIG_DC_CURSOR; write CONFIG_DC_CURSOR = $(DC_OLD_CURSOR))
endif
CONFIG_DC_CURSOR ?= NONE
CONFIG_DC_LANES ?= 0
CONFIG_DC_LANE_BLEND ?= NONE
CONFIG_DC_LANE_STRETCH ?= 0

# Derive SU group width (GRP_W) from physical lanes (NPHYS)
ifeq ($(CONFIG_SU_NPHYS),32)
CFG_SU_GRP_W := 1
else ifeq ($(CONFIG_SU_NPHYS),16)
CFG_SU_GRP_W := 1
else ifeq ($(CONFIG_SU_NPHYS),8)
CFG_SU_GRP_W := 2
else ifeq ($(CONFIG_SU_NPHYS),4)
CFG_SU_GRP_W := 3
else
CFG_SU_GRP_W := 2
endif

BOARD ?= $(TARGET_PRESET)
# A KC705 build stops here: the KC705 board, and the goals that build for
# BOARD=kc705 (the TARGET_PRESET of the ASIC presets and the template).
ifneq ($(filter atg1-pcie-dgpu-kc705,$(BOARD)),)
$(error BOARD=$(BOARD): $(KC705_LATER))
endif
ifneq ($(filter kc705,$(BOARD)),)
ifneq ($(filter vivado oxc oxc-synth,$(MAKECMDGOALS)),)
$(error BOARD=$(BOARD): $(KC705_LATER))
endif
endif
TOP ?= atg_kc705_top
PART ?= xc7k325tffg900-2
DIE ?= xc7k325t
# openXC7's data: the prjxray database and nextpnr's chip-database generator.
PRJXRAY_DB_DIR ?= $(HOME)/opt/openxc7/share/nextpnr/prjxray-db
OPENXC7_SHARE ?= $(HOME)/opt/openxc7/share
FAMILY ?= kintex7

BUILD := build
OXC := $(BUILD)/openxc7/$(TOP)
CHIPDB := $(BUILD)/openxc7/chipdb/$(DIE).bin
GPU_RTL_DIR ?= rtl/gpu/atg3-ultrascale+
export GPU_RTL_DIR
LIB_RTL_DIR ?= $(GPU_RTL_DIR)/lib$(if $(findstring asic,$(notdir $(GPU_RTL_DIR))),/asic)
export LIB_RTL_DIR
SIM_TB_DIR ?= $(if $(findstring ultrascale,$(GPU_RTL_DIR)),sim/tb-us+,sim/tb)
export SIM_TB_DIR
RTL := $(sort $(shell find boards/bsp $(LIB_RTL_DIR) -name '*.v' | grep -v 'boards/bsp/xilinx7') \
	$(shell find $(GPU_RTL_DIR) -name '*.v' -not -path '*/lib/*'))
BOARD_SRC := boards/$(BOARD)/$(TOP).v $(sort $(wildcard boards/$(BOARD)/lib/*.v))
XDC := boards/$(BOARD)/$(TOP).xdc
FW_IMAGES := $(wildcard fw/atg3/images/*.hex)

.PHONY: help menuconfig mesa linux-module fw lint lint-board-tcl sim sim-quick verilator check oxc-synth oxc-core oxc vivado prog-oxc prog-vivado clean replace-synopsis
.DEFAULT_GOAL := help

help:
	@echo 'Amaterrace GPU (BOARD=$(BOARD) TOP=$(TOP) PART=$(PART))'
	@echo ''
	@echo '  make menuconfig        interactive configuration menu (mk/menuconfig.py)'
	@echo '  make preset-NAME       copy config/NAME.mk to config.mk'
	@echo '  make fw                build CP firmware images (fw/atg3)'
	@echo '  make mesa              build Mesa with the GHCI Vulkan driver and Zink (drivers/mesa)'
	@echo '  make linux-module      build the GHCI Linux kernel module (drivers/linux)'
	@echo '  make lint              Verilator lint of every module and top (mk/lint.sh)'
	@echo '  make sim          the iverilog testbenches (sim/run.sh, about 17 minutes)'
	@echo '  make sim-quick    the short run of the testbenches (sim/run.sh -q, a few minutes)'
	@echo '  make verilator    the Verilator system harness (sim/verilator/run.sh)'
	@echo '  make check        lint, sim and verilator'
	@echo '  make oxc-synth    openXC7: yosys synthesis only -> $(OXC)/$(TOP).json'
	@echo '  make oxc-core     openXC7: yosys synthesis of the GPU core atg_top in the KC705 shape'
	@echo '                   (CORE_PARAMS; no board stubs, so the logic is kept) -> $(BUILD)/openxc7/core'
	@echo '  make oxc          openXC7: synthesis, nextpnr, fpga-as -> $(OXC)/$(TOP).bit'
	@echo '  make vivado       Vivado batch build -> $(BUILD)/vivado/$(TOP)/$(TOP).bit'
	@echo '  make prog-oxc     load the openXC7 bitstream with openFPGALoader'
	@echo '  make prog-vivado  load the Vivado bitstream with openFPGALoader'
	@echo '  make clean        remove $(BUILD)/openxc7 and $(BUILD)/vivado'
	@echo ''
	@echo 'Configurations (CFG=NAME reads config/NAME.mk, CFG=path/file.mk reads that file):'
	@echo '  atg3-gfx-vk10-fpga-xcku5p  XCKU5P, graphics'
	@echo '  atg3-gfx-vk13-fpga-xcku5p  XCKU5P, graphics with EDS, for testing only'
	@echo '  atg3-compute-fpga-xcku5p   XCKU5P, compute only, for testing only'
	@echo '  atg3-gfx-suN-asic          ASIC, graphics; N = 1 2 4 8 16 32 64 128'
	@echo '  atg3-compute-suN-asic      ASIC, compute only; N = 1 2 4 8 16 32 64 128'
	@echo ''
	@echo 'Variables: CFG, BOARD, TOP, PART, DIE, FAMILY, PRJXRAY_DB_DIR, OPENXC7_SHARE,'
	@echo '  CABLE (openFPGALoader -c, default digilent), FTDI_SERIAL (selects the board).'

menuconfig:
	python3 mk/menuconfig.py

mesa:
	$(MAKE) -C drivers/mesa

linux-module:
	$(MAKE) -C drivers/linux

fw:
	$(MAKE) -C fw/atg3

preset-%: config/%.mk
	cp $< config.mk
	@$(MAKE) -B include/atg_config.vh

# ---------------------------------------------------------------- configuration header

.PHONY: cfg_force
ifneq ($(CFG),)
CFG_DEP := cfg_force
endif

# With no configuration named (no CFG and no config.mk) the header is never
# written from config.mk.template: an existing one is used as it is, and a
# missing one is an error.
ifeq ($(CONFIG_MK_SRC),config.mk.template)
include/atg_config.vh:
	@echo 'include/atg_config.vh is missing: run "make include/atg_config.vh CFG=<name>" at the top of the repository, <name> being a configuration of config/' >&2
	@exit 1
else
include/atg_config.vh: $(CONFIG_MK_SRC) $(wildcard config/base/*.mk) $(CFG_DEP)
	@mkdir -p include
	@echo "/* Automatically generated by Makefile from $(CONFIG_MK_SRC). DO NOT EDIT. */" > $@
	@echo "\`ifndef ATG_CONFIG_VH" >> $@
	@echo "\`define ATG_CONFIG_VH" >> $@
	@echo "\`ifndef CFG_USE_PRESET_DEFAULTS" >> $@
	@echo "\`define CFG_USE_PRESET_DEFAULTS 1" >> $@
	@echo "\`endif" >> $@
	@echo "" >> $@
	@echo "/* 0. Platform & Top Architecture */" >> $@
ifeq ($(CONFIG_TARGET_PLATFORM),asic)
	@echo "\`define CFG_TARGET_ASIC 1" >> $@
else
	@echo "\`ifndef CFG_TARGET_ASIC" >> $@
	@echo "\`define CFG_TARGET_ASIC 0" >> $@
	@echo "\`endif" >> $@
endif
ifeq ($(CONFIG_USE_NOC_FABRIC),1)
	@echo "\`ifndef CFG_USE_NOC_FABRIC" >> $@
	@echo "\`define CFG_USE_NOC_FABRIC 1" >> $@
	@echo "\`endif" >> $@
else
	@echo "\`ifndef CFG_USE_NOC_FABRIC" >> $@
	@echo "\`define CFG_USE_NOC_FABRIC 0" >> $@
	@echo "\`endif" >> $@
endif
	@echo "\`define CFG_NSU $(CONFIG_NSU)" >> $@
	@echo "\`define CFG_HAS_VF $(CONFIG_HAS_VF)" >> $@
	@echo "\`define CFG_HAS_RX $(CONFIG_HAS_RX)" >> $@
	@echo "\`define CFG_HAS_TU $(CONFIG_HAS_TU)" >> $@
	@echo "\`define CFG_HAS_ROP $(CONFIG_HAS_ROP)" >> $@
	@echo "\`define CFG_HAS_DISP $(CONFIG_HAS_DISP)" >> $@
	@echo "" >> $@
	@echo "/* 1. Shader Unit (SU) */" >> $@
	@echo "\`define CFG_SU_NPHYS $(CONFIG_SU_NPHYS)" >> $@
	@echo "\`define CFG_SU_GRP_W $(CFG_SU_GRP_W)" >> $@
	@echo "\`define CFG_SU_NWARPS $(CONFIG_SU_NWARPS)" >> $@
	@echo "\`define CFG_SU_NREGS $(CONFIG_SU_NREGS)" >> $@
ifeq ($(CONFIG_SU_ENABLE_FP16),1)
	@echo "\`define CFG_ENABLE_FP16 1" >> $@
endif
ifeq ($(CONFIG_SU_ENABLE_SUBGROUP),1)
	@echo "\`define CFG_ENABLE_SUBGROUP 1" >> $@
endif
ifeq ($(CONFIG_SU_ENABLE_SFU),1)
	@echo "\`define CFG_ENABLE_SFU 1" >> $@
endif
	@echo "\`define CFG_SU_LDS_KB $(CONFIG_SU_LDS_KB)" >> $@
ifeq ($(CONFIG_SU_ENABLE_MESH),1)
	@echo "\`define CFG_ENABLE_MESH 1" >> $@
endif
	@echo "" >> $@
	@echo "/* 2. Rasterizer (RX) */" >> $@
ifeq ($(CONFIG_RX_ENABLE_MSAA),1)
	@echo "\`ifndef CFG_ENABLE_MSAA" >> $@
	@echo "\`define CFG_ENABLE_MSAA 1" >> $@
	@echo "\`endif" >> $@
	@echo "\`ifndef CFG_MSAA_SAMPLES" >> $@
	@echo "\`define CFG_MSAA_SAMPLES $(CONFIG_RX_MSAA_SAMPLES)" >> $@
	@echo "\`endif" >> $@
else
	@echo "\`ifndef CFG_ENABLE_MSAA" >> $@
	@echo "\`define CFG_ENABLE_MSAA 0" >> $@
	@echo "\`endif" >> $@
	@echo "\`ifndef CFG_MSAA_SAMPLES" >> $@
	@echo "\`define CFG_MSAA_SAMPLES 1" >> $@
	@echo "\`endif" >> $@
endif
ifeq ($(CONFIG_RX_ENABLE_EARLY_Z),1)
	@echo "\`ifndef CFG_ENABLE_EARLY_Z" >> $@
	@echo "\`define CFG_ENABLE_EARLY_Z 1" >> $@
	@echo "\`endif" >> $@
else
	@echo "\`ifndef CFG_ENABLE_EARLY_Z" >> $@
	@echo "\`define CFG_ENABLE_EARLY_Z 0" >> $@
	@echo "\`endif" >> $@
endif
ifeq ($(CONFIG_RX_COARSE_SCAN),1)
	@echo "\`ifndef CFG_COARSE_SCAN" >> $@
	@echo "\`define CFG_COARSE_SCAN 1" >> $@
	@echo "\`endif" >> $@
else
	@echo "\`ifndef CFG_COARSE_SCAN" >> $@
	@echo "\`define CFG_COARSE_SCAN 0" >> $@
	@echo "\`endif" >> $@
endif
ifeq ($(CONFIG_RX_ENABLE_CPOLY),1)
	@echo "\`ifndef CFG_RX_ENABLE_CPOLY" >> $@
	@echo "\`define CFG_RX_ENABLE_CPOLY 1" >> $@
	@echo "\`endif" >> $@
else
	@echo "\`ifndef CFG_RX_ENABLE_CPOLY" >> $@
	@echo "\`define CFG_RX_ENABLE_CPOLY 0" >> $@
	@echo "\`endif" >> $@
endif
ifeq ($(CONFIG_RX_ENABLE_POLYGON_MODE),1)
	@echo "\`ifndef CFG_RX_ENABLE_POLYGON_MODE" >> $@
	@echo "\`define CFG_RX_ENABLE_POLYGON_MODE 1" >> $@
	@echo "\`endif" >> $@
else
	@echo "\`ifndef CFG_RX_ENABLE_POLYGON_MODE" >> $@
	@echo "\`define CFG_RX_ENABLE_POLYGON_MODE 0" >> $@
	@echo "\`endif" >> $@
endif
	@echo "" >> $@
	@echo "/* 3. Texture Unit (TU) */" >> $@
ifeq ($(CONFIG_TU_ENABLE_BC),1)
	@echo "\`define CFG_ENABLE_BC 1" >> $@
else
	@echo "\`ifndef CFG_ENABLE_BC" >> $@
	@echo "\`define CFG_ENABLE_BC 0" >> $@
	@echo "\`endif" >> $@
endif
ifeq ($(CONFIG_TU_ENABLE_BC6H),1)
	@echo "\`define CFG_ENABLE_BC6H 1" >> $@
else
	@echo "\`ifndef CFG_ENABLE_BC6H" >> $@
	@echo "\`define CFG_ENABLE_BC6H 0" >> $@
	@echo "\`endif" >> $@
endif
ifeq ($(CONFIG_TU_ENABLE_BC7),1)
	@echo "\`define CFG_ENABLE_BC7 1" >> $@
else
	@echo "\`ifndef CFG_ENABLE_BC7" >> $@
	@echo "\`define CFG_ENABLE_BC7 0" >> $@
	@echo "\`endif" >> $@
endif
ifeq ($(CONFIG_TU_ENABLE_ETC2),1)
	@echo "\`define CFG_ENABLE_ETC2 1" >> $@
else
	@echo "\`ifndef CFG_ENABLE_ETC2" >> $@
	@echo "\`define CFG_ENABLE_ETC2 0" >> $@
	@echo "\`endif" >> $@
endif
ifeq ($(CONFIG_TU_ENABLE_ANISO),1)
	@echo "\`define CFG_ENABLE_ANISO 1" >> $@
else
	@echo "\`ifndef CFG_ENABLE_ANISO" >> $@
	@echo "\`define CFG_ENABLE_ANISO 0" >> $@
	@echo "\`endif" >> $@
endif
ifeq ($(CONFIG_TU_ENABLE_SEAMLESS_CUBE),1)
	@echo "\`define CFG_ENABLE_SEAMLESS_CUBE 1" >> $@
else
	@echo "\`ifndef CFG_ENABLE_SEAMLESS_CUBE" >> $@
	@echo "\`define CFG_ENABLE_SEAMLESS_CUBE 0" >> $@
	@echo "\`endif" >> $@
endif
ifeq ($(CONFIG_TU_ENABLE_ARRAY),1)
	@echo "\`define CFG_ENABLE_ARRAY 1" >> $@
else
	@echo "\`ifndef CFG_ENABLE_ARRAY" >> $@
	@echo "\`define CFG_ENABLE_ARRAY 0" >> $@
	@echo "\`endif" >> $@
endif
ifeq ($(CONFIG_TU_ENABLE_TRILINEAR),1)
	@echo "\`define CFG_ENABLE_TRILINEAR 1" >> $@
else
	@echo "\`ifndef CFG_ENABLE_TRILINEAR" >> $@
	@echo "\`define CFG_ENABLE_TRILINEAR 0" >> $@
	@echo "\`endif" >> $@
endif
ifeq ($(CONFIG_TU_ENABLE_BILINEAR),1)
	@echo "\`define CFG_TU_ENABLE_BILINEAR 1" >> $@
else
	@echo "\`ifndef CFG_TU_ENABLE_BILINEAR" >> $@
	@echo "\`define CFG_TU_ENABLE_BILINEAR 0" >> $@
	@echo "\`endif" >> $@
endif
ifeq ($(CONFIG_TU_ENABLE_MIPMAP),1)
	@echo "\`define CFG_TU_ENABLE_MIPMAP 1" >> $@
else
	@echo "\`ifndef CFG_TU_ENABLE_MIPMAP" >> $@
	@echo "\`define CFG_TU_ENABLE_MIPMAP 0" >> $@
	@echo "\`endif" >> $@
endif
ifeq ($(CONFIG_TU_ENABLE_3D_CUBE),1)
	@echo "\`define CFG_ENABLE_3D_CUBE 1" >> $@
else
	@echo "\`ifndef CFG_ENABLE_3D_CUBE" >> $@
	@echo "\`define CFG_ENABLE_3D_CUBE 0" >> $@
	@echo "\`endif" >> $@
endif
	@echo "\`define CFG_TU_L1_BANKS $(CONFIG_TU_L1_BANKS)" >> $@
	@echo "\`define CFG_TU_L1_CACHE_KB $(CONFIG_TU_L1_CACHE_KB)" >> $@
ifeq ($(CONFIG_TU_ENABLE_FFILT),1)
	@echo "\`define CFG_TU_ENABLE_FFILT 1" >> $@
else
	@echo "\`ifndef CFG_TU_ENABLE_FFILT" >> $@
	@echo "\`define CFG_TU_ENABLE_FFILT 0" >> $@
	@echo "\`endif" >> $@
endif
	@echo "" >> $@
	@echo "/* 4. Render Output Backend (ROP) & Formats */" >> $@
ifeq ($(CONFIG_FMT_ENABLE_SRGB),1)
	@echo "\`define CFG_FMT_ENABLE_SRGB 1" >> $@
endif
ifeq ($(CONFIG_FMT_ENABLE_RGB565),1)
	@echo "\`define CFG_FMT_ENABLE_RGB565 1" >> $@
else
	@echo "\`ifndef CFG_FMT_ENABLE_RGB565" >> $@
	@echo "\`define CFG_FMT_ENABLE_RGB565 0" >> $@
	@echo "\`endif" >> $@
endif
ifeq ($(CONFIG_FMT_ENABLE_DEPTH24_S8),1)
	@echo "\`define CFG_FMT_ENABLE_DEPTH24_S8 1" >> $@
else
	@echo "\`ifndef CFG_FMT_ENABLE_DEPTH24_S8" >> $@
	@echo "\`define CFG_FMT_ENABLE_DEPTH24_S8 0" >> $@
	@echo "\`endif" >> $@
endif
ifeq ($(CONFIG_FMT_ENABLE_DEPTH32F),1)
	@echo "\`define CFG_FMT_ENABLE_DEPTH32F 1" >> $@
else
	@echo "\`ifndef CFG_FMT_ENABLE_DEPTH32F" >> $@
	@echo "\`define CFG_FMT_ENABLE_DEPTH32F 0" >> $@
	@echo "\`endif" >> $@
endif
ifeq ($(CONFIG_FMT_ENABLE_DEPTH16),1)
	@echo "\`define CFG_FMT_ENABLE_DEPTH16 1" >> $@
else
	@echo "\`ifndef CFG_FMT_ENABLE_DEPTH16" >> $@
	@echo "\`define CFG_FMT_ENABLE_DEPTH16 0" >> $@
	@echo "\`endif" >> $@
endif
ifeq ($(CONFIG_FMT_ENABLE_DEPTH32F_S8),1)
	@echo "\`ifndef CFG_FMT_ENABLE_DEPTH32F_S8" >> $@
	@echo "\`define CFG_FMT_ENABLE_DEPTH32F_S8 1" >> $@
	@echo "\`endif" >> $@
else
	@echo "\`ifndef CFG_FMT_ENABLE_DEPTH32F_S8" >> $@
	@echo "\`define CFG_FMT_ENABLE_DEPTH32F_S8 0" >> $@
	@echo "\`endif" >> $@
endif
ifeq ($(CONFIG_FMT_ENABLE_STENCIL8),1)
	@echo "\`ifndef CFG_FMT_ENABLE_STENCIL8" >> $@
	@echo "\`define CFG_FMT_ENABLE_STENCIL8 1" >> $@
	@echo "\`endif" >> $@
else
	@echo "\`ifndef CFG_FMT_ENABLE_STENCIL8" >> $@
	@echo "\`define CFG_FMT_ENABLE_STENCIL8 0" >> $@
	@echo "\`endif" >> $@
endif
ifeq ($(CONFIG_ROP_ENABLE_FBLEND),1)
	@echo "\`define CFG_ROP_ENABLE_FBLEND 1" >> $@
else
	@echo "\`ifndef CFG_ROP_ENABLE_FBLEND" >> $@
	@echo "\`define CFG_ROP_ENABLE_FBLEND 0" >> $@
	@echo "\`endif" >> $@
endif
ifeq ($(CONFIG_ROP_ENABLE_PACK),1)
	@echo "\`define CFG_ROP_ENABLE_PACK 1" >> $@
else
	@echo "\`ifndef CFG_ROP_ENABLE_PACK" >> $@
	@echo "\`define CFG_ROP_ENABLE_PACK 0" >> $@
	@echo "\`endif" >> $@
endif
ifneq ($(CONFIG_ROP_STENCIL),$(ROP_STENCIL_DEFAULT))
	@echo "\`define CFG_ROP_STENCIL $(CONFIG_ROP_STENCIL)" >> $@
endif
ifeq ($(CONFIG_ROP_DUAL_SOURCE),1)
	@echo "\`define CFG_ROP_DUAL_SOURCE 1" >> $@
endif
ifeq ($(CONFIG_ROP_ENABLE_LOGICOP),1)
	@echo "\`define CFG_ROP_ENABLE_LOGICOP 1" >> $@
endif
ifeq ($(CONFIG_HAS_BLT),1)
	@echo "\`define CFG_HAS_BLT 1" >> $@
else
	@echo "\`ifndef CFG_HAS_BLT" >> $@
	@echo "\`define CFG_HAS_BLT 0" >> $@
	@echo "\`endif" >> $@
endif
ifeq ($(CONFIG_BLT_ENABLE_SCALE),1)
	@echo "\`define CFG_BLT_ENABLE_SCALE 1" >> $@
else
	@echo "\`ifndef CFG_BLT_ENABLE_SCALE" >> $@
	@echo "\`define CFG_BLT_ENABLE_SCALE 0" >> $@
	@echo "\`endif" >> $@
endif
ifeq ($(CONFIG_BLT_ENABLE_BLEND),1)
	@echo "\`define CFG_BLT_ENABLE_BLEND 1" >> $@
else
	@echo "\`ifndef CFG_BLT_ENABLE_BLEND" >> $@
	@echo "\`define CFG_BLT_ENABLE_BLEND 0" >> $@
	@echo "\`endif" >> $@
endif
ifeq ($(CONFIG_BLT_ENABLE_TILE),1)
	@echo "\`define CFG_BLT_ENABLE_TILE 1" >> $@
else
	@echo "\`ifndef CFG_BLT_ENABLE_TILE" >> $@
	@echo "\`define CFG_BLT_ENABLE_TILE 0" >> $@
	@echo "\`endif" >> $@
endif
	@echo "\`define CFG_ROP_MRT_COUNT $(CONFIG_ROP_MRT_COUNT)" >> $@
	@echo "" >> $@
	@echo "/* 5. Command Processor (CP) & Memory Hierarchy */" >> $@
ifdef CONFIG_GPU_VA_BITS
	@echo "\`define CFG_GPU_VA_BITS $(CONFIG_GPU_VA_BITS)" >> $@
	@echo "\`define CFG_DWORD_ADDR_BITS ($$(($(CONFIG_GPU_VA_BITS) - 2)))" >> $@
	@echo "\`define CFG_LINE_ADDR_BITS ($$(($(CONFIG_GPU_VA_BITS) - 6)))" >> $@
	@echo "\`define CFG_VPN_BITS ($$(($(CONFIG_GPU_VA_BITS) - 12)))" >> $@
endif
ifdef CONFIG_HOST_PA_BITS
	@echo "\`define CFG_HOST_PA_BITS $(CONFIG_HOST_PA_BITS)" >> $@
	@echo "\`define CFG_PPN_BITS ($$(($(CONFIG_HOST_PA_BITS) - 12)))" >> $@
endif
# CONFIG_CP_AUTONOMOUS_MMU: ATG1 では hardware walker は未統合で、DEVICE_CAPS の HW_WALKER は 0
ifeq ($(CONFIG_CP_AUTONOMOUS_MMU),1)
	@echo "\`define CFG_CP_AUTONOMOUS_MMU 1" >> $@
else
	@echo "\`ifndef CFG_CP_AUTONOMOUS_MMU" >> $@
	@echo "\`define CFG_CP_AUTONOMOUS_MMU 0" >> $@
	@echo "\`endif" >> $@
endif
ifeq ($(CONFIG_CP_USE_RV32_CORE),1)
	@echo "\`define CFG_CP_USE_RV32_CORE 1" >> $@
else
	@echo "\`ifndef CFG_CP_USE_RV32_CORE" >> $@
	@echo "\`define CFG_CP_USE_RV32_CORE 0" >> $@
	@echo "\`endif" >> $@
endif
ifeq ($(CONFIG_CP_ENABLE_INDIRECT_DRAW),1)
	@echo "\`define CFG_CP_ENABLE_INDIRECT_DRAW 1" >> $@
endif
ifeq ($(CONFIG_CP_ENABLE_SECONDARY_RING),1)
	@echo "\`define CFG_CP_ENABLE_SECONDARY_RING 1" >> $@
endif
ifeq ($(CONFIG_MC_ENABLE_PROT),1)
	@echo "\`define CFG_MC_ENABLE_PROT 1" >> $@
else
	@echo "\`ifndef CFG_MC_ENABLE_PROT" >> $@
	@echo "\`define CFG_MC_ENABLE_PROT 0" >> $@
	@echo "\`endif" >> $@
endif
	@echo "\`define CFG_MC_L2_CACHE_KB $(CONFIG_MC_L2_CACHE_KB)" >> $@
	@echo "\`define CFG_MC_L2_WAYS $(CONFIG_MC_L2_WAYS)" >> $@
	@echo "\`define CFG_VF_CACHE_LINES $(CONFIG_VF_CACHE_LINES)" >> $@
ifeq ($(strip $(CONFIG_DC_CURSOR)),ALPHA)
	@echo "\`define CFG_DC_ENABLE_CURSOR 1" >> $@
else
	@echo "\`ifndef CFG_DC_ENABLE_CURSOR" >> $@
	@echo "\`define CFG_DC_ENABLE_CURSOR 0" >> $@
	@echo "\`endif" >> $@
endif
ifeq ($(CONFIG_BOARD_LOCAL_DRAM),1)
	@echo "\`define CFG_BOARD_LOCAL_DRAM 1" >> $@
endif
	@echo "" >> $@
	@echo "/* 6. GHCI 1.1 / Vulkan 1.3 Features */" >> $@
	@echo "\`define CFG_VK13_PROFILE $(CONFIG_VK13_PROFILE)" >> $@
	@echo "\`define CFG_MAX_VIEWPORTS $(CONFIG_MAX_VIEWPORTS)" >> $@
	@echo "\`define CFG_MAX_FB_LAYERS $(CONFIG_MAX_FB_LAYERS)" >> $@
	@echo "\`define CFG_ENABLE_EDS $(CONFIG_ENABLE_EDS)" >> $@
	@echo "\`define CFG_ENABLE_DISPATCH_BASE $(CONFIG_ENABLE_DISPATCH_BASE)" >> $@
	@echo "\`define CFG_ENABLE_TEXEL_BUFFER $(CONFIG_ENABLE_TEXEL_BUFFER)" >> $@
	@echo "\`define CFG_ENABLE_DS_RESOLVE $(CONFIG_ENABLE_DS_RESOLVE)" >> $@
	@echo "\`define CFG_ENABLE_OPT_STORAGE_IMAGE $(CONFIG_ENABLE_OPT_STORAGE_IMAGE)" >> $@
	@echo "\`define CFG_ENABLE_SYNC2 $(CONFIG_ENABLE_SYNC2)" >> $@
	@echo "\`define CFG_ENABLE_DEPTH_BOUNDS $(CONFIG_ENABLE_DEPTH_BOUNDS)" >> $@
	@echo "\`define CFG_ENABLE_DYNAMIC_RENDERING $(CONFIG_ENABLE_DYNAMIC_RENDERING)" >> $@
	@echo "\`define CFG_ENABLE_MIRROR_CLAMP_TO_EDGE $(CONFIG_ENABLE_MIRROR_CLAMP_TO_EDGE)" >> $@
	@echo "\`define CFG_ENABLE_SEPARATE_DS_LAYOUTS $(CONFIG_ENABLE_SEPARATE_DS_LAYOUTS)" >> $@
	@echo "\`define CFG_ENABLE_NON_UNIFORM_TEX_IDX $(CONFIG_ENABLE_NON_UNIFORM_TEX_IDX)" >> $@
	@echo "\`define CFG_ENABLE_ZERO_INIT_WG_MEM $(CONFIG_ENABLE_ZERO_INIT_WG_MEM)" >> $@
	@echo "\`define CFG_ENABLE_STORAGE_8BIT $(CONFIG_ENABLE_STORAGE_8BIT)" >> $@
	@echo "\`define CFG_ENABLE_STORAGE_16BIT $(CONFIG_ENABLE_STORAGE_16BIT)" >> $@
	@echo "\`define CFG_ENABLE_SHADER_INT8 $(CONFIG_ENABLE_SHADER_INT8)" >> $@
	@echo "\`define CFG_ENABLE_INT64_ATOMIC $(CONFIG_ENABLE_INT64_ATOMIC)" >> $@
	@echo "\`define CFG_ENABLE_INT_DOT_PRODUCT $(CONFIG_ENABLE_INT_DOT_PRODUCT)" >> $@
	@echo "\`define CFG_ENABLE_ASTC $(CONFIG_ENABLE_ASTC)" >> $@
	@echo "\`define CFG_ENABLE_ASTC_HDR $(CONFIG_ENABLE_ASTC_HDR)" >> $@
	@echo "\`define CFG_ENABLE_SAMPLER_MINMAX $(CONFIG_ENABLE_SAMPLER_MINMAX)" >> $@
	@echo "\`define CFG_ENABLE_SAMPLER_YCBCR $(CONFIG_ENABLE_SAMPLER_YCBCR)" >> $@
	@echo "\`define CFG_ENABLE_INLINE_UNIFORM_BLOCK $(CONFIG_ENABLE_INLINE_UNIFORM_BLOCK)" >> $@
	@echo "\`define CFG_ENABLE_MULTIVIEW $(CONFIG_ENABLE_MULTIVIEW)" >> $@
	@echo "\`define CFG_ENABLE_PROTECTED_MEMORY $(CONFIG_ENABLE_PROTECTED_MEMORY)" >> $@
	@echo "\`define CFG_ENABLE_VULKAN_MEMORY_MODEL $(CONFIG_ENABLE_VULKAN_MEMORY_MODEL)" >> $@
	@echo "" >> $@
	@echo "\`endif /* ATG_CONFIG_VH */" >> $@
endif

lint: include/atg_config.vh
	mk/lint.sh

lint-board-tcl: include/atg_config.vh
	tclsh mk/test-board-tcl.tcl

sim: include/atg_config.vh
	$(if $(filter file default,$(origin GPU_RTL_DIR)),env -u GPU_RTL_DIR -u LIB_RTL_DIR -u SIM_TB_DIR )sim/run.sh

sim-quick: include/atg_config.vh
	$(if $(filter file default,$(origin GPU_RTL_DIR)),env -u GPU_RTL_DIR -u LIB_RTL_DIR -u SIM_TB_DIR )sim/run.sh -q

verilator: include/atg_config.vh
	sim/verilator/run.sh

check: lint sim verilator

# ---------------------------------------------------------------- openXC7

$(OXC)/$(TOP).json: $(RTL) $(BOARD_SRC) $(FW_IMAGES) include/atg_config.vh
	mkdir -p $(OXC)
	cp $(FW_IMAGES) $(OXC)/
	cd $(OXC) && yosys -q -l yosys.log -p "read_verilog -I$(CURDIR)/$(GPU_RTL_DIR)/rop -I$(CURDIR)/include \
		$(addprefix $(CURDIR)/,$(RTL) $(BOARD_SRC)); \
		synth_xilinx -flatten -abc9 -arch xc7 -top $(TOP); write_json $(TOP).json"

oxc-synth: $(OXC)/$(TOP).json
	@grep -A40 'Number of cells' $(OXC)/yosys.log | grep -E 'LUT|FD|CARRY|RAMB|DSP' || true

# The GPU core alone (atg_top) in the KC705's shape: the board top's MIG,
# clock and JTAG are still port-only stubs, so synthesizing the board
# top removes all logic; this keeps it and reports the core's cells.
CORE_PARAMS ?= -set LINE_BYTES 64 -set LINE_SHIFT 6 -set DATA_W 512 -set HAS_CPU 1 \
	-set HAS_RX 1 -set HAS_ROP 1 -set NSU 1
CORE := $(BUILD)/openxc7/core

oxc-core: $(RTL) $(FW_IMAGES) include/atg_config.vh
	mkdir -p $(CORE)
	cp $(FW_IMAGES) $(CORE)/
	cd $(CORE) && yosys -q -l yosys.log -p "read_verilog -I$(CURDIR)/$(GPU_RTL_DIR)/rop -I$(CURDIR)/include \
		$(addprefix $(CURDIR)/,$(RTL)); chparam $(CORE_PARAMS) atg_top; \
		synth_xilinx -flatten -abc9 -arch xc7 -top atg_top; tee -o stat.txt stat"
	@grep -E 'LUT|FD|CARRY|RAMB|DSP' $(CORE)/stat.txt || true

$(CHIPDB):
	mkdir -p $(dir $@)
	python3 $(OPENXC7_SHARE)/nextpnr/himbaechel/uarch/xilinx/gen/xilinx_gen.py \
		--xray $(PRJXRAY_DB_DIR)/$(FAMILY) --device $(DIE) --bba $(@:.bin=.bba)
	bbasm -l $(@:.bin=.bba) $@

$(OXC)/$(TOP).bit: $(OXC)/$(TOP).json $(CHIPDB) $(XDC)
	nextpnr-himbaechel --chipdb $(CHIPDB) --device $(PART) --json $< \
		-o xdc=$(XDC) -o fasm=$(OXC)/$(TOP).fasm --log $(OXC)/nextpnr.log
	fpga-as --prjxray_db_path=$(PRJXRAY_DB_DIR)/$(FAMILY) --part $(PART) \
		$(OXC)/$(TOP).fasm > $@

oxc: $(OXC)/$(TOP).bit
	@grep 'Max frequency for clock' $(OXC)/nextpnr.log | tail -3 || true

# ---------------------------------------------------------------- Vivado

vivado:
	mk/vivado-build.sh $(BOARD) $(TOP)

# ---------------------------------------------------------------- loading

CABLE ?= digilent
FTDI_SERIAL ?=
LOADER = openFPGALoader -c $(CABLE) $(if $(FTDI_SERIAL),--ftdi-serial $(FTDI_SERIAL))

prog-oxc: $(OXC)/$(TOP).bit
	$(LOADER) $<

prog-vivado:
	$(LOADER) $(BUILD)/vivado/$(TOP)/$(TOP).bit

clean:
	rm -rf $(BUILD)/openxc7 $(BUILD)/vivado include/atg_config.vh

# ---------------------------------------------------------------- Synopsys conversion

replace-synopsis:
	python3 mk/replace-synopsys.py $(if $(IN_PLACE),--in-place,--out-dir $(BUILD)/synopsys)

