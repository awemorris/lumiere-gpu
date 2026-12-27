# HamGeek XCKU5P Vivado non-project build wrapper
# Target FPGA config: atg3-gfx-vk10-fpga-xcku5p (generate include/atg_config.vh with:
#   make -C ../.. include/atg_config.vh CFG=atg3-gfx-vk10-fpga-xcku5p)
# Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib

ROOT         := $(abspath ../..)
TOP          ?= atg_xcku5p_top
CABLE        ?= digilent
FTDI_SERIAL  ?=
LOADER        = openFPGALoader -c $(CABLE) $(if $(FTDI_SERIAL),--ftdi-serial $(FTDI_SERIAL))

BOARD        := atg1-pcie-dgpu-xcku5p
GCLK_DIV     ?= 3
GPU_RTL_DIR  ?= rtl/gpu/gpu-v003-ultrascale+
export GPU_RTL_DIR
VIVADO_IP    ?= $(abspath ../..)/build/vivado/xcku5p_ip
export VIVADO_IP
VIVADO_GENERICS ?= GCLK_DIV=$(GCLK_DIV)
export VIVADO_GENERICS
export PART         ?= xcku5p-ffvb676-2-i

.PHONY: all ip prog

all:
	$(ROOT)/mk/vivado-build.sh $(BOARD) $(TOP)

ip:
	$(ROOT)/mk/vivado-cmd.sh -mode batch -nojournal -log $(ROOT)/build/vivado/xcku5p_ip/ip.log \
		-source $(ROOT)/boards/$(BOARD)/ip.tcl -tclargs $(ROOT)/build/vivado/xcku5p_ip

prog:
	$(LOADER) $(ROOT)/build/vivado/$(TOP)/$(TOP).bit
