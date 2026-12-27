# KC705 Vivado non-project build wrapper
# Target FPGA config: gfx-fpga-kc705 (generate include/atg_config.vh with:
#   make -C ../.. include/atg_config.vh CFG=gfx-fpga-kc705)
# Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib

$(error The KC705 configuration will be added after the Xilinx 7-Series optimization)

ROOT         := $(abspath ../..)
TOP          ?= atg_kc705_top
CABLE        ?= digilent
FTDI_SERIAL  ?=
LOADER        = openFPGALoader -c $(CABLE) $(if $(FTDI_SERIAL),--ftdi-serial $(FTDI_SERIAL))

GPU_RTL_DIR  ?= rtl/gpu/gpu-v002-xilinx7
LIB_RTL_DIR  ?= rtl/library-xilinx7
VIVADO_IP    ?= $(ROOT)/build/vivado/kc705_ip
VIVADO_CONTROL_SET_OPT_THRESHOLD ?= 16
export GPU_RTL_DIR LIB_RTL_DIR VIVADO_IP VIVADO_CONTROL_SET_OPT_THRESHOLD

.PHONY: all ip prog

all:
	$(ROOT)/mk/vivado-build.sh kc705 $(TOP)

ip:
	$(ROOT)/mk/build-kc705-ip.sh

prog:
	$(LOADER) $(ROOT)/build/vivado/$(TOP)/$(TOP).bit
