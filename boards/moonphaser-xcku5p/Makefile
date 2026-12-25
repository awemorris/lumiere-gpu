# Moonphaser SoC v1 — HamGeek XCKU5P Makefile (xcku5p-ffvb676-2-i)
# Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib

ROOT        := $(abspath ../..)
TOP         := moonphaser_xcku5p_top
GPU_RTL_DIR := $(ROOT)/rtl/gpu/gpu-v002-ultrascale+
MPU_RTL_DIR := $(ROOT)/rtl/mpu/mpu-ultrascale+
LIB_RTL_DIR := $(ROOT)/rtl/library-us+
PERIPH_DIR  := $(ROOT)/rtl/periph
BSP_DIR     := $(ROOT)/rtl/bsp
STUBS       := $(ROOT)/sim/lint/xilinx_stubs.v

PERIPH_SRCS := \
	$(PERIPH_DIR)/sdio/mp_sdio_crc.v \
	$(PERIPH_DIR)/sdio/mp_sdio.v \
	$(PERIPH_DIR)/eth/mp_eth_crc32.v \
	$(PERIPH_DIR)/eth/mp_eth_mdio.v \
	$(PERIPH_DIR)/eth/mp_eth_dma.v \
	$(PERIPH_DIR)/eth/mp_eth_gmii.v \
	$(PERIPH_DIR)/uart/mp_uart16550.v \
	$(PERIPH_DIR)/sysregs/mp_sysregs.v \
	$(PERIPH_DIR)/bootrom/mp_bootrom.v \
	$(PERIPH_DIR)/bootrom/mp_ocm.v \
	$(PERIPH_DIR)/axi/mp_soc_xbar.v

BOARD_SRCS := \
	$(CURDIR)/lib/moonphaser_clk.v \
	$(CURDIR)/lib/moonphaser_mig.v \
	$(CURDIR)/lib/moonphaser_jtag.v \
	$(CURDIR)/moonphaser_xcku5p_top.v

.PHONY: bootrom lint-periph lint-top clean

bootrom:
	$(MAKE) -C $(ROOT)/fw/bootrom-moonphaser all

lint-periph:
	verilator --lint-only -Wall --top-module mp_uart16550 $(PERIPH_DIR)/uart/mp_uart16550.v
	verilator --lint-only -Wall --top-module mp_sysregs   $(PERIPH_DIR)/sysregs/mp_sysregs.v
	verilator --lint-only -Wall --top-module mp_bootrom   $(PERIPH_DIR)/bootrom/mp_bootrom.v
	verilator --lint-only -Wall --top-module mp_ocm       $(PERIPH_DIR)/bootrom/mp_ocm.v
	verilator --lint-only -Wall -Wno-DECLFILENAME --top-module mp_sdio \
		$(PERIPH_DIR)/sdio/mp_sdio_crc.v $(PERIPH_DIR)/sdio/mp_sdio.v
	verilator --lint-only -Wall -Wno-DECLFILENAME --top-module mp_eth_gmii \
		$(PERIPH_DIR)/eth/mp_eth_crc32.v $(PERIPH_DIR)/eth/mp_eth_mdio.v \
		$(PERIPH_DIR)/eth/mp_eth_dma.v $(PERIPH_DIR)/eth/mp_eth_gmii.v
	verilator --lint-only -Wall -Wno-DECLFILENAME --top-module mp_soc_xbar \
		$(PERIPH_DIR)/axi/mp_soc_xbar.v

lint-top:
	verilator --lint-only -Wall -DSYNTH_KINTEX_ULTRASCALE -fno-dedup \
		-Wno-DECLFILENAME -Wno-PINCONNECTEMPTY -Wno-PINMISSING -Wno-UNUSED \
		-Wno-UNDRIVEN -Wno-VARHIDDEN -Wno-WIDTHEXPAND -Wno-WIDTHTRUNC -Wno-SYNCASYNCNET \
		-Wno-UNOPTFLAT \
		-I$(ROOT)/include -I$(GPU_RTL_DIR)/rop -I$(MPU_RTL_DIR)/include \
		--top-module $(TOP) \
		$(BOARD_SRCS) $(PERIPH_SRCS) \
		$(ROOT)/rtl/mpu/sukuna_top.v \
		$(shell find $(MPU_RTL_DIR) -name '*.v' | sort) \
		$(shell find $(ROOT)/rtl/mpu/library -name '*.v' | sort) \
		$(shell find $(GPU_RTL_DIR) -name '*.v' | sort) \
		$(shell find $(LIB_RTL_DIR) -name '*.v' | sort) \
		$(BSP_DIR)/generic/am_jtag_regs.v \
		$(STUBS)

clean:
	$(MAKE) -C $(ROOT)/fw/bootrom-moonphaser clean
