# Moonphaser SoC v1 BootROM Block-0 -> Block-64 Verilator Test Suite
# Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib

ROOT := $(abspath $(CURDIR)/../../..)
MPU  := $(ROOT)/rtl/soc/mp1/mpu/mpu-ultrascale+
UART := $(ROOT)/rtl/soc/mp1/uart
SDIO := $(ROOT)/rtl/soc/mp1/sdio
LIB  := $(ROOT)/rtl/lib/lib-v003-ultrascale+
LIBY := $(shell find $(LIB) -type d | sed 's/^/-y /')
WORK := $(ROOT)/build/tmp/bootrom-blk64-tb
HEX  := $(ROOT)/fw/mp1-bootrom/bootrom.hex

MPU_SRCS  := $(MPU)/../sukuna_top.v $(shell find $(MPU) -name '*.v' -o -name '*.vh')
LIB_SRCS  := $(shell find $(LIB) -name '*.v' -o -name '*.vh')
UART_SRCS := $(shell find $(UART) -name '*.v' -o -name '*.vh')
SDIO_SRCS := $(shell find $(SDIO) -name '*.v' -o -name '*.vh')
DUT_SRCS  := $(MPU_SRCS) $(LIB_SRCS)

.PHONY: all run dynclk

all: run

$(WORK)/obj/Vsukuna_top: tb_bootrom_blk64.cpp $(DUT_SRCS)
	@mkdir -p $(WORK)
	verilator --cc --exe --build -j 1 -O2 -Wno-fatal -Wno-lint -Wwarn-PINMISSING -Werror-PINMISSING \
	  --x-assign 0 --x-initial 0 \
	  -GRESET_PC=64\'h0000_0000_0001_0000 \
	  -I$(MPU)/include -y $(MPU)/core -y $(MPU)/mmu -y $(MPU)/cache -y $(MPU)/bus -y $(MPU)/interrupt $(LIBY) \
	  --top-module sukuna_top --Mdir $(WORK)/obj -CFLAGS "-O2 -std=c++17" \
	  $(MPU)/../sukuna_top.v tb_bootrom_blk64.cpp

run: $(WORK)/obj/Vsukuna_top $(HEX)
	$(WORK)/obj/Vsukuna_top +hex=$(HEX)

$(WORK)/obj_dynclk/Vbootrom_dynclk_harness: tb_bootrom_dynclk.cpp bootrom_dynclk_harness.v \
	$(DUT_SRCS) $(UART_SRCS) $(SDIO_SRCS)
	@mkdir -p $(WORK)
	verilator --cc --exe --build -j 1 -O2 -Wno-fatal -Wno-lint -Wwarn-PINMISSING -Werror-PINMISSING \
	  --x-assign 0 --x-initial 0 \
	  -I$(MPU)/include -y $(MPU)/core -y $(MPU)/mmu -y $(MPU)/cache -y $(MPU)/bus -y $(MPU)/interrupt \
	  -y $(UART) -y $(SDIO) $(LIBY) \
	  --top-module bootrom_dynclk_harness --Mdir $(WORK)/obj_dynclk -CFLAGS "-O2 -std=c++17" \
	  bootrom_dynclk_harness.v $(MPU)/../sukuna_top.v $(UART)/mp_uart16550.v \
	  $(SDIO)/mp_sdio.v $(SDIO)/mp_sdio_crc.v tb_bootrom_dynclk.cpp

dynclk: $(WORK)/obj_dynclk/Vbootrom_dynclk_harness $(HEX)
	$(WORK)/obj_dynclk/Vbootrom_dynclk_harness +hex=$(HEX) $(if $(BEFORE_HEX),+before=$(BEFORE_HEX),)
