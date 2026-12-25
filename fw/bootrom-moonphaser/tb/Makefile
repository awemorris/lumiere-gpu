# Moonphaser SoC v1 BootROM Block-0 -> Block-64 Verilator Test Suite
# Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib

ROOT := $(abspath $(CURDIR)/../../..)
MPU  := $(ROOT)/rtl/soc/mp1/mpu/mpu-ultrascale+
LIB  := $(ROOT)/rtl/lib/lib-v003-ultrascale+
LIBY := $(shell find $(LIB) -type d | sed 's/^/-y /')
WORK := $(ROOT)/build/tmp/bootrom-blk64-tb
HEX  := $(ROOT)/fw/bootrom-moonphaser/bootrom.hex

.PHONY: all run

all: run

$(WORK)/obj/Vsukuna_top: tb_bootrom_blk64.cpp $(MPU)/../sukuna_top.v
	@mkdir -p $(WORK)
	verilator --cc --exe --build -j 1 -O2 -Wno-fatal -Wno-lint -Wno-PINMISSING \
	  --x-assign 0 --x-initial 0 \
	  -GRESET_PC=64\'h0000_0000_0001_0000 \
	  -I$(MPU)/include -y $(MPU)/core -y $(MPU)/mmu -y $(MPU)/cache -y $(MPU)/bus -y $(MPU)/interrupt $(LIBY) \
	  --top-module sukuna_top --Mdir $(WORK)/obj -CFLAGS "-O2 -std=c++17" \
	  $(MPU)/../sukuna_top.v tb_bootrom_blk64.cpp

run: $(WORK)/obj/Vsukuna_top $(HEX)
	$(WORK)/obj/Vsukuna_top +hex=$(HEX)
