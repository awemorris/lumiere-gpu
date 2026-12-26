# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# SPDX-License-Identifier: Zlib

#
# The SBI of Moonphaser SoC v1, the firmware that runs in machine mode under
# the supervisor-mode kernel.
#
#     make                     builds OUT/sbi.bin with riscv64-linux-gnu-gcc
#     make TOOLCHAIN=clang     builds it with clang
#     make check               runs the host test, which writes under OUT/check
#     make clean
#
# The other settings are described in ../mp1-common/toolchain.mk.
#

MP1_COMPONENT := sbi
MP1_LDFLAGS := --gc-sections --no-relax -nostdlib
include ../mp1-common/toolchain.mk

# The order of the objects is the order of the image.
OBJS := \
	$(OBJ_DIR)/start.S.o \
	$(OBJ_DIR)/trap.S.o \
	$(OBJ_DIR)/main.c.o \
	$(OBJ_DIR)/trap.c.o \
	$(OBJ_DIR)/emulate.c.o \
	$(OBJ_DIR)/call.c.o \
	$(OBJ_DIR)/hart.c.o \
	$(OBJ_DIR)/timer.c.o \
	$(OBJ_DIR)/uart.c.o \
	$(OBJ_DIR)/reset.c.o \
	$(OBJ_DIR)/dtb.c.o \
	$(OBJ_DIR)/common/fdt-walk.c.o

.PHONY: all check clean
all: $(OUT)/sbi.bin

$(OUT)/sbi.elf: $(OBJS) link.ld $(MP1_COMMON_DIR)/no-compressed.py
	$(MP1_LINK)

$(OUT)/sbi.bin: $(OUT)/sbi.elf
	$(MP1_FLATTEN)

check:
	$(MP1_CHECK_PATHS)
	sh tests/sbi-pmp-host-test.sh $(abspath $(OUT))/check/pmp

clean:
	rm -f $(OBJS) $(OBJS:.o=.d) $(MP1_FLAGS_STAMP) $(MP1_FLAGS_STAMP).new $(OUT)/sbi.elf $(OUT)/sbi.bin \
		$(OUT)/sbi.elf.tmp $(OUT)/sbi.bin.tmp

-include $(OBJS:.o=.d)
