# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# SPDX-License-Identifier: Zlib

#
# The boot loader of Moonphaser SoC v1: the two stages the boot ROM starts
# from the card's first blocks.
#
#     make                     builds OUT/stage1.bin and OUT/stage2.bin with
#                              riscv64-linux-gnu-gcc; stage2.bin has its header
#                              filled in, as the card holds it
#     make TOOLCHAIN=clang     builds them with clang
#     make check               runs the host tests, which write under OUT/check
#     make clean
#
# The other settings are described in ../mp1-common/toolchain.mk.
# tools/mp1-stage.py writes the two stages onto a card image.
#

MP1_COMPONENT := bootloader
MP1_LDFLAGS :=
include ../mp1-common/toolchain.mk

# What both stages are linked with.
COMMON_OBJS := \
	$(OBJ_DIR)/sd.c.o \
	$(OBJ_DIR)/uart.c.o \
	$(OBJ_DIR)/crc32.c.o \
	$(OBJ_DIR)/stop.c.o

# The order of the objects is the order of the image.
STAGE1_OBJS := \
	$(OBJ_DIR)/stage1.S.o \
	$(OBJ_DIR)/stage1.c.o \
	$(COMMON_OBJS)

STAGE2_OBJS := \
	$(OBJ_DIR)/stage2.S.o \
	$(OBJ_DIR)/stage2.c.o \
	$(OBJ_DIR)/boot-plan.c.o \
	$(OBJ_DIR)/fdt-fill.c.o \
	$(OBJ_DIR)/fat32-read.c.o \
	$(OBJ_DIR)/gpt-read.c.o \
	$(OBJ_DIR)/fat-directory.c.o \
	$(OBJ_DIR)/common/fdt-walk.c.o \
	$(OBJ_DIR)/zedbsd-config.c.o \
	$(OBJ_DIR)/elf64.c.o \
	$(COMMON_OBJS)

OBJS := $(sort $(STAGE1_OBJS) $(STAGE2_OBJS))

# The files the card takes from this directory.
IMAGES := $(OUT)/stage1.bin $(OUT)/stage2.bin

.PHONY: all check clean
all: $(IMAGES)

$(OUT)/stage1.elf: $(STAGE1_OBJS) stage1.ld $(MP1_COMMON_DIR)/no-compressed.py
	$(MP1_LINK)

$(OUT)/stage1.bin: $(OUT)/stage1.elf
	$(MP1_FLATTEN)

$(OUT)/stage2.elf: $(STAGE2_OBJS) stage2.ld $(MP1_COMMON_DIR)/no-compressed.py
	$(MP1_LINK)

$(OUT)/stage2.raw: $(OUT)/stage2.elf
	$(MP1_FLATTEN)

# The sealed image, with its size and checksums in its header.
$(OUT)/stage2.bin: $(OUT)/stage2.raw tools/mp1-stage.py
	$(PYTHON) tools/mp1-stage.py seal $< $@.tmp
	@mv -f $@.tmp $@

# The tests need the host's gcc and clang, dtc and mtools besides the tools for
# the SoC; CROSS and CLANG_BIN reach them through the environment.
check:
	$(MP1_CHECK_PATHS)
	$(PYTHON) -B tests/mp1-stage-host-test.py $(abspath $(OUT))/check/stage
	sh tests/mp1-stage2-host-test.sh $(abspath $(OUT))/check/stage2
	sh tests/boot-fat32-host-test.sh $(abspath $(OUT))/check/fat32

clean:
	rm -f $(OBJS) $(OBJS:.o=.d) $(MP1_FLAGS_STAMP) $(MP1_FLAGS_STAMP).new \
		$(OUT)/stage1.elf $(OUT)/stage1.bin $(OUT)/stage2.elf $(OUT)/stage2.raw $(IMAGES) \
		$(OUT)/stage1.elf.tmp $(OUT)/stage1.bin.tmp $(OUT)/stage2.elf.tmp $(OUT)/stage2.raw.tmp \
		$(OUT)/stage2.bin.tmp

-include $(OBJS:.o=.d)
