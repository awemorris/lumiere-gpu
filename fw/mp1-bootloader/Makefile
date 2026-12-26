# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# SPDX-License-Identifier: Zlib

#
# The boot loader of Moonphaser SoC v1: the two stages the boot ROM starts
# from the card's first blocks, and the device tree.
#
#     make                     builds OUT/stage1.bin, OUT/stage2.bin and
#                              OUT/mp1.dtb with riscv64-linux-gnu-gcc and dtc;
#                              stage2.bin has its header filled in, as the card
#                              holds it
#     make TOOLCHAIN=clang     builds them with clang
#     make card KERNEL=FILE    writes the card image CARD (OUT/card.img) with
#                              that kernel; CONFIG=FILE, RAMDISK=FILE and
#                              PARTITIONS="NAME,TYPE,FILE ..." add to it
#     make hello-card          writes OUT/hello-card.img, whose kernel is the
#                              small program of hello/
#     make check               runs the host tests, which write under OUT/check
#     make clean
#
# The other settings are described in ../mp1-common/toolchain.mk.
# tools/mp1-card.py writes and checks a card image, and tools/mp1-stage.py
# the loader's part of one.  Paths are relative to this directory.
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
IMAGES := $(OUT)/stage1.bin $(OUT)/stage2.bin $(OUT)/mp1.dtb

# The host's C compiler runs the device tree through the preprocessor.
HOST_CC ?= cc
DTC ?= dtc

# The SBI firmware of ../mp1-sbi, made in the same OUT, which a path relative to
# this directory names from there as ../mp1-bootloader/OUT.
SBI_OUT := $(if $(filter /% ../%,$(OUT)),$(OUT),../mp1-bootloader/$(OUT))
CARD ?= $(OUT)/card.img
CARD_FILES := $(IMAGES) $(OUT)/sbi.bin
CARD_TOOL = $(PYTHON) tools/mp1-card.py disk --stage1 $(OUT)/stage1.bin --stage2 $(OUT)/stage2.bin \
	--sbi $(OUT)/sbi.bin --dtb $(OUT)/mp1.dtb

HELLO_OBJS := \
	$(OBJ_DIR)/hello/start.S.o \
	$(OBJ_DIR)/hello/payload.c.o

# A card without a kernel is refused before anything is built.
ifneq ($(filter card,$(MAKECMDGOALS)),)
ifeq ($(KERNEL),)
$(error card needs KERNEL=FILE, the kernel's ELF file)
endif
endif

.PHONY: all card hello-card check clean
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

# dtc warns that bootargs is not a string: it is the room of zeros the loader
# writes the command line into.
$(OUT)/mp1.dtb: dts/mp1.dts
	@command -v $(DTC) >/dev/null 2>&1 || { echo 'mp1: dtc (the device tree compiler) is needed to build the device tree' >&2; exit 1; }
	@mkdir -p $(dir $@) $(OBJ_DIR)
	$(HOST_CC) -E -undef -x assembler-with-cpp -P $< -o $(OBJ_DIR)/mp1.pp.dts
	$(DTC) -W no-chosen_node_bootargs -I dts -O dtb -o $@.tmp $(OBJ_DIR)/mp1.pp.dts
	@mv -f $@.tmp $@

# The program runs at the physical address although it is linked higher, so
# the compiler must make no jump tables, which hold linked addresses.
$(OBJ_DIR)/hello/payload.c.o: hello/payload.c $(MP1_FLAGS_STAMP)
	@mkdir -p $(dir $@)
	$(CC) $(MP1_CFLAGS) -fno-jump-tables -MMD -MP -c $< -o $@

$(OUT)/hello.elf: $(HELLO_OBJS) hello/payload.ld $(MP1_COMMON_DIR)/no-compressed.py
	$(MP1_LINK)

$(OUT)/sbi.bin: FORCE
	$(MAKE) -C ../mp1-sbi OUT=$(SBI_OUT)

card: $(CARD_FILES)
	$(CARD_TOOL) --kernel '$(KERNEL)' $(if $(CONFIG),--config '$(CONFIG)') \
		$(if $(RAMDISK),--ramdisk '$(RAMDISK)') \
		$(foreach partition,$(PARTITIONS),--partition '$(partition)') '$(CARD)'

# The smallest boot partition, as the card holds only the program.
hello-card: $(CARD_FILES) $(OUT)/hello.elf
	$(CARD_TOOL) --boot-mib 129 --kernel $(OUT)/hello.elf $(OUT)/hello-card.img

# The tests need the host's gcc and clang, dtc and mtools besides the tools for
# the SoC; CROSS and CLANG_BIN reach them through the environment.
check:
	$(MP1_CHECK_PATHS)
	$(PYTHON) -B tests/mp1-out-host-test.py $(abspath $(OUT))/check/out
	$(PYTHON) -B tests/mp1-stage-host-test.py $(abspath $(OUT))/check/stage
	$(PYTHON) -B tests/mp1-card-host-test.py $(abspath $(OUT))/check/card
	sh tests/mp1-stage2-host-test.sh $(abspath $(OUT))/check/stage2
	sh tests/boot-fat32-host-test.sh $(abspath $(OUT))/check/fat32

clean:
	rm -f $(OBJS) $(OBJS:.o=.d) $(MP1_FLAGS_STAMP) $(MP1_FLAGS_STAMP).new \
		$(OUT)/stage1.elf $(OUT)/stage1.bin $(OUT)/stage2.elf $(OUT)/stage2.raw $(IMAGES) \
		$(OUT)/stage1.elf.tmp $(OUT)/stage1.bin.tmp $(OUT)/stage2.elf.tmp $(OUT)/stage2.raw.tmp \
		$(OUT)/stage2.bin.tmp $(OUT)/mp1.dtb.tmp $(OBJ_DIR)/mp1.pp.dts \
		$(HELLO_OBJS) $(HELLO_OBJS:.o=.d) $(OUT)/hello.elf $(OUT)/hello.elf.tmp \
		$(OUT)/card.img $(OUT)/card.img.partial $(OUT)/hello-card.img $(OUT)/hello-card.img.partial

-include $(OBJS:.o=.d) $(HELLO_OBJS:.o=.d)
