# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# SPDX-License-Identifier: Zlib

#
# What the Makefiles of the Moonphaser SoC v1 boot loader and SBI share: the
# tools, the flags and the compile rules.  A Makefile sets MP1_COMPONENT, the
# name of its directory of objects, and MP1_LDFLAGS, what its links take besides
# the linker script, and then includes this file.
#
#     CROSS=riscv64-linux-gnu-   the prefix of the gcc cross tools (default);
#                                riscv64-unknown-elf- works as well
#     TOOLCHAIN=clang            clang, ld.lld and llvm-objcopy instead
#     CLANG_BIN=DIR              the directory of those three
#     OUT=DIR                    where the images are made, build/mp1 of the
#                                repository by default
#

.DEFAULT_GOAL := all

MP1_COMMON_DIR := $(patsubst %/,%,$(dir $(lastword $(MAKEFILE_LIST))))

OUT ?= ../../build/mp1

# The files are listed by their paths as words, so that an empty OUT, or one
# with a space, a tab or a newline anywhere, would name other files, which clean
# would then remove.  The letters around OUT keep the blanks at its ends.
ifneq ($(words x$(OUT)x),1)
$(error OUT must be one path without spaces)
endif
ifeq ($(OUT),)
$(error OUT must be one path without spaces)
endif

# Always under OUT, so that clean removes nothing elsewhere.
override OBJ_DIR := $(OUT)/obj/$(MP1_COMPONENT)

PYTHON ?= /usr/bin/python3
TOOLCHAIN ?= gcc

# Which tools compile, link and flatten the images.
ifeq ($(TOOLCHAIN),clang)
CLANG_BIN ?=
CLANG_PREFIX := $(if $(CLANG_BIN),$(CLANG_BIN)/,)
CC := $(CLANG_PREFIX)clang --target=riscv64-unknown-elf
LD := $(CLANG_PREFIX)ld.lld
OBJCOPY := $(CLANG_PREFIX)llvm-objcopy
else ifeq ($(TOOLCHAIN),gcc)
CROSS ?= riscv64-linux-gnu-
CC := $(CROSS)gcc
LD := $(CROSS)ld
OBJCOPY := $(CROSS)objcopy
else
$(error TOOLCHAIN must be gcc or clang)
endif

# The harts have no compressed instructions and the images use no floating
# point; they run from fixed addresses in machine mode.
MP1_CFLAGS := -march=rv64ima_zicsr_zifencei -mabi=lp64 -mcmodel=medany -mno-relax \
	-ffreestanding -fno-pic -fno-pie -fno-stack-protector -fno-asynchronous-unwind-tables \
	-Os -Wall -Wextra -Werror

# GNU ld warns of a segment that can be written and executed, as stage 2 has;
# the option that stops the warning is given to a linker that knows it.
MP1_LD_QUIET := $(shell $(LD) --help 2>/dev/null | grep -q -e --no-warn-rwx-segments && echo --no-warn-rwx-segments)

# The objects, and with them the images, follow the commands: the record is
# written every time and replaced only when a command changes.
MP1_FLAGS_STAMP := $(OBJ_DIR)/.flags

.PHONY: FORCE
FORCE:

$(MP1_FLAGS_STAMP): FORCE
	@mkdir -p $(dir $@)
	@printf '%s\n' '$(CC) $(MP1_CFLAGS)' '$(LD) $(MP1_LDFLAGS) $(MP1_LD_QUIET)' '$(OBJCOPY)' > $@.new
	@cmp -s $@.new $@ || cp $@.new $@

# An object keeps its source's suffix, as trap.c and trap.S, or stage1.c and
# stage1.S, would otherwise make the same name.
$(OBJ_DIR)/%.c.o: %.c $(MP1_FLAGS_STAMP)
	@mkdir -p $(dir $@)
	$(CC) $(MP1_CFLAGS) -MMD -MP -c $< -o $@

$(OBJ_DIR)/%.S.o: %.S $(MP1_FLAGS_STAMP)
	@mkdir -p $(dir $@)
	$(CC) $(MP1_CFLAGS) -MMD -MP -c $< -o $@

$(OBJ_DIR)/common/%.c.o: $(MP1_COMMON_DIR)/%.c $(MP1_FLAGS_STAMP)
	@mkdir -p $(dir $@)
	$(CC) $(MP1_CFLAGS) -MMD -MP -c $< -o $@

# The first line of a check recipe: the host tests take their paths as words of
# a command line.
MP1_CHECK_PATHS = $(if $(filter 1,$(words $(CURDIR))),,$(error the tests need a path without spaces))

# Links the objects among the prerequisites by the linker script among them,
# with MP1_LDFLAGS, and looks for compressed instructions.
define MP1_LINK
@mkdir -p $(dir $@)
$(LD) -m elf64lriscv $(MP1_LDFLAGS) $(MP1_LD_QUIET) -T $(filter %.ld,$^) $(filter %.o,$^) -o $@.tmp
$(PYTHON) $(MP1_COMMON_DIR)/no-compressed.py $@.tmp
@mv -f $@.tmp $@
endef

define MP1_FLATTEN
$(OBJCOPY) -O binary $< $@.tmp
@mv -f $@.tmp $@
endef
