# Builds the CP firmware (fw/cp/) into the BRAM init images of atg_cpu:
# images/atg1-cp-kc705.imem.hex (32768 words) and .dmem.hex (16384 words),
# and .dmem.b0.hex .. .dmem.b3.hex (the same DMEM image split into its four
# byte columns, 16384 lines of two hex digits each; b0 = bits 7:0).
# Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib

ROOT         := $(abspath ../..)
CLANG_BIN    ?=
CLANG_PREFIX := $(if $(CLANG_BIN),$(CLANG_BIN)/,)
CLANG        ?= $(CLANG_PREFIX)clang
LLD          ?= $(CLANG_PREFIX)ld.lld
LLVM_OBJCOPY ?= $(CLANG_PREFIX)llvm-objcopy
BOARD        := kc705
LINE_BYTES := 64
IMEM_WORDS := 32768
DMEM_WORDS := 16384

SRC := $(ROOT)/fw/gpu-v003
IMG := $(SRC)/images
OUT := $(ROOT)/build/fw-gpu-v003/$(BOARD)

C_SRCS := $(sort $(wildcard *.c))
S_SRCS := $(sort $(wildcard *.S))
OBJS   := $(addprefix $(OUT)/,$(addsuffix .o,$(C_SRCS) $(S_SRCS)))

CFLAGS := --target=riscv32-unknown-elf -march=rv32im -mabi=ilp32 -msmall-data-limit=0 \
	-Oz -ffunction-sections -fdata-sections -mllvm -enable-machine-outliner \
	-ffreestanding -fno-builtin -nostdlib -fno-pic -fno-common -std=c99 \
	-Wall -Wextra -Werror -I$(ROOT)/include -I$(SRC) -DFW_LINE_BYTES=$(LINE_BYTES)u
LTOFLAGS := -flto

.PHONY: all formats programs clean

DMEM_COLS := $(foreach n,0 1 2 3,$(IMG)/atg1-cp-$(BOARD).dmem.b$(n).hex)

all: $(IMG)/atg1-cp-$(BOARD).imem.hex $(IMG)/atg1-cp-$(BOARD).dmem.hex $(DMEM_COLS) $(OUT)/atg1-cp-$(BOARD).bin

$(OUT)/%.c.o: %.c fw.h hw.h ghci_v003.h $(ROOT)/include/ghci_frame.h $(ROOT)/include/ghci_layout.h
	@mkdir -p $(OUT)
	timeout 60 $(CLANG) $(CFLAGS) $(LTOFLAGS) -c $< -o $@

$(OUT)/%.S.o: %.S
	@mkdir -p $(OUT)
	timeout 60 $(CLANG) $(CFLAGS) -c $< -o $@

$(OUT)/format.c.o: formats.inc
$(OUT)/builtin.c.o: programs.inc

$(OUT)/atg1-cp.elf: $(OBJS) link.ld
	timeout 60 $(LLD) -T $(SRC)/link.ld --gc-sections --icf=safe -mllvm -enable-machine-outliner $(OBJS) -o $@

$(OUT)/atg1-cp.bin: $(OUT)/atg1-cp.elf
	timeout 60 $(LLVM_OBJCOPY) -O binary --only-section=.text $< $@

$(OUT)/atg1-cp-$(BOARD).bin: $(OUT)/atg1-cp.bin
	cp $< $@

$(OUT)/imem.bin: $(OUT)/atg1-cp.bin
	cp $< $@

$(OUT)/atg1-cp.dmem.bin: $(OUT)/atg1-cp.elf
	timeout 60 $(LLVM_OBJCOPY) -O binary --only-section=.rodata --only-section=.data $< $@

define pad_to_hex
	@mkdir -p $(IMG)
	@size=$$(wc -c <"$(1)"); \
	pad=$$(( (4 - size % 4) % 4 )); \
	[ "$$pad" -gt 0 ] && head -c "$$pad" /dev/zero >>"$(1)"; \
	words=$$(( (size + pad) / 4 )); \
	[ "$$words" -le "$(2)" ] || { echo "fw-build: $(1) has $$words words, more than $(2)" >&2; exit 1; }; \
	od -An -v -tx4 -w4 "$(1)" | tr -d ' ' >"$(3)"; \
	[ "$$words" -lt "$(2)" ] && yes 00000000 | head -n $$(( $(2) - words )) >>"$(3)"; \
	echo "fw-build: $(BOARD) $(4) $$((words * 4)) bytes"
endef

$(IMG)/atg1-cp-$(BOARD).imem.hex: $(OUT)/imem.bin
	$(call pad_to_hex,$<,$(IMEM_WORDS),$@,IMEM)

$(IMG)/atg1-cp-$(BOARD).dmem.hex: $(OUT)/atg1-cp.dmem.bin
	$(call pad_to_hex,$<,$(DMEM_WORDS),$@,DMEM image)

# Byte column N of the DMEM image: the two hex digits at bits 8N+7:8N of each word.
$(IMG)/atg1-cp-$(BOARD).dmem.b%.hex: $(IMG)/atg1-cp-$(BOARD).dmem.hex
	awk -v off=$$(( 7 - 2 * $* )) '{ print substr($$0, off, 2) }' $< >$@

formats:
	python3 -I $(ROOT)/mk/fw-formats.py

programs:
	python3 -I $(ROOT)/mk/fw-programs.py

clean:
	rm -rf $(ROOT)/build/fw-gpu-v003
