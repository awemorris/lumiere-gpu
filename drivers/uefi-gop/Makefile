# SPDX-License-Identifier: Zlib
#
# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# Build and test rules for the x86_64 UEFI GOP driver and PCI Option ROM.

TOP := $(abspath $(CURDIR)/../..)
BUILD_DIR ?= $(TOP)/build/uefi-gop
TMP_DIR ?= $(TOP)/build/tmp

EFI_CC ?= clang --target=x86_64-unknown-windows
EFI_LD ?= lld-link
EFI_READOBJ ?= llvm-readobj
HOST_CC ?= cc
PYTHON ?= /usr/bin/python3

PCI_VENDOR ?= 0x10ee
PCI_DEVICE ?= 0x9034
PCI_CLASS ?= 0x038000
ROM_MAX_BYTES ?= 65536

EFI_CFLAGS := \
	-std=c11 \
	-ffreestanding \
	-fshort-wchar \
	-mno-red-zone \
	-mno-stack-arg-probe \
	-fno-stack-protector \
	-fno-builtin \
	-fno-asynchronous-unwind-tables \
	-fno-unwind-tables \
	-fno-ident \
	-ffunction-sections \
	-fdata-sections \
	-Os \
	-Wall \
	-Wextra \
	-Werror \
	-Wpedantic \
	-Wdeclaration-after-statement \
	-I$(CURDIR)/include \
	-I$(CURDIR)/src \
	-I$(TOP)/include

EFI_LDFLAGS := \
	/subsystem:efi_boot_service_driver \
	/entry:efi_main \
	/base:0 \
	/fixed:no \
	/opt:ref \
	/opt:icf \
	/timestamp:0 \
	/nodefaultlib

HOST_CFLAGS := \
	-std=c11 \
	-DGHCI_GOP_HOST_TEST \
	-O2 \
	-Wall \
	-Wextra \
	-Werror \
	-Wpedantic \
	-Wdeclaration-after-statement \
	-I$(CURDIR)/include \
	-I$(CURDIR)/src \
	-I$(CURDIR)/tests \
	-I$(TOP)/include

EFI_SOURCES := \
	src/ghci_gop_main.c \
	src/ghci_gop_hw.c \
	src/ghci_gop_blt.c \
	src/uefi_mem.c

EFI_OBJS := $(patsubst src/%.c,$(BUILD_DIR)/efi/%.o,$(EFI_SOURCES))
EFI_IMAGE := $(BUILD_DIR)/ghci_gop_x64.efi
ROM_IMAGE := $(BUILD_DIR)/ghci_gop_x64.rom

HOST_SOURCES := \
	src/ghci_gop_main.c \
	src/ghci_gop_hw.c \
	src/ghci_gop_blt.c \
	tests/mock_uefi.c \
	tests/test_ghci_gop.c

HOST_TEST_BIN := $(BUILD_DIR)/test_ghci_gop

.PHONY: all efi rom verify test test-host test-rom

all: efi rom verify test

efi: $(EFI_IMAGE)

rom: $(ROM_IMAGE)

$(BUILD_DIR)/efi/%.o: src/%.c include/uefi.h src/ghci_gop.h
	@mkdir -p $(dir $@) $(TMP_DIR)
	TMPDIR=$(TMP_DIR) $(EFI_CC) $(EFI_CFLAGS) -c $< -o $@

$(EFI_IMAGE): $(EFI_OBJS)
	@mkdir -p $(dir $@) $(TMP_DIR)
	TMPDIR=$(TMP_DIR) $(EFI_LD) $(EFI_LDFLAGS) /out:$@ $(EFI_OBJS)

$(ROM_IMAGE): $(EFI_IMAGE) tools/mk_oprom.py
	@mkdir -p $(dir $@) $(TMP_DIR)
	ZEDBSD_DIRECT_PYTHON=1 TMPDIR=$(TMP_DIR) $(PYTHON) tools/mk_oprom.py \
		--vendor $(PCI_VENDOR) \
		--device $(PCI_DEVICE) \
		--class $(PCI_CLASS) \
		--max-size $(ROM_MAX_BYTES) \
		--output $@ \
		$(EFI_IMAGE)

verify: $(EFI_IMAGE) $(ROM_IMAGE) tools/verify_oprom.py
	ZEDBSD_DIRECT_PYTHON=1 TMPDIR=$(TMP_DIR) $(PYTHON) tools/verify_oprom.py \
		--vendor $(PCI_VENDOR) \
		--device $(PCI_DEVICE) \
		--class $(PCI_CLASS) \
		--max-size $(ROM_MAX_BYTES) \
		--expect-machine 0x8664 \
		--expect-subsystem 11 \
		$(ROM_IMAGE)
	$(EFI_READOBJ) --file-headers $(EFI_IMAGE) > $(BUILD_DIR)/efi_headers.txt
	file $(ROM_IMAGE)

$(HOST_TEST_BIN): $(HOST_SOURCES) include/uefi.h src/ghci_gop.h tests/mock_uefi.h
	@mkdir -p $(dir $@) $(TMP_DIR)
	TMPDIR=$(TMP_DIR) $(HOST_CC) $(HOST_CFLAGS) $(HOST_SOURCES) -o $@

test-host: $(HOST_TEST_BIN)
	$(HOST_TEST_BIN)

test-rom: $(EFI_IMAGE) $(ROM_IMAGE) tools/mk_oprom.py tools/verify_oprom.py tests/test_mk_oprom.py
	@mkdir -p $(TMP_DIR)
	ZEDBSD_DIRECT_PYTHON=1 TMPDIR=$(TMP_DIR) $(PYTHON) tests/test_mk_oprom.py \
		--efi $(EFI_IMAGE) \
		--rom $(ROM_IMAGE) \
		--tmp-dir $(TMP_DIR)

test: test-host test-rom
