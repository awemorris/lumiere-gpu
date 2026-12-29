# SPDX-License-Identifier: Zlib
#
# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# Builds the standalone user-space SPIR-V -> GSI1 compile-time tool for host
# (x86_64) and target (mp1-linux-cc -static), and runs deterministic host tests.

HERE := $(CURDIR)
VENDOR := $(abspath $(HERE)/../..)
TOP := $(abspath $(VENDOR)/../..)
BUILD ?= $(TOP)/build/tmp/compile-time
ZEDBSD ?= $(abspath $(TOP)/../zedBSD)

HOSTCC ?= gcc
MP1_CC ?= mp1-linux-cc
PYTHON3 ?= /usr/bin/python3

COMPILER_SRCS := \
	$(VENDOR)/zed/src/drivers/gpu/compiler/optimize.c \
	$(VENDOR)/zed/src/drivers/gpu/compiler/spirv.c \
	$(VENDOR)/zed/src/drivers/gpu/ghci/compiler/gsi1-compile.c \
	$(VENDOR)/zed/src/drivers/gpu/ghci/compiler/gsi1-encode.c \
	$(VENDOR)/zed/src/drivers/gpu/ghci/compiler/gsi1-image.c \
	$(VENDOR)/zed/src/drivers/gpu/ghci/compiler/gsi1-io.c \
	$(VENDOR)/zed/src/drivers/gpu/ghci/compiler/gsi1-memory.c \
	$(VENDOR)/zed/src/drivers/gpu/ghci/compiler/gsi1-schedule.c \
	$(VENDOR)/zed/src/drivers/gpu/ghci/compiler/gsi1-spill.c \
	$(VENDOR)/zed/src/drivers/gpu/ghci/compiler/gsi1-texture.c

USER_SRCS := \
	$(HERE)/kapi_user.c \
	$(HERE)/main.c

ZED_INC := \
	-DIKVF_WORLD_ZED=1 \
	-DKERN_UAPI_HOST_LIBC=1 \
	-I$(VENDOR)/kapi \
	-I$(VENDOR)/zed/include \
	-I$(VENDOR)/zed/src \
	-I$(VENDOR)/zed

CFLAGS_COMMON := -O2 -Wall -Wextra -Werror
CFLAGS_ZED := -O2 -Wall
HOST_OBJS_DIR := $(BUILD)/host-obj
MP1_OBJS_DIR := $(BUILD)/mp1-obj

HOST_COMPILER_OBJS := $(patsubst $(VENDOR)/%.c,$(HOST_OBJS_DIR)/%.o,$(COMPILER_SRCS))
MP1_COMPILER_OBJS := $(patsubst $(VENDOR)/%.c,$(MP1_OBJS_DIR)/%.o,$(COMPILER_SRCS))

HOST_BIN := $(BUILD)/compile-time-host
MP1_BIN := $(BUILD)/compile-time-mp1

.PHONY: all host mp1 test clean

all: host

$(HOST_OBJS_DIR)/%.o: $(VENDOR)/%.c
	@mkdir -p $(@D)
	$(HOSTCC) $(CFLAGS_COMMON) $(ZED_INC) -c $< -o $@

$(MP1_OBJS_DIR)/%.o: $(VENDOR)/%.c
	@mkdir -p $(@D)
	$(MP1_CC) $(CFLAGS_ZED) $(ZED_INC) -c $< -o $@

$(HOST_BIN): $(HOST_COMPILER_OBJS) $(USER_SRCS)
	@mkdir -p $(@D)
	$(HOSTCC) $(CFLAGS_COMMON) -c $(HERE)/kapi_user.c -o $(HOST_OBJS_DIR)/kapi_user.o
	$(HOSTCC) $(CFLAGS_COMMON) -I$(VENDOR)/zed/src -c $(HERE)/main.c -o $(HOST_OBJS_DIR)/main.o
	$(HOSTCC) $(CFLAGS_COMMON) $(HOST_COMPILER_OBJS) $(HOST_OBJS_DIR)/kapi_user.o $(HOST_OBJS_DIR)/main.o -o $@

$(MP1_BIN): $(MP1_COMPILER_OBJS) $(USER_SRCS)
	@mkdir -p $(@D)
	$(MP1_CC) $(CFLAGS_COMMON) -c $(HERE)/kapi_user.c -o $(MP1_OBJS_DIR)/kapi_user.o
	$(MP1_CC) $(CFLAGS_COMMON) -I$(VENDOR)/zed/src -c $(HERE)/main.c -o $(MP1_OBJS_DIR)/main.o
	$(MP1_CC) -static $(CFLAGS_COMMON) $(MP1_COMPILER_OBJS) $(MP1_OBJS_DIR)/kapi_user.o $(MP1_OBJS_DIR)/main.o -o $@

host: $(HOST_BIN)

mp1: $(MP1_BIN)

test: host
	@mkdir -p $(BUILD)/shaders
	$(PYTHON3) -I $(HERE)/extract-shaders.py --zedbsd $(ZEDBSD) --out $(BUILD)/shaders
	@set -e; \
	RUN_DIR="$$(mktemp -d $(BUILD)/verify.XXXXXX)"; \
	mkdir -p "$$RUN_DIR/run1" "$$RUN_DIR/run2"; \
	$(HOST_BIN) --dump-dir "$$RUN_DIR/run1" $(BUILD)/shaders/*.spv; \
	$(HOST_BIN) --dump-dir "$$RUN_DIR/run2" $(BUILD)/shaders/*.spv >/dev/null; \
	for f in "$$RUN_DIR/run1"/*.gsi1; do \
		cmp -s "$$f" "$$RUN_DIR/run2/$$(basename "$$f")"; \
	done
	@echo "compile-time: deterministic 2-run byte match PASS"

clean:
	@echo "Use a clean BUILD= directory under build/tmp/"
