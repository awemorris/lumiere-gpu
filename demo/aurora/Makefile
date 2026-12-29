# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# SPDX-License-Identifier: Zlib

#
# The model demo: an animated model that walks, runs, jumps and dances while
# it turns, drawn with Vulkan and shown full screen through VK_KHR_display.
#
#     make            builds it
#     make run        builds it and shows it on the first display of the GPU
#     make check      renders a few frames offscreen and checks the picture
#     make shaders    rebuilds shaders/shaders.h from the GLSL sources
#                     (needs glslangValidator and spirv-val)
#     make clean      removes what this file built
#
# Needs a C compiler and the Vulkan headers and loader.  The program reads the
# model from the model directory beside this file unless --model names another.
#

HERE := $(abspath $(dir $(lastword $(MAKEFILE_LIST))))
ROOT := $(abspath $(HERE)/../..)
OUT ?= $(ROOT)/build/demo/aurora
COMMON := $(HERE)/../common

CFLAGS ?= -O2 -Wall -Wextra
VULKAN_CFLAGS ?=
VULKAN_LIBS ?= -lvulkan
DEMO_CFLAGS := -std=c99 -D_POSIX_C_SOURCE=200809L -DAURORA_MODEL_DIR='"$(HERE)/model"'
GLSLANG ?= glslangValidator
SPIRV_VAL ?= spirv-val

SOURCES := $(HERE)/main.c $(HERE)/renderer.c $(HERE)/camera.c $(HERE)/model.c $(HERE)/rig.c $(COMMON)/app.c $(COMMON)/display.c
HEADERS := $(HERE)/aurora.h $(HERE)/model.h $(HERE)/rig.h $(HERE)/shaders/shaders.h $(COMMON)/app.h $(COMMON)/display.h

.PHONY: all run check shaders clean

all: $(OUT)/aurora

$(OUT)/aurora: $(SOURCES) $(HEADERS)
	@mkdir -p $(@D)
	$(CC) $(CFLAGS) $(VULKAN_CFLAGS) $(DEMO_CFLAGS) $(SOURCES) $(LDFLAGS) $(VULKAN_LIBS) -lm -o $@

run: $(OUT)/aurora
	$(OUT)/aurora

check: $(OUT)/aurora
	$(OUT)/aurora --offscreen --frames=3 --time=1.0 --save=$(OUT)/check.ppm
	sh $(COMMON)/check-image.sh $(OUT)/check.ppm 100

shaders:
	@mkdir -p $(OUT)
	$(GLSLANG) -V --target-env vulkan1.0 -o $(OUT)/aurora.vert.spv $(HERE)/shaders/aurora.vert
	$(GLSLANG) -V --target-env vulkan1.0 -o $(OUT)/aurora.frag.spv $(HERE)/shaders/aurora.frag
	$(GLSLANG) -V --target-env vulkan1.0 -o $(OUT)/aurora-cutout.frag.spv $(HERE)/shaders/aurora-cutout.frag
	$(SPIRV_VAL) --target-env vulkan1.0 $(OUT)/aurora.vert.spv
	$(SPIRV_VAL) --target-env vulkan1.0 $(OUT)/aurora.frag.spv
	$(SPIRV_VAL) --target-env vulkan1.0 $(OUT)/aurora-cutout.frag.spv
	sh $(COMMON)/make-shaders-header.sh AURORA_SHADERS_H aurora_vert_spv $(OUT)/aurora.vert.spv aurora_frag_spv $(OUT)/aurora.frag.spv aurora_cutout_spv $(OUT)/aurora-cutout.frag.spv > $(HERE)/shaders/shaders.h

clean:
	rm -f $(OUT)/aurora $(OUT)/check.ppm $(OUT)/aurora.vert.spv $(OUT)/aurora.frag.spv $(OUT)/aurora-cutout.frag.spv
