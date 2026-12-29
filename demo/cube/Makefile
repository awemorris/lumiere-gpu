# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# SPDX-License-Identifier: Zlib

#
# The cube demo: a cube with the digits 1 to 6 on its faces, drawn with
# Vulkan and shown full screen through VK_KHR_display.
#
#     make            builds it
#     make run        builds it and shows it on the first display of the GPU
#     make check      renders a few frames offscreen and checks the picture
#     make shaders    rebuilds shaders/shaders.h from the GLSL sources
#                     (needs glslangValidator and spirv-val)
#     make clean      removes what this file built
#
# Needs a C compiler and the Vulkan headers and loader.
#

HERE := $(abspath $(dir $(lastword $(MAKEFILE_LIST))))
ROOT := $(abspath $(HERE)/../..)
OUT ?= $(ROOT)/build/demo/cube
COMMON := $(HERE)/../common

CFLAGS ?= -O2 -Wall -Wextra
VULKAN_CFLAGS ?=
VULKAN_LIBS ?= -lvulkan
DEMO_CFLAGS := -std=c99 -D_POSIX_C_SOURCE=200809L
GLSLANG ?= glslangValidator
SPIRV_VAL ?= spirv-val

SOURCES := $(HERE)/main.c $(HERE)/cube.c $(HERE)/texture.c $(COMMON)/app.c $(COMMON)/display.c
HEADERS := $(HERE)/cube.h $(HERE)/texture.h $(HERE)/shaders/shaders.h $(COMMON)/app.h $(COMMON)/display.h

.PHONY: all run check shaders clean

all: $(OUT)/cube

$(OUT)/cube: $(SOURCES) $(HEADERS)
	@mkdir -p $(@D)
	$(CC) $(CFLAGS) $(VULKAN_CFLAGS) $(DEMO_CFLAGS) $(SOURCES) $(LDFLAGS) $(VULKAN_LIBS) -lm -o $@

run: $(OUT)/cube
	$(OUT)/cube

check: $(OUT)/cube
	$(OUT)/cube --offscreen --frames=3 --time=1.0 --save=$(OUT)/check.ppm
	sh $(COMMON)/check-image.sh $(OUT)/check.ppm 100

shaders:
	@mkdir -p $(OUT)
	$(GLSLANG) -V --target-env vulkan1.0 -o $(OUT)/cube.vert.spv $(HERE)/shaders/cube.vert
	$(GLSLANG) -V --target-env vulkan1.0 -o $(OUT)/cube.frag.spv $(HERE)/shaders/cube.frag
	$(SPIRV_VAL) --target-env vulkan1.0 $(OUT)/cube.vert.spv
	$(SPIRV_VAL) --target-env vulkan1.0 $(OUT)/cube.frag.spv
	sh $(COMMON)/make-shaders-header.sh CUBE_SHADERS_H cube_vert_spv $(OUT)/cube.vert.spv cube_frag_spv $(OUT)/cube.frag.spv > $(HERE)/shaders/shaders.h

clean:
	rm -f $(OUT)/cube $(OUT)/check.ppm $(OUT)/cube.vert.spv $(OUT)/cube.frag.spv
