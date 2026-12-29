# SPDX-License-Identifier: Zlib
#
# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# Out-of-tree build wrapper for the ikvf and ikvf_ghci kernel modules.

KDIR ?= /lib/modules/$(shell uname -r)/build
JOBS ?= 4
PYTHON3 ?= /usr/bin/python3
IKVF_TESTS ?= 0
ZED_COMMIT := $(shell sed -n '1s/^zedBSD //p' $(CURDIR)/zed/MANIFEST)

ifeq ($(findstring -j,$(MAKEFLAGS))$(findstring --jobserver,$(MAKEFLAGS)),)
MAKE_JOBS := -j$(JOBS)
else
MAKE_JOBS :=
endif

KBUILD_ARGS := -C $(KDIR) M=$(CURDIR) W=1 PYTHON3=$(PYTHON3) IKVF_ZED_COMMIT=$(ZED_COMMIT) IKVF_TESTS=$(IKVF_TESTS)
ifneq ($(ARCH),)
KBUILD_ARGS += ARCH=$(ARCH)
endif
ifneq ($(CROSS_COMPILE),)
KBUILD_ARGS += CROSS_COMPILE=$(CROSS_COMPILE)
endif

.PHONY: all modules check deps test test-zed-sync test-mmap-admission test-mmap-admission-mutations test-pmem-mmap test-reply-ioctls test-compile-time clean

all: modules

modules:
	$(MAKE) $(MAKE_JOBS) $(KBUILD_ARGS) modules

check:
	$(PYTHON3) -I $(CURDIR)/tools/zed-sync.py --check

deps:
	$(PYTHON3) -I $(CURDIR)/tools/zed-sync.py --deps

test: test-zed-sync test-mmap-admission test-pmem-mmap test-reply-ioctls

test-zed-sync:
	$(PYTHON3) -I $(CURDIR)/tests/zed-sync/run.py

test-mmap-admission:
	/bin/sh $(CURDIR)/tests/mmap-admission/run.sh

test-mmap-admission-mutations:
	/bin/sh $(CURDIR)/tests/mmap-admission/mutations.sh

test-pmem-mmap:
	/bin/sh $(CURDIR)/tests/pmem-mmap/run.sh

test-reply-ioctls:
	/bin/sh $(CURDIR)/tests/reply-ioctls/run.sh

test-compile-time:
	$(MAKE) -C $(CURDIR)/tests/compile-time test

clean:
	$(MAKE) $(KBUILD_ARGS) clean
