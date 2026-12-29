# SPDX-License-Identifier: Zlib

#
# GHCI GPU Driver
# Copyright (C) 2026 Awe Morris
#

#
# Builds the ghci kernel module out of the kernel tree:
#
#   make                       for the running kernel
#   make KDIR=/usr/src/linux-headers-6.12.117+deb13-amd64
#   make dkms-source           a DKMS source tree in $(DKMS_SRC)
#
# The module is also built by DKMS from that tree (dkms.conf).

TOP := $(abspath $(CURDIR)/../..)
KDIR ?= /lib/modules/$(shell uname -r)/build
JOBS ?= 4
GHCI_VERSION := 0.1
DKMS_SRC ?= $(TOP)/build/linux/ghci-$(GHCI_VERSION)

SOURCES := Kbuild dkms.conf $(filter-out %.mod.c,$(wildcard *.c *.h)) compat/stdint.h \
	include/uapi/drm/ghci_drm.h

TESTS := test_ghci_validate test_ghci_disp_calc test_ghci_disp_mode test_ghci_disp_logic test_ghci_disp_seq test_ghci_disp_model test_ghci_pm_calc
RUN_TESTS := $(addprefix run-,$(TESTS))
TEST_BINS := $(addprefix $(CURDIR)/tests/,$(TESTS))
KMS_TEST_OUT ?= $(CURDIR)/tests/ghci_kms_test
SANITIZE := -g -fsanitize=address,undefined -fno-sanitize-recover=all

.PHONY: all modules clean test kms-test dkms-source $(RUN_TESTS)

all: modules

modules:
	$(MAKE) -j$(JOBS) -C $(KDIR) M=$(CURDIR) W=1 modules

test: $(RUN_TESTS)

# Every test except the validator test is built with ASan and UBSan.
$(RUN_TESTS): run-%: tests/%.c
	$(CC) -std=c11 -Wall -Wextra -Werror \
		$(if $(filter test_ghci_validate,$*),,$(SANITIZE)) \
		-I$(CURDIR) -I$(TOP)/include $< -o $(CURDIR)/tests/$*
	$(CURDIR)/tests/$*
	rm -f $(CURDIR)/tests/$*

# Real-hardware KMS test binary (built on demand; not run by `make test`).
kms-test: tests/ghci_kms_test.c
	$(CC) -std=c11 -Wall -Wextra -Werror -O2 \
		-I/usr/include/drm -I$(CURDIR)/include/uapi/drm \
		$< -o $(KMS_TEST_OUT)

clean:
	$(MAKE) -C $(KDIR) M=$(CURDIR) clean
	rm -f $(TEST_BINS) $(CURDIR)/tests/ghci_kms_test

# A tree that does not need the rest of the repository: the GHCI headers
# go to hw/.
dkms-source:
	mkdir -p $(DKMS_SRC)/hw $(DKMS_SRC)/compat $(DKMS_SRC)/include/uapi/drm
	for f in $(SOURCES); do cp $$f $(DKMS_SRC)/$$f; done
	cp $(TOP)/include/ghci_regs.h $(TOP)/include/ghci_cmd.h $(DKMS_SRC)/hw/
	sed -i 's/^PACKAGE_VERSION=.*/PACKAGE_VERSION="$(GHCI_VERSION)"/' \
		$(DKMS_SRC)/dkms.conf
