# Moonphaser SoC v1 — Host JTAG Debug Tool
# Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib

CC      ?= gcc
CFLAGS  ?= -O2 -Wall -Wextra -Werror
LDFLAGS ?= -lusb-1.0

all: mp1-jtag

mp1-jtag: mp1-jtag.c
	$(CC) $(CFLAGS) -o $@ $< $(LDFLAGS)

clean:
	rm -f mp1-jtag

.PHONY: all clean
