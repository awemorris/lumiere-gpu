# Moonphaser SoC v1 BootROM Makefile (RV64I)
# Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib

CROSS   ?= riscv64-linux-gnu-
CC      := $(CROSS)gcc
OBJCOPY := $(CROSS)objcopy
OBJDUMP := $(CROSS)objdump

CFLAGS  := -march=rv64i_zicsr_zifencei -mabi=lp64 -mcmodel=medany \
           -O2 -Wall -Wextra -nostdlib -nostartfiles -ffreestanding \
           -fno-pic -fno-pie -fno-builtin
LDFLAGS := -T link.ld -nostdlib -static -no-pie -Wl,--gc-sections -Wl,--build-id=none -Wl,-Map=bootrom.map

HAVE_CROSS := $(shell command -v $(CC) >/dev/null 2>&1 && echo 1 || echo 0)

.PHONY: all clean dump

all: bootrom.hex bootrom.dump

bootrom.elf: boot.S bootrom.c link.ld
	$(CC) $(CFLAGS) $(LDFLAGS) -o $@ boot.S bootrom.c

bootrom.bin: bootrom.elf
	$(OBJCOPY) -O binary $< $@

ifeq ($(HAVE_CROSS),1)
bootrom.hex: bootrom.bin
	python3 -c '\
import struct; \
data = open("bootrom.bin", "rb").read(); \
pad = (-len(data)) & 3; \
data += b"\x00" * pad; \
words = list(struct.unpack("<%dI" % (len(data)//4), data)); \
used = len(words); \
assert used <= 8192, "BootROM exceeds 32 KiB!"; \
words += [0x00000013] * (8192 - used); \
open("bootrom.hex", "w").write("\n".join("%08x" % w for w in words) + "\n"); \
print("bootrom.hex: %d code/rodata bytes (%d/8192 words, padded with RV64I NOP)" % (len(data), used))'
else
bootrom.hex:
	@test -s $@ || { echo "mp1-bootrom: $(CC) not found and $@ is missing" >&2; exit 1; }
endif

bootrom.dump: bootrom.elf
	$(OBJDUMP) -d -S $< > $@

clean:
	rm -f bootrom.elf bootrom.bin bootrom.dump bootrom.map
