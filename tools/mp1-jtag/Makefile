# Moonphaser SoC v1 — Host JTAG Debug Tool
# Copyright (C) 2026 Awe Morris; SPDX-License-Identifier: Zlib

CC       ?= gcc
CFLAGS   ?= -O2 -Wall -Wextra -Werror
LDFLAGS  ?= -lusb-1.0

RV_GCC   ?= riscv64-linux-gnu-gcc
RV_OBJC  ?= riscv64-linux-gnu-objcopy
RV_FLAGS := -march=rv64i_zicsr -mabi=lp64 -Os -ffreestanding -nostdlib \
            -nostartfiles -static -Wall -Wextra -Werror \
            -Wl,--build-id=none -Wl,--no-warn-rwx-segments

SDH_SRCS := sd_helper/start.S sd_helper/sd_helper.c sd_helper/link.ld sd_helper_proto.h

all: mp1-jtag

sd_helper/sd_helper.elf: $(SDH_SRCS)
	$(RV_GCC) $(RV_FLAGS) -Wl,-Tsd_helper/link.ld -o $@ sd_helper/start.S sd_helper/sd_helper.c

sd_helper/sd_helper.bin: sd_helper/sd_helper.elf
	$(RV_OBJC) -O binary $< $@

sd_helper_blob.h: sd_helper/sd_helper.bin
	python3 -c 'import sys; d=open(sys.argv[1],"rb").read(); \
	out=open(sys.argv[2],"w"); \
	out.write("/* Auto-generated from sd_helper.bin; do not edit manually. */\n"); \
	out.write("#ifndef MP1_SD_HELPER_BLOB_H\n#define MP1_SD_HELPER_BLOB_H\n#include <stdint.h>\n"); \
	out.write("static const uint8_t sd_helper_blob[] = {\n"); \
	[out.write("\t" + ", ".join("0x%02x" % b for b in d[i:i+16]) + ",\n") for i in range(0, len(d), 16)]; \
	out.write("};\n#endif\n")' $< $@

mp1-jtag: mp1-jtag.c sd_helper_proto.h sd_helper_blob.h
	$(CC) $(CFLAGS) -o $@ mp1-jtag.c $(LDFLAGS)

clean:
	rm -f mp1-jtag sd_helper/sd_helper.elf sd_helper/sd_helper.bin sd_helper_blob.h

.PHONY: all clean
