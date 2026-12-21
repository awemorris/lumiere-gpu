# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# SPDX-License-Identifier: Zlib

# SU test (atg_su_ldswg_tb): shared memory of concurrent workgroups.  Each
# workgroup of 32 writes wgx * 1000 + lidn to LDS word lidn, waits at the
# barrier and in a loop, reads the word back and stores it at
# 0x8000 + (wgx * 32 + lidn) * 4.  A workgroup that shares the LDS with
# another one in flight reads the other's values.

	slli r1, lidn, 2
	movi r2, 1000
	mul r2, r2, wgx
	add r2, r2, lidn
	sts r2, 0(r1)
	bar
	movi r5, 200
	movi r10, 0
wait:
	addi r5, r5, -1
	slt r11, r10, r5
	bany r11, wait
	lds r3, 0(r1)
	slli r6, wgx, 5
	add r6, r6, lidn
	slli r6, r6, 2
	movi r7, 0x8000
	add r7, r7, r6
	sw r3, 0(r7)
	end
