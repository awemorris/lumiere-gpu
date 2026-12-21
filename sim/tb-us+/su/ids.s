# Lumiere GPU
# Copyright (C) 2026 Awe Morris
#
# SPDX-License-Identifier: Zlib

# SU test (atg_su_ids_tb): the compute IDs.  Every invocation writes 8 words
# at 0x8000 + ((group linear) * 64 + lidn) * 32: lidx, lidy, lidz, lidn,
# wgx, wgy, wgz and lidy again (read as a store operand).  Operands 109-111
# come right after instructions with other operands, so a read that took the
# previous instruction's operand number shows in the results.

	mul r1, wgz, nwgy
	add r1, r1, wgy
	mul r1, r1, nwgx
	add r1, r1, wgx
	slli r1, r1, 6
	add r1, r1, lidn
	slli r1, r1, 5
	movi r2, 0x8000
	add r2, r2, r1
	add r3, lidx, zero
	add r4, lidy, zero
	add r5, lidz, zero
	add r6, lidn, zero
	sw r3, 0(r2)
	sw r4, 4(r2)
	sw r5, 8(r2)
	sw r6, 12(r2)
	sw wgx, 16(r2)
	sw wgy, 20(r2)
	sw wgz, 24(r2)
	sw lidy, 28(r2)
	end
