#!/usr/bin/env python3
# Amaterrace GPU
# Copyright (C) 2026 Awe Morris
# SPDX-License-Identifier: Zlib
"""Rewrites the ring of a scene file of sim/vec into GHCI packets.

  scene_ring.py IN OUT

IN is a scene whose R words set the STATE directly (SET_REG, DRAW, FENCE);
OUT draws the same with GHCI 1.1 packets (spec/ghci-1.1.md sections 7 and
8), with the pipeline states, render pass descriptors and descriptor tables
as new I lines above the scene's own memory.  The I and E lines (and the C
and F lines) of IN are copied unchanged.  A W line "W addr value" tells the
testbench to wait for that memory word (the fence) before it reads memory.
A STATE word or an operation that has no translation stops the run.
"""

import os
import struct
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'mk'))
import gsi1dis  # noqa: E402

M32 = 0xFFFFFFFF

# The ring, above everything the scene and this script place (the
# testbench's RING).
RING_BASE = 0x000F0000

# Operations of the input ring: [29:24] of a header, [7:0] payload words.
OP_SET_REG, OP_BLT, OP_DRAW, OP_DISPATCH, OP_FENCE, OP_WAIT_IDLE = 1, 2, 3, 4, 5, 6
OP_LOAD_CONST, OP_LOAD_PROGRAM, OP_INVALIDATE, OP_QUERY = 7, 8, 12, 14

# STATE words (spec/atg3.md, the STATE map).
S_BLT = 0x000		# + 0..14 blitter registers
S_TOPOLOGY, S_INDEX_FORMAT, S_FIRST, S_COUNT = 0x020, 0x022, 0x023, 0x024
S_PRIM_RESTART, S_INSTANCE_COUNT, S_FIRST_INSTANCE, S_VERTEX_OFFSET = 0x025, 0x026, 0x027, 0x028
S_ATTR = 0x030		# + 2k the base, + 2k + 1 the stride and format
S_VIEWPORT = 0x050	# x scale, y scale, x offset, y offset, z scale, z offset
S_SCISSOR_MIN, S_SCISSOR_MAX, S_CULL = 0x056, 0x057, 0x058
S_DEPTH_CLAMP, S_RAST_MODE = 0x059, 0x05A
S_VARYING_COUNT, S_PROVOKING, S_MS_CTRL, S_SAMPLE_KILL = 0x05B, 0x05D, 0x05E, 0x05F
S_DEPTH_BIAS_CONST, S_DEPTH_BIAS_SLOPE, S_DEPTH_BIAS_CLAMP = 0x060, 0x061, 0x062
S_LINE_WIDTH = 0x063
S_RT_BASE, S_RT_STRIDE, S_RT_FORMAT, S_RT_SIZE = 0x070, 0x071, 0x072, 0x073
S_DS_BASE, S_DS_STRIDE, S_DEPTH = 0x074, 0x075, 0x076
S_STENCIL_FRONT, S_STENCIL_OPS, S_STENCIL_BACK = 0x077, 0x078, 0x079
S_BLEND, S_BLEND_CONST, S_WRITE_MASK, S_RT_FORMATS = 0x07A, 0x07B, 0x07C, 0x07D
S_RT1_BASE, S_BLEND1 = 0x07E, 0x084
S_BLEND_CONST_R = 0x087
S_DEPTH_BOUNDS_MIN, S_DEPTH_BOUNDS_MAX, S_ROP_CTRL = 0x08B, 0x08C, 0x08D
S_TU = 0x090		# + 16 s + word, 16 slots
S_TU_VS = 0x200		# + 16 s + word, vertex stage slots
S_VS_BASE, S_FS_BASE = 0x190, 0x192
S_ATTR_DST = 0x1C0	# + k
S_ATTR_LIMIT = 0x1D0	# + k
NATTR = 16

KNOWN = ({S_TOPOLOGY, S_INDEX_FORMAT, S_FIRST, S_COUNT, S_PRIM_RESTART,
          S_INSTANCE_COUNT, S_FIRST_INSTANCE, S_VERTEX_OFFSET, S_SCISSOR_MIN,
          S_SCISSOR_MAX, S_CULL, S_DEPTH_CLAMP, S_RAST_MODE, S_VARYING_COUNT,
          S_PROVOKING, S_MS_CTRL, S_SAMPLE_KILL, S_DEPTH_BIAS_CONST,
          S_DEPTH_BIAS_SLOPE, S_DEPTH_BIAS_CLAMP, S_LINE_WIDTH, S_RT_BASE,
          S_RT_STRIDE, S_RT_FORMAT, S_RT_SIZE, S_DS_BASE, S_DS_STRIDE,
          S_DEPTH, S_STENCIL_FRONT, S_STENCIL_OPS, S_STENCIL_BACK, S_BLEND,
          S_BLEND_CONST, S_WRITE_MASK, S_RT_FORMATS, S_DEPTH_BOUNDS_MIN,
          S_DEPTH_BOUNDS_MAX, S_ROP_CTRL, S_VS_BASE, S_FS_BASE}
         | set(range(S_BLT, S_BLT + 15))
         | set(range(S_ATTR, S_ATTR + 2 * NATTR))
         | set(range(S_VIEWPORT, S_VIEWPORT + 6))
         | set(range(S_RT1_BASE, S_RT1_BASE + 6))
         | set(range(S_BLEND1, S_BLEND1 + 3))
         | set(range(S_BLEND_CONST_R, S_BLEND_CONST_R + 4))
         | set(range(S_TU, S_TU + 256))
         | set(range(S_TU_VS, S_TU_VS + 256))
         | set(range(S_ATTR_DST, S_ATTR_DST + NATTR))
         | set(range(S_ATTR_LIMIT, S_ATTR_LIMIT + NATTR)))

# GhciFormat codes (include/ghci_cmd.h).
F_R8_UNORM, F_R5G6B5, F_RGBA8, F_BGRA8 = 0x10, 0x02, 0x20, 0x28
F_R32F, F_RG32F, F_RGB32F, F_RGBA32F = 0x54, 0x5C, 0x64, 0x6C
F_D16, F_D32F, F_D24S8 = 0x70, 0x72, 0x74

# VkFormat -> (GhciFormat, components, bytes)
VK_TO_GHCI = {
    3: (0x01, 4, 2), 4: (0x02, 3, 2), 8: (0x03, 4, 2),
    9: (0x10, 1, 1), 10: (0x11, 1, 1), 13: (0x12, 1, 1), 14: (0x13, 1, 1),
    16: (0x18, 2, 2), 17: (0x19, 2, 2), 20: (0x1A, 2, 2), 21: (0x1B, 2, 2),
    37: (0x20, 4, 4), 38: (0x21, 4, 4), 41: (0x22, 4, 4), 42: (0x23, 4, 4),
    43: (0x24, 4, 4), 44: (0x28, 4, 4), 50: (0x2C, 4, 4),
    64: (0x04, 4, 4), 68: (0x05, 4, 4),
    70: (0x30, 1, 2), 71: (0x31, 1, 2), 74: (0x32, 1, 2), 75: (0x33, 1, 2), 76: (0x34, 1, 2),
    77: (0x38, 2, 4), 78: (0x39, 2, 4), 81: (0x3A, 2, 4), 82: (0x3B, 2, 4), 83: (0x3C, 2, 4),
    91: (0x40, 4, 8), 92: (0x41, 4, 8), 95: (0x42, 4, 8), 96: (0x43, 4, 8), 97: (0x44, 4, 8),
    98: (0x52, 1, 4), 99: (0x53, 1, 4), 100: (0x54, 1, 4),
    101: (0x5A, 2, 8), 102: (0x5B, 2, 8), 103: (0x5C, 2, 8),
    104: (0x62, 3, 12), 105: (0x63, 3, 12), 106: (0x64, 3, 12),
    107: (0x6A, 4, 16), 108: (0x6B, 4, 16), 109: (0x6C, 4, 16),
    122: (0x06, 3, 4), 123: (0x07, 3, 4),
    124: (0x70, 1, 2), 125: (0x71, 1, 4), 126: (0x72, 1, 4), 127: (0x73, 1, 1),
    129: (0x74, 2, 4), 130: (0x75, 2, 8),
    147: (0x90, 3, 8), 148: (0x91, 3, 8), 149: (0x92, 4, 8), 150: (0x93, 4, 8),
    151: (0x94, 4, 16), 152: (0x95, 4, 16), 153: (0x96, 1, 8), 154: (0x97, 1, 8),
    155: (0x98, 2, 16), 156: (0x99, 2, 16),
}

# The vertex format codes of ATTR_DESC [31:16] and their GhciFormat and
# components.
ATTR_FORMATS = {0: (F_R32F, 1), 1: (F_RG32F, 2), 2: (F_RGB32F, 3), 3: (F_RGBA32F, 4),
                4: (F_RGBA8, 4)}
# RT_FORMAT of the input.
RT_FORMATS = {0: (F_BGRA8, 4), 1: (F_RGBA8, 4), 2: (F_R5G6B5, 2)}
# The image formats of a texture slot's word 2, [7:4].
TEX_FORMATS = {0: F_RGBA8, 1: F_BGRA8, 2: F_D24S8, 3: F_D32F, 4: F_R5G6B5}


class Unsupported(Exception):
    pass


def f32(bits):
    return struct.unpack('<f', struct.pack('<I', bits & M32))[0]


def bits_of(x):
    return struct.unpack('<I', struct.pack('<f', x))[0]


class Out:
    """The output ring, the new memory and its allocator."""

    def __init__(self, base):
        self.base = base
        self.next = base
        self.ring = []
        self.mem = []
        self.same = {}

    def place(self, words):
        """The words at a new 64-byte aligned address (one copy of equal
        contents)."""
        key = tuple(words)
        if key not in self.same:
            a = self.next
            self.next = (a + 4 * len(words) + 63) & ~63
            if self.next > RING_BASE:
                raise Unsupported('the new memory reaches the ring')
            self.mem += [(a + 4 * k, w & M32) for k, w in enumerate(words)]
            self.same[key] = a
        return self.same[key]

    def packet(self, opcode, words=(), flags=0):
        self.ring.append(opcode | (len(words) + 1) << 8 | flags << 16)
        self.ring.extend(w & M32 for w in words)


class Scene:
    def __init__(self, init, out, regs):
        self.init = init		# address -> word of the input's I lines
        self.out = out
        self.regs = regs		# registers a program gets
        self.s = {}
        self.pass_desc = None		# the open render pass
        self.bound = {}			# the last value of each bind
        self.query_active = False
        self.query_va = 0
        self.next_query_va = None

    def st(self, idx):
        return self.s.get(idx, 0)

    def set_reg(self, idx, v):
        if idx not in KNOWN:
            raise Unsupported('STATE 0x%03x has no translation' % idx)
        self.s[idx] = v

    def bind(self, what, opcode, words, flags=0):
        key = (opcode, flags, tuple(words))
        if self.bound.get(what) != key:
            self.out.packet(opcode, words, flags)
            self.bound[what] = key

    def program(self, base):
        """The assembly lines of the program at base."""
        words = []
        a = base
        while a in self.init and a + 4 in self.init and a < base + 0x400:
            words.append(self.init[a] | self.init[a + 4] << 32)
            a += 8
        if not words:
            raise Unsupported('no program at %08x' % base)
        lines = [ln.strip() for ln in gsi1dis.disassemble(words, False)]
        if 'end' in lines:
            lines = lines[:lines.index('end') + 1]
        return lines

    def fs_flags(self, base):
        flags = 0
        for ln in self.program(base):
            op = ln.split()[0] if ln.split() else ''
            if op == 'kill' or op.startswith('kill.'):
                flags |= 1 << 18
            elif op == 'exp':
                target = int(ln.split(',')[-1].strip(), 0)
                if target == 0x104:
                    flags |= 1 << 17
                elif target == 0x105:
                    flags |= 1 << 18
            elif op.startswith(('sw', 'sb', 'sh', 'st.', 'amo')):
                raise Unsupported('program at %08x: "%s"' % (base, ln))
        return flags

    def attributes(self):
        """(slot, format, stride, limit) of every enabled attribute."""
        out = []
        reg = 0
        for k in range(NATTR):
            dst = self.st(S_ATTR_DST + k)
            if dst == 0:
                continue
            desc = self.st(S_ATTR + 2 * k + 1)
            vk = dst >> 24
            if vk:
                if vk not in VK_TO_GHCI:
                    raise Unsupported('attribute %d: VkFormat %d' % (k, vk))
                fmt, n, _ = VK_TO_GHCI[vk]
            else:
                if desc >> 16 not in ATTR_FORMATS:
                    raise Unsupported('attribute %d: descriptor %08x destination %08x' % (k, desc, dst))
                fmt, n = ATTR_FORMATS[desc >> 16]
            if dst & 63 != reg or (dst >> 6 & 3) + 1 != n:
                raise Unsupported('attribute %d: destination %02x, a pipeline gives r%d, %d '
                                  'components' % (k, dst, reg, n))
            reg += n
            lim = self.st(S_ATTR_LIMIT + k)
            size = (lim & 0x7FFFFFFF) if (lim & 0x80000000) else 0x00100000
            out.append((k, fmt, desc & 0xFFFF, size))
        return out

    def depth_format(self):
        dep = self.st(S_DEPTH)
        if dep & 0x80:
            return F_D16
        if dep & 0x40:
            return F_D32F
        if dep & 0x20:
            return F_D24S8
        return 0

    def render_pass(self):
        d = [0] * 48
        rt_fmts = self.st(S_RT_FORMATS)
        if self.st(S_RT_FORMAT) not in RT_FORMATS:
            raise Unsupported('RT_FORMAT %d' % self.st(S_RT_FORMAT))
        fmt0, _ = RT_FORMATS[self.st(S_RT_FORMAT)]
        if rt_fmts & 0xFF:
            fmt0 = VK_TO_GHCI[rt_fmts & 0xFF][0]
        if self.st(S_RT_BASE):
            d[0:4] = [self.st(S_RT_BASE), 0, self.st(S_RT_STRIDE), fmt0]
        for k in range(1, 4):
            base = self.st(S_RT1_BASE + 2 * (k - 1))
            stride = self.st(S_RT1_BASE + 2 * (k - 1) + 1)
            vk = (rt_fmts >> (8 * k)) & 0xFF
            if base:
                fk = VK_TO_GHCI[vk][0] if vk else fmt0
                d[4 * k:4 * k + 4] = [base, 0, stride, fk]
        dfmt = self.depth_format()
        if dfmt and self.st(S_DS_BASE):
            d[32:36] = [self.st(S_DS_BASE), 0, self.st(S_DS_STRIDE), dfmt]
        w, h = self.st(S_RT_SIZE) & 0xFFFF, self.st(S_RT_SIZE) >> 16
        d[40] = w | h << 16
        d[41] = 1 | self.samples() << 16
        va = self.out.place(d)
        if va != self.pass_desc:
            self.end_pass()
            self.out.packet(0x2B, [va, 0, 0, w | h << 16, 0, 0, 0, 0, 0])
            self.pass_desc = va

    def samples(self):
        ms = self.st(S_MS_CTRL) & 3
        return 4 if ms == 2 else (2 if ms == 1 else 1)

    def end_pass(self):
        if self.pass_desc is not None:
            self.out.packet(0x2C)
            self.pass_desc = None

    def pipeline(self, attrs):
        d = [0] * 32
        d[0] = self.st(S_VS_BASE)
        d[2] = self.st(S_FS_BASE)
        topo = self.st(S_TOPOLOGY)
        if topo > 5:
            raise Unsupported('TOPOLOGY %d' % topo)
        dclamp = self.st(S_DEPTH_CLAMP) & 1
        d[8] = topo | (self.st(S_PRIM_RESTART) & 1) << 3 | dclamp << 4 | self.ms_flags()
        cull = self.st(S_CULL)
        if cull & ~7:
            raise Unsupported('CULL %08x' % cull)
        rast = self.st(S_RAST_MODE)
        dbias_en = rast & 1
        rdisc = (rast >> 6) & 1
        lw = self.st(S_LINE_WIDTH)
        lw44 = max(16, (lw >> 4) & 0xFF) if lw else 16
        # CULL [2]: counterclockwise is front; the pipeline's bit: clockwise is.
        d[9] = (cull & 3 | (0 if cull & 4 else 1) << 2 | dbias_en << 5
                | lw44 << 6 | rdisc << 14)
        dep = self.st(S_DEPTH)
        ds_word = 0
        if self.depth_format() and self.st(S_DS_BASE):
            ds_word |= dep & 0x1F
            if dep & 0x100:
                sf = self.st(S_STENCIL_FRONT)
                sb = self.st(S_STENCIL_BACK)
                sops = self.st(S_STENCIL_OPS)
                f_ops = sops & 0x1FF
                b_ops = (sops >> 16) & 0x1FF
                f_cmp = (sf >> 24) & 7
                b_cmp = (sb >> 24) & 7
                sep = 1 if (b_ops != f_ops or b_cmp != f_cmp) else 0
                ds_word |= (1 << 5) | (f_ops << 6) | (f_cmp << 15) | (b_ops << 18) | (b_cmp << 27) | (sep << 30)
        d[10] = ds_word
        blend = self.st(S_BLEND)
        d[11] = self.blend_word(blend) | (self.st(S_WRITE_MASK) & 0xF) << 27
        varying = self.st(S_VARYING_COUNT)
        regs = 63 if varying > 16 else self.regs
        d[13] = regs | regs << 8 | (varying + 3) // 4 << 24
        ms_ctrl = self.st(S_MS_CTRL)
        d[15] = self.fs_flags(self.st(S_FS_BASE)) | (1 << 16 if (ms_ctrl & 0x10) else 0)
        for k, fmt, _, _ in attrs:
            base = self.st(S_ATTR + 2 * k)
            d[16 + k] = fmt | k << 8
            if base == 0:
                raise Unsupported('attribute %d has no base' % k)
        if self.st(S_PROVOKING):
            raise Unsupported('PROVOKING %d' % self.st(S_PROVOKING))
        return self.out.place(d)

    def ms_flags(self):
        ms_ctrl = self.st(S_MS_CTRL)
        smask = (~self.st(S_SAMPLE_KILL)) & 0xF
        return (smask << 12
                | (1 << 11 if (ms_ctrl & 0x20) else 0)
                | (1 << 10 if (ms_ctrl & 0x100) else 0))

    def blend_word(self, blend):
        if not (blend & 1):
            return 0
        return (1
                | ((blend >> 1) & 0xF) << 1 | ((blend >> 23) & 1) << 5
                | ((blend >> 5) & 0xF) << 6 | ((blend >> 24) & 1) << 10
                | ((blend >> 9) & 0x7) << 11
                | ((blend >> 12) & 0xF) << 14 | ((blend >> 25) & 1) << 18
                | ((blend >> 16) & 0xF) << 19 | ((blend >> 26) & 1) << 23
                | ((blend >> 20) & 0x7) << 24)

    def sampler(self, s, lod):
        wrap = [s >> 2 * k & 3 for k in range(3)]
        for k in range(3):
            if lod >> k & 1:
                wrap[k] = 4
        border = s >> 13 & 7
        if border > 5:
            raise Unsupported('sampler %08x: custom border colour' % s)
        bias = s >> 19
        bias -= bias >> 12 << 13
        max_lod = 0xFFF - (lod >> 12 & 0xFFF)
        if max_lod == 0xFFF:
            max_lod = 0xFF
        elif max_lod & 0xF or max_lod > 0xFF0:
            raise Unsupported('sampler LOD %08x: maxLod has no 4.4 form' % lod)
        else:
            max_lod >>= 4
        return [s >> 7 & 1 | (s >> 6 & 1) << 8 | (s >> 8 & 1) << 16 | wrap[0] << 24,
                wrap[1] | wrap[2] << 8 | (s >> 9 & 1) << 16 | (s >> 10 & 7) << 24,
                bias & 0xFFFF | (lod >> 4 & 0xFF) << 16 | max_lod << 24,
                1 | (0, 0, 1, 1, 2, 2)[border] << 8 | (s >> 16 & 1) << 24]

    def texture(self, t):
        """The 32-byte texture descriptor of a slot's 16 words t."""
        base, size, image, stride, fmt, row = t[0], t[1], t[2], t[3], t[6], t[7]
        if any(t[8:]):
            raise Unsupported('texture slot words %s' % ' '.join('%08x' % w for w in t))
        levels = image & 0xF
        code = image >> 4 & 0xF
        tiled = image >> 8 & 1
        view = image >> 9 & 7
        ms_bits = image >> 12 & 3
        samples = 4 if ms_bits == 2 else (2 if ms_bits == 1 else 1)
        count = image >> 16
        vk = fmt & 0xFF
        if vk:
            if vk not in VK_TO_GHCI:
                raise Unsupported('TEX_FORMAT VkFormat %d' % vk)
            gfmt = VK_TO_GHCI[vk][0]
        else:
            if code not in TEX_FORMATS:
                raise Unsupported('TEX_IMAGE %08x' % image)
            gfmt = TEX_FORMATS[code]
        if (image >> 14 & 3) or view > 3 or row > 3 or levels == 0:
            raise Unsupported('TEX_IMAGE %08x' % image)
        flags = tiled | ((fmt >> 8) & 1) << 2 | row << 3
        dim, depth = 1, 1
        if view == 1:
            flags |= 1 << 5
            depth = count
        elif view == 2:
            dim, depth = 2, count
        elif view == 3:
            dim, depth = 3, 6
        swz = (fmt >> 9) & 0xFFF
        swizzle = 0
        for c in range(4):
            s = (swz >> (3 * c)) & 7
            g = (s - 1) if 1 <= s <= 6 else (2 + c)
            swizzle |= g << (3 * c)
        return [base, 0, size, depth | gfmt << 16 | levels << 24, 0, stride,
                samples | dim << 8 | flags << 16, swizzle]

    def descriptors(self):
        vs_tex = any(ln.split() and ln.split()[0].startswith('tex')
                     for ln in self.program(self.st(S_VS_BASE)))
        fs_tex = any(ln.split() and ln.split()[0].startswith('tex')
                     for ln in self.program(self.st(S_FS_BASE)))
        bases = ([S_TU] if fs_tex or not vs_tex else []) + ([S_TU_VS] if vs_tex else [])
        slots = {}
        for base_reg in bases:
            for s in range(16):
                t = [self.st(base_reg + 16 * s + k) for k in range(16)]
                if any(t):
                    slots[s] = t
        if not slots:
            return
        n = max(slots) + 1
        textures, samplers = [], []
        for s in range(n):
            t = slots.get(s)
            textures += self.texture(t) if t else [0] * 8
            samplers += self.sampler(t[4], t[5]) if t else [0] * 4
        va = self.out.place(textures)
        self.bind('textures', 0x23, [va, 0, len(textures) // 4 << 16])
        va = self.out.place(samplers)
        self.bind('samplers', 0x23, [va, 0, len(samplers) // 4 << 16], 1 << 2)

    def dynamic_state(self):
        if self.st(S_RAST_MODE) & 1:
            self.bind('depth_bias', 0x26, [1, self.st(S_DEPTH_BIAS_CONST),
                      self.st(S_DEPTH_BIAS_SLOPE), self.st(S_DEPTH_BIAS_CLAMP), 0])
        if self.st(S_ROP_CTRL) & 2:
            bc = [self.st(S_BLEND_CONST_R + k) for k in range(4)]
            self.bind('blend_const', 0x26, [2] + bc)
        elif self.st(S_BLEND_CONST):
            c = self.st(S_BLEND_CONST)
            bc = [bits_of(((c >> (8 * k)) & 0xFF) / 255.0) for k in range(4)]
            self.bind('blend_const', 0x26, [2] + bc)
        if self.st(S_DEPTH) & 0x100:
            sf = self.st(S_STENCIL_FRONT)
            sb = self.st(S_STENCIL_BACK)
            pf = ((sf >> 8) & 0xFF) | (((sf >> 16) & 0xFF) << 8) | ((sf & 0xFF) << 16)
            pb = ((sb >> 8) & 0xFF) | (((sb >> 16) & 0xFF) << 8) | ((sb & 0xFF) << 16)
            self.bind('stencil', 0x26, [3, pf, pb, 0, 0])
        wm = self.st(S_WRITE_MASK)
        for k in range(1, 4):
            if self.st(S_RT1_BASE + 2 * (k - 1)):
                bw = self.blend_word(self.st(S_BLEND1 + k - 1)) | ((wm >> (4 * k)) & 0xF) << 27
                self.bind('blend%d' % k, 0x26, [7 + k, bw, 0, 0, 0])

    def viewport(self):
        sx, sy, ox, oy, zs, zo = [f32(self.st(S_VIEWPORT + k)) for k in range(6)]
        words = [bits_of(v) for v in (ox - sx, oy - sy, 2 * sx, 2 * sy, zo, zo + zs)]
        back = (f32(words[0]) + f32(words[2]) / 2, f32(words[1]) + f32(words[3]) / 2,
                f32(words[5]) - f32(words[4]))
        if [bits_of(v) for v in back] != [bits_of(v) for v in (ox, oy, zs)]:
            raise Unsupported('viewport %s has no exact form' % [sx, sy, ox, oy, zs, zo])
        self.bind('viewport', 0x24, words)

    def scissor(self):
        lo, hi = self.st(S_SCISSOR_MIN), self.st(S_SCISSOR_MAX)
        if hi == 0:
            lo, hi = 0, self.st(S_RT_SIZE)
        x, y = lo & 0xFFFF, lo >> 16
        w, h = max(0, (hi & 0xFFFF) - x), max(0, (hi >> 16) - y)
        self.bind('scissor', 0x25, [x, y, w, h])

    def draw(self):
        self.render_pass()
        if (self.st(S_ROP_CTRL) & 1) and not self.query_active:
            va = self.next_query_va() if self.next_query_va else 0
            self.out.packet(0x36, [va, 0, 1 << 24])
            self.query_active = True
            self.query_va = va
        attrs = self.attributes()
        va = self.pipeline(attrs)
        prev_pipe = self.bound.get('pipeline')
        self.bind('pipeline', 0x20, [va, 0])
        if self.bound.get('pipeline') != prev_pipe:
            for k in ('stencil', 'depth_bounds', 'blend1', 'blend2', 'blend3'):
                self.bound.pop(k, None)
        self.dynamic_state()
        for k, _, stride, size in attrs:
            self.bind('vertex%d' % k, 0x21,
                      [k | 1 << 16, self.st(S_ATTR + 2 * k), 0, size, stride])
        self.descriptors()
        self.viewport()
        self.scissor()
        if self.st(S_INDEX_FORMAT) or self.st(S_VERTEX_OFFSET):
            raise Unsupported('an indexed draw')
        self.out.packet(0x27, [self.st(S_COUNT), self.st(S_INSTANCE_COUNT), self.st(S_FIRST),
                               self.st(S_FIRST_INSTANCE)])

    def wait_idle(self):
        self.end_pass()
        self.out.packet(0x31, [0, 0, 1])

    def invalidate(self, flags):
        self.end_pass()
        bflags = 0
        if flags & 1:
            bflags |= 1 << 4
        if flags & 2:
            bflags |= 1 << 2
        if bflags:
            self.out.packet(0x31, [0, 0, bflags])

    def blt(self):
        self.end_pass()
        op = self.st(S_BLT + 0)
        kind = op & 0xF
        dst = self.st(S_BLT + 1)
        dst_stride = self.st(S_BLT + 2)
        src = self.st(S_BLT + 3)
        src_stride = self.st(S_BLT + 4)
        dst_xy = self.st(S_BLT + 5)
        src_xy = self.st(S_BLT + 6)
        size = self.st(S_BLT + 7)
        cmin = self.st(S_BLT + 9)
        cmax = self.st(S_BLT + 10)
        rsv = self.st(S_BLT + 11)
        dx, dy = dst_xy & 0xFFFF, dst_xy >> 16
        sx, sy = src_xy & 0xFFFF, src_xy >> 16
        w, h = size & 0xFFFF, size >> 16
        if cmax:
            cx0, cy0 = cmin & 0xFFFF, cmin >> 16
            cx1, cy1 = cmax & 0xFFFF, cmax >> 16
            nx0, ny0 = max(dx, cx0), max(dy, cy0)
            nx1, ny1 = min(dx + w, cx1), min(dy + h, cy1)
            sx += nx0 - dx
            sy += ny0 - dy
            dx, dy = nx0, ny0
            w, h = max(0, nx1 - nx0), max(0, ny1 - ny0)
        if kind == 0:
            keep = (op >> 16) & 0xF
            px_code = (op >> 8) & 3
            c0 = self.st(S_BLT + 8)
            c1 = self.st(S_BLT + 12)
            if keep == 0x8:
                tmp_va = self.out.place([c0] * (w * h))
                self.out.packet(0x41, [tmp_va, 0, dst, 0, w * 4, dst_stride,
                                       0, dx | dy << 16, w | h << 16, F_D24S8 | (1 << 10)])
            elif px_code == 2:
                tmp_va = self.out.place([c0, c1] * (w * h))
                self.out.packet(0x41, [tmp_va, 0, dst, 0, w * 8, dst_stride,
                                       0, dx | dy << 16, w | h << 16, F_RG32F])
            else:
                raise Unsupported('BLT fill op %08x' % op)
            return
        if kind == 1:
            keep = (op >> 16) & 0xF
            px_code = (op >> 8) & 3
            if keep == 0x7:
                flags = F_D24S8 | (2 << 10)
            elif (op >> 13) & 1:
                flags = F_RGBA32F
            elif px_code == 3:
                flags = F_R8_UNORM
            else:
                raise Unsupported('BLT copy op %08x' % op)
            self.out.packet(0x41, [src, 0, dst, 0, src_stride, dst_stride,
                                   sx | sy << 16, dx | dy << 16, w | h << 16, flags])
            return
        if kind != 4:
            raise Unsupported('BLT op %08x' % op)
        px_code = (op >> 8) & 3
        avg = (rsv >> 4) & 7
        if px_code == 1 or avg == 1:
            fmt, bpp = F_R5G6B5, 2
        elif avg == 3:
            fmt, bpp = 0x24, 4
        elif avg == 4:
            fmt, bpp = 0x44, 8
        elif avg == 6:
            fmt, bpp = 0x04, 4
        else:
            fmt, bpp = F_BGRA8, 4
        samples = rsv & 3
        params = fmt | (0 << 8) | (samples << 10)
        if rsv & 0x100:
            lin_pitch = w * bpp
            tmp_va = self.out.place([0] * ((lin_pitch * h + 3) // 4))
            self.out.packet(0x44, [src, 0, tmp_va, 0, src_stride, lin_pitch,
                                   sx | sy << 16, 0, w | h << 16, params])
            self.out.packet(0x41, [tmp_va, 0, dst, 0, lin_pitch, dst_stride,
                                   0, dx | dy << 16, w | h << 16, fmt | (1 << 9)])
        else:
            self.out.packet(0x44, [src, 0, dst, 0, src_stride, dst_stride,
                                   sx | sy << 16, dx | dy << 16, w | h << 16, params])

    def fence(self, addr, value):
        self.end_pass()
        # MEM_WRITE and HOST_FLUSH
        self.out.packet(0x33, [addr, 0, value, 0, 6])

    def query(self, flags, addr):
        if flags == 1:
            return
        if self.query_active:
            self.out.packet(0x37, [self.query_va, 0, 1 << 24])
            self.query_active = False
        else:
            self.out.packet(0x36, [addr, 0, 1 << 24])
            self.out.packet(0x37, [addr, 0, 1 << 24])


def read_scene(path):
    init, ring, rest = [], [], []
    with open(path) as fp:
        for line in fp:
            p = line.split()
            if not p:
                continue
            if p[0] == 'F':
                rest.append(line)
            elif rest and p[0] in ('E', 'C'):
                rest.append(line)
            elif p[0] in ('E', 'C'):
                rest.append(line)
            elif p[0] == 'I':
                init.append((int(p[1], 16), int(p[2], 16)))
            elif p[0] == 'R':
                ring.append(int(p[1], 16))
            elif p[0] != 'N':
                raise Unsupported('line %r' % line)
    return init, ring, rest


def convert(path, regs):
    init, ring, rest = read_scene(path)
    memory = dict(init)
    addrs = [a for a, _ in init] + [int(ln.split()[1], 16) for ln in rest if ln[0] == 'E']
    below = [a for a in addrs if a < 0xEF000]
    top = max(below) if below else max(addrs)
    out = Out((top + 0x1000) & ~0xFFF)
    sc = Scene(memory, out, regs)
    waits = []
    i = 0
    def find_next_query():
        j = i
        while j < len(ring):
            qh = ring[j]
            qop, qfl, qn = qh >> 24 & 0x3F, qh >> 8 & 0xFF, qh & 0xFF
            if qop == OP_QUERY and qn == 1 and qfl in (0, 2):
                return ring[j + 1]
            j += 1 + qn
        return 0
    sc.next_query_va = find_next_query
    while i < len(ring):
        head = ring[i]
        op, flags, n = head >> 24 & 0x3F, head >> 8 & 0xFF, head & 0xFF
        words = ring[i + 1:i + 1 + n]
        i += 1 + n
        if op == OP_SET_REG and n % 2 == 0:
            for k in range(0, n, 2):
                sc.set_reg(words[k], words[k + 1])
        elif op == OP_BLT and n == 0:
            sc.blt()
        elif op == OP_DRAW and n == 0:
            sc.draw()
        elif op == OP_WAIT_IDLE and n == 0:
            sc.wait_idle()
        elif op == OP_INVALIDATE and n == 0:
            sc.invalidate(flags)
        elif op == OP_QUERY and n == 1:
            sc.query(flags, words[0])
        elif op == OP_FENCE and n == 2:
            sc.fence(words[0], words[1])
            waits.append((words[0], words[1]))
        else:
            raise Unsupported('operation %d, flags %d, %d words' % (op, flags, n))
    return init, out, waits, rest


def convert_cs_segment(name, init, ring):
    mem = dict(init)
    out = Out(0x50000)
    s = {}
    i = 0
    while i < len(ring):
        head = ring[i]
        op, flags, n = head >> 24 & 0x3F, head >> 8 & 0xFF, head & 0xFF
        words = ring[i + 1:i + 1 + n]
        i += 1 + n
        if op == OP_SET_REG and n % 2 == 0:
            for k in range(0, n, 2):
                s[words[k]] = words[k + 1]
        elif op == OP_INVALIDATE and n == 0:
            bflags = (1 << 4 if flags & 1 else 0) | (1 << 2 if flags & 2 else 0)
            if bflags:
                out.packet(0x31, [0, 0, bflags])
        elif op == OP_LOAD_PROGRAM and n == 1 and words[0] == 2:
            wg = s.get(0x199, 0x00010120)
            lx, ly, lz = wg & 0xFF, (wg >> 8) & 0xFF, (wg >> 16) & 0xFF
            d = [0] * 32
            d[4] = s.get(0x194, 0)
            d[13] = 63 << 16
            d[14] = lx | (ly << 10) | (lz << 20)
            d[15] = 4096
            va = out.place(d)
            out.packet(0x20, [va, 0])
        elif op == OP_LOAD_CONST and n == 3:
            dst_off, src_addr, count = words
            off = 0
            while off < count:
                chunk = min(32, count - off)
                data = [mem.get(src_addr + 4 * (off + k), 0) for k in range(chunk)]
                out.packet(0x2D, [dst_off + off, chunk] + data)
                off += chunk
        elif op == OP_DISPATCH and n == 3:
            out.packet(0x30, words)
        elif op == OP_FENCE and n == 2:
            out.packet(0x33, [words[0], 0, words[1], 0, 7])
        else:
            raise Unsupported('compute op %d, flags %d, %d words' % (op, flags, n))
    return init + out.mem, out.ring


def convert_cs(in_path, out_path):
    segs = []
    cur = None
    with open(in_path) as fp:
        first = fp.readline()
        for line in fp:
            p = line.split()
            if not p:
                continue
            if p[0] == 'S':
                cur = {'name': p[1], 'init': [], 'ring': [], 'tail': []}
                segs.append(cur)
            elif p[0] == 'I':
                cur['init'].append((int(p[1], 16), int(p[2], 16)))
            elif p[0] == 'R':
                cur['ring'].append(int(p[1], 16))
            elif p[0] in ('F', 'X', 'E'):
                cur['tail'].append(line)
            else:
                raise Unsupported('line %r' % line)
    total_r, total_m = 0, 0
    with open(out_path, 'w') as fp:
        fp.write(first)
        for seg in segs:
            init_all, ring_out = convert_cs_segment(seg['name'], seg['init'], seg['ring'])
            total_r += len(ring_out)
            total_m += len(init_all) - len(seg['init'])
            fp.write('S %s\n' % seg['name'])
            for a, v in init_all:
                fp.write('I %08x %08x\n' % (a, v))
            for w in ring_out:
                fp.write('R %08x\n' % w)
            fp.writelines(seg['tail'])
    print('scene_ring: %d segments, %d ring words, %d new memory words -> %s'
          % (len(segs), total_r, total_m, out_path))


def main():
    if len(sys.argv) != 3:
        sys.exit('usage: scene_ring.py IN OUT')
    with open(sys.argv[1]) as fp:
        is_cs = any(ln.startswith('S ') for ln in fp)
    try:
        if is_cs:
            convert_cs(sys.argv[1], sys.argv[2])
            return
        init, out, waits, rest = convert(sys.argv[1], 32)
    except Unsupported as e:
        sys.exit('scene_ring: %s: %s' % (sys.argv[1], e))
    with open(sys.argv[2], 'w') as fp:
        fp.write('N %d\n' % len(out.ring))
        for a, v in init + out.mem:
            fp.write('I %08x %08x\n' % (a, v))
        for w in out.ring:
            fp.write('R %08x\n' % w)
        for a, v in waits[-1:]:
            fp.write('W %08x %08x\n' % (a, v))
        fp.writelines(rest)
    print('scene_ring: %d ring words, %d new memory words -> %s'
          % (len(out.ring), len(out.mem), sys.argv[2]))


if __name__ == '__main__':
    main()
