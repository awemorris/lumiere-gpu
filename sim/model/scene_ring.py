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
OP_SET_REG, OP_DRAW, OP_FENCE = 1, 3, 5

# STATE words (spec/atg3.md, the STATE map).
S_TOPOLOGY, S_INDEX_FORMAT, S_FIRST, S_COUNT = 0x020, 0x022, 0x023, 0x024
S_PRIM_RESTART, S_INSTANCE_COUNT, S_FIRST_INSTANCE, S_VERTEX_OFFSET = 0x025, 0x026, 0x027, 0x028
S_ATTR = 0x030		# + 2k the base, + 2k + 1 the stride and format
S_VIEWPORT = 0x050	# x scale, y scale, x offset, y offset, z scale, z offset
S_SCISSOR_MIN, S_SCISSOR_MAX, S_CULL = 0x056, 0x057, 0x058
S_VARYING_COUNT, S_PROVOKING = 0x05B, 0x05D
S_RT_BASE, S_RT_STRIDE, S_RT_FORMAT, S_RT_SIZE = 0x070, 0x071, 0x072, 0x073
S_DS_BASE, S_DS_STRIDE, S_DEPTH = 0x074, 0x075, 0x076
S_BLEND, S_WRITE_MASK = 0x07A, 0x07C
S_TU = 0x090		# + 16 s + word, 16 slots
S_VS_BASE, S_FS_BASE = 0x190, 0x192
S_ATTR_DST = 0x1C0	# + k
NATTR = 16

KNOWN = ({S_TOPOLOGY, S_INDEX_FORMAT, S_FIRST, S_COUNT, S_PRIM_RESTART,
          S_INSTANCE_COUNT, S_FIRST_INSTANCE, S_VERTEX_OFFSET, S_SCISSOR_MIN,
          S_SCISSOR_MAX, S_CULL, S_VARYING_COUNT, S_PROVOKING, S_RT_BASE,
          S_RT_STRIDE, S_RT_FORMAT, S_RT_SIZE, S_DS_BASE, S_DS_STRIDE, S_DEPTH,
          S_BLEND, S_WRITE_MASK, S_VS_BASE, S_FS_BASE}
         | set(range(S_ATTR, S_ATTR + 8))
         | set(range(S_VIEWPORT, S_VIEWPORT + 6))
         | set(range(S_TU, S_TU + 256))
         | set(range(S_ATTR_DST, S_ATTR_DST + NATTR)))

# GhciFormat codes (include/ghci_cmd.h).
F_R5G6B5, F_RGBA8, F_BGRA8 = 0x02, 0x20, 0x28
F_R32F, F_RG32F, F_RGB32F, F_RGBA32F = 0x54, 0x5C, 0x64, 0x6C
F_D32F, F_D24S8 = 0x72, 0x74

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
            elif op.startswith(('sw', 'sb', 'sh', 'st.', 'amo', '.inst')):
                raise Unsupported('program at %08x: "%s"' % (base, ln))
        return flags

    def attributes(self):
        """(slot, format, stride) of every enabled attribute."""
        out = []
        reg = 0
        for k in range(NATTR):
            dst = self.st(S_ATTR_DST + k)
            if dst == 0:
                continue
            desc = self.st(S_ATTR + 2 * k + 1)
            if desc >> 16 not in ATTR_FORMATS or dst >> 8:
                raise Unsupported('attribute %d: descriptor %08x destination %08x' % (k, desc, dst))
            fmt, n = ATTR_FORMATS[desc >> 16]
            if dst & 63 != reg or (dst >> 6 & 3) + 1 != n:
                raise Unsupported('attribute %d: destination %02x, a pipeline gives r%d, %d '
                                  'components' % (k, dst, reg, n))
            reg += n
            out.append((k, fmt, desc & 0xFFFF))
        return out

    def depth_format(self):
        dep = self.st(S_DEPTH)
        if dep & ~0x7F:
            raise Unsupported('DEPTH %08x' % dep)
        if not dep & 0x60:
            return 0
        return F_D32F if dep & 0x40 else F_D24S8

    def render_pass(self):
        d = [0] * 48
        if self.st(S_RT_FORMAT) not in RT_FORMATS:
            raise Unsupported('RT_FORMAT %d' % self.st(S_RT_FORMAT))
        fmt, _ = RT_FORMATS[self.st(S_RT_FORMAT)]
        if self.st(S_RT_BASE):
            d[0:4] = [self.st(S_RT_BASE), 0, self.st(S_RT_STRIDE), fmt]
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
        return 1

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
        d[8] = topo | (self.st(S_PRIM_RESTART) & 1) << 3 | self.ms_flags()
        cull = self.st(S_CULL)
        if cull & ~7:
            raise Unsupported('CULL %08x' % cull)
        # CULL [2]: counterclockwise is front; the pipeline's bit: clockwise is.
        d[9] = cull & 3 | (0 if cull & 4 else 1) << 2 | 16 << 6
        dep = self.st(S_DEPTH)
        if self.depth_format() and self.st(S_DS_BASE):
            d[10] = dep & 0x1F
        blend = self.st(S_BLEND)
        d[11] = self.blend_word(blend) | (self.st(S_WRITE_MASK) & 0xF) << 27
        varying = self.st(S_VARYING_COUNT)
        d[13] = self.regs | self.regs << 8 | (varying + 3) // 4 << 24
        d[15] = self.fs_flags(self.st(S_FS_BASE))
        for k, fmt, _ in attrs:
            base = self.st(S_ATTR + 2 * k)
            d[16 + k] = fmt | k << 8
            if base == 0:
                raise Unsupported('attribute %d has no base' % k)
        if self.st(S_PROVOKING):
            raise Unsupported('PROVOKING %d' % self.st(S_PROVOKING))
        return self.out.place(d)

    def ms_flags(self):
        return 0xF << 12

    def blend_word(self, blend):
        if blend & 1:
            raise Unsupported('BLEND %08x' % blend)
        return 0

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
        if any(t[8:]) or fmt:
            raise Unsupported('texture slot words %s' % ' '.join('%08x' % w for w in t))
        levels = image & 0xF
        code = image >> 4 & 0xF
        tiled = image >> 8 & 1
        view = image >> 9 & 7
        count = image >> 16
        if code not in TEX_FORMATS or image >> 12 & 0xF or view > 3 or row > 3 or levels == 0:
            raise Unsupported('TEX_IMAGE %08x' % image)
        flags = tiled | row << 3
        dim, depth = 1, 1
        if view == 1:
            flags |= 1 << 5
            depth = count
        elif view == 2:
            dim, depth = 2, count
        elif view == 3:
            dim, depth = 3, 6
        swizzle = 2 | 3 << 3 | 4 << 6 | 5 << 9
        return [base, 0, size, depth | TEX_FORMATS[code] << 16 | levels << 24, 0, stride,
                1 | dim << 8 | flags << 16, swizzle]

    def descriptors(self):
        slots = {}
        for s in range(16):
            t = [self.st(S_TU + 16 * s + k) for k in range(16)]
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
        attrs = self.attributes()
        va = self.pipeline(attrs)
        self.bind('pipeline', 0x20, [va, 0])
        for k, _, stride in attrs:
            self.bind('vertex%d' % k, 0x21,
                      [k | 1 << 16, self.st(S_ATTR + 2 * k), 0, 0x00100000, stride])
        self.descriptors()
        self.viewport()
        self.scissor()
        if self.st(S_INDEX_FORMAT) or self.st(S_VERTEX_OFFSET):
            raise Unsupported('an indexed draw')
        self.out.packet(0x27, [self.st(S_COUNT), self.st(S_INSTANCE_COUNT), self.st(S_FIRST),
                               self.st(S_FIRST_INSTANCE)])

    def fence(self, addr, value):
        self.end_pass()
        # MEM_WRITE and HOST_FLUSH
        self.out.packet(0x33, [addr, 0, value, 0, 6])


def read_scene(path):
    init, ring, rest = [], [], []
    with open(path) as fp:
        for line in fp:
            p = line.split()
            if not p:
                continue
            if rest or p[0] in ('E', 'C', 'F'):
                if p[0] == 'R':
                    raise Unsupported('R words after the first E, C or F line')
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
    top = max([a for a, _ in init] + [int(ln.split()[1], 16) for ln in rest if ln[0] == 'E'])
    out = Out((top + 0x1000) & ~0xFFF)
    sc = Scene(memory, out, regs)
    waits = []
    i = 0
    while i < len(ring):
        head = ring[i]
        op, flags, n = head >> 24 & 0x3F, head >> 8 & 0xFF, head & 0xFF
        words = ring[i + 1:i + 1 + n]
        i += 1 + n
        if op == OP_SET_REG and n % 2 == 0:
            for k in range(0, n, 2):
                sc.set_reg(words[k], words[k + 1])
        elif op == OP_DRAW and n == 0:
            sc.draw()
        elif op == OP_FENCE and n == 2:
            sc.fence(words[0], words[1])
            waits.append((words[0], words[1]))
        else:
            raise Unsupported('operation %d, flags %d, %d words' % (op, flags, n))
    return init, out, waits, rest


def main():
    if len(sys.argv) != 3:
        sys.exit('usage: scene_ring.py IN OUT')
    try:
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
