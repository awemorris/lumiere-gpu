#!/usr/bin/python3
# Amaterrace GPU
# Copyright (C) 2026 Awe Morris
#
# SPDX-License-Identifier: Zlib
"""Makes sim/vec/rx_model.txt, the vectors of sim/tb-us+/atg_rx_model_tb.v.

The scenes are chosen here (directed cases and random ones from a fixed seed).
A scene is a list of STATE writes, the contents of the post-transform buffer and
a list of primitives.  The expected warps, early tests and freed entries come
from the functional model of the RX in hls/atg3/rx/, which is written from the
specification: each scene runs through it in the DSLX interpreter.

usage: atg_rx_model.py [-o FILE] [-w WORK_DIRECTORY] [-n RANDOM_SCENES]
                       [--only NAME] [--list]

The interpreter is $XLS_DIR/interpreter_main (default ~/tools/xls).  Without
it nothing is written, and the exit code is 77.

Two shapes of the RX are used: 0 has 4 samples, the polygon clipper, the coarse
scan and 16 viewports; 1 has no multisampling, no polygon clipper, no coarse scan
and one viewport.

Not compared, because the specification leaves the values undefined: r2 of a
point, r7..r9 of a point, and the words of the primitive table of the vertices
that a line or a point does not have.  r7..r9 without fs_centroid are not
written at all, which the testbench checks.  With 2 samples the words 0xFFA and
0xFFB of the table are not used, so they are not compared.

File: 32-bit hexadecimal words.
  number of scenes, then for each scene:
    number (for messages), shape, grant delay, early test rule, abort first
    number of STATE writes, {index, value}...
    number of PT words, {entry, word, value}...
    number of primitives, {kind << 24 | entry2 << 16 | entry1 << 8 | entry0,
                           free mask, primitive number}...
    for each primitive:
      PRIMITIVE_ID of its warps, vertices, 1 if 0xFFA/0xFFB may be written
      number of warps, {quads, front, layer, number of table words,
                        {address, data}...}...
      number of quads, {warp << 16 | slot << 8 | r6 != 0 of the 4 lanes,
                        registers to compare (bit n = rn),
                        r0..r9 of lane 0, ... of lane 3}...
    number of early test requests:
      {y << 16 | x, mask, front << 12 | layer, 16 depths (0 outside the mask)}...
    number of entries that must come back, {entry, times}...
"""

import argparse
import os
import random
import re
import struct
import subprocess
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

POINT, LINE, TRIANGLE = 0, 1, 2
VERTICES = {POINT: 1, LINE: 2, TRIANGLE: 3}

# STATE words of the RX (atg3.md section 5.3).
S_VIEW_IDX = 0x02B
S_EARLY_Z = 0x02C
S_VP_SC_CNT = 0x02D
S_VIEWPORT = 0x050
S_SCISSOR_MIN = 0x056
S_SCISSOR_MAX = 0x057
S_CULL = 0x058
S_DEPTH_CLAMP = 0x059
S_RAST_MODE = 0x05A
S_VARYING_COUNT = 0x05B
S_MS_CTRL = 0x05E
S_SAMPLE_KILL = 0x05F
S_BIAS_CONST = 0x060
S_BIAS_SLOPE = 0x061
S_BIAS_CLAMP = 0x062
S_LINE_WIDTH = 0x063
S_VIEWPORT_IDX = 0x065
S_RT_SIZE = 0x073
S_VTX_EXP_FLAGS = 0x1FA


def f32(x):
    """The bits of the fp32 value nearest to x."""
    try:
        return struct.unpack(">I", struct.pack(">f", x))[0]
    except OverflowError:
        return 0xFF800000 if x < 0 else 0x7F800000


def r32(x):
    """x rounded to fp32."""
    return struct.unpack(">f", struct.pack(">f", x))[0]


# ---------------------------------------------------------------------------
# A scene

class Scene:
    def __init__(self, name, shape=0):
        self.name = name
        self.shape = shape
        self.grant = 0
        self.early_rule = 0
        self.abort = False
        # State, in the units of the commands; state_words() makes the STATE words.
        self.fb = (64, 64)
        self.viewports = [self.port(0.0, 0.0, 16.0, 16.0)]
        self.scissors = [(0, 0, 64, 64)]
        self.viewport_count = 0
        self.scissor_count = 0
        self.cull = 0
        self.ccw_front = 1
        self.depth_clamp = 0
        self.depth_unlimited = 1
        self.bias = None            # (format 1..3, constant, slope, clamp)
        self.discard = 0
        self.samples = 1
        self.centroid = 0
        self.sample_shading = 0
        self.kill = 0
        self.line_width = f32(1.0)
        self.varyings = 4           # words
        self.layers = 0
        self.view = 0
        self.multiview = 0
        self.flags = 3              # VTX_EXP_FLAGS
        self.number_base = 0x100    # PRIMITIVE_ID of the first primitive
        self.early = 0
        # Vertices: [x, y, z, w] as fp32 bits, layer, viewport index, primitive id
        self.verts = []
        self.prims = []             # (kind, [vertex numbers])

    @staticmethod
    def port(x, y, width, height, min_depth=0.0, max_depth=1.0):
        """The six words of a viewport (0x050..0x055)."""
        xs, ys = r32(width / 2), r32(height / 2)
        return [f32(xs), f32(ys), f32(r32(x) + xs), f32(r32(y) + ys),
                f32(r32(max_depth) - r32(min_depth)), f32(min_depth)]

    def vertex(self, x, y, z=0.0, w=1.0, layer=0, vp=0, pid=None):
        pos = [v if isinstance(v, Bits) else Bits(f32(v)) for v in (x, y, z, w)]
        self.verts.append((pos, layer, vp, pid))
        return len(self.verts) - 1

    def window(self, sx, sy, z=0.5, w=1.0, port=0, **kw):
        """A vertex at the window position (sx, sy) of the viewport `port`."""
        xs, ys, xo, yo = (struct.unpack(">f", struct.pack(">I", v))[0]
                          for v in self.viewports[port][:4])
        x = (sx - xo) / xs if xs else 0.0
        y = (sy - yo) / ys if ys else 0.0
        return self.vertex(x * w, y * w, z * w, w, **kw)

    def add(self, kind, *verts):
        self.prims.append((kind, list(verts)))

    def tri(self, a, b, c, **kw):
        """A triangle at window positions, each (sx, sy[, z[, w]])."""
        self.add(TRIANGLE, *[self.window(*p, **kw) for p in (a, b, c)])

    def line(self, a, b, **kw):
        self.add(LINE, self.window(*a, **kw), self.window(*b, **kw))

    def point(self, a, **kw):
        self.add(POINT, self.window(*a, **kw))

    def state_words(self):
        out = []
        ports = max(len(self.viewports), len(self.scissors))
        for i in range(ports):
            out.append((S_VIEWPORT_IDX, i))
            vp = self.viewports[i] if i < len(self.viewports) else self.viewports[0]
            out += [(S_VIEWPORT + k, vp[k]) for k in range(6)]
            x0, y0, x1, y1 = self.scissors[i] if i < len(self.scissors) else self.scissors[0]
            out += [(S_SCISSOR_MIN, y0 << 16 | x0), (S_SCISSOR_MAX, y1 << 16 | x1)]
        bias = self.bias or (0, 0.0, 0.0, 0.0)
        ms = {1: 0, 2: 1, 4: 2}[self.samples] | self.centroid << 4 | self.sample_shading << 5
        out += [
            (S_VIEW_IDX, self.view | self.multiview << 8 | self.layers << 9),
            (S_EARLY_Z, self.early),
            (S_VP_SC_CNT, self.viewport_count | self.scissor_count << 8),
            (S_CULL, self.cull | self.ccw_front << 2),
            (S_DEPTH_CLAMP, self.depth_clamp | self.depth_unlimited << 1),
            (S_RAST_MODE, (1 if self.bias else 0) | 1 << 3 | bias[0] << 4 | self.discard << 6),
            (S_VARYING_COUNT, self.varyings),
            (S_MS_CTRL, ms),
            (S_SAMPLE_KILL, self.kill),
            (S_BIAS_CONST, f32(bias[1])), (S_BIAS_SLOPE, f32(bias[2])),
            (S_BIAS_CLAMP, f32(bias[3])),
            (S_LINE_WIDTH, self.line_width),
            (S_RT_SIZE, self.fb[1] << 16 | self.fb[0]),
            (S_VTX_EXP_FLAGS, self.flags),
        ]
        return out

    def varying_words(self):
        return min(self.varyings, 64)


class Bits(int):
    """A value that is given as its fp32 bits."""


def pt_words(scene, number, first_entry):
    """The PT words of vertex `number`, which is entry first_entry + number."""
    pos, layer, vp, pid = scene.verts[number]
    entry = first_entry + number
    out = {k: int(pos[k]) for k in range(4)}
    for w in range(scene.varying_words()):
        out[4 + w] = varying(entry, 4 + w)
    out[68] = layer
    out[69] = vp
    out[70] = pid if pid is not None else 0x70000000 + entry
    return out


def varying(entry, word):
    return (entry * 0x9E3779B1 ^ word * 0x01000193) & 0xFFFFFFFF


# ---------------------------------------------------------------------------
# Directed scenes

def directed():
    out = []
    turn = [0]

    def scene(name, shape=None, both=False, **kw):
        """Adds a scene for one shape (given, or each in turn) or for both;
        returns them."""
        made = []
        if both:
            shapes = (0, 1)
        elif shape is None:
            shapes = (turn[0] & 1,)
            turn[0] += 1
        else:
            shapes = (shape,)
        for s in shapes:
            c = Scene("%s/%d" % (name, s), s)
            for k, v in kw.items():
                setattr(c, k, v)
            if s == 1:
                c.samples, c.sample_shading = 1, 0
            made.append(c)
            out.append(c)
        return made

    for s in scene("basic", both=True):
        s.tri((1, 1), (9, 2), (3, 8))
        s.tri((14, 1), (10, 7), (15, 9))		# The other winding.
    for s in scene("centres"):
        # Every edge of the pair runs through pixel centres.
        s.tri((0.5, 0.5), (6.5, 0.5), (0.5, 6.5))
        s.tri((8.5, 6.5), (14.5, 0.5), (14.5, 6.5))
        s.tri((0.5, 8.5), (6.5, 14.5), (0.5, 14.5))
        s.tri((8.5, 8.5), (14.5, 8.5), (14.5, 14.5))
    for s in scene("samples-on-edges", shape=0, samples=4):
        # Left, right, top and bottom edges through sample positions.
        s.tri((1.375, 1.125), (5.875, 1.125), (1.375, 6.875))
        s.tri((8.625, 0.375), (13.875, 0.375), (13.875, 7.875))
    for s in scene("shared"):
        a, b = s.window(1.5, 1.5), s.window(9.5, 1.5)
        c, d = s.window(9.5, 9.5), s.window(1.5, 9.5)
        s.add(TRIANGLE, a, b, c)
        s.add(TRIANGLE, a, c, d)
    for s in scene("shared-slant"):
        a, b = s.window(2, 0.75), s.window(11.25, 3)
        c, d = s.window(7.5, 10.5), s.window(0.25, 7)
        s.add(TRIANGLE, a, b, d)
        s.add(TRIANGLE, b, c, d)
    for s in scene("zero-area"):
        s.tri((1, 1), (5, 5), (9, 9))
        s.tri((2, 2), (2, 2), (8, 3))
        # Collinear only after the rounding to 1/256.
        s.tri((1, 1), (8, 1.001), (12, 1))
    for s in scene("thin"):
        s.tri((0, 0.3), (15, 9.7), (15, 9.75))
        s.tri((0.49, 0), (0.52, 0), (0.5, 12))
    for s in scene("ties"):
        # Halfway between two subpixel positions: to even.
        h = 1.0 / 512
        s.tri((0.5 + h, 0.5 + h), (6.5 + h, 0.5 + 3 * h), (0.5 + 3 * h, 6.5 + h))
        s.tri((8.5 - h, 0.5 - 3 * h), (14.5 - h, 0.5 - h), (8.5 - 3 * h, 6.5 - h))
    for s in scene("perspective", varyings=8):
        s.tri((1, 1, 0.1, 1), (13, 2, 0.5, 4), (3, 12, 0.9, 0.5))
    # Clipping.  The viewport is [0, 16]: clip x = window x / 8 - 1.
    for name, z in (("near1", (-0.5, 0.4, 0.6)), ("near2", (-0.5, -0.25, 0.6)),
                    ("far1", (1.5, 0.4, 0.6)), ("far2", (1.5, 1.25, 0.6)),
                    ("near-far", (-0.5, 1.5, 0.5))):
        both = name in ("near1", "far2", "near-far")
        for s in scene(name, shape=None if both else 0, both=both):
            s.tri((1, 1, z[0]), (11, 3, z[1]), (4, 10, z[2]))
        if name in ("near1", "near-far"):
            for s in scene(name + "-clamp", shape=1 if name == "near1" else 0, depth_clamp=1):
                s.tri((1, 1, z[0]), (11, 3, z[1]), (4, 10, z[2]))
    for name, w in (("w1", (-1.0, 1.0, 1.0)), ("w2", (-1.0, -2.0, 1.0)), ("w0", (0.0, 1.0, 1.0))):
        for s in scene(name, both=True, scissors=[(0, 0, 10, 10)]):
            a = s.vertex(0.5, -0.75, 0.25, w[0])
            b = s.vertex(0.25, 0.5, 0.25, w[1])
            c = s.vertex(-0.75, -0.25, 0.25, w[2])
            s.add(TRIANGLE, a, b, c)
    for s in scene("guard", both=True, scissors=[(0, 0, 12, 12)]):
        # Far beyond the guard band on two sides.
        a = s.vertex(-5000.0, -0.5, 0.5)
        b = s.vertex(0.25, -0.75, 0.5)
        c = s.vertex(0.0, 5000.0, 0.5)
        s.add(TRIANGLE, a, b, c)
    for name, x in (("4w-on", -4.0), ("4w-past", -4.0000005)):
        for s in scene(name, both=True, scissors=[(0, 0, 12, 12)]):
            a = s.vertex(x, -0.5, 0.5)
            b = s.vertex(0.25, -0.75, 0.5)
            c = s.vertex(0.0, 0.25, 0.5)
            s.add(TRIANGLE, a, b, c)
    for name, width in (("vp4096", 4096.0), ("vp4097", 4097.0), ("vp16384", 16384.0)):
        for s in scene(name, both=True, fb=(16384, 64), scissors=[(2040, 0, 2056, 12)],
                       viewports=[Scene.port(0.0, 0.0, width, 16.0)]):
            s.tri((2041, 1), (2050, 3), (2044, 8))
    for s in scene("vp-offset-guard", both=True, fb=(16384, 64), scissors=[(6200, 0, 6216, 16)],
                   viewports=[Scene.port(6192.5, 0.0, 16.0, 16.0)]):
        s.tri((6201, 1), (6214, 3), (6204, 12))
    for s in scene("vp-fraction", viewports=[Scene.port(2.75, 1.25, 9.5, 11.5)]):
        s.tri((0, 0), (16, 1), (2, 16))
    for s in scene("vp-flip", viewports=[Scene.port(0.0, 16.0, 16.0, -16.0)]):
        s.tri((1, 1), (9, 2), (3, 8))
    for s in scene("vp-empty", viewports=[Scene.port(2.0, 2.0, 0.0, 10.0)]):
        s.tri((1, 1), (9, 2), (3, 8))
    for s in scene("vp-empty-h", viewports=[Scene.port(2.0, 2.0, 10.0, 0.0)]):
        s.tri((1, 1), (9, 2), (3, 8))
    for s in scene("scissor", scissors=[(3, 2, 10, 7)]):
        s.tri((0, 0), (15, 0), (0, 15))
    for s in scene("scissor-empty", scissors=[(5, 5, 5, 9)]):
        s.tri((0, 0), (15, 0), (0, 15))
    for s in scene("fb-small", fb=(7, 5)):
        s.tri((0, 0), (15, 0), (0, 15))
    for cull in (1, 2, 3):
        for front in (0, 1):
            for s in scene("cull%d-%d" % (cull, front), cull=cull, ccw_front=front):
                s.tri((1, 1), (6, 2), (2, 7))
                s.tri((8, 1), (9, 7), (13, 2))
    # Lines.
    for name, a, b, width in (
            ("line-x", (1.25, 2.5), (13.5, 6.25), 1.0),
            ("line-y", (3.5, 1.25), (6.25, 13.5), 2.5),
            ("line-45", (2.5, 2.5), (11.5, 11.5), 4.0),
            ("line-back", (13.5, 6.25), (1.25, 2.5), 1.0),
            ("line-zero", (4.5, 4.5), (4.5, 4.5), 4.0),
            ("line-wide", (3, 8), (11, 9), 15.9375),
            ("line-over", (3, 8), (11, 9), 100.0),
            ("line-odd", (1, 3.5), (9, 3.5), 1.0 + 1.0 / 256),
            ("line-half", (1, 3.5), (9, 3.75), 1.0 + 1.5 / 256),
            ("line-nan", (1, 3.5), (9, 4.5), float("nan")),
            ("line-edge", (-3, 0), (18, 0), 3.0)):
        # The widest lines would cover most of the screen.
        for s in scene(name, line_width=f32(width), cull=3,
                       scissors=[(0, 0, 10, 16) if width > 15 else (0, 0, 64, 64)]):
            s.line((a[0], a[1], 0.25), (b[0], b[1], 0.75))
    for s in scene("line-q88", line_width=0x280):
        s.line((1.25, 2.5), (13.5, 6.25))
    for s in scene("line-near", both=True):
        s.line((1, 1, -0.5), (12, 9, 0.5))
    for s in scene("line-w"):
        s.line((1.5, 2, 0.5, 4.0), (12, 9, 0.5, 0.5))
    # Points.
    for name, p in (("point-centre", (4.5, 4.5)), ("point-corner", (8.0, 8.0)),
                    ("point-frac", (3.3, 9.9)), ("point-edge", (0.0, 5.25)),
                    ("point-out", (16.25, 5.0)), ("point-ties", (6.5 + 1.0 / 512, 2.0 + 3.0 / 512))):
        for s in scene(name, cull=3):
            s.point((p[0], p[1], 0.5))
    for s in scene("point-z"):
        s.point((4, 4, -0.25))
        s.point((9, 4, 1.25))
        s.point((4, 9, 1.0))
    # Depth bias.
    for fmt, name, const, clamp in ((1, "pos", 5000.0, 0.01), (2, "neg", -3000.0, -0.01),
                                    (3, "zero", 5000.0, 0.0)):
        for s in scene("bias%d-%s" % (fmt, name), shape=fmt & 1, bias=(fmt, const, 1.5, clamp)):
            s.tri((1, 1, 0.1), (9, 2, 0.6), (3, 8, 0.9))
    for s in scene("bias-line", bias=(1, 100.0, 1.0, 0.0), line_width=f32(3.0)):
        s.line((1, 1, 0.25), (12, 9, 0.5))
        s.point((13, 13, 0.5))
    for s in scene("bias-clipped", bias=(3, 1000.0, 1.0, 0.0)):
        s.tri((1, 1, -0.5), (14, 3, 0.3), (5, 13, 0.9))
    # Depth range.
    for s in scene("z-unlimited", bias=(1, -4000.0, 0.0, 0.0)):
        s.tri((0.6, 0.6, 0.0), (9, 1, 1.0), (2, 9, 0.5))
    for s in scene("z-clamp-range", depth_clamp=1,
                   viewports=[Scene.port(0.0, 0.0, 16.0, 16.0, 0.75, 0.25)]):
        s.tri((1, 1, -0.5), (13, 2, 1.5), (3, 12, 0.5))
    # Multisampling.
    for n in (2, 4):
        for s in scene("ms%d" % n, shape=0, samples=n):
            s.tri((1.2, 1.1), (7.7, 2.3), (3.1, 6.9))
        for s in scene("ms%d-shading" % n, shape=0, samples=n, sample_shading=1):
            s.tri((1.2, 1.1, 0.2, 1), (6.7, 2.3, 0.4, 3), (3.1, 6.9, 0.6, 2))

        for s in scene("ms%d-line" % n, shape=0, samples=n, line_width=f32(2.0), centroid=1):
            s.line((1.25, 2.5), (13.5, 6.25))

    # The other ms scenes: once each.
    for s in scene("ms4-centroid", shape=0, samples=4, centroid=1):
        s.tri((1.2, 1.1, 0.2, 1), (7.7, 2.3, 0.4, 3), (3.1, 6.9, 0.6, 2))
    for s in scene("ms2-shading-centroid", shape=0, samples=2, sample_shading=1, centroid=1):
        s.tri((1.2, 1.1), (6.7, 2.3), (3.1, 6.9))
    for s in scene("ms4-mask", shape=0, samples=4, kill=0b0101):
        s.tri((1.2, 1.1), (7.7, 2.3), (3.1, 6.9))
    for s in scene("ms4-point", shape=0, samples=4):
        s.point((4.25, 4.75))
    for s in scene("mask-off-1x", kill=1):
        s.tri((1, 1), (9, 2), (3, 8))
    for s in scene("centroid-1x", centroid=1):
        s.tri((1.2, 1.1), (9.7, 2.3), (3.1, 8.9))
    # Varying words.
    for n in (0, 1, 3, 64, 100):
        for s in scene("vary%d" % n, shape=n & 1, varyings=n):
            s.tri((1, 1), (6, 2), (2, 7))
    # Many quads: several warps, several tiles.
    for s in scene("big"):
        s.tri((1.5, 1.5), (21, 3), (4, 19))
    for s in scene("big-offset", scissors=[(3, 5, 64, 64)]):
        s.viewports = [Scene.port(0.0, 0.0, 32.0, 32.0)]
        s.tri((2, 2), (20, 7), (6, 18))
    # Layers.
    for name, layers, layer in (("layer-in", 8, 5), ("layer-out", 8, 8),
                                ("layer-high", 8, 0x1001), ("layer-neg", 8, 0xFFFFFFFF),
                                ("layer-one", 0, 0), ("layer-one-out", 0, 1),
                                ("layer-4095", 4095, 4094)):
        for s in scene(name, layers=layers):
            s.tri((1, 1), (6, 2), (2, 7), layer=layer)
    for s in scene("layer-off", layers=8, flags=0):
        s.tri((1, 1), (6, 2), (2, 7), layer=9, vp=1)
    for s in scene("layer-vertex0", layers=8):
        a = s.window(1, 1, layer=3)
        b = s.window(6, 2, layer=20)
        c = s.window(2, 7, layer=1)
        s.add(TRIANGLE, a, b, c)
        s.add(TRIANGLE, b, c, a)
    for s in scene("multiview", multiview=1, view=5, layers=2):
        s.tri((1, 1), (6, 2), (2, 7), layer=9)
    # Viewport index.
    ports = [Scene.port(0.0, 0.0, 16.0, 16.0), Scene.port(8.0, 0.0, 8.0, 8.0),
             Scene.port(0.0, 8.0, 8.0, 8.0, 0.5, 0.25)]
    scissors = [(0, 0, 64, 64), (9, 1, 15, 7), (0, 0, 64, 64)]
    for name, vc, sc in (("vp-index", 3, 3), ("vp-index-count", 2, 3), ("vp-index-sc", 3, 1)):
        for s in scene(name, shape=0, viewports=ports, scissors=scissors, viewport_count=vc,
                       scissor_count=sc):
            for vp in (1, 2, 3, 0x10001) if name == "vp-index" else (1, 2):
                s.tri((1, 1, 0.5), (10, 2, 0.5), (2, 10, 0.5), vp=vp)
    for s in scene("vp-index-z", shape=0, viewports=ports, scissors=scissors, viewport_count=3,
                   scissor_count=3, depth_clamp=1, early=1):
        for vp in (2, 0, 2):
            s.tri((1, 9, -0.5), (7, 9, 1.5), (2, 15, 0.5), vp=vp)
    for s in scene("prim-id", flags=7):
        a = s.window(1, 1, pid=0x1234)
        b = s.window(6, 2, pid=0x5678)
        c = s.window(2, 7, pid=0x9ABC)
        s.add(TRIANGLE, a, b, c)
        d = s.window(9, 8, pid=0xFFFFFFFE)
        s.add(TRIANGLE, c, b, d)
    for s in scene("discard", discard=1):
        s.tri((1, 1), (9, 2), (3, 8))
    # Early tests.
    for rule in (0, 1, 2):
        for s in scene("early%d" % rule, early=1, early_rule=rule):
            s.tri((1.5, 1.5, 0.1), (10, 2, 0.6), (3, 9, 0.9))
    for s in scene("early1-ms", shape=0, samples=4, early=1, early_rule=1):
        s.tri((1.2, 1.1, 0.1), (8.7, 2.3, 0.6), (3.1, 7.9, 0.9))
    for s in scene("early-centroid", shape=0, samples=4, centroid=1, early=1, early_rule=1):
        s.tri((1.2, 1.1, 0.1), (8.7, 2.3, 0.6), (3.1, 7.9, 0.9))
    for s in scene("early-shading", shape=0, samples=4, sample_shading=1, early=1, early_rule=1):
        s.tri((1.2, 1.1, 0.1), (7.7, 2.3, 0.6), (3.1, 6.9, 0.9))
    for s in scene("early-ms2", shape=0, samples=2, early=1, early_rule=1):
        s.tri((1.2, 1.1, 0.1), (8.7, 2.3, 0.6), (3.1, 7.9, 0.9))
    for s in scene("early-clamp", depth_clamp=1, early=1,
                   viewports=[Scene.port(0.0, 0.0, 16.0, 16.0, 0.25, 0.75)]):
        s.tri((1, 1, -0.5), (10, 2, 1.5), (3, 9, 0.5))
    for s in scene("early-bias", bias=(1, 3000.0, 1.0, 0.0), early=1):
        s.tri((1, 1, 0.1), (10, 2, 0.6), (3, 9, 0.9))
    # An abort in the middle, then the same scene again.
    for s in scene("abort", abort=True):
        s.tri((1.5, 1.5), (13, 3), (4, 11))
        s.tri((1, 1), (9, 2), (3, 8))
    for s in scene("abort-early", early=1, abort=True):
        s.tri((1.5, 1.5), (10, 3), (4, 9))
    for s in scene("abort-ms", shape=0, samples=4, abort=True):
        s.tri((1.5, 1.5), (9, 3), (4, 8))
        s.tri((1, 1), (6, 2), (3, 5))
    # A new vertex of the w plane that rounding puts beyond the far plane: the
    # planes after it cut it, although no vertex of the triangle failed their
    # tests.  The first triangle is then empty.
    for name, corners in (
            ("clip-new-vertex", (
                (-0.5, -0.5, Bits(0x3F7FFFFD), 1.0),
                (0.5, -0.25, Bits(0x3F7FFFFD), 1.0),
                (0.0, 0.0, Bits(0x37428000), Bits(0x37428000)))),
            ("clip-new-vertex-2", (
                (Bits(0xB7C27E1D), Bits(0x396B23F8), Bits(0x377FFF7B), Bits(0x377FFF7C)),
                (Bits(0x3F0A31FD), Bits(0xC010336E), Bits(0x3FEE6B5F), 2.0),
                (Bits(0xC24BDC96), Bits(0xC3A6C36A), Bits(0x42AF61B0), Bits(0x43A3D21C))))):
        for s in scene(name, shape=0):
            s.add(TRIANGLE, *[s.vertex(*c) for c in corners])
    # LINE_WIDTH as an integer of 0x10000 or more counts as 1.0.
    for name, shape, width in (("line-int-10000", 0, 0x10000), ("line-int-7fffff", 1, 0x7FFFFF)):
        for s in scene(name, shape=shape, line_width=width, cull=3):
            s.line((1, 3.5), (13, 9.25))
    # Draws of one shape in a row, with other early test, sample count and
    # sample shading than the one before.
    for name, early, samples, shading in (
            ("carry-early-shading", 1, 4, 1), ("carry-late-2x", 0, 2, 0),
            ("carry-late-shading", 0, 4, 1), ("carry-early-1x", 1, 1, 0),
            ("carry-early-2x-shading", 1, 2, 1)):
        for s in scene(name, shape=0, early=early, early_rule=early, samples=samples,
                       sample_shading=shading):
            s.tri((1.2, 1.1, 0.2), (7.7, 2.3, 0.6), (3.1, 6.9, 0.9))
    return out


# ---------------------------------------------------------------------------
# Random scenes

def random_coordinate(rng, size):
    """A window coordinate in or near [0, size], often on a centre or an edge."""
    r = rng.random()
    if r < 0.2:
        return rng.randrange(-2, size + 3) + 0.5
    if r < 0.3:
        return float(rng.randrange(-2, size + 3))
    if r < 0.45:
        return rng.randrange(-16, 8 * size + 17) / 8.0
    if r < 0.55:
        return rng.randrange(-512, 512 * size) / 512.0
    return rng.uniform(-2.0, size + 2.0)


def randomised(count, seed=20260412):
    rng = random.Random(seed)
    out = []
    for n in range(count):
        s = Scene("random%d" % n, 0 if rng.random() < 0.65 else 1)
        size = 12
        s.grant = rng.choice((0, 0, 0, 3, 25))
        s.fb = (rng.choice((64, 64, 11)), rng.choice((64, 64, 9)))
        if rng.random() < 0.3:
            s.viewports = [Scene.port(rng.choice((0.0, 0.5, 1.25, -2.0)), rng.choice((0.0, 0.75, 3.0)),
                                      rng.choice((12.0, 9.5, 8.0)),
                                      rng.choice((12.0, -12.0, 7.25)),
                                      rng.choice((0.0, 0.25)), rng.choice((1.0, 0.5)))]
            if s.viewports[0][1] & 0x80000000:
                s.viewports[0][3] = f32(12.0 - rng.choice((0.0, 1.5)))
        else:
            s.viewports = [Scene.port(0.0, 0.0, 12.0 if rng.random() < 0.5 else 8.0,
                                      12.0 if rng.random() < 0.5 else 8.0)]
        if rng.random() < 0.25:
            x0, y0 = rng.randrange(6), rng.randrange(6)
            s.scissors = [(x0, y0, x0 + rng.randrange(8), y0 + rng.randrange(8))]
        else:
            s.scissors = [(0, 0, size, size)]
        s.cull = rng.choice((0, 0, 0, 1, 2))
        s.ccw_front = rng.randrange(2)
        s.depth_clamp = int(rng.random() < 0.2)
        rng.random()
        if rng.random() < 0.2:
            s.bias = (rng.choice((1, 2, 3)), rng.uniform(-1000.0, 1000.0), rng.uniform(-2.0, 2.0),
                      rng.choice((0.0, 0.01, -0.01)))
        s.centroid = int(rng.random() < 0.35)
        if s.shape == 0:
            s.samples = rng.choice((1, 2, 4, 4))
            s.sample_shading = int(s.samples != 1 and rng.random() < 0.15)
        if rng.random() < 0.15:
            s.kill = rng.randrange(16)
        s.early = int(rng.random() < 0.2)
        s.early_rule = rng.choice((0, 1, 1)) if s.early else 0
        s.varyings = rng.choice((0, 1, 2, 4, 8))
        s.line_width = f32(rng.choice((1.0, 1.0, 2.0, 3.5, rng.uniform(1.0, 8.0))))
        if rng.random() < 0.15:
            s.layers = rng.choice((1, 4, 300))
        perspective = rng.random() < 0.5
        kind = rng.choice((TRIANGLE, TRIANGLE, TRIANGLE, TRIANGLE, TRIANGLE, LINE, POINT))

        def vertex():
            z = rng.choice((rng.random(), rng.random(), rng.random(), 0.0, 1.0,
                            rng.uniform(-0.5, 1.5)))
            w = 1.0
            if perspective:
                w = rng.choice((1.0, 2.0, 0.5, rng.uniform(0.05, 20.0), rng.uniform(0.05, 20.0),
                                rng.uniform(-1.0, 1.0) if rng.random() < 0.3 else 3.0))
            layer = rng.choice((0, 0, 0, 1, 3, 5)) if s.layers else 0
            sx, sy = random_coordinate(rng, size), random_coordinate(rng, size)
            if rng.random() < 0.04:
                sx = sx + rng.choice((-1, 1)) * rng.choice((40.0, 200.0, 9000.0))
            return s.window(sx, sy, z, w, layer=layer)

        if kind == TRIANGLE and rng.random() < 0.3:
            # Two triangles that share an edge.
            a, b, c, d = vertex(), vertex(), vertex(), vertex()
            s.add(TRIANGLE, a, b, c)
            s.add(TRIANGLE, a, c, d)
        else:
            for _ in range(rng.choice((1, 1, 2))):
                s.add(kind, *[vertex() for _ in range(VERTICES[kind])])
        randomise_header(s, random.Random(seed << 16 ^ n))
        out.append(s)
    return out


def randomise_header(s, rng):
    """Adds viewport indices and primitive numbers to a random scene."""
    if s.shape == 0 and rng.random() < 0.4:
        # Other rectangles; the depth range stays that of the first viewport.
        first = s.viewports[0]
        for _ in range(rng.choice((1, 2))):
            port = Scene.port(float(rng.randrange(6)), float(rng.randrange(6)),
                              rng.choice((12.0, 8.0, 6.5)), rng.choice((12.0, 8.0, -7.0)))
            s.viewports.append(port[:4] + first[4:])
            s.scissors.append(rng.choice((s.scissors[0], (0, 0, 12, 12), (2, 1, 9, 10))))
        s.viewport_count = rng.randrange(1, len(s.viewports) + 1)
        s.scissor_count = rng.randrange(1, len(s.scissors) + 1)
        s.verts = [(pos, layer, rng.choice((0, 1, 1, 2, 2, 3, 0x10001)), pid)
                   for pos, layer, _, pid in s.verts]
    if rng.random() < 0.3 and len({v[0] for _, v in s.prims}) == len(s.prims):
        # PRIMITIVE_ID as the vertex exports it.
        s.flags = 7
        s.verts = [(pos, layer, vp, rng.getrandbits(32))
                   for pos, layer, vp, _ in s.verts]
    elif rng.random() < 0.5:
        s.number_base = rng.getrandbits(32)


# ---------------------------------------------------------------------------
# The model

# The interpreter runs one #[test_proc] for each shape and group of scenes.
DSLX_HEAD = """
import rx.rx;
import rx.rx_state;
import rx.rx_warp;
import vf.vf_types;

// Records of the input: what, a, b, c.
const OP_STATE = u3:0;
const OP_SCENE = u3:1;
const OP_DRAW = u3:2;
const OP_PRIMITIVE = u3:3;
const OP_END = u3:4;

fn pt_word(entry: u32, word: u7) -> u32 {
    if word < u7:4 {
        PT_POSITION[entry * u32:4 + word as u32]
    } else if word >= u7:68 && word <= u7:70 {
        PT_HEADER[entry * u32:3 + (word - u7:68) as u32]
    } else {
        (entry * u32:0x9e3779b1) ^ ((word as u32) * u32:0x01000193)
    }
}

// The entries of the scene that runs start at the number that came last.
proc Pt {
    base_r: chan<u32> in;
    req_r: chan<rx::PtRequest> in;
    rsp_s: chan<u32> out;
    config(base_r: chan<u32> in, req_r: chan<rx::PtRequest> in, rsp_s: chan<u32> out) {
        (base_r, req_r, rsp_s)
    }
    init { u32:0 }
    next(old: u32) {
        let (tok, base, more) = recv_non_blocking(join(), base_r, old);
        let (tok, req, got) = recv_if_non_blocking(tok, req_r, !more, zero!<rx::PtRequest>());
        send_if(tok, rsp_s, got, pt_word(base + req.entry as u32, req.word));
        base
    }
}

// The answer of the early test by the rule of a scene: bit 4 * l + s of the mask.
fn answer(rule: u2, x: u16, y: u16, mask: u16) -> u16 {
    for (i, acc) in u32:0..u32:16 {
        let px = x | ((i >> u32:2) as u16 & u16:1);
        let py = y | ((i >> u32:3) as u16 & u16:1);
        let s = i as u16 & u16:3;
        let drop_sample = ((px ^ (py >> 1) ^ s) & u16:3) == u16:1;
        let drop_quad = (((x >> 1) + (y >> 1)) & u16:3) == u16:3;
        let keep = match rule {
            u2:0 => true,
            u2:1 => !drop_sample && !drop_quad,
            _ => false,
        };
        if keep { acc } else { acc & !(u16:1 << i) }
    }(mask)
}
"""

DSLX_RUN = """
struct Run%(tag)sState { at: u32, scene: u32, rule: u2, busy: u1 }

#[test_proc]
proc Run%(tag)s {
    terminator: chan<bool> out;
    input_s: chan<rx::RxInput> out;
    abort_s: chan<bool> out;
    idle_r: chan<()> in;
    base_s: chan<u32> out;
    free_r: chan<rx::PtFree> in;
    test_r: chan<rx_warp::RxTest> in;
    tested_s: chan<u16> out;
    ask_r: chan<()> in;
    grant_s: chan<()> out;
    table_r: chan<rx::RxTableWrite> in;
    quad_r: chan<rx::RxQuad> in;
    launch_r: chan<rx_warp::WarpHeader> in;

    config(terminator: chan<bool> out) {
        let (input_s, input_r) = chan<rx::RxInput>("input");
        let (abort_s, abort_r) = chan<bool>("abort");
        let (idle_s, idle_r) = chan<()>("idle");
        let (base_s, base_r) = chan<u32>("base");
        let (req_s, req_r) = chan<rx::PtRequest>("pt_req");
        let (rsp_s, rsp_r) = chan<u32>("pt_rsp");
        let (free_s, free_r) = chan<rx::PtFree>("free");
        let (test_s, test_r) = chan<rx_warp::RxTest>("test");
        let (tested_s, tested_r) = chan<u16>("tested");
        let (ask_s, ask_r) = chan<()>("ask");
        let (grant_s, grant_r) = chan<()>("grant");
        let (table_s, table_r) = chan<rx::RxTableWrite>("table");
        let (quad_s, quad_r) = chan<rx::RxQuad>("quad");
        let (launch_s, launch_r) = chan<rx_warp::WarpHeader>("launch");
        spawn rx::Rx<u1:%(clip)d, u1:%(coarse)d, u1:%(msaa)d>(
            input_r, abort_r, idle_s, req_s, rsp_r, free_s, test_s, tested_r, ask_s, grant_r,
            table_s, quad_s, launch_s);
        spawn Pt(base_r, req_r, rsp_s);
        (
            terminator, input_s, abort_s, idle_r, base_s, free_r, test_r, tested_s, ask_r,
            grant_s, table_r, quad_r, launch_r,
        )
    }

    init { zero!<Run%(tag)sState>() }

    next(r: Run%(tag)sState) {
        // Everything that waits is taken, in the order in which the RX can have sent it,
        // and idle last, when nothing else was there.
        let (tok, t, got_test) = recv_non_blocking(join(), test_r, zero!<rx_warp::RxTest>());
        if got_test {
            trace_fmt!("REC T {:x} {:x} {:x} {:x} {:x} {:x} {:x} {:x} {:x} {:x} {:x} {:x} {:x} {:x} {:x} {:x} {:x} {:x} {:x} {:x} {:x}",
                t.x, t.y, t.layer, t.front, t.mask, t.depth[0], t.depth[1], t.depth[2],
                t.depth[3], t.depth[4], t.depth[5], t.depth[6], t.depth[7], t.depth[8],
                t.depth[9], t.depth[10], t.depth[11], t.depth[12], t.depth[13], t.depth[14],
                t.depth[15]);
        } else { () };
        let tok = send_if(tok, tested_s, got_test, answer(r.rule, t.x, t.y, t.mask));
        let (tok, a, got_table) = recv_non_blocking(tok, table_r, zero!<rx::RxTableWrite>());
        if got_table {
            trace_fmt!("REC A {:x} {:x}", a.address, a.data);
        } else { () };
        let (tok, q, got_quad) = recv_non_blocking(tok, quad_r, zero!<rx::RxQuad>());
        if got_quad {
            trace_fmt!("REC Q {:x} {:x} {:x} {:x}", q.slot, q.quad.x, q.quad.y, q.quad.sample);
            for (l, _) in u32:0..u32:4 {
                let v = q.quad.regs[l];
                trace_fmt!("REC R {:x} {:x} {:x} {:x} {:x} {:x} {:x} {:x} {:x} {:x} {:x}", l,
                    v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8], v[9]);
            }(());
        } else { () };
        let (tok, h, got_launch) =
            recv_non_blocking(tok, launch_r, zero!<rx_warp::WarpHeader>());
        if got_launch {
            trace_fmt!("REC L {:x} {:x} {:x} {:x} {:x} {:x} {:x} {:x}", h.mask, h.qbc, h.front,
                h.layer, h.layer_word, h.viewport_word, h.primitive_id, h.seq);
        } else { () };
        let (tok, f, got_free) = recv_non_blocking(tok, free_r, zero!<rx::PtFree>());
        if got_free {
            trace_fmt!("REC F {:x} {:x} {:x} {:x}", f.entry[0], f.entry[1], f.entry[2], f.free);
        } else { () };
        let (tok, _, got_ask) = recv_non_blocking(tok, ask_r, ());
        let tok = send_if(tok, grant_s, got_ask, ());
        let got_any = got_test || got_table || got_quad || got_launch || got_free || got_ask;
        let (tok, _, got_idle) = recv_if_non_blocking(tok, idle_r, !got_any, ());
        if got_idle { trace_fmt!("REC D {:x}", r.scene); } else { () };

        // One record of the input, unless a draw is running.
        let send = !r.busy && r.at < N_%(tag)s;
        let record = INPUT_%(tag)s[if send { r.at } else { u32:0 }];
        let (op, a, b, c) = record;
        let state_write = rx_state::StateWrite { index: a as u10, value: b };
        let kind = match a[0:2] {
            u2:0 => vf_types::PrimKind::POINT,
            u2:1 => vf_types::PrimKind::LINE,
            _ => vf_types::PrimKind::TRIANGLE,
        };
        let primitive = vf_types::VfPrimitive {
            kind,
            vertex: [a[8:16], a[16:24], a[24:32]],
            primitive_id: b,
            free: c as u3,
            last: u1:0,
        };
        let input = rx::RxInput {
            op: match op {
                OP_STATE => rx::RxOp::STATE,
                OP_DRAW => rx::RxOp::DRAW,
                OP_PRIMITIVE => rx::RxOp::PRIMITIVE,
                _ => rx::RxOp::DRAW_END,
            },
            write: state_write,
            primitive,
            ..zero!<rx::RxInput>()
        };
        let tok = send_if(tok, input_s, send && op != OP_SCENE, input);
        let tok = send_if(tok, base_s, send && op == OP_SCENE, b);

        let done = r.at == N_%(tag)s && !r.busy;
        send_if(tok, terminator, done, true);
        Run%(tag)sState {
            at: r.at + (send as u32),
            scene: if send && op == OP_SCENE { a } else { r.scene },
            rule: if send && op == OP_SCENE { c as u2 } else { r.rule },
            busy: if got_idle { u1:0 } else if send && op == OP_END { u1:1 } else { r.busy },
        }
    }
}
"""

# Not in the default set, only with --only: the RTL limits the depth to the range
# of the viewport that was written last, not to that of the primitive's.
SKIPPED = ("vp-index-z",)

SHAPES = {0: {"clip": 1, "coarse": 1, "msaa": 1}, 1: {"clip": 0, "coarse": 0, "msaa": 0}}


def entries_of(scene):
    """The free mask of each primitive: an entry comes back with its last use."""
    last = {}
    for i, (_, verts) in enumerate(scene.prims):
        for j, v in enumerate(verts):
            last[v] = (i, j)
    out = []
    for i, (_, verts) in enumerate(scene.prims):
        out.append(sum(1 << j for j, v in enumerate(verts) if last[v] == (i, j)))
    return out


def number_of(scene, i):
    return (scene.number_base + i) & 0xFFFFFFFF


def dslx_source(scenes, shape):
    """The harness for scenes of one shape; returns the source."""
    records, position, header = [], [], []
    base = 0
    for num, s in scenes:
        records.append((1, num, base, s.early_rule))
        records += [(0, i, v, 0) for i, v in s.state_words()]
        records.append((2, 0, 0, 0))
        free = entries_of(s)
        for i, (kind, verts) in enumerate(s.prims):
            v = verts + [verts[-1]] * (3 - len(verts))
            records.append((3, kind | v[0] << 8 | v[1] << 16 | v[2] << 24, number_of(s, i), free[i]))
        records.append((4, 0, 0, 0))
        for n in range(len(s.verts)):
            words = pt_words(s, n, base)
            position += [words[k] for k in range(4)]
            header += [words[68], words[69], words[70]]
        base += len(s.verts)

    def array(name, values):
        return "const %s = u32[%d]:[%s];\n" % (name, len(values),
                                               ", ".join("0x%x" % v for v in values))

    tag = "S%d" % shape
    text = array("PT_POSITION", position) + array("PT_HEADER", header)
    text += "const N_%s = u32:%d;\n" % (tag, len(records))
    text += "const INPUT_%s = (u3, u32, u32, u32)[%d]:[\n%s];\n" % (
        tag, len(records),
        "".join("    (u3:%d, u32:0x%x, u32:0x%x, u32:0x%x),\n" % r for r in records))
    head = DSLX_HEAD.replace("import vf.vf_types;\n", "import vf.vf_types;\n\n" + text, 1)
    values = dict(SHAPES[shape], tag=tag)
    return head + DSLX_RUN % values


def interpret(path):
    xls = os.environ.get("XLS_DIR", os.path.expanduser("~/tools/xls"))
    run = subprocess.run(
        [os.path.join(xls, "interpreter_main"), "--dslx_stdlib_path=%s/xls/dslx/stdlib" % xls,
         "--dslx_path=%s/hls/atg3" % ROOT, "--compare=none", "--alsologtostderr",
         "--max_ticks=100000000", path],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True,
        timeout=900)
    if run.returncode != 0:
        sys.exit("the model failed:\n" + run.stdout[-4000:])
    return run.stdout


def records_of(text):
    """The trace of the harness, split at the end of each scene."""
    scenes, current = [], []
    for match in re.finditer(r"\] REC (\w) ([0-9a-f _]*)", text):
        kind = match.group(1)
        v = [int(x.replace("_", ""), 16) for x in match.group(2).split()]
        if kind == "D":
            scenes.append((v[0], current))
            current = []
        else:
            current.append((kind, v))
    assert not current
    return scenes


def expected(scene, records):
    """What the testbench compares, from the records of one scene."""
    prims = []
    for i, (kind, verts) in enumerate(scene.prims):
        pid = number_of(scene, i)
        if scene.flags & 4:
            v0 = scene.verts[verts[0]]
            pid = v0[3]
            assert pid is not None
        prims.append({"id": pid, "nverts": VERTICES[kind], "kind": kind,
                      "warps": [], "quads": []})
    tests, frees = [], {}
    table, quads = [], []
    index = 0		# The primitive whose records come: they end with its free.
    for kind, v in records:
        if kind == "T":
            x, y, layer, front, mask = v[:5]
            depths = [v[5 + bit] if mask >> bit & 1 else 0 for bit in range(16)]
            tests.append((x, y, mask, depths, front, layer))
        elif kind == "A":
            table.append((v[0], v[1]))
        elif kind == "Q":
            quads.append({"slot": v[0], "x": v[1], "y": v[2], "regs": []})
        elif kind == "R":
            assert v[0] == len(quads[-1]["regs"])
            quads[-1]["regs"].append(v[1:])
        elif kind == "L":
            mask, qbc, front, layer, _layer_word, _viewport_word, pid, _seq = v
            p = prims[index]
            assert pid == p["id"], (pid, p["id"])
            assert mask == (1 << 4 * len(quads)) - 1
            warp = len(p["warps"])
            for q in quads:
                nibble = qbc >> 4 * q["slot"] & 15
                p["quads"].append((warp, q["slot"], nibble, q["regs"]))
            p["warps"].append((len(quads), front, layer, table))
            table, quads = [], []
        elif kind == "F":
            for j in range(3):
                if v[3] >> j & 1:
                    frees[v[j]] = frees.get(v[j], 0) + 1
            index += 1
    assert index == len(scene.prims) and not table and not quads
    return prims, tests, frees


def care_mask(scene, kind):
    """The registers of a quad that are compared."""
    # Bit 16: r7..r9 must not be written.
    n = 0x3FF if scene.centroid else 0x1007F
    if kind == POINT:
        n &= 0x1007B		# Not r2, and not r7..r9.
    return n


def vector(scene, num, result):
    prims, tests, frees = result
    words = [num, scene.shape, scene.grant, scene.early_rule, int(scene.abort)]
    state = scene.state_words()
    words.append(len(state))
    for i, v in state:
        words += [i, v]
    pt = []
    for n in range(len(scene.verts)):
        pt += [(n, k, v) for k, v in sorted(pt_words(scene, n, scene.pt_base).items())]
    words.append(len(pt))
    for t in pt:
        words += list(t)
    words.append(len(scene.prims))
    free = entries_of(scene)
    for i, (kind, verts) in enumerate(scene.prims):
        v = verts + [verts[-1]] * (3 - len(verts))
        words += [kind << 24 | v[2] << 16 | v[1] << 8 | v[0], free[i], number_of(scene, i)]
    for p in prims:
        words += [p["id"], p["nverts"], int(scene.samples == 2), len(p["warps"])]
        for n, front, layer, table in p["warps"]:
            if scene.samples == 2:	# 0xFFA and 0xFFB are not used.
                table = [(a, d) for a, d in table if a not in (0xFFA, 0xFFB)]
            words += [n, front, layer, len(table)]
            for a, d in table:
                words += [a, d]
        words.append(len(p["quads"]))
        care = care_mask(scene, p["kind"])
        for warp, slot, nibble, regs in p["quads"]:
            words += [warp << 16 | slot << 8 | nibble, care]
            for lane in regs:
                words += lane
    words.append(len(tests))
    for x, y, mask, depths, front, layer in tests:
        words += [y << 16 | x, mask, front << 12 | layer] + depths
    words.append(len(frees))
    for e, n in sorted(frees.items()):
        words += [e, n]
    return words


def run_model(scenes, work, tag, group):
    """Runs (number, scene) pairs through the model; returns {number: result}."""
    out = {}
    for shape in SHAPES:
        chosen = [(n, s) for n, s in scenes if s.shape == shape]
        for first in range(0, len(chosen), group):
            part = chosen[first:first + group]
            base = 0
            for _, s in part:
                s.pt_base = base
                base += len(s.verts)
            path = os.path.join(work, "rx_model_%s_%d_%d.x" % (tag, shape, first))
            with open(path, "w") as f:
                f.write(dslx_source(part, shape))
            start = time.time()
            text = interpret(path)
            done = records_of(text)
            assert [n for n, _ in done] == [n for n, _ in part]
            for (num, s), (_, records) in zip(part, done):
                out[num] = expected(s, records)
            sys.stderr.write("shape %d, scenes %d..%d: %.0f s\n" %
                             (shape, first, first + len(part) - 1, time.time() - start))
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-o", default=os.path.join(ROOT, "sim/vec/rx_model.txt"))
    ap.add_argument("-w", default=os.path.join(ROOT, "build/rx_model"))
    ap.add_argument("-n", type=int, default=16, help="random scenes")
    ap.add_argument("-g", type=int, default=40, help="scenes in one run of the interpreter")
    ap.add_argument("--only", help="only the scenes whose name matches this expression")
    ap.add_argument("--list", action="store_true", help="print the scenes and stop")
    args = ap.parse_args()
    xls = os.environ.get("XLS_DIR", os.path.expanduser("~/tools/xls"))
    if not os.access(os.path.join(xls, "interpreter_main"), os.X_OK):
        sys.stderr.write("no DSLX interpreter in %s\n" % xls)
        sys.exit(77)
    scenes = list(enumerate(directed() + randomised(args.n)))
    if not args.only:
        scenes = [(n, s) for n, s in scenes if s.name.split("/")[0] not in SKIPPED]
    if args.only:
        scenes = [(n, s) for n, s in scenes if re.search(args.only, s.name)]
    if args.list:
        for n, s in scenes:
            print(n, s.name, s.shape, len(s.prims))
        return
    os.makedirs(args.w, exist_ok=True)
    results = run_model(scenes, args.w, "a", args.g)
    words = [len(scenes)]
    for n, s in scenes:
        words += vector(s, n, results[n])
    with open(args.o, "w") as f:
        f.write("".join("%08x\n" % w for w in words))
    warps = sum(len(p["warps"]) for r in results.values() for p in r[0])
    quads = sum(len(p["quads"]) for r in results.values() for p in r[0])
    tests = sum(len(r[1]) for r in results.values())
    sys.stderr.write("%d scenes, %d warps, %d quads, %d early requests, %d words\n" %
                     (len(scenes), warps, quads, tests, len(words)))


if __name__ == "__main__":
    main()
