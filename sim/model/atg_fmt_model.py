#!/usr/bin/python3
# Amaterrace GPU
# Copyright (C) 2026 Awe Morris
#
# SPDX-License-Identifier: Zlib
"""Makes sim/vec/fmt_model.txt, the vectors of sim/tb-us+/atg_fmt_model_tb.v.

The inputs are chosen here (directed cases and random ones from a fixed
seed).  The expected values come from the functional model of the format
conversions in hls/atg3/fmt/ and hls/atg3/common/fmt_num.x, which is written
from the specification: the inputs run through it in the DSLX interpreter.
Nothing is taken from the RTL.

usage: atg_fmt_model.py [-o FILE] [-w WORK_DIRECTORY] [--full]

--full makes the large set (all codes of the 16-bit and 10/11-bit types,
all half boundaries, all boundaries of every UNORM width; the colour writes
are the same as in the small set, the render backend being slow to simulate);
it is too large to keep and goes to build/fmt_model_full.txt by default.  The testbench reads
it with the plusarg +full.

The interpreter is $XLS_DIR/interpreter_main (default ~/tools/xls).  Without
it nothing is written, and the exit code is 77.

File: one record on a line, numbers in hexadecimal.
  R flag fmt stencil raw v0 v1 v2 v3		texel to four components
  U flag width code value			UNORM code to binary32
  F flag width x code				binary32 to UNORM code
  H flag x code					binary32 to half
  P flag fmt write_mask r g b a data mask	colour write
  D code value					sRGB code to linear
  E flag x code					linear to sRGB code
  Z flag x code					depth to 24 bits
  K flag a b results				depth comparison, one bit per op
  C config index value mask			one word of the capability block

Capability configurations (field of FmtConfig <- parameter of atg_cp_caps,
and its value in the testbench):

  field              parameter of atg_cp_caps                  board  all
  ghci_minor         GHCI_MINOR (atg_top derives it)               0    1
  has_su             NSU != 0                                      1    1
  has_vf             HAS_VF                                        1    1
  has_tu             HAS_TU                                        1    1
  has_rop            HAS_ROP (and MRT_COUNT != 0)                  1    1
  has_disp           HAS_DISP                                      1    1
  has_blt            HAS_BLT                                       1    1
  tu_ffilt           HAS_FFILT                                     0    1
  tu_bilinear        TU_BILINEAR                                   0    1
  tu_bc              HAS_BC                                        0    1
  tu_etc2            HAS_ETC                                       0    1
  astc               ENABLE_ASTC                                   0    1
  astc_hdr           ENABLE_ASTC_HDR                               0    1
  sampler_minmax     ENABLE_SAMPLER_MINMAX                         0    1
  sampler_ycbcr      ENABLE_SAMPLER_YCBCR                          0    1
  fmt_srgb           HAS_FMT_SRGB                                  1    1
  fmt_rgb565         HAS_FMT_RGB565                                0    1
  fmt_depth16        HAS_D16                                       0    1
  fmt_depth24_s8     HAS_D24S8                                     1    1
  fmt_depth32f       HAS_D32F                                      0    1
  fmt_depth32f_s8    HAS_D32S8                                     0    1
  fmt_stencil8       HAS_S8                                        0    1
  rop_stencil        HAS_STENCIL (the board top: ROP_STENCIL=1)    1    1
  rop_fblend         HAS_FBLEND                                    0    1
  rop_pack           HAS_ROP_PACK                                  0    1
  texel_buffer       ENABLE_TEXEL_BUFFER                           0    1
  opt_storage_image  ENABLE_OPT_STORAGE_IMAGE                      0    1
  dc_fixed_vga       DC_FIXED_VGA (board top: 1)                   1    0
"""

import argparse
import os
import random
import re
import struct
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
CHUNK = 64
PER_FILE = 16384

# ---------------------------------------------------------------------------
# The model

HEAD = """
import common.fmt_num;
import fmt.fmt_table;
import fmt.fmt_unpack;
import fmt.fmt_encode;
import fmt.fmt_srgb;
import fmt.fmt_pack;
import fmt.fmt_depth;
import fmt.fmt_caps;

fn cmp_mask(a: u32, b: u32) -> u8 {
    for (i, acc) in u32:0..u32:8 {
        let r = fmt_depth::compare_depth(u8:0x72, (i as u3) as fmt_depth::CompareOp, a, b as uN[128]);
        acc | ((r as u8) << i)
    }(u8:0)
}
"""


class Model:
    def __init__(self, work):
        self.xls = os.environ.get("XLS_DIR", os.path.expanduser("~/tools/xls"))
        self.work = work
        self.count = 0
        self.calls = 0

    def run(self, rows, types, expr, outs, extra=""):
        """expr of the arguments a0, a1, ...; returns outs of its result r for each row."""
        result = []
        for base in range(0, len(rows), PER_FILE):
            result += self.run_file(rows[base:base + PER_FILE], types, expr, outs, extra)
        return result

    def run_file(self, rows, types, expr, outs, extra):
        self.count += 1
        self.calls += len(rows)
        path = os.path.join(self.work, "fmt_model_%d.x" % self.count)
        chunks = [rows[i:i + CHUNK] for i in range(0, len(rows), CHUNK)]
        with open(path, "w") as f:
            f.write(HEAD + extra)
            for c, chunk in enumerate(chunks):
                padded = chunk + [chunk[-1]] * (CHUNK - len(chunk))
                for k, t in enumerate(types):
                    f.write("const A%d_%d = %s[%d]:[%s];\n" % (
                        k, c, t, CHUNK, ",".join("%s:0x%x" % (t, r[k]) for r in padded)))
                call = expr
                for k in range(len(types)):
                    call = call.replace("a%d" % k, "A%d_%d[i]" % (k, c))
                f.write("fn f%d() {\n    for (i, ()) in u32:0..u32:%d {\n        let r = %s;\n" %
                        (c, len(chunk), call))
                f.write("        trace_fmt!(\"REC %s\", %s);\n    }(())\n}\n" %
                        (" ".join(["{:x}"] * len(outs)), ", ".join(outs)))
            f.write("#[test]\nfn run() {\n%s}\n" % "".join(
                "    f%d();\n" % c for c in range(len(chunks))))
        run = subprocess.run(
            [os.path.join(self.xls, "interpreter_main"),
             "--dslx_stdlib_path=%s/xls/dslx/stdlib" % self.xls,
             "--dslx_path=%s/hls/atg3" % ROOT, "--compare=none", "--alsologtostderr", path],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True,
            timeout=1800)
        out = [[int(v.replace("_", ""), 16) for v in m.group(1).split()]
               for m in re.finditer(r"\] REC ([0-9a-f_ ]+)", run.stdout)]
        if run.returncode != 0 or len(out) != len(rows):
            sys.stderr.write(run.stdout[-4000:])
            raise SystemExit("model: %s: exit %d, %d of %d results" %
                             (path, run.returncode, len(out), len(rows)))
        return out


# ---------------------------------------------------------------------------
# Numbers

def f2b(v):
    try:
        return struct.unpack("<I", struct.pack("<f", v))[0]
    except OverflowError:
        return 0xFF800000 if v < 0 else 0x7F800000


def b2f(b):
    return struct.unpack("<f", struct.pack("<I", b))[0]


def is_special(b):
    """NaN, infinity or a denormal."""
    e, m = b >> 23 & 0xFF, b & 0x7FFFFF
    return e == 0xFF or (e == 0 and m != 0)


def around(b, ulps=1):
    return [(b + d) & 0xFFFFFFFF for d in range(-ulps, ulps + 1)]


SPECIALS = [0x00000000, 0x80000000, 0x3F800000, 0xBF800000, 0x3F000000, 0x3F7FFFFF,
            0x3F800001, 0x3FC00000, 0x40000000, 0x7F800000, 0xFF800000, 0x7FC00000,
            0xFFC00000, 0x7F800001, 0x7FFFFFFF, 0x00000001, 0x80000001, 0x007FFFFF,
            0x807FFFFF, 0x00800000, 0x33000000, 0x477FE000, 0x477FF000, 0x47800000,
            0x7F7FFFFF, 0xFF7FFFFF]


# ---------------------------------------------------------------------------
# Formats, as the model's table has them

KIND = {"ABSENT": 0, "UNORM": 1, "SNORM": 2, "UINT": 3, "SINT": 4, "SFLOAT": 5,
        "UFLOAT": 6, "SRGB": 7, "SHARED": 8}
CL_UNDEFINED, CL_COLOR, CL_DS, CL_BLOCK, CL_YCBCR = range(5)


def format_infos(model):
    outs = ["(r.class as u3)", "r.bytes"]
    for name in ["r.rgba[0]", "r.rgba[1]", "r.rgba[2]", "r.rgba[3]", "r.depth", "r.stencil"]:
        outs += ["(%s.kind as u4)" % name, "%s.pos" % name, "%s.width" % name]
    rows = model.run([(f,) for f in range(256)], ["u8"], "fmt_table::format_info(a0)", outs)
    infos = []
    for r in rows:
        comps = [tuple(r[2 + 3 * i:5 + 3 * i]) for i in range(6)]
        infos.append({"class": r[0], "bytes": r[1], "rgba": comps[:4], "depth": comps[4],
                      "stencil": comps[5]})
    return infos


# ---------------------------------------------------------------------------
# Texel to components

def patterns(kind, width):
    top = (1 << width) - 1
    out = [0, 1, top, top - 1, 1 << (width - 1), (1 << (width - 1)) - 1,
           ((1 << (width - 1)) + 1) & top]
    if kind == KIND["SFLOAT"] and width == 16:
        out += [0x7C00, 0xFC00, 0x7E00, 0x7C01, 0xFDFF, 0x0001, 0x8001, 0x03FF, 0x0400,
                0x8000, 0x3C00, 0xBC00, 0x7BFF]
    if kind == KIND["SFLOAT"] and width == 32:
        out += SPECIALS
    if kind == KIND["UFLOAT"]:
        m = width - 5
        out += [0x1F << m, (0x1F << m) | 1, 1, (1 << m) - 1, 1 << m, (0x1E << m) | ((1 << m) - 1)]
    return out


def special_field(kind, width, v):
    if kind == KIND["SFLOAT"] and width == 32:
        return is_special(v)
    if kind in (KIND["SFLOAT"], KIND["UFLOAT"]):
        m = width - 6 if kind == KIND["SFLOAT"] else width - 5
        e = v >> m & 0x1F
        return e == 0x1F or (e == 0 and v & ((1 << m) - 1) != 0)
    return False


def build(comps, values):
    raw = 0
    for (_, pos, width), v in zip(comps, values):
        raw |= (v & ((1 << width) - 1)) << pos
    return raw


def texel_raws(rng, info, sten, full, chosen):
    """Returns (raw, special) pairs of one format and aspect."""
    nbits = 8 * info["bytes"]
    if info["class"] in (CL_UNDEFINED, CL_BLOCK, CL_YCBCR):
        return [(0, 0), (rng.getrandbits(128), 0)]
    if info["class"] == CL_DS:
        comps = [c for c in (info["depth"], info["stencil"]) if c[2]]
    else:
        comps = [c for c in info["rgba"] if c[2]]
    out = []

    def add(values):
        special = any(special_field(c[0], c[2], v & ((1 << c[2]) - 1))
                      for c, v in zip(comps, values))
        out.append((build(comps, values), int(special)))

    lists = [patterns(c[0], c[2]) for c in comps]
    for i in range(max(len(p) for p in lists)):
        add([p[(i + 3 * k) % len(p)] if len(p) > 3 * k else p[i % len(p)]
             for k, p in enumerate(lists)])
    for i in range(max(len(p) for p in lists)):
        add([p[i % len(p)] for p in lists])
    if any(c[2] <= 8 for c in comps):
        for v in range(256):
            add([(v + 37 * k) & ((1 << c[2]) - 1) for k, c in enumerate(comps)])
    for _ in range(32):
        out.append((rng.getrandbits(nbits), 0))
    for _ in range(8):
        out.append((rng.getrandbits(128), 0))
    if full:
        for c in comps:
            if 8 < c[2] <= 16 and (c[0], c[2]) in chosen:
                for v in range(1 << c[2]):
                    add([v] * len(comps))
    return out


def texel_records(model, rng, infos, full, lines):
    # In the full set, all codes of one format per (kind, width): the one with
    # the most components.
    best = {}
    for f, info in enumerate(infos):
        if info["class"] in (CL_COLOR, CL_DS):
            comps = [c for c in info["rgba"] + [info["depth"]] if c[2]]
            for c in comps:
                if 8 < c[2] <= 16:
                    key = (c[0], c[2])
                    if key not in best or len(comps) > best[key][0]:
                        best[key] = (len(comps), f)
    rows, flags = [], []
    for f, info in enumerate(infos):
        # The vertex fetcher's converter, under test here, never gets the two
        # formats with a separate or 8-byte stencil.
        if f in (0x73, 0x75):
            continue
        chosen = [key for key, v in best.items() if v[1] == f]
        texel = info["class"] in (CL_COLOR, CL_DS)
        raws = texel_raws(rng, info, 0, full, chosen)
        for raw, special in raws:
            rows.append((f, 0, raw))
            flags.append(4 if not texel else special)
        if info["stencil"][2]:
            for raw, _ in raws:
                rows.append((f, 1, raw))
                flags.append(2)
    want = model.run(rows, ["u8", "u1", "uN[128]"], "fmt_unpack::unpack_texel(a0, a1, a2)",
                     ["r[0]", "r[1]", "r[2]", "r[3]"])
    for (f, sten, raw), flag, w in zip(rows, flags, want):
        lines.append("R %x %x %x %x %x %x %x %x" % ((flag, f, sten, raw) + tuple(w)))


# ---------------------------------------------------------------------------
# UNORM code to binary32

def unorm_records(model, rng, full, lines):
    rows = []
    for w in (1, 2, 4, 5, 6, 7, 8, 10, 11, 15, 16, 24):
        top = (1 << w) - 1
        if w <= 11 or (full and w <= 16):
            codes = range(top + 1)
        else:
            count = 100000 if full else (4096 if w == 24 else 1024)
            codes = list(range(128)) + list(range(top - 127, top + 1))
            codes += [1 << b for b in range(w)] + [(1 << b) - 1 for b in range(1, w)]
            codes += [rng.randrange(top + 1) for _ in range(count)]
        rows += [(c, w) for c in codes]
    want = model.run(rows, ["u24", "u6"], "fmt_num::unorm_width_to_f32(a0, a1)", ["r"])
    for (c, w), v in zip(rows, want):
        lines.append("U %x %x %x %x" % (int(w == 11), w, c, v[0]))


# ---------------------------------------------------------------------------
# Binary32 to UNORM code and to half

def unorm_boundaries(width, codes):
    top = (1 << width) - 1
    out = []
    for c in codes:
        out += around(f2b((c + 0.5) / top))
    return out


def to_unorm_records(model, rng, full, lines):
    rows, flags = [], []
    for w in range(1, 17):
        top = (1 << w) - 1
        if full or w <= 10:
            codes = range(top)
        else:
            codes = list(range(32)) + list(range(top - 32, top))
            codes += [rng.randrange(top) for _ in range(192)]
        used = w in (2, 8, 10)
        for x in unorm_boundaries(w, codes):
            rows.append((x, w))
            flags.append(0)
        for x in SPECIALS:
            rows.append((x, w))
            flags.append(1)
        for _ in range(800 if used else 100):
            rows.append((f2b(rng.random()), w))
            flags.append(2)
        for _ in range(400 if used else 50):
            x = rng.getrandbits(32)
            rows.append((x, w))
            flags.append(1 if is_special(x) or x >> 31 else 2)
    want = model.run(rows, ["u32", "u6"], "fmt_encode::f32_to_unorm(a0, a1)", ["r"])
    for (x, w), flag, v in zip(rows, flags, want):
        lines.append("F %x %x %x %x" % (flag, w, x, v[0]))


def half_value(h):
    e, m = h >> 10 & 0x1F, h & 0x3FF
    v = m * 2.0 ** -24 if e == 0 else (1024 + m) * 2.0 ** (e - 25)
    return -v if h & 0x8000 else v


def half_boundaries(rng, full):
    """binary32 values at and next to the middle between two halves."""
    if full:
        halves = list(range(0x7C00))
    else:
        halves = []
        for e in range(31):
            halves += [e << 10 | m for m in (0, 1, 2, 511, 512, 1022, 1023)]
        halves += [rng.randrange(0x7C00) for _ in range(512)]
    out = []
    for h in halves:
        # The one above the largest finite half stands for 2^16.
        upper = 65536.0 if h == 0x7BFF else half_value(h + 1)
        x = f2b((half_value(h) + upper) / 2)
        for y in around(x):
            out += [y, y | 0x80000000]
    return out


def to_half_records(model, rng, full, lines):
    rows, flags = [], []
    for x in half_boundaries(rng, full):
        rows.append((x,))
        flags.append(0)
    for x in SPECIALS + around(f2b(2.0 ** -14), 2) + around(f2b(2.0 ** -24), 2) + around(
            f2b(2.0 ** -25), 2) + around(f2b(65504.0), 2) + around(f2b(65520.0), 2) + around(
            f2b(65536.0), 2) + around(0x7F800000, 2) + around(0xFF800000, 2):
        rows.append((x,))
        flags.append(1)
    for _ in range(4096):
        x = rng.getrandbits(32)
        rows.append((x,))
        flags.append(1 if is_special(x) else 2)
    want = model.run(rows, ["u32"], "fmt_encode::f32_to_half(a0)", ["r"])
    for (x,), flag, v in zip(rows, flags, want):
        lines.append("H %x %x %x" % (flag, x, v[0]))


# ---------------------------------------------------------------------------
# Colour writes

def srgb_boundary(c):
    """The linear value in the middle between the sRGB codes c and c + 1."""
    s = (c + 0.5) / 255
    return s / 12.92 if s <= 0.04045 else ((s + 0.055) / 1.055) ** 2.4


def pack_values(rng, kind, width):
    """Values of one component, the directed ones."""
    top = (1 << width) - 1
    if kind in (KIND["UNORM"], KIND["SRGB"]):
        if kind == KIND["SRGB"]:
            codes = [0, 1, 2, 9, 10, 11, 64, 127, 128, 187, 188, 253, 254]
            return [y for c in codes for y in around(f2b(srgb_boundary(c)))]
        if width <= 6:
            codes = range(top)
        else:
            codes = [0, 1, 2, top >> 1, top - 2, top - 1] + [rng.randrange(top) for _ in range(20)]
        return unorm_boundaries(width, codes)
    if kind == KIND["SFLOAT"] and width == 16:
        halves = [0, 1, 0x3FF, 0x400, 0x3BFF, 0x3C00, 0x7BFE, 0x7BFF]
        halves += [rng.randrange(0x7C00) for _ in range(16)]
        out = []
        for h in halves:
            upper = 65536.0 if h == 0x7BFF else half_value(h + 1)
            x = f2b((half_value(h) + upper) / 2)
            out += around(x) + [y | 0x80000000 for y in around(x)]
        return out
    if kind == KIND["UFLOAT"]:
        return [f2b(v) for v in (0.25, 1.0 / 3, 65023.0, 65024.0, 64511.0, 64512.0, 6e-5, 1e-6)]
    return []


def pack_records(model, rng, infos, color, lines):
    rows, flags = [], []
    for f in color:
        info = infos[f]
        comps = info["rgba"]
        kind = comps[0][0]
        integer = kind in (KIND["UINT"], KIND["SINT"])

        def limits(c):
            w = c[2]
            if c[0] == KIND["UINT"]:
                return 0, (1 << w) - 1
            return -(1 << (w - 1)), (1 << (w - 1)) - 1

        def flag_of(values, wm):
            written = [(c, v) for k, (c, v) in enumerate(zip(comps, values))
                       if c[2] and wm >> k & 1]
            if integer:
                for c, v in written:
                    lo, hi = limits(c)
                    n = v - (1 << 32) if c[0] == KIND["SINT"] and v >> 31 else v
                    if not lo <= n <= hi:
                        return 3
                return 2
            return int(any(is_special(v) for _, v in written))

        def add(values, wm=0xF):
            rows.append((f,) + tuple(values) + (wm,))
            flags.append(flag_of(values, wm))

        def in_range():
            out = []
            for c in comps:
                if not c[2]:
                    out.append(rng.getrandbits(32))
                elif integer:
                    lo, hi = limits(c)
                    out.append(rng.randint(lo, hi) & 0xFFFFFFFF)
                else:
                    out.append(f2b(rng.random()))
            return out

        if integer:
            points = []
            for c in comps:
                lo, hi = limits(c) if c[2] else (0, 1)
                p = [0, 1, hi, hi - 1, hi + 1, lo, lo - 1, lo + 1, -1, 2, 0x7FFFFFFF,
                     -(1 << 31), (1 << 32) - 1, hi + 2]
                points.append([v & 0xFFFFFFFF for v in p])
            for i in range(14):
                add([p[i] for p in points])
                add([points[k][(i + k) % 14] for k in range(4)])
            for _ in range(32):
                add(in_range())
            for _ in range(32):
                add([rng.getrandbits(32) for _ in range(4)])
        else:
            for i, s in enumerate(SPECIALS):
                add([s] * 4)
                add([s if k == i % 4 else f2b(rng.random()) for k in range(4)])
            directed = [pack_values(rng, c[0], c[2]) if c[2] else [] for c in comps]
            most = max(len(d) for d in directed)
            for i in range(most):
                add([d[i % len(d)] if d else f2b(rng.random()) for d in directed])
            for _ in range(48):
                add(in_range())
            for _ in range(16):
                add([rng.getrandbits(32) for _ in range(4)])
        # Masks that differ in what they select of this format's components.
        count = sum(1 for c in comps if c[2])
        masks = {1: (0, 1, 0xE), 2: (0, 1, 2, 0xD, 0xE)}.get(count, (0, 1, 2, 4, 8, 5, 0xA, 7, 0xE))
        for wm in masks:
            for _ in range(4):
                add(in_range(), wm)
    want = model.run(rows, ["u8", "u32", "u32", "u32", "u32", "u4"],
                     "fmt_pack::pack_color(a0, u32[4]:[a1, a2, a3, a4], a5)",
                     ["r.data", "r.mask"])
    # Writes of one format and one mask stand together: the testbench makes one
    # run of the render backend for them.
    order = sorted(range(len(rows)), key=lambda i: (rows[i][0], rows[i][5]))
    for i in order:
        f, r, g, b, a, wm = rows[i]
        lines.append("P %x %x %x %x %x %x %x %x %x" %
                     (flags[i], f, wm, r, g, b, a, want[i][0], want[i][1]))


# ---------------------------------------------------------------------------
# sRGB

def srgb_records(model, rng, full, lines):
    rows = [(c,) for c in range(256)]
    want = model.run(rows, ["u8"], "fmt_srgb::srgb_to_linear(a0)", ["r"])
    for (c,), v in zip(rows, want):
        lines.append("D %x %x" % (c, v[0]))
    rows, flags = [], []
    for c in range(255):
        for x in around(f2b(srgb_boundary(c)), 2):
            rows.append((x,))
            flags.append(0)
    for x in SPECIALS + around(f2b(0.0031308), 2) + around(f2b(0.04045), 2):
        rows.append((x,))
        flags.append(int(is_special(x) or x >> 31 != 0 or x > 0x3F800000))
    for _ in range(8000 if full else 1000):
        rows.append((f2b(rng.random()),))
        flags.append(0)
    for _ in range(2000 if full else 200):
        x = rng.getrandbits(32)
        rows.append((x,))
        flags.append(int(is_special(x) or x >> 31 != 0 or x > 0x3F800000))
    want = model.run(rows, ["u32"], "fmt_srgb::linear_to_srgb(a0)", ["r"])
    for (x,), flag, v in zip(rows, flags, want):
        lines.append("E %x %x %x" % (flag, x, v[0]))


# ---------------------------------------------------------------------------
# Depth

def depth_records(model, rng, full, lines):
    top = (1 << 24) - 1
    codes = list(range(128)) + list(range(top - 128, top))
    codes += [rng.randrange(top) for _ in range(20000 if full else 1024)]
    rows, flags = [], []
    for x in unorm_boundaries(24, codes):
        rows.append((x,))
        flags.append(0)
    for x in SPECIALS:
        rows.append((x,))
        flags.append(1)
    for _ in range(1000):
        rows.append((f2b(rng.random()),))
        flags.append(2)
    for _ in range(500):
        x = rng.getrandbits(32)
        rows.append((x,))
        flags.append(1 if is_special(x) else 2)
    # 0x71: X8_D24_UNORM_PACK32.
    want = model.run(rows, ["u32"], "fmt_depth::encode_depth(u8:0x71, a0)", ["r"])
    for (x,), flag, v in zip(rows, flags, want):
        lines.append("Z %x %x %x" % (flag, x, v[0]))

    values = [0x00000000, 0x80000000, 0x00000001, 0x80000001, 0x007FFFFF, 0x807FFFFF,
              0x00800000, 0x80800000, 0x3F800000, 0xBF800000, 0x3F000000, 0x3F800001,
              0x3F7FFFFF, 0x7F7FFFFF, 0xFF7FFFFF, 0x7F800000, 0xFF800000, 0x7FC00000,
              0xFFC00000, 0x7F800001]
    pairs = [(a, b) for a in values for b in values]
    for _ in range(1000 if full else 200):
        pairs.append((rng.getrandbits(32), rng.getrandbits(32)))
    for _ in range(500 if full else 100):
        a = f2b(rng.random())
        pairs.append((a, a + rng.choice((-1, 0, 1))))
    want = model.run(pairs, ["u32", "u32"], "cmp_mask(a0, a1)", ["r"])
    for (a, b), v in zip(pairs, want):
        nan = any(x & 0x7FFFFFFF > 0x7F800000 for x in (a, b))
        denormal = any(x & 0x7F800000 == 0 and x & 0x7FFFFF for x in (a, b))
        flag = 0 if nan else 1 if denormal else 2 if 0x80000000 in (a, b) else 3
        lines.append("K %x %x %x %x" % (flag, a, b, v[0]))


# ---------------------------------------------------------------------------
# Capability words

BOARD = dict(ghci_minor=0, has_su=1, has_vf=1, has_tu=1, has_rop=1, has_disp=1, has_blt=1,
             tu_ffilt=0, tu_bilinear=0, tu_bc=0, tu_etc2=0, astc=0, astc_hdr=0,
             sampler_minmax=0, sampler_ycbcr=0, fmt_srgb=1,
             fmt_rgb565=0, fmt_depth16=0, fmt_depth24_s8=1, fmt_depth32f=0,
             fmt_depth32f_s8=0, fmt_stencil8=0, rop_stencil=1, rop_fblend=0, rop_pack=0, texel_buffer=0, opt_storage_image=0, dc_fixed_vga=1)
ALL = dict({k: 1 for k in BOARD}, dc_fixed_vga=0)
CONFIGS = [BOARD, ALL]	# the number of a record: 0 board, 1 all


def cap_records(model, lines):
    for number, cfg in enumerate(CONFIGS):
        const = "const CFG = fmt_caps::FmtConfig { %s };\n" % ", ".join(
            "%s: u1:%d" % kv for kv in cfg.items())
        head = model.run([(0,)], ["u32"],
                         "(fmt_caps::cap_dwords(CFG) + a0, fmt_caps::fmt2_first_word(CFG), "
                         "fmt_caps::fmt_count(CFG))", ["r.0", "r.1", "r.2"], const)[0]
        # Word 1 [31:16] CAP_DWORDS, word 15 [31:16] FMT2_FIRST_REG, word 17 FMT_COUNT.
        lines.append("C %x 1 %x ffff0000" % (number, head[0] << 16))
        lines.append("C %x f %x ffff0000" % (number, head[1] << 16))
        lines.append("C %x 11 %x ffffffff" % (number, head[2]))
        want = model.run([(i,) for i in range(32, 1024)], ["u32"],
                         "fmt_caps::format_table_dword(CFG, a0)", ["r"], const)
        for i, v in zip(range(32, 1024), want):
            lines.append("C %x %x %x ffffffff" % (number, i, v[0]))


# ---------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("-o", dest="out")
    parser.add_argument("-w", dest="work", default=os.path.join(ROOT, "build", "fmt_model"))
    parser.add_argument("--full", action="store_true")
    args = parser.parse_args()
    out = args.out or os.path.join(ROOT, "build/fmt_model_full.txt" if args.full
                                   else "sim/vec/fmt_model.txt")
    model = Model(args.work)
    if not os.access(os.path.join(model.xls, "interpreter_main"), os.X_OK):
        print("atg_fmt_model: no DSLX interpreter in %s" % model.xls)
        sys.exit(77)
    os.makedirs(args.work, exist_ok=True)
    os.makedirs(os.path.dirname(out), exist_ok=True)

    rng = random.Random(1)
    infos = format_infos(model)
    words = model.run([(f,) for f in range(256)], ["u8"],
                      "fmt_caps::fmt_word(fmt_caps::FULL, a0)", ["r"])
    color = [f for f in range(256) if words[f][0] & 4]

    lines = []
    texel_records(model, rng, infos, args.full, lines)
    unorm_records(model, rng, args.full, lines)
    to_unorm_records(model, rng, args.full, lines)
    to_half_records(model, rng, args.full, lines)
    pack_records(model, rng, infos, color, lines)
    srgb_records(model, rng, args.full, lines)
    depth_records(model, rng, args.full, lines)
    cap_records(model, lines)

    with open(out, "w") as f:
        f.write("\n".join(lines) + "\n")
    counts = {}
    for line in lines:
        counts[line[0]] = counts.get(line[0], 0) + 1
    print("atg_fmt_model: %s: %s; %d model calls; %d bytes" %
          (os.path.relpath(out, ROOT), " ".join("%s=%d" % kv for kv in counts.items()),
           model.calls, os.path.getsize(out)))


if __name__ == "__main__":
    main()
