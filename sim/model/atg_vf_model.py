#!/usr/bin/python3
# Amaterrace GPU
# Copyright (C) 2026 Awe Morris
#
# SPDX-License-Identifier: Zlib
"""Makes sim/vec/vf_model.txt, the vectors of sim/tb-us+/atg_vf_model_tb.v.

The draws are chosen here (directed cases and random ones from a fixed seed).
The expected primitives and registers come from the functional model of the VF
in hls/atg3/vf/, which is written from the specification: the draws run
through it in the DSLX interpreter.

usage: atg_vf_model.py [-o FILE] [-w WORK_DIRECTORY] [-n RANDOM_DRAWS]

The interpreter is $XLS_DIR/interpreter_main (default ~/tools/xls).  Without
it nothing is written, and the exit code is 77.

File: 32-bit hexadecimal words.
  number of index words, the words
  number of draws, then for each draw:
    number of STATE writes, {index, value}...
    number of primitives, {kind, first..last vertex numbers 3, instance, id}...
    number of vertices, {vertex, instance, writes, {register, value}...}...
    number of memory lines that may be read, {line number}... (64-byte lines)
"""

import argparse
import os
import random
import re
import subprocess
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
# The index words lie at INDEX_VA (across a 4 GiB boundary).  In the 16 MiB from
# ERROR_VA every fourth line answers with an error.  Everything else is a pattern
# that changes from draw to draw.
INDEX_VA = 0x2FFFFE000
ERROR_VA = 0x0E000000
NONE = {"va": 0, "size": 0, "stride": 0, "from_pso": 0}

# Format: (components, bytes, component size)
FORMATS = {0x04: (4, 4), 0x06: (3, 4), 0x28: (4, 4)}
for _group, _comps in ((0x10, 1), (0x18, 2), (0x20, 4)):
    for _kind in range(4):
        FORMATS[_group + _kind] = (_comps, _comps)
for _group, _comps in ((0x30, 1), (0x38, 2), (0x40, 4)):
    for _kind in range(5):
        FORMATS[_group + _kind] = (_comps, 2 * _comps)
for _group, _comps in ((0x50, 1), (0x58, 2), (0x60, 3), (0x68, 4)):
    for _kind in (2, 3, 4):
        FORMATS[_group + _kind] = (_comps, 4 * _comps)

TOPOLOGY = {0: "POINT", 1: "LINE", 2: "LINE_STRIP", 3: "TRIANGLE", 4: "TRIANGLE_STRIP",
            5: "TRIANGLE_FAN"}


class Scene:
    """The draws and the index words that they share."""

    def __init__(self, seed):
        self.rng = random.Random(seed)
        self.indices = []	# bytes, little endian
        self.draws = []

    def index_buffer(self, values, wide, skew=0):
        """Puts indices into the index memory; returns the address."""
        size = 4 if wide else 2
        while len(self.indices) % 64 != skew * size:
            self.indices.append(0xA5)
        at = INDEX_VA + len(self.indices)
        for value in values:
            self.indices += list(value.to_bytes(size, "little"))
        return at

    def draw(self, topology, count, **kw):
        d = {"topology": topology, "count": count, "instances": 1, "first": 0, "offset": 0,
             "first_instance": 0, "indexed": 0, "wide": 0, "index_va": 0, "restart": 0,
             "attrs": [0] * 16, "buffers": [NONE] * 16, "pso_strides": 0, "regs": 62,
             "check": 1, "divisor": 1, "provoking": 0, "dynamic": 0}
        d.update(kw)
        self.draws.append(d)

    def indexed(self, topology, values, wide, skew=0, first=0, **kw):
        filler = [self.rng.getrandbits(16) for _ in range(first)]
        va = self.index_buffer(filler + values, wide, skew)
        self.draw(topology, len(values), indexed=1, wide=int(wide), index_va=va, first=first, **kw)


def attr(fmt, binding=0, instance=0, offset=0):
    return fmt | (binding << 8) | (instance << 12) | (offset << 13)


def buffer(va, size, stride, from_pso=0):
    return {"va": va, "size": size, "stride": stride, "from_pso": from_pso}


def one(value, rest=0, at=0, n=16):
    out = [rest] * n
    out[at] = value
    return out


def directed(s):
    r16, r32 = 0xFFFF, 0xFFFFFFFF
    # Segment lengths around the warp boundary, both kinds of draw.
    for topology in range(6):
        for n in (0, 1, 2, 3, 4, 5, 30, 31, 32, 33, 34, 35, 61, 62, 63, 64, 65, 66, 95, 96, 97):
            s.draw(topology, n, first=n * 3, instances=2)
    # Restart: first, last, repeated, incomplete lists, at the warp boundary, with an offset.
    for topology in range(6):
        for wide, r in ((False, r16), (True, r32)):
            s.indexed(topology, [r, r, 0, 1, 2, 3, 4, r, 5, 6, r, r, 7, 8, 9, 10, r], wide,
                      restart=1, offset=100, instances=2)
            s.indexed(topology, list(range(31)) + [r] + list(range(40, 80)) + [r], wide,
                      restart=1, offset=0xFFFFFFF0, first=3)
            s.indexed(topology, list(range(32)) + [r], wide, restart=1)
            s.indexed(topology, [r], wide, restart=1, instances=3)
            s.indexed(topology, [0, 1, r, 2, 3, 4, 5], wide, restart=0, offset=0xFFFFFFFE)
    # The 16-bit restart value in a 32-bit buffer is an index.
    s.indexed(4, [1, 2, 3, 0xFFFF, 4, 5], True, restart=1)
    # Restart is on, and the draw is not indexed: the vertex numbers pass the restart values.
    s.draw(4, 6, first=0xFFFD, restart=1)
    s.draw(4, 6, first=0xFFFFFFFD, restart=1)
    # The sums that go round.
    s.draw(3, 6, first=0xFFFFFFFE, first_instance=0xFFFFFFFF, instances=3)
    # No instances.
    s.draw(3, 6, instances=0)
    # Every format, inside and outside of the buffer.
    for fmt, (_, size) in sorted(FORMATS.items()):
        s.draw(0, 40, first=1, attrs=one(attr(fmt)),
               buffers=one(buffer(0x100000 + fmt * 0x1000 + (fmt & 3), 37 * (size + 3) - 3, size + 3), NONE))
    # The last element ends at the end of the buffer, or one byte later.
    for size in (15, 16, 17, 31, 32, 33):
        s.draw(0, 3, attrs=one(attr(0x6C)), buffers=one(buffer(0x200001, size, 16), NONE))
    # An offset that is behind the buffer; a buffer of no bytes; the largest offset.
    s.draw(0, 3, attrs=one(attr(0x5A, offset=20)), buffers=one(buffer(0x200000, 16, 8), NONE))
    s.draw(0, 3, attrs=one(attr(0x5A)), buffers=one(buffer(0x200000, 0, 8), NONE))
    s.draw(0, 3, attrs=one(attr(0x5A, offset=0x7FFFF)), buffers=one(buffer(0x200000, 0x80018, 8), NONE))
    # Stride 0, the largest stride, and element offsets above 2^31 and 2^32.
    s.draw(0, 34, attrs=one(attr(0x6A)), buffers=one(buffer(0x200010, 16, 0), NONE))
    s.draw(0, 34, attrs=one(attr(0x6A)), buffers=one(buffer(0x200010, 34 * 4095, 4095), NONE))
    for first in (0x7FFFF, 0x80000, 0x80001, 0xFFFFE, 0xFFFFF, 0x100000, 0x100001, 0xFFFFFFFF):
        s.draw(0, 2, first=first, attrs=one(attr(0x6A)),
               buffers=one(buffer(0x300000, 0xFFFFFFFF, 4095), NONE))
        s.draw(0, 2, first=first, attrs=one(attr(0x52)),
               buffers=one(buffer(0x300000, 64, 4096 - 1), NONE))
    # Instances: numbers from first_instance on, and a stride of the pipeline.
    attrs = [attr(0x5A, 1, 1), attr(0x52, 0, 0, 4)] + [0] * 14
    s.draw(3, 9, instances=4, first_instance=5, attrs=attrs, pso_strides=0x0000180C,
           buffers=[buffer(0x400000, 4096, 0, 1), buffer(0x410004, 24 * 8, 0, 1)] + [NONE] * 14)
    # 15 attributes of 4 components: 60 registers; 16 of one component, with gaps in the slots.
    s.draw(3, 6, attrs=[attr(0x6A, k, k & 1, 4 * k) for k in range(15)] + [0],
           buffers=[buffer(0x500000 + 0x1000 * k, 2000, 100 + k) for k in range(16)])
    s.draw(3, 6, attrs=[attr(0x52, 15 - k, k & 1, k) for k in range(16)],
           buffers=[buffer(0x500000 + 0x1000 * k, 2000, 100 + k) for k in range(16)], regs=16)
    s.draw(2, 5, attrs=[0, attr(0x3C, 3), 0, 0, attr(0x06, 3, 0, 8), 0, attr(0x10, 3, 0, 13)] + [0] * 9,
           buffers=one(buffer(0x600000, 4000, 20), NONE, 3), regs=8)
    # The register count around the limit of the index registers.
    for regs in (1, 60, 61, 62, 63):
        s.draw(1, 4, attrs=one(attr(0x52)), buffers=one(buffer(0x600000, 4000, 20), NONE), regs=regs)
    # Large bindings: the byte count is a full 32-bit number.
    for size in (0x7FFFFFFF, 0x80000000, 0x90000000, 0xFFFFFFFF):
        for end in (-1, 0, 1):		# The last byte of element 2: before, at or behind the end.
            for stride in (1024, 4095):
                n = (size - 16) // stride
                s.draw(0, 3, first=n - 2, attrs=one(attr(0x6A)),
                       buffers=one(buffer(0x300003, n * stride + 16 + end, stride), NONE))
            s.draw(0, 3, first=(size >> 12) - 2, attrs=one(attr(0x6A)),
                   buffers=one(buffer(0x300003, size, 4095), NONE))
    # No range check: the limit has no meaning.
    s.draw(0, 5, first=0xFFFFE, attrs=one(attr(0x6A)), check=0,
           buffers=one(buffer(0x300000, 16, 4095), NONE))
    # The stride of a slot is replaced after its ATTR_DESC.
    s.draw(0, 5, attrs=[attr(0x5A), attr(0x52, 1)] + [0] * 14, dynamic=2,
           buffers=[buffer(0x700000, 4096, 24), buffer(0x710000, 4096, 4095)] + [NONE] * 14)
    # Divisors, and the last-vertex convention.
    attrs = [attr(0x5A, 0, 1), attr(0x52, 1, 0)] + [0] * 14
    for divisor in (0, 1, 2, 3, 255):
        s.draw(3, 3, instances=7, first_instance=5, attrs=attrs, divisor=divisor,
               buffers=[buffer(0x400000, 4096, 12), buffer(0x410000, 4096, 4)] + [NONE] * 14)
    for topology in range(6):
        s.draw(topology, 70, provoking=1, instances=2)
        s.indexed(topology, [0, 1, 2, 3, 4, 5, 0xFFFF, 7, 8, 9, 10], False, restart=1, provoking=1)
    # Memory errors: the bytes of the line count as 0, also in an element across two lines.
    s.draw(0, 64, attrs=one(attr(0x6A)), buffers=one(buffer(ERROR_VA + 4, 4096, 20), NONE))
    s.draw(3, 60, attrs=one(attr(0x44)), buffers=one(buffer(ERROR_VA + 0x1001, 4096, 7), NONE))
    # Addresses above 4 GiB, and a carry into the upper half.
    s.draw(0, 8, attrs=one(attr(0x5A)), buffers=one(buffer(0x5FFFFFFF0, 4000, 8), NONE))


def randomised(s, draws):
    rng = s.rng
    for _ in range(draws):
        attrs, regs = [0] * 16, 0
        for k in range(16):
            if rng.random() < 0.25:
                fmt = rng.choice(sorted(FORMATS))
                if regs + FORMATS[fmt][0] <= 60:
                    attrs[k] = attr(fmt, rng.randrange(16), int(rng.random() < 0.3),
                                    rng.randrange(1 << rng.randrange(1, 12)))
                    regs += FORMATS[fmt][0]
        buffers = []
        for b in range(16):
            pso = b < 4 and rng.random() < 0.4
            stride = 0 if pso else rng.choice((0, rng.randrange(64), rng.randrange(4096)))
            va = 0x1000000 + (b << 18) + rng.randrange(1 << 12) + (rng.randrange(16) << 32)
            buffers.append(buffer(va, rng.randrange(1 << rng.randrange(6, 18)), stride, int(pso)))
        kw = {"attrs": attrs, "buffers": buffers, "pso_strides": rng.getrandbits(32),
              "instances": rng.choice((1, 1, 2, 3)), "first_instance": rng.randrange(20),
              "regs": rng.choice((max(regs, 1), 62, 63)), "dynamic": rng.getrandbits(16)}
        topology, count = rng.randrange(6), rng.randrange(1, 80)
        if rng.random() < 0.3:
            s.draw(topology, count, first=rng.randrange(200), **kw)
        else:
            wide = rng.random() < 0.5
            p = rng.choice((0, 0.05, 0.3))
            values = [0xFFFFFFFF if wide and rng.random() < p else
                      0xFFFF if not wide and rng.random() < p else rng.randrange(300)
                      for _ in range(count)]
            s.indexed(topology, values, wide, rng.randrange(8), rng.randrange(40),
                      restart=int(rng.random() < 0.8), offset=rng.choice((0, 7, 0xFFFFFFFB)), **kw)


# ---------------------------------------------------------------------------
# The model

DSLX_HEAD = """
import common.amb;
import common.atg_config;
import vf.vf;
import vf.vf_attr;
import vf.vf_types;

fn memory_word(address: u64, draw: u32) -> u32 {
    if address >= INDEX_VA && address < INDEX_VA + (N_INDEX as u64) * u64:4 {
        INDICES[((address - INDEX_VA) >> u64:2) as u32]
    } else {
        let word = (address >> u64:2) as u32;
        ((word * u32:0x9e3779b1) ^ (word >> u32:7) ^ ((address >> u64:34) as u32)) + draw
    }
}

proc Memory {
    req_r: chan<amb::AmbReq> in;
    rsp_s: chan<amb::AmbRsp> out;
    draw_r: chan<u32> in;
    config(req_r: chan<amb::AmbReq> in, rsp_s: chan<amb::AmbRsp> out, draw_r: chan<u32> in) {
        (req_r, rsp_s, draw_r)
    }
    init { u32:0 }
    next(old: u32) {
        // Run sends the number before the draw. A draw may read nothing, so all the
        // numbers that wait are taken before a request is.
        let (tok, draw, more) = recv_non_blocking(join(), draw_r, old);
        let (tok, req, got) = recv_if_non_blocking(tok, req_r, !more, zero!<amb::AmbReq>());
        if got { trace_fmt!("REC L {:x}", req.line); } else { () };
        let base = amb::address_of_line(req.line);
        let error = base >= ERROR_VA && base < ERROR_VA + u64:0x100_0000 && base[6:8] == u2:3;
        let rdata = for (i, acc) in u32:0..atg_config::LINE_BYTES / u32:4 {
            bit_slice_update(acc, i * u32:32, memory_word(base + ((i * u32:4) as u64), draw))
        }(uN[atg_config::LINE_BITS]:0);
        let rsp = amb::AmbRsp { write: u1:0, tag: req.tag, rdata, error: error as u1 };
        send_if(tok, rsp_s, got, rsp);
        draw
    }
}

// Warp n gets block n mod 8.
proc Warps {
    ask_r: chan<()> in;
    grant_s: chan<vf_types::VfWarpGrant> out;
    config(ask_r: chan<()> in, grant_s: chan<vf_types::VfWarpGrant> out) { (ask_r, grant_s) }
    init { u3:0 }
    next(n: u3) {
        let (tok, _) = recv(join(), ask_r);
        send(tok, grant_s, vf_types::VfWarpGrant { pt_base: n ++ u5:0 });
        n + u3:1
    }
}

proc Writes {
    write_r: chan<vf_types::VfRegWrite> in;
    config(write_r: chan<vf_types::VfRegWrite> in) { (write_r,) }
    init { () }
    next(_: ()) {
        let (_, w) = recv(join(), write_r);
        trace_fmt!("REC W {:x} {:x} {:x} {:x} {:x} {:x} {:x}", w.lane, w.reg, w.count,
            w.data[0], w.data[1], w.data[2], w.data[3]);
    }
}

proc Launches {
    launch_r: chan<vf_types::VfWarpLaunch> in;
    config(launch_r: chan<vf_types::VfWarpLaunch> in) { (launch_r,) }
    init { () }
    next(_: ()) {
        let (_, g) = recv(join(), launch_r);
        trace_fmt!("REC G {:x}", g.mask);
    }
}

#[test_proc]
proc Run {
    terminator: chan<bool> out;
    draw_s: chan<vf_types::VfDraw> out;
    number_s: chan<u32> out;
    idle_r: chan<()> in;
    prim_r: chan<vf_types::VfPrimitive> in;

    config(terminator: chan<bool> out) {
        let (draw_s, draw_r) = chan<vf_types::VfDraw>("draw");
        let (_, abort_r) = chan<()>("abort");
        let (idle_s, idle_r) = chan<()>("idle");
        let (ask_s, ask_r) = chan<()>("ask");
        let (grant_s, grant_r) = chan<vf_types::VfWarpGrant>("grant");
        let (write_s, write_r) = chan<vf_types::VfRegWrite>("write");
        let (launch_s, launch_r) = chan<vf_types::VfWarpLaunch>("launch");
        let (prim_s, prim_r) = chan<vf_types::VfPrimitive>("prim");
        let (req_s, req_r) = chan<amb::AmbReq>("req");
        let (rsp_s, rsp_r) = chan<amb::AmbRsp>("rsp");
        spawn vf::Vf(
            draw_r, abort_r, idle_s, ask_s, grant_r, write_s, launch_s, prim_s, req_s, rsp_r);
        let (number_s, number_r) = chan<u32>("number");
        spawn Memory(req_r, rsp_s, number_r);
        spawn Warps(ask_r, grant_s);
        spawn Writes(write_r);
        spawn Launches(launch_r);
        (terminator, draw_s, number_s, idle_r, prim_r)
    }

    init { (u32:0, true) }

    // Takes the primitives first: the VF is idle only after it has sent them all.
    next(state: (u32, bool)) {
        let (i, start) = state;
        let tok = send_if(join(), number_s, start && i < N_DRAWS, FIRST_DRAW + i);
        let tok = send_if(tok, draw_s, start && i < N_DRAWS, draw_of(i));
        let (tok, p, got) = recv_non_blocking(tok, prim_r, zero!<vf_types::VfPrimitive>());
        if got {
            trace_fmt!("REC P {:x} {:x} {:x} {:x} {:x} {:x} {:x}", p.kind as u2, p.vertex[0],
                p.vertex[1], p.vertex[2], p.primitive_id, p.free, p.last);
        } else { () };
        let (tok, _, idle) = recv_if_non_blocking(tok, idle_r, !got, ());
        if idle { trace_fmt!("REC D {:x}", i); } else { () };
        let next_i = if idle { i + u32:1 } else { i };
        send_if(tok, terminator, idle && next_i == N_DRAWS, true);
        (next_i, idle)
    }
}
"""


def attribute_words(d):
    """Of each slot: address, ATTR_DESC, ATTR_DST and ATTR_LIMIT; None where it is off."""
    out, reg = [], 0
    for raw in d["attrs"]:
        fmt = raw & 0xFF
        if fmt == 0:
            out.append(None)
            continue
        comps = FORMATS[fmt][0]
        binding, instance, offset = raw >> 8 & 15, raw >> 12 & 1, raw >> 13
        b = d["buffers"][binding]
        stride = d["pso_strides"] >> 8 * binding & 0xFF if b["from_pso"] else b["stride"]
        out.append((b["va"] + offset,
                    stride | instance << 20 | d["check"] << 21 | instance * d["divisor"] << 24,
                    reg | (comps - 1) << 6 | fmt << 24, max(b["size"] - offset, 0)))
        reg += comps
    return out


def dslx_draw(d):
    attrs = ", ".join(
        "zero!<vf_types::AttrSlot>()" if a is None else
        "vf_attr::decode_attribute(u64:0x%x, u32:0x%x, u32:0x%x, u32:0x%x)" % a
        for a in attribute_words(d))
    return """vf_types::VfDraw {
        topology: vf_types::Topology::%s,
        index_format: vf_types::IndexFormat::%s,
        index_base: u64:0x%x, first: u32:0x%x, count: u32:%d, restart_enable: u1:%d,
        instance_count: u32:%d, first_instance: u32:0x%x, provoking_last: u1:%d,
        vertex_offset: u32:0x%x,
        attrs: vf_types::AttrSlot[16]:[%s],
        session: u4:0,
    }""" % (TOPOLOGY[d["topology"]],
            "NONE" if not d["indexed"] else "UINT32" if d["wide"] else "UINT16",
            d["index_va"], d["first"], d["count"], d["restart"], d["instances"],
            d["first_instance"], d["provoking"], d["offset"], attrs)


def run_model(draws, first, words, work, tag):
    """Runs draws through the model; returns the records of each draw."""
    xls = os.environ.get("XLS_DIR", os.path.expanduser("~/tools/xls"))
    path = os.path.join(work, "vf_model_%s.x" % tag)
    with open(path, "w") as f:
        f.write("const FIRST_DRAW = u32:%d;\n" % first)
        f.write("const N_DRAWS = u32:%d;\nconst INDEX_VA = u64:0x%x;\nconst ERROR_VA = u64:0x%x;\n" %
                (len(draws), INDEX_VA, ERROR_VA))
        f.write("const N_INDEX = u32:%d;\nconst INDICES = u32[%d]:[%s];\n" %
                (len(words), len(words), ", ".join("0x%x" % w for w in words)))
        head, run_proc = DSLX_HEAD.split("#[test_proc]")
        f.write(head)
        f.write("\nfn draw_of(i: u32) -> vf_types::VfDraw {\n    match i {\n")
        for i, d in enumerate(draws):
            f.write("    u32:%d => %s,\n" % (i, dslx_draw(d)))
        f.write("    _ => zero!<vf_types::VfDraw>(),\n    }\n}\n")
        f.write("\n#[test_proc]" + run_proc)
    run = subprocess.run(
        [os.path.join(xls, "interpreter_main"), "--dslx_stdlib_path=%s/xls/dslx/stdlib" % xls,
         "--dslx_path=%s/hls/atg3" % ROOT, "--compare=none", "--alsologtostderr",
         "--max_ticks=100000000", path],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, universal_newlines=True)
    if run.returncode != 0:
        sys.exit("the model failed:\n" + run.stdout[-4000:])
    masks, warps, results, lines = [], [{}], [], [set()]
    for match in re.finditer(r"\] REC (\w) ([0-9a-f _]*)", run.stdout):
        kind = match.group(1)
        v = [int(x, 16) for x in match.group(2).split()]
        if kind == "L":
            lines[-1].add(v[0])
        elif kind == "G":
            masks.append(v[0])
        elif kind == "W":
            # The records of a warp end with the numbers of lane 31.
            regs = warps[-1].setdefault(v[0], {})
            for c in range(v[2]):
                assert v[1] + c not in regs
                regs[v[1] + c] = v[3 + c]
            if v[:2] == [31, 60]:
                warps.append({})
        else:
            results.append((kind, v))
            if kind == "D":
                lines.append(set())
    assert warps.pop() == {} and len(warps) == len(masks)
    out, current, last = [], {"prims": [], "verts": {}}, 0
    # A block is held until each lane of the mask has been given back.
    held, at = 0, -1
    for record, v in results:
        if record == "D":
            assert v[0] == len(out) and last == (current["prims"] != [])
            current["lines"] = lines[len(out)]
            out.append(current)
            current, last = {"prims": [], "verts": {}}, 0
            continue
        kind, v0, v1, v2, number, free, is_last = v
        assert last == 0
        last = is_last
        while held == 0:
            at += 1
            held = masks[at]
        verts = []
        for v in (v0, v1, v2)[:kind + 1]:
            lane = v & 31
            assert v >> 5 == at % 8 and held >> lane & 1
            regs = dict(warps[at][lane])
            who = (regs.pop(60), regs.pop(61))
            assert current["verts"].setdefault(who, regs) == regs
            verts.append(who)
        for j, v in enumerate((v0, v1, v2)):
            if free >> j & 1:
                assert j <= kind and held >> (v & 31) & 1
                held &= ~(1 << (v & 31))
        assert len({w[1] for w in verts}) == 1
        numbers = [w[0] for w in verts] + [0] * (2 - kind)
        current["prims"].append([kind] + numbers + [verts[0][1], number])
    assert len(out) == len(draws) and held == 0 and not any(masks[at + 1:])
    return out


# ---------------------------------------------------------------------------
# The STATE words, as the CP firmware makes them from the same commands.

def state_writes(d):
    out = [(0x020, d["topology"]), (0x025, d["restart"]), (0x191, d["regs"]),
           (0x05D, d["provoking"])]
    for k, words in enumerate(attribute_words(d)):
        if words is None:
            out.append((0x1C0 + k, 0))
            continue
        va, desc, dst, limit = words
        out += [(0x1C0 + k, dst), (0x030 + 2 * k, va & 0xFFFFFFFF), (0x1A0 + k, va >> 32),
                (0x031 + 2 * k, desc), (0x1D0 + k, limit)]
        if d["dynamic"] >> k & 1:
            # Another stride, and then the right one in VERTEX_STRIDE_DYN.
            out[-2] = (0x031 + 2 * k, desc ^ 0x0A5)
            out.append((0x02E, 0x80000000 | k << 16 | desc & 0xFFF))
    if d["indexed"]:
        out += [(0x021, d["index_va"] & 0xFFFFFFFF), (0x02A, d["index_va"] >> 32),
                (0x022, 1 + d["wide"]), (0x028, d["offset"])]
    else:
        out.append((0x022, 0))
    out += [(0x024, d["count"]), (0x026, d["instances"]), (0x023, d["first"]),
            (0x027, d["first_instance"])]
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-o", default=os.path.join(ROOT, "sim/vec/vf_model.txt"))
    ap.add_argument("-w", default=os.path.join(ROOT, "build/sim"))
    ap.add_argument("-n", type=int, default=120)
    args = ap.parse_args()
    xls = os.environ.get("XLS_DIR", os.path.expanduser("~/tools/xls"))
    if not os.access(os.path.join(xls, "interpreter_main"), os.X_OK):
        print("SKIP atg_vf_model: no DSLX interpreter in %s" % xls)
        sys.exit(77)
    os.makedirs(args.w, exist_ok=True)
    s = Scene(1)
    directed(s)
    randomised(s, args.n)
    while len(s.indices) % 4:
        s.indices.append(0)
    words = [int.from_bytes(bytes(s.indices[i:i + 4]), "little") for i in range(0, len(s.indices), 4)]
    results = []
    for i in range(0, len(s.draws), 40):
        results += run_model(s.draws[i:i + 40], i, words, args.w, i // 40)
        print("atg_vf_model: %d of %d draws" % (len(results), len(s.draws)), flush=True)
    out = [len(words)] + words + [len(s.draws)]
    for d, r in zip(s.draws, results):
        writes = state_writes(d)
        out.append(len(writes))
        for w in writes:
            out += w
        out.append(len(r["prims"]))
        for p in r["prims"]:
            out += p
        out.append(len(r["verts"]))
        for (vertex, instance), regs in r["verts"].items():
            out += [vertex, instance, len(regs)]
            for reg, value in sorted(regs.items()):
                out += [reg, value]
        out.append(len(r["lines"]))
        out += sorted(r["lines"])
    with open(args.o, "w") as f:
        for i in range(0, len(out), 8):
            f.write(" ".join("%x" % v for v in out[i:i + 8]) + "\n")
    print("atg_vf_model: %d words, %d primitives in %s" %
          (len(out), sum(len(r["prims"]) for r in results), args.o))


main()
