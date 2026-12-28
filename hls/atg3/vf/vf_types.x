// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// Records of the vertex fetcher (VF).
//
// The VF turns one draw into vertex warps and a stream of primitives.  The
// records below are its interface: what it receives, what it sends, and what
// each field means.  The order of the records on the channels is described in
// vf.x.
//
// Sources: atg3.md section 5.2 (state, handover to SU and RX) and ghci-1.1.md
// section 8.2 (topologies).

import common.atg_config;

pub const NUM_ATTRS = u32:16;

// Register numbers under which the vertex and instance index are handed over
// (atg3.md section 5.2, "Handover to SU").
pub const REG_VERTEX_INDEX = u6:60;
pub const REG_INSTANCE_INDEX = u6:61;

type PtEntry = uN[atg_config::PT_ENTRY_W];

// STATE 0x020.  Adjacency topologies and PATCH_LIST do not reach the VF.
pub enum Topology : u3 {
    POINT = 0,
    LINE = 1,
    LINE_STRIP = 2,
    TRIANGLE = 3,
    TRIANGLE_STRIP = 4,
    TRIANGLE_FAN = 5,
}

// STATE 0x022.
pub enum IndexFormat : u2 {
    NONE = 0,  // Non-indexed.
    UINT16 = 1,
    UINT32 = 2,
}

// The STATE words of one attribute slot; vf_attr.x decodes them.
pub struct AttrSlot {
    enable: u1,  // ATTR_DST is not 0.
    base: u64,  // ATTR_BASE: address of element 0, attribute offset included.
    stride: u12,  // ATTR_DESC[11:0], or the dynamic stride of the slot.
    per_instance: u1,  // ATTR_DESC[20].
    divisor: u8,  // ATTR_DESC[31:24]; the firmware writes 1.
    first_reg: u6,  // ATTR_DST[5:0].
    components: u3,  // ATTR_DST[7:6] + 1.
    format: u8,  // ATTR_DST[31:24].
    check: u1,  // ATTR_DESC[21].
    limit: u32,  // ATTR_LIMIT: bytes from `base` to the end of the binding.
}

// One draw_kick with the state it runs under.
pub struct VfDraw {
    topology: Topology,
    index_format: IndexFormat,
    index_base: u64,  // INDEX_BASE_HI, INDEX_BASE.
    first: u32,  // First vertex or first index.
    count: u32,  // Vertices or indices of each instance.
    restart_enable: u1,
    instance_count: u32,
    first_instance: u32,
    // 0x05D PROVOKING[0]: the last vertex of a line or triangle becomes vertex 0.
    // The firmware writes 0.
    provoking_last: u1,
    vertex_offset: u32,  // Two's complement; indexed draws only.
    attrs: AttrSlot[NUM_ATTRS],
    // The bound session, copied to every memory request.  Not a STATE word.
    session: u4,
}

// vl_gnt: a warp slot, and the first entry (vl_ptbase) of a free block of 32
// post-transform entries.  Lane l of the warp owns entry pt_base + l.
pub struct VfWarpGrant { pt_base: PtEntry }

// Writes data[0..count-1] to registers reg..reg+count-1 of one lane of the warp
// that was granted last.  The VF fills one warp at a time.
pub struct VfRegWrite { lane: u5, reg: u6, count: u3, data: u32[4] }

// vl_go.  The vertex shader runs in the lanes of `mask`, which are exactly the
// lanes that belong to a primitive.  The entries of the other lanes, and with
// mask 0 the whole block, are free again at once.
pub struct VfWarpLaunch { mask: u32 }

// prim_vtx[25:24].
pub enum PrimKind : u2 {
    POINT = 0,
    LINE = 1,
    TRIANGLE = 2,
}

pub struct VfPrimitive {
    kind: PrimKind,
    // Post-transform entries of vertices 0, 1, 2 of ghci-1.1.md section 8.2,
    // rotated when provoking_last is set;
    // 0 for the vertices that a point or a line does not have.  All of them are
    // in the block of one warp.
    vertex: PtEntry[3],
    // Index of the primitive in its instance.
    primitive_id: u32,
    // free[j]: no later primitive uses vertex[j].
    free: u3,
    // The last primitive of a draw that has at least one.
    last: u1,
}

// prim_vtx = {kind, e2, e1, e0}.
pub fn pack_prim_vtx(p: VfPrimitive) -> u26 {
    (p.kind as u2) ++ p.vertex[2] ++ p.vertex[1] ++ p.vertex[0]
}

#[test]
fn pack_prim_vtx_test() {
    let triangle = VfPrimitive {
        kind: PrimKind::TRIANGLE, vertex: PtEntry[3]:[0x21, 0x22, 0x23], ..zero!<VfPrimitive>()
    };
    assert_eq(pack_prim_vtx(triangle), u26:0x223_2221);
    let line = VfPrimitive { kind: PrimKind::LINE, vertex: PtEntry[3]:[0x21, 0x22, 0], ..triangle };
    assert_eq(pack_prim_vtx(line), u26:0x100_2221);
}

#[test]
fn encoding_test() {
    // The values of STATE 0x020 and 0x022.
    assert_eq(Topology::POINT as u3, u3:0);
    assert_eq(Topology::TRIANGLE_FAN as u3, u3:5);
    assert_eq(IndexFormat::UINT16 as u2, u2:1);
    assert_eq(IndexFormat::UINT32 as u2, u2:2);
}
