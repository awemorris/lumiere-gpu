// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// Primitive assembly: which vertices make a primitive, and in which order
// (ghci-1.1.md section 8.2, "Primitive Assembly").
//
// The vertices of a run (from the start of an instance or a restart to the next
// one) have positions 0, 1, 2, ...  For a list topology a position counts inside
// one primitive only: after its last vertex the next vertex has position 0.
//
// The vertices of a run that a warp holds are in neighbouring lanes, except the
// centre of a fan.  So a primitive is named by the lane of its newest vertex,
// and every vertex completes at most one primitive.

import vf.vf_types;

type Topology = vf_types::Topology;
type PrimKind = vf_types::PrimKind;

// Vertices 0, 1, 2 of a primitive, by lane; 0 where there is no vertex.
pub struct LanePrimitive { valid: u1, lanes: u5[3] }

// Vertices of a primitive.
pub fn vertices_per_primitive(topology: Topology) -> u2 {
    match topology {
        Topology::POINT => u2:1,
        Topology::LINE | Topology::LINE_STRIP => u2:2,
        _ => u2:3,
    }
}

pub fn is_list(topology: Topology) -> bool {
    topology == Topology::POINT || topology == Topology::LINE || topology == Topology::TRIANGLE
}

pub fn prim_kind(topology: Topology) -> PrimKind {
    match vertices_per_primitive(topology) {
        u2:1 => PrimKind::POINT,
        u2:2 => PrimKind::LINE,
        _ => PrimKind::TRIANGLE,
    }
}

// The primitive that a vertex completes.
//
// position:   position of the vertex in its run
// lane:       lane of the vertex
// first_lane: lane of position 0 of the run; only a fan uses it
pub fn assemble(topology: Topology, position: u32, lane: u5, first_lane: u5) -> LanePrimitive {
    let n = vertices_per_primitive(topology);
    // Triangle i of a strip is completed by position i + 2, so both are odd.
    let odd = position[0:1] == u1:1;
    let lanes = match topology {
        Topology::POINT => u5[3]:[lane, 0, 0],
        Topology::LINE | Topology::LINE_STRIP => u5[3]:[lane - u5:1, lane, 0],
        Topology::TRIANGLE_STRIP =>
            if odd {
                u5[3]:[lane - u5:2, lane, lane - u5:1]
            } else {
                u5[3]:[lane - u5:2, lane - u5:1, lane]
            },
        Topology::TRIANGLE_FAN => u5[3]:[lane - u5:1, lane, first_lane],
        _ => u5[3]:[lane - u5:2, lane - u5:1, lane],
    };
    if position + u32:1 >= (n as u32) {
        LanePrimitive { valid: u1:1, lanes }
    } else {
        zero!<LanePrimitive>()
    }
}

// Last-vertex convention (atg3.md section 5.2, STATE 0x05D): turns a line or a
// triangle so that `newest`, the lane of the vertex that completed it, comes
// first.  The orientation stays.
pub fn rotate_to_last(kind: PrimKind, lanes: u5[3], newest: u5) -> u5[3] {
    match kind {
        PrimKind::POINT => lanes,
        PrimKind::LINE => u5[3]:[lanes[1], lanes[0], 0],
        _ =>
            if lanes[1] == newest {
                u5[3]:[lanes[1], lanes[2], lanes[0]]
            } else {
                u5[3]:[lanes[2], lanes[0], lanes[1]]
            },
    }
}

// How many of the newest vertices a strip still needs when it goes on in the
// next warp.  A fan needs its centre too, which is not counted here.
pub fn vertices_to_carry(topology: Topology) -> u2 {
    match topology {
        Topology::TRIANGLE_STRIP => u2:2,
        Topology::LINE_STRIP | Topology::TRIANGLE_FAN => u2:1,
        _ => u2:0,
    }
}

const NONE = zero!<LanePrimitive>();

fn made(a: u5, b: u5, c: u5) -> LanePrimitive {
    LanePrimitive { valid: u1:1, lanes: u5[3]:[a, b, c] }
}

#[test]
fn list_test() {
    assert_eq(assemble(Topology::POINT, u32:0, u5:31, u5:0), made(u5:31, u5:0, u5:0));
    assert_eq(assemble(Topology::LINE, u32:0, u5:4, u5:4), NONE);
    assert_eq(assemble(Topology::LINE, u32:1, u5:5, u5:4), made(u5:4, u5:5, u5:0));
    assert_eq(assemble(Topology::TRIANGLE, u32:1, u5:10, u5:9), NONE);
    assert_eq(assemble(Topology::TRIANGLE, u32:2, u5:11, u5:9), made(u5:9, u5:10, u5:11));
    assert_eq(prim_kind(Topology::POINT), PrimKind::POINT);
    assert_eq(prim_kind(Topology::LINE_STRIP), PrimKind::LINE);
    assert_eq(prim_kind(Topology::TRIANGLE_FAN), PrimKind::TRIANGLE);
}

#[test]
fn strip_test() {
    assert_eq(assemble(Topology::LINE_STRIP, u32:0, u5:0, u5:0), NONE);
    assert_eq(assemble(Topology::LINE_STRIP, u32:7, u5:7, u5:0), made(u5:6, u5:7, u5:0));
    assert_eq(assemble(Topology::TRIANGLE_STRIP, u32:1, u5:1, u5:0), NONE);
    // Triangle 0 is v0 v1 v2; triangle 1 is v1 v3 v2; triangle 2 is v2 v3 v4.
    assert_eq(assemble(Topology::TRIANGLE_STRIP, u32:2, u5:2, u5:0), made(u5:0, u5:1, u5:2));
    assert_eq(assemble(Topology::TRIANGLE_STRIP, u32:3, u5:3, u5:0), made(u5:1, u5:3, u5:2));
    assert_eq(assemble(Topology::TRIANGLE_STRIP, u32:4, u5:4, u5:0), made(u5:2, u5:3, u5:4));
}

#[test]
fn fan_test() {
    // Triangle i is v[i+1] v[i+2] v[0]; the centre is in lane 9.
    assert_eq(assemble(Topology::TRIANGLE_FAN, u32:1, u5:10, u5:9), NONE);
    assert_eq(assemble(Topology::TRIANGLE_FAN, u32:2, u5:11, u5:9), made(u5:10, u5:11, u5:9));
    assert_eq(assemble(Topology::TRIANGLE_FAN, u32:3, u5:12, u5:9), made(u5:11, u5:12, u5:9));
}

#[test]
fn rotate_to_last_test() {
    let newest = u5:9;
    assert_eq(rotate_to_last(PrimKind::POINT, u5[3]:[9, 0, 0], newest), u5[3]:[9, 0, 0]);
    assert_eq(rotate_to_last(PrimKind::LINE, u5[3]:[8, 9, 0], newest), u5[3]:[9, 8, 0]);
    // A list triangle or an even one of a strip, an odd one, and one of a fan
    // around lane 3.
    let t = PrimKind::TRIANGLE;
    assert_eq(rotate_to_last(t, u5[3]:[7, 8, 9], newest), u5[3]:[9, 7, 8]);
    assert_eq(rotate_to_last(t, u5[3]:[7, 9, 8], newest), u5[3]:[9, 8, 7]);
    assert_eq(rotate_to_last(t, u5[3]:[8, 9, 3], newest), u5[3]:[9, 3, 8]);
}
