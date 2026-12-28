// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// Packing of vertices into warps (atg3.md section 5.2, "Warp Assembly").
//
// The walk goes through the instances in order, and through the index positions
// of each instance in order.  Every position that is not a restart becomes one
// lane; the same index at two positions is shaded twice.  A warp may hold
// vertices of several runs and of several instances.
//
// A primitive always lies in one warp:
//  - a list closes the warp when the next primitive does not fit;
//  - a strip or fan uses every lane, and when it goes on past lane 31, the
//    vertices that it still needs are shaded again in the first lanes of the
//    next warp ("carried").  A run with fewer vertices than that carries what it
//    has.  Nothing is carried when the run turns out to have no further vertex.
//
// The primitives are found while the lanes are filled, because the launch needs
// the lanes that primitives use, and a primitive needs to know which of its
// vertices no later primitive uses.

import common.atg_config;
import vf.vf_assembly;
import vf.vf_types;

type Topology = vf_types::Topology;
type LanePrimitive = vf_assembly::LanePrimitive;

const LANES = atg_config::WARP_LANES as u6;

// The vertices and primitives of one warp.
pub struct Batch {
    count: u6,  // Lanes with a vertex, 0..32, from lane 0 up.
    vertex_index: u32[32],
    instance_index: u32[32],
    // Element l is the primitive that the vertex of lane l completes.
    primitives: LanePrimitive[32],
    mask: u32,  // Lanes that belong to a primitive.
    // For a lane in the mask: the lane that completes the last primitive that
    // uses it.
    last_user: u5[32],
    // Bit l: lane l is the first vertex of an instance, so the primitive number
    // starts again at 0.
    instance_start: u32,
}

// What the walk remembers from one position to the next.
pub struct Walk {
    position: u32,  // Next index position in the instance.
    instance: u32,  // Current instance, from 0.
    finished: u1,  // Every position of every instance has been taken.
    new_instance: u1,  // No vertex of the current instance has been placed.
    run_position: u32,  // Position in the run (or list primitive) of the next vertex.
    first_lane: u5,  // Lane of the run's first vertex.
    carry_count: u2,
    carry_vertex: u32[2],
    carry_instance: u32,
}

// Result of offering one position to the packer.
pub struct PackResult {
    walk: Walk,
    batch: Batch,
    close: u1,  // The batch is complete.
    taken: u1,  // 0: the position did not fit and must be offered again.
}

pub fn start_walk(count: u32, instance_count: u32) -> Walk {
    Walk {
        finished: count == u32:0 || instance_count == u32:0,
        new_instance: u1:1,
        ..zero!<Walk>()
    }
}

fn add_vertex(batch: Batch, vertex_index: u32, instance_index: u32) -> Batch {
    let lane = batch.count as u5;
    Batch {
        count: batch.count + u6:1,
        vertex_index: update(batch.vertex_index, lane, vertex_index),
        instance_index: update(batch.instance_index, lane, instance_index),
        ..batch
    }
}

fn add_primitive(batch: Batch, lane: u5, primitive: LanePrimitive, vertices: u2) -> Batch {
    let (mask, last_user) = for (i, (mask, last_user)) in u32:0..u32:3 {
        if primitive.valid == u1:1 && i < (vertices as u32) {
            let used = primitive.lanes[i];
            (mask | (u32:1 << used), update(last_user, used, lane))
        } else {
            (mask, last_user)
        }
    }((batch.mask, batch.last_user));
    Batch { primitives: update(batch.primitives, lane, primitive), mask, last_user, ..batch }
}

// Which vertices of the primitive that `lane` completes are free after it, in the
// order of `lanes`.
pub fn free_marks(topology: Topology, batch: Batch, lanes: u5[3], lane: u5) -> u3 {
    let vertices = vf_assembly::vertices_per_primitive(topology) as u32;
    for (i, free) in u32:0..u32:3 {
        if i < vertices && batch.last_user[lanes[i]] == lane { free | (u3:1 << i) } else { free }
    }(u3:0)
}

// Puts the carried vertices, if there are any, into the first lanes of the batch,
// which is empty then.
fn place_carried(walk: Walk, batch: Batch) -> (Walk, Batch) {
    let batch = for (i, b) in u32:0..u32:2 {
        if i < (walk.carry_count as u32) {
            add_vertex(b, walk.carry_vertex[i], walk.carry_instance)
        } else {
            b
        }
    }(batch);
    let first_lane = if walk.carry_count == u2:0 { walk.first_lane } else { u5:0 };
    (Walk { carry_count: u2:0, first_lane, ..walk }, batch)
}

// Remembers what the next warp needs of a run that a full warp cuts.
fn save_carried(topology: Topology, walk: Walk, batch: Batch) -> Walk {
    let newest = batch.vertex_index[31];
    // With one vertex so far, that is all there is, and it is a fan's centre.
    let one = walk.run_position == u32:1 || topology == Topology::LINE_STRIP;
    let before = if topology == Topology::TRIANGLE_FAN {
        batch.vertex_index[walk.first_lane]
    } else {
        batch.vertex_index[30]
    };
    Walk {
        carry_count: if one { u2:1 } else { u2:2 },
        carry_vertex: if one { u32[2]:[newest, 0] } else { u32[2]:[before, newest] },
        carry_instance: batch.instance_index[31],
        ..walk
    }
}

// Offers the vertex or restart at walk.position to the batch, which is not
// complete.
pub fn pack_position
    (topology: Topology, count: u32, instance_count: u32, walk: Walk, batch: Batch, restart: u1,
     vertex_index: u32, instance_index: u32) -> PackResult {
    let vertices = vf_assembly::vertices_per_primitive(topology);
    let list = vf_assembly::is_list(topology);
    let fits =
        !list || walk.run_position != u32:0 || batch.count + (vertices as u6) <= LANES;
    if restart == u1:0 && !fits {
        PackResult { walk, batch, close: u1:1, taken: u1:0 }
    } else {
        let (walk, batch) = if restart == u1:1 {
            (walk, batch)
        } else {
            let (walk, batch) = place_carried(walk, batch);
            let lane = batch.count as u5;
            let position = walk.run_position;
            let first_lane = if position == u32:0 { lane } else { walk.first_lane };
            let batch = add_primitive(
                add_vertex(batch, vertex_index, instance_index), lane,
                vf_assembly::assemble(topology, position, lane, first_lane), vertices);
            let start = (walk.new_instance as u32) << lane;
            let whole = list && position + u32:1 == (vertices as u32);
            (
                Walk {
                    run_position: if whole { u32:0 } else { position + u32:1 },
                    first_lane,
                    new_instance: u1:0,
                    ..walk
                }, Batch { instance_start: batch.instance_start | start, ..batch },
            )
        };
        let end_of_instance = walk.position + u32:1 == count;
        let walk = if restart == u1:1 || end_of_instance {
            Walk { run_position: u32:0, carry_count: u2:0, ..walk }
        } else {
            walk
        };
        let walk = if end_of_instance {
            let last = walk.instance + u32:1 == instance_count;
            Walk {
                position: u32:0,
                instance: if last { walk.instance } else { walk.instance + u32:1 },
                finished: last,
                new_instance: u1:1,
                ..walk
            }
        } else {
            Walk { position: walk.position + u32:1, ..walk }
        };
        let full = batch.count == LANES;
        let walk = if full && walk.run_position != u32:0 {
            save_carried(topology, walk, batch)
        } else {
            walk
        };
        PackResult { walk, batch, close: full || walk.finished, taken: u1:1 }
    }
}

// Packs up to N positions of a non-indexed draw into one batch.  Position
// restart_at of every instance is a restart.  For the tests.
fn pack_some<N: u32>
    (topology: Topology, count: u32, instances: u32, restart_at: u32, walk: Walk)
    -> (Walk, Batch) {
    let (walk, batch, _) = for (_, (walk, batch, closed)) in u32:0..N {
        if closed == u1:1 || walk.finished == u1:1 {
            (walk, batch, u1:1)
        } else {
            let r = pack_position(
                topology, count, instances, walk, batch, walk.position == restart_at,
                walk.position, walk.instance);
            (r.walk, r.batch, r.close)
        }
    }((walk, zero!<Batch>(), u1:0));
    (walk, batch)
}

fn marks(topology: Topology, batch: Batch, lane: u5) -> u3 {
    free_marks(topology, batch, batch.primitives[lane].lanes, lane)
}

const NO_RESTART = u32:0xffff_ffff;

#[test]
fn list_closes_early_test() {
    // 33 vertices of a triangle list: 30 fit whole triangles, 3 go on.
    let t = Topology::TRIANGLE;
    let (walk, a) = pack_some<u32:40>(t, u32:33, u32:1, NO_RESTART, start_walk(u32:33, u32:1));
    assert_eq((a.count, a.mask, a.vertex_index[29]), (u6:30, u32:0x3fff_ffff, u32:29));
    assert_eq((walk.position, walk.finished, walk.carry_count), (u32:30, u1:0, u2:0));
    let (walk, b) = pack_some<u32:40>(t, u32:33, u32:1, NO_RESTART, walk);
    assert_eq((b.count, b.vertex_index[0], b.vertex_index[2]), (u6:3, u32:30, u32:32));
    assert_eq(walk.finished, u1:1);
    // Points fill the warp.
    let (_, p) = pack_some<u32:40>(
        Topology::POINT, u32:40, u32:1, NO_RESTART, start_walk(u32:40, u32:1));
    assert_eq((p.count, p.mask), (u6:32, u32:0xffff_ffff));
}

#[test]
fn mask_and_free_test() {
    // 6 vertices are two triangles, each with all three marks.
    let t = Topology::TRIANGLE;
    let (_, b) = pack_some<u32:8>(t, u32:6, u32:1, NO_RESTART, start_walk(u32:6, u32:1));
    assert_eq(b.mask, u32:0b111111);
    assert_eq((marks(t, b, u5:2), marks(t, b, u5:5)), (u3:0b111, u3:0b111));
    // 5 vertices use lanes 0..2 only, 2 vertices none.
    let (_, b) = pack_some<u32:8>(t, u32:5, u32:1, NO_RESTART, start_walk(u32:5, u32:1));
    assert_eq((b.count, b.mask), (u6:5, u32:0b111));
    let (_, b) = pack_some<u32:8>(t, u32:2, u32:1, NO_RESTART, start_walk(u32:2, u32:1));
    assert_eq((b.count, b.mask), (u6:2, u32:0));
    // A strip of 5: 0 1 2, then 1 3 2, then 2 3 4.  Lane 0 is free after the
    // first, 1 after the second, the rest after the third.
    let t = Topology::TRIANGLE_STRIP;
    let (_, b) = pack_some<u32:8>(t, u32:5, u32:1, NO_RESTART, start_walk(u32:5, u32:1));
    assert_eq(
        (marks(t, b, u5:2), marks(t, b, u5:3), marks(t, b, u5:4)),
        (u3:0b001, u3:0b001, u3:0b111));
    // A fan of 4: 1 2 0, then 2 3 0.  The centre is free after the last.
    let t = Topology::TRIANGLE_FAN;
    let (_, b) = pack_some<u32:8>(t, u32:4, u32:1, NO_RESTART, start_walk(u32:4, u32:1));
    assert_eq((marks(t, b, u5:2), marks(t, b, u5:3)), (u3:0b001, u3:0b111));
    // Line strips and points have no mark for the vertices they do not have.
    let t = Topology::LINE_STRIP;
    let (_, b) = pack_some<u32:8>(t, u32:3, u32:1, NO_RESTART, start_walk(u32:3, u32:1));
    assert_eq((marks(t, b, u5:1), marks(t, b, u5:2)), (u3:0b001, u3:0b011));
    let t = Topology::POINT;
    let (_, b) = pack_some<u32:8>(t, u32:1, u32:1, NO_RESTART, start_walk(u32:1, u32:1));
    assert_eq(marks(t, b, u5:0), u3:0b001);
}

#[test]
fn strip_carry_test() {
    // A triangle strip of 33 vertices: v30 and v31 are shaded again before v32.
    let t = Topology::TRIANGLE_STRIP;
    let (walk, a) = pack_some<u32:40>(t, u32:33, u32:1, NO_RESTART, start_walk(u32:33, u32:1));
    assert_eq((a.count, a.mask), (u6:32, u32:0xffff_ffff));
    let (walk, b) = pack_some<u32:40>(t, u32:33, u32:1, NO_RESTART, walk);
    assert_eq((b.count, b.mask, b.instance_start), (u6:3, u32:0b111, u32:0));
    assert_eq((b.vertex_index[0], b.vertex_index[1], b.vertex_index[2]), (u32:30, u32:31, u32:32));
    assert_eq(walk.finished, u1:1);
    // With exactly 32 vertices there is no second warp.
    let (walk, _) = pack_some<u32:40>(t, u32:32, u32:1, NO_RESTART, start_walk(u32:32, u32:1));
    assert_eq(walk.finished, u1:1);
    // A line strip carries one vertex.
    let t = Topology::LINE_STRIP;
    let (walk, _) = pack_some<u32:40>(t, u32:33, u32:1, NO_RESTART, start_walk(u32:33, u32:1));
    let (_, b) = pack_some<u32:40>(t, u32:33, u32:1, NO_RESTART, walk);
    assert_eq((b.count, b.vertex_index[0], b.vertex_index[1]), (u6:2, u32:31, u32:32));
}

#[test]
fn fan_carry_test() {
    // The centre is vertex 4, after a restart at position 3.
    let t = Topology::TRIANGLE_FAN;
    let (walk, a) = pack_some<u32:40>(t, u32:40, u32:1, u32:3, start_walk(u32:40, u32:1));
    assert_eq((a.count, a.vertex_index[3]), (u6:32, u32:4));
    let (_, b) = pack_some<u32:40>(t, u32:40, u32:1, u32:3, walk);
    assert_eq((b.vertex_index[0], b.vertex_index[1], b.vertex_index[2]), (u32:4, u32:32, u32:33));
    assert_eq(b.primitives[2].lanes, u5[3]:[1, 2, 0]);
}

#[test]
fn run_starts_in_the_last_lanes_test() {
    // Restart at 31: v32 is alone in lane 31, belongs to no primitive there, and
    // is shaded again.
    let t = Topology::TRIANGLE_STRIP;
    let (walk, a) = pack_some<u32:40>(t, u32:40, u32:1, u32:31, start_walk(u32:40, u32:1));
    assert_eq((a.count, a.mask, a.vertex_index[31]), (u6:32, u32:0x7fff_ffff, u32:32));
    let (_, b) = pack_some<u32:40>(t, u32:40, u32:1, u32:31, walk);
    assert_eq((b.count, b.vertex_index[0], b.vertex_index[1]), (u6:8, u32:32, u32:33));
    assert_eq(b.primitives[2], LanePrimitive { valid: u1:1, lanes: u5[3]:[0, 1, 2] });
    // The same for a fan: the only vertex is the centre.
    let t = Topology::TRIANGLE_FAN;
    let (walk, _) = pack_some<u32:40>(t, u32:40, u32:1, u32:31, start_walk(u32:40, u32:1));
    let (_, b) = pack_some<u32:40>(t, u32:40, u32:1, u32:31, walk);
    assert_eq(b.primitives[2], LanePrimitive { valid: u1:1, lanes: u5[3]:[1, 2, 0] });
    assert_eq((b.vertex_index[0], b.vertex_index[1]), (u32:32, u32:33));
}

#[test]
fn carry_dropped_at_restart_test() {
    // The strip ends exactly at the end of the warp: nothing is shaded again.
    let t = Topology::TRIANGLE_STRIP;
    let (walk, _) = pack_some<u32:40>(t, u32:40, u32:1, u32:32, start_walk(u32:40, u32:1));
    assert_eq(walk.carry_count, u2:2);
    let (_, b) = pack_some<u32:40>(t, u32:40, u32:1, u32:32, walk);
    assert_eq((b.count, b.vertex_index[0]), (u6:7, u32:33));
}

#[test]
fn instances_share_a_warp_test() {
    let (walk, a) = pack_some<u32:40>(
        Topology::TRIANGLE, u32:3, u32:4, NO_RESTART, start_walk(u32:3, u32:4));
    assert_eq((a.count, walk.finished), (u6:12, u1:1));
    assert_eq(a.instance_start, u32:0b001_001_001_001);
    assert_eq((a.instance_index[2], a.instance_index[3], a.instance_index[11]), (u32:0, u32:1, u32:3));
}

#[test]
fn empty_test() {
    assert_eq(start_walk(u32:0, u32:5).finished, u1:1);
    assert_eq(start_walk(u32:5, u32:0).finished, u1:1);
    assert_eq(start_walk(u32:1, u32:1).finished, u1:0);
    // Only a restart.
    let (walk, a) =
        pack_some<u32:2>(Topology::LINE_STRIP, u32:1, u32:1, u32:0, start_walk(u32:1, u32:1));
    assert_eq((a.count, a.mask, walk.finished), (u6:0, u32:0, u1:1));
}
