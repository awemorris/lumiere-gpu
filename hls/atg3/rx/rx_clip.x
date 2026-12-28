// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// Trivial accept, clipping and the window transform.
//
// Sources: atg3.md section 5.3 ("Trivial Accept", "Clip Planes", "Cutting a Polygon",
// "Window Transform"); ghci-1.1.md section 12.13 ("Clipping").
//
// Infinities and NaNs in a position go through the same arithmetic; ghci-1.1.md section
// 12.10.3 leaves the picture undefined.

import rx.rx_coverage;
import rx.rx_fp;
import rx.rx_state;

type F32 = rx_fp::F32;
type GridPoint = rx_coverage::GridPoint;
type Viewport = rx_state::Viewport;

// A position in clip space, and the weights of the original vertices 0 and 1 in it.
pub struct ClipVertex { x: F32, y: F32, z: F32, w: F32, b0: F32, b1: F32 }

// Three corners and one more for each plane.
pub const MAX_CORNERS = u32:10;
const NUM_PLANES = u32:7;

// Corners 0..count-1; `count` is 0 when nothing is left, and 2 for a line.
pub struct Polygon { count: u4, corner: ClipVertex[MAX_CORNERS] }

pub const NO_POLYGON = zero!<Polygon>();

// The vertex `k` of a primitive.
pub fn clip_vertex(position: u32[4], k: u2) -> ClipVertex {
    ClipVertex {
        x: rx_fp::from_bits(position[0]),
        y: rx_fp::from_bits(position[1]),
        z: rx_fp::from_bits(position[2]),
        w: rx_fp::from_bits(position[3]),
        b0: if k == u2:0 { rx_fp::ONE } else { rx_fp::ZERO },
        b1: if k == u2:1 { rx_fp::ONE } else { rx_fp::ZERO },
    }
}

// 2^-16, 2048, 6144 and 16383.
const MIN_W = F32 { sign: u1:0, bexp: u8:111, fraction: u23:0 };
const MAX_SCALE = F32 { sign: u1:0, bexp: u8:138, fraction: u23:0 };
const MAX_OFFSET = F32 { sign: u1:0, bexp: u8:139, fraction: u23:0x40_0000 };
const GUARD = F32 { sign: u1:0, bexp: u8:140, fraction: u23:0x7f_fc00 };
const FOUR = F32 { sign: u1:0, bexp: u8:129, fraction: u23:0 };

fn depth_inside(v: ClipVertex) -> bool {
    rx_fp::less_equal(rx_fp::ZERO, v.z) && rx_fp::less_equal(v.z, v.w)
}

// The tests of a vertex against w and, without depth clamp, z: all that a point is
// tested against.
pub fn vertex_accepted(v: ClipVertex, depth_clamp: bool) -> bool {
    rx_fp::less_equal(MIN_W, v.w) && (depth_clamp || depth_inside(v))
}

fn guard_accepted(v: ClipVertex) -> bool {
    let limit = rx_fp::mul(v.w, FOUR);
    rx_fp::less_equal(rx_fp::abs(v.x), limit) && rx_fp::less_equal(rx_fp::abs(v.y), limit)
}

fn within(v: u32, limit: F32) -> bool { rx_fp::less_equal(rx_fp::abs(rx_fp::from_bits(v)), limit) }

fn viewport_accepted(p: Viewport) -> bool {
    within(p.x_scale, MAX_SCALE) && within(p.y_scale, MAX_SCALE) && within(p.x_offset, MAX_OFFSET) &&
    within(p.y_offset, MAX_OFFSET)
}

// (16383 * w) - ((offset * w) + (scale * x)), or the sum.
fn guard_distance(x: F32, w: F32, scale: u32, offset: u32, high: bool) -> F32 {
    let limit = rx_fp::mul(GUARD, w);
    let position =
        rx_fp::add(rx_fp::mul(rx_fp::from_bits(offset), w), rx_fp::mul(rx_fp::from_bits(scale), x));
    if high { rx_fp::sub(limit, position) } else { rx_fp::add(limit, position) }
}

// Not negative on the inner side; 0 on the plane, which is inside.
fn plane_distance(plane: u3, p: Viewport, v: ClipVertex) -> F32 {
    match plane {
        u3:0 => rx_fp::sub(v.w, MIN_W),
        u3:1 => v.z,
        u3:2 => rx_fp::sub(v.w, v.z),
        u3:3 => guard_distance(v.x, v.w, p.x_scale, p.x_offset, true),
        u3:4 => guard_distance(v.x, v.w, p.x_scale, p.x_offset, false),
        u3:5 => guard_distance(v.y, v.w, p.y_scale, p.y_offset, true),
        _ => guard_distance(v.y, v.w, p.y_scale, p.y_offset, false),
    }
}

fn is_inside(distance: F32) -> bool { rx_fp::less_equal(rx_fp::ZERO, distance) }

// a + (b - a) * t
fn mix(a: F32, b: F32, t: F32) -> F32 { rx_fp::add(a, rx_fp::mul(rx_fp::sub(b, a), t)) }

// The new vertex between a, which is inside, and b, which is not.
pub fn cut(a: ClipVertex, b: ClipVertex, da: F32, db: F32) -> ClipVertex {
    let t = rx_fp::div(da, rx_fp::sub(da, db));
    ClipVertex {
        x: mix(a.x, b.x, t),
        y: mix(a.y, b.y, t),
        z: mix(a.z, b.z, t),
        w: mix(a.w, b.w, t),
        b0: mix(a.b0, b.b0, t),
        b1: mix(a.b1, b.b1, t),
    }
}

// More corners than MAX_CORNERS could only come from a polygon that the rounding made
// concave; they are lost.
fn append(o: Polygon, v: ClipVertex) -> Polygon {
    if o.count == MAX_CORNERS as u4 {
        o
    } else {
        Polygon { count: o.count + u4:1, corner: update(o.corner, o.count, v) }
    }
}

// One edge of the walk: the first vertex if it is inside, then the new vertex if exactly
// one end is.
fn walk_edge(acc: Polygon, a: ClipVertex, b: ClipVertex, da: F32, db: F32) -> Polygon {
    let (a_in, b_in) = (is_inside(da), is_inside(db));
    let acc = if a_in { append(acc, a) } else { acc };
    if a_in == b_in {
        acc
    } else if a_in {
        append(acc, cut(a, b, da, db))
    } else {
        append(acc, cut(b, a, db, da))
    }
}

fn cut_polygon(o: Polygon, plane: u3, port: Viewport) -> Polygon {
    let distance = for (i, acc) in u32:0..MAX_CORNERS {
        if i < (o.count as u32) {
            update(acc, i, plane_distance(plane, port, o.corner[i]))
        } else {
            acc
        }
    }(zero!<F32[MAX_CORNERS]>());
    let inside = for (i, acc) in u32:0..MAX_CORNERS {
        bit_slice_update(acc, i, i < (o.count as u32) && is_inside(distance[i]))
    }(uN[MAX_CORNERS]:0);
    let count = o.count as u32;
    if inside == uN[MAX_CORNERS]:0 {
        NO_POLYGON
    } else if inside == ((uN[MAX_CORNERS]:1 << count) - uN[MAX_CORNERS]:1) {
        o
    } else if count == u32:2 {
        // A line is one edge and keeps its direction.
        let acc = walk_edge(NO_POLYGON, o.corner[0], o.corner[1], distance[0], distance[1]);
        if inside[1:2] { append(acc, o.corner[1]) } else { acc }
    } else {
        // The lowest corner that is inside while the one before it is outside.
        let before = (inside << u32:1) | ((inside >> (count - u32:1)) & uN[MAX_CORNERS]:1);
        let start = ctz(inside & !before) as u32;
        for (i, acc) in u32:0..MAX_CORNERS {
            if i < count {
                let k = start + i;
                let k = if k >= count { k - count } else { k };
                let next = if k + u32:1 == count { u32:0 } else { k + u32:1 };
                walk_edge(acc, o.corner[k], o.corner[next], distance[k], distance[next])
            } else {
                acc
            }
        }(NO_POLYGON)
    }
}

// Clips a line (`count` 2) or a triangle (3).
pub fn clip
    (count: u2, v: ClipVertex[3], port: Viewport, depth_clamp: bool, clip_poly: bool) -> Polygon {
    // Which tests every vertex passes; without depth clamp also 0 <= z and z <= w.
    let (w_ok, near_ok, far_ok, xy_ok) = for (i, (w_ok, near_ok, far_ok, xy_ok)) in u32:0..u32:3 {
        if i < (count as u32) {
            (
                w_ok && rx_fp::less_equal(MIN_W, v[i].w),
                near_ok && (depth_clamp || rx_fp::less_equal(rx_fp::ZERO, v[i].z)),
                far_ok && (depth_clamp || rx_fp::less_equal(v[i].z, v[i].w)),
                xy_ok && guard_accepted(v[i]),
            )
        } else {
            (w_ok, near_ok, far_ok, xy_ok)
        }
    }((true, true, true, viewport_accepted(port)));
    let whole = Polygon {
        count: count as u4,
        corner: ClipVertex[MAX_CORNERS]:[v[0], v[1], v[2], zero!<ClipVertex>(), ...],
    };
    if w_ok && near_ok && far_ok && xy_ok {
        whole
    } else if !clip_poly {
        NO_POLYGON
    } else {
        // The w plane is always used and the depth planes unless depth is clamped; the guard
        // planes when x, y or w is outside the guard band.
        let guard = !xy_ok || !w_ok;
        let used = [true, !depth_clamp, !depth_clamp, guard, guard, guard, guard];
        for (plane, acc) in u32:0..NUM_PLANES {
            if used[plane] && acc.count != u4:0 { cut_polygon(acc, plane as u3, port) } else { acc }
        }(whole)
    }
}

// A vertex in window space.  z, 1/w, b0/w and b1/w belong to the position before the
// rounding.
pub struct WindowVertex { position: GridPoint, z: F32, rw: F32, b0: F32, b1: F32 }

// ((c * iw) * scale) + offset
fn to_window_axis(c: F32, iw: F32, scale: u32, offset: u32) -> F32 {
    rx_fp::add(rx_fp::mul(rx_fp::mul(c, iw), rx_fp::from_bits(scale)), rx_fp::from_bits(offset))
}

pub fn to_window(v: ClipVertex, p: Viewport) -> WindowVertex {
    let iw = rx_fp::recip(v.w);
    WindowVertex {
        position: GridPoint {
            x: rx_fp::to_subpixel(to_window_axis(v.x, iw, p.x_scale, p.x_offset)),
            y: rx_fp::to_subpixel(to_window_axis(v.y, iw, p.y_scale, p.y_offset)),
        },
        z: to_window_axis(v.z, iw, p.z_scale, p.z_offset),
        rw: iw,
        b0: rx_fp::mul(v.b0, iw),
        b1: rx_fp::mul(v.b1, iw),
    }
}

const F0 = u32:0;
const F1 = u32:0x3f80_0000;
const F2 = u32:0x4000_0000;
const F4 = u32:0x4080_0000;
const F8 = u32:0x4100_0000;
const HALF = u32:0x3f00_0000;
const QUARTER = u32:0x3e80_0000;
const MINUS = u32:0x8000_0000;

// 8 x 8 pixels, depth 0 to 1.
const PORT = Viewport {
    x_scale: F4,
    y_scale: F4,
    x_offset: F4,
    y_offset: F4,
    z_scale: F1,
    z_offset: F0,
};

fn clip_test_triangle
    (a: u32[4], b: u32[4], c: u32[4], port: Viewport, clamp: bool, poly: bool) -> Polygon {
    let v = ClipVertex[3]:[clip_vertex(a, u2:0), clip_vertex(b, u2:1), clip_vertex(c, u2:2)];
    clip(u2:3, v, port, clamp, poly)
}

fn same(v: ClipVertex, expect: u32[6]) {
    let fields = F32[6]:[v.x, v.y, v.z, v.w, v.b0, v.b1];
    assert_eq(map(fields, rx_fp::bits_of), expect);
}

#[test]
fn accept_test() {
    let a = u32[4]:[F0, F0, F0, F1];
    let b = u32[4]:[F4, MINUS | F4, F1, F1];
    // Every test at its limit.
    let limit = Viewport {
        x_scale: u32:0x4500_0000,
        y_scale: u32:0xc500_0000,
        x_offset: u32:0x45c0_0000,
        y_offset: u32:0xc5c0_0000,
        ..PORT
    };
    let small = u32[4]:[F0, F0, F0, u32:0x3780_0000];
    let p = clip_test_triangle(a, b, small, limit, false, false);
    assert_eq(p.count, u4:3);
    assert_eq(p.corner[2], clip_vertex(small, u2:2));
    // One unit over it, each alone.
    let bad = u32[4][5]:[
        [F4 + u32:1, F0, F0, F1], [F0, F4 + u32:1, F0, F1], [F0, F0, F1 + u32:1, F1],
        [F0, F0, u32:0x8080_0000, F1], [F0, F0, F0, u32:0x377f_ffff],
    ];
    for (i, ()) in u32:0..u32:5 {
        assert_eq(clip_test_triangle(a, b, bad[i], limit, false, false).count, u4:0);
    }(());
    let wide = Viewport { x_scale: u32:0x4500_0001, ..limit };
    assert_eq(clip_test_triangle(a, b, small, wide, false, false).count, u4:0);
    let far = Viewport { y_offset: u32:0xc5c0_0001, ..limit };
    assert_eq(clip_test_triangle(a, b, small, far, false, false).count, u4:0);
    // Depth clamp takes the depth tests away.
    assert_eq(clip_test_triangle(a, b, bad[2], limit, true, false).count, u4:3);
    assert_eq(clip_test_triangle(a, b, bad[4], limit, true, false).count, u4:0);
}

#[test]
fn near_plane_test() {
    // z = -1, 1, 1 at w = 2: both edges from vertex 0 are cut in the middle.
    let a = u32[4]:[MINUS | F1, F0, MINUS | F1, F2];
    let b = u32[4]:[F1, F0, F1, F2];
    let c = u32[4]:[F0, F1, F1, F2];
    let p = clip_test_triangle(a, b, c, PORT, false, true);
    assert_eq(p.count, u4:4);
    // The walk starts at vertex 1: 1, 2, the new vertex on 2-0, and the one on 0-1.
    same(p.corner[0], [F1, F0, F1, F2, F0, F1]);
    same(p.corner[1], [F0, F1, F1, F2, F0, F0]);
    same(p.corner[2], [MINUS | HALF, HALF, F0, F2, HALF, F0]);
    same(p.corner[3], [F0, F0, F0, F2, HALF, HALF]);
    // With vertices 0 and 2 inside it starts at 2, since the one before 0 is inside.
    let p = clip_test_triangle(b, a, c, PORT, false, true);
    same(p.corner[0], [F0, F1, F1, F2, F0, F0]);
    same(p.corner[1], [F1, F0, F1, F2, F1, F0]);
    assert_eq(clip_test_triangle(a, b, c, PORT, false, false).count, u4:0);
    assert_eq(clip_test_triangle(a, b, c, PORT, true, true).count, u4:3);
    // Behind the plane, or touching it with one vertex from there.
    let on = u32[4]:[F1, F0, F0, F2];
    let p = clip_test_triangle(a, a, a, PORT, false, true);
    assert_eq(p.count, u4:0);
    let p = clip_test_triangle(on, a, a, PORT, false, true);
    // Three copies of the same corner: no area.
    assert_eq(
        (p.count, p.corner[0], p.corner[1]), (u4:3, clip_vertex(on, u2:0), clip_vertex(on, u2:0)));
}

fn clip_line(a: ClipVertex, b: ClipVertex) -> Polygon {
    clip(u2:2, [a, b, zero!<ClipVertex>()], PORT, false, true)
}

#[test]
fn shared_edge_vertex_test() {
    // The new vertex starts from the inner end, whichever way the edge is walked.
    let a = clip_vertex([u32:0x3dcc_cccd, u32:0x3e4c_cccd, u32:0x3e99_999a, F1], u2:0);
    let b = clip_vertex([u32:0x3f33_3333, u32:0x3f66_6666, u32:0xbecc_cccd, F2], u2:0);
    let p = clip_line(a, b);
    let q = clip_line(b, a);
    assert_eq((p.count, q.count), (u4:2, u4:2));
    assert_eq((p.corner[0], p.corner[1]), (q.corner[1], q.corner[0]));
}

#[test]
fn guard_plane_test() {
    // x = 8 w is outside of 4 w; with x_scale 4 the guard planes are far away.
    let a = u32[4]:[F0, F0, F0, F1];
    let b = u32[4]:[F8, F0, F0, F1];
    let c = u32[4]:[F0, F8, F0, F1];
    assert_eq(clip_test_triangle(a, b, c, PORT, false, true).count, u4:3);
    assert_eq(clip_test_triangle(a, b, c, PORT, false, false).count, u4:0);
    // A viewport of 32768 pixels centred at 0: x = 2 is at 32768, the plane at 16383.
    let wide =
        Viewport { x_scale: u32:0x4680_0000, y_scale: F4, x_offset: F0, y_offset: F0, ..PORT };
    let b = u32[4]:[F2, F0, F0, F1];
    let p = clip_test_triangle(a, b, c, wide, false, true);
    assert_eq(p.count, u4:4);
    // From vertex 2: 2, 0, the new one on 0-1, the new one on 1-2.
    let w = to_window(p.corner[2], wide);
    assert_eq((w.position.x, w.position.y), (s24:16383 * s24:256, s24:0));
}

#[test]
fn behind_the_eye_test() {
    // w = 1, 1, -1, with depth clamp: cut at w = 2^-16.
    let a = u32[4]:[F0, F0, F0, F1];
    let b = u32[4]:[u32:0x3880_0000, F0, F0, F1];  // x = 2^-14
    let c = u32[4]:[F0, F0, F0, MINUS | F1];
    let p = clip_test_triangle(a, b, c, PORT, true, true);
    assert_eq(p.count, u4:4);
    // t = (1 - 2^-16) / 2: w = 1 - 2 t = 2^-16 exactly.
    assert_eq(rx_fp::bits_of(p.corner[2].w), u32:0x3780_0000);
    assert_eq(rx_fp::bits_of(p.corner[3].w), u32:0x3780_0000);
    // With x = 1 the corner at w = 2^-16 is far outside, and a guard plane cuts it.
    let b = u32[4]:[F1, F0, F0, F1];
    assert_eq(clip_test_triangle(a, b, c, PORT, true, true).count, u4:5);
    // Without depth clamp z = w = 0 is still cut by w.
    let zero = u32[4]:[F0, F0, F0, F0];
    assert_eq(vertex_accepted(clip_vertex(zero, u2:0), false), false);
}

#[test]
fn window_test() {
    // (1/3, -1/2, 1/2) at w = 2 with depth 0.25 .. 0.75.
    let port = Viewport { z_scale: HALF, z_offset: QUARTER, ..PORT };
    let v = clip_vertex([u32:0x3f2a_aaab, MINUS | F1, F1, F2], u2:1);
    let w = to_window(v, port);
    // X = 4 / 3 + 4 = 5.3333: 1365.33 / 256.
    assert_eq(w.position, GridPoint { x: s24:1365, y: s24:512 });
    assert_eq(rx_fp::bits_of(w.z), HALF);
    assert_eq((rx_fp::bits_of(w.rw), rx_fp::bits_of(w.b0), rx_fp::bits_of(w.b1)), (HALF, F0, HALF));
}

#[test]
fn cut_far_from_the_plane_test() {
    // An edge from w = 1000 to w = -1000.  2^-16 is lost in both distances, so t is 1/2 and
    // the new vertex has w = 0, not 2^-16: the arithmetic of the clipper gives this.
    let f1000 = u32:0x447a_0000;
    let v = ClipVertex[3]:[
        clip_vertex([f1000, u32:0, u32:0, f1000], u2:0),
        clip_vertex([f1000, u32:0, u32:0, u32:0x8000_0000 | f1000], u2:1), zero!<ClipVertex>(),
    ];
    let port = Viewport {
        x_scale: 0x4080_0000,
        y_scale: 0x4080_0000,
        x_offset: 0x4080_0000,
        y_offset: 0x4080_0000,
        z_scale: 0x3f80_0000,
        z_offset: 0,
    };
    assert_eq(
        rx_fp::is_zero(
            cut(v[0], v[1], plane_distance(u3:0, port, v[0]), plane_distance(u3:0, port, v[1])).w),
        true);
}
