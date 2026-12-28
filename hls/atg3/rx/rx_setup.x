// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// From one primitive and the state to the sub-triangles that are scanned.
//
// Sources: atg3.md section 5.3 (clipping into a fan, planes, layer); ghci-1.1.md
// section 12.13 (facing and culling, coverage of lines and points, depth bias).
//
// A triangle is split into a fan around corner 0 of its clipped polygon; each part has its
// own area, facing, bounding box, planes and depth bias.  A line is split into the two
// halves of its parallelogram and a point into the two halves of its square; these share
// the bounding box and the planes.

import rx.rx_clip;
import rx.rx_coverage;
import rx.rx_fp;
import rx.rx_interp;
import rx.rx_state;
import vf.vf_types;

type ClipVertex = rx_clip::ClipVertex;
type F32 = rx_fp::F32;
type GridPoint = rx_coverage::GridPoint;
type PixelRect = rx_state::PixelRect;
type Plane = rx_interp::Plane;
type PrimKind = vf_types::PrimKind;
type RxConfig = rx_state::RxConfig;
type RxState = rx_state::RxState;
type WindowVertex = rx_clip::WindowVertex;

pub struct RxPrimitive {
    kind: PrimKind,
    position: u32[4][3],  // POS.x, y, z, w of vertices 0..2, fp32.
    layer: u32,  // Words 68 and 69 of vertex 0, as they are in the PT.
    viewport_index: u32,
}

// The most parts of a primitive: the fan of a polygon of 10 corners.
pub const MAX_PARTS = rx_clip::MAX_CORNERS - u32:2;

pub struct Outline {
    kind: PrimKind,
    parts: u4,  // 0 when nothing is drawn.
    corner: WindowVertex[rx_clip::MAX_CORNERS],
    // Of a line or a point: a, b, and a one pixel beside a.  The planes go through these.
    base: WindowVertex[3],
    drawable: PixelRect,
    layer: u12,
}

const NOTHING = zero!<Outline>();

// The viewport index under which a primitive is drawn, before the comparison with the
// two counts.
fn index_of(state: RxState, prim: RxPrimitive) -> u32 {
    if state.viewport_exported { prim.viewport_index } else { u32:0 }
}

// The outline of a line, or of a point between its two ends.
fn line_outline(a: WindowVertex, b: WindowVertex, width: u12, o: Outline) -> Outline {
    let (c, along_x) = rx_coverage::line_corners(a.position, b.position, width);
    let beside = if along_x {
        GridPoint { y: a.position.y + s24:256, ..a.position }
    } else {
        GridPoint { x: a.position.x + s24:256, ..a.position }
    };
    Outline {
        parts: u4:2,
        corner: WindowVertex[rx_clip::MAX_CORNERS]:[
            WindowVertex { position: c[0], ..a }, WindowVertex { position: c[1], ..b },
            WindowVertex { position: c[2], ..b }, WindowVertex { position: c[3], ..a },
            zero!<WindowVertex>(), ...
        ],
        base: WindowVertex[3]:[a, b, WindowVertex { position: beside, ..a }],
        ..o
    }
}

pub fn make_outline(config: RxConfig, state: RxState, prim: RxPrimitive) -> Outline {
    let index = index_of(state, prim);
    let port = rx_state::select_viewport(state, index);
    let (layer_exists, layer) = rx_state::select_layer(state, prim.layer);
    let drawable = rx_state::drawable_rect(state, index);
    let vertices = match prim.kind {
        PrimKind::POINT => u32:1,
        PrimKind::LINE => u32:2,
        _ => u32:3,
    };

    if state.rasterizer_discard || !layer_exists || rx_state::is_empty(drawable) {
        NOTHING
    } else {
        let base = Outline { kind: prim.kind, drawable, layer, ..NOTHING };
        let v = ClipVertex[3]:[
            rx_clip::clip_vertex(prim.position[0], u2:0),
            rx_clip::clip_vertex(prim.position[1], u2:1),
            rx_clip::clip_vertex(prim.position[2], u2:2),
        ];
        if prim.kind == PrimKind::POINT {
            if rx_clip::vertex_accepted(v[0], state.depth_clamp) {
                let center = rx_clip::to_window(v[0], port);
                let (a, b) = rx_coverage::point_ends(center.position);
                line_outline(
                    WindowVertex { position: a, ..center }, WindowVertex { position: b, ..center },
                    u12:256, base)
            } else {
                NOTHING
            }
        } else {
            let p = rx_clip::clip(vertices as u2, v, port, state.depth_clamp, config.clip_poly);
            if p.count == u4:0 {
                NOTHING
            } else if prim.kind == PrimKind::LINE {
                line_outline(
                    rx_clip::to_window(p.corner[0], port), rx_clip::to_window(p.corner[1], port),
                    rx_state::line_width_q8(state), base)
            } else {
                let corner = for (i, acc) in u32:0..rx_clip::MAX_CORNERS {
                    if i < (p.count as u32) {
                        update(acc, i, rx_clip::to_window(p.corner[i], port))
                    } else {
                        acc
                    }
                }(zero!<WindowVertex[rx_clip::MAX_CORNERS]>());
                Outline { parts: p.count - u4:2, corner, ..base }
            }
        }
    }
}

// One sub-triangle.
pub struct Part {
    valid: u1,  // Can cover something.
    point: u1,  // Of a point: b0 and b1 are the planes of s and t.
    front: u1,
    corner: GridPoint[3],
    pixels: PixelRect,  // Bounding box, inside the pixels that may be drawn.
    first_x: s32,  // The first pixel of `pixels`, from which the planes count.
    first_y: s32,
    depth: Plane,  // With the bias.
    rw: Plane,  // 1/w
    b0: Plane,  // b0/w
    b1: Plane,  // b1/w
    layer: u12,
}

fn min(a: s24, b: s24) -> s24 { if a < b { a } else { b } }

fn max(a: s24, b: s24) -> s24 { if a > b { a } else { b } }

// The pixels that contain the corners and all between.
fn bounding_box(c: GridPoint[4]) -> PixelRect {
    let x0 = min(min(c[0].x, c[1].x), min(c[2].x, c[3].x));
    let x1 = max(max(c[0].x, c[1].x), max(c[2].x, c[3].x));
    let y0 = min(min(c[0].y, c[1].y), min(c[2].y, c[3].y));
    let y1 = max(max(c[0].y, c[1].y), max(c[2].y, c[3].y));
    PixelRect {
        x0: x0 as s32 >> u32:8,
        x1: (x1 as s32 >> u32:8) + s32:1,
        y0: y0 as s32 >> u32:8,
        y1: (y1 as s32 >> u32:8) + s32:1,
    }
}

const NO_PART = zero!<Part>();
const HALF = u32:0x3f00_0000;
const ONE_AND_HALF = u32:0x3fc0_0000;

// Part k of an outline, 0..parts-1.
pub fn make_part(state: RxState, o: Outline, k: u4) -> Part {
    let v = WindowVertex[3]:[o.corner[0], o.corner[k + u4:1], o.corner[k + u4:2]];
    let c = GridPoint[3]:[v[0].position, v[1].position, v[2].position];
    let triangle = o.kind == PrimKind::TRIANGLE;
    let point = o.kind == PrimKind::POINT;
    let area = rx_coverage::edge(c[0], c[1], c[2]);
    // y points down: a negative area is counterclockwise on the screen.
    let front = !triangle || (area < s64:0) == (state.front_ccw == u1:1);
    let culled = triangle && (if front { state.cull_front } else { state.cull_back });
    let box = if triangle {
        bounding_box([c[0], c[1], c[2], c[2]])
    } else {
        bounding_box(
            [
                o.corner[0].position, o.corner[1].position, o.corner[2].position,
                o.corner[3].position,
            ])
    };
    let pixels = rx_state::intersect(box, o.drawable);
    if k >= o.parts || area == s64:0 || culled || rx_state::is_empty(pixels) {
        NO_PART
    } else {
        let v = if triangle { v } else { o.base };
        let base = rx_interp::plane_base(
            [v[0].position, v[1].position, v[2].position], pixels.x0, pixels.y0);
        let z = F32[3]:[v[0].z, v[1].z, v[2].z];
        let depth = rx_interp::make_plane(base, z);
        let biased =
            triangle && state.depth_bias_enable && state.bias_format != rx_state::BiasFormat::NONE;
        let depth = if biased {
            let bias = rx_interp::depth_bias(
                depth, z, state.bias_format, state.bias_constant, state.bias_slope,
                state.bias_clamp);
            Plane { c: rx_fp::add(depth.c, bias), ..depth }
        } else {
            depth
        };
        // (s, t) of a point is (0, 1/2) at a, (1, 1/2) at b, and (0, 3/2) below a.
        let (f0, f1) = if point {
            let half = rx_fp::from_bits(HALF);
            (
                F32[3]:[rx_fp::ZERO, rx_fp::ONE, rx_fp::ZERO],
                F32[3]:[half, half, rx_fp::from_bits(ONE_AND_HALF)],
            )
        } else {
            (F32[3]:[v[0].b0, v[1].b0, v[2].b0], F32[3]:[v[0].b1, v[1].b1, v[2].b1])
        };
        Part {
            valid: u1:1,
            point,
            front,
            corner: c,
            pixels,
            first_x: pixels.x0,
            first_y: pixels.y0,
            layer: o.layer,
            depth,
            rw: rx_interp::make_plane(base, [v[0].rw, v[1].rw, v[2].rw]),
            b0: rx_interp::make_plane(base, f0),
            b1: rx_interp::make_plane(base, f1),
        }
    }
}

// Whether the part covers a position; `pixels` is not looked at.
pub fn shape_covers(p: Part, at: GridPoint) -> bool {
    p.valid && rx_coverage::triangle_covers(p.corner[0], p.corner[1], p.corner[2], at)
}

const F0 = u32:0;
const F1 = u32:0x3f80_0000;
const F8 = u32:0x4100_0000;
const MINUS = u32:0x8000_0000;
const NAN = u32:0x7fc0_0000;

// For the tests of this file and of those that use it: an 8 x 8 framebuffer that
// viewport and scissor cover, with depth 0 to 1.
pub const TEST_STATE = RxState {
    viewports: rx_state::Viewport[rx_state::MAX_VIEWPORTS]:[
        rx_state::Viewport {
            x_scale: 0x4080_0000,
            y_scale: 0x4080_0000,
            x_offset: 0x4080_0000,
            y_offset: 0x4080_0000,
            z_scale: 0x3f80_0000,
            z_offset: 0,
        }, ...
    ],
    scissors: rx_state::Scissor[rx_state::MAX_VIEWPORTS]:[
        rx_state::Scissor { x0: 0, y0: 0, x1: 8, y1: 8 }, ...
    ],
    fb_width: u16:8,
    fb_height: u16:8,
    ..rx_state::RESET_STATE
};

// Counterclockwise on the screen: (0, 0), (0, 8), (8, 0) in pixels.
pub const TEST_TRIANGLE = RxPrimitive {
    kind: PrimKind::TRIANGLE,
    position: u32[4][3]:[
        [MINUS | F1, MINUS | F1, F0, F1], [MINUS | F1, F1, F0, F1], [F1, MINUS | F1, F0, F1],
    ],
    ..zero!<RxPrimitive>()
};

fn part_of(state: RxState, prim: RxPrimitive, k: u4) -> Part {
    make_part(state, make_outline(rx_state::FULL_CONFIG, state, prim), k)
}

#[test]
fn facing_test() {
    let cw = RxState { front_ccw: u1:0, ..TEST_STATE };
    assert_eq(part_of(TEST_STATE, TEST_TRIANGLE, u4:0).front, u1:1);
    assert_eq(part_of(cw, TEST_TRIANGLE, u4:0).front, u1:0);
    let p = TEST_TRIANGLE.position;
    let turned = RxPrimitive { position: u32[4][3]:[p[0], p[2], p[1]], ..TEST_TRIANGLE };
    assert_eq(part_of(TEST_STATE, turned, u4:0).front, u1:0);
    let front = RxState { cull_front: u1:1, ..TEST_STATE };
    let back = RxState { cull_back: u1:1, ..TEST_STATE };
    assert_eq(part_of(front, TEST_TRIANGLE, u4:0).valid, u1:0);
    assert_eq(part_of(back, TEST_TRIANGLE, u4:0).valid, u1:1);
    assert_eq(part_of(front, turned, u4:0).valid, u1:1);
    assert_eq(part_of(back, turned, u4:0).valid, u1:0);
    // A viewport of negative height turns the picture over, and the face with it.
    let flip = rx_state::viewport_words(F0, F8, F8, MINUS | F8, F0, F1);
    let flipped = RxState { viewports: update(TEST_STATE.viewports, u32:0, flip), ..TEST_STATE };
    assert_eq(part_of(flipped, TEST_TRIANGLE, u4:0).front, u1:0);
    // Lines and points are front facing and stay.
    let both = RxState { cull_front: u1:1, cull_back: u1:1, front_ccw: u1:0, ..TEST_STATE };
    let line = RxPrimitive { kind: PrimKind::LINE, ..TEST_TRIANGLE };
    for (k, ()) in u4:0..u4:2 {
        let part = part_of(both, line, k);
        assert_eq((part.valid, part.front), (u1:1, u1:1));
    }(());
    let point = RxPrimitive { kind: PrimKind::POINT, ..TEST_TRIANGLE };
    assert_eq((part_of(both, point, u4:0).valid, part_of(both, point, u4:0).front), (u1:1, u1:1));
}

#[test]
fn dropped_test() {
    let p = TEST_TRIANGLE.position;
    // A NaN in w is outside of every plane.
    let bad = u32[4]:[F0, F0, F0, NAN];
    let bad = RxPrimitive { position: u32[4][3]:[bad, bad, bad], ..TEST_TRIANGLE };
    assert_eq(part_of(TEST_STATE, bad, u4:0).valid, u1:0);
    // No area, no length; two corners less than 1/512 pixel apart are one.
    let near = u32[4]:[MINUS | u32:0x3f7f_f800, F1, F0, F1];
    let thin = RxPrimitive { position: u32[4][3]:[p[0], p[1], near], ..TEST_TRIANGLE };
    assert_eq(part_of(TEST_STATE, thin, u4:0).valid, u1:0);
    let short = RxPrimitive { kind: PrimKind::LINE, position: [p[1], near, p[0]], ..TEST_TRIANGLE };
    assert_eq(part_of(TEST_STATE, short, u4:0).valid, u1:0);
    assert_eq(
        part_of(RxState { rasterizer_discard: u1:1, ..TEST_STATE }, TEST_TRIANGLE, u4:0).valid, u1:0);
    let layered = RxPrimitive { layer: u32:1, ..TEST_TRIANGLE };
    assert_eq(part_of(TEST_STATE, layered, u4:0).valid, u1:0);
    let two = RxState { layer_count: u12:2, ..TEST_STATE };
    assert_eq((part_of(two, layered, u4:0).valid, part_of(two, layered, u4:0).layer), (u1:1, u12:1));
}

#[test]
fn part_test() {
    // The bounding box of (0, 0), (0, 8), (8, 0) ends at the drawable pixels.
    let scissor = rx_state::Scissor { x0: 3, y0: 1, x1: 7, y1: 20 };
    let s = RxState { scissors: update(TEST_STATE.scissors, u32:0, scissor), ..TEST_STATE };
    let part = part_of(s, TEST_TRIANGLE, u4:0);
    assert_eq(part.pixels, PixelRect { x0: 3, x1: 7, y0: 1, y1: 8 });
    assert_eq((part.first_x, part.first_y), (s32:3, s32:1));
    // b1 = y / 8, at the centre of pixel (3, 1): 3/16.
    assert_eq(
        map([rx_fp::abs(part.b1.a), part.b1.b, part.b1.c], rx_fp::bits_of),
        [F0, u32:0x3e00_0000, u32:0x3e40_0000]);
    assert_eq(part_of(s, TEST_TRIANGLE, u4:1).valid, u1:0);
}

#[test]
fn depth_bias_test() {
    // Depth x / 8 in window space, slope factor 1, constant 0: 1/8 on top.
    let p = TEST_TRIANGLE.position;
    let slope =
        RxPrimitive { position: update(p, u32:2, [F1, MINUS | F1, F1, F1]), ..TEST_TRIANGLE };
    let state = RxState {
        depth_bias_enable: u1:1,
        bias_slope: F1,
        bias_format: rx_state::BiasFormat::D24,
        ..TEST_STATE
    };
    // At the centre of pixel (0, 0): 1/16 + 1/8.
    assert_eq(rx_fp::bits_of(part_of(state, slope, u4:0).depth.c), u32:0x3e40_0000);
    // Without a depth attachment, and for a line, there is no bias.
    let none = RxState { bias_format: rx_state::BiasFormat::NONE, ..state };
    assert_eq(rx_fp::bits_of(part_of(none, slope, u4:0).depth.c), u32:0x3d80_0000);
    let line =
        RxPrimitive { kind: PrimKind::LINE, position: [p[0], slope.position[2], p[1]], ..slope };
    let part = part_of(state, line, u4:0);
    assert_eq(
        (rx_fp::bits_of(part.depth.a), rx_fp::abs(part.depth.b)), (u32:0x3e00_0000, rx_fp::ZERO));
    assert_eq(rx_fp::bits_of(part.depth.c), u32:0x3d80_0000);
    let point =
        RxPrimitive { kind: PrimKind::POINT, position: [[F0, F0, HALF, F1], p[0], p[0]], ..slope };
    assert_eq(rx_fp::bits_of(part_of(state, point, u4:0).depth.c), HALF);
}

fn grid_at(x: s24, y: s24) -> GridPoint { GridPoint { x: x * s24:256, y: y * s24:256 } }

#[test]
fn line_planes_test() {
    // From (4, 2) to (4, 6), width 2: x in [3, 5), wide along x; z from 0 to 1.
    let line = RxPrimitive {
        kind: PrimKind::LINE,
        position: u32[4][3]:[[F0, MINUS | HALF, F0, F1], [F0, HALF, F1, F1], [F0, ...]],
        ..TEST_TRIANGLE
    };
    let state = RxState { line_width: u32:512, ..TEST_STATE };
    let (a, b) = (part_of(state, line, u4:0), part_of(state, line, u4:1));
    assert_eq((a.valid, b.valid, part_of(state, line, u4:2).valid), (u1:1, u1:1, u1:0));
    // The box has the column and the row of the largest corner too.
    assert_eq(a.pixels, PixelRect { x0: 3, x1: 6, y0: 2, y1: 7 });
    assert_eq((a.pixels, a.depth, a.b0, a.rw), (b.pixels, b.depth, b.b0, b.rw));
    // z = (y - 2) / 4: 1/8 at the centre of row 2, nothing along x.
    assert_eq(rx_fp::is_zero(a.depth.a), true);
    assert_eq(map([a.depth.b, a.depth.c], rx_fp::bits_of), [u32:0x3e80_0000, u32:0x3e00_0000]);
    // (a-, b-, b+) and (a-, b+, a+).
    assert_eq(a.corner, [grid_at(s24:3, s24:2), grid_at(s24:3, s24:6), grid_at(s24:5, s24:6)]);
    assert_eq(b.corner, [grid_at(s24:3, s24:2), grid_at(s24:5, s24:6), grid_at(s24:5, s24:2)]);
}
