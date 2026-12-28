// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// Which sample points a triangle covers, and the corners of a line and of a point.
//
// Sources: ghci-1.1.md section 12.13 ("Coverage") and section 12.11 (sample
// locations); atg3.md section 5.3 ("Lines and Points").
//
// Positions are integers in units of 1/256 pixel (atg3.md section 5.3, "Window
// Transform"), x to the right and y down.  All sample locations lie on this grid, so
// every decision here is exact.  A window coordinate is below 2^22 in this unit; the
// corners of a wide line go 2^11 further.

pub struct GridPoint { x: s24, y: s24 }

pub const PIXEL_CENTER = GridPoint { x: s24:128, y: s24:128 };

// Sample s of a pixel, relative to its upper left corner (section 12.11).
pub fn sample_offset(samples: u3, sample: u2) -> GridPoint {
    let two = GridPoint[2]:[GridPoint { x: 192, y: 192 }, GridPoint { x: 64, y: 64 }];
    let four = GridPoint[4]:[
        GridPoint { x: 96, y: 32 }, GridPoint { x: 224, y: 96 }, GridPoint { x: 32, y: 160 },
        GridPoint { x: 160, y: 224 },
    ];
    match samples {
        u3:4 => four[sample],
        u3:2 => two[sample[0:1]],
        _ => PIXEL_CENTER,
    }
}

pub fn at_pixel(x: s32, y: s32, offset: GridPoint) -> GridPoint {
    GridPoint { x: ((x as s24) << u32:8) + offset.x, y: ((y as s24) << u32:8) + offset.y }
}

// Twice the area of a b p, positive when a -> b -> p turns clockwise on the screen (y
// points down).
pub fn edge(a: GridPoint, b: GridPoint, p: GridPoint) -> s64 {
    let ab_x = (b.x as s64) - (a.x as s64);
    let ab_y = (b.y as s64) - (a.y as s64);
    let ap_x = (p.x as s64) - (a.x as s64);
    let ap_y = (p.y as s64) - (a.y as s64);
    ab_x * ap_y - ab_y * ap_x
}

// p is on the inner side of a -> b, for a clockwise triangle.  Such an edge is a left
// edge when it goes up, and a horizontal top edge when it goes to the right; p on one
// of these is inside.
fn inside_edge(a: GridPoint, b: GridPoint, p: GridPoint) -> bool {
    let e = edge(a, b, p);
    e > s64:0 || (e == s64:0 && (b.y < a.y || (b.y == a.y && b.x > a.x)))
}

// Either orientation; a triangle without area covers nothing.
pub fn triangle_covers(a: GridPoint, b: GridPoint, c: GridPoint, p: GridPoint) -> bool {
    let area = edge(a, b, c);
    let (b, c) = if area < s64:0 { (c, b) } else { (b, c) };
    area != s64:0 && inside_edge(a, b, p) && inside_edge(b, c, p) && inside_edge(c, a, p)
}

// The corners a-, b-, b+, a+ of the parallelogram that draws the line a b; its two pieces are
// (a-, b-, b+) and (a-, b+, a+).
// The bool is |dx| >= |dy|.  h is half the width, rounded down to 1/256 pixel: along y when |dx| >=
// |dy|, else along x.
pub fn line_corners(a: GridPoint, b: GridPoint, width_q8: u12) -> (GridPoint[4], bool) {
    let half = (width_q8 >> u32:1) as s24;
    let dx = (b.x as s32) - (a.x as s32);
    let dy = (b.y as s32) - (a.y as s32);
    let dx = if dx < s32:0 { -dx } else { dx };
    let dy = if dy < s32:0 { -dy } else { dy };
    let h =
        if dx >= dy { GridPoint { x: s24:0, y: half } } else { GridPoint { x: half, y: s24:0 } };
    let corners = [
        GridPoint { x: a.x - h.x, y: a.y - h.y }, GridPoint { x: b.x - h.x, y: b.y - h.y },
        GridPoint { x: b.x + h.x, y: b.y + h.y }, GridPoint { x: a.x + h.x, y: a.y + h.y },
    ];
    (corners, dx >= dy)
}

// The two ends that make a point a line of length 1; with the width 1 its corners are those
// of the square of size 1 around `center`.
pub fn point_ends(center: GridPoint) -> (GridPoint, GridPoint) {
    (GridPoint { x: center.x - s24:128, ..center }, GridPoint { x: center.x + s24:128, ..center })
}

fn at(x: s24, y: s24) -> GridPoint { GridPoint { x, y } }

#[test]
fn sample_offset_test() {
    // Section 12.11: (0.375, 0.125), (0.875, 0.375), (0.125, 0.625), (0.625, 0.875).
    assert_eq(sample_offset(u3:4, u2:0), at(s24:96, s24:32));
    assert_eq(sample_offset(u3:4, u2:1), at(s24:224, s24:96));
    assert_eq(sample_offset(u3:4, u2:2), at(s24:32, s24:160));
    assert_eq(sample_offset(u3:4, u2:3), at(s24:160, s24:224));
    assert_eq(sample_offset(u3:2, u2:0), at(s24:192, s24:192));
    assert_eq(sample_offset(u3:2, u2:1), at(s24:64, s24:64));
    assert_eq(sample_offset(u3:1, u2:0), at(s24:128, s24:128));
    assert_eq(at_pixel(s32:3, s32:-1, PIXEL_CENTER), at(s24:896, s24:-128));
}

#[test]
fn triangle_edge_rule_test() {
    // Right angle at (0, 0).
    let (a, b, c) = (at(s24:0, s24:0), at(s24:64, s24:0), at(s24:0, s24:64));
    assert_eq(edge(a, b, c), s64:4096);
    // Top and left edges are inside, the slanted lower right edge is not.
    assert_eq(triangle_covers(a, b, c, at(s24:16, s24:0)), true);
    assert_eq(triangle_covers(a, b, c, at(s24:0, s24:16)), true);
    assert_eq(triangle_covers(a, b, c, at(s24:32, s24:32)), false);
    assert_eq(triangle_covers(a, b, c, at(s24:31, s24:32)), true);
    // Corners: only the one between the two inner edges.
    assert_eq(triangle_covers(a, b, c, a), true);
    assert_eq(triangle_covers(a, b, c, b), false);
    assert_eq(triangle_covers(a, b, c, c), false);
    // The same with the other orientation, and with another first corner.
    assert_eq(triangle_covers(a, c, b, at(s24:16, s24:0)), true);
    assert_eq(triangle_covers(a, c, b, at(s24:32, s24:32)), false);
    assert_eq(triangle_covers(c, a, b, at(s24:32, s24:32)), false);
    // No area.
    assert_eq(triangle_covers(a, at(s24:32, s24:32), at(s24:64, s24:64), at(s24:16, s24:16)), false);
    assert_eq(triangle_covers(a, a, a, a), false);
}

#[test]
fn shared_edge_test() {
    // A square cut along both diagonals: every grid point inside [0, 16)^2 is in exactly
    // one of the four triangles, every other point in none.
    let corner =
        GridPoint[4]:[at(s24:0, s24:0), at(s24:16, s24:0), at(s24:16, s24:16), at(s24:0, s24:16)];
    let center = at(s24:8, s24:8);
    for (y, ()) in s24:-1..s24:18 {
        for (x, ()) in s24:-1..s24:18 {
            let hits = for (i, acc) in u32:0..u32:4 {
                // Mixed orientations.
                let (p, q) = (corner[i], corner[(i + u32:1) % u32:4]);
                let hit = if i == u32:2 {
                    triangle_covers(center, q, p, at(x, y))
                } else {
                    triangle_covers(center, p, q, at(x, y))
                };
                acc + (hit as u32)
            }(u32:0);
            let inside = x >= s24:0 && x < s24:16 && y >= s24:0 && y < s24:16;
            assert_eq(hits, inside as u32);
        }(());
    }(());
}

#[test]
fn large_triangle_test() {
    // Corners at the limits of the grid: the edge functions do not wrap.
    let m = s24:0x3f_ffff;
    let (a, b, c) = (at(-m, -m), at(m, -m), at(-m, m));
    assert_eq(edge(a, b, c), s64:0x7f_fffe * s64:0x7f_fffe);
    assert_eq(triangle_covers(a, b, c, at(s24:-1, s24:0)), true);
    assert_eq(triangle_covers(a, b, c, at(s24:0, s24:0)), false);
}

fn line_hits(a: GridPoint, b: GridPoint, width: u12, p: GridPoint) -> u2 {
    let (c, _) = line_corners(a, b, width);
    (triangle_covers(c[0], c[1], c[2], p) as u2) + (triangle_covers(c[0], c[2], c[3], p) as u2)
}

#[test]
fn line_test() {
    // Horizontal, width 1, at y = 1: from y = 0.5, which is a top edge, to y = 1.5.
    let (a, b) = (at(s24:256, s24:256), at(s24:768, s24:256));
    let one = u12:256;
    assert_eq(line_hits(a, b, one, at(s24:384, s24:128)), u2:1);
    assert_eq(line_hits(a, b, one, at(s24:384, s24:384)), u2:0);
    assert_eq(line_hits(a, b, one, at(s24:256, s24:256)), u2:1);
    assert_eq(line_hits(a, b, one, at(s24:768, s24:256)), u2:0);
    assert_eq(line_hits(b, a, one, at(s24:384, s24:128)), u2:1);
    assert_eq(line_hits(b, a, one, at(s24:768, s24:256)), u2:0);
    // |dx| = |dy| is wide along y, and the ends are vertical.
    assert_eq(
        line_corners(at(s24:0, s24:0), at(s24:-512, s24:512), u12:512),
        (
            [at(s24:0, s24:-256), at(s24:-512, s24:256), at(s24:-512, s24:768), at(s24:0, s24:256)],
            true,
        ));
    // Steeper: wide along x.  Half of 257 is 128.
    assert_eq(
        line_corners(at(s24:0, s24:0), at(s24:1, s24:2), u12:257),
        ([at(s24:-128, s24:0), at(s24:-127, s24:2), at(s24:129, s24:2), at(s24:128, s24:0)], false));
    // No length.
    assert_eq(line_hits(a, a, u12:4080, a), u2:0);
}

fn point_covers(center: GridPoint, p: GridPoint) -> bool {
    let (a, b) = point_ends(center);
    line_hits(a, b, u12:256, p) == u2:1
}

#[test]
fn point_test() {
    // On a pixel centre: exactly this pixel.
    let center = at(s24:384, s24:384);
    assert_eq(point_covers(center, center), true);
    assert_eq(point_covers(center, at(s24:640, s24:384)), false);

    // On a pixel corner all four centres are half a pixel away; the left and the upper
    // side are inside.
    let corner = at(s24:256, s24:256);
    assert_eq(point_covers(corner, at(s24:128, s24:128)), true);
    assert_eq(point_covers(corner, at(s24:384, s24:128)), false);
    assert_eq(point_covers(corner, at(s24:128, s24:384)), false);
    assert_eq(point_covers(corner, at(s24:384, s24:384)), false);
}
