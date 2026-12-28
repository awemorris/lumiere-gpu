// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// Planes over the screen: depth, 1/w and the barycentrics, and the depth bias.
//
// Sources: atg3.md section 5.3 ("Planes", "Value at a Position", "Depth of a Sample");
// ghci-1.1.md section 12.13 ("Depth", "Barycentrics").

import rx.rx_coverage;
import rx.rx_fp;
import rx.rx_state;

type BiasFormat = rx_state::BiasFormat;
type F32 = rx_fp::F32;
type GridPoint = rx_coverage::GridPoint;

pub struct Plane { a: F32, b: F32, c: F32 }

// The differences between the positions of a triangle, for all of its planes.
pub struct PlaneBase {
    dx1: F32,
    dy1: F32,
    dx2: F32,
    dy2: F32,
    inv_area: F32,  // 1 / DF
    dx: F32,  // From vertex 0 to the centre of the first pixel.
    dy: F32,
}

fn distance(from: s24, to: s24) -> F32 {
    rx_fp::from_fixed<u32:25>((to as s25) - (from as s25), u5:8)
}

// Planes count from the centre of the pixel (first_x, first_y).
pub fn plane_base(v: GridPoint[3], first_x: s32, first_y: s32) -> PlaneBase {
    let origin = rx_coverage::at_pixel(first_x, first_y, rx_coverage::PIXEL_CENTER);
    // In units of 2^-16 square pixels.
    let area = rx_fp::from_fixed<u32:64>(rx_coverage::edge(v[0], v[1], v[2]), u5:16);
    PlaneBase {
        dx1: distance(v[0].x, v[1].x),
        dy1: distance(v[0].y, v[1].y),
        dx2: distance(v[0].x, v[2].x),
        dy2: distance(v[0].y, v[2].y),
        inv_area: rx_fp::recip(area),
        dx: distance(v[0].x, origin.x),
        dy: distance(v[0].y, origin.y),
    }
}

// p * q + r * s, or the difference.
fn dot2(p: F32, q: F32, r: F32, s: F32) -> F32 { rx_fp::add(rx_fp::mul(p, q), rx_fp::mul(r, s)) }

fn det2(p: F32, q: F32, r: F32, s: F32) -> F32 { rx_fp::sub(rx_fp::mul(p, q), rx_fp::mul(r, s)) }

// The plane through three values.
pub fn make_plane(p: PlaneBase, v: F32[3]) -> Plane {
    let d1 = rx_fp::sub(v[1], v[0]);
    let d2 = rx_fp::sub(v[2], v[0]);
    let a = rx_fp::mul(det2(d1, p.dy2, d2, p.dy1), p.inv_area);
    let b = rx_fp::mul(det2(d2, p.dx1, d1, p.dx2), p.inv_area);
    Plane { a, b, c: rx_fp::add(dot2(a, p.dx, b, p.dy), v[0]) }
}

// How far the value at a position inside a pixel is from that at the centre.
pub fn offset_from_center(p: Plane, inside: GridPoint) -> F32 {
    let center = rx_coverage::PIXEL_CENTER;
    dot2(p.a, distance(center.x, inside.x), p.b, distance(center.y, inside.y))
}

// ((A * i) + (B * j)) + C at a position inside the pixel (x, y), counted from the first
// pixel; the position goes into i and j.
pub fn at_position(p: Plane, x: s32, y: s32, inside: GridPoint) -> F32 {
    let to = rx_coverage::at_pixel(x, y, inside);
    let center = rx_coverage::PIXEL_CENTER;
    rx_fp::add(dot2(p.a, distance(center.x, to.x), p.b, distance(center.y, to.y)), p.c)
}

// b0, b1, b2 from the values of the planes of 1/w, b0/w and b1/w.
pub fn barycentrics(rw: F32, b0: F32, b1: F32) -> F32[3] {
    let w = rx_fp::recip(rw);
    let b0 = rx_fp::mul(b0, w);
    let b1 = rx_fp::mul(b1, w);
    [b0, b1, rx_fp::sub(rx_fp::sub(rx_fp::ONE, b0), b1)]
}

fn power(bexp: u8) -> F32 { F32 { sign: u1:0, bexp, fraction: u23:0 } }

// The unit of the constant factor.  `largest` is the largest |z| of the window depths.
// A unit below the normal numbers is 0.
pub fn bias_unit(format: BiasFormat, largest: F32) -> F32 {
    match format {
        BiasFormat::D16 => power(u8:111),
        BiasFormat::D24 => power(u8:103),
        BiasFormat::D32 => if largest.bexp <= u8:23 {
            rx_fp::ZERO
        } else {
            power(largest.bexp - u8:23)
        },
        _ => rx_fp::ZERO,
    }
}

// m * slope + r * constant, held by the clamp.
pub fn depth_bias
    (depth: Plane, z: F32[3], format: BiasFormat, constant: u32, slope: u32, limit: u32) -> F32 {
    let m = rx_fp::max(rx_fp::abs(depth.a), rx_fp::abs(depth.b));
    let largest = rx_fp::max(rx_fp::max(rx_fp::abs(z[0]), rx_fp::abs(z[1])), rx_fp::abs(z[2]));
    let r = bias_unit(format, largest);
    let o = dot2(m, rx_fp::from_bits(slope), r, rx_fp::from_bits(constant));
    let limit = rx_fp::from_bits(limit);
    if rx_fp::less(rx_fp::ZERO, limit) {
        rx_fp::min(o, limit)
    } else if rx_fp::less(limit, rx_fp::ZERO) {
        rx_fp::max(o, limit)
    } else {
        o
    }
}

const F1 = u32:0x3f80_0000;
const F2 = u32:0x4000_0000;
const F4 = u32:0x4080_0000;
const MINUS = u32:0x8000_0000;

fn at(x: s24, y: s24) -> GridPoint { GridPoint { x: x * s24:256, y: y * s24:256 } }

fn f(v: u32) -> F32 { rx_fp::from_bits(v) }

fn values(p: Plane) -> u32[3] { map([p.a, p.b, p.c], rx_fp::bits_of) }

#[test]
fn plane_test() {
    // 1 at (0, 0), 3 at (8, 0), 2 at (0, 8), first pixel (2, 4): A = 1/4, B = 1/8.
    let v = GridPoint[3]:[at(s24:0, s24:0), at(s24:8, s24:0), at(s24:0, s24:8)];
    let base = plane_base(v, s32:2, s32:4);
    let p = make_plane(base, [f(F1), f(u32:0x4040_0000), f(F2)]);
    // C = 1 + 2.5 / 4 + 4.5 / 8 = 2.1875
    assert_eq(values(p), [u32:0x3e80_0000, u32:0x3e00_0000, u32:0x400c_0000]);
    // The other orientation gives the same bits.
    let turned = plane_base([v[0], v[2], v[1]], s32:2, s32:4);
    assert_eq(make_plane(turned, [f(F1), f(F2), f(u32:0x4040_0000)]), p);
    // Pixel (3, 2) from the first: 2.1875 + 0.75 + 0.25.
    assert_eq(
        rx_fp::bits_of(at_position(p, s32:3, s32:2, rx_coverage::PIXEL_CENTER)), u32:0x404c_0000);
    // Sample 1 of 4 is (3/8, -1/8) from the centre: 3/32 - 1/64 = 5/64.
    let inside = rx_coverage::sample_offset(u3:4, u2:1);
    assert_eq(rx_fp::bits_of(offset_from_center(p, inside)), u32:0x3da0_0000);
    assert_eq(rx_fp::bits_of(at_position(p, s32:3, s32:2, inside)), u32:0x4051_0000);
    assert_eq(at_position(p, s32:0, s32:0, rx_coverage::PIXEL_CENTER), p.c);
}

#[test]
fn rounding_order_test() {
    // A slope of 1/3 at i = 3: 0x3eaaaaab * 3 is a tie between 1 and 1 + 2^-23, and goes
    // to 1.
    let p = Plane { a: f(u32:0x3eaa_aaab), b: rx_fp::ZERO, c: rx_fp::ZERO };
    assert_eq(rx_fp::bits_of(at_position(p, s32:3, s32:7, rx_coverage::PIXEL_CENTER)), F1);
    // The product is rounded before C is added: 3 * 0x3eaaaaab - 1 is 0, not 2^-25.
    let p = Plane { c: f(MINUS | F1), ..p };
    assert_eq(at_position(p, s32:3, s32:0, rx_coverage::PIXEL_CENTER), rx_fp::ZERO);

    // Sample 3 of 4 is at +1/8: a sample goes into i, 3.125 / 3 with one rounding.  The
    // value at the centre plus the offset would be 0x3f855555.
    let p = Plane { c: rx_fp::ZERO, ..p };
    let inside = rx_coverage::sample_offset(u3:4, u2:3);
    assert_eq(rx_fp::bits_of(at_position(p, s32:3, s32:0, inside)), u32:0x3f85_5556);
}

#[test]
fn barycentrics_test() {
    // 1/w = 1/2, b0/w = 1/8, b1/w = 1/4.
    let b = barycentrics(f(u32:0x3f00_0000), f(u32:0x3e00_0000), f(u32:0x3e80_0000));
    assert_eq(map(b, rx_fp::bits_of), [u32:0x3e80_0000, u32:0x3f00_0000, u32:0x3e80_0000]);
    // w = 3, b0 = b1 = 1/3 with rounding: 0x3de38e39 = 1/9.
    let third = f(u32:0x3eaa_aaab);
    let b = barycentrics(third, f(u32:0x3de3_8e39), f(u32:0x3de3_8e39));
    assert_eq(rx_fp::bits_of(b[0]), u32:0x3eaa_aaab);
    // (1 - b0) - b1 = 0x3f2aaaaa - 0x3eaaaaab = 1/3 - 2^-25 - ...
    assert_eq(rx_fp::bits_of(b[2]), u32:0x3eaa_aaa9);
}

fn bias_of(format: BiasFormat, z: u32, constant: u32, slope: u32, limit: u32) -> u32 {
    let plane = Plane { a: f(u32:0x3e00_0000), b: f(MINUS | u32:0x3e80_0000), c: rx_fp::ZERO };
    rx_fp::bits_of(
        depth_bias(plane, [f(z), rx_fp::ZERO, rx_fp::ZERO], format, constant, slope, limit))
}

#[test]
fn depth_bias_test() {
    // The slope is 1/4, the larger of the two.
    assert_eq(bias_of(BiasFormat::D16, F1, u32:0, F2, u32:0), u32:0x3f00_0000);
    assert_eq(bias_of(BiasFormat::D16, F1, F1, u32:0, u32:0), u32:0x3780_0000);
    assert_eq(bias_of(BiasFormat::D24, F1, F1, u32:0, u32:0), u32:0x3380_0000);
    // Float: 2^-23 at 1, 2^-24 at 0.75, and nothing for a triangle at 0.
    assert_eq(bias_of(BiasFormat::D32, F1, F1, u32:0, u32:0), u32:0x3400_0000);
    assert_eq(bias_of(BiasFormat::D32, MINUS | u32:0x3f40_0000, F1, u32:0, u32:0), u32:0x3380_0000);
    assert_eq(bias_of(BiasFormat::D32, u32:0, F1, u32:0, u32:0), u32:0);
    // Clamps.
    let quarter = u32:0x3e80_0000;
    assert_eq(bias_of(BiasFormat::D16, F1, u32:0, F2, quarter), quarter);
    assert_eq(bias_of(BiasFormat::D16, F1, u32:0, F2, MINUS | quarter), u32:0x3f00_0000);
    assert_eq(bias_of(BiasFormat::D16, F1, u32:0, MINUS | F2, MINUS | quarter), MINUS | quarter);
    assert_eq(bias_of(BiasFormat::D16, F1, u32:0, MINUS | F4, quarter), MINUS | F1);
}
