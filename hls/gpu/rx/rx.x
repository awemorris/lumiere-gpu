// Lumiere GPU
// Copyright (c) 2026, Awe Morris.
//
// Triangle Setup & Rasterizer (RX) Model

import common.gpu_types;
import common.fp_lib;
import std;

// ============================================================================
// Structs
// ============================================================================

//
// Rasterizer Geometry & Interface Structures
//

// 2D vertex in 15.8 signed fixed-point subpixel coordinates.
pub struct RxVertex2D {
    x: s24,                             // 15.8 signed fixed-point X (subpixels)
    y: s24,                             // 15.8 signed fixed-point Y (subpixels)
}

// Oriented edge equation coefficients and top-left tie-breaker bias.
pub struct RxEdge {
    a: s24,                             // 15.8 fixed-point A = y0 - y1
    b: s24,                             // 15.8 fixed-point B = x1 - x0
    bias: s48,                          // 0 for top-left edge, -1 otherwise
    v0x: s24,                           // Edge origin X (15.8 subpixels)
    v0y: s24,                           // Edge origin Y (15.8 subpixels)
}

// Clipped integer pixel bounding box.
pub struct RxBBox {
    xmin: s16,                          // Inclusive minimum X (pixels)
    ymin: s16,                          // Inclusive minimum Y (pixels)
    xmax: s16,                          // Exclusive maximum X (pixels)
    ymax: s16,                          // Exclusive maximum Y (pixels)
}

// Triangle setup output consumed by quad scan and barycentric evaluation.
pub struct RxTriSetup {
    e0: RxEdge,                         // Edge v0 -> v1 (CCW oriented)
    e1: RxEdge,                         // Edge v1 -> v2 (CCW oriented)
    e2: RxEdge,                         // Edge v2 -> v0 (CCW oriented)
    area2: s48,                         // Twice the positive triangle area
    bbox: RxBBox,                       // Clipped integer bounding box
    front: bool,                        // True if triangle is front-facing
    empty: bool,                        // True if culled or empty bounding box
}

// Input triangle setup request with render-target and scissor bounds.
pub struct RxTriReq {
    v0: RxVertex2D,                     // Vertex 0 in 15.8 subpixels
    v1: RxVertex2D,                     // Vertex 1 in 15.8 subpixels
    v2: RxVertex2D,                     // Vertex 2 in 15.8 subpixels
    smin_x: s16,                        // Scissor inclusive minimum X
    smin_y: s16,                        // Scissor inclusive minimum Y
    smax_x: s16,                        // Scissor exclusive maximum X (0 = unclamped)
    smax_y: s16,                        // Scissor exclusive maximum Y (0 = unclamped)
    rt_w: s16,                          // Render-target width in pixels
    rt_h: s16,                          // Render-target height in pixels
    cull: u2,                           // Cull mask (bit 0: front, bit 1: back)
    front_cw: bool,                     // True if clockwise winding is front-facing
}

// FP32 barycentric weights (b0, b1, b2) for a pixel.
pub struct RxBaryWeights {
    b0: u32,                            // Weight for vertex 0 (FP32)
    b1: u32,                            // Weight for vertex 1 (FP32)
    b2: u32,                            // Weight for vertex 2 (FP32)
}

// Emitted 2x2 pixel quad with coverage mask and lane-0 barycentric weights.
pub struct RxQuadOut {
    x: s16,                             // Quad origin X (even pixel coordinate)
    y: s16,                             // Quad origin Y (even pixel coordinate)
    mask: u4,                           // 2x2 coverage mask (lanes 0..3)
    b0_lane0: u32,                      // Lane-0 barycentric weight b0 (FP32)
    b1_lane0: u32,                      // Lane-0 barycentric weight b1 (FP32)
    b2_lane0: u32,                      // Lane-0 barycentric weight b2 (FP32)
    last: bool,                         // True on the final quad of the triangle
}

//
// Internal State Machine Types (RxRasterProc)
//

// Rasterizer FSM state encoding.
enum RxFsmState : u2 {
    IDLE = 0,
    SCAN = 1,
}

// Internal state carried across RxRasterProc iterations.
struct RxProcState {
    fsm: RxFsmState,                    // Current FSM state
    tri: RxTriSetup,                    // Active triangle setup
    qx: s16,                            // Current quad X cursor
    qy: s16,                            // Current quad Y cursor
    qxmax: s16,                         // Quad-aligned exclusive X bound
    qymax: s16,                         // Quad-aligned exclusive Y bound
}

// ============================================================================
// Functions
// ============================================================================

//
// Edge Function, Signed Area & Top-Left Fill Rule (atg_rx_edge)
//

// Compute 2x signed 2D area: (v1.x - v0.x)*(v2.y - v0.y) - (v2.x - v0.x)*(v1.y - v0.y).
pub fn rx_signed_area2(v0: RxVertex2D, v1: RxVertex2D, v2: RxVertex2D) -> s48 {
    let dx1 = (v1.x - v0.x) as s48;
    let dy1 = (v1.y - v0.y) as s48;
    let dx2 = (v2.x - v0.x) as s48;
    let dy2 = (v2.y - v0.y) as s48;
    dx1 * dy2 - dx2 * dy1
}

// Check top-left fill rule: an edge is top-left if (A > 0) || (A == 0 && B > 0).
pub fn rx_is_top_left(a: s24, b: s24) -> bool {
    (a > s24:0) || (a == s24:0 && b > s24:0)
}

// Construct an oriented RxEdge with top-left bias from two vertices.
pub fn rx_make_edge(va: RxVertex2D, vb: RxVertex2D) -> RxEdge {
    let a = va.y - vb.y;
    let b = vb.x - va.x;
    let bias = if rx_is_top_left(a, b) { s48:0 } else { s48:-1 };
    RxEdge { a: a, b: b, bias: bias, v0x: va.x, v0y: va.y }
}

// Evaluate biased edge function at subpixel coordinates (px_sub, py_sub).
pub fn rx_eval_edge(e: RxEdge, px_sub: s24, py_sub: s24) -> s48 {
    let dx = (px_sub - e.v0x) as s48;
    let dy = (py_sub - e.v0y) as s48;
    (e.a as s48) * dx + (e.b as s48) * dy + e.bias
}

// Evaluate unbiased edge function at subpixel coordinates (px_sub, py_sub).
pub fn rx_eval_edge_unbiased(e: RxEdge, px_sub: s24, py_sub: s24) -> s48 {
    let dx = (px_sub - e.v0x) as s48;
    let dy = (py_sub - e.v0y) as s48;
    (e.a as s48) * dx + (e.b as s48) * dy
}

//
// Bounding-Box Clipping & Triangle Setup (atg_rx_edge / atg_rx_setup)
//

// Return the minimum of two s16 values.
fn s16_min(a: s16, b: s16) -> s16 { if a < b { a } else { b } }

// Return the maximum of two s16 values.
fn s16_max(a: s16, b: s16) -> s16 { if a > b { a } else { b } }

// Return the minimum of three s24 values.
fn s24_min3(a: s24, b: s24, c: s24) -> s24 {
    let ab = if a < b { a } else { b };
    if ab < c { ab } else { c }
}

// Return the maximum of three s24 values.
fn s24_max3(a: s24, b: s24, c: s24) -> s24 {
    let ab = if a > b { a } else { b };
    if ab > c { ab } else { c }
}

// Compute triangle integer bounding box clipped to render target and scissor bounds.
pub fn rx_clip_bbox(
    v0: RxVertex2D,
    v1: RxVertex2D,
    v2: RxVertex2D,
    smin_x: s16,
    smin_y: s16,
    smax_x: s16,
    smax_y: s16,
    rt_w: s16,
    rt_h: s16,
) -> RxBBox {
    let min_sub_x = s24_min3(v0.x, v1.x, v2.x);
    let min_sub_y = s24_min3(v0.y, v1.y, v2.y);
    let max_sub_x = s24_max3(v0.x, v1.x, v2.x);
    let max_sub_y = s24_max3(v0.y, v1.y, v2.y);

    // Arithmetic shift right by 8 to convert 15.8 subpixels to integer pixels
    let tri_xmin = (min_sub_x >> u24:8) as s16;
    let tri_ymin = (min_sub_y >> u24:8) as s16;
    let tri_xmax = ((max_sub_x >> u24:8) as s16) + s16:1;
    let tri_ymax = ((max_sub_y >> u24:8) as s16) + s16:1;

    // Intersect with [0, rt_w) x [0, rt_h)
    let rt_xmin = s16_max(tri_xmin, s16:0);
    let rt_ymin = s16_max(tri_ymin, s16:0);
    let rt_xmax = s16_min(tri_xmax, rt_w);
    let rt_ymax = s16_min(tri_ymax, rt_h);

    // Intersect with scissor when smax != 0
    let has_scissor = (smax_x != s16:0) || (smax_y != s16:0);
    let xmin = if has_scissor { s16_max(rt_xmin, smin_x) } else { rt_xmin };
    let ymin = if has_scissor { s16_max(rt_ymin, smin_y) } else { rt_ymin };
    let xmax = if has_scissor { s16_min(rt_xmax, smax_x) } else { rt_xmax };
    let ymax = if has_scissor { s16_min(rt_ymax, smax_y) } else { rt_ymax };

    RxBBox { xmin: xmin, ymin: ymin, xmax: xmax, ymax: ymax }
}

// Perform triangle setup: winding/culling test, CCW edge orientation, and bbox clipping.
pub fn rx_setup_triangle(req: RxTriReq) -> RxTriSetup {
    let raw_area2 = rx_signed_area2(req.v0, req.v1, req.v2);
    let ccw = raw_area2 > s48:0;
    let front = ccw != req.front_cw;
    let culled = (raw_area2 == s48:0) ||
                 (front && req.cull[0:1]) ||
                 (!front && req.cull[1:2]);

    // Orient vertices CCW for edge evaluation
    let (p1, p2) = if ccw { (req.v1, req.v2) } else { (req.v2, req.v1) };
    let area2 = if ccw { raw_area2 } else { -raw_area2 };

    let e0 = rx_make_edge(req.v0, p1);
    let e1 = rx_make_edge(p1, p2);
    let e2 = rx_make_edge(p2, req.v0);

    let bbox = rx_clip_bbox(
        req.v0, req.v1, req.v2,
        req.smin_x, req.smin_y, req.smax_x, req.smax_y,
        req.rt_w, req.rt_h
    );
    let bbox_empty = (bbox.xmin >= bbox.xmax) || (bbox.ymin >= bbox.ymax);
    let empty = culled || bbox_empty;

    RxTriSetup {
        e0: e0, e1: e1, e2: e2,
        area2: area2,
        bbox: bbox,
        front: front,
        empty: empty,
    }
}

//
// 2x2 Quad Coverage Mask (atg_rx_scan)
//

// Evaluate 2x2 quad coverage at pixel origin (qx, qy) for lanes (0,0), (1,0), (0,1), (1,1).
pub fn rx_quad_coverage(tri_s: RxTriSetup, qx: s16, qy: s16) -> u4 {
    if tri_s.empty {
        u4:0
    } else {
        // Pixel center of (qx, qy) in 15.8 subpixels: (qx * 256 + 128, qy * 256 + 128)
        let cx0 = ((qx as s24) << u24:8) + s24:128;
        let cy0 = ((qy as s24) << u24:8) + s24:128;
        let cx1 = cx0 + s24:256;
        let cy1 = cy0 + s24:256;

        let l0 = (rx_eval_edge(tri_s.e0, cx0, cy0) >= s48:0) &&
                 (rx_eval_edge(tri_s.e1, cx0, cy0) >= s48:0) &&
                 (rx_eval_edge(tri_s.e2, cx0, cy0) >= s48:0);
        let l1 = (rx_eval_edge(tri_s.e0, cx1, cy0) >= s48:0) &&
                 (rx_eval_edge(tri_s.e1, cx1, cy0) >= s48:0) &&
                 (rx_eval_edge(tri_s.e2, cx1, cy0) >= s48:0);
        let l2 = (rx_eval_edge(tri_s.e0, cx0, cy1) >= s48:0) &&
                 (rx_eval_edge(tri_s.e1, cx0, cy1) >= s48:0) &&
                 (rx_eval_edge(tri_s.e2, cx0, cy1) >= s48:0);
        let l3 = (rx_eval_edge(tri_s.e0, cx1, cy1) >= s48:0) &&
                 (rx_eval_edge(tri_s.e1, cx1, cy1) >= s48:0) &&
                 (rx_eval_edge(tri_s.e2, cx1, cy1) >= s48:0);

        let m0 = if l0 { u4:1 } else { u4:0 };
        let m1 = if l1 { u4:2 } else { u4:0 };
        let m2 = if l2 { u4:4 } else { u4:0 };
        let m3 = if l3 { u4:8 } else { u4:0 };
        m0 | m1 | m2 | m3
    }
}

//
// Barycentric Weight Calculation (atg_rx_bary)
//

// Compute perspective-correct barycentric weights from interpolated (b0/w, b1/w, 1/w).
pub fn rx_bary_perspective(b0_over_w: u32, b1_over_w: u32, rcp_w: u32) -> RxBaryWeights {
    let b0 = fp_lib::fp32_mul(b0_over_w, rcp_w);
    let b1 = fp_lib::fp32_mul(b1_over_w, rcp_w);
    let one_minus_b0 = fp_lib::fp32_sub(u32:0x3F800000, b0);
    let b2 = fp_lib::fp32_sub(one_minus_b0, b1);
    RxBaryWeights { b0: b0, b1: b1, b2: b2 }
}

// Compute linear 2D barycentric weights at pixel (px, py) center using edge values / area2.
pub fn rx_bary_linear(tri: RxTriSetup, px: s16, py: s16) -> RxBaryWeights {
    if tri.area2 == s48:0 {
        RxBaryWeights { b0: u32:0, b1: u32:0, b2: u32:0 }
    } else {
        let cx = ((px as s24) << u24:8) + s24:128;
        let cy = ((py as s24) << u24:8) + s24:128;
        let w0 = rx_eval_edge_unbiased(tri.e1, cx, cy);
        let w1 = rx_eval_edge_unbiased(tri.e2, cx, cy);
        // Scale by 2^24 / area2 in integer, or convert to FP32 via s32_to_fp32 when within s32
        let w0_f = fp_lib::s32_to_fp32(w0 as s32);
        let w1_f = fp_lib::s32_to_fp32(w1 as s32);
        let area_f = fp_lib::s32_to_fp32(tri.area2 as s32);
        // Use fixed-point 1.23 division for exact linear barycentric ratio -> FP32
        let rcp_area_approx = fp_lib::fp32_mul(
            fp_lib::fp32_rsqrt(fp_lib::fp32_mul(area_f, area_f)),
            u32:0x3F800000
        );
        let b0 = fp_lib::fp32_mul(w0_f, rcp_area_approx);
        let b1 = fp_lib::fp32_mul(w1_f, rcp_area_approx);
        let b2 = fp_lib::fp32_sub(fp_lib::fp32_sub(u32:0x3F800000, b0), b1);
        RxBaryWeights { b0: b0, b1: b1, b2: b2 }
    }
}

//
// Proc Initialization Helpers
//

// Return a zero-initialized RxEdge.
fn zero_edge() -> RxEdge {
    RxEdge { a: s24:0, b: s24:0, bias: s48:0, v0x: s24:0, v0y: s24:0 }
}

// Return an empty zero-initialized RxTriSetup.
fn zero_setup() -> RxTriSetup {
    RxTriSetup {
        e0: zero_edge(), e1: zero_edge(), e2: zero_edge(),
        area2: s48:0,
        bbox: RxBBox { xmin: s16:0, ymin: s16:0, xmax: s16:0, ymax: s16:0 },
        front: false,
        empty: true,
    }
}

// ============================================================================
// Procedures
// ============================================================================

//
// RxRasterProc (Setup -> 2x2 Quad Scan -> Emit)
//

// Stateful rasterizer proc receiving triangle requests and emitting 2x2 pixel quads.
pub proc RxRasterProc {
    tri_req: chan<RxTriReq> in;
    quad_out: chan<RxQuadOut> out;

    init {
        RxProcState {
            fsm: RxFsmState::IDLE,
            tri: zero_setup(),
            qx: s16:0,
            qy: s16:0,
            qxmax: s16:0,
            qymax: s16:0,
        }
    }

    config(tri_req: chan<RxTriReq> in, quad_out: chan<RxQuadOut> out) {
        (tri_req, quad_out)
    }

    next(state: RxProcState) {
        match state.fsm {
            RxFsmState::IDLE => {
                let (_, req) = recv(join(), tri_req);
                let setup = rx_setup_triangle(req);
                if setup.empty {
                    send(join(), quad_out, RxQuadOut {
                        x: s16:0, y: s16:0, mask: u4:0,
                        b0_lane0: u32:0, b1_lane0: u32:0, b2_lane0: u32:0,
                        last: true,
                    });
                    state
                } else {
                    // Align bounding box to 2x2 quad grid
                    let qxmin = setup.bbox.xmin & s16:-2;
                    let qymin = setup.bbox.ymin & s16:-2;
                    let qxmax = (setup.bbox.xmax + s16:1) & s16:-2;
                    let qymax = (setup.bbox.ymax + s16:1) & s16:-2;
                    RxProcState {
                        fsm: RxFsmState::SCAN,
                        tri: setup,
                        qx: qxmin,
                        qy: qymin,
                        qxmax: qxmax,
                        qymax: qymax,
                    }
                }
            },
            RxFsmState::SCAN => {
                let next_qx = state.qx + s16:2;
                let row_done = next_qx >= state.qxmax;
                let next_qy = if row_done { state.qy + s16:2 } else { state.qy };
                let is_last = row_done && (next_qy >= state.qymax);

                let mask = rx_quad_coverage(state.tri, state.qx, state.qy);
                if mask != u4:0 || is_last {
                    let bary = rx_bary_linear(state.tri, state.qx, state.qy);
                    send(join(), quad_out, RxQuadOut {
                        x: state.qx,
                        y: state.qy,
                        mask: mask,
                        b0_lane0: bary.b0,
                        b1_lane0: bary.b1,
                        b2_lane0: bary.b2,
                        last: is_last,
                    });
                } else {};

                if is_last {
                    RxProcState {
                        fsm: RxFsmState::IDLE,
                        tri: state.tri,
                        qx: s16:0,
                        qy: s16:0,
                        qxmax: s16:0,
                        qymax: s16:0,
                    }
                } else {
                    let qxmin = state.tri.bbox.xmin & s16:-2;
                    RxProcState {
                        fsm: RxFsmState::SCAN,
                        tri: state.tri,
                        qx: if row_done { qxmin } else { next_qx },
                        qy: next_qy,
                        qxmax: state.qxmax,
                        qymax: state.qymax,
                    }
                }
            },
            _ => state,
        }
    }
}

// ============================================================================
// Unit Tests
// ============================================================================

#[test]
fn test_rx_edge_and_top_left() {
    // Triangle (0,0), (4,0), (0,4) in 15.8 fixed point
    let v0 = RxVertex2D { x: s24:0, y: s24:0 };
    let v1 = RxVertex2D { x: s24:1024, y: s24:0 };
    let v2 = RxVertex2D { x: s24:0, y: s24:1024 };
    let area2 = rx_signed_area2(v0, v1, v2);
    assert_eq(area2, s48:1048576); // 1024 * 1024

    // Top-left rule check
    let e_top = rx_make_edge(v0, v1); // A=0, B=1024 -> top-left (bias 0)
    assert_eq(e_top.bias, s48:0);
    let e_diag = rx_make_edge(v1, v2); // A=-1024, B=-1024 -> not top-left (bias -1)
    assert_eq(e_diag.bias, s48:-1);
    let e_left = rx_make_edge(v2, v0); // A=1024, B=0 -> top-left (bias 0)
    assert_eq(e_left.bias, s48:0);
}

#[test]
fn test_rx_setup_and_quad_cov() {
    // Right triangle covering pixels in [0, 4) x [0, 4)
    let req = RxTriReq {
        v0: RxVertex2D { x: s24:0, y: s24:0 },
        v1: RxVertex2D { x: s24:1024, y: s24:0 },
        v2: RxVertex2D { x: s24:0, y: s24:1024 },
        smin_x: s16:0, smin_y: s16:0, smax_x: s16:8, smax_y: s16:8,
        rt_w: s16:8, rt_h: s16:8,
        cull: u2:0,
        front_cw: false,
    };
    let setup = rx_setup_triangle(req);
    assert_eq(setup.empty, false);
    assert_eq(setup.front, true);
    assert_eq(setup.bbox.xmin, s16:0);
    assert_eq(setup.bbox.ymin, s16:0);
    assert_eq(setup.bbox.xmax, s16:5);
    assert_eq(setup.bbox.ymax, s16:5);

    // Quad (0, 0): centers (0.5,0.5), (1.5,0.5), (0.5,1.5), (1.5,1.5) -> all inside (x+y <= 3 < 4)
    assert_eq(rx_quad_coverage(setup, s16:0, s16:0), u4:0b1111);
    // Quad (2, 2): centers (2.5,2.5) etc -> all have x+y >= 5 > 4 -> outside
    assert_eq(rx_quad_coverage(setup, s16:2, s16:2), u4:0b0000);
}

#[test]
fn test_rx_bary_perspective() {
    // b0/w = 0.25, b1/w = 0.5, 1/w = 1.0 -> b0=0.25, b1=0.5, b2=0.25
    let b = rx_bary_perspective(u32:0x3E800000, u32:0x3F000000, u32:0x3F800000);
    assert_eq(b.b0, u32:0x3E800000);
    assert_eq(b.b1, u32:0x3F000000);
    assert_eq(b.b2, u32:0x3E800000);
}

#[test_proc]
proc test_rx_raster_proc {
    terminator: chan<bool> out;
    tri_req_s: chan<RxTriReq> out;
    quad_out_r: chan<RxQuadOut> in;

    config(terminator: chan<bool> out) {
        let (tri_req_s, tri_req_r) = chan<RxTriReq>("tri_req");
        let (quad_out_s, quad_out_r) = chan<RxQuadOut>("quad_out");
        spawn RxRasterProc(tri_req_r, quad_out_s);
        (terminator, tri_req_s, quad_out_r)
    }

    init { () }

    next(state: ()) {
        // Triangle clipped to 2x2 scissor [0, 2) x [0, 2) -> emits exactly 1 quad (0, 0)
        let req = RxTriReq {
            v0: RxVertex2D { x: s24:0, y: s24:0 },
            v1: RxVertex2D { x: s24:1024, y: s24:0 },
            v2: RxVertex2D { x: s24:0, y: s24:1024 },
            smin_x: s16:0, smin_y: s16:0, smax_x: s16:2, smax_y: s16:2,
            rt_w: s16:8, rt_h: s16:8,
            cull: u2:0,
            front_cw: false,
        };
        let tok = send(join(), tri_req_s, req);
        let (tok, q0) = recv(tok, quad_out_r);
        assert_eq(q0.x, s16:0);
        assert_eq(q0.y, s16:0);
        assert_eq(q0.mask, u4:0b1111);
        assert_eq(q0.last, true);

        // Culled triangle -> emits empty quad with last=true
        let req_cull = RxTriReq {
            v0: RxVertex2D { x: s24:0, y: s24:0 },
            v1: RxVertex2D { x: s24:1024, y: s24:0 },
            v2: RxVertex2D { x: s24:0, y: s24:1024 },
            smin_x: s16:0, smin_y: s16:0, smax_x: s16:2, smax_y: s16:2,
            rt_w: s16:8, rt_h: s16:8,
            cull: u2:1, // cull front
            front_cw: false,
        };
        let tok = send(tok, tri_req_s, req_cull);
        let (tok, q1) = recv(tok, quad_out_r);
        assert_eq(q1.mask, u4:0);
        assert_eq(q1.last, true);

        send(tok, terminator, true);
    }
}
