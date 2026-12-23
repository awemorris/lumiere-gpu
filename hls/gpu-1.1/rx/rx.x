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
    swapped: bool,                      // True if v1/v2 were swapped for CCW orientation
    empty: bool,                        // True if culled or empty bounding box
}

// Input triangle setup request with render-target and scissor bounds.
pub struct RxTriReq {
    v0: RxVertex2D,                     // Vertex 0 in 15.8 subpixels
    v1: RxVertex2D,                     // Vertex 1 in 15.8 subpixels
    v2: RxVertex2D,                     // Vertex 2 in 15.8 subpixels
    smin_x: s16,                        // Scissor inclusive minimum X
    smin_y: s16,                        // Scissor inclusive minimum Y
    smax_x: s16,                        // Scissor exclusive maximum X (0 = empty scissor)
    smax_y: s16,                        // Scissor exclusive maximum Y (0 = empty scissor)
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
    IDLE = 0,                           // Waiting for next RxTriReq
    SCAN = 1,                           // Scanning 2x2 quads inside bounding box
}

//
// GHCI 1.1 Multi-Viewport/Scissor, Dynamic Raster & Layered Rendering Structures
//

// Single viewport entry (6 dwords in CMD_SET_VIEWPORT 0x24).
pub struct RxViewport {
    x: u32,                             // Viewport origin X (FP32)
    y: u32,                             // Viewport origin Y (FP32)
    width: u32,                         // Viewport width (FP32)
    height: u32,                        // Viewport height (FP32)
    min_depth: u32,                     // Minimum depth (FP32)
    max_depth: u32,                     // Maximum depth (FP32)
}

// Single scissor rectangle (4 dwords in CMD_SET_SCISSOR 0x25).
pub struct RxScissor {
    smin_x: s16,                        // Scissor inclusive minimum X
    smin_y: s16,                        // Scissor inclusive minimum Y
    smax_x: s16,                        // Scissor exclusive maximum X
    smax_y: s16,                        // Scissor exclusive maximum Y
}

// Dynamic rasterizer, multi-viewport, and multi-scissor state (0x11, 0x16, 0x24, 0x25).
pub struct RxDynamicState {
    viewports: RxViewport[16],          // Viewport table [0..15]
    scissors: RxScissor[16],            // Scissor table [0..15]
    viewport_count: u5,                 // Active viewport count (1..16)
    scissor_count: u5,                  // Active scissor count (1..16)
    cull_mode: u2,                      // Dynamic cull mask (bit 0: front, bit 1: back)
    front_face_cw: bool,                // Dynamic front face (true = CW)
    depth_bias_en: bool,                // Dynamic depth bias enable
    rasterizer_discard_en: bool,        // Dynamic rasterizer discard enable
    cull_override: bool,                // Override PSO cull_mode
    front_override: bool,               // Override PSO front_face
    depth_bias_override: bool,          // Override PSO depth_bias_enable
    discard_override: bool,             // Override PSO rasterizer_discard_enable
}

// Internal state carried across RxRasterProc iterations.
struct RxProcState {
    fsm: RxFsmState,                    // Current FSM state
    tri: RxTriSetup,                    // Active triangle setup
    dyn_state: RxDynamicState,          // Persisted GHCI 1.1 dynamic raster/scissor state
    has_dyn: bool,                      // True once dyn_in has supplied dynamic overrides
    rcp_area: u32,                      // Precomputed 1 / area2 (FP32) from setup
    qx: s16,                            // Current quad X cursor
    qy: s16,                            // Current quad Y cursor
    qxmax: s16,                         // Quad-aligned exclusive X bound
    qymax: s16,                         // Quad-aligned exclusive Y bound
}

// Layer validation result for layered rendering (GHCI 1.1 LAYER 0x005).
pub struct RxLayerCheck {
    layer: u16,                         // Resolved framebuffer layer index
    discard: bool,                      // True if L >= rp_layers (primitive discarded)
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

    // Always intersect with scissor [smin, smax); empty (0,0,0,0) discards all pixels (§7.3 0x25)
    let xmin = s16_max(rt_xmin, smin_x);
    let ymin = s16_max(rt_ymin, smin_y);
    let xmax = s16_min(rt_xmax, smax_x);
    let ymax = s16_min(rt_ymax, smax_y);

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
        swapped: !ccw,
        empty: empty,
    }
}

//
// GHCI 1.1 Multi-Viewport/Scissor, Dynamic Raster, Tess Domain Origin & Layering
//

// Return default-initialized RxDynamicState.
pub fn rx_init_dynamic_state() -> RxDynamicState {
    let z_vp = RxViewport {
        x: u32:0, y: u32:0, width: u32:0, height: u32:0,
        min_depth: u32:0, max_depth: u32:0x3F800000,
    };
    let z_sc = RxScissor { smin_x: s16:0, smin_y: s16:0, smax_x: s16:0, smax_y: s16:0 };
    RxDynamicState {
        viewports: RxViewport[16]:[z_vp, ...],
        scissors: RxScissor[16]:[z_sc, ...],
        viewport_count: u5:1,
        scissor_count: u5:1,
        cull_mode: u2:0,
        front_face_cw: false,
        depth_bias_en: false,
        rasterizer_discard_en: false,
        cull_override: false,
        front_override: false,
        depth_bias_override: false,
        discard_override: false,
    }
}

// Apply CMD_SET_DYNAMIC_STATE 0x11 (RASTER_EXT) with explicit EDS enable gate.
pub fn rx_apply_dyn_raster_ext_cfg(
    st: RxDynamicState,
    update_mask: u4,
    values: u32,
    enable_eds: bool,
) -> RxDynamicState {
    if !enable_eds {
        st
    } else {
        let u_cull = update_mask[0:1] == u1:1;
        let u_front = update_mask[1:2] == u1:1;
        let u_disc = update_mask[2:3] == u1:1;
        let u_bias = update_mask[3:4] == u1:1;
        RxDynamicState {
            cull_mode: if u_cull { values[0:2] } else { st.cull_mode },
            front_face_cw: if u_front { values[2:3] == u1:1 } else { st.front_face_cw },
            depth_bias_en: if u_bias { values[5:6] == u1:1 } else { st.depth_bias_en },
            rasterizer_discard_en: if u_disc { values[14:15] == u1:1 } else { st.rasterizer_discard_en },
            cull_override: if u_cull { true } else { st.cull_override },
            front_override: if u_front { true } else { st.front_override },
            depth_bias_override: if u_bias { true } else { st.depth_bias_override },
            discard_override: if u_disc { true } else { st.discard_override },
            ..st
        }
    }
}

// Apply CMD_SET_DYNAMIC_STATE 0x11 (RASTER_EXT) to RxDynamicState.
pub fn rx_apply_dyn_raster_ext(
    st: RxDynamicState,
    update_mask: u4,
    values: u32,
) -> RxDynamicState {
    rx_apply_dyn_raster_ext_cfg(st, update_mask, values, gpu_types::CFG_ENABLE_EDS)
}

// Compute effective target layer when Multiview (view_mask != 0) overrides shader LAYER export.
pub fn rx_effective_layer(
    shader_layer: u32,
    view_mask: u32,
    active_view: u5,
    cap_multiview: bool,
) -> u32 {
    if cap_multiview && gpu_types::CFG_ENABLE_MULTIVIEW && view_mask != u32:0 {
        active_view as u32
    } else {
        shader_layer
    }
}

// Select active viewport and scissor index clamped to max_viewports.
pub fn rx_select_vp_sc_cfg(
    st: RxDynamicState,
    vp_idx: u32,
    max_viewports: u5,
) -> (RxViewport, RxScissor) {
    let eff_vp_cnt = if st.viewport_count > max_viewports { max_viewports } else { st.viewport_count };
    let eff_sc_cnt = if st.scissor_count > max_viewports { max_viewports } else { st.scissor_count };
    let v_i = if vp_idx < (eff_vp_cnt as u32) { vp_idx as u4 } else { u4:0 };
    let s_i = if vp_idx < (eff_sc_cnt as u32) { vp_idx as u4 } else { u4:0 };
    (st.viewports[v_i], st.scissors[s_i])
}

// Select active viewport and scissor index (clamping out-of-range index to 0).
pub fn rx_select_vp_sc(st: RxDynamicState, vp_idx: u32) -> (RxViewport, RxScissor) {
    rx_select_vp_sc_cfg(st, vp_idx, gpu_types::CFG_MAX_VIEWPORTS)
}

// Adjust tessellation V coordinate for tess_state_ext.domain_origin (1 = LOWER_LEFT -> 1.0 - v).
pub fn rx_tess_domain_v(v_fp32: u32, domain_origin: u1) -> u32 {
    if domain_origin == u1:1 { fp_lib::fp32_sub(u32:0x3F800000, v_fp32) } else { v_fp32 }
}

// Check shader LAYER (0x005) output against RenderPass layers and max_fb_layers.
pub fn rx_check_layer_cfg(layer: u32, rp_layers: u16, max_fb_layers: u16) -> RxLayerCheck {
    let eff_layers = if rp_layers > max_fb_layers { max_fb_layers } else { rp_layers };
    if eff_layers == u16:0 || layer >= (eff_layers as u32) {
        RxLayerCheck { layer: u16:0, discard: true }
    } else {
        RxLayerCheck { layer: layer as u16, discard: false }
    }
}

// Check shader LAYER (0x005) output against RenderPass layers; discard if L >= rp_layers.
pub fn rx_check_layer(layer: u32, rp_layers: u16) -> RxLayerCheck {
    rx_check_layer_cfg(layer, rp_layers, gpu_types::CFG_MAX_FB_LAYERS)
}

// Perform triangle setup with GHCI 1.1 dynamic raster state and explicit config gates.
pub fn rx_setup_triangle_ext_cfg(
    req: RxTriReq,
    dyn_st: RxDynamicState,
    vp_idx: u32,
    layer: u32,
    rp_layers: u16,
    pso_discard: bool,
    enable_eds: bool,
    max_viewports: u5,
    max_fb_layers: u16,
) -> RxTriSetup {
    let (_, sc) = rx_select_vp_sc_cfg(dyn_st, vp_idx, max_viewports);
    let lchk = rx_check_layer_cfg(layer, rp_layers, max_fb_layers);
    let eff_cull = if enable_eds && dyn_st.cull_override { dyn_st.cull_mode } else { req.cull };
    let eff_front_cw = if enable_eds && dyn_st.front_override { dyn_st.front_face_cw } else { req.front_cw };
    let eff_discard = if enable_eds && dyn_st.discard_override { dyn_st.rasterizer_discard_en } else { pso_discard };

    let eff_req = RxTriReq {
        smin_x: sc.smin_x,
        smin_y: sc.smin_y,
        smax_x: sc.smax_x,
        smax_y: sc.smax_y,
        cull: eff_cull,
        front_cw: eff_front_cw,
        ..req
    };
    let base = rx_setup_triangle(eff_req);
    RxTriSetup {
        empty: base.empty || eff_discard || lchk.discard,
        ..base
    }
}

// Perform triangle setup with GHCI 1.1 dynamic raster state, scissor index, and layer check.
pub fn rx_setup_triangle_ext(
    req: RxTriReq,
    dyn_st: RxDynamicState,
    vp_idx: u32,
    layer: u32,
    rp_layers: u16,
    pso_discard: bool,
) -> RxTriSetup {
    rx_setup_triangle_ext_cfg(
        req, dyn_st, vp_idx, layer, rp_layers, pso_discard,
        gpu_types::CFG_ENABLE_EDS, gpu_types::CFG_MAX_VIEWPORTS, gpu_types::CFG_MAX_FB_LAYERS,
    )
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

        let in_x0 = (qx >= tri_s.bbox.xmin) && (qx < tri_s.bbox.xmax);
        let in_x1 = ((qx + s16:1) >= tri_s.bbox.xmin) && ((qx + s16:1) < tri_s.bbox.xmax);
        let in_y0 = (qy >= tri_s.bbox.ymin) && (qy < tri_s.bbox.ymax);
        let in_y1 = ((qy + s16:1) >= tri_s.bbox.ymin) && ((qy + s16:1) < tri_s.bbox.ymax);

        let l0 = in_x0 && in_y0 &&
                 (rx_eval_edge(tri_s.e0, cx0, cy0) >= s48:0) &&
                 (rx_eval_edge(tri_s.e1, cx0, cy0) >= s48:0) &&
                 (rx_eval_edge(tri_s.e2, cx0, cy0) >= s48:0);
        let l1 = in_x1 && in_y0 &&
                 (rx_eval_edge(tri_s.e0, cx1, cy0) >= s48:0) &&
                 (rx_eval_edge(tri_s.e1, cx1, cy0) >= s48:0) &&
                 (rx_eval_edge(tri_s.e2, cx1, cy0) >= s48:0);
        let l2 = in_x0 && in_y1 &&
                 (rx_eval_edge(tri_s.e0, cx0, cy1) >= s48:0) &&
                 (rx_eval_edge(tri_s.e1, cx0, cy1) >= s48:0) &&
                 (rx_eval_edge(tri_s.e2, cx0, cy1) >= s48:0);
        let l3 = in_x1 && in_y1 &&
                 (rx_eval_edge(tri_s.e0, cx1, cy1) >= s48:0) &&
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

// Convert a 48-bit signed integer to IEEE-754 FP32 without s32 truncation.
pub fn rx_s48_to_fp32(v: s48) -> u32 {
    if v == s48:0 {
        u32:0
    } else {
        let neg = v < s48:0;
        let mag = (if neg { -v } else { v }) as u48;
        let lz = clz(mag) as u8;
        let msb_pos = u8:47 - lz;
        let norm = mag << (lz as u6);
        let frac = norm[24:47];
        let exp = (u8:127 + msb_pos) as u32;
        let sign = if neg { u32:0x80000000 } else { u32:0 };
        sign | (exp << u32:23) | (frac as u32)
    }
}

// Precompute 1 / area2 in FP32 during triangle setup (avoids per-quad rsqrt in SCAN).
pub fn rx_rcp_area(area2: s48) -> u32 {
    if area2 == s48:0 {
        u32:0
    } else {
        let area_f = rx_s48_to_fp32(area2);
        let area_sq = fp_lib::fp32_mul(area_f, area_f);
        let r0 = fp_lib::fp32_rsqrt(area_sq);
        let half_asq_r0sq = fp_lib::fp32_mul(
            u32:0x3F000000,
            fp_lib::fp32_mul(area_sq, fp_lib::fp32_mul(r0, r0)),
        );
        let rcp_abs = fp_lib::fp32_mul(r0, fp_lib::fp32_sub(u32:0x3FC00000, half_asq_r0sq));
        if area2 < s48:0 { fp_lib::fp32_neg(rcp_abs) } else { rcp_abs }
    }
}

// Evaluate linear barycentric weights using precomputed 1 / area2.
pub fn rx_bary_linear_fast(tri: RxTriSetup, rcp_area: u32, px: s16, py: s16) -> RxBaryWeights {
    if tri.area2 == s48:0 {
        RxBaryWeights { b0: u32:0, b1: u32:0, b2: u32:0 }
    } else {
        let cx = ((px as s24) << u24:8) + s24:128;
        let cy = ((py as s24) << u24:8) + s24:128;
        let w0 = rx_eval_edge_unbiased(tri.e1, cx, cy);
        let w1 = rx_eval_edge_unbiased(tri.e2, cx, cy);
        let w0_f = rx_s48_to_fp32(w0);
        let w1_f = rx_s48_to_fp32(w1);
        let b0 = fp_lib::fp32_mul(w0_f, rcp_area);
        let b1 = fp_lib::fp32_mul(w1_f, rcp_area);
        let b2 = fp_lib::fp32_sub(fp_lib::fp32_sub(u32:0x3F800000, b0), b1);
        if tri.swapped {
            RxBaryWeights { b0: b0, b1: b2, b2: b1 }
        } else {
            RxBaryWeights { b0: b0, b1: b1, b2: b2 }
        }
    }
}

// Evaluate linear barycentric weights at pixel center (px + 0.5, py + 0.5) using s48 edges.
pub fn rx_bary_linear(tri: RxTriSetup, px: s16, py: s16) -> RxBaryWeights {
    rx_bary_linear_fast(tri, rx_rcp_area(tri.area2), px, py)
}

// Evaluate 8x8 coarse tile rejection (atg_rx_coarse, atg1.md §5.3).
pub fn rx_coarse_tile_reject(tri_s: RxTriSetup, tx: s16, ty: s16) -> bool {
    if tri_s.empty {
        true
    } else {
        (tx + s16:8 <= tri_s.bbox.xmin) || (tx >= tri_s.bbox.xmax) ||
        (ty + s16:8 <= tri_s.bbox.ymin) || (ty >= tri_s.bbox.ymax)
    }
}

// Evaluate Early-Z Hi-Z tile cull (atg_rx_hiz; hiz_cull tied 0 in v1 per atg1.md §5.3).
pub fn rx_hiz_cull(tile_min_z: u32, tri_max_z: u32) -> bool {
    (tile_min_z > tri_max_z) && false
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
        swapped: false,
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
    dyn_in: chan<RxDynamicState> in;
    quad_out: chan<RxQuadOut> out;

    init {
        RxProcState {
            fsm: RxFsmState::IDLE,
            tri: zero_setup(),
            dyn_state: rx_init_dynamic_state(),
            has_dyn: false,
            rcp_area: u32:0,
            qx: s16:0,
            qy: s16:0,
            qxmax: s16:0,
            qymax: s16:0,
        }
    }

    config(tri_req: chan<RxTriReq> in, dyn_in: chan<RxDynamicState> in, quad_out: chan<RxQuadOut> out) {
        (tri_req, dyn_in, quad_out)
    }

    next(state: RxProcState) {
        match state.fsm {
            RxFsmState::IDLE => {
                let (_, dyn_msg, dyn_v) = recv_non_blocking(join(), dyn_in, state.dyn_state);
                if dyn_v {
                    RxProcState { dyn_state: dyn_msg, has_dyn: true, ..state }
                } else {
                    let z_v = RxVertex2D { x: s24:0, y: s24:0 };
                    let z_req = RxTriReq {
                        v0: z_v, v1: z_v, v2: z_v,
                        smin_x: s16:0, smin_y: s16:0, smax_x: s16:0, smax_y: s16:0,
                        rt_w: s16:0, rt_h: s16:0, cull: u2:0, front_cw: false,
                    };
                    let (_, req, req_v) = recv_non_blocking(join(), tri_req, z_req);
                    if !req_v {
                        state
                    } else {
                        let dyn_st = if state.has_dyn {
                            state.dyn_state
                        } else {
                            let base_dyn = rx_init_dynamic_state();
                            let sc = RxScissor {
                                smin_x: req.smin_x, smin_y: req.smin_y, smax_x: req.smax_x, smax_y: req.smax_y,
                            };
                            RxDynamicState {
                                scissors: update(base_dyn.scissors, u32:0, sc),
                                ..base_dyn
                            }
                        };
                        let eff_layer = rx_effective_layer(u32:0, u32:0, u5:0, gpu_types::CFG_ENABLE_MULTIVIEW);
                        let setup = if !gpu_types::CFG_HAS_RX {
                            zero_setup()
                        } else {
                            rx_setup_triangle_ext(req, dyn_st, u32:0, eff_layer, u16:1, false)
                        };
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
                            let rcp_area = rx_rcp_area(setup.area2);
                            RxProcState {
                                fsm: RxFsmState::SCAN,
                                tri: setup,
                                dyn_state: state.dyn_state,
                                has_dyn: state.has_dyn,
                                rcp_area: rcp_area,
                                qx: qxmin,
                                qy: qymin,
                                qxmax: qxmax,
                                qymax: qymax,
                            }
                        }
                    }
                }
            },
            RxFsmState::SCAN => {
                let next_qx = state.qx + s16:2;
                let row_done = next_qx >= state.qxmax;
                let next_qy = if row_done { state.qy + s16:2 } else { state.qy };
                let is_last = row_done && (next_qy >= state.qymax);

                let tile_reject = rx_coarse_tile_reject(state.tri, state.qx & s16:-8, state.qy & s16:-8);
                let mask = if tile_reject { u4:0 } else { rx_quad_coverage(state.tri, state.qx, state.qy) };
                if mask != u4:0 || is_last {
                    let bary = rx_bary_linear_fast(state.tri, state.rcp_area, state.qx, state.qy);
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
                        rcp_area: u32:0,
                        qx: s16:0,
                        qy: s16:0,
                        qxmax: s16:0,
                        qymax: s16:0,
                        ..state
                    }
                } else {
                    let qxmin = state.tri.bbox.xmin & s16:-2;
                    RxProcState {
                        fsm: RxFsmState::SCAN,
                        qx: if row_done { qxmin } else { next_qx },
                        qy: next_qy,
                        ..state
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

    // Large triangle (> 181x181 pixels) does not overflow s32 in rx_bary_linear
    let big_tri = rx_setup_triangle(RxTriReq {
        v0: RxVertex2D { x: s24:0, y: s24:0 },
        v1: RxVertex2D { x: s24:512 << u24:8, y: s24:0 },
        v2: RxVertex2D { x: s24:0, y: s24:512 << u24:8 },
        cull: u2:0, front_cw: false,
        smin_x: s16:0, smin_y: s16:0, smax_x: s16:512, smax_y: s16:512,
        rt_w: s16:512, rt_h: s16:512,
    });
    let big_b = rx_bary_linear(big_tri, s16:128, s16:128);
    assert_eq(fp_lib::fp32_gt(big_b.b0, u32:0x3E000000), true); // > 0.125
    assert_eq(fp_lib::fp32_lt(big_b.b0, u32:0x3F000000), true); // < 0.5

    // Empty scissor (0, 0, 0, 0) discards all pixels (§7.3 0x25)
    let empty_sc = rx_setup_triangle(RxTriReq {
        v0: RxVertex2D { x: s24:0, y: s24:0 },
        v1: RxVertex2D { x: s24:10 << u24:8, y: s24:0 },
        v2: RxVertex2D { x: s24:0, y: s24:10 << u24:8 },
        cull: u2:0, front_cw: false,
        smin_x: s16:0, smin_y: s16:0, smax_x: s16:0, smax_y: s16:0,
        rt_w: s16:64, rt_h: s16:64,
    });
    assert_eq(empty_sc.empty, true);
    assert_eq(rx_coarse_tile_reject(empty_sc, s16:0, s16:0), true);
    assert_eq(rx_hiz_cull(u32:0, u32:0x3F800000), false);

    // CW triangle (v1 and v2 swapped): b1 must track original v1, b2 must track original v2
    let cw_tri = rx_setup_triangle(RxTriReq {
        v0: RxVertex2D { x: s24:0, y: s24:0 },
        v1: RxVertex2D { x: s24:0, y: s24:1024 },
        v2: RxVertex2D { x: s24:1024, y: s24:0 },
        smin_x: s16:0, smin_y: s16:0, smax_x: s16:16, smax_y: s16:16,
        rt_w: s16:16, rt_h: s16:16, cull: u2:0, front_cw: true,
    });
    assert_eq(cw_tri.swapped, true);
    let cw_b = rx_bary_linear(cw_tri, s16:0, s16:3);
    assert_eq(fp_lib::fp32_gt(cw_b.b1, cw_b.b2), true);

    // Odd scissor [1, 1, 3, 3] masks out lanes outside [xmin, xmax) x [ymin, ymax)
    let odd_sc = rx_setup_triangle(RxTriReq {
        v0: RxVertex2D { x: s24:0, y: s24:0 },
        v1: RxVertex2D { x: s24:4096, y: s24:0 },
        v2: RxVertex2D { x: s24:0, y: s24:4096 },
        smin_x: s16:1, smin_y: s16:1, smax_x: s16:3, smax_y: s16:3,
        rt_w: s16:16, rt_h: s16:16, cull: u2:0, front_cw: false,
    });
    // Quad (0, 0) only has lane (1, 1) inside [1, 3) x [1, 3) -> bit 3 = 0b1000
    assert_eq(rx_quad_coverage(odd_sc, s16:0, s16:0), u4:0b1000);
}

#[test_proc]
proc test_rx_raster_proc {
    terminator: chan<bool> out;
    tri_req_s: chan<RxTriReq> out;
    dyn_s: chan<RxDynamicState> out;
    quad_out_r: chan<RxQuadOut> in;

    config(terminator: chan<bool> out) {
        let (tri_req_s, tri_req_r) = chan<RxTriReq>("tri_req");
        let (dyn_s, dyn_r) = chan<RxDynamicState>("dyn_in");
        let (quad_out_s, quad_out_r) = chan<RxQuadOut>("quad_out");
        spawn RxRasterProc(tri_req_r, dyn_r, quad_out_s);
        (terminator, tri_req_s, dyn_s, quad_out_r)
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

        // Dynamic rasterizer_discard_en sent on dyn_s persists across triangles
        let d_base = rx_init_dynamic_state();
        let d_disc = RxDynamicState {
            scissors: update(d_base.scissors, u32:0, RxScissor { smin_x: s16:0, smin_y: s16:0, smax_x: s16:2, smax_y: s16:2 }),
            rasterizer_discard_en: true,
            discard_override: true,
            ..d_base
        };
        let tok = send(tok, dyn_s, d_disc);
        let tok = send(tok, tri_req_s, req);
        let (tok, q2) = recv(tok, quad_out_r);
        assert_eq(q2.mask, u4:0);
        assert_eq(q2.last, true);
        // Second triangle without re-sending dyn_s still sees persisted discard_override == true
        let tok = send(tok, tri_req_s, req);
        let (tok, q3) = recv(tok, quad_out_r);
        assert_eq(q3.mask, u4:0);
        assert_eq(q3.last, true);

        send(tok, terminator, true);
    }
}

#[test]
fn test_rx_ghci_1_1_dyn_raster_vp_tess_and_layer() {
    let st0 = rx_init_dynamic_state();
    let sc1 = RxScissor { smin_x: s16:1, smin_y: s16:1, smax_x: s16:4, smax_y: s16:4 };
    let st1 = RxDynamicState {
        scissors: update(st0.scissors, u4:1, sc1),
        viewport_count: u5:2,
        scissor_count: u5:2,
        ..st0
    };

    let req = RxTriReq {
        v0: RxVertex2D { x: s24:0, y: s24:0 },
        v1: RxVertex2D { x: s24:2048, y: s24:0 },
        v2: RxVertex2D { x: s24:0, y: s24:2048 },
        smin_x: s16:0, smin_y: s16:0, smax_x: s16:8, smax_y: s16:8,
        rt_w: s16:8, rt_h: s16:8,
        cull: u2:0,
        front_cw: false,
    };

    // Select scissor 1 [1, 4) x [1, 4), valid layer 2 of 4
    let tri_ok = rx_setup_triangle_ext(req, st1, u32:1, u32:2, u16:4, false);
    assert_eq(tri_ok.empty, false);
    assert_eq(tri_ok.bbox.xmin, s16:1);
    assert_eq(tri_ok.bbox.xmax, s16:4);

    // Out-of-bounds layer L >= rp_layers -> discarded
    let tri_oob_layer = rx_setup_triangle_ext(req, st1, u32:1, u32:4, u16:4, false);
    assert_eq(tri_oob_layer.empty, true);

    // Dynamic rasterizer_discard_enable (bit 14, mask bit 2) -> empty
    let st_disc = rx_apply_dyn_raster_ext(st1, u4:0b0100, u32:0x0000_4000);
    let tri_disc = rx_setup_triangle_ext(req, st_disc, u32:1, u32:0, u16:4, false);
    assert_eq(tri_disc.empty, true);

    // Tessellation domain_origin LOWER_LEFT (1.0 - 0.25 = 0.75)
    assert_eq(rx_tess_domain_v(u32:0x3E800000, u1:0), u32:0x3E800000);
    assert_eq(rx_tess_domain_v(u32:0x3E800000, u1:1), u32:0x3F400000);

    // Multiview view_mask != 0 overrides shader LAYER export (only when cap_multiview == true)
    assert_eq(rx_effective_layer(u32:7, u32:0x5, u5:2, true), u32:2);
    assert_eq(rx_effective_layer(u32:7, u32:0x5, u5:2, false), u32:7);
    assert_eq(rx_effective_layer(u32:7, u32:0x0, u5:2, true), u32:7);
}

#[test]
fn test_rx_cfg_gating_enabled_and_disabled() {
    let st0 = rx_init_dynamic_state();
    let sc0 = RxScissor { smin_x: s16:0, smin_y: s16:0, smax_x: s16:8, smax_y: s16:8 };
    let sc1 = RxScissor { smin_x: s16:2, smin_y: s16:2, smax_x: s16:6, smax_y: s16:6 };
    let st1 = RxDynamicState {
        scissors: update(update(st0.scissors, u4:0, sc0), u4:1, sc1),
        viewport_count: u5:2,
        scissor_count: u5:2,
        ..st0
    };

    // MAX_VIEWPORTS=1 clamps vp_idx=1 to scissor 0; MAX_VIEWPORTS=16 selects scissor 1
    let (_, sel_on) = rx_select_vp_sc_cfg(st1, u32:1, u5:16);
    assert_eq(sel_on.smin_x, s16:2);
    let (_, sel_off) = rx_select_vp_sc_cfg(st1, u32:1, u5:1);
    assert_eq(sel_off.smin_x, s16:0);

    // MAX_FB_LAYERS=1 discards layer 1; MAX_FB_LAYERS=256 accepts layer 1
    assert_eq(rx_check_layer_cfg(u32:1, u16:4, u16:256).discard, false);
    assert_eq(rx_check_layer_cfg(u32:1, u16:4, u16:1).discard, true);

    // EDS disabled ignores rasterizer_discard_enable override
    let st_disc_off = rx_apply_dyn_raster_ext_cfg(st1, u4:0b0100, u32:0x0000_4000, false);
    assert_eq(st_disc_off.discard_override, false);
    let st_disc_on = rx_apply_dyn_raster_ext_cfg(st1, u4:0b0100, u32:0x0000_4000, true);
    assert_eq(st_disc_on.discard_override, true);
}
