// Lumiere GPU
// Copyright (C) 2026 Awe Morris
//
// SPDX-License-Identifier: Zlib

// The state under which the rasterizer (RX) draws a primitive, the STATE words that
// set it, and what is selected per primitive.
//
// Sources: atg3.md section 5.3 (table of the STATE words, layer); ghci-1.1.md
// section 7.3 (viewport, scissor, dynamic state), section 8.2 (pipeline object).

import common.ghci_format;
import rx.rx_fp;

type F32 = rx_fp::F32;

pub const MAX_VIEWPORTS = u32:16;

// What a build of the RX contains (atg3.md section 2.3).
pub struct RxConfig {
    clip_poly: u1,  // RX_ENABLE_CPOLY: without it nothing is cut, only dropped.
    coarse_scan: u1,  // RX_COARSE_SCAN: changes the order of the quads.
    msaa: u1,  // RX_ENABLE_MSAA: without it there is 1 sample and no sample shading.
}

pub const FULL_CONFIG = RxConfig { clip_poly: u1:1, coarse_scan: u1:1, msaa: u1:1 };

// STATE 0x050..0x055, fp32.
pub struct Viewport {
    x_scale: u32,
    y_scale: u32,
    x_offset: u32,
    y_offset: u32,
    z_scale: u32,
    z_offset: u32,
}

// STATE 0x056 and 0x057: first pixel inside, and first pixel after.
pub struct Scissor { x0: u16, y0: u16, x1: u16, y1: u16 }

// RAST_MODE[5:4].
pub enum BiasFormat : u2 {
    NONE = 0,
    D16 = 1,
    D24 = 2,
    D32 = 3,
}

pub struct RxState {
    view: u5,
    multiview: u1,
    layer_count: u12,  // 0 = one.
    early_tests: u1,
    viewport_count: u5,  // 0 = one.
    scissor_count: u5,  // 0 = one.
    viewports: Viewport[MAX_VIEWPORTS],
    scissors: Scissor[MAX_VIEWPORTS],
    write_slot: u4,  // VIEWPORT_IDX: the slot that writes to 0x050..0x057 change.
    cull_front: u1,
    cull_back: u1,
    front_ccw: u1,
    depth_clamp: u1,
    depth_unlimited: u1,  // DEPTH_CLAMP[1].
    depth_bias_enable: u1,
    viewport_limit: u1,  // RAST_MODE[3].
    bias_format: BiasFormat,
    rasterizer_discard: u1,
    samples: u3,  // 1, 2 or 4.
    sample_shading: u1,
    bias_constant: u32,
    bias_slope: u32,
    bias_clamp: u32,
    line_width: u32,  // LINE_WIDTH as it is written; see line_width_q8.
    fb_width: u16,
    fb_height: u16,
    layer_exported: u1,  // VTX_EXP_FLAGS.
    viewport_exported: u1,
    primitive_id_exported: u1,
    sample_mask: u4,  // The inverse of SAMPLE_KILL.
    varying_words: u7,  // VARYING_COUNT, 0..64.
    fs_centroid: u1,
}

// All words 0, but the flags that firmware always sets, and every sample enabled.
pub const RESET_STATE = RxState {
    front_ccw: u1:1,
    depth_unlimited: u1:1,
    viewport_limit: u1:1,
    samples: u3:1,
    sample_mask: u4:0xf,
    layer_exported: u1:1,
    viewport_exported: u1:1,
    ..zero!<RxState>()
};

// What a build makes of the state: without RX_ENABLE_MSAA the sample count and sample
// shading have no effect.  Everything that takes a config and a state does this first.
pub fn effective_state(config: RxConfig, state: RxState) -> RxState {
    if config.msaa { state } else { RxState { samples: u3:1, sample_shading: u1:0, ..state } }
}

pub struct StateWrite { index: u10, value: u32 }

fn set_ms_ctrl(state: RxState, value: u32) -> RxState {
    RxState {
        samples: match value[0:4] {
            u4:1 => u3:2,
            u4:2 => u3:4,
            _ => u3:1,
        },
        fs_centroid: value[4:5],
        sample_shading: value[5:6],
        ..state
    }
}

fn varying_words_of(value: u7) -> u7 { if value > u7:64 { u7:64 } else { value } }

fn set_viewport(state: RxState, v: Viewport) -> RxState {
    RxState { viewports: update(state.viewports, state.write_slot, v), ..state }
}

fn set_scissor(state: RxState, s: Scissor) -> RxState {
    RxState { scissors: update(state.scissors, state.write_slot, s), ..state }
}

// One STATE write.  Words that the RX does not read change nothing.
pub fn write_state(state: RxState, w: StateWrite) -> RxState {
    let v = w.value;
    let port = state.viewports[state.write_slot];
    let scissor = state.scissors[state.write_slot];
    match w.index {
        u10:0x02b => RxState { view: v[0:5], multiview: v[8:9], layer_count: v[9:21], ..state },
        u10:0x02c => RxState { early_tests: v[0:1], ..state },
        u10:0x02d => RxState { viewport_count: v[0:5], scissor_count: v[8:13], ..state },
        u10:0x050 => set_viewport(state, Viewport { x_scale: v, ..port }),
        u10:0x051 => set_viewport(state, Viewport { y_scale: v, ..port }),
        u10:0x052 => set_viewport(state, Viewport { x_offset: v, ..port }),
        u10:0x053 => set_viewport(state, Viewport { y_offset: v, ..port }),
        u10:0x054 => set_viewport(state, Viewport { z_scale: v, ..port }),
        u10:0x055 => set_viewport(state, Viewport { z_offset: v, ..port }),
        u10:0x056 => set_scissor(state, Scissor { x0: v[0:16], y0: v[16:32], ..scissor }),
        u10:0x057 => set_scissor(state, Scissor { x1: v[0:16], y1: v[16:32], ..scissor }),
        u10:0x058 => RxState { cull_front: v[0:1], cull_back: v[1:2], front_ccw: v[2:3], ..state },
        u10:0x059 => RxState { depth_clamp: v[0:1], depth_unlimited: v[1:2], ..state },
        u10:0x05a => RxState {
            depth_bias_enable: v[0:1],
            viewport_limit: v[3:4],
            bias_format: v[4:6] as BiasFormat,
            rasterizer_discard: v[6:7],
            ..state
        },
        u10:0x05b => RxState { varying_words: varying_words_of(v[0:7]), ..state },
        u10:0x05e => set_ms_ctrl(state, v),
        u10:0x05f => RxState { sample_mask: !v[0:4], ..state },
        u10:0x060 => RxState { bias_constant: v, ..state },
        u10:0x061 => RxState { bias_slope: v, ..state },
        u10:0x062 => RxState { bias_clamp: v, ..state },
        u10:0x063 => RxState { line_width: v, ..state },
        u10:0x065 => RxState { write_slot: v[0:4], ..state },
        u10:0x073 => RxState { fb_width: v[0:16], fb_height: v[16:32], ..state },
        u10:0x1fa => RxState {
            layer_exported: v[0:1],
            viewport_exported: v[1:2],
            primitive_id_exported: v[2:3],
            ..state
        },
        _ => state,
    }
}

pub fn write_states<N: u32>(state: RxState, writes: StateWrite[N]) -> RxState {
    for (i, state) in u32:0..N {
        write_state(state, writes[i])
    }(state)
}

// ---------------------------------------------------------------------------
// The values that CP firmware derives from the commands, for callers that start
// from those.

// CMD_SET_VIEWPORT.  The order of the operations follows the table: x + width / 2.
pub fn viewport_words
    (x: u32, y: u32, width: u32, height: u32, min_depth: u32, max_depth: u32) -> Viewport {
    let half = rx_fp::from_bits(u32:0x3f00_0000);
    let x_scale = rx_fp::mul(rx_fp::from_bits(width), half);
    let y_scale = rx_fp::mul(rx_fp::from_bits(height), half);
    let low = rx_fp::from_bits(min_depth);
    Viewport {
        x_scale: rx_fp::bits_of(x_scale),
        y_scale: rx_fp::bits_of(y_scale),
        x_offset: rx_fp::bits_of(rx_fp::add(rx_fp::from_bits(x), x_scale)),
        y_offset: rx_fp::bits_of(rx_fp::add(rx_fp::from_bits(y), y_scale)),
        z_scale: rx_fp::bits_of(rx_fp::sub(rx_fp::from_bits(max_depth), low)),
        z_offset: min_depth,
    }
}

fn hold16(v: s64) -> u16 {
    if v < s64:0 {
        u16:0
    } else if v > s64:0xffff {
        u16:0xffff
    } else {
        v as u16
    }
}

// CMD_SET_SCISSOR.
pub fn scissor_words(x: s32, y: s32, width: u32, height: u32) -> Scissor {
    Scissor {
        x0: hold16(x as s64),
        y0: hold16(y as s64),
        x1: hold16((x as s64) + (width as s64)),
        y1: hold16((y as s64) + (height as s64)),
    }
}

pub fn bias_format_of(format: u8) -> BiasFormat {
    match format {
        ghci_format::D16_UNORM => BiasFormat::D16,
        ghci_format::X8D24_UNORM_P32 | ghci_format::D24_UNORM_S8_UINT => BiasFormat::D24,
        ghci_format::D32_SFLOAT | ghci_format::D32_SFLOAT_S8_UINT => BiasFormat::D32,
        _ => BiasFormat::NONE,
    }
}

// CMD_BIND_PIPELINE: dw8 flags, dw9 raster_state, dw13 shader_resource_limits, dw15
// compute_lds_and_flags.  The polygon mode is not looked at: every triangle is
// filled (atg3.md section 5.3, "Not Implemented").
pub fn bind_pipeline(state: RxState, dw8: u32, dw9: u32, dw13: u32, dw15: u32) -> RxState {
    RxState {
        cull_front: dw9[0:1],
        cull_back: dw9[1:2],
        front_ccw: !dw9[2:3],
        depth_bias_enable: dw9[5:6],
        // From 1/16 to 1/256 pixel.
        line_width: (dw9[6:14] as u32) << u32:4,
        rasterizer_discard: dw9[14:15],
        depth_clamp: dw8[4:5],
        sample_shading: dw8[11:12],
        sample_mask: dw8[12:16],
        varying_words: varying_words_of(dw13[24:29] ++ u2:0),
        fs_centroid: dw15[16:17],
        early_tests: dw15[20:21],
        ..state
    }
}

// ---------------------------------------------------------------------------
// Selection.

// The width of a line in 1/256 pixel: LINE_WIDTH is this number when its bits [31:23] are
// 0, else fp32.  Held in [1, 15.9375], then rounded to nearest (ghci-1.1.md section 12.13,
// "Line width").  A NaN counts as 1.
pub fn line_width_q8(state: RxState) -> u12 {
    if state.line_width[23:32] == u9:0 {
        if state.line_width < u32:256 {
            u12:256
        } else if state.line_width >= u32:0x10000 {
            u12:256
        } else if state.line_width > u32:4080 {
            u12:4080
        } else {
            state.line_width as u12
        }
    } else {
        let width = rx_fp::from_bits(state.line_width);
        let high = rx_fp::from_bits(u32:0x417f_0000);
        let held =
            if rx_fp::less(rx_fp::ONE, width) { rx_fp::min(width, high) } else { rx_fp::ONE };
        rx_fp::to_subpixel(held) as u24 as u12
    }
}

fn slot_of(index: u32, exported: u1, count: u5) -> u32 {
    let count = if count == u5:0 { u32:1 } else { count as u32 };
    if exported && index < count { index } else { u32:0 }
}

// Viewport and scissor of a primitive with this VIEWPORT_INDEX; the two counts are
// independent.
pub fn select_viewport(state: RxState, index: u32) -> Viewport {
    state.viewports[slot_of(index, state.viewport_exported, state.viewport_count)]
}

pub fn select_scissor(state: RxState, index: u32) -> Scissor {
    state.scissors[slot_of(index, state.viewport_exported, state.scissor_count)]
}

// Whether the layer exists, and the layer: the view in a multiview replay, which is
// not compared; else LAYER, compared in 32 bits.
pub fn select_layer(state: RxState, exported: u32) -> (bool, u12) {
    let count = if state.layer_count == u12:0 { u32:1 } else { state.layer_count as u32 };
    let layer = if state.layer_exported { exported } else { u32:0 };
    if state.multiview { (true, state.view as u12) } else { (layer < count, layer as u12) }
}

// Pixels [x0, x1) x [y0, y1).
pub struct PixelRect { x0: s32, x1: s32, y0: s32, y1: s32 }

fn lower(a: s32, b: s32) -> s32 { if a < b { a } else { b } }

fn higher(a: s32, b: s32) -> s32 { if a > b { a } else { b } }

pub fn intersect(a: PixelRect, b: PixelRect) -> PixelRect {
    PixelRect {
        x0: higher(a.x0, b.x0),
        x1: lower(a.x1, b.x1),
        y0: higher(a.y0, b.y0),
        y1: lower(a.y1, b.y1),
    }
}

pub fn is_empty(r: PixelRect) -> bool { r.x0 >= r.x1 || r.y0 >= r.y1 }

// [offset - |scale|, offset + |scale|), each side moved down to a whole pixel.
fn viewport_side(scale: u32, offset: u32) -> (s32, s32) {
    let scale = rx_fp::abs(rx_fp::from_bits(scale));
    let offset = rx_fp::from_bits(offset);
    (
        (rx_fp::to_subpixel(rx_fp::sub(offset, scale)) >> u32:8) as s32,
        (rx_fp::to_subpixel(rx_fp::add(offset, scale)) >> u32:8) as s32,
    )
}

// The pixels that a primitive may draw: scissor, viewport and framebuffer.
pub fn drawable_rect(state: RxState, viewport_index: u32) -> PixelRect {
    let s = select_scissor(state, viewport_index);
    let scissor = PixelRect { x0: s.x0 as s32, x1: s.x1 as s32, y0: s.y0 as s32, y1: s.y1 as s32 };
    let target = PixelRect { x0: 0, x1: state.fb_width as s32, y0: 0, y1: state.fb_height as s32 };
    let r = intersect(scissor, target);
    if state.viewport_limit {
        let v = select_viewport(state, viewport_index);
        let (x0, x1) = viewport_side(v.x_scale, v.x_offset);
        let (y0, y1) = viewport_side(v.y_scale, v.y_offset);
        intersect(r, PixelRect { x0, x1, y0, y1 })
    } else {
        r
    }
}

const F1 = u32:0x3f80_0000;
const F2 = u32:0x4000_0000;
const F4 = u32:0x4080_0000;
const F8 = u32:0x4100_0000;
const MINUS = u32:0x8000_0000;

fn width_of(width: u32) -> u12 { line_width_q8(RxState { line_width: width, ..RESET_STATE }) }

#[test]
fn line_width_test() {
    assert_eq(width_of(F1), u12:256);
    assert_eq(width_of(u32:0), u12:256);
    assert_eq(width_of(MINUS | F2), u12:256);
    assert_eq(width_of(u32:0x7fc0_0000), u12:256);
    assert_eq(width_of(u32:0x7f80_0000), u12:4080);
    assert_eq(width_of(u32:0x4180_0000), u12:4080);
    assert_eq(width_of(u32:0x4020_0000), u12:640);  // 2.5
    assert_eq(width_of(u32:0x3f81_0000), u12:258);  // 1 + 2/256
    assert_eq(width_of(u32:0x3f80_4000), u12:256);  // 1 + 0.5/256
    assert_eq(width_of(u32:0x3f80_c000), u12:258);  // 1 + 1.5/256
    // Integers.
    assert_eq(width_of(u32:255), u12:256);
    assert_eq(width_of(u32:257), u12:257);
    assert_eq(width_of(u32:4081), u12:4080);
    assert_eq(width_of(u32:0xffff), u12:4080);
    // Neither an integer nor a float of 1.0 or more.
    assert_eq(width_of(u32:0x1_0000), u12:256);
    assert_eq(width_of(u32:0x7f_ffff), u12:256);
}

#[test]
fn write_state_test() {
    let s = write_states(
        RESET_STATE,
        StateWrite[21]:[
            StateWrite { index: 0x02b, value: 0x0000_0f05 }, // 7 layers, view 5
            StateWrite { index: 0x02c, value: 1 }, StateWrite { index: 0x02d, value: 0x0302 },
            StateWrite { index: 0x065, value: 2 }, StateWrite { index: 0x050, value: F4 },
            StateWrite { index: 0x053, value: F8 }, StateWrite { index: 0x055, value: F1 },
            StateWrite { index: 0x056, value: 0x0002_0001 },
            StateWrite { index: 0x057, value: 0x0040_0030 },
            StateWrite { index: 0x058, value: 0b010 }, StateWrite { index: 0x059, value: 0b01 },
            StateWrite { index: 0x05a, value: 0b111_0001 }, StateWrite { index: 0x05b, value: 65 },
            StateWrite { index: 0x05f, value: 0b0101 }, StateWrite { index: 0x05e, value: 0x332 },
            StateWrite { index: 0x060, value: 11 }, StateWrite { index: 0x061, value: 12 },
            StateWrite { index: 0x062, value: 13 },
            StateWrite { index: 0x073, value: 0x0020_0010 },
            StateWrite { index: 0x1fa, value: 0b101 },
            StateWrite { index: 0x1ff, value: 0xffff_ffff },
        ]);
    assert_eq((s.view, s.multiview, s.layer_count), (u5:5, u1:1, u12:7));
    assert_eq((s.early_tests, s.viewport_count, s.scissor_count), (u1:1, u5:2, u5:3));
    let port = Viewport { x_scale: F4, y_offset: F8, z_offset: F1, ..zero!<Viewport>() };
    assert_eq((s.viewports[2], s.viewports[0]), (port, zero!<Viewport>()));
    assert_eq(s.scissors[2], Scissor { x0: 1, y0: 2, x1: 0x30, y1: 0x40 });
    assert_eq((s.cull_front, s.cull_back, s.front_ccw), (u1:0, u1:1, u1:0));
    assert_eq((s.depth_clamp, s.depth_unlimited), (u1:1, u1:0));
    assert_eq((s.depth_bias_enable, s.viewport_limit, s.bias_format), (u1:1, u1:0, BiasFormat::D32));
    assert_eq((s.rasterizer_discard, s.samples, s.sample_shading), (u1:1, u3:4, u1:1));
    assert_eq((s.fs_centroid, s.sample_mask, s.varying_words), (u1:1, u4:0b1010, u7:64));
    let two = write_state(s, StateWrite { index: u10:0x05e, value: u32:1 });
    assert_eq((two.samples, two.sample_shading, two.fs_centroid), (u3:2, u1:0, u1:0));
    assert_eq(write_state(s, StateWrite { index: u10:0x05e, value: u32:4 }).samples, u3:1);
    let single = effective_state(RxConfig { msaa: u1:0, ..FULL_CONFIG }, s);
    assert_eq((single.samples, single.sample_shading, single.fs_centroid), (u3:1, u1:0, u1:1));
    assert_eq((s.bias_constant, s.bias_slope, s.bias_clamp), (u32:11, u32:12, u32:13));
    assert_eq((s.fb_width, s.fb_height), (u16:16, u16:32));
    assert_eq((s.layer_exported, s.viewport_exported, s.primitive_id_exported), (u1:1, u1:0, u1:1));
}

#[test]
fn command_words_test() {
    // x = 1, y = 8, 4 x -8 pixels.
    let v = viewport_words(F1, F8, F4, MINUS | F8, u32:0x3f00_0000, u32:0x3e80_0000);
    assert_eq((v.x_scale, v.x_offset), (F2, u32:0x4040_0000));
    assert_eq((v.y_scale, v.y_offset), (MINUS | F4, F4));
    assert_eq((v.z_scale, v.z_offset), (u32:0xbe80_0000, u32:0x3f00_0000));
    assert_eq(
        scissor_words(s32:-10, s32:20, u32:15, u32:5), Scissor { x0: 0, y0: 20, x1: 5, y1: 25 });
    assert_eq(scissor_words(s32:0x7fff_ffff, s32:0, u32:0xffff_ffff, u32:1).x0, u16:0xffff);

    let dw9 = u32:2 | u32:4 | u32:0x20 | (u32:32 << 6) | (u32:1 << 14);
    let dw8 = u32:3 | (u32:1 << 4) | (u32:1 << 11) | (u32:0b1010 << 12);
    let s = bind_pipeline(RESET_STATE, dw8, dw9, u32:0x1000_0000, u32:0x11_0000);
    assert_eq((s.cull_front, s.cull_back, s.front_ccw), (u1:0, u1:1, u1:0));
    assert_eq((s.depth_bias_enable, s.rasterizer_discard, s.line_width), (u1:1, u1:1, u32:512));
    assert_eq((s.depth_clamp, s.sample_shading, s.sample_mask), (u1:1, u1:1, u4:0b1010));
    assert_eq((s.varying_words, s.fs_centroid, s.early_tests), (u7:64, u1:1, u1:1));
}

fn port_of(x: u32) -> Viewport { Viewport { x_scale: x, ..zero!<Viewport>() } }

#[test]
fn select_test() {
    let s = RxState {
        viewports: map(u32[16]:[0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15], port_of),
        viewport_count: u5:3,
        layer_count: u12:4095,
        ..RESET_STATE
    };
    assert_eq(select_viewport(s, u32:2).x_scale, u32:2);
    assert_eq(select_viewport(s, u32:3).x_scale, u32:0);
    assert_eq(select_viewport(s, u32:0x1_0002).x_scale, u32:0);
    assert_eq(select_viewport(RxState { viewport_exported: u1:0, ..s }, u32:2).x_scale, u32:0);
    assert_eq(select_layer(s, u32:4094), (true, u12:4094));
    assert_eq((select_layer(s, u32:4095)).0, false);
    assert_eq((select_layer(s, u32:0x8000_0001)).0, false);
    assert_eq((select_layer(RxState { layer_count: u12:0, ..s }, u32:1)).0, false);
    assert_eq(select_layer(RxState { layer_exported: u1:0, ..s }, u32:9999), (true, u12:0));
    let view = RxState { multiview: u1:1, view: u5:5, layer_count: u12:2, ..s };
    assert_eq(select_layer(view, u32:0xffff_ffff), (true, u12:5));
}

#[test]
fn drawable_rect_test() {
    // The viewport [1.5, 5.5) x [8, 0): 1.5 and 5.5 move down to 1 and 5.
    let port = viewport_words(u32:0x3fc0_0000, F8, F4, MINUS | F8, u32:0, F1);
    let s = RxState {
        viewports: update(RESET_STATE.viewports, u32:0, port),
        scissors: update(RESET_STATE.scissors, u32:0, Scissor { x0: 0, y0: 2, x1: 100, y1: 100 }),
        fb_width: u16:50,
        fb_height: u16:7,
        ..RESET_STATE
    };
    assert_eq(drawable_rect(s, u32:0), PixelRect { x0: 1, x1: 5, y0: 2, y1: 7 });

    // 3 - 2^-22 is 3 after the rounding to 1/256.  An edge at 16384 saturates, and the last
    // column is lost.
    let near = Viewport { x_scale: F1, x_offset: u32:0x407f_ffff, ..port };
    let near = RxState { viewports: update(RESET_STATE.viewports, u32:0, near), ..s };
    assert_eq(drawable_rect(near, u32:0).x0, s32:3);
    let large = Viewport { x_scale: u32:0x4600_0000, x_offset: u32:0x4600_0000, ..port };
    let large = RxState {
        viewports: update(RESET_STATE.viewports, u32:0, large),
        scissors: update(RESET_STATE.scissors, u32:0, Scissor { x0: 0, y0: 0, x1: 16384, y1: 9 }),
        fb_width: u16:16384,
        ..s
    };
    assert_eq(drawable_rect(large, u32:0).x1, s32:16383);
    let free = RxState { viewport_limit: u1:0, ..s };
    assert_eq(drawable_rect(free, u32:0), PixelRect { x0: 0, x1: 50, y0: 2, y1: 7 });
    let nothing = RxState { viewports: RESET_STATE.viewports, ..s };
    assert_eq(is_empty(drawable_rect(nothing, u32:0)), true);
}
