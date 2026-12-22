// Lumiere GPU
// Copyright (c) 2026, Awe Morris.
//
// Display Controller (DC) CRTC Timing, Scanout, and HDR Pipeline Model

import common.gpu_types;

// ============================================================================
// Constants
// ============================================================================

//
// Pixel AFIFO Watermark Thresholds (2048-word AFIFO)
//

pub const DC_FIFO_URGENT_WM: u12 = u12:819; // Urgent threshold (< 40% of 2048 words)
pub const DC_FIFO_PANIC_WM: u12 = u12:409;  // Panic threshold (< 20% of 2048 words)

// ============================================================================
// Structs
// ============================================================================

//
// CRTC Timing, Scanout, and HDR Structures
//

// Programmable CRTC horizontal/vertical timing configuration.
pub struct CrtcTiming {
    h_active: u12,                      // Active horizontal pixels per line
    h_fp: u12,                          // Horizontal front porch (pixels)
    h_sync: u12,                        // Horizontal sync pulse width (pixels)
    h_bp: u12,                          // Horizontal back porch (pixels)
    v_active: u12,                      // Active vertical lines per frame
    v_fp: u12,                          // Vertical front porch (lines)
    v_sync: u12,                        // Vertical sync pulse width (lines)
    v_bp: u12,                          // Vertical back porch (lines)
    hsync_pol: bool,                    // HSYNC polarity (false=active low, true=active high)
    vsync_pol: bool,                    // VSYNC polarity (false=active low, true=active high)
}

// Combinational CRTC output signals for a single (h, v) pixel position.
pub struct CrtcSignals {
    de: bool,                           // Data enable (active display region)
    hs: bool,                           // Horizontal sync signal
    vs: bool,                           // Vertical sync signal
    vsync_start: bool,                  // Single-cycle pulse at start of VSYNC
    frame_wrap: bool,                   // True on final pixel of the frame
}

// Input control packet to DcTimingProc.
pub struct DcTimingIn {
    enable: bool,                       // Enable timing generator (false resets counters)
    cfg: CrtcTiming,                    // CRTC timing configuration
}

// Output timing packet emitted per pixel clock by DcTimingProc.
pub struct DcTimingOut {
    h: u12,                             // Current horizontal pixel counter
    v: u12,                             // Current vertical line counter
    de: bool,                           // Data enable
    hs: bool,                           // Horizontal sync
    vs: bool,                           // Vertical sync
    vsync_start: bool,                  // VSYNC start pulse
    frame_count: u32,                   // Cumulative completed frame counter
}

// 10-bit per channel RGB pixel for HDR/color-space conversion.
pub struct Rgb10 {
    r: u10,                             // Red channel (10-bit)
    g: u10,                             // Green channel (10-bit)
    b: u10,                             // Blue channel (10-bit)
}

// Persistent state of DcTimingProc.
pub struct DcTimingState {
    h: u12,                             // Current horizontal pixel counter
    v: u12,                             // Current vertical line counter
    frame_count: u32,                   // Cumulative completed frame counter
}

// ============================================================================
// Functions
// ============================================================================

//
// CRTC Timing Generation (spec/gpu/dc/atg_dc_tgen.md)
//

// Return standard VESA DMT 640x480@60Hz timing preset.
pub fn vga_640x480_timing() -> CrtcTiming {
    CrtcTiming {
        h_active: u12:640,
        h_fp: u12:16,
        h_sync: u12:96,
        h_bp: u12:48,
        v_active: u12:480,
        v_fp: u12:10,
        v_sync: u12:2,
        v_bp: u12:33,
        hsync_pol: false,
        vsync_pol: false,
    }
}

// Evaluate CRTC DE, HSYNC, VSYNC, and frame/vsync events at (h, v).
pub fn eval_crtc_timing(h: u12, v: u12, cfg: CrtcTiming) -> CrtcSignals {
    let h_sync_start = cfg.h_active + cfg.h_fp;
    let h_sync_end = h_sync_start + cfg.h_sync;
    let h_total = h_sync_end + cfg.h_bp;

    let v_sync_start = cfg.v_active + cfg.v_fp;
    let v_sync_end = v_sync_start + cfg.v_sync;
    let v_total = v_sync_end + cfg.v_bp;

    let de = (h < cfg.h_active) && (v < cfg.v_active);
    let h_in_sync = (h >= h_sync_start) && (h < h_sync_end);
    let v_in_sync = (v >= v_sync_start) && (v < v_sync_end);

    let hs = if cfg.hsync_pol { h_in_sync } else { !h_in_sync };
    let vs = if cfg.vsync_pol { v_in_sync } else { !v_in_sync };
    let vsync_start = (h == u12:0) && (v == v_sync_start);
    let frame_wrap = (h == (h_total - u12:1)) && (v == (v_total - u12:1));

    CrtcSignals {
        de: de,
        hs: hs,
        vs: vs,
        vsync_start: vsync_start,
        frame_wrap: frame_wrap,
    }
}

// Advance (h, v) pixel counters by 1 pclk with wrap-around at h_total / v_total.
pub fn advance_crtc_counters(h: u12, v: u12, cfg: CrtcTiming) -> (u12, u12) {
    let h_total = cfg.h_active + cfg.h_fp + cfg.h_sync + cfg.h_bp;
    let v_total = cfg.v_active + cfg.v_fp + cfg.v_sync + cfg.v_bp;
    if h + u12:1 >= h_total {
        let next_v = if v + u12:1 >= v_total { u12:0 } else { v + u12:1 };
        (u12:0, next_v)
    } else {
        (h + u12:1, v)
    }
}

//
// Scanout Addressing & AFIFO Watermarks (spec/gpu/dc/atg_dc.md)
//

// Compute byte address for scanout pixel (x, y) given fb_base, stride, and bytes-per-pixel (2 or 4).
pub fn scanout_pixel_addr(fb_base: u32, fb_stride: u32, x: u12, y: u12, bpp_bytes: u3) -> u32 {
    fb_base + ((y as u32) * fb_stride) + ((x as u32) * (bpp_bytes as u32))
}

// Compute 32-byte AMB line address for scanout fetch.
pub fn scanout_line_addr(fb_base: u32, fb_stride: u32, x: u12, y: u12, bpp_bytes: u3) -> u27 {
    let byte_addr = scanout_pixel_addr(fb_base, fb_stride, x, y, bpp_bytes);
    byte_addr[5:32]
}

// Compute DC urgent/panic watermarks from pixel AFIFO fill level.
pub fn dc_watermarks(fifo_count: u12) -> (bool, bool) {
    (fifo_count < DC_FIFO_URGENT_WM, fifo_count < DC_FIFO_PANIC_WM)
}

//
// HDR / PQ LUT & Color Space Conversion (rtl/gpu/dc/atg_dc_hdr.v)
//

// Linearly interpolate 10-bit input to 16-bit output using 6-bit segment index and 4-bit fraction.
pub fn pq_lut_interp_10_to_16(x: u10, lut_lo: u16, lut_hi: u16) -> u16 {
    let frac = x[0:4] as u20;
    if lut_hi >= lut_lo {
        let delta = (lut_hi - lut_lo) as u20;
        lut_lo + (((delta * frac) >> u20:4) as u16)
    } else {
        let delta = (lut_lo - lut_hi) as u20;
        lut_lo - (((delta * frac) >> u20:4) as u16)
    }
}

// Gamma / PQ LUT linear interpolation: 10-bit input -> 12-bit output.
pub fn pq_lut_interp_10_to_12(x: u10, lut_lo: u12, lut_hi: u12) -> u12 {
    let frac = x[0:4] as u16;
    if lut_hi >= lut_lo {
        let delta = (lut_hi - lut_lo) as u16;
        lut_lo + (((delta * frac) >> u16:4) as u12)
    } else {
        let delta = (lut_lo - lut_hi) as u16;
        lut_lo - (((delta * frac) >> u16:4) as u12)
    }
}

// Convert 10-bit RGB from BT.709 to BT.2020 using 12-bit fixed-point (/4096) matrix.
pub fn bt709_to_bt2020(px: Rgb10) -> Rgb10 {
    let r = px.r as u22;
    let g = px.g as u22;
    let b = px.b as u22;

    let r_sum = (u22:2570 * r + u22:1349 * g + u22:177 * b) >> u22:12;
    let g_sum = (u22:283 * r + u22:3766 * g + u22:47 * b) >> u22:12;
    let b_sum = (u22:7 * r + u22:360 * g + u22:3729 * b) >> u22:12;

    Rgb10 {
        r: if r_sum > u22:1023 { u10:1023 } else { r_sum as u10 },
        g: if g_sum > u22:1023 { u10:1023 } else { g_sum as u10 },
        b: if b_sum > u22:1023 { u10:1023 } else { b_sum as u10 },
    }
}

// ============================================================================
// Procedures
// ============================================================================

//
// DcTimingProc
//

// Programmable CRTC display timing generator proc.
pub proc DcTimingProc {
    ctrl_in: chan<DcTimingIn> in;
    sig_out: chan<DcTimingOut> out;

    init {
        DcTimingState {
            h: u12:0,
            v: u12:490, // 640x480 v_active + v_fp
            frame_count: u32:0,
        }
    }

    config(ctrl_in: chan<DcTimingIn> in, sig_out: chan<DcTimingOut> out) {
        (ctrl_in, sig_out)
    }

    next(state: DcTimingState) {
        let (tok, ctrl) = recv(join(), ctrl_in);
        let vsync_line = ctrl.cfg.v_active + ctrl.cfg.v_fp;

        if !ctrl.enable {
            let idle_sig = DcTimingOut {
                h: u12:0,
                v: vsync_line,
                de: false,
                hs: !ctrl.cfg.hsync_pol,
                vs: !ctrl.cfg.vsync_pol,
                vsync_start: false,
                frame_count: state.frame_count,
            };
            send(tok, sig_out, idle_sig);
            DcTimingState {
                h: u12:0,
                v: vsync_line,
                frame_count: state.frame_count,
            }
        } else {
            let sig = eval_crtc_timing(state.h, state.v, ctrl.cfg);
            let out_sig = DcTimingOut {
                h: state.h,
                v: state.v,
                de: sig.de,
                hs: sig.hs,
                vs: sig.vs,
                vsync_start: sig.vsync_start,
                frame_count: state.frame_count,
            };
            send(tok, sig_out, out_sig);
            let (next_h, next_v) = advance_crtc_counters(state.h, state.v, ctrl.cfg);
            DcTimingState {
                h: next_h,
                v: next_v,
                frame_count: if sig.frame_wrap { state.frame_count + u32:1 } else { state.frame_count },
            }
        }
    }
}

// ============================================================================
// Unit Tests
// ============================================================================

#[test]
fn test_dc_crtc_timing_vga() {
    let vga = vga_640x480_timing();
    // Active pixel (0, 0): de=1, hs=1 (active low -> inactive), vs=1
    let s_act = eval_crtc_timing(u12:0, u12:0, vga);
    assert_eq(s_act.de, true);
    assert_eq(s_act.hs, true);
    assert_eq(s_act.vs, true);

    // HSYNC pulse at h = 656 (640 + 16), active low -> hs = false
    let s_hs = eval_crtc_timing(u12:656, u12:0, vga);
    assert_eq(s_hs.de, false);
    assert_eq(s_hs.hs, false);

    // VSYNC start at (0, 490), active low -> vs = false
    let s_vs = eval_crtc_timing(u12:0, u12:490, vga);
    assert_eq(s_vs.de, false);
    assert_eq(s_vs.vs, false);
    assert_eq(s_vs.vsync_start, true);

    // Last pixel of frame (799, 524) wraps to (0, 0)
    let s_end = eval_crtc_timing(u12:799, u12:524, vga);
    assert_eq(s_end.frame_wrap, true);
    assert_eq(advance_crtc_counters(u12:799, u12:524, vga), (u12:0, u12:0));
}

#[test]
fn test_dc_scanout_addr_and_watermarks() {
    // 640x480 RGBA8 (stride = 2560 = 0xA00), row 10, col 16, 4 bpp
    let addr = scanout_pixel_addr(u32:0x1C00_0000, u32:2560, u12:16, u12:10, u3:4);
    // 0x1C000000 + 25600 + 64 = 0x1C006440
    assert_eq(addr, u32:0x1C00_6440);
    assert_eq(scanout_line_addr(u32:0x1C00_0000, u32:2560, u12:16, u12:10, u3:4), u27:0x00E0_0322);

    assert_eq(dc_watermarks(u12:1000), (false, false));
    assert_eq(dc_watermarks(u12:600), (true, false));
    assert_eq(dc_watermarks(u12:200), (true, true));
}

#[test]
fn test_dc_pq_lut_and_bt2020() {
    // Midpoint interpolation (frac = 8 / 16 = 0.5): 0x1000 .. 0x2000 -> 0x1800
    assert_eq(pq_lut_interp_10_to_16(u10:0x028, u16:0x1000, u16:0x2000), u16:0x1800);
    // Quarter interpolation (frac = 4 / 16 = 0.25): 0x100 .. 0x500 -> 0x200
    assert_eq(pq_lut_interp_10_to_12(u10:0x044, u12:0x100, u12:0x500), u12:0x200);

    // Pure white (1023, 1023, 1023) -> ~1023 in BT.2020
    let w = bt709_to_bt2020(Rgb10 { r: u10:1023, g: u10:1023, b: u10:1023 });
    assert_eq(w.r, u10:1023);
    assert_eq(w.g, u10:1023);
    assert_eq(w.b, u10:1023);
}

#[test_proc]
proc test_dc_timing_proc {
    terminator: chan<bool> out;
    ctrl_p: chan<DcTimingIn> out;
    sig_c: chan<DcTimingOut> in;

    config(terminator: chan<bool> out) {
        let (ctrl_p, ctrl_c) = chan<DcTimingIn>("dc_ctrl");
        let (sig_p, sig_c) = chan<DcTimingOut>("dc_sig");
        spawn DcTimingProc(ctrl_c, sig_p);
        (terminator, ctrl_p, sig_c)
    }

    init { () }

    next(_: ()) {
        // Use a tiny 4x2 mode (h_total=8, v_total=4) to test full frame wrap in a few cycles
        let tiny_cfg = CrtcTiming {
            h_active: u12:4,
            h_fp: u12:1,
            h_sync: u12:2,
            h_bp: u12:1,
            v_active: u12:2,
            v_fp: u12:1,
            v_sync: u12:1,
            v_bp: u12:0,
            hsync_pol: false,
            vsync_pol: false,
        };

        // 1. Disabled -> resets to (0, v_active + v_fp) = (0, 3)
        let tok = send(join(), ctrl_p, DcTimingIn { enable: false, cfg: tiny_cfg });
        let (tok, sig0) = recv(tok, sig_c);
        assert_eq(sig0.h, u12:0);
        assert_eq(sig0.v, u12:3);
        assert_eq(sig0.de, false);

        // 2. Enabled at (0, 3) -> vsync_start=true, advances to (1, 3)
        let tok = send(tok, ctrl_p, DcTimingIn { enable: true, cfg: tiny_cfg });
        let (tok, sig1) = recv(tok, sig_c);
        assert_eq(sig1.vsync_start, true);
        assert_eq(sig1.vs, false);
        assert_eq(sig1.frame_count, u32:0);

        // Advance remaining 7 pixels of line 3 to wrap to (0, 0) and increment frame_count
        let tok = for (_, t): (u32, token) in u32:0..u32:7 {
            let t2 = send(t, ctrl_p, DcTimingIn { enable: true, cfg: tiny_cfg });
            let (t3, _) = recv(t2, sig_c);
            t3
        }(tok);

        let tok = send(tok, ctrl_p, DcTimingIn { enable: true, cfg: tiny_cfg });
        let (tok, sig_wrap) = recv(tok, sig_c);
        assert_eq(sig_wrap.h, u12:0);
        assert_eq(sig_wrap.v, u12:0);
        assert_eq(sig_wrap.de, true);
        assert_eq(sig_wrap.frame_count, u32:1);

        send(tok, terminator, true);
    }
}
