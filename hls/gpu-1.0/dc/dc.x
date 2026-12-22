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

//
// Multi-Display & HDMI 2.0 Mode / Scrambling Constants (ghci.md §3.2.5, §13)
//

pub const DC_MAX_DISPLAYS: u3 = u3:7;           // Maximum DISPLAY_COUNT in Word 23[23:21]
pub const DC_HDMI20_SCRAMBLE_KHZ: u32 = u32:340000; // HDMI 2.0 TMDS scrambling threshold (kHz)
pub const DC_MODE_ID_ARBITRARY: u32 = u32:0xFFFFFFFF; // mode_id for arbitrary monitor timings
pub const DC_MODE_STATUS_OK: u3 = u3:0;         // CMD_DISP_SET_MODE status: OK
pub const DC_MODE_STATUS_UNSUPPORTED: u3 = u3:1; // CMD_DISP_SET_MODE status: UNSUPPORTED
pub const DC_MODE_STATUS_INVALID_DESC: u3 = u3:3; // CMD_DISP_SET_MODE status: INVALID_DESC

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

//
// Multi-Display Capabilities, Mode Validation, and TMDS Scrambling Structures
//

// Display subsystem capabilities corresponding to ghci.md §3.2.5 Word 21..29.
pub struct DisplayCaps {
    pclk_min_khz: u32,                  // Word 21: minimum pixel clock (kHz)
    pclk_max_khz: u32,                  // Word 22: maximum pixel clock (kHz)
    arbitrary_pclk: bool,               // Word 23[16]: arbitrary pixel clock / timing supported
    tmds_scramble: bool,                // Word 23[17]: HDMI 2.0 TMDS scrambling (>340 MHz)
    has_cursor: bool,                   // Word 23[18]: hardware cursor plane present
    has_sense: bool,                    // Word 23[19]: sink hotplug / sense present
    has_i2c: bool,                      // Word 23[20]: DDC/EDID I2C master present
    display_count: u3,                  // Word 23[23:21]: active display count (1..7)
    max_hactive: u16,                   // Word 24[15:0]: max active horizontal pixels
    max_htotal: u16,                    // Word 24[31:16]: max total horizontal pixels
    max_vactive: u16,                   // Word 25[15:0]: max active vertical lines
    max_vtotal: u16,                    // Word 25[31:16]: max total vertical lines
    min_hfp: u8,                        // Word 28[7:0]: minimum horizontal front porch
    min_hsync: u8,                      // Word 28[15:8]: minimum horizontal sync width
    min_hbp: u8,                        // Word 28[23:16]: minimum horizontal back porch
    min_vfp: u8,                        // Word 29[7:0]: minimum vertical front porch
    min_vsync: u8,                      // Word 29[15:8]: minimum vertical sync width
    min_vbp: u8,                        // Word 29[23:16]: minimum vertical back porch
}

// Host-supplied display timing descriptor for CMD_DISP_SET_MODE (0x52).
pub struct DisplayModeDesc {
    pclk_khz: u32,                      // Requested pixel clock (kHz)
    hactive: u16,                       // Active horizontal pixels
    hsync_start: u16,                   // HSYNC start pixel
    hsync_end: u16,                     // HSYNC end pixel
    htotal: u16,                        // Total horizontal pixels
    vactive: u16,                       // Active vertical lines
    vsync_start: u16,                   // VSYNC start line
    vsync_end: u16,                     // VSYNC end line
    vtotal: u16,                        // Total vertical lines
    hsync_pos: bool,                    // HSYNC polarity (true=positive)
    vsync_pos: bool,                    // VSYNC polarity (true=positive)
}

// Result of evaluating a DisplayModeDesc against DisplayCaps.
pub struct ModeEvalResult {
    status: u3,                         // 0=OK, 1=UNSUPPORTED, 3=INVALID_DESC
    actual_pclk_khz: u32,               // Realized pixel clock (kHz)
    mode_id: u32,                       // 0xFFFFFFFF for arbitrary mode
    scramble_en: bool,                  // True when TMDS scrambling is active (>340 MHz)
}

// Multi-DC command routing decision for display_id.
pub struct DispRouteResult {
    valid: bool,                        // True if display_id < display_count
    dc_idx: u3,                         // Target DC instance index (0..6)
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

//
// Multi-Display Routing & Arbitrary HDMI Mode Validation (ghci.md §3.2.5, §13)
//

// Validate display_id against DISPLAY_COUNT and return target DC instance index.
pub fn route_disp_display_id(display_id: u32, display_count: u3) -> DispRouteResult {
    let valid = (display_count != u3:0) && (display_id < (display_count as u32));
    DispRouteResult {
        valid: valid,
        dc_idx: if valid { display_id as u3 } else { u3:0 },
    }
}

// Evaluate an arbitrary HDMI monitor timing descriptor against DisplayCaps.
pub fn eval_display_mode(mode: DisplayModeDesc, caps: DisplayCaps) -> ModeEvalResult {
    let bad_order = (mode.pclk_khz == u32:0) ||
                    (mode.hactive == u16:0) || (mode.vactive == u16:0) ||
                    (mode.hsync_start < mode.hactive) ||
                    (mode.hsync_end <= mode.hsync_start) ||
                    (mode.htotal < mode.hsync_end) ||
                    (mode.vsync_start < mode.vactive) ||
                    (mode.vsync_end <= mode.vsync_start) ||
                    (mode.vtotal < mode.vsync_end);

    if bad_order {
        ModeEvalResult {
            status: DC_MODE_STATUS_INVALID_DESC,
            actual_pclk_khz: u32:0,
            mode_id: DC_MODE_ID_ARBITRARY,
            scramble_en: false,
        }
    } else {
        let hfp = mode.hsync_start - mode.hactive;
        let hsync = mode.hsync_end - mode.hsync_start;
        let hbp = mode.htotal - mode.hsync_end;
        let vfp = mode.vsync_start - mode.vactive;
        let vsync = mode.vsync_end - mode.vsync_start;
        let vbp = mode.vtotal - mode.vsync_end;

        let limits_bad = (mode.hactive > caps.max_hactive) || (mode.htotal > caps.max_htotal) ||
                         (mode.vactive > caps.max_vactive) || (mode.vtotal > caps.max_vtotal) ||
                         (hfp < (caps.min_hfp as u16)) || (hsync < (caps.min_hsync as u16)) ||
                         (hbp < (caps.min_hbp as u16)) ||
                         (vfp < (caps.min_vfp as u16)) || (vsync < (caps.min_vsync as u16)) ||
                         (vbp < (caps.min_vbp as u16));

        let pclk_bad = !caps.arbitrary_pclk ||
                       (mode.pclk_khz < caps.pclk_min_khz) ||
                       (mode.pclk_khz > caps.pclk_max_khz);

        let needs_scramble = mode.pclk_khz > DC_HDMI20_SCRAMBLE_KHZ;
        let scramble_bad = needs_scramble && !caps.tmds_scramble;

        if limits_bad || pclk_bad || scramble_bad {
            ModeEvalResult {
                status: DC_MODE_STATUS_UNSUPPORTED,
                actual_pclk_khz: u32:0,
                mode_id: DC_MODE_ID_ARBITRARY,
                scramble_en: false,
            }
        } else {
            ModeEvalResult {
                status: DC_MODE_STATUS_OK,
                actual_pclk_khz: mode.pclk_khz,
                mode_id: DC_MODE_ID_ARBITRARY,
                scramble_en: needs_scramble,
            }
        }
    }
}

//
// HDMI 2.0 TMDS Scrambler (G(X) = 1 + X^11 + X^12 + X^13 + X^16)
//

// Return initial 16-bit LFSR seed for TMDS channel (0, 1, or 2).
pub fn tmds_lfsr_seed(ch: u2) -> u16 {
    if ch == u2:0 { u16:0xFFFF }
    else if ch == u2:1 { u16:0xFFFE }
    else { u16:0xFFFD }
}

// Advance HDMI 2.0 TMDS 16-bit LFSR by 8 bits; return (scramble_mask, next_lfsr).
pub fn tmds_lfsr_step8(lfsr: u16) -> (u8, u16) {
    let (mask, next_st) = for (i, (m, st)): (u4, (u8, u16)) in u4:0..u4:8 {
        let out_bit = st[15:16];
        let shifted = st << u16:1;
        let next_s = if out_bit == u1:1 { shifted ^ u16:0x3801 } else { shifted };
        let next_m = m | ((out_bit as u8) << (i as u8));
        (next_m, next_s)
    }((u8:0, lfsr));
    (mask, next_st)
}

// Scramble one 8-bit video byte during active DE when scramble_en is true.
pub fn tmds_scramble_byte(data: u8, lfsr: u16, scramble_en: bool, de: bool) -> (u8, u16) {
    if scramble_en && de {
        let (mask, next_lfsr) = tmds_lfsr_step8(lfsr);
        (data ^ mask, next_lfsr)
    } else {
        (data, lfsr)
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

#[test]
fn test_dc_multi_display_id_routing() {
    let r0 = route_disp_display_id(u32:0, u3:3);
    assert_eq(r0.valid, true);
    assert_eq(r0.dc_idx, u3:0);

    let r2 = route_disp_display_id(u32:2, u3:3);
    assert_eq(r2.valid, true);
    assert_eq(r2.dc_idx, u3:2);

    let r_oob = route_disp_display_id(u32:3, u3:3);
    assert_eq(r_oob.valid, false);
    assert_eq(r_oob.dc_idx, u3:0);

    let r_zero = route_disp_display_id(u32:0, u3:0);
    assert_eq(r_zero.valid, false);
}

#[test]
fn test_dc_arbitrary_mode_eval() {
    let full_caps = DisplayCaps {
        pclk_min_khz: u32:25000,
        pclk_max_khz: u32:600000,
        arbitrary_pclk: true,
        tmds_scramble: true,
        has_cursor: true,
        has_sense: true,
        has_i2c: true,
        display_count: u3:2,
        max_hactive: u16:3840,
        max_htotal: u16:4400,
        max_vactive: u16:2160,
        max_vtotal: u16:2250,
        min_hfp: u8:1,
        min_hsync: u8:1,
        min_hbp: u8:1,
        min_vfp: u8:1,
        min_vsync: u8:1,
        min_vbp: u8:1,
    };

    // 4K@60Hz (594 MHz) -> OK with TMDS scrambling enabled
    let mode_4k = DisplayModeDesc {
        pclk_khz: u32:594000,
        hactive: u16:3840,
        hsync_start: u16:4016,
        hsync_end: u16:4104,
        htotal: u16:4400,
        vactive: u16:2160,
        vsync_start: u16:2168,
        vsync_end: u16:2178,
        vtotal: u16:2250,
        hsync_pos: true,
        vsync_pos: true,
    };
    let res_4k = eval_display_mode(mode_4k, full_caps);
    assert_eq(res_4k.status, DC_MODE_STATUS_OK);
    assert_eq(res_4k.actual_pclk_khz, u32:594000);
    assert_eq(res_4k.mode_id, DC_MODE_ID_ARBITRARY);
    assert_eq(res_4k.scramble_en, true);

    // 1080p@60Hz (148.5 MHz) -> OK without TMDS scrambling
    let mode_1080p = DisplayModeDesc {
        pclk_khz: u32:148500,
        hactive: u16:1920,
        hsync_start: u16:2008,
        hsync_end: u16:2052,
        htotal: u16:2200,
        vactive: u16:1080,
        vsync_start: u16:1084,
        vsync_end: u16:1089,
        vtotal: u16:1125,
        hsync_pos: true,
        vsync_pos: true,
    };
    let res_1080p = eval_display_mode(mode_1080p, full_caps);
    assert_eq(res_1080p.status, DC_MODE_STATUS_OK);
    assert_eq(res_1080p.scramble_en, false);

    // Out-of-range pclk -> UNSUPPORTED
    let mode_fast = DisplayModeDesc { pclk_khz: u32:700000, ..mode_4k };
    let res_fast = eval_display_mode(mode_fast, full_caps);
    assert_eq(res_fast.status, DC_MODE_STATUS_UNSUPPORTED);

    // Invalid sync ordering -> INVALID_DESC
    let mode_bad = DisplayModeDesc { vsync_end: u16:2165, ..mode_4k };
    let res_bad = eval_display_mode(mode_bad, full_caps);
    assert_eq(res_bad.status, DC_MODE_STATUS_INVALID_DESC);
}

#[test]
fn test_dc_tmds_scramble_lfsr() {
    let seed0 = tmds_lfsr_seed(u2:0);
    let seed1 = tmds_lfsr_seed(u2:1);
    let seed2 = tmds_lfsr_seed(u2:2);
    assert_eq(seed0, u16:0xFFFF);
    assert_eq(seed1, u16:0xFFFE);
    assert_eq(seed2, u16:0xFFFD);

    // Scramble and unscramble round-trip on active DE
    let (enc, next_s) = tmds_scramble_byte(u8:0xA5, seed0, true, true);
    let (dec, _) = tmds_scramble_byte(enc, seed0, true, true);
    assert_eq(dec, u8:0xA5);
    assert_eq(next_s != seed0, true);

    // Bypass when scramble_en == false or de == false
    let (byp, same_s) = tmds_scramble_byte(u8:0xA5, seed0, false, true);
    assert_eq(byp, u8:0xA5);
    assert_eq(same_s, seed0);
}
