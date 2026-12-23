// Lumiere GPU
// Copyright (c) 2026, Awe Morris.
//
// 2D & MSAA Resolve Blitter Engine (atg_blt_2d, atg_blt_rsv, GHCI 1.1 / atg1.md §5.8)

import common.gpu_types;
import common.fp_lib;
import fmt.fmt;

// ============================================================================
// Constants
// ============================================================================

//
// Blitter Operations (opcode selected by BltCmd.op, atg1.md §5.8)
//

pub const BLT_OP_FILL: u3 = u3:0;                               // Solid color fill (32/64/128-bit)
pub const BLT_OP_COPY_2D: u3 = u3:1;                            // 2D strided rectangle copy
pub const BLT_OP_COPY_3D: u3 = u3:2;                            // 3D slice-strided volume copy
pub const BLT_OP_RESOLVE: u3 = u3:3;                            // MSAA 2x/4x resolve
pub const BLT_OP_TILE: u3 = u3:4;                               // 4x4 tile pack (CAP_BLT_TILE)
pub const BLT_OP_UNTILE: u3 = u3:5;                             // 4x4 tile unpack (CAP_BLT_TILE)
pub const BLT_OP_BLEND: u3 = u3:6;                              // 2D alpha blend-over (CAP_BLT_BLEND)
pub const BLT_OP_BLIT_SCALE: u3 = u3:7;                         // CMD_BLIT (0x42) scaled/mirrored blit

//
// Pixel Width Encodings (bytes per pixel)
//

pub const BLT_PX_32B: u5 = u5:4;                                // 32-bit pixel (RGBA8/BGRA8)
pub const BLT_PX_64B: u5 = u5:8;                                // 64-bit pixel (RGBA16F)
pub const BLT_PX_128B: u5 = u5:16;                              // 128-bit pixel (RGBA32F)

// ============================================================================
// Structs
// ============================================================================

//
// Blitter Command & Response Structures
//

// Blitter command descriptor issued by Command Processor.
pub struct BltCmd {
    op: u3,                             // Blitter operation (BLT_OP_*)
    px_bytes: u5,                       // Bytes per pixel (BLT_PX_*)
    src_base: u64,                      // Source surface base physical address
    src_row_stride: u32,                // Source row stride in bytes
    src_slice_stride: u32,              // Source 3D slice stride in bytes
    dst_base: u64,                      // Destination surface base physical address
    dst_row_stride: u32,                // Destination row stride in bytes
    dst_slice_stride: u32,              // Destination 3D slice stride in bytes
    src_x: u16,                         // Source origin X (in pixels/bytes)
    src_y: u16,                         // Source origin Y
    dst_x: u16,                         // Destination origin X
    dst_y: u16,                         // Destination origin Y
    z: u16,                             // 3D slice Z index
    w: u16,                             // Transfer width in pixels
    h: u16,                             // Transfer height in pixels
    clip_min_x: u16,                    // Scissor inclusive min X
    clip_min_y: u16,                    // Scissor inclusive min Y
    clip_max_x: u16,                    // Scissor exclusive max X
    clip_max_y: u16,                    // Scissor exclusive max Y
    fill_color: u32[4],                 // 128-bit solid fill pattern
    msaa_samples: u32[4],               // 4x MSAA packed RGBA8 samples for resolve test
    resolve_fmt: u8,                    // GHCI format ID for BLT_OP_RESOLVE
    resolve_mode: u2,                   // CMD_RESOLVE_IMAGE 2-bit mode (0=Avg,1=Min,2=Max,3=Sample0)
    resolve_samples: u8,                // MSAA sample count (2 or 4) for BLT_OP_RESOLVE
    chk: bool,                          // Session protection check enable
    slot: u6,                           // Protection slot index
    session: u4,                        // Hardware session ID
    is_protected_session: bool,         // Active session PROTECTED flag
    dst_protected: bool,                // Destination page PROTECTED flag
    dst_host_visible: bool,             // Destination page host-visible flag
}

// Scissor-clipped destination rectangle.
pub struct BltRect {
    x: u16,                             // Clipped origin X
    y: u16,                             // Clipped origin Y
    w: u16,                             // Clipped width (0 if empty)
    h: u16,                             // Clipped height (0 if empty)
    valid: bool,                        // True if clipped area is non-empty
}

// Blitter completion response and debug/verification outputs.
pub struct BltRsp {
    done: bool,                         // True when command completed without error
    fault_kind: u4,                     // GHCI_FAULT_KIND_* (0=NONE, 5=AXI, 6=PROT, 1=INVALID_OP)
    clipped_rect: BltRect,              // Resulting scissor-clipped rectangle
    src_addr: u64,                      // Computed starting source byte address
    dst_addr: u64,                      // Computed starting destination byte address
    fill_data: u32[4],                  // Replicated fill pattern
    resolved_px: u32,                   // Resolved MSAA pixel (for BLT_OP_RESOLVE)
    ops_completed: u32,                 // Cumulative operations completed
}

// FSM phase for BltNocProc multi-pixel, multi-row transfers.
pub enum BltNocPhase : u2 {
    IDLE = 0,                           // Waiting for next BltCmd
    COPY_RD = 1,                        // Reading source pixel/line for COPY/TILE/UNTILE
    COPY_WR = 2,                        // Writing shifted/tiled pixel to destination
    ROW_WR = 3,                         // Writing FILL/BLEND/RESOLVE pixel
}

// Persistent FSM state for BltNocProc supporting arbitrary rect.w x rect.h transfers.
pub struct BltNocState {
    phase: BltNocPhase,                 // Active FSM phase
    cmd: BltCmd,                        // Latched BltCmd descriptor
    rect: BltRect,                      // Scissor-clipped destination rectangle
    eff_src_x: u16,                     // Clip-adjusted source X
    eff_src_y: u16,                     // Clip-adjusted source Y
    src_addr: u64,                      // Starting source byte address
    dst_addr: u64,                      // Starting destination byte address
    fill_data: u32[4],                  // Replicated fill pattern
    resolved_px: u32,                   // Resolved MSAA pixel
    col_idx: u16,                       // Current pixel X offset within [0, rect.w)
    row_idx: u16,                       // Current row Y offset within [0, rect.h)
    rd_line: u32[8],                    // Latched 256-bit source read line
    ops_completed: u32,                 // Cumulative operations completed
}

// ============================================================================
// Functions
// ============================================================================

//
// Scissor Clipping & 2D/3D/Tile Address Generation
//

// Clip a destination rectangle against scissor bounds; valid=false if empty.
pub fn blt_clip_rect(
    x: u16, y: u16, w: u16, h: u16,
    clip_min_x: u16, clip_min_y: u16, clip_max_x: u16, clip_max_y: u16
) -> BltRect {
    let x0 = if x > clip_min_x { x } else { clip_min_x };
    let y0 = if y > clip_min_y { y } else { clip_min_y };
    let rx1 = (x as u17) + (w as u17);
    let ry1 = (y as u17) + (h as u17);
    let cx1 = clip_max_x as u17;
    let cy1 = clip_max_y as u17;
    let x1 = (if rx1 < cx1 { rx1 } else { cx1 })[0:16];
    let y1 = (if ry1 < cy1 { ry1 } else { cy1 })[0:16];
    let valid = (x1 > x0) && (y1 > y0);
    BltRect {
        x: if valid { x0 } else { u16:0 },
        y: if valid { y0 } else { u16:0 },
        w: if valid { x1 - x0 } else { u16:0 },
        h: if valid { y1 - y0 } else { u16:0 },
        valid: valid,
    }
}

// Compute 64-bit byte address at (x, y) in a 2D strided surface.
pub fn blt_2d_addr(base: u64, row_stride: u32, x: u16, y: u16, px_bytes: u5) -> u64 {
    base + (y as u64) * (row_stride as u64) + (x as u64) * (px_bytes as u64)
}

// Compute 64-bit byte address at (x_byte, y, z) in a 3D slice-strided surface.
pub fn blt_3d_addr(
    base: u64, row_stride: u32, slice_stride: u32,
    x_byte: u32, y: u16, z: u16
) -> u64 {
    base + (z as u64) * (slice_stride as u64) + (y as u64) * (row_stride as u64) + (x_byte as u64)
}

// Compute 4x4 tile byte offset for CAP_BLT_TILE (TILE/UNTILE).
pub fn blt_tile_4x4_addr(base: u64, tiles_per_row: u16, x: u16, y: u16, px_bytes: u5) -> u64 {
    let tx = (x >> u16:2) as u64;
    let ty = (y >> u16:2) as u64;
    let lx = (x & u16:3) as u64;
    let ly = (y & u16:3) as u64;
    let tile_idx = ty * (tiles_per_row as u64) + tx;
    let px_in_tile = ly * u64:4 + lx;
    base + (tile_idx * u64:16 + px_in_tile) * (px_bytes as u64)
}

// Compute mirrored/scaled source coordinate for CMD_BLIT (0x42).
pub fn blt_mirror_coord(coord: u16, start: u16, end: u16, mirror: bool) -> u16 {
    if mirror { end - u16:1 - (coord - start) } else { coord }
}

// Compute 32-bit AMB byte-enable mask for a pixel width and 32B line byte offset (overflow-safe).
pub fn blt_amb_be(px_bytes: u5, byte_offset: u5) -> u32 {
    let base_mask: u64 = match px_bytes {
        BLT_PX_32B => u64:0x000F,
        BLT_PX_64B => u64:0x00FF,
        BLT_PX_128B => u64:0xFFFF,
        _ => u64:0x000F,
    };
    ((base_mask << (byte_offset as u64)) & u64:0xFFFF_FFFF) as u32
}

//
// Solid Fill Replication (spec/gpu/blt/atg_blt_2d.md)
//

// Replicate 32-bit, 64-bit, or 128-bit fill color across a 128-bit pixel word.
pub fn blt_solid_fill_pixel(color: u32[4], px_bytes: u5) -> u32[4] {
    match px_bytes {
        BLT_PX_32B => [color[0], color[0], color[0], color[0]],
        BLT_PX_64B => [color[0], color[1], color[0], color[1]],
        _ => color,
    }
}

//
// MSAA Resolve Averaging & GHCI 1.1 Resolve Modes (atg_blt_rsv, §7.3 0x44)
//

// Round-to-nearest-even division by 4 on a 10-bit sum (0..1020) -> u8.
fn rne_div4_u10(sum: u10) -> u8 {
    let q = sum[2:10];
    let rem = sum[0:2];
    let round_up = (rem > u2:2) || ((rem == u2:2) && q[0:1]);
    if round_up && (q < u8:255) { q + u8:1 } else { q }
}

// Resolve 4x MSAA packed RGBA8_UNORM samples by averaging each channel with RNE.
pub fn blt_resolve_unorm8_4x(samples: u32[4]) -> u32 {
    let r = rne_div4_u10((samples[0][0:8] as u10) + (samples[1][0:8] as u10) + (samples[2][0:8] as u10) + (samples[3][0:8] as u10));
    let g = rne_div4_u10((samples[0][8:16] as u10) + (samples[1][8:16] as u10) + (samples[2][8:16] as u10) + (samples[3][8:16] as u10));
    let b = rne_div4_u10((samples[0][16:24] as u10) + (samples[1][16:24] as u10) + (samples[2][16:24] as u10) + (samples[3][16:24] as u10));
    let a = rne_div4_u10((samples[0][24:32] as u10) + (samples[1][24:32] as u10) + (samples[2][24:32] as u10) + (samples[3][24:32] as u10));
    ((a as u32) << u32:24) | ((b as u32) << u32:16) | ((g as u32) << u32:8) | (r as u32)
}

// Resolve 4x MSAA sRGB RGBA8 samples in linear space (decode -> average -> encode, atg_blt_rsv).
pub fn blt_resolve_srgb8_4x(samples: u32[4]) -> u32 {
    let d0 = fmt::fmt_decode_rgba8_srgb(samples[0]);
    let d1 = fmt::fmt_decode_rgba8_srgb(samples[1]);
    let d2 = fmt::fmt_decode_rgba8_srgb(samples[2]);
    let d3 = fmt::fmt_decode_rgba8_srgb(samples[3]);
    let quarter = u32:0x3E800000;
    let avg = gpu_types::RgbaF32 {
        r: fp_lib::fp32_mul(fp_lib::fp32_add(fp_lib::fp32_add(d0.r, d1.r), fp_lib::fp32_add(d2.r, d3.r)), quarter),
        g: fp_lib::fp32_mul(fp_lib::fp32_add(fp_lib::fp32_add(d0.g, d1.g), fp_lib::fp32_add(d2.g, d3.g)), quarter),
        b: fp_lib::fp32_mul(fp_lib::fp32_add(fp_lib::fp32_add(d0.b, d1.b), fp_lib::fp32_add(d2.b, d3.b)), quarter),
        a: fp_lib::fp32_mul(fp_lib::fp32_add(fp_lib::fp32_add(d0.a, d1.a), fp_lib::fp32_add(d2.a, d3.a)), quarter),
    };
    fmt::fmt_encode_rgba8_srgb(avg)
}

// Resolve 4x MSAA packed RGBA8 samples by 2-bit CMD_RESOLVE_IMAGE mode (0=Avg, 1=Min, 2=Max, 3=SampleZero) and format.
pub fn blt_resolve_dispatch(samples: u32[4], format: u8, mode: u2) -> u32 {
    let is_srgb = (format == gpu_types::GHCI_FMT_R8G8B8A8_SRGB) ||
                  (format == gpu_types::GHCI_FMT_B8G8R8A8_SRGB);
    match mode {
        u2:0 => if is_srgb { blt_resolve_srgb8_4x(samples) } else { blt_resolve_unorm8_4x(samples) },
        u2:1 => {
            let (mr, mg, mb, ma) = for (i, acc): (u32, (u8, u8, u8, u8)) in u32:0..u32:4 {
                let s = samples[i];
                let (cr, cg, cb, ca) = (s[0:8], s[8:16], s[16:24], s[24:32]);
                let (ar, ag, ab, aa) = acc;
                (if cr < ar { cr } else { ar },
                 if cg < ag { cg } else { ag },
                 if cb < ab { cb } else { ab },
                 if ca < aa { ca } else { aa })
            }((u8:255, u8:255, u8:255, u8:255));
            (mr as u32) | ((mg as u32) << u32:8) | ((mb as u32) << u32:16) | ((ma as u32) << u32:24)
        },
        u2:2 => {
            let (mr, mg, mb, ma) = for (i, acc): (u32, (u8, u8, u8, u8)) in u32:0..u32:4 {
                let s = samples[i];
                let (cr, cg, cb, ca) = (s[0:8], s[8:16], s[16:24], s[24:32]);
                let (ar, ag, ab, aa) = acc;
                (if cr > ar { cr } else { ar },
                 if cg > ag { cg } else { ag },
                 if cb > ab { cb } else { ab },
                 if ca > aa { ca } else { aa })
            }((u8:0, u8:0, u8:0, u8:0));
            (mr as u32) | ((mg as u32) << u32:8) | ((mb as u32) << u32:16) | ((ma as u32) << u32:24)
        },
        _ => samples[0],
    }
}

// Validate CMD_COPY_IMAGE (0x41) dw10[13:0] (format, src_tiled, dst_tiled, aspect, samples_log2) per §7.3 & §16.1.
pub fn blt_validate_copy_image_cfg(
    dw10: u32,
    cap_blt: bool,
    cap_msaa: bool,
    cap_blt_tile: bool,
) -> u4 {
    let format = dw10[0:8];
    let info = fmt::fmt_get_info(format);
    let src_tiled = dw10[8:9] == u1:1;
    let dst_tiled = dw10[9:10] == u1:1;
    let aspect = dw10[10:12];
    let samples_log2 = dw10[12:14];
    let rsvd_hi = dw10[14:32] != u18:0;
    let is_combined_ds = (format == gpu_types::GHCI_FMT_D24_UNORM_S8_UINT) ||
                         (format == gpu_types::GHCI_FMT_D32_SFLOAT_S8_UINT);
    let tiled_fmt_ok = (info.bw == u5:1) &&
                       ((info.bytes_per_block == u8:2) || (info.bytes_per_block == u8:4));
    if !cap_blt {
        gpu_types::GHCI_FAULT_KIND_KICK_ABSENT
    } else if (samples_log2 > u2:0) && (samples_log2 != u2:3) && !cap_msaa {
        gpu_types::GHCI_FAULT_KIND_KICK_ABSENT
    } else if (src_tiled || dst_tiled) && !cap_blt_tile {
        gpu_types::GHCI_FAULT_KIND_KICK_ABSENT
    } else if !info.valid || rsvd_hi || (aspect == u2:3) || (samples_log2 == u2:3) ||
              ((aspect != u2:0) && !is_combined_ds) ||
              ((samples_log2 > u2:0) && (src_tiled || dst_tiled)) ||
              ((src_tiled || dst_tiled) && !tiled_fmt_ok) {
        gpu_types::GHCI_FAULT_KIND_INVALID_OP
    } else {
        gpu_types::GHCI_FAULT_KIND_NONE
    }
}

// Validate CMD_COPY_IMAGE (0x41) dw10 using compile-time CFG_* flags.
pub fn blt_validate_copy_image(dw10: u32) -> u4 {
    blt_validate_copy_image_cfg(
        dw10, gpu_types::CFG_HAS_BLT, gpu_types::CFG_ENABLE_MSAA, gpu_types::CFG_BLT_ENABLE_TILE,
    )
}

// Validate CMD_RESOLVE_IMAGE (0x44) 2-bit params[9:8] mode (0=Average, 1=Min, 2=Max, 3=SampleZero) vs format.
pub fn blt_validate_resolve(format: u8, mode: u2, sample_count: u8) -> u4 {
    let info = fmt::fmt_get_info(format);
    let is_int_or_ds = (info.fmt_type == gpu_types::ATG_FMT_UINT) ||
                       (info.fmt_type == gpu_types::ATG_FMT_SINT) ||
                       info.is_depth || info.is_stencil;
    if !gpu_types::CFG_HAS_BLT || !gpu_types::CFG_ENABLE_MSAA {
        gpu_types::GHCI_FAULT_KIND_KICK_ABSENT
    } else if !info.valid || ((sample_count != u8:2) && (sample_count != u8:4)) ||
              ((mode == u2:0) && is_int_or_ds) {
        gpu_types::GHCI_FAULT_KIND_INVALID_OP
    } else {
        gpu_types::GHCI_FAULT_KIND_NONE
    }
}

// Shift a 256-bit line from src_off to dst_off byte offset when src_addr[0:5] != dst_addr[0:5].
pub fn blt_shift_line(rdata: u32[8], src_off: u5, dst_off: u5) -> u32[8] {
    if src_off == dst_off {
        rdata
    } else {
        let packed = (rdata[0] as uN[256]) |
                     ((rdata[1] as uN[256]) << uN[256]:32) |
                     ((rdata[2] as uN[256]) << uN[256]:64) |
                     ((rdata[3] as uN[256]) << uN[256]:96) |
                     ((rdata[4] as uN[256]) << uN[256]:128) |
                     ((rdata[5] as uN[256]) << uN[256]:160) |
                     ((rdata[6] as uN[256]) << uN[256]:192) |
                     ((rdata[7] as uN[256]) << uN[256]:224);
        let shifted = if dst_off > src_off {
            packed << (((dst_off - src_off) as uN[256]) * uN[256]:8)
        } else {
            packed >> (((src_off - dst_off) as uN[256]) * uN[256]:8)
        };
        [
            shifted[0:32], shifted[32:64], shifted[64:96], shifted[96:128],
            shifted[128:160], shifted[160:192], shifted[192:224], shifted[224:256],
        ]
    }
}

// Compute 4-pixel-wide 4x4 tiles per row via power-of-2 shift (no combinational udiv).
pub fn blt_tiles_per_row(row_stride: u32, px_bytes: u5) -> u16 {
    let raw = match px_bytes {
        BLT_PX_32B => (row_stride >> u32:4)[0:16],
        BLT_PX_64B => (row_stride >> u32:5)[0:16],
        _ => (row_stride >> u32:6)[0:16],
    };
    if raw > u16:0 { raw } else { u16:1 }
}

// Return a zero-initialized BltCmd for BltNocState::init.
pub fn zero_blt_cmd() -> BltCmd {
    BltCmd {
        op: BLT_OP_FILL, px_bytes: BLT_PX_32B,
        src_base: u64:0, src_row_stride: u32:0, src_slice_stride: u32:0,
        dst_base: u64:0, dst_row_stride: u32:0, dst_slice_stride: u32:0,
        src_x: u16:0, src_y: u16:0, dst_x: u16:0, dst_y: u16:0, z: u16:0,
        w: u16:0, h: u16:0, clip_min_x: u16:0, clip_min_y: u16:0,
        clip_max_x: u16:0, clip_max_y: u16:0,
        fill_color: u32[4]:[u32:0, ...], msaa_samples: u32[4]:[u32:0, ...],
        resolve_fmt: gpu_types::GHCI_FMT_R8G8B8A8_UNORM, resolve_mode: u2:0, resolve_samples: u8:4,
        chk: false, slot: u6:0, session: u4:0,
        is_protected_session: false, dst_protected: false, dst_host_visible: false,
    }
}

// ============================================================================
// Procedures
// ============================================================================

//
// BltEngineProc (Pure Request/Response Behavioral Model)
//

// Blitter engine proc executing clip, address generation, solid fill, and MSAA resolve.
pub proc BltEngineProc {
    cmd_r: chan<BltCmd> in;
    rsp_s: chan<BltRsp> out;

    init { u32:0 }

    config(cmd_r: chan<BltCmd> in, rsp_s: chan<BltRsp> out) {
        (cmd_r, rsp_s)
    }

    next(ops_completed: u32) {
        let (tok, cmd) = recv(join(), cmd_r);
        let rect = blt_clip_rect(
            cmd.dst_x, cmd.dst_y, cmd.w, cmd.h,
            cmd.clip_min_x, cmd.clip_min_y, cmd.clip_max_x, cmd.clip_max_y
        );
        let (src_addr, dst_addr) = match cmd.op {
            BLT_OP_COPY_3D => (
                blt_3d_addr(cmd.src_base, cmd.src_row_stride, cmd.src_slice_stride, (cmd.src_x as u32) * (cmd.px_bytes as u32), cmd.src_y, cmd.z),
                blt_3d_addr(cmd.dst_base, cmd.dst_row_stride, cmd.dst_slice_stride, (rect.x as u32) * (cmd.px_bytes as u32), rect.y, cmd.z)
            ),
            _ => (
                blt_2d_addr(cmd.src_base, cmd.src_row_stride, cmd.src_x, cmd.src_y, cmd.px_bytes),
                blt_2d_addr(cmd.dst_base, cmd.dst_row_stride, rect.x, rect.y, cmd.px_bytes)
            ),
        };
        let fill_data = blt_solid_fill_pixel(cmd.fill_color, cmd.px_bytes);
        let resolved_px = blt_resolve_unorm8_4x(cmd.msaa_samples);
        let next_ops = ops_completed + u32:1;

        send(tok, rsp_s, BltRsp {
            done: true,
            fault_kind: gpu_types::GHCI_FAULT_KIND_NONE,
            clipped_rect: rect,
            src_addr: src_addr,
            dst_addr: dst_addr,
            fill_data: fill_data,
            resolved_px: resolved_px,
            ops_completed: next_ops,
        });
        next_ops
    }
}

//
// BltNocProc (AMBA NoC-Integrated Blitter, atg_blt + atg_blt_port)
//

// AMBA NoC-integrated blitter proc issuing real read->write COPY/TILE/UNTILE and FILL/RESOLVE over AmbReq/AmbRsp.
pub proc BltNocProc {
    cmd_r: chan<BltCmd> in;
    rsp_s: chan<BltRsp> out;
    amb_req_s: chan<gpu_types::AmbReq> out;
    amb_rsp_r: chan<gpu_types::AmbRsp> in;

    init {
        BltNocState {
            phase: BltNocPhase::IDLE,
            cmd: zero_blt_cmd(),
            rect: BltRect { x: u16:0, y: u16:0, w: u16:0, h: u16:0, valid: false },
            eff_src_x: u16:0,
            eff_src_y: u16:0,
            src_addr: u64:0,
            dst_addr: u64:0,
            fill_data: u32[4]:[u32:0, ...],
            resolved_px: u32:0,
            col_idx: u16:0,
            row_idx: u16:0,
            rd_line: u32[8]:[u32:0, ...],
            ops_completed: u32:0,
        }
    }

    config(
        cmd_r: chan<BltCmd> in,
        rsp_s: chan<BltRsp> out,
        amb_req_s: chan<gpu_types::AmbReq> out,
        amb_rsp_r: chan<gpu_types::AmbRsp> in,
    ) {
        (cmd_r, rsp_s, amb_req_s, amb_rsp_r)
    }

    next(state: BltNocState) {
        if state.phase == BltNocPhase::IDLE {
            let (tok, cmd) = recv(join(), cmd_r);
            let rect = blt_clip_rect(
                cmd.dst_x, cmd.dst_y, cmd.w, cmd.h,
                cmd.clip_min_x, cmd.clip_min_y, cmd.clip_max_x, cmd.clip_max_y
            );
            let clip_dx = if rect.valid && (rect.x > cmd.dst_x) { rect.x - cmd.dst_x } else { u16:0 };
            let clip_dy = if rect.valid && (rect.y > cmd.dst_y) { rect.y - cmd.dst_y } else { u16:0 };
            let eff_src_x = cmd.src_x + clip_dx;
            let eff_src_y = cmd.src_y + clip_dy;
            let (src_addr, dst_addr) = match cmd.op {
                BLT_OP_COPY_3D => (
                    blt_3d_addr(cmd.src_base, cmd.src_row_stride, cmd.src_slice_stride,
                                (eff_src_x as u32) * (cmd.px_bytes as u32), eff_src_y, cmd.z),
                    blt_3d_addr(cmd.dst_base, cmd.dst_row_stride, cmd.dst_slice_stride,
                                (rect.x as u32) * (cmd.px_bytes as u32), rect.y, cmd.z)
                ),
                BLT_OP_TILE => {
                    let tpr = blt_tiles_per_row(cmd.dst_row_stride, cmd.px_bytes);
                    (
                        blt_2d_addr(cmd.src_base, cmd.src_row_stride, eff_src_x, eff_src_y, cmd.px_bytes),
                        blt_tile_4x4_addr(cmd.dst_base, tpr, rect.x, rect.y, cmd.px_bytes)
                    )
                },
                BLT_OP_UNTILE => {
                    let tpr = blt_tiles_per_row(cmd.src_row_stride, cmd.px_bytes);
                    (
                        blt_tile_4x4_addr(cmd.src_base, tpr, eff_src_x, eff_src_y, cmd.px_bytes),
                        blt_2d_addr(cmd.dst_base, cmd.dst_row_stride, rect.x, rect.y, cmd.px_bytes)
                    )
                },
                _ => (
                    blt_2d_addr(cmd.src_base, cmd.src_row_stride, eff_src_x, eff_src_y, cmd.px_bytes),
                    blt_2d_addr(cmd.dst_base, cmd.dst_row_stride, rect.x, rect.y, cmd.px_bytes)
                ),
            };
            let fill_data = blt_solid_fill_pixel(cmd.fill_color, cmd.px_bytes);
            let resolved_px = blt_resolve_dispatch(cmd.msaa_samples, cmd.resolve_fmt, cmd.resolve_mode);

            let pm_fault = if gpu_types::CFG_ENABLE_PROTECTED_MEMORY {
                gpu_types::ghci_vm_protected_fault_kind(
                    cmd.is_protected_session, true, cmd.dst_protected, cmd.dst_host_visible,
                    gpu_types::CFG_CAP_MMU,
                )
            } else {
                gpu_types::GHCI_FAULT_KIND_NONE
            };
            let tile_absent = ((cmd.op == BLT_OP_TILE) || (cmd.op == BLT_OP_UNTILE)) &&
                              !gpu_types::CFG_BLT_ENABLE_TILE;
            let blend_absent = (cmd.op == BLT_OP_BLEND) && !gpu_types::CFG_BLT_ENABLE_BLEND;
            let scale_absent = (cmd.op == BLT_OP_BLIT_SCALE) && !gpu_types::CFG_BLT_ENABLE_SCALE;
            let resolve_fault = if cmd.op == BLT_OP_RESOLVE {
                blt_validate_resolve(cmd.resolve_fmt, cmd.resolve_mode, cmd.resolve_samples)
            } else {
                gpu_types::GHCI_FAULT_KIND_NONE
            };

            let pre_fault = if !gpu_types::CFG_HAS_BLT {
                gpu_types::GHCI_FAULT_KIND_KICK_ABSENT
            } else if !rect.valid {
                gpu_types::GHCI_FAULT_KIND_NONE
            } else if tile_absent || blend_absent || scale_absent {
                gpu_types::GHCI_FAULT_KIND_KICK_ABSENT
            } else if resolve_fault != gpu_types::GHCI_FAULT_KIND_NONE {
                resolve_fault
            } else {
                pm_fault
            };

            if !gpu_types::CFG_HAS_BLT || !rect.valid || (pre_fault != gpu_types::GHCI_FAULT_KIND_NONE) {
                let next_ops = state.ops_completed + u32:1;
                send(tok, rsp_s, BltRsp {
                    done: gpu_types::CFG_HAS_BLT && !rect.valid,
                    fault_kind: pre_fault,
                    clipped_rect: rect,
                    src_addr: src_addr,
                    dst_addr: dst_addr,
                    fill_data: fill_data,
                    resolved_px: resolved_px,
                    ops_completed: next_ops,
                });
                BltNocState { ops_completed: next_ops, ..state }
            } else {
                let is_copy_rd = (cmd.op == BLT_OP_COPY_2D) || (cmd.op == BLT_OP_COPY_3D) ||
                                 (cmd.op == BLT_OP_TILE) || (cmd.op == BLT_OP_UNTILE);
                let next_phase = if is_copy_rd { BltNocPhase::COPY_RD } else { BltNocPhase::ROW_WR };
                BltNocState {
                    phase: next_phase,
                    cmd: cmd,
                    rect: rect,
                    eff_src_x: eff_src_x,
                    eff_src_y: eff_src_y,
                    src_addr: src_addr,
                    dst_addr: dst_addr,
                    fill_data: fill_data,
                    resolved_px: resolved_px,
                    col_idx: u16:0,
                    row_idx: u16:0,
                    rd_line: u32[8]:[u32:0, ...],
                    ops_completed: state.ops_completed,
                }
            }
        } else if state.phase == BltNocPhase::COPY_RD {
            let req_tag = state.ops_completed[0:8];
            let sx = state.eff_src_x + state.col_idx;
            let sy = state.eff_src_y + state.row_idx;
            let px_src = match state.cmd.op {
                BLT_OP_COPY_3D => blt_3d_addr(
                    state.cmd.src_base, state.cmd.src_row_stride, state.cmd.src_slice_stride,
                    (sx as u32) * (state.cmd.px_bytes as u32), sy, state.cmd.z
                ),
                BLT_OP_UNTILE => {
                    let tpr = blt_tiles_per_row(state.cmd.src_row_stride, state.cmd.px_bytes);
                    blt_tile_4x4_addr(state.cmd.src_base, tpr, sx, sy, state.cmd.px_bytes)
                },
                _ => blt_2d_addr(state.cmd.src_base, state.cmd.src_row_stride, sx, sy, state.cmd.px_bytes),
            };
            let rreq = gpu_types::AmbReq {
                write: false,
                line: gpu_types::amb_addr_to_line(px_src),
                be: u32:0xFFFF_FFFF,
                wdata: u32[8]:[u32:0, ...],
                tag: req_tag,
                chk: state.cmd.chk,
                tbl: false,
                slot: state.cmd.slot,
                session: state.cmd.session,
                exec_type: gpu_types::AMB_EXEC_READ,
            };
            let tok = send(join(), amb_req_s, rreq);
            let (tok, rrsp) = recv(tok, amb_rsp_r);
            if rrsp.error {
                let next_ops = state.ops_completed + u32:1;
                send(tok, rsp_s, BltRsp {
                    done: false,
                    fault_kind: gpu_types::GHCI_FAULT_KIND_AXI_ERROR,
                    clipped_rect: state.rect,
                    src_addr: state.src_addr,
                    dst_addr: state.dst_addr,
                    fill_data: state.fill_data,
                    resolved_px: state.resolved_px,
                    ops_completed: next_ops,
                });
                BltNocState { phase: BltNocPhase::IDLE, ops_completed: next_ops, ..state }
            } else {
                BltNocState { phase: BltNocPhase::COPY_WR, rd_line: rrsp.rdata, ..state }
            }
        } else if state.phase == BltNocPhase::COPY_WR {
            let req_tag = state.ops_completed[0:8];
            let sx = state.eff_src_x + state.col_idx;
            let sy = state.eff_src_y + state.row_idx;
            let dx = state.rect.x + state.col_idx;
            let dy = state.rect.y + state.row_idx;
            let px_src = match state.cmd.op {
                BLT_OP_COPY_3D => blt_3d_addr(
                    state.cmd.src_base, state.cmd.src_row_stride, state.cmd.src_slice_stride,
                    (sx as u32) * (state.cmd.px_bytes as u32), sy, state.cmd.z
                ),
                BLT_OP_UNTILE => {
                    let tpr = blt_tiles_per_row(state.cmd.src_row_stride, state.cmd.px_bytes);
                    blt_tile_4x4_addr(state.cmd.src_base, tpr, sx, sy, state.cmd.px_bytes)
                },
                _ => blt_2d_addr(state.cmd.src_base, state.cmd.src_row_stride, sx, sy, state.cmd.px_bytes),
            };
            let px_dst = match state.cmd.op {
                BLT_OP_COPY_3D => blt_3d_addr(
                    state.cmd.dst_base, state.cmd.dst_row_stride, state.cmd.dst_slice_stride,
                    (dx as u32) * (state.cmd.px_bytes as u32), dy, state.cmd.z
                ),
                BLT_OP_TILE => {
                    let tpr = blt_tiles_per_row(state.cmd.dst_row_stride, state.cmd.px_bytes);
                    blt_tile_4x4_addr(state.cmd.dst_base, tpr, dx, dy, state.cmd.px_bytes)
                },
                _ => blt_2d_addr(state.cmd.dst_base, state.cmd.dst_row_stride, dx, dy, state.cmd.px_bytes),
            };
            let shifted_wdata = blt_shift_line(state.rd_line, px_src[0:5], px_dst[0:5]);
            let wreq = gpu_types::AmbReq {
                write: true,
                line: gpu_types::amb_addr_to_line(px_dst),
                be: blt_amb_be(state.cmd.px_bytes, px_dst[0:5]),
                wdata: shifted_wdata,
                tag: req_tag,
                chk: state.cmd.chk,
                tbl: false,
                slot: state.cmd.slot,
                session: state.cmd.session,
                exec_type: gpu_types::AMB_EXEC_WRITE,
            };
            let tok = send(join(), amb_req_s, wreq);
            let (tok, wrsp) = recv(tok, amb_rsp_r);
            let next_col_raw = state.col_idx + u16:1;
            let row_done = next_col_raw >= state.rect.w;
            let next_col = if row_done { u16:0 } else { next_col_raw };
            let next_row = if row_done { state.row_idx + u16:1 } else { state.row_idx };
            let all_done = row_done && (next_row >= state.rect.h);
            if wrsp.error || all_done {
                let next_ops = state.ops_completed + u32:1;
                send(tok, rsp_s, BltRsp {
                    done: !wrsp.error,
                    fault_kind: if wrsp.error { gpu_types::GHCI_FAULT_KIND_AXI_ERROR }
                                else { gpu_types::GHCI_FAULT_KIND_NONE },
                    clipped_rect: state.rect,
                    src_addr: state.src_addr,
                    dst_addr: state.dst_addr,
                    fill_data: state.fill_data,
                    resolved_px: state.resolved_px,
                    ops_completed: next_ops,
                });
                BltNocState { phase: BltNocPhase::IDLE, ops_completed: next_ops, ..state }
            } else {
                BltNocState { phase: BltNocPhase::COPY_RD, col_idx: next_col, row_idx: next_row, ..state }
            }
        } else {
            // BltNocPhase::ROW_WR: FILL / BLEND / RESOLVE / BLIT_SCALE
            let req_tag = state.ops_completed[0:8];
            let px_addr = blt_2d_addr(
                state.cmd.dst_base, state.cmd.dst_row_stride,
                state.rect.x + state.col_idx, state.rect.y + state.row_idx, state.cmd.px_bytes
            );
            let wdata_line = if state.cmd.op == BLT_OP_RESOLVE {
                [state.resolved_px, ...]
            } else {
                [
                    state.fill_data[0], state.fill_data[1], state.fill_data[2], state.fill_data[3],
                    state.fill_data[0], state.fill_data[1], state.fill_data[2], state.fill_data[3],
                ]
            };
            let wreq = gpu_types::AmbReq {
                write: true,
                line: gpu_types::amb_addr_to_line(px_addr),
                be: blt_amb_be(state.cmd.px_bytes, px_addr[0:5]),
                wdata: wdata_line,
                tag: req_tag,
                chk: state.cmd.chk,
                tbl: false,
                slot: state.cmd.slot,
                session: state.cmd.session,
                exec_type: gpu_types::AMB_EXEC_WRITE,
            };
            let tok = send(join(), amb_req_s, wreq);
            let (tok, wrsp) = recv(tok, amb_rsp_r);
            let next_col_raw = state.col_idx + u16:1;
            let row_done = next_col_raw >= state.rect.w;
            let next_col = if row_done { u16:0 } else { next_col_raw };
            let next_row = if row_done { state.row_idx + u16:1 } else { state.row_idx };
            let all_done = row_done && (next_row >= state.rect.h);
            if wrsp.error || all_done {
                let next_ops = state.ops_completed + u32:1;
                send(tok, rsp_s, BltRsp {
                    done: !wrsp.error,
                    fault_kind: if wrsp.error { gpu_types::GHCI_FAULT_KIND_AXI_ERROR }
                                else { gpu_types::GHCI_FAULT_KIND_NONE },
                    clipped_rect: state.rect,
                    src_addr: state.src_addr,
                    dst_addr: state.dst_addr,
                    fill_data: state.fill_data,
                    resolved_px: state.resolved_px,
                    ops_completed: next_ops,
                });
                BltNocState { phase: BltNocPhase::IDLE, ops_completed: next_ops, ..state }
            } else {
                BltNocState { col_idx: next_col, row_idx: next_row, ..state }
            }
        }
    }
}

// ============================================================================
// Unit Tests
// ============================================================================

#[test]
fn test_blt_solid_fill() {
    let c = [u32:0x11223344, u32:0x55667788, u32:0x99AABBCC, u32:0xDDEEFF00];
    assert_eq(blt_solid_fill_pixel(c, BLT_PX_32B), [u32:0x11223344, u32:0x11223344, u32:0x11223344, u32:0x11223344]);
    assert_eq(blt_solid_fill_pixel(c, BLT_PX_64B), [u32:0x11223344, u32:0x55667788, u32:0x11223344, u32:0x55667788]);
    assert_eq(blt_solid_fill_pixel(c, BLT_PX_128B), c);
    // Overflow-safe blt_amb_be at byte_offset=28 with 16B pixel
    assert_eq(blt_amb_be(BLT_PX_128B, u5:28), u32:0xF000_0000);
}

#[test]
fn test_blt_clip_and_addr() {
    let r = blt_clip_rect(u16:8, u16:8, u16:16, u16:16, u16:10, u16:10, u16:20, u16:20);
    assert_eq(r, BltRect { x: u16:10, y: u16:10, w: u16:10, h: u16:10, valid: true });
    assert_eq(blt_2d_addr(u64:0x1000, u32:256, u16:10, u16:10, BLT_PX_32B), u64:0x1A28);
    assert_eq(blt_3d_addr(u64:0x10000, u32:128, u32:4096, u32:16, u16:2, u16:3), u64:0x13110);
    assert_eq(blt_3d_addr(u64:0x10000, u32:131072, u32:0, u32:4096 * u32:16, u16:0, u16:0), u64:0x20000);
    assert_eq(blt_tile_4x4_addr(u64:0x2000, u16:4, u16:5, u16:2, BLT_PX_32B), u64:0x2064);
    assert_eq(blt_mirror_coord(u16:10, u16:10, u16:20, true), u16:19);
}

#[test]
fn test_blt_msaa_resolve() {
    assert_eq(blt_resolve_unorm8_4x([u32:0, u32:0, u32:0, u32:2]), u32:0);
    assert_eq(blt_resolve_unorm8_4x([u32:0, u32:0, u32:0, u32:6]), u32:2);
    assert_eq(blt_resolve_unorm8_4x([u32:0x00FF0000, u32:0x00FF0000, u32:0x00FF0000, u32:0x00FF0000]), u32:0x00FF0000);
    assert_eq(blt_validate_resolve(gpu_types::GHCI_FMT_R32_UINT, u2:0, u8:4), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(blt_validate_resolve(gpu_types::GHCI_FMT_R8G8B8A8_UNORM, u2:0, u8:4), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(blt_validate_resolve(gpu_types::GHCI_FMT_R32_UINT, u2:3, u8:4), gpu_types::GHCI_FAULT_KIND_NONE);
    let srgb_avg = blt_resolve_srgb8_4x([u32:0x0000_00FF, u32:0x0000_00FF, u32:0x0000_00FF, u32:0x0000_00FF]);
    assert_eq(srgb_avg[0:8], u8:0xFF);
    let shifted = blt_shift_line([u32:0x11223344, u32:0, u32:0, u32:0, u32:0, u32:0, u32:0, u32:0], u5:0, u5:4);
    assert_eq(shifted[1], u32:0x11223344);
}

#[test_proc]
proc BltNocProcTest {
    terminator: chan<bool> out;
    cmd_s: chan<BltCmd> out;
    rsp_r: chan<BltRsp> in;
    amb_req_r: chan<gpu_types::AmbReq> in;
    amb_rsp_s: chan<gpu_types::AmbRsp> out;

    init { () }

    config(terminator: chan<bool> out) {
        let (cmd_s, cmd_r) = chan<BltCmd>("cmd");
        let (rsp_s, rsp_r) = chan<BltRsp>("rsp");
        let (amb_req_s, amb_req_r) = chan<gpu_types::AmbReq>("amb_req");
        let (amb_rsp_s, amb_rsp_r) = chan<gpu_types::AmbRsp>("amb_rsp");
        spawn BltNocProc(cmd_r, rsp_s, amb_req_s, amb_rsp_r);
        (terminator, cmd_s, rsp_r, amb_req_r, amb_rsp_s)
    }

    next(state: ()) {
        let base_cmd = BltCmd {
            op: BLT_OP_COPY_2D, px_bytes: BLT_PX_32B,
            src_base: u64:0x1000, src_row_stride: u32:64, src_slice_stride: u32:0,
            dst_base: u64:0x2000, dst_row_stride: u32:64, dst_slice_stride: u32:0,
            src_x: u16:0, src_y: u16:0, dst_x: u16:0, dst_y: u16:0, z: u16:0,
            w: u16:2, h: u16:1, clip_min_x: u16:0, clip_min_y: u16:0,
            clip_max_x: u16:64, clip_max_y: u16:64,
            fill_color: u32[4]:[u32:0x12345678, ...], msaa_samples: u32[4]:[u32:0, ...],
            resolve_fmt: gpu_types::GHCI_FMT_R8G8B8A8_UNORM, resolve_mode: u2:0, resolve_samples: u8:4,
            chk: true, slot: u6:2, session: u4:1,
            is_protected_session: false, dst_protected: false, dst_host_visible: false,
        };

        // 1. COPY_2D read -> write across w=2 pixels
        let tok = send(join(), cmd_s, base_cmd);
        let (tok, rreq0) = recv(tok, amb_req_r);
        assert_eq(rreq0.write, false);
        assert_eq(rreq0.chk, true);
        let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp {
            write: false, tag: rreq0.tag, rdata: u32[8]:[u32:0xCAFE_BABE, ...], error: false,
        });
        let (tok, wreq0) = recv(tok, amb_req_r);
        assert_eq(wreq0.write, true);
        assert_eq(wreq0.wdata[0], u32:0xCAFE_BABE);
        let (tok, rreq1) = recv(send(tok, amb_rsp_s, gpu_types::AmbRsp {
            write: true, tag: wreq0.tag, rdata: u32[8]:[u32:0, ...], error: false,
        }), amb_req_r);
        let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp {
            write: false, tag: rreq1.tag, rdata: u32[8]:[u32:0xCAFE_BABE, ...], error: false,
        });
        let (tok, wreq1) = recv(tok, amb_req_r);
        let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp {
            write: true, tag: wreq1.tag, rdata: u32[8]:[u32:0, ...], error: false,
        });
        let (tok, rsp1) = recv(tok, rsp_r);
        assert_eq(rsp1.done, true);

        // 2. Empty clip (rect.valid == false) -> no AmbReq emitted
        let tok = send(tok, cmd_s, BltCmd { w: u16:0, ..base_cmd });
        let (tok, rsp2) = recv(tok, rsp_r);
        assert_eq(rsp2.done, true);
        assert_eq(rsp2.clipped_rect.valid, false);

        // 3. AmbRsp.error == true propagation
        let tok = send(tok, cmd_s, BltCmd { op: BLT_OP_FILL, w: u16:1, ..base_cmd });
        let (tok, ereq) = recv(tok, amb_req_r);
        let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp {
            write: true, tag: ereq.tag, rdata: u32[8]:[u32:0, ...], error: true,
        });
        let (tok, rsp3) = recv(tok, rsp_r);
        assert_eq(rsp3.done, false);
        assert_eq(rsp3.fault_kind, gpu_types::GHCI_FAULT_KIND_AXI_ERROR);

        // 4. Protected memory write isolation fault (non-protected session writing protected dst)
        let tok = send(tok, cmd_s, BltCmd {
            op: BLT_OP_FILL, is_protected_session: false, dst_protected: true, ..base_cmd
        });
        let (tok, rsp4) = recv(tok, rsp_r);
        assert_eq(rsp4.done, false);
        assert_eq(rsp4.fault_kind, if gpu_types::CFG_CAP_MMU { gpu_types::GHCI_FAULT_KIND_PERM_FAULT } else { gpu_types::GHCI_FAULT_KIND_PROT_FAULT });

        // 5. BLT_OP_TILE: read linear src -> write tiled dst via blt_tile_4x4_addr
        let tok = send(tok, cmd_s, BltCmd { op: BLT_OP_TILE, dst_x: u16:4, dst_y: u16:0, w: u16:1, ..base_cmd });
        let (tok, tr_req) = recv(tok, amb_req_r);
        assert_eq(tr_req.write, false);
        let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp {
            write: false, tag: tr_req.tag, rdata: u32[8]:[u32:0x1122_3344, ...], error: false,
        });
        let (tok, tw_req) = recv(tok, amb_req_r);
        assert_eq(tw_req.write, true);
        let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp {
            write: true, tag: tw_req.tag, rdata: u32[8]:[u32:0, ...], error: false,
        });
        let (tok, rsp5) = recv(tok, rsp_r);
        assert_eq(rsp5.done, true);
        assert_eq(rsp5.dst_addr, u64:0x2040);

        // 6. BLT_OP_RESOLVE
        let tok = send(tok, cmd_s, BltCmd {
            op: BLT_OP_RESOLVE, w: u16:1,
            msaa_samples: [u32:0x00FF0000, u32:0x00FF0000, u32:0x00FF0000, u32:0x00FF0000],
            ..base_cmd
        });
        let (tok, res_req) = recv(tok, amb_req_r);
        assert_eq(res_req.wdata[0], u32:0x00FF0000);
        let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp {
            write: true, tag: res_req.tag, rdata: u32[8]:[u32:0, ...], error: false,
        });
        let (tok, rsp6) = recv(tok, rsp_r);
        assert_eq(rsp6.done, true);
        assert_eq(rsp6.resolved_px, u32:0x00FF0000);

        // 7. BLT_OP_RESOLVE with integer format + Average -> INVALID_OP
        let tok = send(tok, cmd_s, BltCmd {
            op: BLT_OP_RESOLVE, w: u16:1,
            resolve_fmt: gpu_types::GHCI_FMT_R32_UINT, resolve_mode: u2:0,
            ..base_cmd
        });
        let (tok, rsp7) = recv(tok, rsp_r);
        assert_eq(rsp7.done, false);
        assert_eq(rsp7.fault_kind, gpu_types::GHCI_FAULT_KIND_INVALID_OP);

        // 8. BLT_OP_COPY_3D with w=2 advances byte X by px_bytes (4)
        let tok = send(tok, cmd_s, BltCmd { op: BLT_OP_COPY_3D, w: u16:2, z: u16:1, src_slice_stride: u32:256, dst_slice_stride: u32:256, ..base_cmd });
        let (tok, r3d0) = recv(tok, amb_req_r);
        let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp { write: false, tag: r3d0.tag, rdata: u32[8]:[u32:0xAAAA_BBBB, ...], error: false });
        let (tok, w3d0) = recv(tok, amb_req_r);
        assert_eq(w3d0.be, u32:0x0000_000F);
        let (tok, r3d1) = recv(send(tok, amb_rsp_s, gpu_types::AmbRsp { write: true, tag: w3d0.tag, rdata: u32[8]:[u32:0, ...], error: false }), amb_req_r);
        let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp { write: false, tag: r3d1.tag, rdata: u32[8]:[u32:0xCCCC_DDDD, ...], error: false });
        let (tok, w3d1) = recv(tok, amb_req_r);
        assert_eq(w3d1.be, u32:0x0000_00F0);
        let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp { write: true, tag: w3d1.tag, rdata: u32[8]:[u32:0, ...], error: false });
        let (tok, rsp8) = recv(tok, rsp_r);
        assert_eq(rsp8.done, true);

        // 9. BLT_OP_RESOLVE with Min mode (1) + blt_validate_copy_image
        let tok = send(tok, cmd_s, BltCmd {
            op: BLT_OP_RESOLVE, w: u16:1, resolve_mode: u2:1,
            msaa_samples: [u32:0x10203040, u32:0x05102030, u32:0x20304050, u32:0x15253545],
            ..base_cmd
        });
        let (tok, rmin) = recv(tok, amb_req_r);
        let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp { write: true, tag: rmin.tag, rdata: u32[8]:[u32:0, ...], error: false });
        let (tok, rsp9) = recv(tok, rsp_r);
        assert_eq(rsp9.resolved_px, u32:0x05102030);
        assert_eq(blt_validate_copy_image(u32:0x0000_0400 | (gpu_types::GHCI_FMT_D24_UNORM_S8_UINT as u32)), gpu_types::GHCI_FAULT_KIND_NONE);
        assert_eq(blt_validate_copy_image(u32:0x0000_0400 | (gpu_types::GHCI_FMT_R8G8B8A8_UNORM as u32)), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
        assert_eq(blt_validate_copy_image(u32:0x0000_1100 | (gpu_types::GHCI_FMT_R8G8B8A8_UNORM as u32)), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
        assert_eq(blt_validate_copy_image(u32:0x0000_1000 | (gpu_types::GHCI_FMT_R8G8B8A8_UNORM as u32)), gpu_types::GHCI_FAULT_KIND_NONE);

        send(tok, terminator, true);
    }
}
