// Lumiere GPU
// Copyright (c) 2026, Awe Morris.
//
// 2D/3D Blitter & MSAA Resolve Engine Model

import common.gpu_types;
import common.fp_lib;

// ============================================================================
// Constants
// ============================================================================

//
// Blitter Operations (opcode selected by BltCmd.op)
//

pub const BLT_OP_FILL: u3 = u3:0;     // Solid color fill (32/64/128-bit)
pub const BLT_OP_COPY_2D: u3 = u3:1;  // 2D rectangular copy with clipping
pub const BLT_OP_COPY_3D: u3 = u3:2;  // 3D slice-strided copy
pub const BLT_OP_RESOLVE: u3 = u3:4;  // 4x MSAA sample resolve average

//
// Pixel Byte Widths (bytes per pixel for 2D/fill addressing)
//

pub const BLT_PX_32B: u5 = u5:4;      // 32-bit pixel (4 bytes)
pub const BLT_PX_64B: u5 = u5:8;      // 64-bit pixel (8 bytes)
pub const BLT_PX_128B: u5 = u5:16;    // 128-bit pixel (16 bytes)

// ============================================================================
// Structs
// ============================================================================

//
// Blitter Command & Output Structures
//

// Input command packet describing a fill, 2D/3D copy, or MSAA resolve op.
pub struct BltCmd {
    op: u3,                             // Operation code (BLT_OP_*)
    px_bytes: u5,                       // Pixel size in bytes (BLT_PX_*)
    src_base: u32,                      // Source surface base address
    dst_base: u32,                      // Destination surface base address
    src_row_stride: u32,                // Source row stride in bytes
    dst_row_stride: u32,                // Destination row stride in bytes
    src_slice_stride: u32,              // Source 3D slice stride in bytes
    dst_slice_stride: u32,              // Destination 3D slice stride in bytes
    src_x: u16,                         // Source X coordinate (pixels, or byte offset for 3D)
    src_y: u16,                         // Source Y coordinate (lines)
    dst_x: u16,                         // Destination X coordinate (pixels, or byte offset for 3D)
    dst_y: u16,                         // Destination Y coordinate (lines)
    z: u16,                             // 3D slice index
    w: u16,                             // Transfer width in pixels
    h: u16,                             // Transfer height in lines
    clip_min_x: u16,                    // Scissor clip inclusive minimum X
    clip_min_y: u16,                    // Scissor clip inclusive minimum Y
    clip_max_x: u16,                    // Scissor clip exclusive maximum X (0 = unclamped)
    clip_max_y: u16,                    // Scissor clip exclusive maximum Y (0 = unclamped)
    fill_color: u32[4],                 // 128-bit solid fill pattern
    msaa_samples: gpu_types::RgbaU8[4], // 4x MSAA UNORM8 input samples
}

// Scissor-clipped destination rectangle.
pub struct BltRect {
    x: u16,                             // Clipped origin X
    y: u16,                             // Clipped origin Y
    w: u16,                             // Clipped width (0 if culled)
    h: u16,                             // Clipped height (0 if culled)
    valid: bool,                        // True if clipped area is non-empty
}

// Output response packet produced per blitter command.
pub struct BltRsp {
    done: bool,                         // Command completion flag
    clipped_rect: BltRect,              // Resulting clipped destination rectangle
    src_addr: u32,                      // Computed source start address
    dst_addr: u32,                      // Computed destination start address
    fill_data: u32[4],                  // Replicated 128-bit fill word
    resolved_px: gpu_types::RgbaU8,     // Resolved 4x MSAA UNORM8 pixel
    ops_completed: u32,                 // Cumulative completed command counter
}

// ============================================================================
// Functions
// ============================================================================

//
// Solid Fill (32 / 64 / 128-bit)
//

// Replicate a 32/64/128-bit fill color across a 128-bit beat word.
pub fn blt_solid_fill_pixel(color128: u32[4], px_bytes: u5) -> u32[4] {
    match px_bytes {
        BLT_PX_32B => [color128[0], color128[0], color128[0], color128[0]],
        BLT_PX_64B => [color128[0], color128[1], color128[0], color128[1]],
        BLT_PX_128B => color128,
        _ => [color128[0], color128[0], color128[0], color128[0]],
    }
}

//
// 2D Clipping & Address Generation
//

// Clip a destination rectangle against scissor bounds; valid=false if empty.
pub fn blt_clip_rect(
    dst_x: u16, dst_y: u16, w: u16, h: u16,
    clip_min_x: u16, clip_min_y: u16, clip_max_x: u16, clip_max_y: u16
) -> BltRect {
    let x0 = if dst_x > clip_min_x { dst_x } else { clip_min_x };
    let y0 = if dst_y > clip_min_y { dst_y } else { clip_min_y };
    let end_x = (dst_x as u32) + (w as u32);
    let end_y = (dst_y as u32) + (h as u32);
    let max_x = if clip_max_x == u16:0 { u32:0xFFFF } else { clip_max_x as u32 };
    let max_y = if clip_max_y == u16:0 { u32:0xFFFF } else { clip_max_y as u32 };
    let x1 = if end_x < max_x { end_x } else { max_x };
    let y1 = if end_y < max_y { end_y } else { max_y };

    if x1 <= (x0 as u32) || y1 <= (y0 as u32) {
        BltRect { x: u16:0, y: u16:0, w: u16:0, h: u16:0, valid: false }
    } else {
        BltRect {
            x: x0,
            y: y0,
            w: (x1 - (x0 as u32)) as u16,
            h: (y1 - (y0 as u32)) as u16,
            valid: true,
        }
    }
}

// Compute byte address of pixel (x, y) in a 2D surface.
pub fn blt_2d_addr(base: u32, stride: u32, x: u16, y: u16, px_bytes: u5) -> u32 {
    base + (y as u32) * stride + (x as u32) * (px_bytes as u32)
}

// Compute 32-bit AMB byte-enable mask for a pixel width and 32B line byte offset.
pub fn blt_amb_be(px_bytes: u5, byte_offset: u5) -> u32 {
    let base_mask = match px_bytes {
        BLT_PX_32B => u32:0x000F,
        BLT_PX_64B => u32:0x00FF,
        BLT_PX_128B => u32:0xFFFF,
        _ => u32:0x000F,
    };
    base_mask << (byte_offset as u32)
}

//
// 3D Slice Stride Address Generation (spec/gpu/blt/atg_blt_3d.md)
//

// Compute byte address at (x_byte, y, z) in a 3D slice-strided surface.
pub fn blt_3d_addr(
    base: u32, row_stride: u32, slice_stride: u32,
    x_byte: u16, y: u16, z: u16
) -> u32 {
    base + (z as u32) * slice_stride + (y as u32) * row_stride + (x_byte as u32)
}

//
// MSAA 4x Resolve Average (spec/gpu/blt/atg_blt_avg.md)
//

// Average 4 UNORM8 channels using round-to-nearest, ties-to-even (RNE).
pub fn blt_resolve_avg_rne_u8(smp0: u8, smp1: u8, smp2: u8, smp3: u8) -> u8 {
    let sum = (smp0 as u10) + (smp1 as u10) + (smp2 as u10) + (smp3 as u10);
    let q = (sum >> 2) as u8;
    let rem = sum[0:2];
    let round_up = (rem == u2:3) || ((rem == u2:2) && q[0:1]);
    if round_up { q + u8:1 } else { q }
}

// Resolve 4x MSAA RGBA8 samples channel-by-channel with RNE averaging.
pub fn blt_resolve_unorm8_4x(samples: gpu_types::RgbaU8[4]) -> gpu_types::RgbaU8 {
    gpu_types::RgbaU8 {
        r: blt_resolve_avg_rne_u8(samples[0].r, samples[1].r, samples[2].r, samples[3].r),
        g: blt_resolve_avg_rne_u8(samples[0].g, samples[1].g, samples[2].g, samples[3].g),
        b: blt_resolve_avg_rne_u8(samples[0].b, samples[1].b, samples[2].b, samples[3].b),
        a: blt_resolve_avg_rne_u8(samples[0].a, samples[1].a, samples[2].a, samples[3].a),
    }
}

// Resolve 4x MSAA IEEE-754 FP32 samples by summing and multiplying by 0.25.
pub fn blt_resolve_fp32_4x(samples: u32[4]) -> u32 {
    let sum01 = fp_lib::fp32_add(samples[0], samples[1]);
    let sum23 = fp_lib::fp32_add(samples[2], samples[3]);
    let total = fp_lib::fp32_add(sum01, sum23);
    fp_lib::fp32_mul(total, u32:0x3E800000) // * 0.25f
}

// ============================================================================
// Procedures
// ============================================================================

//
// BltEngineProc
//

// Standalone blitter engine proc (receives BltCmd and emits BltRsp).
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
                blt_3d_addr(cmd.src_base, cmd.src_row_stride, cmd.src_slice_stride, cmd.src_x, cmd.src_y, cmd.z),
                blt_3d_addr(cmd.dst_base, cmd.dst_row_stride, cmd.dst_slice_stride, rect.x, rect.y, cmd.z)
            ),
            _ => (
                blt_2d_addr(cmd.src_base, cmd.src_row_stride, cmd.src_x, cmd.src_y, cmd.px_bytes),
                blt_2d_addr(cmd.dst_base, cmd.dst_row_stride, rect.x, rect.y, cmd.px_bytes)
            ),
        };
        let fill_data = blt_solid_fill_pixel(cmd.fill_color, cmd.px_bytes);
        let resolved_px = blt_resolve_unorm8_4x(cmd.msaa_samples);
        let next_ops = ops_completed + u32:1;

        let rsp = BltRsp {
            done: true,
            clipped_rect: rect,
            src_addr: src_addr,
            dst_addr: dst_addr,
            fill_data: fill_data,
            resolved_px: resolved_px,
            ops_completed: next_ops,
        };
        send(tok, rsp_s, rsp);
        next_ops
    }
}

//
// BltNocProc (AMBA NoC-connected Blitter engine)
//

// AMBA NoC-connected blitter engine proc (issues AmbReq/AmbRsp per valid op).
pub proc BltNocProc {
    cmd_r: chan<BltCmd> in;
    rsp_s: chan<BltRsp> out;
    amb_req_s: chan<gpu_types::AmbReq> out;
    amb_rsp_r: chan<gpu_types::AmbRsp> in;

    init { u32:0 }

    config(
        cmd_r: chan<BltCmd> in,
        rsp_s: chan<BltRsp> out,
        amb_req_s: chan<gpu_types::AmbReq> out,
        amb_rsp_r: chan<gpu_types::AmbRsp> in
    ) {
        (cmd_r, rsp_s, amb_req_s, amb_rsp_r)
    }

    next(ops_completed: u32) {
        let (tok, cmd) = recv(join(), cmd_r);
        let rect = blt_clip_rect(
            cmd.dst_x, cmd.dst_y, cmd.w, cmd.h,
            cmd.clip_min_x, cmd.clip_min_y, cmd.clip_max_x, cmd.clip_max_y
        );
        let (src_addr, dst_addr) = match cmd.op {
            BLT_OP_COPY_3D => (
                blt_3d_addr(cmd.src_base, cmd.src_row_stride, cmd.src_slice_stride, cmd.src_x, cmd.src_y, cmd.z),
                blt_3d_addr(cmd.dst_base, cmd.dst_row_stride, cmd.dst_slice_stride, rect.x, rect.y, cmd.z)
            ),
            _ => (
                blt_2d_addr(cmd.src_base, cmd.src_row_stride, cmd.src_x, cmd.src_y, cmd.px_bytes),
                blt_2d_addr(cmd.dst_base, cmd.dst_row_stride, rect.x, rect.y, cmd.px_bytes)
            ),
        };
        let fill_data = blt_solid_fill_pixel(cmd.fill_color, cmd.px_bytes);
        let resolved_px = blt_resolve_unorm8_4x(cmd.msaa_samples);

        // Emit an AMBA NoC transaction when the clipped rectangle is valid.
        let is_read = (cmd.op == BLT_OP_COPY_2D) || (cmd.op == BLT_OP_COPY_3D);
        let target_addr = if is_read { src_addr } else { dst_addr };
        let req_tag = (ops_completed[0:7] as u8);
        let wdata_line = [
            fill_data[0], fill_data[1], fill_data[2], fill_data[3],
            fill_data[0], fill_data[1], fill_data[2], fill_data[3],
        ];
        let (tok, mem_ok) = if rect.valid {
            let mreq = gpu_types::AmbReq {
                write: !is_read,
                line: gpu_types::amb_addr_to_line(target_addr),
                be: if is_read { u32:0xFFFF_FFFF } else { blt_amb_be(cmd.px_bytes, target_addr[0:5]) },
                wdata: wdata_line,
                tag: req_tag,
                chk: false,
            };
            let tok = send(tok, amb_req_s, mreq);
            let (tok, mrsp) = recv(tok, amb_rsp_r);
            (tok, !mrsp.error)
        } else {
            (tok, true)
        };

        let next_ops = ops_completed + u32:1;
        send(tok, rsp_s, BltRsp {
            done: mem_ok,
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

// ============================================================================
// Unit Tests
// ============================================================================

#[test]
fn test_blt_solid_fill() {
    let c = [u32:0x11223344, u32:0x55667788, u32:0x99AABBCC, u32:0xDDEEFF00];
    assert_eq(blt_solid_fill_pixel(c, BLT_PX_32B), [u32:0x11223344, u32:0x11223344, u32:0x11223344, u32:0x11223344]);
    assert_eq(blt_solid_fill_pixel(c, BLT_PX_64B), [u32:0x11223344, u32:0x55667788, u32:0x11223344, u32:0x55667788]);
    assert_eq(blt_solid_fill_pixel(c, BLT_PX_128B), c);
}

#[test]
fn test_blt_clip_and_addr() {
    // Rect (8, 8, 16, 16) clipped to [10, 10, 20, 20) -> (10, 10, 10, 10)
    let r = blt_clip_rect(u16:8, u16:8, u16:16, u16:16, u16:10, u16:10, u16:20, u16:20);
    assert_eq(r, BltRect { x: u16:10, y: u16:10, w: u16:10, h: u16:10, valid: true });

    // 2D addr: base=0x1000, stride=256, x=10, y=10, 4B -> 0x1000 + 2560 + 40 = 0x1A28
    assert_eq(blt_2d_addr(u32:0x1000, u32:256, u16:10, u16:10, BLT_PX_32B), u32:0x1A28);

    // 3D addr: base=0x10000, row_stride=128, slice_stride=4096, x=16, y=2, z=3 -> 0x10000 + 12288 + 256 + 16 = 0x13110
    assert_eq(blt_3d_addr(u32:0x10000, u32:128, u32:4096, u16:16, u16:2, u16:3), u32:0x13110);
}

#[test]
fn test_blt_msaa_resolve() {
    // RNE ties to even: sum=2 -> q=0 (even) -> 0; sum=6 -> q=1 (odd) -> 2
    assert_eq(blt_resolve_avg_rne_u8(u8:1, u8:1, u8:0, u8:0), u8:0);
    assert_eq(blt_resolve_avg_rne_u8(u8:2, u8:2, u8:2, u8:0), u8:2);
    // rem=3 -> round up: sum=3 -> q=0 -> 1
    assert_eq(blt_resolve_avg_rne_u8(u8:1, u8:1, u8:1, u8:0), u8:1);
    // FP32 resolve: avg(1.0, 2.0, 3.0, 4.0) = 2.5 (0x40200000)
    assert_eq(blt_resolve_fp32_4x([u32:0x3F800000, u32:0x40000000, u32:0x40400000, u32:0x40800000]), u32:0x40200000);
}

#[test_proc]
proc BltEngineProcTest {
    terminator: chan<bool> out;
    cmd_s: chan<BltCmd> out;
    rsp_r: chan<BltRsp> in;

    config(terminator: chan<bool> out) {
        let (cmd_s, cmd_r) = chan<BltCmd>("cmd");
        let (rsp_s, rsp_r) = chan<BltRsp>("rsp");
        spawn BltEngineProc(cmd_r, rsp_s);
        (terminator, cmd_s, rsp_r)
    }

    init { () }

    next(state: ()) {
        let px0 = gpu_types::RgbaU8 { r: u8:100, g: u8:0, b: u8:0, a: u8:255 };
        let px1 = gpu_types::RgbaU8 { r: u8:200, g: u8:0, b: u8:0, a: u8:255 };
        let cmd1 = BltCmd {
            op: BLT_OP_COPY_3D, px_bytes: BLT_PX_32B,
            src_base: u32:0x10000, dst_base: u32:0x20000,
            src_row_stride: u32:64, dst_row_stride: u32:64,
            src_slice_stride: u32:1024, dst_slice_stride: u32:1024,
            src_x: u16:4, src_y: u16:1, dst_x: u16:8, dst_y: u16:2, z: u16:2,
            w: u16:16, h: u16:16,
            clip_min_x: u16:0, clip_min_y: u16:0, clip_max_x: u16:32, clip_max_y: u16:32,
            fill_color: [u32:0xAABBCCDD, u32:0, u32:0, u32:0],
            msaa_samples: [px0, px1, px0, px1],
        };
        let tok = send(join(), cmd_s, cmd1);
        let (tok, rsp1) = recv(tok, rsp_r);
        assert_eq(rsp1.done, true);
        assert_eq(rsp1.ops_completed, u32:1);
        // src: 0x10000 + 2*1024 + 1*64 + 4 = 0x10844
        assert_eq(rsp1.src_addr, u32:0x10844);
        // dst: 0x20000 + 2*1024 + 2*64 + 8 = 0x20888
        assert_eq(rsp1.dst_addr, u32:0x20888);
        assert_eq(rsp1.resolved_px.r, u8:150);
        send(tok, terminator, true);
    }
}

#[test_proc]
proc BltNocProcTest {
    terminator: chan<bool> out;
    cmd_s: chan<BltCmd> out;
    rsp_r: chan<BltRsp> in;
    amb_req_r: chan<gpu_types::AmbReq> in;
    amb_rsp_s: chan<gpu_types::AmbRsp> out;

    config(terminator: chan<bool> out) {
        let (cmd_s, cmd_r) = chan<BltCmd>("cmd");
        let (rsp_s, rsp_r) = chan<BltRsp>("rsp");
        let (amb_req_s, amb_req_r) = chan<gpu_types::AmbReq>("amb_req");
        let (amb_rsp_s, amb_rsp_r) = chan<gpu_types::AmbRsp>("amb_rsp");
        spawn BltNocProc(cmd_r, rsp_s, amb_req_s, amb_rsp_r);
        (terminator, cmd_s, rsp_r, amb_req_r, amb_rsp_s)
    }

    init { () }

    next(_: ()) {
        let px = gpu_types::RgbaU8 { r: u8:10, g: u8:20, b: u8:30, a: u8:255 };
        let tok = send(join(), cmd_s, BltCmd {
            op: BLT_OP_FILL,
            px_bytes: BLT_PX_32B,
            src_base: u32:0,
            dst_base: u32:0x2000,
            src_row_stride: u32:64,
            dst_row_stride: u32:64,
            src_slice_stride: u32:0,
            dst_slice_stride: u32:0,
            src_x: u16:0, src_y: u16:0, dst_x: u16:4, dst_y: u16:2, z: u16:0,
            w: u16:8, h: u16:8,
            clip_min_x: u16:0, clip_min_y: u16:0, clip_max_x: u16:32, clip_max_y: u16:32,
            fill_color: [u32:0xDEAD_BEEF, u32:0, u32:0, u32:0],
            msaa_samples: [px, px, px, px],
        });
        let (tok, areq) = recv(tok, amb_req_r);
        // dst_addr = 0x2000 + 2*64 + 4*4 = 0x2090 -> line = 0x104, offset = 0x10 -> be = 0x000F_0000
        assert_eq(areq.write, true);
        assert_eq(areq.line, gpu_types::amb_addr_to_line(u32:0x2090));
        assert_eq(areq.be, u32:0x000F_0000);
        assert_eq(areq.wdata[0], u32:0xDEAD_BEEF);
        assert_eq(areq.tag, u8:0);

        let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp {
            write: true, tag: areq.tag, rdata: u32[8]:[u32:0, ...], error: false,
        });
        let (tok, rsp) = recv(tok, rsp_r);
        assert_eq(rsp.done, true);
        assert_eq(rsp.dst_addr, u32:0x2090);
        send(tok, terminator, true);
    }
}
