// Lumiere GPU - Shader Unit (SU, GSI-1) Functional & Warp Execution Model
// Models rtl/gpu/su/atg_su_alu.v, atg_su_fpu_op.v, atg_su_xu.v, and warp execution.
// Reference: spec/gpu/su/atg_su_alu.md, atg_su_fpu_op.md, atg_su_xu.md, include/atg_su_uop.vh

import common.fp_lib;

// ============================================================================
// SU Unit & Operation Constants (include/atg_su_uop.vh)
// ============================================================================
pub const ATG_UNIT_NONE: u4 = u4:0;
pub const ATG_UNIT_ALU: u4 = u4:1;
pub const ATG_UNIT_FPU: u4 = u4:2;
pub const ATG_UNIT_XU: u4 = u4:4;
pub const ATG_UNIT_EXEC: u4 = u4:13;

// Integer ALU Opcodes (ATG_ALU_*)
pub const ATG_ALU_ADD: u5 = u5:0;
pub const ATG_ALU_SUB: u5 = u5:1;
pub const ATG_ALU_SLL: u5 = u5:2;
pub const ATG_ALU_SLT: u5 = u5:3;
pub const ATG_ALU_SLTU: u5 = u5:4;
pub const ATG_ALU_XOR: u5 = u5:5;
pub const ATG_ALU_SRL: u5 = u5:6;
pub const ATG_ALU_SRA: u5 = u5:7;
pub const ATG_ALU_OR: u5 = u5:8;
pub const ATG_ALU_AND: u5 = u5:9;
pub const ATG_ALU_MIN: u5 = u5:10;
pub const ATG_ALU_MAX: u5 = u5:11;
pub const ATG_ALU_MINU: u5 = u5:12;
pub const ATG_ALU_MAXU: u5 = u5:13;
pub const ATG_ALU_ANDN: u5 = u5:14;
pub const ATG_ALU_ORN: u5 = u5:15;
pub const ATG_ALU_XNOR: u5 = u5:16;
pub const ATG_ALU_SEL: u5 = u5:17;
pub const ATG_ALU_MOVI: u5 = u5:18;

// FPU Opcodes (ATG_FPU_*)
pub const ATG_FPU_FADD: u8 = u8:0;
pub const ATG_FPU_FSUB: u8 = u8:1;
pub const ATG_FPU_FMUL: u8 = u8:2;
pub const ATG_FPU_FMADD: u8 = u8:3;
pub const ATG_FPU_FMSUB: u8 = u8:4;
pub const ATG_FPU_FNMSUB: u8 = u8:5;
pub const ATG_FPU_FNMADD: u8 = u8:6;
pub const ATG_FPU_FSGNJ: u8 = u8:7;
pub const ATG_FPU_FMIN: u8 = u8:8;
pub const ATG_FPU_FMAX: u8 = u8:9;
pub const ATG_FPU_FCVTWS: u8 = u8:10;
pub const ATG_FPU_FCVTWUS: u8 = u8:11;
pub const ATG_FPU_FCVTSW: u8 = u8:12;
pub const ATG_FPU_FCVTSWU: u8 = u8:13;
pub const ATG_FPU_FEQ: u8 = u8:14;
pub const ATG_FPU_FLT: u8 = u8:15;
pub const ATG_FPU_FLE: u8 = u8:16;
pub const ATG_FPU_FNE: u8 = u8:17;
pub const ATG_FPU_MUL: u8 = u8:20;
pub const ATG_FPU_MULH: u8 = u8:21;
pub const ATG_FPU_MULHU: u8 = u8:23;

// SFU / Transcendental Unit Opcodes (ATG_XU_*)
pub const ATG_XU_RCP: u8 = u8:0;
pub const ATG_XU_RSQ: u8 = u8:1;
pub const ATG_XU_EXP2: u8 = u8:2;
pub const ATG_XU_LOG2: u8 = u8:3;

// ============================================================================
// Integer ALU (atg_su_alu)
// Booleans write all-ones (0xFFFFFFFF) for true, 0 for false.
// ============================================================================
pub fn su_alu_op(op: u5, a: u32, b: u32, c: u32) -> u32 {
    let shamt = b[0:5];
    let sa = a as s32;
    let sb = b as s32;
    match op {
        ATG_ALU_ADD => a + b,
        ATG_ALU_SUB => a - b,
        ATG_ALU_SLL => a << shamt,
        ATG_ALU_SLT => if sa < sb { u32:0xFFFFFFFF } else { u32:0 },
        ATG_ALU_SLTU => if a < b { u32:0xFFFFFFFF } else { u32:0 },
        ATG_ALU_XOR => a ^ b,
        ATG_ALU_SRL => a >> shamt,
        ATG_ALU_SRA => (sa >> shamt) as u32,
        ATG_ALU_OR => a | b,
        ATG_ALU_AND => a & b,
        ATG_ALU_MIN => if sa < sb { a } else { b },
        ATG_ALU_MAX => if sa > sb { a } else { b },
        ATG_ALU_MINU => if a < b { a } else { b },
        ATG_ALU_MAXU => if a > b { a } else { b },
        ATG_ALU_ANDN => a & !b,
        ATG_ALU_ORN => a | !b,
        ATG_ALU_XNOR => !(a ^ b),
        ATG_ALU_SEL => (a & b) | (!a & c),
        ATG_ALU_MOVI => b,
        _ => u32:0,
    }
}

// ============================================================================
// FPU Operations (atg_su_fpu_op)
// ============================================================================
pub fn su_fpu_op(op: u8, a: u32, b: u32, c: u32, sat: bool) -> u32 {
    let prod_ss = ((a as s32) as s64) * ((b as s32) as s64);
    let prod_uu = (a as u64) * (b as u64);
    let raw = match op {
        ATG_FPU_FADD => fp_lib::fp32_add(a, b),
        ATG_FPU_FSUB => fp_lib::fp32_sub(a, b),
        ATG_FPU_FMUL => fp_lib::fp32_mul(a, b),
        ATG_FPU_FMADD => fp_lib::fp32_fma(a, b, c),
        ATG_FPU_FMSUB => fp_lib::fp32_fma(a, b, fp_lib::fp32_neg(c)),
        ATG_FPU_FNMSUB => fp_lib::fp32_fma(fp_lib::fp32_neg(a), b, c),
        ATG_FPU_FNMADD => fp_lib::fp32_fma(fp_lib::fp32_neg(a), b, fp_lib::fp32_neg(c)),
        ATG_FPU_FSGNJ => (b & u32:0x80000000) | (a & u32:0x7FFFFFFF),
        ATG_FPU_FMIN => fp_lib::fp32_min(a, b),
        ATG_FPU_FMAX => fp_lib::fp32_max(a, b),
        ATG_FPU_FCVTWS => fp_lib::fp32_to_s32(a) as u32,
        ATG_FPU_FCVTWUS => fp_lib::fp32_to_u32(a),
        ATG_FPU_FCVTSW => fp_lib::s32_to_fp32(a as s32),
        ATG_FPU_FCVTSWU => fp_lib::u32_to_fp32(a),
        ATG_FPU_FEQ => if fp_lib::fp32_eq(a, b) { u32:0xFFFFFFFF } else { u32:0 },
        ATG_FPU_FLT => if fp_lib::fp32_lt(a, b) { u32:0xFFFFFFFF } else { u32:0 },
        ATG_FPU_FLE => if fp_lib::fp32_le(a, b) { u32:0xFFFFFFFF } else { u32:0 },
        ATG_FPU_FNE => if !fp_lib::fp32_eq(a, b) { u32:0xFFFFFFFF } else { u32:0 },
        ATG_FPU_MUL => prod_uu[0:32],
        ATG_FPU_MULH => (prod_ss as u64)[32:64],
        ATG_FPU_MULHU => prod_uu[32:64],
        _ => u32:0,
    };
    let is_float_res = (op <= ATG_FPU_FMAX) || (op == ATG_FPU_FCVTSW) || (op == ATG_FPU_FCVTSWU);
    if sat && is_float_res { fp_lib::fp32_clamp01(raw) } else { raw }
}

// ============================================================================
// SFU / Transcendental Unit (atg_su_xu): rcp, rsqrt, exp2, log2
// Constants from include/atg_su_xu_tab.vh (Q2.38 for 2^(2^-(i+1)))
// ============================================================================
const XU_EXPK_TAB: u40[24] = [
    u40:388736063997, u40:326886762695, u40:299756483061, u40:287047791590,
    u40:280896949334, u40:277871131102, u40:276370466797, u40:275623176555,
    u40:275250289512, u40:275064035212, u40:274970955329, u40:274924427200,
    u40:274901166088, u40:274889536270, u40:274883721545, u40:274880814229,
    u40:274879360583, u40:274878633762, u40:274878270353, u40:274878088648,
    u40:274877997796, u40:274877952370, u40:274877929657, u40:274877918301,
];

// 1 / a: exact rounded 24-bit mantissa division
pub fn su_sfu_rcp(a: u32) -> u32 {
    let sign = a[31:32];
    let exp = a[23:31];
    let frac = a[0:23];
    if fp_lib::fp32_is_nan(a) {
        u32:0x7FC00000
    } else if exp == u8:0 {
        // Zero or denormal -> +/- Inf
        ((sign as u32) << u32:31) | u32:0x7F800000
    } else if exp == u8:0xFF {
        // +/- Inf -> +/- 0
        (sign as u32) << u32:31
    } else if frac == u23:0 {
        let new_exp = u9:254 - (exp as u9);
        if new_exp >= u9:255 {
            ((sign as u32) << u32:31) | u32:0x7F800000
        } else {
            ((sign as u32) << u32:31) | ((new_exp[0:8] as u32) << u32:23)
        }
    } else {
        // m24 in [2^23 + 1, 2^24 - 1], 2^47 / m24 in [2^23 + 1, 2^24 - 1]
        let m24 = (u64:0x800000) | (frac as u64);
        let q = ((u64:1 << u64:47) + (m24 >> u64:1)) / m24;
        let new_exp_s = s10:253 - (exp as s10);
        if new_exp_s <= s10:0 {
            (sign as u32) << u32:31
        } else if new_exp_s >= s10:255 {
            ((sign as u32) << u32:31) | u32:0x7F800000
        } else {
            ((sign as u32) << u32:31) | (((new_exp_s as u8) as u32) << u32:23) | (q[0:23] as u32)
        }
    }
}

// 1 / sqrt(a): fast_rsqrt + 1 Newton-Raphson step: y1 = y * (1.5 - 0.5 * a * y * y)
pub fn su_sfu_rsqrt(a: u32) -> u32 {
    let sign = a[31:32];
    let exp = a[23:31];
    if fp_lib::fp32_is_nan(a) {
        u32:0x7FC00000
    } else if exp == u8:0 {
        ((sign as u32) << u32:31) | u32:0x7F800000
    } else if sign == u1:1 {
        u32:0x7FC00000
    } else if exp == u8:0xFF {
        u32:0x00000000
    } else {
        let y0 = fp_lib::fp32_rsqrt(a);
        let half_a = fp_lib::fp32_mul(a, u32:0x3F000000);
        let y0_sq = fp_lib::fp32_mul(y0, y0);
        let y1 = fp_lib::fp32_mul(y0, fp_lib::fp32_sub(u32:0x3FC00000, fp_lib::fp32_mul(half_a, y0_sq)));
        let y1_sq = fp_lib::fp32_mul(y1, y1);
        fp_lib::fp32_mul(y1, fp_lib::fp32_sub(u32:0x3FC00000, fp_lib::fp32_mul(half_a, y1_sq)))
    }
}

// 2^a: range reduction + Q2.38 product of 2^(2^-(i+1))
pub fn su_sfu_exp2(a: u32) -> u32 {
    if fp_lib::fp32_is_nan(a) {
        u32:0x7FC00000
    } else if fp_lib::fp32_is_inf(a) {
        if a[31:32] == u1:1 { u32:0x00000000 } else { u32:0x7F800000 }
    } else if fp_lib::fp32_le(a, u32:0xC3000000) {
        // <= -128.0 -> 0.0 (flushed)
        u32:0x00000000
    } else if !fp_lib::fp32_lt(a, u32:0x43000000) {
        // >= 128.0 -> +Inf
        u32:0x7F800000
    } else {
        let fl = fp_lib::fp32_floor(a);
        let n = fp_lib::fp32_to_s32(fl);
        let f_fp = fp_lib::fp32_sub(a, fl);
        // Convert f in [0, 1) to Q0.24
        let f_scaled = fp_lib::fp32_mul(f_fp, u32:0x4B800000);  // * 2^24
        let f_q24 = fp_lib::fp32_to_u32(f_scaled)[0:24];
        // Product over bits of f_q24
        let y0 = uN[80]:1 << uN[80]:38;
        let y_final = for (idx, acc): (u32, uN[80]) in u32:0..u32:24 {
            let bit_idx = u5:23 - (idx as u5);
            if ((f_q24 >> bit_idx) & u24:1) != u24:0 {
                (acc * (XU_EXPK_TAB[idx] as uN[80])) >> uN[80]:38
            } else {
                acc
            }
        }(y0);
        // y_final is in [1.0, 2.0) in Q2.38; extract 23-bit mantissa (bits [37:15]) with rounding
        let round_bit = y_final[14:15];
        let mant_rounded = (y_final[15:38] as u24) + (round_bit as u24);
        let exp_adj = if mant_rounded[23:24] { s32:1 } else { s32:0 };
        let exp_s = s32:127 + n + exp_adj;
        if exp_s <= s32:0 {
            u32:0x00000000
        } else if exp_s >= s32:255 {
            u32:0x7F800000
        } else {
            (((exp_s as u8) as u32) << u32:23) | (mant_rounded[0:23] as u32)
        }
    }
}

// log2(a): exponent + 24-step iterative squaring on mantissa in [1.0, 2.0)
pub fn su_sfu_log2(a: u32) -> u32 {
    let sign = a[31:32];
    let exp = a[23:31];
    let frac = a[0:23];
    if fp_lib::fp32_is_nan(a) {
        u32:0x7FC00000
    } else if exp == u8:0 {
        u32:0xFF800000  // -Inf
    } else if sign == u1:1 {
        u32:0x7FC00000  // NaN for negative
    } else if exp == u8:0xFF {
        u32:0x7F800000  // +Inf
    } else if a == u32:0x3F800000 {
        u32:0x00000000
    } else {
        let e = (exp as s32) - s32:127;
        // m in Q2.28: 1.frac << 5
        let m0 = (u64:0x800000 | (frac as u64)) << u64:5;
        let (_, log_q24) = for (idx, (m, lacc)): (u32, (u64, u24)) in u32:0..u32:24 {
            let m_sq = (m * m) >> u64:28;
            let bit_idx = u5:23 - (idx as u5);
            if m_sq >= (u64:2 << u64:28) {
                (m_sq >> u64:1, lacc | (u24:1 << bit_idx))
            } else {
                (m_sq, lacc)
            }
        }((m0, u24:0));
        let e_fp = fp_lib::s32_to_fp32(e);
        // log_q24 * 2^-24 = u32_to_fp32(log_q24) * 2^-24 (0x33800000)
        let frac_fp = fp_lib::fp32_mul(fp_lib::u32_to_fp32(log_q24 as u32), u32:0x33800000);
        fp_lib::fp32_add(e_fp, frac_fp)
    }
}

pub fn su_sfu_op(op: u8, a: u32) -> u32 {
    match op {
        ATG_XU_RCP => su_sfu_rcp(a),
        ATG_XU_RSQ => su_sfu_rsqrt(a),
        ATG_XU_EXP2 => su_sfu_exp2(a),
        ATG_XU_LOG2 => su_sfu_log2(a),
        _ => u32:0x7FC00000,
    }
}

// ============================================================================
// Warp Lane Execution Step & SuWarpProc
// ============================================================================
pub const SU_LANES: u32 = u32:8;
pub const SU_REGS: u32 = u32:16;

pub struct SuInstr {
    unit: u4,
    op: u8,
    rd: u4,
    rs1: u4,
    rs2: u4,
    rs3: u4,
    imm: u32,
    use_imm: bool,
    sat: bool,
    wrd: bool,
}

pub struct SuWarpState {
    regs: u32[SU_LANES][SU_REGS],
    exec_mask: u8,
    pc: u16,
}

pub struct SuStepOut {
    state: SuWarpState,
    lane_res: u32[SU_LANES],
    write_mask: u8,
    rd: u4,
}

pub fn su_exec_lane(instr: SuInstr, a: u32, b: u32, c: u32) -> u32 {
    let b_eff = if instr.use_imm { instr.imm } else { b };
    match instr.unit {
        ATG_UNIT_ALU => su_alu_op(instr.op[0:5], a, b_eff, c),
        ATG_UNIT_FPU => su_fpu_op(instr.op, a, b_eff, c, instr.sat),
        ATG_UNIT_XU => su_sfu_op(instr.op, a),
        _ => u32:0,
    }
}

pub fn su_warp_step(st: SuWarpState, instr: SuInstr) -> SuStepOut {
    let res_lanes = for (lane, acc): (u32, u32[SU_LANES]) in u32:0..SU_LANES {
        let a = st.regs[instr.rs1][lane];
        let b = st.regs[instr.rs2][lane];
        let c = st.regs[instr.rs3][lane];
        let v = su_exec_lane(instr, a, b, c);
        update(acc, lane, v)
    }(u32[SU_LANES]:[u32:0, ...]);

    let do_write = instr.wrd && (instr.rd != u4:0);
    let wmask = if do_write { st.exec_mask } else { u8:0 };

    let next_rd_row = for (lane, row): (u32, u32[SU_LANES]) in u32:0..SU_LANES {
        let active = ((wmask >> (lane as u3)) & u8:1) != u8:0;
        if active { update(row, lane, res_lanes[lane]) } else { row }
    }(st.regs[instr.rd]);

    let next_regs = if do_write { update(st.regs, instr.rd, next_rd_row) } else { st.regs };
    let next_state = SuWarpState {
        regs: next_regs,
        exec_mask: st.exec_mask,
        pc: st.pc + u16:1,
    };
    SuStepOut {
        state: next_state,
        lane_res: res_lanes,
        write_mask: wmask,
        rd: instr.rd,
    }
}

pub proc SuWarpProc {
    cmd_r: chan<SuInstr> in;
    rsp_s: chan<SuStepOut> out;

    init {
        SuWarpState {
            regs: u32[SU_LANES][SU_REGS]:[u32[SU_LANES]:[u32:0, ...], ...],
            exec_mask: u8:0xFF,
            pc: u16:0,
        }
    }

    config(cmd_r: chan<SuInstr> in, rsp_s: chan<SuStepOut> out) {
        (cmd_r, rsp_s)
    }

    next(state: SuWarpState) {
        let (tok, instr) = recv(join(), cmd_r);
        let step_out = su_warp_step(state, instr);
        send(tok, rsp_s, step_out);
        step_out.state
    }
}

// ============================================================================
// Unit Tests
// ============================================================================
#[test]
fn test_su_alu_ops() {
    assert_eq(su_alu_op(ATG_ALU_ADD, u32:10, u32:20, u32:0), u32:30);
    assert_eq(su_alu_op(ATG_ALU_SUB, u32:10, u32:25, u32:0), u32:0xFFFFFFF1);
    assert_eq(su_alu_op(ATG_ALU_SLL, u32:1, u32:4, u32:0), u32:16);
    assert_eq(su_alu_op(ATG_ALU_SRA, u32:0xFFFFFFF0, u32:2, u32:0), u32:0xFFFFFFFC);
    assert_eq(su_alu_op(ATG_ALU_SLT, u32:0xFFFFFFFF, u32:1, u32:0), u32:0xFFFFFFFF);
    assert_eq(su_alu_op(ATG_ALU_SLTU, u32:0xFFFFFFFF, u32:1, u32:0), u32:0);
    assert_eq(su_alu_op(ATG_ALU_MIN, u32:0xFFFFFFFE, u32:5, u32:0), u32:0xFFFFFFFE);
    assert_eq(su_alu_op(ATG_ALU_MAXU, u32:0xFFFFFFFE, u32:5, u32:0), u32:0xFFFFFFFE);
    assert_eq(su_alu_op(ATG_ALU_SEL, u32:0xF0F0F0F0, u32:0x12345678, u32:0xABCDEF01), u32:0x1B3D5F71);
    assert_eq(su_alu_op(ATG_ALU_MOVI, u32:0, u32:0xCAFEBABE, u32:0), u32:0xCAFEBABE);
}

#[test]
fn test_su_fpu_ops() {
    // 2.0 * 3.0 + 1.0 = 7.0 (0x40E00000)
    assert_eq(su_fpu_op(ATG_FPU_FMADD, u32:0x40000000, u32:0x40400000, u32:0x3F800000, false), u32:0x40E00000);
    // sat(2.0 + 3.0) = 1.0 (0x3F800000)
    assert_eq(su_fpu_op(ATG_FPU_FADD, u32:0x40000000, u32:0x40400000, u32:0, true), u32:0x3F800000);
    // FLT(1.0, 2.0) = 0xFFFFFFFF
    assert_eq(su_fpu_op(ATG_FPU_FLT, u32:0x3F800000, u32:0x40000000, u32:0, false), u32:0xFFFFFFFF);
    // FMIN(1.0, 2.0) = 1.0
    assert_eq(su_fpu_op(ATG_FPU_FMIN, u32:0x3F800000, u32:0x40000000, u32:0, false), u32:0x3F800000);
}

#[test]
fn test_su_sfu_ops() {
    // rcp(2.0) = 0.5 (0x3F000000)
    assert_eq(su_sfu_rcp(u32:0x40000000), u32:0x3F000000);
    // rcp(4.0) = 0.25 (0x3E800000)
    assert_eq(su_sfu_rcp(u32:0x40800000), u32:0x3E800000);
    // rcp(0.0) = +Inf
    assert_eq(su_sfu_rcp(u32:0x00000000), u32:0x7F800000);
    // rsqrt(4.0) ~ 0.5 (0x3F000000, within 2 ulp)
    let rsq4 = su_sfu_rsqrt(u32:0x40800000);
    let diff_rsq = if rsq4 > u32:0x3F000000 { rsq4 - u32:0x3F000000 } else { u32:0x3F000000 - rsq4 };
    assert_eq(diff_rsq <= u32:2, true);
    // exp2(3.0) = 8.0 (0x41000000)
    assert_eq(su_sfu_exp2(u32:0x40400000), u32:0x41000000);
    // exp2(0.0) = 1.0 (0x3F800000)
    assert_eq(su_sfu_exp2(u32:0x00000000), u32:0x3F800000);
    // log2(8.0) = 3.0 (0x40400000)
    assert_eq(su_sfu_log2(u32:0x41000000), u32:0x40400000);
    // log2(1.0) = 0.0
    assert_eq(su_sfu_log2(u32:0x3F800000), u32:0x00000000);
}

#[test_proc]
proc SuWarpProcTest {
    terminator: chan<bool> out;
    cmd_s: chan<SuInstr> out;
    rsp_r: chan<SuStepOut> in;

    config(terminator: chan<bool> out) {
        let (cmd_s, cmd_r) = chan<SuInstr>("cmd");
        let (rsp_s, rsp_r) = chan<SuStepOut>("rsp");
        spawn SuWarpProc(cmd_r, rsp_s);
        (terminator, cmd_s, rsp_r)
    }

    init { () }

    next(state: ()) {
        // 1. MOVI r1, 0x3F800000 (1.0f)
        let i1 = SuInstr {
            unit: ATG_UNIT_ALU, op: ATG_ALU_MOVI as u8, rd: u4:1,
            rs1: u4:0, rs2: u4:0, rs3: u4:0, imm: u32:0x3F800000,
            use_imm: true, sat: false, wrd: true,
        };
        let tok = send(join(), cmd_s, i1);
        let (tok, out1) = recv(tok, rsp_r);
        assert_eq(out1.lane_res[0], u32:0x3F800000);
        assert_eq(out1.write_mask, u8:0xFF);

        // 2. FADD r2, r1, r1 -> 2.0f (0x40000000)
        let i2 = SuInstr {
            unit: ATG_UNIT_FPU, op: ATG_FPU_FADD, rd: u4:2,
            rs1: u4:1, rs2: u4:1, rs3: u4:0, imm: u32:0,
            use_imm: false, sat: false, wrd: true,
        };
        let tok = send(tok, cmd_s, i2);
        let (tok, out2) = recv(tok, rsp_r);
        assert_eq(out2.lane_res[7], u32:0x40000000);
        assert_eq(out2.state.pc, u16:2);

        // 3. RCP r3, r2 -> 0.5f (0x3F000000)
        let i3 = SuInstr {
            unit: ATG_UNIT_XU, op: ATG_XU_RCP, rd: u4:3,
            rs1: u4:2, rs2: u4:0, rs3: u4:0, imm: u32:0,
            use_imm: false, sat: false, wrd: true,
        };
        let tok = send(tok, cmd_s, i3);
        let (tok, out3) = recv(tok, rsp_r);
        assert_eq(out3.lane_res[0], u32:0x3F000000);
        send(tok, terminator, true);
    }
}
