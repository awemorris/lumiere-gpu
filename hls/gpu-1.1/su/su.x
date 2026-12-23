// Lumiere GPU
// Copyright (c) 2026, Awe Morris.
//
// Shader Unit (SU, GSI-1) Functional & Warp Execution Model

import common.fp_lib;
import common.gpu_types;
import tu.tu;

// ============================================================================
// Constants
// ============================================================================

//
// Execution Unit IDs (include/atg_su_uop.vh)
//

pub const ATG_UNIT_NONE: u4 = u4:0;     // No-op / unallocated unit
pub const ATG_UNIT_ALU: u4 = u4:1;      // Integer ALU unit
pub const ATG_UNIT_FPU: u4 = u4:2;      // IEEE-754 FP32 / integer multiply unit
pub const ATG_UNIT_XU: u4 = u4:4;       // SFU / transcendental unit
pub const ATG_UNIT_EXEC: u4 = u4:13;    // Execution mask / control unit

//
// Integer ALU Opcodes (ATG_ALU_*)
//

pub const ATG_ALU_ADD: u5 = u5:0;       // a + b
pub const ATG_ALU_SUB: u5 = u5:1;       // a - b
pub const ATG_ALU_SLL: u5 = u5:2;       // Logical shift left (b[0:5])
pub const ATG_ALU_SLT: u5 = u5:3;       // Signed less-than (0xFFFFFFFF / 0)
pub const ATG_ALU_SLTU: u5 = u5:4;      // Unsigned less-than (0xFFFFFFFF / 0)
pub const ATG_ALU_XOR: u5 = u5:5;       // Bitwise XOR
pub const ATG_ALU_SRL: u5 = u5:6;       // Logical shift right (b[0:5])
pub const ATG_ALU_SRA: u5 = u5:7;       // Arithmetic shift right (b[0:5])
pub const ATG_ALU_OR: u5 = u5:8;        // Bitwise OR
pub const ATG_ALU_AND: u5 = u5:9;       // Bitwise AND
pub const ATG_ALU_MIN: u5 = u5:10;      // Signed minimum
pub const ATG_ALU_MAX: u5 = u5:11;      // Signed maximum
pub const ATG_ALU_MINU: u5 = u5:12;     // Unsigned minimum
pub const ATG_ALU_MAXU: u5 = u5:13;     // Unsigned maximum
pub const ATG_ALU_ANDN: u5 = u5:14;     // a & ~b
pub const ATG_ALU_ORN: u5 = u5:15;      // a | ~b
pub const ATG_ALU_XNOR: u5 = u5:16;     // ~(a ^ b)
pub const ATG_ALU_SEL: u5 = u5:17;      // Bitwise select: (a & b) | (~a & c)
pub const ATG_ALU_MOVI: u5 = u5:18;     // Move immediate / operand b

//
// FPU Opcodes (ATG_FPU_*)
//

pub const ATG_FPU_FADD: u8 = u8:0;      // FP32 add (a + b)
pub const ATG_FPU_FSUB: u8 = u8:1;      // FP32 subtract (a - b)
pub const ATG_FPU_FMUL: u8 = u8:2;      // FP32 multiply (a * b)
pub const ATG_FPU_FMADD: u8 = u8:3;     // FP32 fused multiply-add (a * b + c)
pub const ATG_FPU_FMSUB: u8 = u8:4;     // FP32 fused multiply-sub (a * b - c)
pub const ATG_FPU_FNMSUB: u8 = u8:5;    // FP32 negated multiply-sub (-a * b + c)
pub const ATG_FPU_FNMADD: u8 = u8:6;    // FP32 negated multiply-add (-a * b - c)
pub const ATG_FPU_FSGNJ: u8 = u8:7;     // FP32 sign injection from b into a
pub const ATG_FPU_FMIN: u8 = u8:8;      // FP32 minimum
pub const ATG_FPU_FMAX: u8 = u8:9;      // FP32 maximum
pub const ATG_FPU_FCVTWS: u8 = u8:10;   // Convert FP32 to signed 32-bit int
pub const ATG_FPU_FCVTWUS: u8 = u8:11;  // Convert FP32 to unsigned 32-bit int
pub const ATG_FPU_FCVTSW: u8 = u8:12;   // Convert signed 32-bit int to FP32
pub const ATG_FPU_FCVTSWU: u8 = u8:13;  // Convert unsigned 32-bit int to FP32
pub const ATG_FPU_FEQ: u8 = u8:14;      // FP32 equal (0xFFFFFFFF / 0)
pub const ATG_FPU_FLT: u8 = u8:15;      // FP32 less-than (0xFFFFFFFF / 0)
pub const ATG_FPU_FLE: u8 = u8:16;      // FP32 less-or-equal (0xFFFFFFFF / 0)
pub const ATG_FPU_FNE: u8 = u8:17;      // FP32 not-equal (0xFFFFFFFF / 0)
pub const ATG_FPU_MUL: u8 = u8:20;      // 32-bit integer low multiply
pub const ATG_FPU_MULH: u8 = u8:21;     // Signed 32x32->64 high multiply
pub const ATG_FPU_MULHU: u8 = u8:23;    // Unsigned 32x32->64 high multiply

//
// SFU / Transcendental Unit Opcodes (ATG_XU_*)
//

pub const ATG_XU_RCP: u8 = u8:0;        // Reciprocal (1 / a)
pub const ATG_XU_RSQ: u8 = u8:1;        // Reciprocal square root (1 / sqrt(a))
pub const ATG_XU_EXP2: u8 = u8:2;       // Base-2 exponential (2^a)
pub const ATG_XU_LOG2: u8 = u8:3;       // Base-2 logarithm (log2(a))

//
// Warp & Register File Dimensions
//

pub const SU_LANES: u32 = gpu_types::CFG_SU_NPHYS as u32; // Number of SIMD lanes per warp
pub const SU_REGS: u32 = u32:16;        // Architectural registers per lane

//
// GHCI 1.1 Subgroup, Builtin Operand & Stage Output Constants (§12.1–§12.5)
//

pub const GSI1_WARP_SIZE: u32 = u32:32;         // Architectural subgroupSize (SUBGROUP_BASIC)
pub const GSI1_SUBGROUP_BASIC: u2 = u2:0;       // Mandatory: lane, exec.*, fence, qd*
pub const GSI1_SUBGROUP_EXT: u2 = u2:1;         // Optional (CAP_SUBGROUP): shfl, vote.*, ballot

pub const GSI1_BUILTIN_LANE: u8 = u8:102;       // Lane ID [0..31]
pub const GSI1_BUILTIN_WGX: u8 = u8:106;        // Workgroup ID X (base_group_x + g_x)
pub const GSI1_BUILTIN_WGY: u8 = u8:107;        // Workgroup ID Y (base_group_y + g_y)
pub const GSI1_BUILTIN_WGZ: u8 = u8:108;        // Workgroup ID Z (base_group_z + g_z)
pub const GSI1_BUILTIN_NWGX: u8 = u8:115;       // Num workgroups X (group_count_x)
pub const GSI1_BUILTIN_NWGY: u8 = u8:116;       // Num workgroups Y (group_count_y)
pub const GSI1_BUILTIN_NWGZ: u8 = u8:117;       // Num workgroups Z (group_count_z)
pub const GSI1_BUILTIN_VIEW_IDX: u8 = u8:126;   // Multiview ViewIndex (0..31)

pub const GSI1_OUT_LAYER: u16 = u16:0x005;      // LAYER output slot (VS/GS/TES -> RX)

pub const SU_MEM_ORD_LOAD: u2 = u2:0;           // Global/LDS load (allows .acq)
pub const SU_MEM_ORD_STORE: u2 = u2:1;          // Global/LDS store (allows .rel)
pub const SU_MEM_ORD_ATOMIC: u2 = u2:2;         // Global/LDS atomic (allows .acq/.rel/.acq_rel)
pub const SU_MEM_ORD_SWX_LWC: u2 = u2:3;        // sw.x / lwc (forbids any memory-order modifier)

//
// SFU EXP2 Lookup Table (include/atg_su_xu_tab.vh)
//

// Q2.38 fixed-point constants for 2^(2^-(i+1)), i = 0..23.
const XU_EXPK_TAB: u40[24] = [
    u40:388736063997, u40:326886762695, u40:299756483061, u40:287047791590,
    u40:280896949334, u40:277871131102, u40:276370466797, u40:275623176555,
    u40:275250289512, u40:275064035212, u40:274970955329, u40:274924427200,
    u40:274901166088, u40:274889536270, u40:274883721545, u40:274880814229,
    u40:274879360583, u40:274878633762, u40:274878270353, u40:274878088648,
    u40:274877997796, u40:274877952370, u40:274877929657, u40:274877918301,
];

// ============================================================================
// Structs
// ============================================================================

//
// Warp Instruction & Architectural State Structures
//

// Decoded SU micro-operation issued to a warp.
pub struct SuInstr {
    unit: u4,                           // Target execution unit (ATG_UNIT_*)
    op: u8,                             // Unit-specific opcode
    rd: u4,                             // Destination register index
    rs1: u4,                            // Source register 1 index
    rs2: u4,                            // Source register 2 index
    rs3: u4,                            // Source register 3 index
    imm: u32,                           // 32-bit immediate operand
    use_imm: bool,                      // True to substitute imm for rs2
    sat: bool,                          // Saturate FP32 result to [0.0, 1.0]
    wrd: bool,                          // True to write destination register rd
}

// Architectural register file, 32-lane execution/kill masks, and PC of a warp.
pub struct SuWarpState {
    regs: u32[SU_LANES][SU_REGS],       // Per-register SIMD lane values
    exec_mask: u8,                      // Active lane bitmask (lower 8 lanes)
    exec_mask32: u32,                   // Full 32-lane active execution mask
    killed_mask32: u32,                 // Full 32-lane killed/discarded mask
    pc: u16,                            // Warp program counter
}

// Output packet produced after executing one warp instruction.
pub struct SuStepOut {
    state: SuWarpState,                 // Updated warp state
    lane_res: u32[SU_LANES],            // Computed result per lane
    write_mask: u8,                     // Effective register write mask
    rd: u4,                             // Destination register index
}

//
// GHCI 1.1 Compute Dispatch Builtins & Stage Output Structures
//

// Compute shader builtin operands for CMD_DISPATCH / CMD_DISPATCH_BASE.
pub struct SuDispatchBuiltins {
    wgx: u32,                           // base_group_x + g_x
    wgy: u32,                           // base_group_y + g_y
    wgz: u32,                           // base_group_z + g_z
    nwgx: u32,                          // group_count_x
    nwgy: u32,                          // group_count_y
    nwgz: u32,                          // group_count_z
}

// Pre-rasterizer stage output carrying LAYER (0x005).
pub struct SuStageOutputs {
    layer: u32,                         // Output layer index (0x005)
    layer_valid: bool,                  // True when shader wrote LAYER
}

// ============================================================================
// Functions
// ============================================================================

//
// Integer ALU (atg_su_alu)
//

// Execute an integer ALU operation; boolean ops return 0xFFFFFFFF or 0.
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

//
// FPU Operations (atg_su_fpu_op)
//

// Execute an FPU or integer multiply operation with optional [0, 1] saturation.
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

//
// SFU / Transcendental Unit (atg_su_xu)
//

// Compute FP32 reciprocal (1 / a) via exact rounded 24-bit mantissa division.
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

// Compute FP32 reciprocal square root (1 / sqrt(a)) using fast rsqrt + Newton-Raphson.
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

// Compute FP32 base-2 exponential (2^a) via range reduction and Q2.38 LUT product.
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

// Compute FP32 base-2 logarithm (log2(a)) via exponent extraction and iterative squaring.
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

// Dispatch an SFU transcendental operation by opcode.
pub fn su_sfu_op(op: u8, a: u32) -> u32 {
    match op {
        ATG_XU_RCP => su_sfu_rcp(a),
        ATG_XU_RSQ => su_sfu_rsqrt(a),
        ATG_XU_EXP2 => su_sfu_exp2(a),
        ATG_XU_LOG2 => su_sfu_log2(a),
        _ => u32:0x7FC00000,
    }
}

//
// Warp Lane Execution Step
//

// Execute one non-SFU instruction on a single SIMD lane (SFU externalized to am_sfu).
pub fn su_exec_lane(instr: SuInstr, a: u32, b: u32, c: u32) -> u32 {
    let b_eff = if instr.use_imm { instr.imm } else { b };
    match instr.unit {
        ATG_UNIT_ALU => su_alu_op(instr.op[0:5], a, b_eff, c),
        ATG_UNIT_FPU => su_fpu_op(instr.op, a, b_eff, c, instr.sat),
        _ => u32:0,
    }
}

// Advance warp state by executing one instruction across all SU_LANES lanes (r0 is writable per §12.2).
pub fn su_warp_step_with_sfu(st: SuWarpState, instr: SuInstr, sfu_res: u32[SU_LANES]) -> SuStepOut {
    let res_lanes = for (lane, acc): (u32, u32[SU_LANES]) in u32:0..SU_LANES {
        let a = st.regs[instr.rs1][lane];
        let b = st.regs[instr.rs2][lane];
        let c = st.regs[instr.rs3][lane];
        let v = if instr.unit == ATG_UNIT_XU { sfu_res[lane] } else { su_exec_lane(instr, a, b, c) };
        update(acc, lane, v)
    }(u32[SU_LANES]:[u32:0, ...]);

    let do_write = instr.wrd && (instr.unit != ATG_UNIT_EXEC); // §12.2: r0 is an ordinary writable register
    let wmask = if do_write { st.exec_mask } else { u8:0 };

    let next_rd_row = for (lane, row): (u32, u32[SU_LANES]) in u32:0..SU_LANES {
        let active = ((wmask >> (lane as u3)) & u8:1) != u8:0;
        if active { update(row, lane, res_lanes[lane]) } else { row }
    }(st.regs[instr.rd]);

    let (next_exec32, next_killed32) = if instr.unit == ATG_UNIT_EXEC {
        match instr.op {
            u8:0 | u8:1 => (st.exec_mask32, st.killed_mask32 | (instr.imm & st.exec_mask32)), // kill / demote
            u8:2 => {
                let term_lanes = instr.imm & st.exec_mask32;
                (st.exec_mask32 & !term_lanes, st.killed_mask32 | term_lanes) // per-lane terminate
            },
            _ => (instr.imm, st.killed_mask32),
        }
    } else {
        (st.exec_mask32, st.killed_mask32)
    };

    let next_regs = if do_write { update(st.regs, instr.rd, next_rd_row) } else { st.regs };
    let next_state = SuWarpState {
        regs: next_regs,
        exec_mask: next_exec32[0:8],
        exec_mask32: next_exec32,
        killed_mask32: next_killed32,
        pc: st.pc + u16:1,
    };
    SuStepOut {
        state: next_state,
        lane_res: res_lanes,
        write_mask: wmask,
        rd: instr.rd,
    }
}

// Advance warp state for non-SFU instructions.
pub fn su_warp_step(st: SuWarpState, instr: SuInstr) -> SuStepOut {
    su_warp_step_with_sfu(st, instr, u32[SU_LANES]:[u32:0, ...])
}

//
// GHCI 1.1 Subgroup, Dispatch Base Builtins, Texel Buffer & LAYER Output
//

// Validate subgroup operation class: SUBGROUP_BASIC is always valid; EXT requires CAP_SUBGROUP.
pub fn su_check_subgroup_op(op_class: u2, cap_subgroup: bool) -> u4 {
    if op_class == GSI1_SUBGROUP_EXT && !cap_subgroup {
        gpu_types::GHCI_FAULT_KIND_INVALID_OP
    } else {
        gpu_types::GHCI_FAULT_KIND_NONE
    }
}

// Compute wgx/y/z = base_group + g and nwgx/y/z = group_count with explicit DISPATCH_BASE gate.
pub fn su_eval_dispatch_builtins_cfg(
    base_x: u32, base_y: u32, base_z: u32,
    g_x: u32, g_y: u32, g_z: u32,
    cnt_x: u32, cnt_y: u32, cnt_z: u32,
    enable_dispatch_base: bool,
) -> SuDispatchBuiltins {
    let eff_bx = if enable_dispatch_base { base_x } else { u32:0 };
    let eff_by = if enable_dispatch_base { base_y } else { u32:0 };
    let eff_bz = if enable_dispatch_base { base_z } else { u32:0 };
    SuDispatchBuiltins {
        wgx: eff_bx + g_x,
        wgy: eff_by + g_y,
        wgz: eff_bz + g_z,
        nwgx: cnt_x,
        nwgy: cnt_y,
        nwgz: cnt_z,
    }
}

// Compute wgx/y/z = base_group + g and nwgx/y/z = group_count for CMD_DISPATCH_BASE.
pub fn su_eval_dispatch_builtins(
    base_x: u32, base_y: u32, base_z: u32,
    g_x: u32, g_y: u32, g_z: u32,
    cnt_x: u32, cnt_y: u32, cnt_z: u32,
) -> SuDispatchBuiltins {
    su_eval_dispatch_builtins_cfg(
        base_x, base_y, base_z, g_x, g_y, g_z, cnt_x, cnt_y, cnt_z,
        gpu_types::CFG_ENABLE_DISPATCH_BASE,
    )
}

// Execute a TEXEL_BUFFER load (texf) via TU helper.
pub fn su_texel_buffer_load(
    desc: gpu_types::GhciTextureDescriptor,
    idx: s32,
    elem_bytes: u32,
    is_int: bool,
    texel_val: gpu_types::RgbaF32,
) -> tu::TuTexelBufOut {
    tu::tu_texel_buffer_fetch(desc, idx, elem_bytes, is_int, texel_val, false, true)
}

// Emit LAYER (0x005) stage output (defaults to 0 when not written).
pub fn su_emit_layer_output(layer_val: u32, write_layer: bool) -> SuStageOutputs {
    SuStageOutputs {
        layer: if write_layer { layer_val } else { u32:0 },
        layer_valid: write_layer,
    }
}

//
// GHCI 1.1 Optional ISA Extensions (Storage 8/16, Int8, Atom64, IDot, Multiview, VMM)
//

// Validate 8/16/32/64-bit global/LDS storage access with .a64 VA_BITS > 32 gate.
pub fn su_validate_subword_mem_a64(
    width_bytes: u4,
    ea: u64,
    is_lds: bool,
    is_a64: bool,
    lds_bytes: u32,
    cap_8bit: bool,
    cap_16bit: bool,
) -> u4 {
    let eff_8bit = cap_8bit && gpu_types::CFG_ENABLE_STORAGE_8BIT;
    let eff_16bit = cap_16bit && gpu_types::CFG_ENABLE_STORAGE_16BIT;
    let bad_width = width_bytes != u4:1 && width_bytes != u4:2 &&
                    width_bytes != u4:4 && width_bytes != u4:8;
    let bad_a64 = is_a64 && (is_lds || (gpu_types::CFG_GPU_VA_BITS <= u8:32));
    let va_oob = if gpu_types::CFG_GPU_VA_BITS >= u8:64 {
        false
    } else {
        (ea >> (gpu_types::CFG_GPU_VA_BITS as u64)) != u64:0
    };
    if bad_width || bad_a64 || (is_lds && lds_bytes < (width_bytes as u32)) {
        gpu_types::GHCI_FAULT_KIND_INVALID_OP
    } else if !is_lds && va_oob {
        gpu_types::GHCI_FAULT_KIND_PAGE_FAULT
    } else if width_bytes == u4:1 {
        if !eff_8bit { gpu_types::GHCI_FAULT_KIND_INVALID_OP }
        else { gpu_types::GHCI_FAULT_KIND_NONE }
    } else if width_bytes == u4:2 {
        if !eff_16bit {
            gpu_types::GHCI_FAULT_KIND_INVALID_OP
        } else if (ea & u64:1) != u64:0 {
            gpu_types::GHCI_FAULT_KIND_PERM_FAULT
        } else {
            gpu_types::GHCI_FAULT_KIND_NONE
        }
    } else if width_bytes == u4:8 {
        if !is_lds && ((ea & u64:7) != u64:0) {
            gpu_types::GHCI_FAULT_KIND_PERM_FAULT
        } else {
            gpu_types::GHCI_FAULT_KIND_NONE
        }
    } else if is_lds {
        gpu_types::GHCI_FAULT_KIND_NONE
    } else if (ea & u64:3) != u64:0 {
        gpu_types::GHCI_FAULT_KIND_PERM_FAULT
    } else {
        gpu_types::GHCI_FAULT_KIND_NONE
    }
}

// Validate 8/16/32/64-bit global/LDS storage access against capabilities, LDS size, alignment & VA_BITS.
pub fn su_validate_subword_mem(
    width_bytes: u4,
    ea: u64,
    is_lds: bool,
    lds_bytes: u32,
    cap_8bit: bool,
    cap_16bit: bool,
) -> u4 {
    su_validate_subword_mem_a64(width_bytes, ea, is_lds, false, lds_bytes, cap_8bit, cap_16bit)
}

// Merge an 8-bit or 16-bit store into an existing 32-bit word without clobbering adjacent bytes.
pub fn su_store_subword_merge(old32: u32, val: u32, byte_off: u2, width_bytes: u3) -> u32 {
    let shift = (byte_off as u32) * u32:8;
    let mask = if width_bytes == u3:1 { u32:0xFF << shift } else { u32:0xFFFF << shift };
    let v = if width_bytes == u3:1 { (val & u32:0xFF) << shift } else { (val & u32:0xFFFF) << shift };
    (old32 & !mask) | v
}

// Sign- or zero-extend an 8-bit or 16-bit loaded value from a 32-bit word.
pub fn su_load_subword_ext(raw32: u32, byte_off: u2, width_bytes: u3, is_signed: bool) -> u32 {
    let shifted = raw32 >> ((byte_off as u32) * u32:8);
    if width_bytes == u3:1 {
        let b = shifted[0:8];
        if is_signed { (b as s8) as s32 as u32 } else { b as u32 }
    } else {
        let h = shifted[0:16];
        if is_signed { (h as s16) as s32 as u32 } else { h as u32 }
    }
}

// Execute packed 4x8-bit Shader Int8 operations (CAP_SHADER_INT8, all 16 ops 0..15).
pub fn su_eval_int8x4(
    op: u5,
    a: u32,
    b: u32,
    sub: u5,
    rs2_reg: u7,
    cap_int8: bool,
) -> (u4, u32) {
    let eff_int8 = cap_int8 && gpu_types::CFG_ENABLE_SHADER_INT8;
    let is_ext = op == u5:13 || op == u5:14;
    let sub_bad = if is_ext { sub > u5:3 || rs2_reg != u7:0 } else { sub != u5:0 };
    if !eff_int8 || op > u5:15 || sub_bad {
        (gpu_types::GHCI_FAULT_KIND_INVALID_OP, u32:0)
    } else {
        let lane_sel = sub[0:2];
        let res = match op {
            u5:0 => { // iadd4
                let l0 = (a[0:8] + b[0:8]) as u32;
                let l1 = (a[8:16] + b[8:16]) as u32;
                let l2 = (a[16:24] + b[16:24]) as u32;
                let l3 = (a[24:32] + b[24:32]) as u32;
                l0 | (l1 << u32:8) | (l2 << u32:16) | (l3 << u32:24)
            },
            u5:1 => { // isub4
                let l0 = (a[0:8] - b[0:8]) as u32;
                let l1 = (a[8:16] - b[8:16]) as u32;
                let l2 = (a[16:24] - b[16:24]) as u32;
                let l3 = (a[24:32] - b[24:32]) as u32;
                l0 | (l1 << u32:8) | (l2 << u32:16) | (l3 << u32:24)
            },
            u5:2 => { // imul4
                let l0 = (a[0:8] * b[0:8]) as u32;
                let l1 = (a[8:16] * b[8:16]) as u32;
                let l2 = (a[16:24] * b[16:24]) as u32;
                let l3 = (a[24:32] * b[24:32]) as u32;
                l0 | (l1 << u32:8) | (l2 << u32:16) | (l3 << u32:24)
            },
            u5:3 => { // imin4
                let l0 = if (a[0:8] as s8) < (b[0:8] as s8) { a[0:8] } else { b[0:8] } as u32;
                let l1 = if (a[8:16] as s8) < (b[8:16] as s8) { a[8:16] } else { b[8:16] } as u32;
                let l2 = if (a[16:24] as s8) < (b[16:24] as s8) { a[16:24] } else { b[16:24] } as u32;
                let l3 = if (a[24:32] as s8) < (b[24:32] as s8) { a[24:32] } else { b[24:32] } as u32;
                l0 | (l1 << u32:8) | (l2 << u32:16) | (l3 << u32:24)
            },
            u5:4 => { // imax4
                let l0 = if (a[0:8] as s8) > (b[0:8] as s8) { a[0:8] } else { b[0:8] } as u32;
                let l1 = if (a[8:16] as s8) > (b[8:16] as s8) { a[8:16] } else { b[8:16] } as u32;
                let l2 = if (a[16:24] as s8) > (b[16:24] as s8) { a[16:24] } else { b[16:24] } as u32;
                let l3 = if (a[24:32] as s8) > (b[24:32] as s8) { a[24:32] } else { b[24:32] } as u32;
                l0 | (l1 << u32:8) | (l2 << u32:16) | (l3 << u32:24)
            },
            u5:5 => { // umin4
                let l0 = if a[0:8] < b[0:8] { a[0:8] } else { b[0:8] } as u32;
                let l1 = if a[8:16] < b[8:16] { a[8:16] } else { b[8:16] } as u32;
                let l2 = if a[16:24] < b[16:24] { a[16:24] } else { b[16:24] } as u32;
                let l3 = if a[24:32] < b[24:32] { a[24:32] } else { b[24:32] } as u32;
                l0 | (l1 << u32:8) | (l2 << u32:16) | (l3 << u32:24)
            },
            u5:6 => { // umax4
                let l0 = if a[0:8] > b[0:8] { a[0:8] } else { b[0:8] } as u32;
                let l1 = if a[8:16] > b[8:16] { a[8:16] } else { b[8:16] } as u32;
                let l2 = if a[16:24] > b[16:24] { a[16:24] } else { b[16:24] } as u32;
                let l3 = if a[24:32] > b[24:32] { a[24:32] } else { b[24:32] } as u32;
                l0 | (l1 << u32:8) | (l2 << u32:16) | (l3 << u32:24)
            },
            u5:7 => { // icmp4.lt (signed -> 0xFF/0x00)
                let l0 = if (a[0:8] as s8) < (b[0:8] as s8) { u32:0xFF } else { u32:0 };
                let l1 = if (a[8:16] as s8) < (b[8:16] as s8) { u32:0xFF } else { u32:0 };
                let l2 = if (a[16:24] as s8) < (b[16:24] as s8) { u32:0xFF } else { u32:0 };
                let l3 = if (a[24:32] as s8) < (b[24:32] as s8) { u32:0xFF } else { u32:0 };
                l0 | (l1 << u32:8) | (l2 << u32:16) | (l3 << u32:24)
            },
            u5:8 => { // icmp4.ge (signed -> 0xFF/0x00)
                let l0 = if (a[0:8] as s8) >= (b[0:8] as s8) { u32:0xFF } else { u32:0 };
                let l1 = if (a[8:16] as s8) >= (b[8:16] as s8) { u32:0xFF } else { u32:0 };
                let l2 = if (a[16:24] as s8) >= (b[16:24] as s8) { u32:0xFF } else { u32:0 };
                let l3 = if (a[24:32] as s8) >= (b[24:32] as s8) { u32:0xFF } else { u32:0 };
                l0 | (l1 << u32:8) | (l2 << u32:16) | (l3 << u32:24)
            },
            u5:9 => { // icmp4.eq
                let l0 = if a[0:8] == b[0:8] { u32:0xFF } else { u32:0 };
                let l1 = if a[8:16] == b[8:16] { u32:0xFF } else { u32:0 };
                let l2 = if a[16:24] == b[16:24] { u32:0xFF } else { u32:0 };
                let l3 = if a[24:32] == b[24:32] { u32:0xFF } else { u32:0 };
                l0 | (l1 << u32:8) | (l2 << u32:16) | (l3 << u32:24)
            },
            u5:10 => { // icmp4.ne
                let l0 = if a[0:8] != b[0:8] { u32:0xFF } else { u32:0 };
                let l1 = if a[8:16] != b[8:16] { u32:0xFF } else { u32:0 };
                let l2 = if a[16:24] != b[16:24] { u32:0xFF } else { u32:0 };
                let l3 = if a[24:32] != b[24:32] { u32:0xFF } else { u32:0 };
                l0 | (l1 << u32:8) | (l2 << u32:16) | (l3 << u32:24)
            },
            u5:11 => { // icmp4.ult (unsigned -> 0xFF/0x00)
                let l0 = if a[0:8] < b[0:8] { u32:0xFF } else { u32:0 };
                let l1 = if a[8:16] < b[8:16] { u32:0xFF } else { u32:0 };
                let l2 = if a[16:24] < b[16:24] { u32:0xFF } else { u32:0 };
                let l3 = if a[24:32] < b[24:32] { u32:0xFF } else { u32:0 };
                l0 | (l1 << u32:8) | (l2 << u32:16) | (l3 << u32:24)
            },
            u5:12 => { // icmp4.uge (unsigned -> 0xFF/0x00)
                let l0 = if a[0:8] >= b[0:8] { u32:0xFF } else { u32:0 };
                let l1 = if a[8:16] >= b[8:16] { u32:0xFF } else { u32:0 };
                let l2 = if a[16:24] >= b[16:24] { u32:0xFF } else { u32:0 };
                let l3 = if a[24:32] >= b[24:32] { u32:0xFF } else { u32:0 };
                l0 | (l1 << u32:8) | (l2 << u32:16) | (l3 << u32:24)
            },
            u5:13 => { // sext.b
                let sb = (a >> ((lane_sel as u32) * u32:8))[0:8] as s8;
                (sb as s32) as u32
            },
            u5:14 => { // zext.b
                let zb = (a >> ((lane_sel as u32) * u32:8))[0:8];
                zb as u32
            },
            _ => { // packb4: {b[15:0], a[15:0]}
                (a[0:16] as u32) | ((b[0:16] as u32) << u32:16)
            },
        };
        (gpu_types::GHCI_FAULT_KIND_NONE, res)
    }
}

// Execute 64-bit atomic operation (atom64/atoms64) with full pair/LDS/a64 validation.
pub fn su_eval_atom64(
    op: u4,
    ea: u64,
    old_val: u64,
    src2: u64,
    cmp_val: u64,
    is_lds: bool,
    is_a64: bool,
    va_bits_gt_32: bool,
    lds_bytes: u32,
    rd_reg: u7,
    rs1_reg: u7,
    rs2_reg: u7,
    rs3_reg: u7,
    max_pair_base: u7,
    cap_int64_atom: bool,
) -> (u4, u64) {
    let eff_int64_atom = cap_int64_atom && gpu_types::CFG_ENABLE_INT64_ATOMIC;
    let a64_bad = is_a64 && (is_lds || !va_bits_gt_32 || rs1_reg > max_pair_base);
    let pair_bad = rd_reg > max_pair_base || rs2_reg > max_pair_base ||
                   (op == u4:10 && rs3_reg > max_pair_base) || (op != u4:10 && rs3_reg != u7:0);
    let lds_bad = is_lds && lds_bytes < u32:8;
    let va_oob = if gpu_types::CFG_GPU_VA_BITS >= u8:64 {
        false
    } else {
        (ea >> (gpu_types::CFG_GPU_VA_BITS as u64)) != u64:0
    };
    if !eff_int64_atom || op > u4:10 || a64_bad || pair_bad || lds_bad {
        (gpu_types::GHCI_FAULT_KIND_INVALID_OP, u64:0)
    } else if !is_lds && va_oob {
        (gpu_types::GHCI_FAULT_KIND_PAGE_FAULT, u64:0)
    } else if (ea & u64:7) != u64:0 {
        (gpu_types::GHCI_FAULT_KIND_PERM_FAULT, u64:0)
    } else {
        let new_val = match op {
            u4:0  => old_val & src2,
            u4:1  => old_val | src2,
            u4:2  => old_val ^ src2,
            u4:3  => src2,
            u4:4  => old_val + src2,
            u4:5  => old_val - src2,
            u4:6  => if (old_val as s64) > (src2 as s64) { old_val } else { src2 },
            u4:7  => if (old_val as s64) < (src2 as s64) { old_val } else { src2 },
            u4:8  => if old_val > src2 { old_val } else { src2 },
            u4:9  => if old_val < src2 { old_val } else { src2 },
            _     => if old_val == cmp_val { src2 } else { old_val },
        };
        (gpu_types::GHCI_FAULT_KIND_NONE, new_val)
    }
}

// Execute Integer Dot Product (sdot4..sudot2) with exact >=34-bit intermediate & optional sat.
pub fn su_eval_int_dot(
    sub: u3,
    a: u32,
    b: u32,
    acc: u32,
    sat: bool,
    cap_idot: bool,
) -> (u4, u32) {
    let eff_idot = cap_idot && gpu_types::CFG_ENABLE_INT_DOT_PRODUCT;
    if !eff_idot || sub > u3:5 {
        (gpu_types::GHCI_FAULT_KIND_INVALID_OP, u32:0)
    } else if sub == u3:1 || sub == u3:4 {
        // Unsigned udot4 / udot2
        let prod = if sub == u3:1 {
            (a[0:8] as u64) * (b[0:8] as u64) +
            (a[8:16] as u64) * (b[8:16] as u64) +
            (a[16:24] as u64) * (b[16:24] as u64) +
            (a[24:32] as u64) * (b[24:32] as u64)
        } else {
            (a[0:16] as u64) * (b[0:16] as u64) +
            (a[16:32] as u64) * (b[16:32] as u64)
        };
        let sum = prod + (acc as u64);
        let res = if sat && sum > u64:0xFFFF_FFFF { u32:0xFFFF_FFFF } else { sum as u32 };
        (gpu_types::GHCI_FAULT_KIND_NONE, res)
    } else {
        // Signed sdot4/sdot2 or mixed sudot4/sudot2 (rs1 signed, rs2 unsigned)
        let is_mixed = sub == u3:2 || sub == u3:5;
        let is_2x16 = sub == u3:3 || sub == u3:5;
        let prod = if is_2x16 {
            let a0 = (a[0:16] as s16) as s64;
            let a1 = (a[16:32] as s16) as s64;
            let b0 = if is_mixed { (b[0:16] as u64) as s64 } else { (b[0:16] as s16) as s64 };
            let b1 = if is_mixed { (b[16:32] as u64) as s64 } else { (b[16:32] as s16) as s64 };
            a0 * b0 + a1 * b1
        } else {
            let a0 = (a[0:8] as s8) as s64;
            let a1 = (a[8:16] as s8) as s64;
            let a2 = (a[16:24] as s8) as s64;
            let a3 = (a[24:32] as s8) as s64;
            let b0 = if is_mixed { (b[0:8] as u64) as s64 } else { (b[0:8] as s8) as s64 };
            let b1 = if is_mixed { (b[8:16] as u64) as s64 } else { (b[8:16] as s8) as s64 };
            let b2 = if is_mixed { (b[16:24] as u64) as s64 } else { (b[16:24] as s8) as s64 };
            let b3 = if is_mixed { (b[24:32] as u64) as s64 } else { (b[24:32] as s8) as s64 };
            a0 * b0 + a1 * b1 + a2 * b2 + a3 * b3
        };
        let sum = prod + ((acc as s32) as s64);
        let res = if sat {
            if sum > s64:0x7FFF_FFFF { u32:0x7FFF_FFFF }
            else if sum < -s64:0x8000_0000 { u32:0x8000_0000 }
            else { (sum as s32) as u32 }
        } else {
            (sum as s32) as u32
        };
        (gpu_types::GHCI_FAULT_KIND_NONE, res)
    }
}

// Evaluate Multiview ViewIndex built-in operand 126 (view_idx).
pub fn su_eval_view_idx(active_view: u5, multiview_active: bool, cap_multiview: bool) -> u32 {
    if cap_multiview && gpu_types::CFG_ENABLE_MULTIVIEW && multiview_active {
        active_view as u32
    } else {
        u32:0
    }
}

// Validate Vulkan Memory Model fence imm[11:0] and MBZ fields (including imm_hi).
pub fn su_validate_vmm_fence(imm: u12, imm_hi: u10, rd: u7, rs1: u7, cap_vmm: bool) -> u4 {
    let eff_vmm = cap_vmm && gpu_types::CFG_ENABLE_VULKAN_MEMORY_MODEL;
    if imm[8:12] != u4:0 || imm_hi != u10:0 || rd != u7:0 || rs1 != u7:0 {
        gpu_types::GHCI_FAULT_KIND_INVALID_OP
    } else if !eff_vmm && imm[3:8] != u5:0 {
        gpu_types::GHCI_FAULT_KIND_INVALID_OP
    } else {
        gpu_types::GHCI_FAULT_KIND_NONE
    }
}

// Validate Vulkan Memory Model .acq/.rel/.acq_rel modifier on LOAD/STORE/atom/lds/sts/sw.x/lwc.
pub fn su_validate_vmm_mem_ord(
    mem_op_kind: u2,
    mem_ord: u2,
    cap_vmm: bool,
) -> u4 {
    let eff_vmm = cap_vmm && gpu_types::CFG_ENABLE_VULKAN_MEMORY_MODEL;
    if mem_ord != u2:0 && !eff_vmm {
        gpu_types::GHCI_FAULT_KIND_INVALID_OP
    } else if mem_op_kind == SU_MEM_ORD_SWX_LWC && mem_ord != u2:0 {
        gpu_types::GHCI_FAULT_KIND_INVALID_OP
    } else if mem_op_kind == SU_MEM_ORD_LOAD && (mem_ord == u2:2 || mem_ord == u2:3) {
        gpu_types::GHCI_FAULT_KIND_INVALID_OP
    } else if mem_op_kind == SU_MEM_ORD_STORE && (mem_ord == u2:1 || mem_ord == u2:3) {
        gpu_types::GHCI_FAULT_KIND_INVALID_OP
    } else {
        gpu_types::GHCI_FAULT_KIND_NONE
    }
}

// ============================================================================
// Procedures
// ============================================================================

//
// SuWarpProc
//

// Stateful warp execution proc with externalized SFU (am_sfu) channel.
pub proc SuWarpProc {
    cmd_r: chan<SuInstr> in;
    rsp_s: chan<SuStepOut> out;
    sfu_req_s: chan<(u8, u32)> out;
    sfu_rsp_r: chan<u32> in;

    init {
        SuWarpState {
            regs: u32[SU_LANES][SU_REGS]:[u32[SU_LANES]:[u32:0, ...], ...],
            exec_mask: u8:0xFF,
            exec_mask32: u32:0xFFFF_FFFF,
            killed_mask32: u32:0,
            pc: u16:0,
        }
    }

    config(
        cmd_r: chan<SuInstr> in,
        rsp_s: chan<SuStepOut> out,
        sfu_req_s: chan<(u8, u32)> out,
        sfu_rsp_r: chan<u32> in,
    ) {
        (cmd_r, rsp_s, sfu_req_s, sfu_rsp_r)
    }

    next(state: SuWarpState) {
        let (tok, instr) = recv(join(), cmd_r);
        let (tok, sfu_res) = if instr.unit == ATG_UNIT_XU {
            for (lane, (t, acc)): (u32, (token, u32[SU_LANES])) in u32:0..SU_LANES {
                let t2 = send(t, sfu_req_s, (instr.op, state.regs[instr.rs1][lane]));
                let (t3, val) = recv(t2, sfu_rsp_r);
                (t3, update(acc, lane, val))
            }((tok, u32[SU_LANES]:[u32:0, ...]))
        } else {
            (tok, u32[SU_LANES]:[u32:0, ...])
        };
        let step_out = su_warp_step_with_sfu(state, instr, sfu_res);
        send(tok, rsp_s, step_out);
        step_out.state
    }
}

// AMBA NoC-connected Shader Unit global memory/atomic proc (AmbReq/AmbRsp + fault propagation).
pub proc SuNocWarpProc {
    mem_cmd_r: chan<(bool, u64, u32)> in;
    mem_rsp_s: chan<(bool, u4, u32)> out;
    amb_req_s: chan<gpu_types::AmbReq> out;
    amb_rsp_r: chan<gpu_types::AmbRsp> in;

    init { u8:0 }

    config(
        mem_cmd_r: chan<(bool, u64, u32)> in,
        mem_rsp_s: chan<(bool, u4, u32)> out,
        amb_req_s: chan<gpu_types::AmbReq> out,
        amb_rsp_r: chan<gpu_types::AmbRsp> in,
    ) {
        (mem_cmd_r, mem_rsp_s, amb_req_s, amb_rsp_r)
    }

    next(tag_cnt: u8) {
        let (tok, (is_write, ea, wval)) = recv(join(), mem_cmd_r);
        let val_fk = su_validate_subword_mem(u4:4, ea, false, u32:0, true, true);
        if gpu_types::CFG_NSU == u8:0 {
            send(tok, mem_rsp_s, (false, gpu_types::GHCI_FAULT_KIND_KICK_ABSENT, u32:0));
            tag_cnt
        } else if val_fk != gpu_types::GHCI_FAULT_KIND_NONE {
            send(tok, mem_rsp_s, (false, val_fk, u32:0));
            tag_cnt
        } else {
            let word_idx = ea[2:5];
            let wdata_line = if is_write {
                update(u32[8]:[u32:0, ...], word_idx, wval)
            } else {
                u32[8]:[u32:0, ...]
            };
            let tok = send(tok, amb_req_s, gpu_types::AmbReq {
                write: is_write,
                line: gpu_types::amb_addr_to_line(ea),
                be: u32:0x0000_000F << (ea[0:5] as u32),
                wdata: wdata_line,
                tag: tag_cnt,
                chk: false, tbl: false, slot: u6:0, session: u4:0,
                exec_type: if is_write { gpu_types::AMB_EXEC_WRITE } else { gpu_types::AMB_EXEC_READ },
            });
            let (tok, mrsp) = recv(tok, amb_rsp_r);
            let fk = if mrsp.error { gpu_types::GHCI_FAULT_KIND_AXI_ERROR }
                     else { gpu_types::GHCI_FAULT_KIND_NONE };
            let rval = if mrsp.error { u32:0 } else { mrsp.rdata[word_idx] };
            send(tok, mem_rsp_s, (!mrsp.error, fk, rval));
            tag_cnt + u8:1
        }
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

// Behavioral SFU responder stub proc for simulation (externalized am_sfu).
proc SuSfuStubProc {
    req_r: chan<(u8, u32)> in;
    rsp_s: chan<u32> out;

    init { () }

    config(req_r: chan<(u8, u32)> in, rsp_s: chan<u32> out) { (req_r, rsp_s) }

    next(_: ()) {
        let (tok, (op, a)) = recv(join(), req_r);
        send(tok, rsp_s, su_sfu_op(op, a));
    }
}

#[test_proc]
proc SuWarpProcTest {
    terminator: chan<bool> out;
    cmd_s: chan<SuInstr> out;
    rsp_r: chan<SuStepOut> in;

    config(terminator: chan<bool> out) {
        let (cmd_s, cmd_r) = chan<SuInstr>("cmd");
        let (rsp_s, rsp_r) = chan<SuStepOut>("rsp");
        let (sfu_req_s, sfu_req_r) = chan<(u8, u32)>("sfu_req");
        let (sfu_rsp_s, sfu_rsp_r) = chan<u32>("sfu_rsp");
        spawn SuWarpProc(cmd_r, rsp_s, sfu_req_s, sfu_rsp_r);
        spawn SuSfuStubProc(sfu_req_r, sfu_rsp_s);
        (terminator, cmd_s, rsp_r)
    }

    init { () }

    next(state: ()) {
        // 0. MOVI r0, 0x40000000 (verifies r0 is ordinary writable register per §12.2)
        let i0 = SuInstr {
            unit: ATG_UNIT_ALU, op: ATG_ALU_MOVI as u8, rd: u4:0,
            rs1: u4:0, rs2: u4:0, rs3: u4:0, imm: u32:0x40000000,
            use_imm: true, sat: false, wrd: true,
        };
        let tok = send(join(), cmd_s, i0);
        let (tok, out0) = recv(tok, rsp_r);
        assert_eq(out0.state.regs[0][0], u32:0x40000000);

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
        assert_eq(out2.state.pc, u16:3);

        // 3. RCP r3, r2 -> 0.5f (0x3F000000)
        let i3 = SuInstr {
            unit: ATG_UNIT_XU, op: ATG_XU_RCP, rd: u4:3,
            rs1: u4:2, rs2: u4:0, rs3: u4:0, imm: u32:0,
            use_imm: false, sat: false, wrd: true,
        };
        let tok = send(tok, cmd_s, i3);
        let (tok, out3) = recv(tok, rsp_r);
        assert_eq(out3.lane_res[0], u32:0x3F000000);

        // 4. kill (ATG_UNIT_EXEC op=0): preserves exec_mask32, sets killed_mask32
        let i4 = SuInstr {
            unit: ATG_UNIT_EXEC, op: u8:0, rd: u4:0,
            rs1: u4:0, rs2: u4:0, rs3: u4:0, imm: u32:0x0000_0005,
            use_imm: true, sat: false, wrd: false,
        };
        let tok = send(tok, cmd_s, i4);
        let (tok, out4) = recv(tok, rsp_r);
        assert_eq(out4.state.exec_mask32, u32:0xFFFF_FFFF);
        assert_eq(out4.state.killed_mask32, u32:0x0000_0005);

        // 5. Partial-warp terminate (op=2): clears only terminated lanes in exec_mask32
        let i5 = SuInstr {
            unit: ATG_UNIT_EXEC, op: u8:2, rd: u4:0,
            rs1: u4:0, rs2: u4:0, rs3: u4:0, imm: u32:0x0000_000A,
            use_imm: true, sat: false, wrd: false,
        };
        let tok = send(tok, cmd_s, i5);
        let (tok, out5) = recv(tok, rsp_r);
        assert_eq(out5.state.exec_mask32, u32:0xFFFF_FFF5);
        assert_eq(out5.state.killed_mask32, u32:0x0000_000F);
        assert_eq(su_validate_subword_mem_a64(u4:1, u64:0x1003, false, true, u32:0, true, true), gpu_types::GHCI_FAULT_KIND_NONE);
        assert_eq(su_validate_subword_mem_a64(u4:4, u64:0x1002, false, true, u32:0, true, true), gpu_types::GHCI_FAULT_KIND_PERM_FAULT);
        assert_eq(su_validate_subword_mem_a64(u4:2, u64:0x1002, false, true, u32:0, true, false), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
        assert_eq(su_validate_subword_mem_a64(u4:4, u64:0x100_0000_0000, false, true, u32:0, true, true), gpu_types::GHCI_FAULT_KIND_PAGE_FAULT);

        send(tok, terminator, true);
    }
}

#[test]
fn test_su_ghci_1_1_subgroup_dispatch_base_texel_buf_and_layer() {
    // SUBGROUP_BASIC always valid even when CAP_SUBGROUP == false
    assert_eq(su_check_subgroup_op(GSI1_SUBGROUP_BASIC, false), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(su_check_subgroup_op(GSI1_SUBGROUP_EXT, false), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(su_check_subgroup_op(GSI1_SUBGROUP_EXT, true), gpu_types::GHCI_FAULT_KIND_NONE);

    // CMD_DISPATCH_BASE builtins: wgx = base + g, nwgx = count
    let bi = su_eval_dispatch_builtins(u32:10, u32:20, u32:30, u32:2, u32:3, u32:4, u32:8, u32:8, u32:1);
    assert_eq(bi.wgx, u32:12);
    assert_eq(bi.wgy, u32:23);
    assert_eq(bi.wgz, u32:34);
    assert_eq(bi.nwgx, u32:8);
    assert_eq(bi.nwgy, u32:8);
    assert_eq(bi.nwgz, u32:1);

    // Texel buffer load
    let tb_desc = gpu_types::GhciTextureDescriptor {
        base_address: u64:0x4000_0000,
        width: u16:16, height: u16:0, depth: u16:1,
        row_pitch_bytes: u32:0, slice_pitch_bytes: u32:0,
        format: gpu_types::GHCI_FMT_R32G32B32A32_SFLOAT,
        mip_levels: u8:1, sample_count: u8:1, dimension: u8:0,
        flags: gpu_types::GHCI_TEX_FLAG_TEXEL_BUFFER as u16,
        component_swizzle: gpu_types::GHCI_SWIZZLE_IDENTITY,
    };
    let val = gpu_types::RgbaF32 { r: u32:0x3F800000, g: u32:0, b: u32:0, a: u32:0x3F800000 };
    let res = su_texel_buffer_load(tb_desc, s32:3, u32:16, false, val);
    assert_eq(res.byte_addr, u64:0x4000_0030);
    assert_eq(res.oob, false);

    // LAYER output
    let l_out = su_emit_layer_output(u32:5, true);
    assert_eq(l_out.layer, u32:5);
    assert_eq(l_out.layer_valid, true);
}

#[test]
fn test_su_ghci_1_1_optional_features() {
    // 8/16/32/64-bit storage validation, LDS size, non-clobbering store merge, & sign/zero extension
    assert_eq(su_validate_subword_mem(u4:1, u64:0x1003, false, u32:0, true, false), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(su_validate_subword_mem(u4:1, u64:0x1003, false, u32:0, false, true), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(su_validate_subword_mem(u4:2, u64:0x1002, false, u32:0, true, true), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(su_validate_subword_mem(u4:2, u64:0x1002, false, u32:0, true, false), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(su_validate_subword_mem(u4:2, u64:0x1003, false, u32:0, true, true), gpu_types::GHCI_FAULT_KIND_PERM_FAULT);
    assert_eq(su_validate_subword_mem(u4:2, u64:0x0003, true, u32:64, true, true), gpu_types::GHCI_FAULT_KIND_PERM_FAULT);
    assert_eq(su_validate_subword_mem(u4:4, u64:0x0003, true, u32:64, true, true), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(su_validate_subword_mem(u4:8, u64:0x1008, false, u32:0, true, true), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(su_validate_subword_mem(u4:8, u64:0x1004, false, u32:0, true, true), gpu_types::GHCI_FAULT_KIND_PERM_FAULT);
    assert_eq(su_validate_subword_mem(u4:4, u64:0x100_0000_0000, false, u32:0, true, true), gpu_types::GHCI_FAULT_KIND_PAGE_FAULT);
    assert_eq(su_validate_subword_mem(u4:3, u64:0x1000, false, u32:0, true, true), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(su_validate_subword_mem(u4:2, u64:0x0000, true, u32:1, true, true), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(su_load_subword_ext(u32:0x8000_00FF, u2:0, u3:1, true), u32:0xFFFF_FFFF);
    assert_eq(su_load_subword_ext(u32:0x8000_00FF, u2:0, u3:1, false), u32:0x0000_00FF);
    assert_eq(su_load_subword_ext(u32:0x8001_0000, u2:2, u3:2, true), u32:0xFFFF_8001);
    assert_eq(su_load_subword_ext(u32:0x8001_0000, u2:2, u3:2, false), u32:0x0000_8001);
    assert_eq(su_store_subword_merge(u32:0x1122_3344, u32:0xAA, u2:1, u3:1), u32:0x1122_AA44);
    assert_eq(su_store_subword_merge(u32:0x1122_3344, u32:0xBEEF, u2:2, u3:2), u32:0xBEEF_3344);

    // Shader Int8 (all 16 ops + MBZ checks)
    assert_eq(su_eval_int8x4(u5:0, u32:0xFF_01_02_03, u32:0x02_01_FF_01, u5:0, u7:0, true).1, u32:0x01_02_01_04);
    assert_eq(su_eval_int8x4(u5:1, u32:0x05_01_02_03, u32:0x02_02_01_01, u5:0, u7:0, true).1, u32:0x03_FF_01_02);
    assert_eq(su_eval_int8x4(u5:2, u32:0x02_03_04_05, u32:0x03_02_04_05, u5:0, u7:0, true).1, u32:0x06_06_10_19);
    assert_eq(su_eval_int8x4(u5:3, u32:0xFF_05_80_01, u32:0x01_02_7F_00, u5:0, u7:0, true).1, u32:0xFF_02_80_00);
    assert_eq(su_eval_int8x4(u5:4, u32:0xFF_05_80_01, u32:0x01_02_7F_00, u5:0, u7:0, true).1, u32:0x01_05_7F_01);
    assert_eq(su_eval_int8x4(u5:5, u32:0xFF_05_80_01, u32:0x01_02_7F_00, u5:0, u7:0, true).1, u32:0x01_02_7F_00);
    assert_eq(su_eval_int8x4(u5:6, u32:0xFF_05_80_01, u32:0x01_02_7F_00, u5:0, u7:0, true).1, u32:0xFF_05_80_01);
    assert_eq(su_eval_int8x4(u5:7, u32:0xFF_05_00_01, u32:0x01_05_00_00, u5:0, u7:0, true).1, u32:0xFF_00_00_00);
    assert_eq(su_eval_int8x4(u5:8, u32:0xFF_05_00_01, u32:0x01_05_00_00, u5:0, u7:0, true).1, u32:0x00_FF_FF_FF);
    assert_eq(su_eval_int8x4(u5:9, u32:0x01_02_03_04, u32:0x01_00_03_05, u5:0, u7:0, true).1, u32:0xFF_00_FF_00);
    assert_eq(su_eval_int8x4(u5:10, u32:0x01_02_03_04, u32:0x01_00_03_05, u5:0, u7:0, true).1, u32:0x00_FF_00_FF);
    assert_eq(su_eval_int8x4(u5:11, u32:0xFF_05_00_01, u32:0x01_05_00_00, u5:0, u7:0, true).1, u32:0x00_00_00_00);
    assert_eq(su_eval_int8x4(u5:12, u32:0xFF_05_00_01, u32:0x01_05_00_00, u5:0, u7:0, true).1, u32:0xFF_FF_FF_FF);
    assert_eq(su_eval_int8x4(u5:13, u32:0x00_80_00_00, u32:0, u5:2, u7:0, true).1, u32:0xFFFF_FF80);
    assert_eq(su_eval_int8x4(u5:14, u32:0x00_80_00_00, u32:0, u5:2, u7:0, true).1, u32:0x0000_0080);
    assert_eq(su_eval_int8x4(u5:15, u32:0x0000_3412, u32:0x0000_7856, u5:0, u7:0, true).1, u32:0x7856_3412);
    assert_eq(su_eval_int8x4(u5:13, u32:0, u32:0, u5:0, u7:1, true).0, gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(su_eval_int8x4(u5:16, u32:0, u32:0, u5:0, u7:0, true).0, gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(su_eval_int8x4(u5:0, u32:1, u32:1, u5:0, u7:0, false).0, gpu_types::GHCI_FAULT_KIND_INVALID_OP);

    // Int64 Atomics (all ops, signed vs unsigned min/max, cmpxchg, pair/a64/LDS validation)
    assert_eq(su_eval_atom64(u4:4, u64:0x1008, u64:0x1_0000_0000, u64:0x2_0000_0005, u64:0, false, false, true, u32:0, u7:0, u7:2, u7:4, u7:0, u7:61, true), (gpu_types::GHCI_FAULT_KIND_NONE, u64:0x3_0000_0005));
    assert_eq(su_eval_atom64(u4:0, u64:0x1008, u64:0xFF, u64:0x0F, u64:0, false, false, true, u32:0, u7:0, u7:2, u7:4, u7:0, u7:61, true).1, u64:0x0F);
    assert_eq(su_eval_atom64(u4:1, u64:0x1008, u64:0xF0, u64:0x0F, u64:0, false, false, true, u32:0, u7:0, u7:2, u7:4, u7:0, u7:61, true).1, u64:0xFF);
    assert_eq(su_eval_atom64(u4:2, u64:0x1008, u64:0xFF, u64:0x0F, u64:0, false, false, true, u32:0, u7:0, u7:2, u7:4, u7:0, u7:61, true).1, u64:0xF0);
    assert_eq(su_eval_atom64(u4:3, u64:0x1008, u64:0xFF, u64:0x42, u64:0, false, false, true, u32:0, u7:0, u7:2, u7:4, u7:0, u7:61, true).1, u64:0x42);
    assert_eq(su_eval_atom64(u4:5, u64:0x1008, u64:10, u64:3, u64:0, false, false, true, u32:0, u7:0, u7:2, u7:4, u7:0, u7:61, true).1, u64:7);
    assert_eq(su_eval_atom64(u4:6, u64:0x1008, u64:0x8000_0000_0000_0000, u64:1, u64:0, false, false, true, u32:0, u7:0, u7:2, u7:4, u7:0, u7:61, true).1, u64:1); // smax
    assert_eq(su_eval_atom64(u4:8, u64:0x1008, u64:0x8000_0000_0000_0000, u64:1, u64:0, false, false, true, u32:0, u7:0, u7:2, u7:4, u7:0, u7:61, true).1, u64:0x8000_0000_0000_0000); // umax
    assert_eq(su_eval_atom64(u4:10, u64:0x1008, u64:99, u64:123, u64:99, false, false, true, u32:0, u7:0, u7:2, u7:4, u7:6, u7:61, true).1, u64:123); // cmpxchg hit
    assert_eq(su_eval_atom64(u4:10, u64:0x1008, u64:99, u64:123, u64:50, false, false, true, u32:0, u7:0, u7:2, u7:4, u7:6, u7:61, true).1, u64:99); // cmpxchg miss
    assert_eq(su_eval_atom64(u4:4, u64:0x1004, u64:0, u64:1, u64:0, false, false, true, u32:0, u7:0, u7:2, u7:4, u7:0, u7:61, true).0, gpu_types::GHCI_FAULT_KIND_PERM_FAULT);
    assert_eq(su_eval_atom64(u4:4, u64:0x1008, u64:0, u64:1, u64:0, false, false, true, u32:0, u7:0, u7:2, u7:4, u7:0, u7:61, false).0, gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(su_eval_atom64(u4:11, u64:0x1008, u64:0, u64:1, u64:0, false, false, true, u32:0, u7:0, u7:2, u7:4, u7:0, u7:61, true).0, gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(su_eval_atom64(u4:4, u64:0x1008, u64:0, u64:1, u64:0, true, false, true, u32:4, u7:0, u7:2, u7:4, u7:0, u7:61, true).0, gpu_types::GHCI_FAULT_KIND_INVALID_OP);

    // Integer Dot Product (udot4, sudot4, sdot2/udot2 sat +/- & wraparound)
    assert_eq(su_eval_int_dot(u3:2, u32:0xFF_01_FE_02, u32:0x01_02_03_04, u32:10, false, true), (gpu_types::GHCI_FAULT_KIND_NONE, u32:13));
    assert_eq(su_eval_int_dot(u3:1, u32:0x01_02_03_04, u32:0x01_01_01_01, u32:5, false, true), (gpu_types::GHCI_FAULT_KIND_NONE, u32:15));
    assert_eq(su_eval_int_dot(u3:4, u32:0xFFFF_FFFF, u32:0xFFFF_FFFF, u32:1, true, true).1, u32:0xFFFF_FFFF);
    assert_eq(su_eval_int_dot(u3:3, u32:0x7FFF_7FFF, u32:0x7FFF_7FFF, u32:0x7FFF_FFFF, true, true).1, u32:0x7FFF_FFFF);
    assert_eq(su_eval_int_dot(u3:3, u32:0x8000_8000, u32:0x7FFF_7FFF, u32:0x8000_0000, true, true).1, u32:0x8000_0000);
    assert_eq(su_eval_int_dot(u3:3, u32:0x7FFF_7FFF, u32:0x7FFF_7FFF, u32:1, false, true).1, u32:0x7FFE_0003);
    assert_eq(su_eval_int_dot(u3:0, u32:1, u32:1, u32:0, false, false).0, gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(su_eval_int_dot(u3:6, u32:1, u32:1, u32:0, false, true).0, gpu_types::GHCI_FAULT_KIND_INVALID_OP);

    // Multiview view_idx & Vulkan Memory Model
    assert_eq(GSI1_BUILTIN_VIEW_IDX, u8:126);
    assert_eq(su_eval_view_idx(u5:3, true, true), u32:3);
    assert_eq(su_eval_view_idx(u5:3, true, false), u32:0);
    assert_eq(su_validate_vmm_fence(u12:0x070, u10:0, u7:0, u7:0, true), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(su_validate_vmm_fence(u12:0x007, u10:0, u7:0, u7:0, false), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(su_validate_vmm_fence(u12:0x008, u10:0, u7:0, u7:0, false), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(su_validate_vmm_fence(u12:0x100, u10:0, u7:0, u7:0, true), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(su_validate_vmm_fence(u12:0x000, u10:1, u7:0, u7:0, true), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(su_validate_vmm_fence(u12:0x000, u10:0, u7:1, u7:0, true), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(su_validate_vmm_mem_ord(SU_MEM_ORD_LOAD, u2:1, true), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(su_validate_vmm_mem_ord(SU_MEM_ORD_LOAD, u2:2, true), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(su_validate_vmm_mem_ord(SU_MEM_ORD_STORE, u2:2, true), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(su_validate_vmm_mem_ord(SU_MEM_ORD_STORE, u2:1, true), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(su_validate_vmm_mem_ord(SU_MEM_ORD_ATOMIC, u2:3, true), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(su_validate_vmm_mem_ord(SU_MEM_ORD_ATOMIC, u2:3, false), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(su_validate_vmm_mem_ord(SU_MEM_ORD_SWX_LWC, u2:1, true), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
}

#[test]
fn test_su_cfg_gating_enabled_and_disabled() {
    // DISPATCH_BASE enabled vs disabled
    let db_on = su_eval_dispatch_builtins_cfg(u32:4, u32:8, u32:2, u32:1, u32:2, u32:3, u32:16, u32:16, u32:4, true);
    assert_eq((db_on.wgx, db_on.wgy, db_on.wgz), (u32:5, u32:10, u32:5));
    let db_off = su_eval_dispatch_builtins_cfg(u32:4, u32:8, u32:2, u32:1, u32:2, u32:3, u32:16, u32:16, u32:4, false);
    assert_eq((db_off.wgx, db_off.wgy, db_off.wgz), (u32:1, u32:2, u32:3));

    // Subword 8/16, Int8, Atom64, IDot, Multiview, VMM enabled vs disabled
    assert_eq(su_validate_subword_mem(u4:1, u64:0x101, false, u32:0, true, false), gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(su_validate_subword_mem(u4:1, u64:0x101, false, u32:0, false, false), gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(su_eval_int8x4(u5:0, u32:0x01020304, u32:0x01010101, u5:0, u7:0, true).0, gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(su_eval_int8x4(u5:0, u32:0x01020304, u32:0x01010101, u5:0, u7:0, false).0, gpu_types::GHCI_FAULT_KIND_INVALID_OP);
    assert_eq(su_eval_atom64(u4:4, u64:0x2000, u64:1, u64:2, u64:0, false, false, true, u32:0, u7:0, u7:2, u7:4, u7:0, u7:61, true).0, gpu_types::GHCI_FAULT_KIND_NONE);
    assert_eq(su_eval_atom64(u4:4, u64:0x2000, u64:1, u64:2, u64:0, false, false, true, u32:0, u7:0, u7:2, u7:4, u7:0, u7:61, false).0, gpu_types::GHCI_FAULT_KIND_INVALID_OP);
}

#[test_proc]
proc SuNocWarpProcTest {
    terminator: chan<bool> out;
    mem_cmd_s: chan<(bool, u64, u32)> out;
    mem_rsp_r: chan<(bool, u4, u32)> in;
    amb_req_r: chan<gpu_types::AmbReq> in;
    amb_rsp_s: chan<gpu_types::AmbRsp> out;

    init { () }

    config(terminator: chan<bool> out) {
        let (mem_cmd_s, mem_cmd_r) = chan<(bool, u64, u32)>("su_mcmd");
        let (mem_rsp_s, mem_rsp_r) = chan<(bool, u4, u32)>("su_mrsp");
        let (amb_req_s, amb_req_r) = chan<gpu_types::AmbReq>("amb_req");
        let (amb_rsp_s, amb_rsp_r) = chan<gpu_types::AmbRsp>("amb_rsp");
        spawn SuNocWarpProc(mem_cmd_r, mem_rsp_s, amb_req_s, amb_rsp_r);
        (terminator, mem_cmd_s, mem_rsp_r, amb_req_r, amb_rsp_s)
    }

    next(state: ()) {
        let tok = send(join(), mem_cmd_s, (false, u64:0x4000, u32:0));
        let (tok, areq) = recv(tok, amb_req_r);
        let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp {
            write: false, tag: areq.tag, rdata: u32[8]:[u32:0, ...], error: true,
        });
        let (tok, (ok, fk, _)) = recv(tok, mem_rsp_r);
        assert_eq(ok, false);
        assert_eq(fk, gpu_types::GHCI_FAULT_KIND_AXI_ERROR);

        // Word-aligned offset (ea[2:5] = 3) write and readback
        let tok = send(tok, mem_cmd_s, (true, u64:0x400C, u32:0xABCD_1234));
        let (tok, wreq) = recv(tok, amb_req_r);
        assert_eq(wreq.wdata[3], u32:0xABCD_1234);
        let tok = send(tok, amb_rsp_s, gpu_types::AmbRsp {
            write: true, tag: wreq.tag, rdata: u32[8]:[u32:0, ...], error: false,
        });
        let (tok, (ok_w, fk_w, _)) = recv(tok, mem_rsp_r);
        assert_eq(ok_w, true);
        assert_eq(fk_w, gpu_types::GHCI_FAULT_KIND_NONE);

        // Unaligned 32-bit access rejected by su_validate_subword_mem without AmbReq
        let tok = send(tok, mem_cmd_s, (false, u64:0x4002, u32:0));
        let (tok, (ok_u, fk_u, _)) = recv(tok, mem_rsp_r);
        assert_eq(ok_u, false);
        assert_eq(fk_u, gpu_types::GHCI_FAULT_KIND_PERM_FAULT);

        send(tok, terminator, true);
    }
}
