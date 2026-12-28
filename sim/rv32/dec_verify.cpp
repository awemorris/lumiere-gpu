// Amaterrace GPU
// Copyright (C) 2026 Awe Morris
// SPDX-License-Identifier: Zlib

// Independent 3-way verifier for atg_cpu_dec: compares atg_cpu_dec, the
// existing atg_cpu_core decoder, and an independent RV32IM + CP SYSTEM/FENCE
// decode table across all (opcode, funct3, funct7) triples and random words.

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>

#include "Vdec_verify_wrap.h"
#include "verilated.h"

namespace {

enum AluOp : uint8_t {
    A_ADD = 0, A_SUB = 1, A_SLL = 2, A_SLT = 3, A_SLTU = 4,
    A_XOR = 5, A_SRL = 6, A_SRA = 7, A_OR  = 8, A_AND  = 9,
    A_PASS_B = 10
};

struct RefDec {
    uint8_t  rs1 = 0, rs2 = 0, rd = 0;
    bool     use_rs1 = false, use_rs2 = false, use_rd = false;
    uint32_t imm = 0;
    uint8_t  alu_op = A_ADD;
    bool     alu_a_pc = false, alu_b_imm = false;
    bool     is_alu = false, is_load = false, is_store = false;
    bool     is_branch = false, is_jal = false, is_jalr = false;
    bool     is_muldiv = false, is_fence = false, is_mret = false;
    bool     is_wfi = false, is_csr = false, illegal = true;
    uint8_t  mem_size = 0;
    bool     mem_unsigned = false;
    uint8_t  br_op = 0, muldiv_op = 0;
    bool     is_div = false;
};

static inline uint32_t sext(uint32_t val, int bits) {
    uint32_t sign = 1u << (bits - 1);
    return (val ^ sign) - sign;
}

static RefDec ref_decode(uint32_t insn) {
    RefDec r;
    uint32_t opc = insn & 0x7Fu;
    uint32_t rd  = (insn >> 7) & 0x1Fu;
    uint32_t f3  = (insn >> 12) & 0x7u;
    uint32_t rs1 = (insn >> 15) & 0x1Fu;
    uint32_t rs2 = (insn >> 20) & 0x1Fu;
    uint32_t f7  = (insn >> 25) & 0x7Fu;

    r.rs1 = static_cast<uint8_t>(rs1);
    r.rs2 = static_cast<uint8_t>(rs2);
    r.rd  = static_cast<uint8_t>(rd);
    r.mem_size = static_cast<uint8_t>(f3 & 3u);
    r.mem_unsigned = (f3 & 4u) != 0;
    r.br_op = static_cast<uint8_t>(f3);
    r.muldiv_op = static_cast<uint8_t>(f3);

    uint32_t imm_i = sext(insn >> 20, 12);
    uint32_t imm_s = sext(((insn >> 25) << 5) | ((insn >> 7) & 0x1Fu), 12);
    uint32_t imm_b = sext((((insn >> 31) & 1u) << 12) |
                          (((insn >> 7)  & 1u) << 11) |
                          (((insn >> 25) & 0x3Fu) << 5) |
                          (((insn >> 8)  & 0xFu) << 1), 13);
    uint32_t imm_u = insn & 0xFFFFF000u;
    uint32_t imm_j = sext((((insn >> 31) & 1u) << 20) |
                          (((insn >> 12) & 0xFFu) << 12) |
                          (((insn >> 20) & 1u) << 11) |
                          (((insn >> 21) & 0x3FFu) << 1), 21);

    switch (opc) {
    case 0x37: // LUI
        r.illegal = false; r.is_alu = true; r.use_rd = (rd != 0);
        r.alu_op = A_PASS_B; r.alu_b_imm = true; r.imm = imm_u;
        break;
    case 0x17: // AUIPC
        r.illegal = false; r.is_alu = true; r.use_rd = (rd != 0);
        r.alu_op = A_ADD; r.alu_a_pc = true; r.alu_b_imm = true; r.imm = imm_u;
        break;
    case 0x6F: // JAL
        r.illegal = false; r.is_jal = true; r.use_rd = (rd != 0);
        r.imm = imm_j;
        break;
    case 0x67: // JALR
        if (f3 == 0) {
            r.illegal = false; r.is_jalr = true;
            r.use_rs1 = true; r.use_rd = (rd != 0); r.imm = imm_i;
        }
        break;
    case 0x63: // BRANCH
        if (f3 == 0 || f3 == 1 || f3 == 4 || f3 == 5 || f3 == 6 || f3 == 7) {
            r.illegal = false; r.is_branch = true;
            r.use_rs1 = true; r.use_rs2 = true; r.imm = imm_b;
        }
        break;
    case 0x03: // LOAD
        if (f3 == 0 || f3 == 1 || f3 == 2 || f3 == 4 || f3 == 5) {
            r.illegal = false; r.is_load = true;
            r.use_rs1 = true; r.use_rd = (rd != 0); r.imm = imm_i;
        }
        break;
    case 0x23: // STORE
        if (f3 == 0 || f3 == 1 || f3 == 2) {
            r.illegal = false; r.is_store = true;
            r.use_rs1 = true; r.use_rs2 = true; r.imm = imm_s;
        }
        break;
    case 0x13: // OP-IMM
        if ((f3 == 1 && f7 != 0x00) || (f3 == 5 && f7 != 0x00 && f7 != 0x20)) {
            break;
        }
        r.illegal = false; r.is_alu = true;
        r.use_rs1 = true; r.use_rd = (rd != 0);
        r.alu_b_imm = true; r.imm = imm_i;
        switch (f3) {
        case 0: r.alu_op = A_ADD; break;
        case 1: r.alu_op = A_SLL; break;
        case 2: r.alu_op = A_SLT; break;
        case 3: r.alu_op = A_SLTU; break;
        case 4: r.alu_op = A_XOR; break;
        case 5: r.alu_op = (f7 == 0x20) ? A_SRA : A_SRL; break;
        case 6: r.alu_op = A_OR; break;
        case 7: r.alu_op = A_AND; break;
        }
        break;
    case 0x33: // OP / RV32M
        if (f7 == 0x01) {
            r.illegal = false; r.is_muldiv = true;
            r.use_rs1 = true; r.use_rs2 = true; r.use_rd = (rd != 0);
            r.is_div = (f3 >= 4);
        } else if (f7 == 0x00 || (f7 == 0x20 && (f3 == 0 || f3 == 5))) {
            r.illegal = false; r.is_alu = true;
            r.use_rs1 = true; r.use_rs2 = true; r.use_rd = (rd != 0);
            switch (f3) {
            case 0: r.alu_op = (f7 == 0x20) ? A_SUB : A_ADD; break;
            case 1: r.alu_op = A_SLL; break;
            case 2: r.alu_op = A_SLT; break;
            case 3: r.alu_op = A_SLTU; break;
            case 4: r.alu_op = A_XOR; break;
            case 5: r.alu_op = (f7 == 0x20) ? A_SRA : A_SRL; break;
            case 6: r.alu_op = A_OR; break;
            case 7: r.alu_op = A_AND; break;
            }
        }
        break;
    case 0x0F: // FENCE / FENCE.I (no-op; rs1/rd/imm ignored)
        if (f3 == 0 || f3 == 1) {
            r.illegal = false; r.is_fence = true;
        }
        break;
    case 0x73: // SYSTEM: only exact MRET and WFI
        if (insn == 0x30200073u) {
            r.illegal = false; r.is_mret = true;
        } else if (insn == 0x10500073u) {
            r.illegal = false; r.is_wfi = true;
        }
        break;
    default:
        break;
    }
    return r;
}

struct Stats {
    uint64_t total = 0;
    uint64_t errors = 0;
    uint64_t c_alu = 0, c_load = 0, c_store = 0, c_branch = 0;
    uint64_t c_jal = 0, c_jalr = 0, c_mul = 0, c_div = 0;
    uint64_t c_fence = 0, c_mret = 0, c_wfi = 0, c_illegal = 0;
};

static void check_insn(Vdec_verify_wrap* top, uint32_t insn, Stats& st) {
    top->inst = insn;
    top->eval();

    RefDec ref = ref_decode(insn);
    st.total++;
    if (ref.is_alu) st.c_alu++;
    else if (ref.is_load) st.c_load++;
    else if (ref.is_store) st.c_store++;
    else if (ref.is_branch) st.c_branch++;
    else if (ref.is_jal) st.c_jal++;
    else if (ref.is_jalr) st.c_jalr++;
    else if (ref.is_muldiv && !ref.is_div) st.c_mul++;
    else if (ref.is_muldiv && ref.is_div) st.c_div++;
    else if (ref.is_fence) st.c_fence++;
    else if (ref.is_mret) st.c_mret++;
    else if (ref.is_wfi) st.c_wfi++;
    else st.c_illegal++;

    bool ok_ref =
        (top->d_rs1 == ref.rs1) &&
        (top->d_rs2 == ref.rs2) &&
        (top->d_rd  == ref.rd) &&
        ((top->d_use_rs1 != 0) == ref.use_rs1) &&
        ((top->d_use_rs2 != 0) == ref.use_rs2) &&
        ((top->d_use_rd  != 0) == ref.use_rd) &&
        ((top->d_is_alu    != 0) == ref.is_alu) &&
        ((top->d_is_load   != 0) == ref.is_load) &&
        ((top->d_is_store  != 0) == ref.is_store) &&
        ((top->d_is_branch != 0) == ref.is_branch) &&
        ((top->d_is_jal    != 0) == ref.is_jal) &&
        ((top->d_is_jalr   != 0) == ref.is_jalr) &&
        ((top->d_is_muldiv != 0) == ref.is_muldiv) &&
        ((top->d_is_fence  != 0) == ref.is_fence) &&
        ((top->d_is_mret   != 0) == ref.is_mret) &&
        ((top->d_is_wfi    != 0) == ref.is_wfi) &&
        (top->d_is_csr == 0) &&
        ((top->d_illegal   != 0) == ref.illegal) &&
        ((top->d_is_div    != 0) == ref.is_div) &&
        (top->d_mem_size == ref.mem_size) &&
        ((top->d_mem_unsigned != 0) == ref.mem_unsigned) &&
        (top->d_br_op == ref.br_op) &&
        (top->d_muldiv_op == ref.muldiv_op);

    if (!ref.illegal) {
        if (ref.is_alu) {
            ok_ref = ok_ref &&
                (top->d_alu_op == ref.alu_op) &&
                ((top->d_alu_a_pc != 0) == ref.alu_a_pc) &&
                ((top->d_alu_b_imm != 0) == ref.alu_b_imm);
        }
        if (ref.alu_b_imm || ref.is_load || ref.is_store ||
            ref.is_branch || ref.is_jal || ref.is_jalr) {
            ok_ref = ok_ref && (top->d_imm == ref.imm);
        }
    }

    // Compare against existing atg_cpu_core decoder
    bool core_use_rd = (top->c_has_rd != 0) && (ref.rd != 0);
    bool ok_core =
        ((top->d_illegal == 0) == (top->c_legal != 0)) &&
        ((top->d_is_alu    != 0) == (top->c_is_alu    != 0)) &&
        ((top->d_is_load   != 0) == (top->c_is_load   != 0)) &&
        ((top->d_is_store  != 0) == (top->c_is_store  != 0)) &&
        ((top->d_is_branch != 0) == (top->c_is_branch != 0)) &&
        ((top->d_is_jal    != 0) == (top->c_is_jal    != 0)) &&
        ((top->d_is_jalr   != 0) == (top->c_is_jalr   != 0)) &&
        ((top->d_is_muldiv != 0) == (top->c_is_muldiv != 0)) &&
        ((top->d_is_fence  != 0) == (top->c_is_fence  != 0)) &&
        ((top->d_is_mret   != 0) == (top->c_is_mret   != 0)) &&
        ((top->d_is_wfi    != 0) == (top->c_is_wfi    != 0)) &&
        ((top->d_use_rd    != 0) == core_use_rd);

    if (!ref.illegal) {
        ok_core = ok_core &&
            ((top->d_alu_a_pc  != 0) == (top->c_is_auipc  != 0)) &&
            ((top->d_alu_b_imm != 0) == (top->c_alu_b_imm != 0));
        if (ref.is_alu) {
            ok_core = ok_core && (top->d_alu_op == top->c_alu_op);
        }
        if (ref.alu_b_imm || ref.is_load || ref.is_store ||
            ref.is_branch || ref.is_jal || ref.is_jalr) {
            ok_core = ok_core && (top->d_imm == top->c_imm);
        }
    }

    if (!ok_ref || !ok_core) {
        if (st.errors < 20) {
            std::printf("FAIL insn=%08x ok_ref=%d ok_core=%d dec_ill=%d ref_ill=%d core_leg=%d "
                        "dec_imm=%08x ref_imm=%08x core_imm=%08x dec_op=%u ref_op=%u core_op=%u\n",
                        insn, ok_ref ? 1 : 0, ok_core ? 1 : 0,
                        top->d_illegal, ref.illegal ? 1 : 0, top->c_legal,
                        top->d_imm, ref.imm, top->c_imm,
                        top->d_alu_op, ref.alu_op, top->c_alu_op);
        }
        st.errors++;
    }
}

} // namespace

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    uint64_t rand_count = 1000000;
    uint64_t seed = 1;
    for (int i = 1; i < argc; ++i) {
        if (std::strncmp(argv[i], "--random=", 9) == 0)
            rand_count = std::strtoull(argv[i] + 9, nullptr, 10);
        else if (std::strncmp(argv[i], "--seed=", 7) == 0)
            seed = std::strtoull(argv[i] + 7, nullptr, 10);
    }

    Vdec_verify_wrap top;
    // Hold core in reset so d_skid_v == 0 (d_inst == i_rdata).
    top.clk = 0;
    top.rst_n = 0;
    top.inst = 0;
    top.eval();
    top.clk = 1;
    top.eval();
    top.clk = 0;
    top.eval();

    Stats st;

    // 1. Exhaustive sweep of all 128 * 8 * 128 = 131,072 (opcode, funct3, funct7)
    //    triples across 4 (rs1, rs2, rd) patterns (including rs2=2 for MRET and rs2=5 for WFI).
    const struct { uint32_t rs2, rs1, rd; } pats[4] = {
        {0, 0, 0},
        {2, 0, 0},   // hits exact MRET (f7=0x18, rs2=2, rs1=0, f3=0, rd=0, opc=0x73)
        {5, 0, 0},   // hits exact WFI  (f7=0x08, rs2=5, rs1=0, f3=0, rd=0, opc=0x73)
        {17, 11, 29} // non-zero registers for all opcodes
    };
    for (int p = 0; p < 4; ++p) {
        for (uint32_t opc = 0; opc < 128; ++opc) {
            for (uint32_t f3 = 0; f3 < 8; ++f3) {
                for (uint32_t f7 = 0; f7 < 128; ++f7) {
                    uint32_t insn = (f7 << 25) | (pats[p].rs2 << 20) |
                                    (pats[p].rs1 << 15) | (f3 << 12) |
                                    (pats[p].rd << 7) | opc;
                    check_insn(&top, insn, st);
                }
            }
        }
    }

    // 2. Single- and double-bit flips around MRET, WFI, ECALL, EBREAK, FENCE, FENCE.I.
    const uint32_t special[] = {
        0x30200073u, // MRET
        0x10500073u, // WFI
        0x00000073u, // ECALL
        0x00100073u, // EBREAK
        0x0000000Fu, // FENCE
        0x0000100Fu, // FENCE.I
        0x30001073u  // CSRRW mstatus
    };
    for (uint32_t base : special) {
        check_insn(&top, base, st);
        for (int b0 = 0; b0 < 32; ++b0) {
            check_insn(&top, base ^ (1u << b0), st);
            for (int b1 = b0 + 1; b1 < 32; ++b1) {
                check_insn(&top, base ^ (1u << b0) ^ (1u << b1), st);
            }
        }
    }

    // 3. Random 32-bit instructions.
    std::mt19937 rng(static_cast<uint32_t>(seed));
    for (uint64_t i = 0; i < rand_count; ++i) {
        check_insn(&top, rng(), st);
    }

    std::printf("info: total=%llu errors=%llu alu=%llu load=%llu store=%llu branch=%llu "
                "jal=%llu jalr=%llu mul=%llu div=%llu fence=%llu mret=%llu wfi=%llu illegal=%llu\n",
                (unsigned long long)st.total, (unsigned long long)st.errors,
                (unsigned long long)st.c_alu, (unsigned long long)st.c_load,
                (unsigned long long)st.c_store, (unsigned long long)st.c_branch,
                (unsigned long long)st.c_jal, (unsigned long long)st.c_jalr,
                (unsigned long long)st.c_mul, (unsigned long long)st.c_div,
                (unsigned long long)st.c_fence, (unsigned long long)st.c_mret,
                (unsigned long long)st.c_wfi, (unsigned long long)st.c_illegal);

    if (st.errors == 0 && st.c_mret > 0 && st.c_wfi > 0 && st.c_fence > 0 &&
        st.c_alu > 0 && st.c_load > 0 && st.c_store > 0 && st.c_branch > 0 &&
        st.c_jal > 0 && st.c_jalr > 0 && st.c_mul > 0 && st.c_div > 0 && st.c_illegal > 0) {
        std::printf("PASS dec_verify\n");
        return 0;
    }
    std::printf("FAIL dec_verify (errors=%llu)\n", (unsigned long long)st.errors);
    return 1;
}
