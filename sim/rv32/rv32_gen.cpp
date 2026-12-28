// Amaterrace GPU
// Copyright (C) 2026 Awe Morris
// SPDX-License-Identifier: Zlib

#include "rv32_gen.h"
#include "rv32_iss.h"

#include <random>

namespace rv32 {

namespace {

// Instruction encoders
static inline uint32_t enc_r(uint32_t f7, uint32_t rs2, uint32_t rs1, uint32_t f3, uint32_t rd, uint32_t opc) {
    return ((f7 & 0x7Fu) << 25) | ((rs2 & 0x1Fu) << 20) | ((rs1 & 0x1Fu) << 15) |
           ((f3 & 0x7u) << 12) | ((rd & 0x1Fu) << 7) | (opc & 0x7Fu);
}
static inline uint32_t enc_i(int32_t imm, uint32_t rs1, uint32_t f3, uint32_t rd, uint32_t opc) {
    return ((static_cast<uint32_t>(imm) & 0xFFFu) << 20) | ((rs1 & 0x1Fu) << 15) |
           ((f3 & 0x7u) << 12) | ((rd & 0x1Fu) << 7) | (opc & 0x7Fu);
}
static inline uint32_t enc_s(int32_t imm, uint32_t rs2, uint32_t rs1, uint32_t f3, uint32_t opc) {
    uint32_t u = static_cast<uint32_t>(imm) & 0xFFFu;
    return ((u >> 5) << 25) | ((rs2 & 0x1Fu) << 20) | ((rs1 & 0x1Fu) << 15) |
           ((f3 & 0x7u) << 12) | ((u & 0x1Fu) << 7) | (opc & 0x7Fu);
}
static inline uint32_t enc_b(int32_t imm, uint32_t rs2, uint32_t rs1, uint32_t f3) {
    uint32_t u = static_cast<uint32_t>(imm);
    return (((u >> 12) & 1u) << 31) | (((u >> 5) & 0x3Fu) << 25) |
           ((rs2 & 0x1Fu) << 20) | ((rs1 & 0x1Fu) << 15) | ((f3 & 0x7u) << 12) |
           (((u >> 1) & 0xFu) << 8) | (((u >> 11) & 1u) << 7) | 0x63u;
}
static inline uint32_t enc_u(uint32_t imm, uint32_t rd, uint32_t opc) {
    return (imm & 0xFFFFF000u) | ((rd & 0x1Fu) << 7) | (opc & 0x7Fu);
}
static inline uint32_t enc_j(int32_t imm, uint32_t rd) {
    uint32_t u = static_cast<uint32_t>(imm);
    return (((u >> 20) & 1u) << 31) | (((u >> 1) & 0x3FFu) << 21) |
           (((u >> 11) & 1u) << 20) | (((u >> 12) & 0xFFu) << 12) |
           ((rd & 0x1Fu) << 7) | 0x6Fu;
}

static inline uint32_t LUI(uint32_t rd, uint32_t imm)   { return enc_u(imm, rd, 0x37); }
static inline uint32_t AUIPC(uint32_t rd, uint32_t imm) { return enc_u(imm, rd, 0x17); }
static inline uint32_t JAL(uint32_t rd, int32_t off)    { return enc_j(off, rd); }
static inline uint32_t JALR(uint32_t rd, uint32_t rs1, int32_t off) { return enc_i(off, rs1, 0, rd, 0x67); }
static inline uint32_t ADDI(uint32_t rd, uint32_t rs1, int32_t imm) { return enc_i(imm, rs1, 0, rd, 0x13); }
static inline uint32_t ORI(uint32_t rd, uint32_t rs1, int32_t imm)  { return enc_i(imm, rs1, 6, rd, 0x13); }
static inline uint32_t ANDI(uint32_t rd, uint32_t rs1, int32_t imm) { return enc_i(imm, rs1, 7, rd, 0x13); }
static inline uint32_t ADD(uint32_t rd, uint32_t rs1, uint32_t rs2) { return enc_r(0x00, rs2, rs1, 0, rd, 0x33); }
static inline uint32_t XOR(uint32_t rd, uint32_t rs1, uint32_t rs2) { return enc_r(0x00, rs2, rs1, 4, rd, 0x33); }
static inline uint32_t LW(uint32_t rd, uint32_t rs1, int32_t off)   { return enc_i(off, rs1, 2, rd, 0x03); }
static inline uint32_t SW(uint32_t rs2, uint32_t rs1, int32_t off)  { return enc_s(off, rs2, rs1, 2, 0x23); }
static inline uint32_t NOP() { return ADDI(0, 0, 0); }

// Fixed register map:
//   x1..x22: random working registers
//   x23:     DMA toggle / scratch
//   x24:     DMEM CPU scratch base (0x0002_0000; CPU uses offsets 0..2044)
//   x25:     Window base (0xF000_0000)
//   x26:     IRQ handler scratch
//   x27:     IRQ handler counter
//   x28:     Unmapped address base
//   x29:     Link / jump scratch
//   x30:     DMEM DMA buffer base (0x0002_8000; disjoint from CPU scratch)
//   x31:     Temp scratch
static constexpr uint32_t R_DMEM  = 24;
static constexpr uint32_t R_WIN   = 25;
static constexpr uint32_t R_ISCR  = 26;
static constexpr uint32_t R_ICNT  = 27;
static constexpr uint32_t R_UNMAP = 28;
static constexpr uint32_t R_LINK  = 29;
static constexpr uint32_t R_DMA   = 30;
static constexpr uint32_t R_TMP   = 31;

struct Emitter {
    std::vector<uint32_t> code;
    std::mt19937 rng;

    explicit Emitter(uint32_t seed) : code(IMEM_WORDS, NOP()), rng(seed) {}
    uint32_t pc = 0;

    void put(uint32_t addr, uint32_t insn) { code[(addr >> 2) & (IMEM_WORDS - 1u)] = insn; }
    void emit(uint32_t insn) {
        put(pc, insn);
        pc += 4u;
    }
    void emit_li(uint32_t rd, uint32_t val) {
        uint32_t hi = (val + 0x800u) & 0xFFFFF000u;
        int32_t lo = static_cast<int32_t>(val - hi);
        if (hi == 0u) {
            emit(ADDI(rd, 0, lo));
        } else {
            emit(LUI(rd, hi));
            if (lo != 0) emit(ADDI(rd, rd, lo));
        }
    }

    uint32_t rand_work_reg() { return 1u + (rng() % 22u); }
    uint32_t rand_src_reg()  { return (rng() % 16u == 0u) ? 0u : rand_work_reg(); }

    uint32_t rand_alu_insn(uint32_t rd, uint32_t rs1_force, bool force_rs1) {
        uint32_t kind = rng() % 4u;
        uint32_t rs1 = force_rs1 ? rs1_force : rand_src_reg();
        uint32_t rs2 = rand_src_reg();
        if (kind == 0 && !force_rs1) {
            return (rng() & 1u) ? LUI(rd, rng() & 0xFFFFF000u) : AUIPC(rd, rng() & 0xFFFFF000u);
        } else if (kind == 1 || kind == 2) {
            uint32_t f3 = rng() & 7u;
            if (f3 == 1u) {
                return enc_i(static_cast<int32_t>(rng() & 31u), rs1, 1u, rd, 0x13u);
            } else if (f3 == 5u) {
                uint32_t f7 = (rng() & 1u) ? 0x20u : 0x00u;
                return enc_r(f7, rng() & 31u, rs1, 5u, rd, 0x13u);
            } else {
                int32_t imm = static_cast<int32_t>(rng() & 0xFFFu) - 2048;
                return enc_i(imm, rs1, f3, rd, 0x13u);
            }
        } else {
            uint32_t f3 = rng() & 7u;
            uint32_t f7 = ((f3 == 0u || f3 == 5u) && (rng() & 1u)) ? 0x20u : 0x00u;
            if (force_rs1 && (rng() & 1u)) {
                return enc_r(f7, rs1_force, rand_src_reg(), f3, rd, 0x33u);
            }
            return enc_r(f7, rs2, rs1, f3, rd, 0x33u);
        }
    }

    void emit_header_and_boot() {
        // 0x00: jump to main at 0x80
        put(0x00u, JAL(0, 0x80));
        // 0x10: IRQ handler (increments x27, clears fence_pend W1C, returns via mret)
        uint32_t hpc = 0x10u;
        auto hemit = [&](uint32_t insn) { put(hpc, insn); hpc += 4u; };
        hemit(ADDI(R_ICNT, R_ICNT, 1));
        hemit(LW(R_ISCR, R_WIN, 0x30)); // read IRQ
        hemit(ADDI(R_ISCR, 0, 2));
        hemit(SW(R_ISCR, R_WIN, 0x30)); // W1C fence_pend
        hemit(NOP());
        hemit(NOP());
        hemit(NOP());
        hemit(INSN_MRET);

        pc = 0x80u;
        emit_li(R_DMEM, DMEM_BASE);
        emit_li(R_WIN,  WIN_BASE);
        emit_li(R_DMA,  DMEM_BASE + 0x8000u);
        emit_li(R_UNMAP, 0x00030000u);
        emit(ADDI(R_ICNT, 0, 0));
        emit(ADDI(23, 0, 0));
        // Enable IRQ bit 1 (fence_ev) in window IRQ_EN (0xF000_0034)
        emit(ADDI(R_TMP, 0, 2));
        emit(SW(R_TMP, R_WIN, 0x34));

        // Seed working registers with diverse corner values
        const uint32_t seeds[22] = {
            0x00000000u, 0x00000001u, 0xFFFFFFFFu, 0x7FFFFFFFu,
            0x80000000u, 0x0000007Fu, 0x00000080u, 0x00007FFFu,
            0x00008000u, 0xFFFF8001u, 0x12345678u, 0xDEADBEEFu,
            0x00000002u, 0xFFFFFFFEu, 0x55555555u, 0xAAAAAAAAu,
            0x00010000u, 0xFFFEFFFFu, 0x0000001Fu, 0x00000007u,
            0x80000001u, 0x7FFFFFFEu
        };
        for (uint32_t r = 1; r <= 22; ++r) {
            emit_li(r, seeds[r - 1] ^ (rng() & 0x00000F0Fu));
        }
    }

    void emit_random_snippet(bool allow_sys_and_dma) {
        int pick = allow_sys_and_dma ? static_cast<int>(rng() % 13u)
                                     : static_cast<int>(rng() % 9u);
        switch (pick) {
        case 0: { // ALU + immediate RAW use (distance 1 & 2)
            uint32_t rd = rand_work_reg();
            emit(rand_alu_insn(rd, 0, false));
            emit(rand_alu_insn(rand_work_reg(), rd, true));
            emit(rand_alu_insn(rand_work_reg(), rd, true));
            break;
        }
        case 1: { // Load-to-use distance 1 and distance 2 (all 5 load opcodes)
            static const uint32_t ld_f3[5] = {0, 1, 2, 4, 5};
            uint32_t f3 = ld_f3[rng() % 5u];
            uint32_t off = (rng() % 256u) * 4u;
            if (f3 == 0 || f3 == 4) off += (rng() & 3u);
            else if (f3 == 1 || f3 == 5) off += ((rng() & 1u) * 2u);
            uint32_t rd = rand_work_reg();
            emit(enc_i(static_cast<int32_t>(off), R_DMEM, f3, rd, 0x03u));
            if (rng() & 1u) {
                // Distance 1 load-use
                emit(rand_alu_insn(rand_work_reg(), rd, true));
            } else {
                // Distance 2 load-use
                uint32_t indep = rand_work_reg();
                if (indep == rd) indep = (rd % 22u) + 1u;
                emit(rand_alu_insn(indep, 0, false));
                emit(rand_alu_insn(rand_work_reg(), rd, true));
            }
            break;
        }
        case 2: { // Store immediately followed by load at exact same address (byte/half/word)
            uint32_t sz = rng() % 3u;
            uint32_t base_off = (rng() % 256u) * 4u;
            uint32_t val_r = rand_work_reg();
            // Occasionally force high-bit-1 byte/half to exercise sign vs zero extension
            if (rng() & 1u) {
                emit(ORI(val_r, val_r, -1920)); // 0xFFFFF880: sets bit 7 and bit 15
            }
            if (sz == 0u) {
                uint32_t off = base_off + (rng() & 3u);
                emit(enc_s(static_cast<int32_t>(off), val_r, R_DMEM, 0u, 0x23u)); // SB
                uint32_t lf3 = (rng() & 1u) ? 0u : 4u; // LB or LBU
                uint32_t dst = rand_work_reg();
                emit(enc_i(static_cast<int32_t>(off), R_DMEM, lf3, dst, 0x03u));
                emit(rand_alu_insn(rand_work_reg(), dst, true));
            } else if (sz == 1u) {
                uint32_t off = base_off + ((rng() & 1u) * 2u);
                emit(enc_s(static_cast<int32_t>(off), val_r, R_DMEM, 1u, 0x23u)); // SH
                uint32_t lf3 = (rng() & 1u) ? 1u : 5u; // LH or LHU
                uint32_t dst = rand_work_reg();
                emit(enc_i(static_cast<int32_t>(off), R_DMEM, lf3, dst, 0x03u));
                emit(rand_alu_insn(rand_work_reg(), dst, true));
            } else {
                emit(enc_s(static_cast<int32_t>(base_off), val_r, R_DMEM, 2u, 0x23u)); // SW
                static const uint32_t lf3s[5] = {0, 1, 2, 4, 5};
                uint32_t lf3 = lf3s[rng() % 5u];
                uint32_t dst = rand_work_reg();
                emit(enc_i(static_cast<int32_t>(base_off), R_DMEM, lf3, dst, 0x03u));
                emit(rand_alu_insn(rand_work_reg(), dst, true));
            }
            break;
        }
        case 3: { // All 6 branches with both taken and not-taken + immediate post-branch op
            static const uint32_t br_f3[6] = {0, 1, 4, 5, 6, 7};
            uint32_t f3 = br_f3[rng() % 6u];
            uint32_t r1 = rand_work_reg();
            uint32_t r2 = rand_work_reg();
            // Sometimes make r1 == r2 so BEQ/BGE/BGEU take and BNE/BLT/BLTU don't
            if ((rng() % 3u) == 0u) r2 = r1;
            emit(enc_b(8, r2, r1, f3));
            emit(ADDI(R_TMP, r1, 13)); // executed only if not-taken; squashed if taken!
            emit(XOR(rand_work_reg(), R_TMP, r2));
            break;
        }
        case 4: { // JAL and JALR with immediate link-register use
            if (rng() & 1u) {
                uint32_t lr = (rng() % 4u == 0u) ? 0u : R_LINK;
                emit(JAL(lr, 8));
                emit(ADDI(R_TMP, R_TMP, 77)); // must be squashed
                emit(ADD(rand_work_reg(), lr, rand_work_reg()));
            } else {
                uint32_t lr = (rng() % 4u == 0u) ? 0u : R_LINK;
                int32_t bit0 = (rng() & 1u) ? 1 : 0; // test JALR LSB clearing!
                emit(AUIPC(R_TMP, 0));
                emit(JALR(lr, R_TMP, 12 + bit0));
                emit(ADDI(R_TMP, R_TMP, 99)); // must be squashed
                emit(XOR(rand_work_reg(), lr, rand_work_reg()));
            }
            break;
        }
        case 5: { // MUL / MULH / MULHSU / MULHU + immediate use
            uint32_t f3 = rng() & 3u;
            uint32_t rd = rand_work_reg();
            uint32_t r1 = rand_src_reg();
            uint32_t r2 = rand_src_reg();
            emit(enc_r(0x01u, r2, r1, f3, rd, 0x33u));
            emit(rand_alu_insn(rand_work_reg(), rd, true));
            break;
        }
        case 6: { // DIV / DIVU / REM / REMU (normal, /0, INT_MIN/-1) + immediate use
            uint32_t f3 = 4u + (rng() & 3u);
            uint32_t rd = rand_work_reg();
            uint32_t r1 = rand_src_reg();
            uint32_t r2 = rand_src_reg();
            uint32_t corner = rng() % 6u;
            if (corner == 0u) {
                r2 = 0u; // divide by zero
            } else if (corner == 1u) {
                emit(LUI(R_TMP, 0x80000000u));
                emit(ADDI(R_LINK, 0, -1));
                r1 = R_TMP;
                r2 = R_LINK;
            }
            emit(enc_r(0x01u, r2, r1, f3, rd, 0x33u));
            emit(rand_alu_insn(rand_work_reg(), rd, true));
            break;
        }
        case 7: { // Unmapped address load & store (outside DMEM and Window)
            static const uint32_t unmap_bases[4] = {0x00030000u, 0x00000000u, 0x80000000u, 0xF0000100u};
            uint32_t base = unmap_bases[rng() & 3u];
            emit_li(R_UNMAP, base);
            uint32_t off = (rng() & 0x3Fu) * 4u;
            uint32_t dst = rand_work_reg();
            if (rng() & 1u) {
                emit(LW(dst, R_UNMAP, static_cast<int32_t>(off)));
                emit(rand_alu_insn(rand_work_reg(), dst, true));
            } else {
                emit(SW(rand_src_reg(), R_UNMAP, static_cast<int32_t>(off)));
            }
            break;
        }
        case 8: { // x0 write followed immediately by x0 read + FENCE / FENCE.I
            emit(rand_alu_insn(0u, 0u, false));
            emit(ADD(rand_work_reg(), 0u, rand_work_reg()));
            if (rng() & 1u) {
                // FENCE with non-zero pred/succ/rs1/rd (silently passed by core)
                emit(enc_i(static_cast<int32_t>(rng() & 0xFFFu), rng() & 31u, 0u, rng() & 31u, 0x0Fu));
            } else {
                // FENCE.I with non-zero rs1/rd/imm
                emit(enc_i(static_cast<int32_t>(rng() & 0xFFFu), rng() & 31u, 1u, rng() & 31u, 0x0Fu));
            }
            break;
        }
        case 9: { // Window reads & writes (STATE_IDX, STATE_DATA, CYCLE, UOP_FREE, FENCE_LAST, RESULT)
            uint32_t idx = rng() & 0x3FFu;
            emit(ADDI(R_TMP, 0, static_cast<int32_t>(idx)));
            emit(SW(R_TMP, R_WIN, 0x1C));          // STATE_IDX
            emit(LW(rand_work_reg(), R_WIN, 0x1C));// read STATE_IDX back
            emit(LW(rand_work_reg(), R_WIN, 0x20));// read STATE_DATA
            emit(LW(rand_work_reg(), R_WIN, 0x28));// read CYCLE
            emit(LW(rand_work_reg(), R_WIN, 0x18));// read UOP_FREE
            emit(LW(rand_work_reg(), R_WIN, 0x24));// read FENCE_LAST
            // Also sub-word read from window (LB/LHU)
            emit(enc_i(0x25, R_WIN, 4u, rand_work_reg(), 0x03u)); // LBU FENCE_LAST+1
            emit(enc_i(0x26, R_WIN, 1u, rand_work_reg(), 0x03u)); // LH  FENCE_LAST+2
            emit(SW(R_TMP, R_WIN, 0x2C));          // RESULT pulse
            break;
        }
        case 10: { // UOP FIFO burst (20 pushes -> guarantees UOP_FIFO full stall when fw_ready stalls)
            uint32_t base_v = rng() & 0x7FFu;
            emit(ADDI(R_TMP, 0, static_cast<int32_t>(base_v)));
            for (int k = 0; k < 19; ++k) {
                emit(ADDI(R_TMP, R_TMP, 1));
                emit(SW(R_TMP, R_WIN, 0x10)); // W_UOP
            }
            emit(ADDI(R_TMP, R_TMP, 1));
            emit(SW(R_TMP, R_WIN, 0x14));     // W_UOP_LAST
            break;
        }
        case 11:
            emit_dma_overlap_snippet();
            break;
        case 12: { // WFI (woken by periodic random fence_ev interrupt)
            emit(INSN_WFI);
            emit(ADD(rand_work_reg(), R_ICNT, rand_work_reg()));
            break;
        }
        }
    }

    // Separate clean DMA overlap snippet with exact patched branch offset
    void emit_dma_overlap_snippet() {
        // Check DMA_STATUS[0]; if busy, read a DMEM word in CPU scratch and return;
        // else launch a 3-line DMA (read or write) and run CPU work concurrently.
        emit(LW(R_TMP, R_WIN, 0x4C));       // DMA_STATUS
        emit(ANDI(R_TMP, R_TMP, 1));
        uint32_t br_pc = pc;
        emit(NOP());                        // placeholder for BNE R_TMP, x0, skip

        // Write DMEM[0x8000..0x805C] only if we're about to do a DMEM->AMB write,
        // or read DMEM[0x8000] after previous read finished (we know DMA is idle here!).
        emit(LW(rand_work_reg(), R_DMA, 0));
        emit(LW(rand_work_reg(), R_DMA, 32));
        emit(SW(rand_work_reg(), R_DMA, 64));

        uint32_t amb_addr = 0x00400000u + ((rng() % 32u) * 32u);
        emit_li(R_TMP, amb_addr);
        emit(SW(R_TMP, R_WIN, 0x40));       // DMA_AMB
        emit_li(R_TMP, 0x00008000u);
        emit(SW(R_TMP, R_WIN, 0x44));       // DMA_MEM (DMEM offset 0x8000)

        // Toggle direction via x23: bit 16 = 0 (AMB->DMEM read), bit 16 = 1 (DMEM->AMB write), 3 lines.
        uint32_t is_wr = (rng() & 1u);
        emit_li(R_TMP, (is_wr ? 0x00010003u : 0x00000003u));
        emit(SW(R_TMP, R_WIN, 0x48));       // DMA_GO

        uint32_t skip_pc = pc;
        put(br_pc, enc_b(static_cast<int32_t>(skip_pc - br_pc), 0, R_TMP, 1u));

        // Immediately execute 6 concurrent CPU ops (DMEM scratch + ALU) while DMA is in flight!
        for (int k = 0; k < 3; ++k) {
            uint32_t off = (rng() % 128u) * 4u;
            uint32_t r = rand_work_reg();
            emit(SW(r, R_DMEM, static_cast<int32_t>(off)));
            emit(LW(rand_work_reg(), R_DMEM, static_cast<int32_t>(off)));
        }
    }
};

} // namespace

GeneratedProgram generate_stress_program(uint32_t seed, int num_snippets) {
    Emitter em(seed);
    em.emit_header_and_boot();

    uint32_t loop_start = em.pc;
    for (int i = 0; i < num_snippets && em.pc < (IMEM_BYTES - 256u); ++i) {
        int pick = static_cast<int>(em.rng() % 13u);
        if (pick == 11) {
            em.emit_dma_overlap_snippet();
        } else {
            // Re-seed pick cleanly without hitting the stubbed case 11 in emit_random_snippet
            // Call dedicated dispatch:
            if (i % 65 == 0) {
                em.emit_dma_overlap_snippet();
            } else if (i % 79 == 0) {
                em.emit(INSN_WFI);
                em.emit(ADD(em.rand_work_reg(), R_ICNT, em.rand_work_reg()));
            } else {
                // Use cases 0..10 (exclude 11)
                int sub = static_cast<int>(em.rng() % 11u);
                if (sub == 9 && (em.rng() & 1u)) {
                    // Window read/write
                    uint32_t idx = em.rng() & 0x3FFu;
                    em.emit(ADDI(R_TMP, 0, static_cast<int32_t>(idx)));
                    em.emit(SW(R_TMP, R_WIN, 0x1C));
                    em.emit(LW(em.rand_work_reg(), R_WIN, 0x1C));
                    em.emit(LW(em.rand_work_reg(), R_WIN, 0x20));
                    em.emit(LW(em.rand_work_reg(), R_WIN, 0x28));
                    em.emit(LW(em.rand_work_reg(), R_WIN, 0x18));
                    em.emit(LW(em.rand_work_reg(), R_WIN, 0x24));
                    em.emit(enc_i(0x25, R_WIN, 4u, em.rand_work_reg(), 0x03u));
                    em.emit(enc_i(0x26, R_WIN, 1u, em.rand_work_reg(), 0x03u));
                    em.emit(SW(R_TMP, R_WIN, 0x2C));
                } else if (sub == 10) {
                    uint32_t base_v = em.rng() & 0x7FFu;
                    em.emit(ADDI(R_TMP, 0, static_cast<int32_t>(base_v)));
                    for (int k = 0; k < 19; ++k) {
                        em.emit(ADDI(R_TMP, R_TMP, 1));
                        em.emit(SW(R_TMP, R_WIN, 0x10));
                    }
                    em.emit(ADDI(R_TMP, R_TMP, 1));
                    em.emit(SW(R_TMP, R_WIN, 0x14));
                } else {
                    em.emit_random_snippet(false);
                }
            }
        }
    }
    // Loop back to loop_start for long runs
    int32_t back = static_cast<int32_t>(loop_start) - static_cast<int32_t>(em.pc);
    em.emit(JAL(0, back));

    GeneratedProgram gp;
    gp.imem = std::move(em.code);
    gp.dmem.resize(DMEM_BYTES / 4u, 0);
    std::mt19937 drng(seed ^ 0x5A5A1234u);
    for (size_t i = 0; i < gp.dmem.size(); ++i) gp.dmem[i] = drng();
    gp.expects_fault = false;
    return gp;
}

GeneratedProgram generate_fault_program(FaultKind kind, uint32_t seed) {
    Emitter em(seed);
    em.emit_header_and_boot();

    // Random valid prefix of 20..50 snippets (no WFI/DMA so fault happens quickly)
    int prefix = 20 + static_cast<int>(em.rng() % 30u);
    for (int i = 0; i < prefix && em.pc < (IMEM_BYTES - 512u); ++i) {
        em.emit_random_snippet(false);
    }

    uint32_t fpc = em.pc;
    uint8_t fcause = CAUSE_ILLEGAL;

    switch (kind) {
    case FK_MIS_LH:
        fpc = em.pc;
        em.emit(enc_i(1, R_DMEM, (em.rng() & 1u) ? 1u : 5u, 1u, 0x03u)); // LH/LHU at 0x20001
        fcause = CAUSE_MIS_LOAD;
        break;
    case FK_MIS_LW: {
        int32_t off = 1 + static_cast<int32_t>(em.rng() % 3u); // 1, 2, or 3
        fpc = em.pc;
        em.emit(enc_i(off, R_DMEM, 2u, 1u, 0x03u)); // LW misaligned
        fcause = CAUSE_MIS_LOAD;
        break;
    }
    case FK_MIS_SH:
        fpc = em.pc;
        em.emit(enc_s(3, 1u, R_DMEM, 1u, 0x23u)); // SH at 0x20003
        fcause = CAUSE_MIS_STORE;
        break;
    case FK_MIS_SW: {
        int32_t off = 1 + static_cast<int32_t>(em.rng() % 3u);
        fpc = em.pc;
        em.emit(enc_s(off, 1u, R_DMEM, 2u, 0x23u)); // SW misaligned
        fcause = CAUSE_MIS_STORE;
        break;
    }
    case FK_MIS_JAL:
        fpc = em.pc;
        em.emit(JAL(1u, 6)); // target pc + 6 (bit 1 == 1)
        fcause = CAUSE_MIS_JUMP;
        break;
    case FK_MIS_JALR:
        em.emit(AUIPC(R_TMP, 0));
        fpc = em.pc;
        em.emit(JALR(1u, R_TMP, 10)); // target misaligned by 2
        fcause = CAUSE_MIS_JUMP;
        break;
    case FK_MIS_BRANCH:
        fpc = em.pc;
        em.emit(enc_b(6, 0u, 0u, 0u)); // BEQ x0, x0, +6 (always taken, misaligned!)
        fcause = CAUSE_MIS_JUMP;
        break;
    case FK_PC_OUT: {
        static const uint32_t bad_pcs[3] = {0x00020000u, 0x00040000u, 0x80000000u};
        uint32_t target = bad_pcs[em.rng() % 3u];
        em.emit_li(R_TMP, target);
        em.emit(JALR(0u, R_TMP, 0));
        fpc = target;
        fcause = CAUSE_PC_OUT;
        break;
    }
    case FK_ILL_ZERO:     fpc = em.pc; em.emit(0x00000000u); fcause = CAUSE_ILLEGAL; break;
    case FK_ILL_ECALL:    fpc = em.pc; em.emit(0x00000073u); fcause = CAUSE_ILLEGAL; break;
    case FK_ILL_EBREAK:   fpc = em.pc; em.emit(0x00100073u); fcause = CAUSE_ILLEGAL; break;
    case FK_ILL_CSRRW:    fpc = em.pc; em.emit(0x30001073u); fcause = CAUSE_ILLEGAL; break;
    case FK_ILL_OP_F7:    fpc = em.pc; em.emit(0x400010B3u); fcause = CAUSE_ILLEGAL; break; // SLL f7=0x20
    case FK_ILL_IMM_SH:   fpc = em.pc; em.emit(0x40109093u); fcause = CAUSE_ILLEGAL; break; // SLLI f7=0x20
    case FK_ILL_LD_F3:    fpc = em.pc; em.emit(0x00003083u); fcause = CAUSE_ILLEGAL; break; // LD f3=3
    case FK_ILL_ST_F3:    fpc = em.pc; em.emit(0x00003023u); fcause = CAUSE_ILLEGAL; break; // SD f3=3
    case FK_ILL_BR_F3:    fpc = em.pc; em.emit(0x00002463u); fcause = CAUSE_ILLEGAL; break; // BR f3=2
    case FK_ILL_JALR_F3:  fpc = em.pc; em.emit(0x00001067u); fcause = CAUSE_ILLEGAL; break; // JALR f3=1
    case FK_ILL_FENCE_F3: fpc = em.pc; em.emit(0x0000200Fu); fcause = CAUSE_ILLEGAL; break; // FENCE f3=2
    case FK_ILL_MRET_RS1: fpc = em.pc; em.emit(0x30208073u); fcause = CAUSE_ILLEGAL; break; // MRET rs1=1
    case FK_ILL_WFI_RD:   fpc = em.pc; em.emit(0x105000F3u); fcause = CAUSE_ILLEGAL; break; // WFI rd=1
    case FK_ILL_CUSTOM:   fpc = em.pc; em.emit(0x0000000Bu); fcause = CAUSE_ILLEGAL; break; // custom-0
    default: break;
    }

    // Poison instructions after fault that must NEVER execute or access window/DMEM
    em.emit(SW(R_TMP, R_WIN, 0x2C));
    em.emit(ADDI(1u, 1u, 1));
    em.emit(JAL(0u, 0));

    GeneratedProgram gp;
    gp.imem = std::move(em.code);
    gp.dmem.resize(DMEM_BYTES / 4u, 0);
    std::mt19937 drng(seed ^ 0xA5A54321u);
    for (size_t i = 0; i < gp.dmem.size(); ++i) gp.dmem[i] = drng();
    gp.expects_fault = true;
    gp.expected_fault_pc = fpc;
    gp.expected_fault_cause = fcause;
    return gp;
}

const char* fault_kind_name(FaultKind kind) {
    switch (kind) {
    case FK_MIS_LH:       return "misaligned_lh";
    case FK_MIS_LW:       return "misaligned_lw";
    case FK_MIS_SH:       return "misaligned_sh";
    case FK_MIS_SW:       return "misaligned_sw";
    case FK_MIS_JAL:      return "misaligned_jal";
    case FK_MIS_JALR:     return "misaligned_jalr";
    case FK_MIS_BRANCH:   return "misaligned_branch";
    case FK_PC_OUT:       return "pc_out_of_range";
    case FK_ILL_ZERO:     return "illegal_zero";
    case FK_ILL_ECALL:    return "illegal_ecall";
    case FK_ILL_EBREAK:   return "illegal_ebreak";
    case FK_ILL_CSRRW:    return "illegal_csrrw";
    case FK_ILL_OP_F7:    return "illegal_op_f7";
    case FK_ILL_IMM_SH:   return "illegal_imm_sh";
    case FK_ILL_LD_F3:    return "illegal_ld_f3";
    case FK_ILL_ST_F3:    return "illegal_st_f3";
    case FK_ILL_BR_F3:    return "illegal_br_f3";
    case FK_ILL_JALR_F3:  return "illegal_jalr_f3";
    case FK_ILL_FENCE_F3: return "illegal_fence_f3";
    case FK_ILL_MRET_RS1: return "illegal_mret_rs1";
    case FK_ILL_WFI_RD:   return "illegal_wfi_rd";
    case FK_ILL_CUSTOM:   return "illegal_custom";
    default:              return "unknown";
    }
}

} // namespace rv32
