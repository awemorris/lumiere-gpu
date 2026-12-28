// Amaterrace GPU
// Copyright (C) 2026 Awe Morris
// SPDX-License-Identifier: Zlib

#include "rv32_iss.h"

#include <cstdio>
#include <sstream>

namespace rv32 {

namespace {

static inline uint32_t sext(uint32_t val, int bits) {
    uint32_t sign = 1u << (bits - 1);
    return (val ^ sign) - sign;
}

static inline bool in_dmem(uint32_t addr) {
    return (addr & 0xFFFF0000u) == DMEM_BASE;
}

static inline bool in_win(uint32_t addr) {
    return (addr & WIN_MASK) == WIN_BASE;
}

static inline void decode_regs_used(uint32_t inst, bool& use_rs1, bool& use_rs2,
                                    uint8_t& rs1, uint8_t& rs2, bool& writes_x0) {
    uint32_t opc = inst & 0x7Fu;
    uint32_t rd  = (inst >> 7) & 0x1Fu;
    rs1 = static_cast<uint8_t>((inst >> 15) & 0x1Fu);
    rs2 = static_cast<uint8_t>((inst >> 20) & 0x1Fu);
    use_rs1 = (opc == 0x67 || opc == 0x63 || opc == 0x03 || opc == 0x23 ||
               opc == 0x13 || opc == 0x33);
    use_rs2 = (opc == 0x63 || opc == 0x23 || opc == 0x33);
    bool has_rd = (opc == 0x37 || opc == 0x17 || opc == 0x6F || opc == 0x67 ||
                   opc == 0x03 || opc == 0x13 || opc == 0x33);
    writes_x0 = has_rd && (rd == 0);
}

static std::string hex32(uint32_t v) {
    char buf[16];
    std::snprintf(buf, sizeof(buf), "0x%08x", v);
    return std::string(buf);
}

} // namespace

Rv32Iss::Rv32Iss()
    : imem_(IMEM_WORDS, 0), dmem_(DMEM_BYTES, 0) {}

void Rv32Iss::reset(uint32_t reset_pc) {
    pc_ = reset_pc;
    for (int i = 0; i < 32; ++i) x_[i] = 0;
    mepc_ = 0;
    in_irq_ = false;
    faulted_ = false;
    mcause_ = 0;
}

void Rv32Iss::load_imem(const std::vector<uint32_t>& words) {
    imem_.assign(IMEM_WORDS, 0);
    size_t n = words.size() < IMEM_WORDS ? words.size() : IMEM_WORDS;
    for (size_t i = 0; i < n; ++i) imem_[i] = words[i];
}

void Rv32Iss::load_dmem(const std::vector<uint32_t>& words) {
    dmem_.assign(DMEM_BYTES, 0);
    size_t max_w = DMEM_BYTES / 4u;
    size_t n = words.size() < max_w ? words.size() : max_w;
    for (size_t i = 0; i < n; ++i) {
        uint32_t w = words[i];
        dmem_[i * 4 + 0] = static_cast<uint8_t>(w & 0xFFu);
        dmem_[i * 4 + 1] = static_cast<uint8_t>((w >> 8) & 0xFFu);
        dmem_[i * 4 + 2] = static_cast<uint8_t>((w >> 16) & 0xFFu);
        dmem_[i * 4 + 3] = static_cast<uint8_t>((w >> 24) & 0xFFu);
    }
}

void Rv32Iss::dma_write_dmem_word(uint32_t byte_off, uint32_t word) {
    uint32_t off = byte_off & (DMEM_BYTES - 4u);
    dmem_[off + 0] = static_cast<uint8_t>(word & 0xFFu);
    dmem_[off + 1] = static_cast<uint8_t>((word >> 8) & 0xFFu);
    dmem_[off + 2] = static_cast<uint8_t>((word >> 16) & 0xFFu);
    dmem_[off + 3] = static_cast<uint8_t>((word >> 24) & 0xFFu);
}

uint32_t Rv32Iss::read_dmem_word(uint32_t byte_off) const {
    uint32_t off = byte_off & (DMEM_BYTES - 4u);
    return static_cast<uint32_t>(dmem_[off + 0]) |
           (static_cast<uint32_t>(dmem_[off + 1]) << 8) |
           (static_cast<uint32_t>(dmem_[off + 2]) << 16) |
           (static_cast<uint32_t>(dmem_[off + 3]) << 24);
}

bool Rv32Iss::take_irq(uint32_t* saved_mepc, bool* was_wfi) {
    if (in_irq_ || faulted_) return false;
    bool pc_in_range = ((pc_ >> 17) == 0u);
    uint32_t insn = pc_in_range ? fetch_word(pc_) : 0u;
    bool is_wfi = pc_in_range && (insn == INSN_WFI);
    uint32_t pc4 = ((pc_ & 0xFFFFFFFCu) + 4u) | (pc_ & 3u);
    mepc_ = is_wfi ? pc4 : pc_;
    in_irq_ = true;
    mcause_ = CAUSE_IRQ;
    pc_ = IRQ_VECTOR;
    if (saved_mepc) *saved_mepc = mepc_;
    if (was_wfi) *was_wfi = is_wfi;
    return true;
}

StepResult Rv32Iss::step(uint32_t win_rdata, bool* used_win_bus) {
    StepResult r;
    if (used_win_bus) *used_win_bus = false;

    if ((pc_ >> 17) != 0u) {
        r.fault = true;
        r.fault_cause = CAUSE_PC_OUT;
        faulted_ = true;
        mcause_ = CAUSE_PC_OUT;
        r.next_pc = pc_;
        return r;
    }

    uint32_t insn = fetch_word(pc_);
    uint32_t opc  = insn & 0x7Fu;
    uint8_t  rd   = static_cast<uint8_t>((insn >> 7) & 0x1Fu);
    uint32_t f3   = (insn >> 12) & 0x7u;
    uint8_t  rs1  = static_cast<uint8_t>((insn >> 15) & 0x1Fu);
    uint8_t  rs2  = static_cast<uint8_t>((insn >> 20) & 0x1Fu);
    uint32_t f7   = (insn >> 25) & 0x7Fu;

    uint32_t v1 = x_[rs1];
    uint32_t v2 = x_[rs2];
    uint32_t pc4 = ((pc_ & 0xFFFFFFFCu) + 4u) | (pc_ & 3u);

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

    auto do_fault = [&](uint8_t cause) -> StepResult {
        r.fault = true;
        r.fault_cause = cause;
        r.rd_we = false;
        r.mem_valid = false;
        faulted_ = true;
        mcause_ = cause;
        r.next_pc = pc_;
        return r;
    };

    auto commit_rd = [&](uint32_t val) {
        if (rd != 0) {
            r.rd_we = true;
            r.rd = rd;
            r.rd_val = val;
            x_[rd] = val;
        }
    };

    uint32_t next_pc = pc4;

    switch (opc) {
    case 0x37: // LUI
        commit_rd(imm_u);
        break;
    case 0x17: // AUIPC
        commit_rd(pc_ + imm_u);
        break;
    case 0x6F: { // JAL
        uint32_t tgt = pc_ + imm_j;
        if ((tgt & 3u) != 0u) return do_fault(CAUSE_MIS_JUMP);
        commit_rd(pc4);
        next_pc = tgt;
        break;
    }
    case 0x67: { // JALR
        if (f3 != 0u) return do_fault(CAUSE_ILLEGAL);
        uint32_t tgt = (v1 + imm_i) & ~1u;
        if ((tgt & 3u) != 0u) return do_fault(CAUSE_MIS_JUMP);
        commit_rd(pc4);
        next_pc = tgt;
        break;
    }
    case 0x63: { // BRANCH
        bool take = false;
        switch (f3) {
        case 0: take = (v1 == v2); break;
        case 1: take = (v1 != v2); break;
        case 4: take = (static_cast<int32_t>(v1) <  static_cast<int32_t>(v2)); break;
        case 5: take = (static_cast<int32_t>(v1) >= static_cast<int32_t>(v2)); break;
        case 6: take = (v1 <  v2); break;
        case 7: take = (v1 >= v2); break;
        default: return do_fault(CAUSE_ILLEGAL);
        }
        r.branch_taken = take;
        if (take) {
            uint32_t tgt = pc_ + imm_b;
            if ((tgt & 3u) != 0u) return do_fault(CAUSE_MIS_JUMP);
            next_pc = tgt;
        }
        break;
    }
    case 0x03: { // LOAD
        if (f3 != 0 && f3 != 1 && f3 != 2 && f3 != 4 && f3 != 5)
            return do_fault(CAUSE_ILLEGAL);
        uint32_t ea = v1 + imm_i;
        uint8_t sz = static_cast<uint8_t>(f3 & 3u);
        if ((sz == 1 && (ea & 1u)) || (sz == 2 && (ea & 3u)))
            return do_fault(CAUSE_MIS_LOAD);

        r.mem_valid = true;
        r.mem_write = false;
        r.mem_addr  = ea;
        r.mem_size  = sz;

        uint32_t word = 0;
        if (in_dmem(ea)) {
            word = read_dmem_word(ea & 0xFFFCu);
        } else if (in_win(ea)) {
            r.mem_is_win = true;
            if (used_win_bus) *used_win_bus = true;
            word = win_rdata;
        } else {
            r.mem_unmap = true;
            if (unmapped_fault_) return do_fault(CAUSE_UNMAPPED_LOAD);
            word = 0;
        }

        uint32_t shifted = word >> ((ea & 3u) * 8u);
        uint32_t val = shifted;
        switch (f3) {
        case 0: val = sext(shifted & 0xFFu, 8); break;
        case 1: val = sext(shifted & 0xFFFFu, 16); break;
        case 4: val = shifted & 0xFFu; break;
        case 5: val = shifted & 0xFFFFu; break;
        default: val = shifted; break;
        }
        commit_rd(val);
        break;
    }
    case 0x23: { // STORE
        if (f3 != 0 && f3 != 1 && f3 != 2)
            return do_fault(CAUSE_ILLEGAL);
        uint32_t ea = v1 + imm_s;
        uint8_t sz = static_cast<uint8_t>(f3 & 3u);
        if ((sz == 1 && (ea & 1u)) || (sz == 2 && (ea & 3u)))
            return do_fault(CAUSE_MIS_STORE);

        uint8_t be = 0;
        uint32_t wdata = 0;
        if (sz == 0) {
            be = static_cast<uint8_t>(1u << (ea & 3u));
            uint32_t b = v2 & 0xFFu;
            wdata = b | (b << 8) | (b << 16) | (b << 24);
        } else if (sz == 1) {
            be = (ea & 2u) ? 0xCu : 0x3u;
            uint32_t h = v2 & 0xFFFFu;
            wdata = h | (h << 16);
        } else {
            be = 0xFu;
            wdata = v2;
        }

        r.mem_valid = true;
        r.mem_write = true;
        r.mem_addr  = ea;
        r.mem_wdata = wdata;
        r.mem_be    = be;
        r.mem_size  = sz;

        if (in_dmem(ea)) {
            uint32_t off = ea & 0xFFFCu;
            if (be & 1u) dmem_[off + 0] = static_cast<uint8_t>(wdata & 0xFFu);
            if (be & 2u) dmem_[off + 1] = static_cast<uint8_t>((wdata >> 8) & 0xFFu);
            if (be & 4u) dmem_[off + 2] = static_cast<uint8_t>((wdata >> 16) & 0xFFu);
            if (be & 8u) dmem_[off + 3] = static_cast<uint8_t>((wdata >> 24) & 0xFFu);
        } else if (in_win(ea)) {
            r.mem_is_win = true;
            if (used_win_bus) *used_win_bus = true;
        } else {
            r.mem_unmap = true;
            if (unmapped_fault_) return do_fault(CAUSE_UNMAPPED_STORE);
        }
        break;
    }
    case 0x13: { // OP-IMM
        if ((f3 == 1 && f7 != 0x00) || (f3 == 5 && f7 != 0x00 && f7 != 0x20))
            return do_fault(CAUSE_ILLEGAL);
        uint32_t sh = imm_i & 0x1Fu;
        uint32_t y = 0;
        switch (f3) {
        case 0: y = v1 + imm_i; break;
        case 1: y = v1 << sh; break;
        case 2: y = (static_cast<int32_t>(v1) < static_cast<int32_t>(imm_i)) ? 1u : 0u; break;
        case 3: y = (v1 < imm_i) ? 1u : 0u; break;
        case 4: y = v1 ^ imm_i; break;
        case 5:
            if (f7 == 0x20)
                y = static_cast<uint32_t>(static_cast<int32_t>(v1) >> sh);
            else
                y = v1 >> sh;
            break;
        case 6: y = v1 | imm_i; break;
        case 7: y = v1 & imm_i; break;
        }
        commit_rd(y);
        break;
    }
    case 0x33: { // OP / RV32M
        if (f7 == 0x01) {
            uint32_t y = 0;
            int64_t sa = static_cast<int64_t>(static_cast<int32_t>(v1));
            int64_t sb = static_cast<int64_t>(static_cast<int32_t>(v2));
            uint64_t ua = static_cast<uint64_t>(v1);
            uint64_t ub = static_cast<uint64_t>(v2);
            switch (f3) {
            case 0: y = static_cast<uint32_t>(ua * ub); break;
            case 1: y = static_cast<uint32_t>((static_cast<uint64_t>(sa * sb)) >> 32); break;
            case 2: y = static_cast<uint32_t>((static_cast<uint64_t>(sa * static_cast<int64_t>(ub))) >> 32); break;
            case 3: y = static_cast<uint32_t>((ua * ub) >> 32); break;
            case 4: // DIV
                if (v2 == 0u) y = 0xFFFFFFFFu;
                else if (v1 == 0x80000000u && v2 == 0xFFFFFFFFu) y = 0x80000000u;
                else y = static_cast<uint32_t>(static_cast<int32_t>(v1) / static_cast<int32_t>(v2));
                break;
            case 5: // DIVU
                y = (v2 == 0u) ? 0xFFFFFFFFu : (v1 / v2);
                break;
            case 6: // REM
                if (v2 == 0u) y = v1;
                else if (v1 == 0x80000000u && v2 == 0xFFFFFFFFu) y = 0u;
                else y = static_cast<uint32_t>(static_cast<int32_t>(v1) % static_cast<int32_t>(v2));
                break;
            case 7: // REMU
                y = (v2 == 0u) ? v1 : (v1 % v2);
                break;
            }
            commit_rd(y);
        } else if (f7 == 0x00 || (f7 == 0x20 && (f3 == 0 || f3 == 5))) {
            uint32_t sh = v2 & 0x1Fu;
            uint32_t y = 0;
            switch (f3) {
            case 0: y = (f7 == 0x20) ? (v1 - v2) : (v1 + v2); break;
            case 1: y = v1 << sh; break;
            case 2: y = (static_cast<int32_t>(v1) < static_cast<int32_t>(v2)) ? 1u : 0u; break;
            case 3: y = (v1 < v2) ? 1u : 0u; break;
            case 4: y = v1 ^ v2; break;
            case 5:
                if (f7 == 0x20)
                    y = static_cast<uint32_t>(static_cast<int32_t>(v1) >> sh);
                else
                    y = v1 >> sh;
                break;
            case 6: y = v1 | v2; break;
            case 7: y = v1 & v2; break;
            }
            commit_rd(y);
        } else {
            return do_fault(CAUSE_ILLEGAL);
        }
        break;
    }
    case 0x0F: // FENCE / FENCE.I
        if (f3 != 0u && f3 != 1u) return do_fault(CAUSE_ILLEGAL);
        break;
    case 0x73: // SYSTEM
        if (insn == INSN_MRET) {
            if ((mepc_ & 3u) != 0u) return do_fault(CAUSE_MIS_JUMP);
            in_irq_ = false;
            next_pc = mepc_;
        } else if (insn == INSN_WFI) {
            // Normal completion (inside IRQ handler where irq is high).
        } else {
            return do_fault(CAUSE_ILLEGAL);
        }
        break;
    default:
        return do_fault(CAUSE_ILLEGAL);
    }

    pc_ = next_pc;
    r.next_pc = next_pc;
    return r;
}

void CovCounters::print_table() const {
    std::printf("COVERAGE_TABLE_BEGIN\n");
    std::printf("  alu_lui               = %llu\n", (unsigned long long)alu_lui);
    std::printf("  alu_auipc             = %llu\n", (unsigned long long)alu_auipc);
    std::printf("  alu_imm               = %llu\n", (unsigned long long)alu_imm);
    std::printf("  alu_op                = %llu\n", (unsigned long long)alu_op);
    std::printf("  ld_lb                 = %llu\n", (unsigned long long)ld_lb);
    std::printf("  ld_lh                 = %llu\n", (unsigned long long)ld_lh);
    std::printf("  ld_lw                 = %llu\n", (unsigned long long)ld_lw);
    std::printf("  ld_lbu                = %llu\n", (unsigned long long)ld_lbu);
    std::printf("  ld_lhu                = %llu\n", (unsigned long long)ld_lhu);
    std::printf("  st_sb                 = %llu\n", (unsigned long long)st_sb);
    std::printf("  st_sh                 = %llu\n", (unsigned long long)st_sh);
    std::printf("  st_sw                 = %llu\n", (unsigned long long)st_sw);
    std::printf("  br_taken              = %llu\n", (unsigned long long)br_taken);
    std::printf("  br_not_taken          = %llu\n", (unsigned long long)br_not_taken);
    std::printf("  br_beq                = %llu\n", (unsigned long long)br_beq);
    std::printf("  br_bne                = %llu\n", (unsigned long long)br_bne);
    std::printf("  br_blt                = %llu\n", (unsigned long long)br_blt);
    std::printf("  br_bge                = %llu\n", (unsigned long long)br_bge);
    std::printf("  br_bltu               = %llu\n", (unsigned long long)br_bltu);
    std::printf("  br_bgeu               = %llu\n", (unsigned long long)br_bgeu);
    std::printf("  jal                   = %llu\n", (unsigned long long)jal);
    std::printf("  jalr                  = %llu\n", (unsigned long long)jalr);
    std::printf("  mul                   = %llu\n", (unsigned long long)mul);
    std::printf("  mulh                  = %llu\n", (unsigned long long)mulh);
    std::printf("  mulhsu                = %llu\n", (unsigned long long)mulhsu);
    std::printf("  mulhu                 = %llu\n", (unsigned long long)mulhu);
    std::printf("  div                   = %llu\n", (unsigned long long)div_op);
    std::printf("  divu                  = %llu\n", (unsigned long long)divu);
    std::printf("  rem                   = %llu\n", (unsigned long long)rem);
    std::printf("  remu                  = %llu\n", (unsigned long long)remu);
    std::printf("  div_by_zero           = %llu\n", (unsigned long long)div_by_zero);
    std::printf("  div_overflow          = %llu\n", (unsigned long long)div_overflow);
    std::printf("  fence                 = %llu\n", (unsigned long long)fence);
    std::printf("  fence_i               = %llu\n", (unsigned long long)fence_i);
    std::printf("  mret                  = %llu\n", (unsigned long long)mret);
    std::printf("  wfi_irq               = %llu\n", (unsigned long long)wfi_irq);
    std::printf("  alu_use_d1            = %llu\n", (unsigned long long)alu_use_d1);
    std::printf("  load_use_d1           = %llu\n", (unsigned long long)load_use_d1);
    std::printf("  load_use_d2           = %llu\n", (unsigned long long)load_use_d2);
    std::printf("  post_br_taken         = %llu\n", (unsigned long long)post_br_taken);
    std::printf("  post_br_not_taken     = %llu\n", (unsigned long long)post_br_not_taken);
    std::printf("  post_jal              = %llu\n", (unsigned long long)post_jal);
    std::printf("  post_jalr             = %llu\n", (unsigned long long)post_jalr);
    std::printf("  st_ld_same_byte       = %llu\n", (unsigned long long)st_ld_same_byte);
    std::printf("  st_ld_same_half       = %llu\n", (unsigned long long)st_ld_same_half);
    std::printf("  st_ld_same_word       = %llu\n", (unsigned long long)st_ld_same_word);
    std::printf("  post_mul_use          = %llu\n", (unsigned long long)post_mul_use);
    std::printf("  post_div_use          = %llu\n", (unsigned long long)post_div_use);
    std::printf("  x0_write_read         = %llu\n", (unsigned long long)x0_write_read);
    std::printf("  unmapped_load         = %llu\n", (unsigned long long)unmapped_load);
    std::printf("  unmapped_store        = %llu\n", (unsigned long long)unmapped_store);
    std::printf("  fault_mis_load        = %llu\n", (unsigned long long)fault_mis_load);
    std::printf("  fault_mis_store       = %llu\n", (unsigned long long)fault_mis_store);
    std::printf("  fault_mis_jump        = %llu\n", (unsigned long long)fault_mis_jump);
    std::printf("  fault_pc_out          = %llu\n", (unsigned long long)fault_pc_out);
    std::printf("  fault_illegal         = %llu\n", (unsigned long long)fault_illegal);
    std::printf("  win_read              = %llu\n", (unsigned long long)win_read);
    std::printf("  win_write             = %llu\n", (unsigned long long)win_write);
    std::printf("  uop_push              = %llu\n", (unsigned long long)uop_push);
    std::printf("  uop_full_stall        = %llu\n", (unsigned long long)uop_full_stall);
    std::printf("  dma_overlap_read      = %llu\n", (unsigned long long)dma_overlap_read);
    std::printf("  dma_overlap_write     = %llu\n", (unsigned long long)dma_overlap_write);
    std::printf("  stop_resume           = %llu\n", (unsigned long long)stop_resume);
    std::printf("  irq_normal            = %llu\n", (unsigned long long)irq_normal);
    std::printf("  irq_nested_suppressed = %llu\n", (unsigned long long)irq_nested_suppressed);
    std::printf("COVERAGE_TABLE_END\n");
}

int CovCounters::count_zeros(std::vector<std::string>* zero_names) const {
    struct Entry { const char* name; uint64_t val; };
    const Entry tab[] = {
        {"alu_lui", alu_lui}, {"alu_auipc", alu_auipc}, {"alu_imm", alu_imm}, {"alu_op", alu_op},
        {"ld_lb", ld_lb}, {"ld_lh", ld_lh}, {"ld_lw", ld_lw}, {"ld_lbu", ld_lbu}, {"ld_lhu", ld_lhu},
        {"st_sb", st_sb}, {"st_sh", st_sh}, {"st_sw", st_sw},
        {"br_taken", br_taken}, {"br_not_taken", br_not_taken},
        {"br_beq", br_beq}, {"br_bne", br_bne}, {"br_blt", br_blt},
        {"br_bge", br_bge}, {"br_bltu", br_bltu}, {"br_bgeu", br_bgeu},
        {"jal", jal}, {"jalr", jalr},
        {"mul", mul}, {"mulh", mulh}, {"mulhsu", mulhsu}, {"mulhu", mulhu},
        {"div", div_op}, {"divu", divu}, {"rem", rem}, {"remu", remu},
        {"div_by_zero", div_by_zero}, {"div_overflow", div_overflow},
        {"fence", fence}, {"fence_i", fence_i}, {"mret", mret}, {"wfi_irq", wfi_irq},
        {"alu_use_d1", alu_use_d1}, {"load_use_d1", load_use_d1}, {"load_use_d2", load_use_d2},
        {"post_br_taken", post_br_taken}, {"post_br_not_taken", post_br_not_taken},
        {"post_jal", post_jal}, {"post_jalr", post_jalr},
        {"st_ld_same_byte", st_ld_same_byte}, {"st_ld_same_half", st_ld_same_half},
        {"st_ld_same_word", st_ld_same_word},
        {"post_mul_use", post_mul_use}, {"post_div_use", post_div_use},
        {"x0_write_read", x0_write_read},
        {"unmapped_load", unmapped_load}, {"unmapped_store", unmapped_store},
        {"fault_mis_load", fault_mis_load}, {"fault_mis_store", fault_mis_store},
        {"fault_mis_jump", fault_mis_jump}, {"fault_pc_out", fault_pc_out},
        {"fault_illegal", fault_illegal},
        {"win_read", win_read}, {"win_write", win_write},
        {"uop_push", uop_push}, {"uop_full_stall", uop_full_stall},
        {"dma_overlap_read", dma_overlap_read}, {"dma_overlap_write", dma_overlap_write},
        {"stop_resume", stop_resume}, {"irq_normal", irq_normal},
        {"irq_nested_suppressed", irq_nested_suppressed}
    };
    int z = 0;
    for (const auto& e : tab) {
        if (e.val == 0) {
            z++;
            if (zero_names) zero_names->push_back(e.name);
        }
    }
    return z;
}

LockstepChecker::LockstepChecker(Rv32Iss& iss, CovCounters& cov)
    : iss_(iss), cov_(cov) {}

void LockstepChecker::reset_tracking() {
    win_q_.clear();
    uop_exp_q_.clear();
    uop_got_q_.clear();
    prev1_ = PrevInfo{};
    prev2_ = PrevInfo{};
}

void LockstepChecker::observe_win_bus(const WinBusOp& op) {
    win_q_.push_back(op);
}

bool LockstepChecker::match_uop_queues(std::string* err) {
    while (!uop_exp_q_.empty() && !uop_got_q_.empty()) {
        UopEntry exp = uop_exp_q_.front();
        UopEntry got = uop_got_q_.front();
        uop_exp_q_.pop_front();
        uop_got_q_.pop_front();
        if (exp.data != got.data || exp.last != got.last) {
            if (err) {
                std::ostringstream oss;
                oss << "UOP mismatch: got data=" << hex32(got.data) << " last=" << got.last
                    << " want data=" << hex32(exp.data) << " last=" << exp.last;
                *err = oss.str();
            }
            return false;
        }
    }
    return true;
}

bool LockstepChecker::observe_uop_drain(uint32_t data, bool last, std::string* err) {
    uop_got_q_.push_back(UopEntry{data, last});
    return match_uop_queues(err);
}

void LockstepChecker::update_coverage(uint32_t inst, const StepResult& sr, bool was_irq_wfi) {
    if (was_irq_wfi) {
        cov_.wfi_irq++;
        prev2_ = prev1_;
        prev1_ = PrevInfo{};
        return;
    }
    if (sr.fault) {
        switch (sr.fault_cause) {
        case CAUSE_MIS_LOAD:       cov_.fault_mis_load++; break;
        case CAUSE_UNMAPPED_LOAD:  cov_.unmapped_load++; break;
        case CAUSE_MIS_STORE:      cov_.fault_mis_store++; break;
        case CAUSE_UNMAPPED_STORE: cov_.unmapped_store++; break;
        case CAUSE_MIS_JUMP:       cov_.fault_mis_jump++; break;
        case CAUSE_PC_OUT:         cov_.fault_pc_out++; break;
        case CAUSE_ILLEGAL:        cov_.fault_illegal++; break;
        default: break;
        }
        prev2_ = prev1_;
        prev1_ = PrevInfo{};
        return;
    }

    uint32_t opc = inst & 0x7Fu;
    uint32_t f3  = (inst >> 12) & 0x7u;
    uint32_t f7  = (inst >> 25) & 0x7Fu;
    uint8_t  rs1 = 0, rs2 = 0;
    bool use_rs1 = false, use_rs2 = false, writes_x0 = false;
    decode_regs_used(inst, use_rs1, use_rs2, rs1, rs2, writes_x0);

    // Hazard pair checks against previous 1 and 2 retired instructions
    auto uses_reg = [&](uint8_t r) {
        return r != 0 && ((use_rs1 && rs1 == r) || (use_rs2 && rs2 == r));
    };
    if (prev1_.valid) {
        if (prev1_.is_alu && uses_reg(prev1_.rd)) cov_.alu_use_d1++;
        if (prev1_.is_load && uses_reg(prev1_.rd)) cov_.load_use_d1++;
        if (prev1_.is_mul && uses_reg(prev1_.rd)) cov_.post_mul_use++;
        if (prev1_.is_div && uses_reg(prev1_.rd)) cov_.post_div_use++;
        if (prev1_.is_branch) {
            if (prev1_.br_taken) cov_.post_br_taken++;
            else cov_.post_br_not_taken++;
        }
        if (prev1_.is_jal) cov_.post_jal++;
        if (prev1_.is_jalr) cov_.post_jalr++;
        if (prev1_.wrote_x0 && ((use_rs1 && rs1 == 0) || (use_rs2 && rs2 == 0)))
            cov_.x0_write_read++;
        if (prev1_.is_store && sr.mem_valid && !sr.mem_write && !sr.mem_is_win && !sr.mem_unmap) {
            if ((prev1_.mem_addr & 0xFFFFFFFCu) == (sr.mem_addr & 0xFFFFFFFCu)) {
                if (prev1_.mem_size == 0 && prev1_.mem_addr == sr.mem_addr) cov_.st_ld_same_byte++;
                else if (prev1_.mem_size == 1 && (prev1_.mem_addr & ~1u) == (sr.mem_addr & ~1u)) cov_.st_ld_same_half++;
                else if (prev1_.mem_size == 2) cov_.st_ld_same_word++;
            }
        }
    }
    if (prev2_.valid) {
        if (prev2_.is_load && uses_reg(prev2_.rd)) cov_.load_use_d2++;
    }

    PrevInfo cur;
    cur.valid = true;
    cur.wrote_x0 = writes_x0;
    cur.rd = sr.rd_we ? sr.rd : 0;

    switch (opc) {
    case 0x37: cov_.alu_lui++; cur.is_alu = true; break;
    case 0x17: cov_.alu_auipc++; cur.is_alu = true; break;
    case 0x13: cov_.alu_imm++; cur.is_alu = true; break;
    case 0x33:
        if (f7 == 0x01) {
            uint32_t v1 = iss_.reg(rs1); // note: if rd==rs1, value already overwritten; use opcode check below
            (void)v1;
            switch (f3) {
            case 0: cov_.mul++;    cur.is_mul = true; break;
            case 1: cov_.mulh++;   cur.is_mul = true; break;
            case 2: cov_.mulhsu++; cur.is_mul = true; break;
            case 3: cov_.mulhu++;  cur.is_mul = true; break;
            case 4: cov_.div_op++; cur.is_div = true; break;
            case 5: cov_.divu++;   cur.is_div = true; break;
            case 6: cov_.rem++;    cur.is_div = true; break;
            case 7: cov_.remu++;   cur.is_div = true; break;
            }
        } else {
            cov_.alu_op++;
            cur.is_alu = true;
        }
        break;
    case 0x03:
        cur.is_load = true;
        switch (f3) {
        case 0: cov_.ld_lb++; break;
        case 1: cov_.ld_lh++; break;
        case 2: cov_.ld_lw++; break;
        case 4: cov_.ld_lbu++; break;
        case 5: cov_.ld_lhu++; break;
        }
        if (sr.mem_is_win) cov_.win_read++;
        else if (sr.mem_unmap) cov_.unmapped_load++;
        break;
    case 0x23:
        cur.is_store = true;
        cur.mem_addr = sr.mem_addr;
        cur.mem_size = sr.mem_size;
        switch (f3) {
        case 0: cov_.st_sb++; break;
        case 1: cov_.st_sh++; break;
        case 2: cov_.st_sw++; break;
        }
        if (sr.mem_is_win) {
            cov_.win_write++;
            uint32_t widx = (sr.mem_addr >> 2) & 0x3Fu;
            if (widx == 0x04u || widx == 0x05u) cov_.uop_push++;
        } else if (sr.mem_unmap) {
            cov_.unmapped_store++;
        }
        break;
    case 0x63:
        cur.is_branch = true;
        cur.br_taken = sr.branch_taken;
        if (sr.branch_taken) cov_.br_taken++;
        else cov_.br_not_taken++;
        switch (f3) {
        case 0: cov_.br_beq++; break;
        case 1: cov_.br_bne++; break;
        case 4: cov_.br_blt++; break;
        case 5: cov_.br_bge++; break;
        case 6: cov_.br_bltu++; break;
        case 7: cov_.br_bgeu++; break;
        }
        break;
    case 0x6F: cov_.jal++; cur.is_jal = true; break;
    case 0x67: cov_.jalr++; cur.is_jalr = true; break;
    case 0x0F:
        if (f3 == 0) cov_.fence++;
        else cov_.fence_i++;
        break;
    case 0x73:
        if (inst == INSN_MRET) cov_.mret++;
        break;
    default:
        break;
    }

    prev2_ = prev1_;
    prev1_ = cur;
}

bool LockstepChecker::check_event(const RetireEvent& ev, std::string* err) {
    if (!ev.valid) return true;

    if (ev.is_irq_entry) {
        if (ev.pc != iss_.pc()) {
            if (err) {
                std::ostringstream oss;
                oss << "IRQ entry PC mismatch at cyc=" << ev.cycle
                    << ": got " << hex32(ev.pc) << " want " << hex32(iss_.pc());
                *err = oss.str();
            }
            return false;
        }
        bool was_wfi = false;
        if (!iss_.take_irq(nullptr, &was_wfi)) {
            if (err) {
                std::ostringstream oss;
                oss << "illegal nested/faulted IRQ entry at cyc=" << ev.cycle
                    << " pc=" << hex32(ev.pc);
                *err = oss.str();
            }
            return false;
        }
        irq_entries_++;
        if (was_wfi) {
            retired_++;
            update_coverage(INSN_WFI, StepResult{}, true);
        } else {
            cov_.irq_normal++;
            prev2_ = prev1_;
            prev1_ = PrevInfo{};
        }
        return true;
    }

    // Check PC match before executing instruction.
    uint32_t expected_pc = iss_.pc();
    if (ev.pc != expected_pc) {
        if (err) {
            std::ostringstream oss;
            oss << "PC mismatch at retired #" << retired_ << " cyc=" << ev.cycle
                << ": got " << hex32(ev.pc) << " want " << hex32(expected_pc)
                << " dut_inst=" << hex32(ev.inst);
            *err = oss.str();
        }
        return false;
    }

    // Check instruction word match when PC is in IMEM range.
    uint32_t expected_inst = iss_.fetch_word(expected_pc);
    if (((expected_pc >> 17) == 0u) && (ev.inst != expected_inst)) {
        if (err) {
            std::ostringstream oss;
            oss << "INST mismatch at pc=" << hex32(ev.pc) << " cyc=" << ev.cycle
                << ": got " << hex32(ev.inst) << " want " << hex32(expected_inst);
            *err = oss.str();
        }
        return false;
    }

    // Pre-capture DIV corner cases (divisor == 0 or INT_MIN / -1) before rd overwrite.
    if ((expected_pc >> 17) == 0u) {
        uint32_t opc = expected_inst & 0x7Fu;
        uint32_t f3  = (expected_inst >> 12) & 0x7u;
        uint32_t f7  = (expected_inst >> 25) & 0x7Fu;
        if (opc == 0x33u && f7 == 0x01u && f3 >= 4u) {
            uint8_t rs1 = static_cast<uint8_t>((expected_inst >> 15) & 0x1Fu);
            uint8_t rs2 = static_cast<uint8_t>((expected_inst >> 20) & 0x1Fu);
            uint32_t a = iss_.reg(rs1);
            uint32_t b = iss_.reg(rs2);
            if (b == 0u) cov_.div_by_zero++;
            if ((f3 == 4u || f3 == 6u) && a == 0x80000000u && b == 0xFFFFFFFFu)
                cov_.div_overflow++;
        }
    }

    // Peek window bus queue if this looks like a window load (value passed into ISS).
    uint32_t win_rdata = win_q_.empty() ? ev.mem_rdata : win_q_.front().rdata;
    bool used_win_bus = false;
    StepResult sr = iss_.step(win_rdata, &used_win_bus);

    if (sr.fault != ev.fault) {
        if (err) {
            std::ostringstream oss;
            oss << "FAULT mismatch at pc=" << hex32(ev.pc) << " inst=" << hex32(ev.inst)
                << " cyc=" << ev.cycle << ": dut_fault=" << ev.fault
                << " (cause=" << (int)ev.fault_cause << ") want_fault=" << sr.fault
                << " (cause=" << (int)sr.fault_cause << ")";
            *err = oss.str();
        }
        return false;
    }

    if (sr.fault) {
        if (ev.fault_cause != sr.fault_cause) {
            if (err) {
                std::ostringstream oss;
                oss << "FAULT_CAUSE mismatch at pc=" << hex32(ev.pc)
                    << ": got " << (int)ev.fault_cause << " want " << (int)sr.fault_cause;
                *err = oss.str();
            }
            return false;
        }
        faults_++;
        update_coverage(expected_inst, sr, false);
        return true;
    }

    // Compare rd write enable, index, and value.
    if (ev.rd_we != sr.rd_we || (sr.rd_we && (ev.rd != sr.rd || ev.rd_val != sr.rd_val))) {
        if (err) {
            std::ostringstream oss;
            oss << "RD mismatch at pc=" << hex32(ev.pc) << " inst=" << hex32(ev.inst)
                << " cyc=" << ev.cycle
                << ": got we=" << ev.rd_we << " x" << (int)ev.rd << "=" << hex32(ev.rd_val)
                << " want we=" << sr.rd_we << " x" << (int)sr.rd << "=" << hex32(sr.rd_val);
            *err = oss.str();
        }
        return false;
    }

    // Compare memory operation (address, write/read, size, store data & byte enable).
    if (ev.mem_valid != sr.mem_valid ||
        (sr.mem_valid && (ev.mem_write != sr.mem_write ||
                          ev.mem_addr  != sr.mem_addr  ||
                          ev.mem_size  != sr.mem_size  ||
                          (sr.mem_write && (ev.mem_be != sr.mem_be ||
                                            ev.mem_wdata != sr.mem_wdata))))) {
        if (err) {
            std::ostringstream oss;
            oss << "MEM mismatch at pc=" << hex32(ev.pc) << " inst=" << hex32(ev.inst)
                << " cyc=" << ev.cycle
                << ": got v=" << ev.mem_valid << " wr=" << ev.mem_write
                << " addr=" << hex32(ev.mem_addr) << " sz=" << (int)ev.mem_size
                << " be=" << (int)ev.mem_be << " wd=" << hex32(ev.mem_wdata)
                << " want v=" << sr.mem_valid << " wr=" << sr.mem_write
                << " addr=" << hex32(sr.mem_addr) << " sz=" << (int)sr.mem_size
                << " be=" << (int)sr.mem_be << " wd=" << hex32(sr.mem_wdata);
            *err = oss.str();
        }
        return false;
    }

    // Verify chronological window bus read/write order.
    if (used_win_bus) {
        if (win_q_.empty()) {
            if (err) {
                std::ostringstream oss;
                oss << "missing window bus transaction at pc=" << hex32(ev.pc)
                    << " addr=" << hex32(sr.mem_addr);
                *err = oss.str();
            }
            return false;
        }
        WinBusOp wop = win_q_.front();
        win_q_.pop_front();
        if (wop.write != sr.mem_write || wop.addr != sr.mem_addr ||
            (sr.mem_write && (wop.wdata != sr.mem_wdata || wop.be != sr.mem_be))) {
            if (err) {
                std::ostringstream oss;
                oss << "WINDOW ORDER mismatch at pc=" << hex32(ev.pc)
                    << ": bus wr=" << wop.write << " addr=" << hex32(wop.addr)
                    << " wd=" << hex32(wop.wdata) << " be=" << (int)wop.be
                    << " want wr=" << sr.mem_write << " addr=" << hex32(sr.mem_addr)
                    << " wd=" << hex32(sr.mem_wdata) << " be=" << (int)sr.mem_be;
                *err = oss.str();
            }
            return false;
        }
        // Track UOP / UOP_LAST writes pushed to UOP_FIFO.
        if (sr.mem_write) {
            uint32_t widx = (sr.mem_addr >> 2) & 0x3Fu;
            if (widx == 0x04u || widx == 0x05u) {
                uop_exp_q_.push_back(UopEntry{sr.mem_wdata, widx == 0x05u});
                if (!match_uop_queues(err)) return false;
            }
        }
    }

    retired_++;
    update_coverage(expected_inst, sr, false);
    return true;
}

bool LockstepChecker::check_end_of_run(std::string* err) const {
    if (!win_q_.empty()) {
        if (err) {
            std::ostringstream oss;
            oss << "extra unconsumed window bus ops remaining: " << win_q_.size()
                << " (first addr=" << hex32(win_q_.front().addr) << ")";
            *err = oss.str();
        }
        return false;
    }
    if (!uop_exp_q_.empty() || !uop_got_q_.empty()) {
        if (err) {
            std::ostringstream oss;
            oss << "unmatched UOP entries at end of run: exp=" << uop_exp_q_.size()
                << " got=" << uop_got_q_.size();
            *err = oss.str();
        }
        return false;
    }
    return true;
}

} // namespace rv32
