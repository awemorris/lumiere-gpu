// Amaterrace GPU
// Copyright (C) 2026 Awe Morris
// SPDX-License-Identifier: Zlib

// Pipeline bubble counts and directed hazard/window/IRQ/fault verification
// harness running on atg_cpu + atg_cp_state (3-cycle KU) + atg_cp_caps
// (2-cycle KU) + atg_cp_prot (2-cycle inv_pending) under
// -DSYNTH_KINTEX_ULTRASCALE, with per-cycle invariant assertions and
// --require-cov enforcement.

#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <map>
#include <string>
#include <vector>

#include "Vrv32_directed_wrap.h"
#include "verilated.h"
#include "atg1_regs.h"

namespace {

static constexpr uint32_t AMB_BASE      = 0x00400000u;
static constexpr uint32_t AMB_BASE_LINE = AMB_BASE >> 5;
static constexpr uint32_t AMB_LINES     = 16384u; // 512 KiB
static constexpr uint32_t IMEM_AMB_OFF  = 0x00000000u;
static constexpr uint32_t DMEM_AMB_OFF  = 0x00020000u;
static constexpr uint32_t DMA_AMB_OFF   = 0x00040000u;

static constexpr uint32_t DMEM_BASE = 0x00020000u;
static constexpr uint32_t WIN_BASE  = 0xF0000000u;

// Window byte offsets (word_idx * 4)
static constexpr int32_t W_PKT_ADDR   = 0x00;
static constexpr int32_t W_PKT_DWORDS = 0x04;
static constexpr int32_t W_PKT_INFO   = 0x08;
static constexpr int32_t W_DONE       = 0x0C;
static constexpr int32_t W_UOP        = 0x10;
static constexpr int32_t W_UOP_LAST   = 0x14;
static constexpr int32_t W_UOP_FREE   = 0x18;
static constexpr int32_t W_STATE_IDX  = 0x1C;
static constexpr int32_t W_STATE_DATA = 0x20;
static constexpr int32_t W_FENCE_LAST = 0x24;
static constexpr int32_t W_CYCLE      = 0x28;
static constexpr int32_t W_RESULT     = 0x2C;
static constexpr int32_t W_IRQ        = 0x30;
static constexpr int32_t W_IRQ_EN     = 0x34;
static constexpr int32_t W_DMA_AMB    = 0x40;
static constexpr int32_t W_DMA_MEM    = 0x44;
static constexpr int32_t W_DMA_GO     = 0x48;
static constexpr int32_t W_DMA_STATUS = 0x4C;
static constexpr int32_t W_CLI_INFO   = 0x58; // 0x16
static constexpr int32_t W_CLI_ADDR   = 0x5C; // 0x17
static constexpr int32_t W_TS_HI      = 0x64; // 0x19
static constexpr int32_t W_FW_STATUS  = 0x80; // 0x20
static constexpr int32_t W_MBOX0      = 0x84; // 0x21
static constexpr int32_t W_MBOX1      = 0x88; // 0x22
static constexpr int32_t W_MBOX2      = 0x8C; // 0x23
static constexpr int32_t W_MBOX3      = 0x90; // 0x24
static constexpr int32_t W_FW_VER     = 0x94; // 0x25
static constexpr int32_t W_TS_LO      = 0x9C; // 0x27
static constexpr int32_t W_PROT_INFO  = 0xB8; // 0x2E
static constexpr int32_t W_UOP_SELF   = 0xC8; // 0x32
static constexpr int32_t W_PROT_INV_N = 0xCC; // 0x33
static constexpr int32_t W_CAPS_IDX   = 0xD0; // 0x34
static constexpr int32_t W_CAPS_DATA  = 0xD4; // 0x35
static constexpr int32_t W_MMU_SESS   = 0xE0; // 0x38
static constexpr int32_t W_MMU_FLUSH  = 0xE8; // 0x3A
static constexpr int32_t W_MMU_INFLT  = 0xEC; // 0x3B
static constexpr int32_t W_MMU_STATUS = 0xF0; // 0x3C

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
static inline uint32_t BEQ(uint32_t r1, uint32_t r2, int32_t off)   { return enc_b(off, r2, r1, 0); }
static inline uint32_t BNE(uint32_t r1, uint32_t r2, int32_t off)   { return enc_b(off, r2, r1, 1); }
static inline uint32_t ADDI(uint32_t rd, uint32_t rs1, int32_t imm) { return enc_i(imm, rs1, 0, rd, 0x13); }
static inline uint32_t ADD(uint32_t rd, uint32_t rs1, uint32_t rs2) { return enc_r(0x00, rs2, rs1, 0, rd, 0x33); }
static inline uint32_t MUL(uint32_t rd, uint32_t rs1, uint32_t rs2) { return enc_r(0x01, rs2, rs1, 0, rd, 0x33); }
static inline uint32_t DIV(uint32_t rd, uint32_t rs1, uint32_t rs2) { return enc_r(0x01, rs2, rs1, 4, rd, 0x33); }
static inline uint32_t LB(uint32_t rd, uint32_t rs1, int32_t off)   { return enc_i(off, rs1, 0, rd, 0x03); }
static inline uint32_t LH(uint32_t rd, uint32_t rs1, int32_t off)   { return enc_i(off, rs1, 1, rd, 0x03); }
static inline uint32_t LW(uint32_t rd, uint32_t rs1, int32_t off)   { return enc_i(off, rs1, 2, rd, 0x03); }
static inline uint32_t LBU(uint32_t rd, uint32_t rs1, int32_t off)  { return enc_i(off, rs1, 4, rd, 0x03); }
static inline uint32_t LHU(uint32_t rd, uint32_t rs1, int32_t off)  { return enc_i(off, rs1, 5, rd, 0x03); }
static inline uint32_t SB(uint32_t rs2, uint32_t rs1, int32_t off)  { return enc_s(off, rs2, rs1, 0, 0x23); }
static inline uint32_t SH(uint32_t rs2, uint32_t rs1, int32_t off)  { return enc_s(off, rs2, rs1, 1, 0x23); }
static inline uint32_t SW(uint32_t rs2, uint32_t rs1, int32_t off)  { return enc_s(off, rs2, rs1, 2, 0x23); }
static inline uint32_t FENCE() { return 0x0FF0000Fu; }
static inline uint32_t MRET()  { return 0x30200073u; }
static inline uint32_t WFI()   { return 0x10500073u; }
static inline uint32_t NOP()   { return ADDI(0, 0, 0); }

struct Asm {
    std::vector<uint32_t> words;
    uint32_t pc = 0;
    Asm(size_t n = 256) : words(n, NOP()) {}
    void org(uint32_t a) {
        pc = a;
        if ((pc >> 2) >= words.size()) words.resize((pc >> 2) + 64, NOP());
    }
    uint32_t emit(uint32_t w) {
        uint32_t cur = pc;
        if ((pc >> 2) >= words.size()) words.resize((pc >> 2) + 64, NOP());
        words[pc >> 2] = w;
        pc += 4;
        return cur;
    }
    void li(uint32_t rd, uint32_t val) {
        uint32_t hi = (val + 0x800u) & 0xFFFFF000u;
        int32_t lo = static_cast<int32_t>(val - hi);
        if (hi == 0u) emit(ADDI(rd, 0, lo));
        else { emit(LUI(rd, hi)); if (lo != 0) emit(ADDI(rd, rd, lo)); }
    }
    void emit_done_loop(uint32_t marker = 0xD0AE0001u) {
        // Write marker to MBOX3 (0xF000_0090), then infinite spin
        li(28, marker);
        emit(LUI(29, WIN_BASE));
        emit(SW(28, 29, W_MBOX3));
        emit(JAL(0, 0));
    }
};

struct SeqRecord {
    std::string name;
    uint64_t hits = 0;
    uint64_t first_cyc = 0;
    std::string detail;
};

struct AmbPending {
    bool write = false;
    uint32_t line = 0;
    uint8_t tag = 0;
    int delay = 0;
};

struct UopCap {
    uint32_t data = 0;
    bool last = false;
    uint8_t side = 0;
};

struct Harness {
    Vrv32_directed_wrap top;
    uint64_t cyc = 0;
    std::vector<std::array<uint32_t, 8>> amb;
    std::deque<AmbPending> amb_q;
    std::vector<UopCap> uops;
    bool assert_failed = false;
    std::string assert_msg;
    bool saw_fault = false;
    uint32_t last_fault_addr = 0;
    uint8_t last_fault_cause = 0;
    std::map<std::string, SeqRecord> records;

    Harness() : amb(AMB_LINES) {
        for (auto& l : amb) l.fill(0);
    }

    void reg_seq(const std::string& name) {
        if (records.find(name) == records.end()) {
            records[name] = SeqRecord{name, 0, 0, ""};
        }
    }
    void hit_seq(const std::string& name, const std::string& detail) {
        auto& r = records[name];
        r.name = name;
        if (r.hits == 0) {
            r.first_cyc = cyc;
            r.detail = detail;
        }
        r.hits++;
    }

    void init_all() {
        amb_q.clear();
        uops.clear();
        saw_fault = false;
        last_fault_addr = 0;
        last_fault_cause = 0;
        top.clk = 0;
        top.rst_n = 0;
        top.por_n = 0;
        top.hcr_we = 0;
        top.hcr_widx = 0;
        top.hcr_wdata = 0;
        top.hcr_wmask = 0xFFFFFFFFu;
        top.hcr_ridx = 0;
        top.tb_st_we = 0;
        top.tb_st_idx = 0;
        top.tb_st_wdata = 0;
        top.v_valid = 0;
        top.v_addr = AMB_BASE + DMA_AMB_OFF;
        top.v_addr_hi = 0;
        top.v_dwords = 8;
        top.v_tag = 0x42;
        top.v_hdr = 0x11223344u;
        top.bind_epoch = 0x00000007u;
        top.tb_v_slot = 0;
        top.fw_ready = 1;
        top.fence_last = 0x0FE01234u;
        top.fence_ev = 0;
        top.halt_req = 0;
        top.open = 1;
        top.req_ready = 1;
        top.rsp_valid = 0;
        top.rsp_write = 0;
        top.rsp_tag = 0;
        top.rsp_error = 0;
        for (int i = 0; i < 8; ++i) top.rsp_rdata[i] = 0;
        top.eval();
        for (int i = 0; i < 4; ++i) tick_raw();
        top.por_n = 1;
        top.rst_n = 1;
        top.eval();
        // Seed real atg_cp_state[0..767]
        top.tb_st_we = 1;
        for (uint32_t i = 0; i < 768u; ++i) {
            top.tb_st_idx = i;
            top.tb_st_wdata = 0x5A000000u ^ (i * 0x00010001u);
            tick_raw();
        }
        top.tb_st_we = 0;
        tick_raw();
    }

    void tick_raw() {
        top.clk = 1;
        top.eval();
        top.clk = 0;
        top.eval();
        cyc++;
    }

    void step() {
        // Drive AMB response
        top.rsp_valid = 0;
        if (!amb_q.empty()) {
            if (amb_q.front().delay <= 0) {
                AmbPending p = amb_q.front();
                amb_q.pop_front();
                top.rsp_valid = 1;
                top.rsp_write = p.write ? 1 : 0;
                top.rsp_tag = p.tag;
                top.rsp_error = 0;
                for (int w = 0; w < 8; ++w) top.rsp_rdata[w] = amb[p.line][w];
            } else {
                amb_q.front().delay--;
            }
        }
        top.eval();

        // Check hardware assertions while core is out of reset
        if (top.mon_core_rst) {
            if (top.assert_st_late_stall) {
                assert_failed = true; assert_msg = "assert_st_late_stall fired";
            }
            if (top.assert_w_overlap) {
                assert_failed = true; assert_msg = "assert_w_overlap fired";
            }
            if (top.assert_md_start_multi) {
                assert_failed = true; assert_msg = "assert_md_start_multi fired";
            }
            if (top.assert_wq_dbl_enter) {
                assert_failed = true; assert_msg = "assert_wq_dbl_enter fired";
            }
            if (top.assert_m2_state_col) {
                assert_failed = true; assert_msg = "assert_m2_state_col fired";
            }
        }

        // Capture AMB requests
        if (top.req_valid && top.req_ready) {
            uint32_t idx = (top.req_line >= AMB_BASE_LINE)
                               ? ((top.req_line - AMB_BASE_LINE) % AMB_LINES)
                               : (top.req_line % AMB_LINES);
            if (top.req_write) {
                for (int w = 0; w < 8; ++w) amb[idx][w] = top.req_wdata[w];
            }
            amb_q.push_back(AmbPending{top.req_write != 0, idx, static_cast<uint8_t>(top.req_tag), 2});
        }
        // Capture UOPs
        if (top.fw_valid && top.fw_ready) {
            uops.push_back(UopCap{top.fw_data, top.fw_last != 0, static_cast<uint8_t>(top.fw_side)});
        }
        if (top.fault) {
            saw_fault = true;
            last_fault_addr = top.fault_addr;
            last_fault_cause = top.mon_core_mcause;
        }
        tick_raw();
    }

    void hcr_write(uint32_t off, uint32_t val) {
        top.hcr_we = 1;
        top.hcr_widx = (off >> 2) & 0x3FFu;
        top.hcr_wdata = val;
        top.hcr_wmask = 0xFFFFFFFFu;
        step();
        top.hcr_we = 0;
    }

    uint32_t hcr_read(uint32_t off) {
        top.hcr_ridx = (off >> 2) & 0x3FFu;
        top.eval();
        return top.hcr_rdata;
    }

    void put_amb_words(uint32_t byte_off, const std::vector<uint32_t>& words) {
        for (size_t i = 0; i < words.size(); ++i) {
            uint32_t line = (byte_off >> 5) + static_cast<uint32_t>(i >> 3);
            amb[line][i & 7u] = words[i];
        }
    }

    // Reset CP, load IMEM/DMEM via real CPFW_CTRL.LOAD, and start RUN=1.
    bool load_image(const std::vector<uint32_t>& imem, const std::vector<uint32_t>& dmem,
                    bool start_run = true, bool reset_cp = true) {
        if (reset_cp) {
            init_all();
        } else {
            // Stop core first without resetting IMEM/DMEM (for reload test)
            hcr_write(GHCI_CPFW_CTRL, 0);
            for (int i = 0; i < 100 && !top.mon_core_stopped; ++i) step();
        }
        uint32_t iwords = ((static_cast<uint32_t>(imem.size()) + 7u) & ~7u);
        if (iwords < 8u) iwords = 8u;
        uint32_t dwords = ((static_cast<uint32_t>(dmem.size()) + 7u) & ~7u);
        if (dwords < 8u) dwords = 8u;
        std::vector<uint32_t> ip(iwords, NOP());
        for (size_t i = 0; i < imem.size(); ++i) ip[i] = imem[i];
        std::vector<uint32_t> dp(dwords, 0);
        for (size_t i = 0; i < dmem.size(); ++i) dp[i] = dmem[i];

        put_amb_words(IMEM_AMB_OFF, ip);
        put_amb_words(DMEM_AMB_OFF, dp);

        hcr_write(GHCI_CPFW_IBASE, AMB_BASE + IMEM_AMB_OFF);
        hcr_write(GHCI_CPFW_IWORDS, iwords);
        hcr_write(GHCI_CPFW_DBASE, AMB_BASE + DMEM_AMB_OFF);
        hcr_write(GHCI_CPFW_DWORDS, dwords);
        hcr_write(GHCI_CPFW_CTRL, start_run ? 3u : 1u); // LOAD (+ RUN)

        for (int i = 0; i < 20000; ++i) {
            uint32_t st = hcr_read(GHCI_CPFW_STATUS);
            if ((st & 0x11u) == 0x01u) return true; // READY && !LOADING
            step();
        }
        return false;
    }

    bool wait_mbox3(uint32_t want, int max_cyc = 5000) {
        for (int i = 0; i < max_cyc; ++i) {
            if (assert_failed || saw_fault) return false;
            if (hcr_read(GHCI_CPFW_MBOX(3)) == want) return true;
            step();
        }
        return false;
    }
};

// =========================================================================
// Exact bubble count tests
// =========================================================================
static bool test_bubbles(Harness& h, std::string* err) {
    struct BSpec { const char* name; int want_gap; uint32_t pc_a; uint32_t pc_b; };
    Asm a;
    a.emit(LUI(30, DMEM_BASE)); // x30 = DMEM
    a.emit(LUI(31, WIN_BASE));  // x31 = WIN
    a.emit(ADDI(1, 0, 10));
    a.emit(ADDI(2, 0, 20));
    a.emit(SW(1, 30, 0));       // DMEM[0] = 10
    a.emit(FENCE());            // clean pipeline start

    // 1. ALU -> ALU RAW: 0 bubbles (gap = 1)
    uint32_t p_alu1 = a.emit(ADDI(3, 1, 5));
    uint32_t p_alu2 = a.emit(ADD(4, 3, 2));

    // 2. DMEM load -> ALU RAW: 3 bubbles (gap = 4)
    uint32_t p_ld1 = a.emit(LW(5, 30, 0));
    uint32_t p_ld2 = a.emit(ADDI(6, 5, 1));

    // 3. DMEM load -> store rs2: 2 bubbles (gap = 3)
    uint32_t p_ls1 = a.emit(LW(7, 30, 0));
    uint32_t p_ls2 = a.emit(SW(7, 30, 4));

    // 4. Not-taken branch: 0 bubbles (gap = 1)
    uint32_t p_bnt1 = a.emit(BNE(1, 1, 8));
    uint32_t p_bnt2 = a.emit(ADDI(8, 0, 1));

    // 5. Taken branch: 3 bubbles (gap = 4)
    uint32_t p_bt1 = a.emit(BEQ(1, 1, 8));
    a.emit(ADDI(8, 8, 99)); // squashed
    uint32_t p_bt2 = a.emit(ADDI(8, 8, 2));

    // 6. JAL: 2 bubbles (gap = 3)
    uint32_t p_jal1 = a.emit(JAL(9, 8));
    a.emit(ADDI(8, 8, 99)); // squashed
    uint32_t p_jal2 = a.emit(ADDI(8, 8, 4));

    // 7. JALR: 3 bubbles (gap = 4)
    a.emit(AUIPC(10, 0));
    uint32_t p_jr1 = a.emit(JALR(11, 10, 12));
    a.emit(ADDI(8, 8, 99)); // squashed
    uint32_t p_jr2 = a.emit(ADDI(8, 8, 8));

    // 8. Window load M1 stall = 2 -> next independent op enters X 1+2 cycles later (3 cycles in M1),
    //    and dependent ALU has 5 bubbles (gap = 6), dependent store rs2 has 4 bubbles (gap = 5)!
    uint32_t p_wl1 = a.emit(LW(12, 31, W_FENCE_LAST));
    uint32_t p_wl2 = a.emit(ADDI(13, 12, 1)); // dependent ALU: 5 bubbles (gap = 6)

    uint32_t p_wls1 = a.emit(LW(14, 31, W_FENCE_LAST));
    uint32_t p_wls2 = a.emit(SW(14, 30, 8));  // dependent store rs2: 4 bubbles (gap = 5)

    // 9. MUL (KU 5-cycle DSP -> 5 bubbles, gap = 6) & DIV (34 bubbles, gap = 35)
    uint32_t p_mul1 = a.emit(MUL(15, 1, 2));
    uint32_t p_mul2 = a.emit(ADDI(16, 15, 1));
    uint32_t p_div1 = a.emit(DIV(17, 2, 1));
    uint32_t p_div2 = a.emit(ADDI(18, 17, 1));

    a.emit_done_loop(0xB0BB0001u);

    std::vector<BSpec> specs = {
        {"bubble_alu",            1, p_alu1, p_alu2},
        {"bubble_load_use",       4, p_ld1,  p_ld2},
        {"bubble_load_store_rs2", 3, p_ls1,  p_ls2},
        {"bubble_branch_nt",      1, p_bnt1, p_bnt2},
        {"bubble_branch_taken",   4, p_bt1,  p_bt2},
        {"bubble_jal",            3, p_jal1, p_jal2},
        {"bubble_jalr",           4, p_jr1,  p_jr2},
        {"bubble_win_ld_use",     6, p_wl1,  p_wl2},
        {"bubble_win_ld_st_rs2",  5, p_wls1, p_wls2},
        {"bubble_mul",            6, p_mul1, p_mul2},
        {"bubble_div",           35, p_div1, p_div2},
    };
    for (const auto& s : specs) h.reg_seq(s.name);
    h.reg_seq("bubble_win_ld_m1_stall");

    if (!h.load_image(a.words, {0})) { *err = "bubble load_image failed"; return false; }

    std::map<uint32_t, uint64_t> issue_cyc;
    int win_ld_stall_run = 0;
    int max_win_ld_stall_run = 0;
    uint64_t st_late_hits = 0;

    for (int i = 0; i < 4000; ++i) {
        if (h.top.mon_d_issue) {
            if (issue_cyc.find(h.top.mon_d_pc) == issue_cyc.end())
                issue_cyc[h.top.mon_d_pc] = h.cyc;
        }
        if (h.top.mon_m1_win_ld_stall) {
            win_ld_stall_run++;
            if (win_ld_stall_run > max_win_ld_stall_run) max_win_ld_stall_run = win_ld_stall_run;
        } else {
            if (win_ld_stall_run == 2) {
                h.hit_seq("bubble_win_ld_m1_stall", "m1_win_ld_stall=2 cyc");
            }
            win_ld_stall_run = 0;
        }
        if (h.top.mon_x_st_late_w) st_late_hits++;
        if (h.hcr_read(GHCI_CPFW_MBOX(3)) == 0xB0BB0001u) break;
        h.step();
        if (h.assert_failed || h.saw_fault) { *err = "bubble test fault/assert: " + h.assert_msg; return false; }
    }

    if (h.top.mon_reg_x8 != 15u) { *err = "bubble control-flow checksum mismatch"; return false; }
    if (st_late_hits < 2u) { *err = "expected x_st_late_w >= 2 hits in bubble test"; return false; }
    if (max_win_ld_stall_run != 2) {
        char buf[128];
        std::snprintf(buf, sizeof(buf), "win_ld_stall run=%d want 2", max_win_ld_stall_run);
        *err = buf; return false;
    }

    for (const auto& s : specs) {
        if (issue_cyc.find(s.pc_a) == issue_cyc.end() || issue_cyc.find(s.pc_b) == issue_cyc.end()) {
            *err = std::string("missing issue timestamp for ") + s.name;
            return false;
        }
        int got_gap = static_cast<int>(issue_cyc[s.pc_b] - issue_cyc[s.pc_a]);
        if (got_gap != s.want_gap) {
            char buf[160];
            std::snprintf(buf, sizeof(buf), "%s: gap=%d (bubbles=%d) want gap=%d (bubbles=%d)",
                          s.name, got_gap, got_gap - 1, s.want_gap, s.want_gap - 1);
            *err = buf;
            return false;
        }
        char buf[128];
        std::snprintf(buf, sizeof(buf), "bubbles=%d (D@%llu -> D@%llu)",
                      got_gap - 1, (unsigned long long)issue_cyc[s.pc_a], (unsigned long long)issue_cyc[s.pc_b]);
        h.hit_seq(s.name, buf);
    }
    return true;
}

// =========================================================================
// Seq 1: PARK store + fence + next FW_STATUS store
// =========================================================================
static bool test_park_fence(Harness& h, std::string* err) {
    h.reg_seq("seq_park_fence");
    Asm a;
    a.emit(LUI(31, WIN_BASE));
    a.li(1, 0x00010200u); // FW_STATE_PARKED (2) | PARK (bit 16)
    a.li(2, 0x00000100u); // FW_STATE_IDLE (1), PARK=0
    a.emit(SW(1, 31, W_FW_STATUS));
    a.emit(FENCE());
    a.emit(SW(2, 31, W_FW_STATUS));
    a.emit_done_loop(0xCAFE0001u);

    if (!h.load_image(a.words, {0}, false)) { *err = "park load failed"; return false; }
    h.top.halt_req = 1;
    h.hcr_write(GHCI_CPFW_CTRL, 2u); // RUN=1 with halt_req=1

    bool parked_stopped = false;
    uint64_t park_cyc = 0;
    for (int i = 0; i < 500; ++i) {
        h.step();
        if (h.assert_failed || h.saw_fault) { *err = "park fault/assert"; return false; }
        uint32_t st = h.hcr_read(GHCI_CPFW_STATUS);
        if ((st & 0xFF08u) == 0x0208u && !h.top.mon_core_run) {
            parked_stopped = true;
            park_cyc = h.cyc;
            break;
        }
    }
    if (!parked_stopped) { *err = "PARK + fence did not park and stop core"; return false; }
    for (int i = 0; i < 30; ++i) {
        h.step();
        if (!h.top.mon_core_stopped || (h.hcr_read(GHCI_CPFW_STATUS) & 0xFF00u) != 0x0200u) {
            *err = "core leaked past PARK+fence while halt_req=1";
            return false;
        }
    }
    // Release halt_req -> must resume and write FW_STATE_IDLE + MBOX3
    h.top.halt_req = 0;
    if (!h.wait_mbox3(0xCAFE0001u, 1000)) { *err = "core failed to resume after HALT release"; return false; }
    if ((h.hcr_read(GHCI_CPFW_STATUS) & 0xFF00u) != 0x0100u) { *err = "post-resume FW_STATUS not IDLE"; return false; }
    char buf[128];
    std::snprintf(buf, sizeof(buf), "parked+stopped@cyc=%llu, resumed@cyc=%llu",
                  (unsigned long long)park_cyc, (unsigned long long)h.cyc);
    h.hit_seq("seq_park_fence", buf);
    return true;
}

// =========================================================================
// Seq 2: lw a; nop; win_op; sw a (all variants + sb/sh)
// =========================================================================
static bool test_load_win_store_variants(Harness& h, std::string* err) {
    h.reg_seq("seq_lw_nop_winld_sw");
    h.reg_seq("seq_winld_nop_winld_sw");
    h.reg_seq("seq_lw_nop_winst_full_sw");
    h.reg_seq("seq_winld_nop_winst_full_sw");
    h.reg_seq("seq_subword_late_store_dmem");
    h.reg_seq("seq_subword_proviso_win");

    // Pre-seed DMEM words with signed negative bytes/halfwords to stress sign/zero ext
    std::vector<uint32_t> dmem(64, 0);
    dmem[0] = 0x11223344u;
    dmem[1] = 0x8090A5F3u; // byte0=0xF3(-13), byte1=0xA5(-91), half1=0x8090(-32624)
    dmem[2] = 0x77665544u;

    // Part A: lw(DMEM), nop, lw(win), sw/sh/sb; lw(win), nop, lw(win), sw/sh/sb;
    //         and non-window late store lb/lh/lbu/lhu -> nop -> sb/sh/sw
    {
        Asm a;
        a.emit(LUI(30, DMEM_BASE));
        a.emit(LUI(31, WIN_BASE));
        a.emit(FENCE());

        // Variant 1: lw a (DMEM), nop, lw (win), sw a
        a.emit(LW(1, 30, 0));
        a.emit(NOP());
        a.emit(LW(20, 31, W_FENCE_LAST));
        a.emit(SW(1, 30, 16));
        a.emit(LW(2, 30, 16)); // verify x2 == 0x11223344

        // Variant 2: lw a (WIN), nop, lw (win), sw a
        a.emit(LW(3, 31, W_FENCE_LAST));
        a.emit(NOP());
        a.emit(LW(20, 31, W_CYCLE));
        a.emit(SW(3, 30, 20));
        a.emit(LW(4, 30, 20)); // verify x4 == 0x0FE01234

        // Variant 3: lb/lh/lbu/lhu -> nop -> nop -> sb/sh/sw (non-window in X -> x_st_late_w=1!)
        a.emit(LB(5, 30, 5));     // byte1 of dmem[1] = 0xFFFFFFA5
        a.emit(NOP());
        a.emit(NOP());
        a.emit(SW(5, 30, 24));    // stores sign-extended 0xFFFFFFA5 via late W!
        a.emit(LB(6, 30, 4));     // byte0 of dmem[1] = 0xFFFFFFF3
        a.emit(NOP());
        a.emit(NOP());
        a.emit(SB(6, 30, 29));    // stores 0xF3 into byte 1 of dmem[7] via late W!
        a.emit(LB(7, 30, 4));     // 0xFFFFFFF3
        a.emit(NOP());
        a.emit(NOP());
        a.emit(SH(7, 30, 34));    // stores sign-extended 0xFFF3 into half 1 of dmem[8] via late W!
        a.emit(LBU(8, 30, 4));    // 0x000000F3
        a.emit(NOP());
        a.emit(NOP());
        a.emit(SH(8, 30, 32));    // stores zero-extended 0x00F3 into half 0 of dmem[8] via late W!

        // Variant 4: sb/sh with window load in X (proviso stall!)
        a.emit(LB(9, 30, 4));     // 0xFFFFFFF3
        a.emit(NOP());
        a.emit(LW(20, 31, W_FENCE_LAST));
        a.emit(SB(9, 30, 36));    // byte 0 of dmem[9] = 0xF3
        a.emit(LH(10, 30, 6));    // half1 of dmem[1] = 0xFFFF8090
        a.emit(NOP());
        a.emit(LW(20, 31, W_FENCE_LAST));
        a.emit(SH(10, 30, 38));   // half 1 of dmem[9] = 0x8090

        // Read back results into x5..x10 for verification
        a.emit(LW(5, 30, 24));    // 0xFFFFFFA5
        a.emit(LW(6, 30, 28));    // 0x0000F300
        a.emit(LW(7, 30, 32));    // 0xFFF300F3
        a.emit(LW(8, 30, 36));    // 0x809000F3
        a.emit_done_loop(0xCAFE0002u);

        if (!h.load_image(a.words, dmem)) { *err = "variant A load failed"; return false; }
        uint64_t prov_hits = 0, late_hits = 0;
        for (int i = 0; i < 2000; ++i) {
            if (h.top.mon_proviso_stall) {
                prov_hits++;
                if (prov_hits == 1) h.hit_seq("seq_lw_nop_winld_sw", "proviso stall on DMEM lw + win lw + sw");
                if (prov_hits == 2) h.hit_seq("seq_winld_nop_winld_sw", "proviso stall on WIN lw + win lw + sw");
                if (prov_hits >= 3) h.hit_seq("seq_subword_proviso_win", "proviso stall on lb/lh + win lw + sb/sh");
            }
            if (h.top.mon_x_st_late_w) {
                late_hits++;
                h.hit_seq("seq_subword_late_store_dmem", "x_st_late_w on lb/lbu -> sb/sh/sw");
            }
            if (h.hcr_read(GHCI_CPFW_MBOX(3)) == 0xCAFE0002u) break;
            h.step();
            if (h.assert_failed || h.saw_fault) { *err = "variant A fault/assert: " + h.assert_msg; return false; }
        }
        if (h.top.mon_reg_x2 != 0x11223344u || h.top.mon_reg_x4 != 0x0FE01234u ||
            h.top.mon_reg_x5 != 0xFFFFFFA5u || h.top.mon_reg_x6 != 0x0000F300u ||
            h.top.mon_reg_x7 != 0xFFF300F3u || h.top.mon_reg_x8 != 0x809000F3u) {
            char buf[200];
            std::snprintf(buf, sizeof(buf), "variant A mismatch x2=%08x x4=%08x x5=%08x x6=%08x x7=%08x x8=%08x",
                          h.top.mon_reg_x2, h.top.mon_reg_x4, h.top.mon_reg_x5,
                          h.top.mon_reg_x6, h.top.mon_reg_x7, h.top.mon_reg_x8);
            *err = buf; return false;
        }
        if (prov_hits < 4 || late_hits < 4) { *err = "insufficient proviso/late hits in variant A"; return false; }
    }

    // Part B: 3rd op is window store (UOP) while FIFO IS FULL!
    //         Both DMEM load first AND window load first, with sw/sb/sh!
    {
        Asm a;
        a.emit(LUI(30, DMEM_BASE));
        a.emit(LUI(31, WIN_BASE));
        // Fill 16 FIFO entries + 17th in wq (with fw_ready = 0!)
        for (int k = 0; k < 17; ++k) {
            a.emit(ADDI(11, 0, 100 + k));
            a.emit(SW(11, 31, W_UOP));
        }
        // Wait for 17th to enter wq; now 18th UOP in M1 will stall on FIFO full!
        // Pattern 1: lw a (DMEM), nop, sw UOP (FIFO full!), sw a
        a.emit(LW(1, 30, 0));     // 0x11223344
        a.emit(NOP());
        a.emit(SW(11, 31, W_UOP)); // 18th UOP -> hits M1 while wq has 17th UOP & FIFO full!
        a.emit(SW(1, 30, 40));
        a.emit(LW(2, 30, 40));

        // Refill 17th in wq, then Pattern 2: lw a (WIN), nop, sw UOP (FIFO full!), sh a
        a.emit(SW(11, 31, W_UOP));
        a.emit(LW(3, 31, W_FENCE_LAST)); // 0x0FE01234
        a.emit(NOP());
        a.emit(SW(11, 31, W_UOP));
        a.emit(SH(3, 30, 46));    // half 1 of dmem[11] = 0x1234
        a.emit(LW(4, 30, 44));
        a.emit_done_loop(0xCAFE0003u);

        if (!h.load_image(a.words, dmem, false)) { *err = "variant B load failed"; return false; }
        h.top.fw_ready = 0;
        h.hcr_write(GHCI_CPFW_CTRL, 2u);

        int stall_cycles = 0;
        int unblocks = 0;
        bool saw_prov_p1 = false, saw_prov_p2 = false;
        for (int i = 0; i < 4000; ++i) {
            // Release 1 UOP each time M1 stalls on UOP full for 8 cycles
            h.top.fw_ready = 0;
            if (h.top.mon_m1_win_uop_stall) {
                stall_cycles++;
                if (stall_cycles == 8) {
                    h.top.fw_ready = 1;
                    stall_cycles = 0;
                    unblocks++;
                }
            } else if (unblocks >= 3 && h.top.mon_win_stall) {
                h.top.fw_ready = 1;
            }
            if (h.top.mon_proviso_stall) {
                if (!saw_prov_p1) {
                    saw_prov_p1 = true;
                    h.hit_seq("seq_lw_nop_winst_full_sw", "proviso+uop_full on DMEM lw + UOP st + sw");
                } else if (!saw_prov_p2) {
                    saw_prov_p2 = true;
                    h.hit_seq("seq_winld_nop_winst_full_sw", "proviso+uop_full on WIN lw + UOP st + sh");
                }
            }
            if (h.hcr_read(GHCI_CPFW_MBOX(3)) == 0xCAFE0003u) break;
            h.step();
            if (h.assert_failed || h.saw_fault) { *err = "variant B fault/assert: " + h.assert_msg; return false; }
        }
        h.top.fw_ready = 1;
        if (h.top.mon_reg_x2 != 0x11223344u || h.top.mon_reg_x4 != 0x12340000u) {
            char buf[160];
            std::snprintf(buf, sizeof(buf), "variant B mismatch x2=%08x x4=%08x",
                          h.top.mon_reg_x2, h.top.mon_reg_x4);
            *err = buf; return false;
        }
        if (!saw_prov_p1 || !saw_prov_p2) {
            *err = "variant B did not hit both proviso+full patterns";
            return false;
        }
    }
    return true;
}

// =========================================================================
// Seq 3: Adjacent store -> load window latency contracts
// =========================================================================
static bool test_b2b_contracts(Harness& h, std::string* err) {
    h.reg_seq("seq_b2b_state_idx_data");
    h.reg_seq("seq_b2b_caps_idx_data");
    h.reg_seq("seq_b2b_inv_n_pending");
    h.reg_seq("seq_b2b_dma_go_status");
    h.reg_seq("seq_b2b_uop_free");
    h.reg_seq("seq_b2b_fw_dma_mmu_fault_ts");

    Asm a;
    a.emit(LUI(31, WIN_BASE));
    a.li(20, AMB_BASE + DMA_AMB_OFF);

    // 1. STATE_IDX -> STATE_DATA back-to-back (3-cycle KU atg_cp_state!)
    a.emit(ADDI(1, 0, 0x123));
    a.emit(SW(1, 31, W_STATE_IDX));
    a.emit(LW(2, 31, W_STATE_DATA));  // immediately adjacent!
    a.emit(ADDI(1, 0, 0x2AB));
    a.emit(SW(1, 31, W_STATE_IDX));
    a.emit(LW(3, 31, W_STATE_DATA));  // second adjacent with different index!

    // 2. CAPS_IDX -> CAPS_DATA back-to-back (2-cycle KU atg_cp caps!)
    a.emit(ADDI(1, 0, 0));            // dw 0 = "GCAP" 0x50414347
    a.emit(SW(1, 31, W_CAPS_IDX));
    a.emit(LW(4, 31, W_CAPS_DATA));
    a.emit(ADDI(1, 0, 6));            // dw 6 = "GSI1" 0x47534931
    a.emit(SW(1, 31, W_CAPS_IDX));
    a.emit(LW(5, 31, W_CAPS_DATA));

    // 3. PROT_INV_N -> PROT_INFO.INV_PENDING (2-cycle atg_cp_prot + atg_mc_prot!)
    a.emit(ADDI(1, 0, 1));
    a.emit(SW(1, 31, W_PROT_INV_N));
    a.emit(LW(6, 31, W_PROT_INFO));   // bit 3 (0x8) MUST be 1!

    // 4. DMA_GO -> DMA_STATUS (atg_cpu_dma!)
    a.emit(SW(20, 31, W_DMA_AMB));
    a.emit(LW(21, 31, W_DMA_AMB));    // DMA_AMB readback
    a.emit(ADDI(1, 0, 0x100));
    a.emit(SW(1, 31, W_DMA_MEM));
    a.emit(ADDI(1, 0, 2));            // 2 lines read
    a.emit(SW(1, 31, W_DMA_GO));
    a.emit(LW(7, 31, W_DMA_STATUS));  // bit 0 (busy) MUST be 1!

    // 5. UOP -> UOP_FREE (atg_cpu_win! fw_ready=0 so count drops 16 -> 15)
    a.emit(ADDI(1, 0, 0x55));
    a.emit(SW(1, 31, W_UOP));
    a.emit(LW(8, 31, W_UOP_FREE));    // MUST be 15!

    // 6. FW_STATUS, MBOX0, FW_VERSION, IRQ_EN, CLI_FAULT, MMU_FLUSH/STATUS, TS
    a.li(1, 0x00004200u);
    a.emit(SW(1, 31, W_FW_STATUS));
    a.emit(LW(9, 31, W_FW_STATUS));   // state=0x42 in [15:8]
    a.li(1, 0xABCD1234u);
    a.emit(SW(1, 31, W_MBOX0));
    a.emit(LW(10, 31, W_MBOX0));      // 0xABCD1234
    a.li(1, 0x00030009u);
    a.emit(SW(1, 31, W_FW_VER));
    a.emit(LW(11, 31, W_FW_VER));     // 0x00030009
    a.emit(ADDI(1, 0, 1));
    a.emit(SW(1, 31, W_MMU_FLUSH));
    a.emit(LW(12, 31, W_MMU_INFLT));  // MUST be 1!
    a.emit(ADDI(1, 0, 0x5));
    a.emit(SW(1, 31, W_CLI_ADDR));    // trigger async cli_fault kind 5
    a.emit(LW(22, 31, W_CLI_ADDR));   // MUST be 0x0000FA05!
    a.emit(LW(26, 31, W_TS_LO));      // timestamp non-zero

    a.emit_done_loop(0xCAFE0004u);

    if (!h.load_image(a.words, {0}, false)) { *err = "b2b load failed"; return false; }
    h.top.fw_ready = 0; // hold UOP FIFO so UOP -> UOP_FREE sees 15
    h.hcr_write(GHCI_CPFW_CTRL, 2u);
    if (!h.wait_mbox3(0xCAFE0004u, 2000)) { *err = "b2b timeout/fault"; return false; }
    h.top.fw_ready = 1;

    uint32_t want_s1 = 0x5A000000u ^ (0x123u * 0x00010001u);
    uint32_t want_s2 = 0x5A000000u ^ (0x2ABu * 0x00010001u);
    if (h.top.mon_reg_x2 != want_s1 || h.top.mon_reg_x3 != want_s2) {
        char buf[160];
        std::snprintf(buf, sizeof(buf), "STATE_DATA b2b got %08x/%08x want %08x/%08x",
                      h.top.mon_reg_x2, h.top.mon_reg_x3, want_s1, want_s2);
        *err = buf; return false;
    }
    h.hit_seq("seq_b2b_state_idx_data", "STATE[0x123] & STATE[0x2AB] exact via 3-cyc KU atg_cp_state");

    if (h.top.mon_reg_x4 != 0x50414347u || h.top.mon_reg_x5 != 0x47534931u) {
        char buf[160];
        std::snprintf(buf, sizeof(buf), "CAPS_DATA b2b got %08x/%08x want GCAP/GSI1",
                      h.top.mon_reg_x4, h.top.mon_reg_x5);
        *err = buf; return false;
    }
    h.hit_seq("seq_b2b_caps_idx_data", "CAPS[0]=GCAP & CAPS[6]=GSI1 exact via 2-cyc KU caps");

    if ((h.top.mon_reg_x6 & 0x8u) == 0u) { *err = "PROT_INV_N -> INV_PENDING bit 3 was 0"; return false; }
    h.hit_seq("seq_b2b_inv_n_pending", "INV_PENDING=1 observed immediately after PROT_INV_N");

    if ((h.top.mon_reg_x7 & 0x1u) == 0u || h.top.mon_reg_x21 != (AMB_BASE + DMA_AMB_OFF)) {
        *err = "DMA_GO -> DMA_STATUS busy was 0 or DMA_AMB mismatch"; return false;
    }
    h.hit_seq("seq_b2b_dma_go_status", "DMA_STATUS.busy=1 observed immediately after DMA_GO");

    if (h.top.mon_reg_x8 != 15u) {
        char buf[128]; std::snprintf(buf, sizeof(buf), "UOP -> UOP_FREE got %u want 15", h.top.mon_reg_x8);
        *err = buf; return false;
    }
    h.hit_seq("seq_b2b_uop_free", "UOP_FREE=15 observed immediately after UOP store");

    if (((h.top.mon_reg_x9 >> 8) & 0xFFu) != 0x42u || h.top.mon_reg_x10 != 0xABCD1234u ||
        h.top.mon_reg_x11 != 0x00030009u || h.top.mon_reg_x12 != 1u ||
        h.top.mon_reg_x22 != 0x0000FA05u || h.top.mon_reg_x26 == 0u) {
        *err = "other contract readbacks (FW_STATUS/MBOX0/FW_VER/MMU/CLI_FAULT/TS) mismatch";
        return false;
    }
    h.hit_seq("seq_b2b_fw_dma_mmu_fault_ts", "FW_STATUS/MBOX0/FW_VER/DMA_AMB/MMU/CLI_FAULT/TS exact");
    return true;
}

// =========================================================================
// Seq 4: FIFO full -> UOP -> UOP_FREE and UOP -> PKT_INFO
// =========================================================================
static bool test_fifo_full_uop_loads(Harness& h, std::string* err) {
    h.reg_seq("seq_fifo_full_uop_free");
    h.reg_seq("seq_fifo_full_pkt_info");

    Asm a;
    a.emit(LUI(31, WIN_BASE));
    for (int k = 0; k < 16; ++k) {
        a.emit(ADDI(1, 0, 0x200 + k));
        a.emit(SW(1, 31, W_UOP));
    }
    // 17th UOP stalls in wq, followed immediately by UOP_FREE load!
    a.emit(ADDI(1, 0, 0x210));
    a.emit(SW(1, 31, W_UOP));
    a.emit(LW(2, 31, W_UOP_FREE)); // after 1 pop lets 17th push -> FIFO full again -> UOP_FREE == 0!

    // 18th UOP stalls in wq, followed immediately by PKT_INFO load!
    a.emit(ADDI(1, 0, 0x211));
    a.emit(SW(1, 31, W_UOP));
    a.emit(LW(3, 31, W_PKT_INFO)); // MUST see 0x8000007A and take packet!
    a.emit(LW(4, 31, W_PKT_INFO)); // second read MUST see bit31=1 (not DONE yet), still 0x8000007A
    a.emit_done_loop(0xCAFE0005u);

    if (!h.load_image(a.words, {0}, false)) { *err = "fifo_full load failed"; return false; }
    h.top.v_valid = 1;
    h.top.v_tag = 0x7A;
    h.top.tb_v_slot = 5;
    h.top.fw_ready = 0;
    h.hcr_write(GHCI_CPFW_CTRL, 2u);

    int m1_wait = 0;
    int pops_given = 0;
    for (int i = 0; i < 3000; ++i) {
        h.top.fw_ready = 0;
        if (h.top.mon_m1_win_uop_stall) {
            m1_wait++;
            if (m1_wait == 10) {
                h.top.fw_ready = 1; // give exactly 1 pop so wq pushes and FIFO stays full (free=0)
                m1_wait = 0;
                pops_given++;
                if (pops_given == 1) h.hit_seq("seq_fifo_full_uop_free", "UOP->UOP_FREE stalled on full FIFO then read");
                if (pops_given == 2) h.hit_seq("seq_fifo_full_pkt_info", "UOP->PKT_INFO stalled on full FIFO then took pkt");
            }
        }
        if (h.hcr_read(GHCI_CPFW_MBOX(3)) == 0xCAFE0005u) break;
        h.step();
        if (h.assert_failed || h.saw_fault) { *err = "fifo_full fault/assert"; return false; }
    }
    h.top.fw_ready = 1;
    if (h.top.mon_reg_x2 != 0u || h.top.mon_reg_x3 != 0x8000007Au || pops_given < 2) {
        char buf[160];
        std::snprintf(buf, sizeof(buf), "fifo_full mismatch x2=%u x3=%08x pops=%d",
                      h.top.mon_reg_x2, h.top.mon_reg_x3, pops_given);
        *err = buf; return false;
    }
    return true;
}

// =========================================================================
// Seq 5 & 10: IRQ no-nest + WFI inside IRQ handler
// =========================================================================
static bool test_irq_no_nest_and_wfi(Harness& h, std::string* err) {
    h.reg_seq("seq_irq_no_nest");
    h.reg_seq("seq_wfi_in_irq");

    Asm a;
    a.org(0x00); a.emit(JAL(0, 0x80));
    a.org(0x10);
    // Handler: irq remains 1 for >20 instructions, executes WFI while irq=1,
    // then clears fence_pend (irq drops to 0), executes a second WFI while irq=0
    // (waits for TB to pulse fence_ev again!), then clears fence_pend and mret!
    a.emit(ADDI(27, 27, 1));        // entry count
    for (int k = 0; k < 12; ++k) a.emit(ADDI(26, 26, 1)); // stay in handler with irq=1!
    a.emit(WFI());                  // WFI #1 inside IRQ with irq=1 -> must finish immediately!
    a.emit(ADDI(26, 26, 100));
    a.emit(ADDI(1, 0, 2));
    a.emit(SW(1, 31, W_IRQ));       // W1C fence_pend -> irq=0
    a.emit(FENCE());
    a.emit(SW(1, 31, W_MBOX1));     // signal TB: waiting at WFI #2 with irq=0!
    a.emit(WFI());                  // WFI #2 inside IRQ with irq=0 -> waits for TB fence_ev!
    a.emit(ADDI(26, 26, 200));
    a.emit(ADDI(1, 0, 2));
    a.emit(SW(1, 31, W_IRQ));       // W1C fence_pend -> irq=0
    a.emit(MRET());

    a.org(0x80);
    a.emit(LUI(31, WIN_BASE));
    a.emit(ADDI(26, 0, 0));
    a.emit(ADDI(27, 0, 0));
    a.emit(ADDI(1, 0, 2));
    a.emit(SW(1, 31, W_IRQ_EN));    // enable fence_ev irq
    a.emit(WFI());                  // wait for initial IRQ
    a.emit_done_loop(0xCAFE0006u);

    if (!h.load_image(a.words, {0})) { *err = "irq_no_nest load failed"; return false; }

    bool sent_first = false, sent_second = false;
    uint64_t no_nest_cycs = 0, wfi_nop_hits = 0;
    for (int i = 0; i < 2000; ++i) {
        h.top.fence_ev = 0;
        if (!sent_first && i == 30) { h.top.fence_ev = 1; sent_first = true; }
        if (!sent_second && h.hcr_read(GHCI_CPFW_MBOX(1)) == 2u) {
            for (int w = 0; w < 15; ++w) h.step(); // confirm WFI #2 really waits!
            h.top.fence_ev = 1;
            sent_second = true;
        }
        if (h.top.mon_core_in_irq && h.top.mon_core_irq && h.top.mon_d_issue) {
            no_nest_cycs++;
            h.hit_seq("seq_irq_no_nest", "in_irq=1 with irq=1 executed without nesting");
        }
        if (h.top.mon_d_do_wfi_nop) {
            wfi_nop_hits++;
            h.hit_seq("seq_wfi_in_irq", "WFI inside IRQ handler completed as no-op");
        }
        if (h.hcr_read(GHCI_CPFW_MBOX(3)) == 0xCAFE0006u) break;
        h.step();
        if (h.assert_failed || h.saw_fault) { *err = "irq_no_nest fault/assert"; return false; }
    }
    if (h.top.mon_reg_x27 != 1u || h.top.mon_reg_x26 != 312u || wfi_nop_hits != 2u || no_nest_cycs < 10u) {
        char buf[160];
        std::snprintf(buf, sizeof(buf), "irq_no_nest/wfi mismatch x27=%u x26=%u wfi_nop=%llu no_nest=%llu",
                      h.top.mon_reg_x27, h.top.mon_reg_x26,
                      (unsigned long long)wfi_nop_hits, (unsigned long long)no_nest_cycs);
        *err = buf; return false;
    }
    return true;
}

// =========================================================================
// Seq 6: UOP_SELF -> UOP -> UOP_LAST -> UOP
// =========================================================================
static bool test_uop_self(Harness& h, std::string* err) {
    h.reg_seq("seq_uop_self");
    Asm a;
    a.emit(LUI(31, WIN_BASE));
    a.emit(LW(1, 31, W_PKT_INFO));   // take packet -> pkt_slot = 9
    a.emit(ADDI(2, 0, 1));
    a.emit(SW(2, 31, W_UOP_SELF));   // back-to-back UOP_SELF -> UOP!
    a.li(3, 0xAAAA0001u);
    a.emit(SW(3, 31, W_UOP));
    a.li(3, 0xAAAA0002u);
    a.emit(SW(3, 31, W_UOP_LAST));
    a.li(3, 0xAAAA0003u);
    a.emit(SW(3, 31, W_UOP_LAST));
    a.emit(SW(0, 31, W_DONE));
    a.emit_done_loop(0xCAFE0007u);

    if (!h.load_image(a.words, {0}, false)) { *err = "uop_self load failed"; return false; }
    h.top.v_valid = 1;
    h.top.v_tag = 0x33;
    h.top.tb_v_slot = 9;
    h.top.fw_ready = 1;
    h.hcr_write(GHCI_CPFW_CTRL, 2u);
    if (!h.wait_mbox3(0xCAFE0007u, 1500)) { *err = "uop_self timeout"; return false; }
    for (int i = 0; i < 20; ++i) h.step();
    if (h.uops.size() != 3 ||
        h.uops[0].data != 0xAAAA0001u || h.uops[0].side != ((1u << 6) | 9u) || h.uops[0].last ||
        h.uops[1].data != 0xAAAA0002u || h.uops[1].side != ((1u << 6) | 9u) || !h.uops[1].last ||
        h.uops[2].data != 0xAAAA0003u || h.uops[2].side != 9u || !h.uops[2].last) {
        *err = "uop_self side/data/last mismatch"; return false;
    }
    h.hit_seq("seq_uop_self", "fw_side={1,9},{1,9},{0,9} verified");
    return true;
}

// =========================================================================
// Seq 7: Taken branch & IRQ on the exact same cycle
// =========================================================================
static bool test_branch_same_cyc_irq(Harness& h, std::string* err) {
    h.reg_seq("seq_br_taken_same_cyc_irq");
    Asm a;
    a.org(0x00); a.emit(JAL(0, 0x80));
    a.org(0x10);
    a.emit(ADDI(27, 27, 1));
    a.emit(ADDI(1, 0, 2));
    a.emit(SW(1, 31, W_IRQ)); // W1C fence_pend
    a.emit(MRET());

    a.org(0x80);
    a.emit(LUI(31, WIN_BASE));
    a.emit(ADDI(27, 0, 0));
    a.emit(ADDI(10, 0, 0));
    a.emit(ADDI(1, 0, 2));
    a.emit(SW(1, 31, W_IRQ_EN));
    a.emit(FENCE());
    // Loop of taken branches so we trigger fence_ev on the EXACT cycle x_br_taken==1!
    uint32_t loop_pc = a.pc;
    uint32_t br_pc = a.emit(BEQ(0, 0, 8));
    a.emit(ADDI(10, 10, 1000)); // WRONG PATH: must NEVER execute and NEVER be saved in mepc!
    uint32_t tgt_pc = a.emit(ADDI(2, 2, 1));
    a.emit(ADDI(3, 0, 20));
    a.emit(BNE(2, 3, static_cast<int32_t>(loop_pc - a.pc)));
    a.emit_done_loop(0xCAFE0008u);
    (void)br_pc;

    if (!h.load_image(a.words, {0})) { *err = "br_irq load failed"; return false; }

    bool fired = false;
    bool hit_same_cyc = false;
    uint64_t overlap_cyc = 0;
    for (int i = 0; i < 2000; ++i) {
        h.top.fence_ev = 0;
        // Inject fence_ev 1 cycle before x_br_taken (or on the cycle BEQ is in D!) so irq_r==1 on x_br_taken cycle!
        if (!fired && h.top.mon_d_issue && h.top.mon_d_pc == br_pc) {
            h.top.fence_ev = 1; // sets fence_pend on next cycle -> irq=1 on next cycle, irq_r=1 one cycle later
            // Actually fence_ev at D-issue sets fence_pend at end of D-issue -> irq=1 at X -> irq_r=1 at M1.
            // To have irq_r==1 ON the X cycle of BEQ, fire fence_ev when loop_pc is 2 cycles earlier!
            fired = true;
        }
        // Better: fire fence_ev continuously on second iteration when d_pc == tgt_pc (2 cycles before next BEQ's X!)
        if (h.top.mon_x_br_taken && h.top.mon_core_irq) {
            hit_same_cyc = true;
            overlap_cyc = h.cyc;
        }
        if (h.top.mon_d_take_irq) {
            if (h.top.mon_d_pc == br_pc + 4u) {
                *err = "WRONG PATH PC saved into mepc on taken branch + IRQ!";
                return false;
            }
            if (hit_same_cyc && h.top.mon_d_pc == tgt_pc) {
                char buf[128];
                std::snprintf(buf, sizeof(buf), "x_br_taken & irq@cyc=%llu, mepc=0x%x (target)",
                              (unsigned long long)overlap_cyc, tgt_pc);
                h.hit_seq("seq_br_taken_same_cyc_irq", buf);
            }
        }
        if (h.hcr_read(GHCI_CPFW_MBOX(3)) == 0xCAFE0008u) break;
        h.step();
        if (h.assert_failed || h.saw_fault) { *err = "br_irq fault/assert"; return false; }
    }
    if (h.top.mon_reg_x10 != 0u || h.top.mon_reg_x27 != 1u) {
        *err = "br_irq wrong path executed or IRQ missed"; return false;
    }
    // Also do an explicit cycle-exact pulse right before BEQ enters X if not already hit on same cycle
    if (h.records["seq_br_taken_same_cyc_irq"].hits == 0) {
        if (!h.load_image(a.words, {0})) { *err = "br_irq reload failed"; return false; }
        bool pulsed = false;
        for (int i = 0; i < 2000; ++i) {
            h.top.fence_ev = 0;
            // When BEQ is in F2 (3 cycles after previous BNE or when BNE is in D -> BEQ is 2 cycles away):
            if (!pulsed && h.top.mon_d_valid && h.top.mon_d_pc == tgt_pc + 4u) {
                h.top.fence_ev = 1; // sets fence_pend -> irq=1 -> irq_r=1 right as BEQ is in X!
                pulsed = true;
            }
            if (h.top.mon_x_br_taken && h.top.mon_core_irq) {
                hit_same_cyc = true;
                overlap_cyc = h.cyc;
            }
            if (h.top.mon_d_take_irq) {
                if (h.top.mon_d_pc == br_pc + 4u) {
                    *err = "WRONG PATH PC saved into mepc!"; return false;
                }
                if (hit_same_cyc && h.top.mon_d_pc == tgt_pc) {
                    char buf[128];
                    std::snprintf(buf, sizeof(buf), "x_br_taken & irq@cyc=%llu, mepc=0x%x",
                                  (unsigned long long)overlap_cyc, tgt_pc);
                    h.hit_seq("seq_br_taken_same_cyc_irq", buf);
                }
            }
            if (h.hcr_read(GHCI_CPFW_MBOX(3)) == 0xCAFE0008u) break;
            h.step();
        }
    }
    return true;
}

// =========================================================================
// Seq 8 & 9: lw PKT_INFO -> mret, and sw IRQ_EN = 0 + 3 insts
// =========================================================================
static bool test_pkt_info_mret_and_irq_en_0(Harness& h, std::string* err) {
    h.reg_seq("seq_lw_pkt_info_mret");
    h.reg_seq("seq_sw_irq_en_0_3inst");

    // Test 8: lw PKT_INFO immediately followed by mret!
    {
        Asm a;
        a.org(0x00); a.emit(JAL(0, 0x80));
        a.org(0x10);
        a.emit(ADDI(27, 27, 1));
        a.emit(LW(26, 31, W_PKT_INFO)); // clears packet IRQ
        a.emit(MRET());                 // IMMEDIATELY after lw PKT_INFO!

        a.org(0x80);
        a.emit(LUI(31, WIN_BASE));
        a.emit(ADDI(27, 0, 0));
        a.emit(ADDI(1, 0, 1));
        a.emit(SW(1, 31, W_IRQ_EN));    // enable packet IRQ
        a.emit(WFI());
        a.emit(ADDI(2, 0, 1));
        a.emit(ADDI(2, 2, 2));
        a.emit(ADDI(2, 2, 4));
        a.emit_done_loop(0xCAFE0009u);

        if (!h.load_image(a.words, {0})) { *err = "pkt_mret load failed"; return false; }
        for (int i = 0; i < 40; ++i) h.step();
        h.top.v_valid = 1;
        h.top.v_tag = 0x55;
        if (!h.wait_mbox3(0xCAFE0009u, 1500)) { *err = "pkt_mret timeout"; return false; }
        if (h.top.mon_reg_x27 != 1u || h.top.mon_reg_x26 != 0x80000055u || h.top.mon_reg_x2 != 7u) {
            char buf[160];
            std::snprintf(buf, sizeof(buf), "pkt_mret mismatch x27=%u x26=%08x x2=%u",
                          h.top.mon_reg_x27, h.top.mon_reg_x26, h.top.mon_reg_x2);
            *err = buf; return false;
        }
        h.hit_seq("seq_lw_pkt_info_mret", "lw PKT_INFO -> mret exited with 1 IRQ entry, no re-entry");
    }

    // Test 9: sw IRQ_EN = 0 followed by 3 instructions while IRQ becomes active!
    {
        Asm a;
        a.org(0x00); a.emit(JAL(0, 0x80));
        a.org(0x10);
        a.emit(ADDI(27, 27, 1)); // MUST NOT BE ENTERED!
        a.emit(SW(0, 31, W_IRQ_EN));
        a.emit(MRET());

        a.org(0x80);
        a.emit(LUI(31, WIN_BASE));
        a.emit(ADDI(27, 0, 0));
        a.emit(ADDI(1, 0, 2));
        a.emit(SW(1, 31, W_IRQ_EN));    // enable fence_ev irq
        a.emit(FENCE());
        uint32_t sw_pc = a.emit(SW(0, 31, W_IRQ_EN)); // disable IRQ!
        a.emit(ADDI(2, 0, 10));         // inst 1 after sw IRQ_EN = 0
        a.emit(ADDI(3, 2, 20));         // inst 2 after sw IRQ_EN = 0
        a.emit(ADDI(4, 3, 30));         // inst 3 after sw IRQ_EN = 0
        a.emit_done_loop(0xCAFE000Au);

        if (!h.load_image(a.words, {0})) { *err = "irq_en_0 load failed"; return false; }
        bool injected = false;
        uint64_t inj_cyc = 0;
        for (int i = 0; i < 1500; ++i) {
            h.top.fence_ev = 0;
            // Assert fence_ev right as sw IRQ_EN = 0 enters X!
            if (!injected && h.top.mon_d_issue && h.top.mon_d_pc == sw_pc) {
                h.top.fence_ev = 1;
                injected = true;
                inj_cyc = h.cyc;
            }
            if (h.hcr_read(GHCI_CPFW_MBOX(3)) == 0xCAFE000Au) break;
            h.step();
            if (h.assert_failed || h.saw_fault) { *err = "irq_en_0 fault/assert"; return false; }
        }
        if (!injected || h.top.mon_reg_x27 != 0u || h.top.mon_reg_x4 != 60u) {
            char buf[160];
            std::snprintf(buf, sizeof(buf), "irq_en_0 mismatch inj=%d x27=%u x4=%u",
                          injected ? 1 : 0, h.top.mon_reg_x27, h.top.mon_reg_x4);
            *err = buf; return false;
        }
        char buf[128];
        std::snprintf(buf, sizeof(buf), "fence_ev@cyc=%llu suppressed by in-flight sw IRQ_EN=0",
                      (unsigned long long)inj_cyc);
        h.hit_seq("seq_sw_irq_en_0_3inst", buf);
    }
    return true;
}

// =========================================================================
// Seq 11: Window load immediately before MUL and DIV
// =========================================================================
static bool test_win_ld_mul_div(Harness& h, std::string* err) {
    h.reg_seq("seq_win_ld_mul");
    h.reg_seq("seq_win_ld_div");

    Asm a;
    a.emit(LUI(31, WIN_BASE));
    a.emit(ADDI(1, 0, 13));
    a.emit(ADDI(2, 0, 7));
    a.emit(ADDI(3, 0, 100));
    a.emit(FENCE());

    // Window load immediately followed by independent MUL (MUL sits in X while win load stalls M1!)
    a.emit(LW(4, 31, W_FENCE_LAST));
    a.emit(MUL(5, 1, 2)); // 91
    a.emit(ADD(6, 4, 5));

    // Window load immediately followed by independent DIV (DIV sits in X while win load stalls M1!)
    a.emit(LW(7, 31, W_FENCE_LAST));
    a.emit(DIV(8, 3, 2)); // 14
    a.emit(ADD(9, 7, 8));
    a.emit_done_loop(0xCAFE000Bu);

    if (!h.load_image(a.words, {0})) { *err = "win_ld_mul_div load failed"; return false; }
    int md_starts = 0;
    bool saw_stall_before_mul = false, saw_stall_before_div = false;
    for (int i = 0; i < 2000; ++i) {
        if (h.top.mon_m1_win_ld_stall && h.top.mon_x_valid) {
            if (md_starts == 0) saw_stall_before_mul = true;
            if (md_starts == 1) saw_stall_before_div = true;
        }
        if (h.top.mon_md_start) {
            md_starts++;
            if (md_starts == 1 && saw_stall_before_mul) h.hit_seq("seq_win_ld_mul", "MUL held during win_ld stall then started once");
            if (md_starts == 2 && saw_stall_before_div) h.hit_seq("seq_win_ld_div", "DIV held during win_ld stall then started once");
        }
        if (h.hcr_read(GHCI_CPFW_MBOX(3)) == 0xCAFE000Bu) break;
        h.step();
        if (h.assert_failed || h.saw_fault) { *err = "win_ld_mul_div assert: " + h.assert_msg; return false; }
    }
    if (md_starts != 2 || h.top.mon_reg_x5 != 91u || h.top.mon_reg_x8 != 14u ||
        h.top.mon_reg_x6 != (0x0FE01234u + 91u) || h.top.mon_reg_x9 != (0x0FE01234u + 14u)) {
        *err = "win_ld_mul_div result or start count mismatch"; return false;
    }
    return true;
}

// =========================================================================
// Seq 12: Branch taken + fetch return during window load stall
// =========================================================================
static bool test_branch_win_ld_fetch_return(Harness& h, std::string* err) {
    h.reg_seq("seq_br_win_ld_fetch_ret");

    Asm a;
    a.emit(LUI(31, WIN_BASE));
    a.emit(ADDI(1, 0, 0));
    a.emit(ADDI(2, 0, 0));
    // Fill 17 UOPs so the next window load stalls in M1 for >=5 cycles (UOP full + 2-cyc load stall),
    // guaranteeing that the taken branch in X redirects AND target fetch returns (r_v==1) WHILE m1_stall==1!
    for (int k = 0; k < 17; ++k) {
        a.emit(ADDI(3, 0, k));
        a.emit(SW(3, 31, W_UOP));
    }
    a.emit(LW(4, 31, W_FENCE_LAST)); // stalls in M1 (UOP full + 2-cyc load)
    a.emit(BEQ(0, 0, 12));           // in X during M1 stall -> redirects immediately, x_redir_done=1!
    a.emit(ADDI(1, 1, 999));         // wrong path 1 (squashed)
    a.emit(ADDI(1, 1, 999));         // wrong path 2 (squashed)
    a.emit(ADDI(2, 2, 0x123));       // target 1 (MUST NOT be lost!)
    a.emit(ADDI(2, 2, 0x456));       // target 2
    a.emit_done_loop(0xCAFE000Cu);

    if (!h.load_image(a.words, {0}, false)) { *err = "br_win_ld load failed"; return false; }
    h.top.fw_ready = 0;
    h.hcr_write(GHCI_CPFW_CTRL, 2u);

    int stall_cnt = 0;
    bool saw_fetch_return_during_stall = false;
    for (int i = 0; i < 2000; ++i) {
        h.top.fw_ready = 0;
        if (h.top.mon_m1_win_uop_stall) {
            stall_cnt++;
            if (stall_cnt >= 10) h.top.fw_ready = 1;
        } else if (stall_cnt >= 10) {
            h.top.fw_ready = 1;
        }
        // Detect exact target overlap: fetch returns (r_v=1) while m1_stall=1 and x_redir_done=1!
        if (h.top.mon_m1_stall && h.top.mon_x_redir_done && h.top.mon_fetch_r_v) {
            saw_fetch_return_during_stall = true;
            char buf[128];
            std::snprintf(buf, sizeof(buf), "r_v=1 while m1_stall=1 & x_redir_done=1 @cyc=%llu",
                          (unsigned long long)h.cyc);
            h.hit_seq("seq_br_win_ld_fetch_ret", buf);
        }
        if (h.hcr_read(GHCI_CPFW_MBOX(3)) == 0xCAFE000Cu) break;
        h.step();
        if (h.assert_failed || h.saw_fault) { *err = "br_win_ld fault/assert"; return false; }
    }
    h.top.fw_ready = 1;
    if (!saw_fetch_return_during_stall || h.top.mon_reg_x1 != 0u || h.top.mon_reg_x2 != 0x579u ||
        h.top.mon_reg_x4 != 0x0FE01234u) {
        char buf[160];
        std::snprintf(buf, sizeof(buf), "br_win_ld mismatch overlap=%d x1=%u x2=%x x4=%08x",
                      saw_fetch_return_during_stall ? 1 : 0, h.top.mon_reg_x1, h.top.mon_reg_x2, h.top.mon_reg_x4);
        *err = buf; return false;
    }
    return true;
}

// =========================================================================
// Reload stale-fetch test, PC-out+IRQ test, and fault priority checks
// =========================================================================
static bool test_reload_pcout_and_faults(Harness& h, std::string* err) {
    h.reg_seq("seq_reload_no_stale_d");
    h.reg_seq("seq_pc_out_irq");
    h.reg_seq("seq_fault_mis_jal_jalr_unmap");

    // 1. Reload test: Image 1 has trap/poison at PC=0 (sets MBOX0=0xBAD1 and spins).
    //    Stop core, reload Image 2 (sets MBOX0=0x600D and MBOX3=0xCAFE000D).
    //    Verify Image 1's instruction at PC=0 is NEVER seen in D after core_rst releases!
    {
        Asm img1;
        img1.emit(LUI(31, WIN_BASE));
        img1.li(1, 0x0000BAD1u);
        img1.emit(SW(1, 31, W_MBOX0));
        img1.emit(JAL(0, 0));

        Asm img2;
        img2.emit(LUI(31, WIN_BASE));
        img2.li(1, 0x0000600Du);
        img2.emit(SW(1, 31, W_MBOX0));
        img2.emit_done_loop(0xCAFE000Du);

        if (!h.load_image(img1.words, {0})) { *err = "reload img1 failed"; return false; }
        for (int i = 0; i < 60; ++i) h.step();
        if (h.hcr_read(GHCI_CPFW_MBOX(0)) != 0x0000BAD1u) { *err = "img1 did not run"; return false; }

        // Reload without full CP reset!
        h.hcr_write(GHCI_CPFW_MBOX(0), 0);
        if (!h.load_image(img2.words, {0}, true, false)) { *err = "reload img2 failed"; return false; }
        // Confirm first valid D instruction after reload is img2[0] (and img1[1] never appears)
        bool saw_first_d = false;
        for (int i = 0; i < 1000; ++i) {
            if (!saw_first_d && h.top.mon_core_rst && h.top.mon_d_valid) {
                saw_first_d = true;
                if (h.top.mon_d_pc != 0u || h.top.mon_d_inst != img2.words[0]) {
                    *err = "stale instruction appeared in D after CPFW_CTRL.LOAD!";
                    return false;
                }
                h.hit_seq("seq_reload_no_stale_d", "first D after LOAD is fresh img2[0], no stale word");
            }
            if (h.hcr_read(GHCI_CPFW_MBOX(3)) == 0xCAFE000Du) break;
            h.step();
        }
        if (h.hcr_read(GHCI_CPFW_MBOX(0)) != 0x0000600Du || h.hcr_read(GHCI_CPFW_MBOX(3)) != 0xCAFE000Du) {
            *err = "reload img2 did not complete cleanly"; return false;
        }
    }

    // 2. PC out of range + IRQ: Put WFI at IMEM[0] (wrapped alias of 0x0002_0000!).
    //    Wait: 0x0000_0000 is boot; put WFI at IMEM[0x100/4] and jump to 0x0002_0100!
    //    When IRQ is taken at PC = 0x0002_0100, mepc MUST be 0x0002_0100 (NOT 0x0002_0104!),
    //    and upon mret it MUST fault with mcause=1 at 0x0002_0100!
    {
        Asm a;
        a.org(0x00); a.emit(JAL(0, 0x80));
        a.org(0x10);
        a.emit(ADDI(27, 27, 1));
        a.emit(ADDI(1, 0, 2));
        a.emit(SW(1, 31, W_IRQ));
        a.emit(MRET());
        a.org(0x80);
        a.emit(LUI(31, WIN_BASE));
        a.emit(ADDI(27, 0, 0));
        a.emit(ADDI(1, 0, 2));
        a.emit(SW(1, 31, W_IRQ_EN));
        a.li(2, 0x00020100u);
        a.emit(FENCE());
        uint32_t jr_pc = a.emit(JALR(0, 2, 0)); // jumps to 0x0002_0100 (wraps to 0x100 = WFI!)
        a.org(0x100);
        a.emit(WFI()); // wrapped word at 0x0002_0100 is WFI! Must NOT be treated as WFI!

        if (!h.load_image(a.words, {0})) { *err = "pc_out_irq load failed"; return false; }
        bool pulsed = false, took_pcout_irq = false;
        uint32_t captured_mepc = 0;
        for (int i = 0; i < 1000; ++i) {
            h.top.fence_ev = 0;
            if (!pulsed && h.top.mon_d_issue && h.top.mon_d_pc == jr_pc) {
                h.top.fence_ev = 1;
                pulsed = true;
            }
            if (h.top.mon_d_take_irq && h.top.mon_d_pc == 0x00020100u) {
                took_pcout_irq = true;
            }
            if (took_pcout_irq && h.top.mon_core_in_irq && captured_mepc == 0u) {
                captured_mepc = h.top.mon_core_mepc;
            }
            if (h.saw_fault) break;
            h.step();
        }
        if (!took_pcout_irq || !h.saw_fault || h.last_fault_addr != 0x00020100u ||
            h.last_fault_cause != 1u || captured_mepc != 0x00020100u) {
            char buf[200];
            std::snprintf(buf, sizeof(buf),
                          "pc_out_irq mismatch took=%d fault=%d fpc=%08x cause=%u mepc=%08x",
                          took_pcout_irq ? 1 : 0, h.saw_fault ? 1 : 0,
                          h.last_fault_addr, h.last_fault_cause, captured_mepc);
            *err = buf; return false;
        }
        h.hit_seq("seq_pc_out_irq", "IRQ at 0x20100 saved mepc=0x20100 (ignored wrapped WFI), mret->fault cause=1");
    }

    // 3. Misaligned JAL/JALR do NOT write rd, plus unmapped 5/7 & misaligned+unmapped 4/6
    {
        struct FCase { const char* tag; uint32_t insn; uint32_t base_r2; uint8_t want_cause; bool chk_x5; };
        std::vector<FCase> fcases = {
            {"mis_jal",        JAL(5, 6),          0,           0, true},
            {"mis_jalr",       JALR(5, 2, 2),      0x00000100u, 0, true},
            {"unmap_ld",       LW(5, 2, 0),        0x00030000u, 5, true},
            {"unmap_st",       SW(5, 2, 0),        0xF0000100u, 7, false},
            {"mis_unmap_ld",   LW(5, 2, 2),        0xF0000100u, 4, true},
            {"mis_unmap_st",   SW(5, 2, 2),        0x00030000u, 6, false},
        };
        for (const auto& fc : fcases) {
            Asm a;
            a.emit(LUI(31, WIN_BASE));
            a.li(5, 0x12345678u);
            a.emit(ADDI(6, 0, 0));
            a.li(2, fc.base_r2);
            a.emit(FENCE());
            uint32_t fpc = a.emit(fc.insn);
            a.emit(SW(5, 31, W_MBOX3)); // poison immediately behind fault: must never write
            a.emit(ADDI(6, 0, 0x777));  // trailing ALU: must never write x6
            if (!h.load_image(a.words, {0})) { *err = "fault detail load failed"; return false; }
            for (int i = 0; i < 400 && !h.saw_fault; ++i) h.step();
            for (int i = 0; i < 20; ++i) h.step();
            if (!h.saw_fault || h.last_fault_addr != fpc || h.last_fault_cause != fc.want_cause) {
                char buf[160];
                std::snprintf(buf, sizeof(buf), "fault %s: saw=%d pc=%08x/%08x cause=%u/%u",
                              fc.tag, h.saw_fault ? 1 : 0, h.last_fault_addr, fpc,
                              h.last_fault_cause, fc.want_cause);
                *err = buf; return false;
            }
            if (h.hcr_read(GHCI_CPFW_MBOX(3)) != 0u || h.top.mon_reg_x6 != 0u) {
                char buf[160];
                std::snprintf(buf, sizeof(buf), "fault %s leaked trailing inst mbox3=%08x x6=%08x",
                              fc.tag, h.hcr_read(GHCI_CPFW_MBOX(3)), h.top.mon_reg_x6);
                *err = buf; return false;
            }
            if (fc.chk_x5 && h.top.mon_reg_x5 != 0x12345678u) {
                char buf[128];
                std::snprintf(buf, sizeof(buf), "fault %s overwrote rd x5=%08x", fc.tag, h.top.mon_reg_x5);
                *err = buf; return false;
            }
        }
        h.hit_seq("seq_fault_mis_jal_jalr_unmap", "all 6 fault cases verified (causes 0/4/5/6/7, rd intact)");
    }
    return true;
}

} // namespace

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);
    bool require_cov = false;
    std::string only_suite;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--require-cov") == 0) require_cov = true;
        else if (std::strncmp(argv[i], "--only=", 7) == 0) only_suite = argv[i] + 7;
    }

    Harness h;
    std::string err;

    struct Suite { const char* name; bool (*fn)(Harness&, std::string*); };
    const Suite suites[] = {
        {"bubbles",               test_bubbles},
        {"park_fence",            test_park_fence},
        {"load_win_store",        test_load_win_store_variants},
        {"b2b_contracts",         test_b2b_contracts},
        {"fifo_full_uop_loads",   test_fifo_full_uop_loads},
        {"irq_no_nest_wfi",       test_irq_no_nest_and_wfi},
        {"uop_self",              test_uop_self},
        {"branch_same_cyc_irq",   test_branch_same_cyc_irq},
        {"pkt_info_mret_irq_en0", test_pkt_info_mret_and_irq_en_0},
        {"win_ld_mul_div",        test_win_ld_mul_div},
        {"branch_win_ld_fetch",   test_branch_win_ld_fetch_return},
        {"reload_pcout_faults",   test_reload_pcout_and_faults},
    };

    for (const auto& s : suites) {
        if (!only_suite.empty() && only_suite != s.name) {
            h.reg_seq(std::string("skipped_") + s.name);
            continue;
        }
        if (!s.fn(h, &err)) {
            std::printf("FAIL rv32_directed.%s: %s\n", s.name, err.c_str());
            return 1;
        }
        std::printf("PASS rv32_directed.%s\n", s.name);
    }

    int zeros = 0;
    std::printf("DIRECTED_TABLE_BEGIN\n");
    for (const auto& kv : h.records) {
        const auto& r = kv.second;
        std::printf("  %-30s hits=%-4llu first_cyc=%-8llu detail=%s\n",
                    r.name.c_str(), (unsigned long long)r.hits,
                    (unsigned long long)r.first_cyc, r.detail.c_str());
        if (r.hits == 0) zeros++;
    }
    std::printf("DIRECTED_TABLE_END\n");
    std::printf("info: directed_total=%zu directed_zeros=%d total_cycles=%llu\n",
                h.records.size(), zeros, (unsigned long long)h.cyc);

    if (zeros > 0 && require_cov) {
        std::printf("FAIL rv32_directed (%d sequences had 0 hits)\n", zeros);
        return 1;
    }
    std::printf("PASS rv32_directed\n");
    return 0;
}
