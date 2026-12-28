// Amaterrace GPU
// Copyright (C) 2026 Awe Morris
// SPDX-License-Identifier: Zlib

// RV32IM + CP architectural ISS model and stage-agnostic lockstep checker.

#ifndef RV32_ISS_H
#define RV32_ISS_H

#include <cstdint>
#include <deque>
#include <string>
#include <vector>

namespace rv32 {

static constexpr uint32_t IMEM_WORDS = 32768u;
static constexpr uint32_t IMEM_BYTES = IMEM_WORDS * 4u;
static constexpr uint32_t DMEM_BASE  = 0x00020000u;
static constexpr uint32_t DMEM_BYTES = 65536u;
static constexpr uint32_t WIN_BASE   = 0xF0000000u;
static constexpr uint32_t WIN_MASK   = 0xFFFFFF00u;
static constexpr uint32_t IRQ_VECTOR = 0x00000010u;

static constexpr uint32_t INSN_MRET  = 0x30200073u;
static constexpr uint32_t INSN_WFI   = 0x10500073u;

enum FaultCause : uint8_t {
    CAUSE_MIS_JUMP      = 0,
    CAUSE_PC_OUT        = 1,
    CAUSE_ILLEGAL       = 2,
    CAUSE_MIS_LOAD      = 4,
    CAUSE_UNMAPPED_LOAD = 5,
    CAUSE_MIS_STORE     = 6,
    CAUSE_UNMAPPED_STORE = 7,
    CAUSE_IRQ           = 11
};

// Stage-agnostic retired-instruction event produced by any RV32IM core adapter.
struct RetireEvent {
    bool     valid        = false;
    bool     is_irq_entry = false;
    uint32_t pc           = 0;
    uint32_t inst         = 0;
    bool     rd_we        = false;
    uint8_t  rd           = 0;
    uint32_t rd_val       = 0;
    bool     mem_valid    = false;
    bool     mem_write    = false;
    uint32_t mem_addr     = 0;
    uint32_t mem_wdata    = 0;
    uint8_t  mem_be       = 0;
    uint8_t  mem_size     = 0; // 0: byte, 1: half, 2: word
    uint32_t mem_rdata    = 0;
    bool     fault        = false;
    uint8_t  fault_cause  = 0;
    uint64_t cycle        = 0;
};

// Recorded chronological window bus access (0xF000_00xx).
struct WinBusOp {
    bool     write = false;
    uint32_t addr  = 0;
    uint32_t wdata = 0;
    uint8_t  be    = 0;
    uint32_t rdata = 0;
    uint64_t cycle = 0;
};

// Expected UOP FIFO entry pushed by window writes to UOP / UOP_LAST.
struct UopEntry {
    uint32_t data = 0;
    bool     last = false;
};

struct StepResult {
    bool     rd_we       = false;
    uint8_t  rd          = 0;
    uint32_t rd_val      = 0;
    bool     mem_valid   = false;
    bool     mem_write   = false;
    bool     mem_is_win  = false;
    bool     mem_unmap   = false;
    uint32_t mem_addr    = 0;
    uint32_t mem_wdata   = 0;
    uint8_t  mem_be      = 0;
    uint8_t  mem_size    = 0;
    bool     fault       = false;
    uint8_t  fault_cause = 0;
    bool     branch_taken = false;
    uint32_t next_pc     = 0;
};

class Rv32Iss {
public:
    Rv32Iss();

    void reset(uint32_t reset_pc = 0);
    void load_imem(const std::vector<uint32_t>& words);
    void load_dmem(const std::vector<uint32_t>& words);
    void dma_write_dmem_word(uint32_t byte_off, uint32_t word);
    uint32_t read_dmem_word(uint32_t byte_off) const;

    // Configure whether unmapped data accesses fault (false for current atg_cpu_win).
    void set_unmapped_fault(bool en) { unmapped_fault_ = en; }

    // Execute one instruction at current PC.  If the instruction reads the
    // window region, win_rdata supplies the 32-bit word returned by the window.
    StepResult step(uint32_t win_rdata, bool* used_win_bus = nullptr);

    // Take an interrupt instead of retiring the instruction at current PC.
    // Returns false if already in_irq (illegal nested interrupt).
    bool take_irq(uint32_t* saved_mepc = nullptr, bool* was_wfi = nullptr);

    uint32_t pc() const { return pc_; }
    uint32_t reg(uint8_t r) const { return (r < 32) ? x_[r] : 0; }
    uint32_t mepc() const { return mepc_; }
    bool     in_irq() const { return in_irq_; }
    bool     faulted() const { return faulted_; }
    uint8_t  mcause() const { return mcause_; }
    uint32_t fetch_word(uint32_t addr) const { return imem_[(addr >> 2) & (IMEM_WORDS - 1u)]; }

private:
    uint32_t pc_      = 0;
    uint32_t x_[32]   = {};
    uint32_t mepc_    = 0;
    bool     in_irq_  = false;
    bool     faulted_ = false;
    uint8_t  mcause_  = 0;
    bool     unmapped_fault_ = false;

    std::vector<uint32_t> imem_;
    std::vector<uint8_t>  dmem_;
};

// Coverage counters for every instruction class, hazard pair, fault, and overlay.
struct CovCounters {
    // Instruction families
    uint64_t alu_lui = 0, alu_auipc = 0, alu_imm = 0, alu_op = 0;
    uint64_t ld_lb = 0, ld_lh = 0, ld_lw = 0, ld_lbu = 0, ld_lhu = 0;
    uint64_t st_sb = 0, st_sh = 0, st_sw = 0;
    uint64_t br_taken = 0, br_not_taken = 0;
    uint64_t br_beq = 0, br_bne = 0, br_blt = 0, br_bge = 0, br_bltu = 0, br_bgeu = 0;
    uint64_t jal = 0, jalr = 0;
    uint64_t mul = 0, mulh = 0, mulhsu = 0, mulhu = 0;
    uint64_t div_op = 0, divu = 0, rem = 0, remu = 0;
    uint64_t div_by_zero = 0, div_overflow = 0;
    uint64_t fence = 0, fence_i = 0, mret = 0, wfi_irq = 0;

    // Hazard / back-to-back dependency pairs
    uint64_t alu_use_d1 = 0;
    uint64_t load_use_d1 = 0;
    uint64_t load_use_d2 = 0;
    uint64_t post_br_taken = 0;
    uint64_t post_br_not_taken = 0;
    uint64_t post_jal = 0;
    uint64_t post_jalr = 0;
    uint64_t st_ld_same_byte = 0;
    uint64_t st_ld_same_half = 0;
    uint64_t st_ld_same_word = 0;
    uint64_t post_mul_use = 0;
    uint64_t post_div_use = 0;
    uint64_t x0_write_read = 0;

    // Memory / address / fault categories
    uint64_t unmapped_load = 0;
    uint64_t unmapped_store = 0;
    uint64_t fault_mis_load = 0;
    uint64_t fault_mis_store = 0;
    uint64_t fault_mis_jump = 0;
    uint64_t fault_pc_out = 0;
    uint64_t fault_illegal = 0;

    // Window / async overlay categories
    uint64_t win_read = 0;
    uint64_t win_write = 0;
    uint64_t uop_push = 0;
    uint64_t uop_full_stall = 0;
    uint64_t dma_overlap_read = 0;
    uint64_t dma_overlap_write = 0;
    uint64_t stop_resume = 0;
    uint64_t irq_normal = 0;
    uint64_t irq_nested_suppressed = 0;

    void print_table() const;
    int  count_zeros(std::vector<std::string>* zero_names = nullptr) const;
};

// Lockstep checker comparing a DUT's RetireEvent stream + window bus log + UOP drain
// against Rv32Iss, independent of pipeline depth.
class LockstepChecker {
public:
    LockstepChecker(Rv32Iss& iss, CovCounters& cov);

    void reset_tracking();
    void observe_win_bus(const WinBusOp& op);
    bool observe_uop_drain(uint32_t data, bool last, std::string* err);
    bool check_event(const RetireEvent& ev, std::string* err);
    bool check_end_of_run(std::string* err) const;

    uint64_t retired() const { return retired_; }
    uint64_t irq_entries() const { return irq_entries_; }
    uint64_t faults() const { return faults_; }
    size_t   pending_win_ops() const { return win_q_.size(); }
    size_t   pending_uops() const { return uop_exp_q_.size() + uop_got_q_.size(); }

private:
    Rv32Iss&     iss_;
    CovCounters& cov_;
    std::deque<WinBusOp> win_q_;
    std::deque<UopEntry> uop_exp_q_;
    std::deque<UopEntry> uop_got_q_;

    bool match_uop_queues(std::string* err);

    uint64_t retired_     = 0;
    uint64_t irq_entries_ = 0;
    uint64_t faults_      = 0;

    // History for back-to-back hazard coverage tracking (last 2 retired insts).
    struct PrevInfo {
        bool     valid = false;
        bool     is_alu = false;
        bool     is_load = false;
        bool     is_store = false;
        bool     is_mul = false;
        bool     is_div = false;
        bool     is_branch = false;
        bool     br_taken = false;
        bool     is_jal = false;
        bool     is_jalr = false;
        bool     wrote_x0 = false;
        uint8_t  rd = 0;
        uint32_t mem_addr = 0;
        uint8_t  mem_size = 0;
    };
    PrevInfo prev1_, prev2_;

    void update_coverage(uint32_t inst, const StepResult& sr, bool was_irq_wfi);
};

} // namespace rv32

#endif // RV32_ISS_H
