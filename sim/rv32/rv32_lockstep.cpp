// Amaterrace GPU
// Copyright (C) 2026 Awe Morris
// SPDX-License-Identifier: Zlib

// Lockstep driver running randomized RV32IM stress programs (>=10M instructions)
// and all fault programs against Rv32Iss (set_unmapped_fault(true)) via the
// stage-agnostic RetireEvent interface, overlaying random stop/resume,
// interrupts, WFI, UOP_FIFO full stalls, and concurrent AMB DMA transfers,
// while checking all pipeline invariant assertions on every cycle.

#include <array>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <random>
#include <string>
#include <vector>

#include "Vrv32_core_wrap.h"
#include "verilated.h"

#include "rv32_gen.h"
#include "rv32_iss.h"

namespace {

static constexpr uint32_t AMB_BASE_LINE = 0x00400000u >> 5;
static constexpr uint32_t AMB_LINES     = 256u;

struct AmbPending {
    bool     write = false;
    uint32_t line  = 0;
    uint8_t  tag   = 0;
    int      delay = 0;
};

struct AssertStats {
    uint64_t hits_st_late_w     = 0;
    uint64_t hits_md_start      = 0;
    uint64_t hits_win_ld_stall  = 0;
    uint64_t hits_proviso_stall = 0;
};

struct DutSim {
    Vrv32_core_wrap top;
    uint64_t cycle = 0;
    std::array<std::array<uint32_t, 8>, AMB_LINES> amb_mem;
    std::deque<AmbPending> amb_q;

    DutSim() {
        for (uint32_t l = 0; l < AMB_LINES; ++l) {
            for (uint32_t w = 0; w < 8; ++w) {
                amb_mem[l][w] = 0x5A000000u ^ (l << 12) ^ (w * 0x01010103u);
            }
        }
    }

    void init_signals() {
        top.clk = 0;
        top.rst_n = 0;
        top.mem_rst_n = 0;
        top.run = 0;
        top.tb_ld_en = 0;
        top.tb_ld_we = 0;
        top.tb_ld_imem = 0;
        top.tb_ld_addr = 0;
        top.tb_ld_wdata = 0;
        top.tb_st_we = 0;
        top.tb_st_idx = 0;
        top.tb_st_wdata = 0;
        top.v_valid = 0;
        top.v_addr = 0x00400000u;
        top.v_dwords = 8;
        top.v_tag = 0x2A;
        top.v_hdr = 0x12345678u;
        top.bind_epoch = 0xCAFE0001u;
        top.fw_ready = 1;
        top.fence_last = 0xA55A0F0Fu;
        top.fence_ev = 0;
        top.halt_req = 0;
        top.req_ready = 1;
        top.rsp_valid = 0;
        top.rsp_write = 0;
        top.rsp_tag = 0;
        top.rsp_error = 0;
        for (int i = 0; i < 8; ++i) top.rsp_rdata[i] = 0;
        top.eval();
    }

    void tick() {
        top.clk = 1;
        top.eval();
        top.clk = 0;
        top.eval();
        cycle++;
    }

    bool check_assertions(AssertStats& as, std::string* err) const {
        if (top.assert_st_late_stall) {
            if (err) *err = "ASSERTION FAILED: x_st_late_w store stalled in X";
            return false;
        }
        if (top.assert_w_overlap) {
            if (err) *err = "ASSERTION FAILED: two instructions overlapped in W (w_valid && md_wb)";
            return false;
        }
        if (top.assert_md_start_multi) {
            if (err) *err = "ASSERTION FAILED: md_start pulsed more than once or during stall";
            return false;
        }
        if (top.assert_wq_dbl_enter) {
            if (err) *err = "ASSERTION FAILED: single M1 window load entered wq twice";
            return false;
        }
        if (top.assert_m2_state_col) {
            if (err) *err = "ASSERTION FAILED: wq_ld_s2 collided with ld_m2_state_r";
            return false;
        }
        if (top.hit_st_late_w)     as.hits_st_late_w++;
        if (top.hit_md_start)      as.hits_md_start++;
        if (top.hit_win_ld_stall)  as.hits_win_ld_stall++;
        if (top.hit_proviso_stall) as.hits_proviso_stall++;
        return true;
    }

    void load_program(const rv32::GeneratedProgram& prog) {
        amb_q.clear();
        init_signals();
        for (int i = 0; i < 4; ++i) tick();
        top.mem_rst_n = 1;
        top.eval();

        // Seed real atg_cp_state[0..767] with deterministic words
        top.tb_st_we = 1;
        for (uint32_t i = 0; i < 768u; ++i) {
            top.tb_st_idx   = i;
            top.tb_st_wdata = 0x5A000000u ^ (i * 0x00010001u);
            tick();
        }
        top.tb_st_we = 0;

        top.tb_ld_en = 1;
        top.tb_ld_we = 1;
        top.tb_ld_imem = 1;
        for (uint32_t i = 0; i < prog.imem.size(); ++i) {
            top.tb_ld_addr = i << 2;
            top.tb_ld_wdata = prog.imem[i];
            tick();
        }
        top.tb_ld_imem = 0;
        for (uint32_t i = 0; i < prog.dmem.size(); ++i) {
            top.tb_ld_addr = i << 2;
            top.tb_ld_wdata = prog.dmem[i];
            tick();
        }
        top.tb_ld_en = 0;
        top.tb_ld_we = 0;
        tick();
        top.rst_n = 1;
        top.run = 1;
        top.eval();
    }

    void drive_amb_inputs(std::mt19937& rng) {
        top.rsp_valid = 0;
        if (!amb_q.empty()) {
            if (amb_q.front().delay <= 0) {
                AmbPending p = amb_q.front();
                amb_q.pop_front();
                top.rsp_valid = 1;
                top.rsp_write = p.write ? 1 : 0;
                top.rsp_tag   = p.tag;
                top.rsp_error = 0;
                for (int w = 0; w < 8; ++w) {
                    top.rsp_rdata[w] = amb_mem[p.line][w];
                }
            } else {
                amb_q.front().delay--;
            }
        }
        top.req_ready = ((rng() & 3u) != 0u) ? 1 : 0;
    }

    void sample_amb_req(std::mt19937& rng) {
        if (top.req_valid && top.req_ready) {
            uint32_t idx = (top.req_line >= AMB_BASE_LINE)
                               ? ((top.req_line - AMB_BASE_LINE) % AMB_LINES)
                               : (top.req_line % AMB_LINES);
            if (top.req_write) {
                for (int w = 0; w < 8; ++w) {
                    amb_mem[idx][w] = top.req_wdata[w];
                }
            }
            AmbPending p;
            p.write = (top.req_write != 0);
            p.line  = idx;
            p.tag   = top.req_tag;
            p.delay = 4 + static_cast<int>(rng() % 10u);
            amb_q.push_back(p);
        }
    }

    rv32::RetireEvent sample_retire() const {
        rv32::RetireEvent ev;
        ev.valid        = (top.ret_valid != 0);
        ev.is_irq_entry = (top.ret_irq != 0);
        ev.pc           = top.ret_pc;
        ev.inst         = top.ret_inst;
        ev.rd_we        = (top.ret_rd_we != 0);
        ev.rd           = top.ret_rd;
        ev.rd_val       = top.ret_rd_val;
        ev.mem_valid    = (top.ret_mem_v != 0);
        ev.mem_write    = (top.ret_mem_wr != 0);
        ev.mem_addr     = top.ret_mem_addr;
        ev.mem_wdata    = top.ret_mem_wdata;
        ev.mem_be       = top.ret_mem_be;
        ev.mem_size     = top.ret_mem_size;
        ev.mem_rdata    = top.ret_mem_rdata;
        ev.fault        = (top.ret_fault != 0);
        ev.fault_cause  = top.ret_fault_cause;
        ev.cycle        = cycle;
        return ev;
    }
};

static bool run_stress_session(DutSim& sim, rv32::Rv32Iss& iss, rv32::CovCounters& cov,
                               AssertStats& as, uint32_t seed, uint64_t target_insts,
                               std::string* err) {
    rv32::GeneratedProgram prog = rv32::generate_stress_program(seed, 650);
    sim.load_program(prog);
    iss.reset(0);
    iss.load_imem(prog.imem);
    iss.load_dmem(prog.dmem);

    rv32::LockstepChecker chk(iss, cov);
    chk.reset_tracking();

    std::mt19937 rng(seed ^ 0x13579BDFu);
    uint64_t start_ret = chk.retired();
    uint64_t cyc_budget = target_insts * 20u + 200000u;
    uint64_t cyc_done = 0;

    int fw_stall_cnt = 0;
    int run_stop_cnt = 0;
    int run_low_cyc  = 0;
    int irq_cooldown = 80;
    bool prev_win_stall = false;
    uint64_t stall_cyc_since_ret = 0;
    uint32_t last_state_idx = 0;

    while ((chk.retired() - start_ret) < target_insts && cyc_done < cyc_budget) {
        if (fw_stall_cnt > 0) {
            sim.top.fw_ready = 0;
            fw_stall_cnt--;
        } else if ((rng() % 250u) == 0u) {
            sim.top.fw_ready = 0;
            fw_stall_cnt = 140 + static_cast<int>(rng() % 160u);
        } else {
            sim.top.fw_ready = ((rng() & 1u) != 0u) ? 1 : 0;
        }

        if (run_stop_cnt > 0) {
            sim.top.run = 0;
            run_low_cyc++;
        } else if ((rng() % 600u) == 0u) {
            sim.top.run = 0;
            run_stop_cnt = 1 + static_cast<int>(rng() % 8u);
            run_low_cyc = 0;
        } else {
            sim.top.run = 1;
        }

        sim.top.fence_ev = 0;
        if (irq_cooldown > 0) {
            irq_cooldown--;
        } else if (stall_cyc_since_ret > 60 || (rng() % 250u) == 0u) {
            sim.top.fence_ev = 1;
            irq_cooldown = 40 + static_cast<int>(rng() % 120u);
        }

        sim.drive_amb_inputs(rng);
        sim.top.eval();

        if (!sim.check_assertions(as, err)) return false;

        if (run_stop_cnt > 0) {
            if (sim.top.core_stopped) {
                run_stop_cnt--;
                if (run_stop_cnt == 0) {
                    cov.stop_resume++;
                    run_low_cyc = 0;
                }
            } else if (run_low_cyc > 600) {
                if (err) *err = "core failed to reach stopped=1 within 600 cycles of run=0";
                return false;
            }
        }

        sim.sample_amb_req(rng);

        if (sim.top.win_bus_v) {
            rv32::WinBusOp wop;
            wop.write = (sim.top.win_bus_wr != 0);
            wop.addr  = sim.top.win_bus_addr;
            wop.wdata = sim.top.win_bus_wdata;
            wop.be    = sim.top.win_bus_be;
            wop.rdata = sim.top.win_bus_rdata;
            wop.cycle = sim.cycle;
            // Independently verify real 3-cycle KU atg_cp_state STATE_DATA readback!
            uint32_t widx = (wop.addr >> 2) & 0x3Fu;
            if (wop.write && widx == 0x07u) {
                last_state_idx = wop.wdata & 0x3FFu;
            } else if (!wop.write && widx == 0x08u && last_state_idx < 768u) {
                uint32_t want = 0x5A000000u ^ (last_state_idx * 0x00010001u);
                if (wop.rdata != want) {
                    if (err) {
                        char buf[160];
                        std::snprintf(buf, sizeof(buf),
                                      "STATE_DATA mismatch idx=%u: got %08x want %08x cyc=%llu",
                                      last_state_idx, wop.rdata, want, (unsigned long long)sim.cycle);
                        *err = buf;
                    }
                    return false;
                }
            }
            chk.observe_win_bus(wop);
        }
        if (sim.top.dma_dmem_wr_v) {
            iss.dma_write_dmem_word(sim.top.dma_dmem_wr_addr, sim.top.dma_dmem_wr_data);
        }
        if (sim.top.fw_valid && sim.top.fw_ready) {
            if (!chk.observe_uop_drain(sim.top.fw_data, sim.top.fw_last != 0, err))
                return false;
        }
        if (sim.top.win_stall && !prev_win_stall) {
            cov.uop_full_stall++;
        }
        prev_win_stall = (sim.top.win_stall != 0);

        if (sim.top.core_in_irq && sim.top.core_irq_line && sim.top.ret_valid && !sim.top.ret_irq) {
            cov.irq_nested_suppressed++;
        }

        rv32::RetireEvent ev = sim.sample_retire();
        if (ev.valid) {
            if (sim.top.dma_is_read)  cov.dma_overlap_read++;
            if (sim.top.dma_is_write) cov.dma_overlap_write++;
            if (!chk.check_event(ev, err)) return false;
            if (ev.fault) {
                if (err) *err = "unexpected fault during stress program";
                return false;
            }
            stall_cyc_since_ret = 0;
        } else {
            stall_cyc_since_ret++;
        }

        sim.tick();
        cyc_done++;
    }

    if ((chk.retired() - start_ret) < target_insts) {
        if (err) *err = "stress session timed out before reaching target instructions";
        return false;
    }

    for (int d = 0; d < 200; ++d) {
        sim.top.run = 0;
        sim.top.fw_ready = 1;
        sim.top.fence_ev = 0;
        sim.drive_amb_inputs(rng);
        sim.top.eval();

        if (!sim.check_assertions(as, err)) return false;
        sim.sample_amb_req(rng);
        if (sim.top.win_bus_v) {
            rv32::WinBusOp wop{sim.top.win_bus_wr != 0, sim.top.win_bus_addr,
                               sim.top.win_bus_wdata, sim.top.win_bus_be,
                               sim.top.win_bus_rdata, sim.cycle};
            chk.observe_win_bus(wop);
        }
        if (sim.top.dma_dmem_wr_v)
            iss.dma_write_dmem_word(sim.top.dma_dmem_wr_addr, sim.top.dma_dmem_wr_data);
        if (sim.top.fw_valid && sim.top.fw_ready) {
            if (!chk.observe_uop_drain(sim.top.fw_data, sim.top.fw_last != 0, err))
                return false;
        }
        rv32::RetireEvent ev = sim.sample_retire();
        if (ev.valid && !chk.check_event(ev, err)) return false;
        bool done_drain = (sim.top.core_stopped && chk.pending_uops() == 0 && !sim.top.fw_valid);
        sim.tick();
        if (done_drain) break;
    }
    if (chk.pending_uops() != 0) {
        if (err) *err = "UOP FIFO entries left undrained at end of stress session";
        return false;
    }
    return chk.check_end_of_run(err);
}

static bool run_fault_case(DutSim& sim, rv32::Rv32Iss& iss, rv32::CovCounters& cov,
                           AssertStats& as, rv32::FaultKind kind, uint32_t seed,
                           uint64_t* retired_out, std::string* err) {
    rv32::GeneratedProgram prog = rv32::generate_fault_program(kind, seed);
    sim.load_program(prog);
    iss.reset(0);
    iss.load_imem(prog.imem);
    iss.load_dmem(prog.dmem);

    rv32::LockstepChecker chk(iss, cov);
    chk.reset_tracking();

    std::mt19937 rng(seed ^ 0x2468ACE0u);
    bool saw_ret_fault = false;
    bool saw_pin_fault = false;
    uint32_t pin_fault_pc = 0;
    uint8_t  pin_mcause = 0;

    for (int cyc = 0; cyc < 50000 && !saw_ret_fault; ++cyc) {
        sim.top.run = ((rng() % 40u) == 0u) ? 0 : 1;
        sim.top.fence_ev = 0;
        sim.top.fw_ready = 1;
        sim.top.eval();

        if (!sim.check_assertions(as, err)) return false;

        if (sim.top.win_bus_v) {
            rv32::WinBusOp wop{sim.top.win_bus_wr != 0, sim.top.win_bus_addr,
                               sim.top.win_bus_wdata, sim.top.win_bus_be,
                               sim.top.win_bus_rdata, sim.cycle};
            chk.observe_win_bus(wop);
        }
        rv32::RetireEvent ev = sim.sample_retire();
        if (ev.valid) {
            if (!chk.check_event(ev, err)) return false;
            if (ev.fault) {
                saw_ret_fault = true;
                if (ev.pc != prog.expected_fault_pc || ev.fault_cause != prog.expected_fault_cause) {
                    if (err) {
                        char buf[160];
                        std::snprintf(buf, sizeof(buf),
                                      "fault_case %s: got pc=%08x cause=%u want pc=%08x cause=%u",
                                      rv32::fault_kind_name(kind), ev.pc, ev.fault_cause,
                                      prog.expected_fault_pc, prog.expected_fault_cause);
                        *err = buf;
                    }
                    return false;
                }
            }
        }
        sim.tick();
    }

    if (!saw_ret_fault) {
        if (err) *err = std::string("fault_case ") + rv32::fault_kind_name(kind) + " did not fault";
        return false;
    }

    for (int post = 0; post < 30; ++post) {
        sim.top.run = 1;
        sim.top.eval();
        if (!sim.check_assertions(as, err)) return false;
        if (sim.top.core_fault) {
            if (saw_pin_fault) {
                if (err) *err = "core_fault pulsed more than once";
                return false;
            }
            saw_pin_fault = true;
            pin_fault_pc  = sim.top.core_fault_pc;
            pin_mcause    = sim.top.core_mcause;
        }
        if (sim.top.ret_valid || sim.top.win_bus_v) {
            if (err) *err = "activity observed after fault";
            return false;
        }
        if (!sim.top.core_stopped || sim.top.core_i_en || sim.top.core_d_valid) {
            if (err) *err = "core not cleanly halted after fault";
            return false;
        }
        sim.tick();
    }

    if (!saw_pin_fault || pin_fault_pc != prog.expected_fault_pc ||
        pin_mcause != prog.expected_fault_cause) {
        if (err) {
            char buf[160];
            std::snprintf(buf, sizeof(buf),
                          "fault pin mismatch (%s): saw=%d pc=%08x cause=%u want pc=%08x cause=%u",
                          rv32::fault_kind_name(kind), saw_pin_fault ? 1 : 0, pin_fault_pc,
                          pin_mcause, prog.expected_fault_pc, prog.expected_fault_cause);
            *err = buf;
        }
        return false;
    }

    if (retired_out) *retired_out += chk.retired();
    return chk.check_end_of_run(err);
}

} // namespace

int main(int argc, char** argv) {
    Verilated::commandArgs(argc, argv);

    uint64_t total_target = 10050000;
    uint32_t seed = 1;
    bool require_cov = false;
    int sessions = 8;

    for (int i = 1; i < argc; ++i) {
        if (std::strncmp(argv[i], "--insts=", 8) == 0)
            total_target = std::strtoull(argv[i] + 8, nullptr, 10);
        else if (std::strncmp(argv[i], "--seed=", 7) == 0)
            seed = static_cast<uint32_t>(std::strtoul(argv[i] + 7, nullptr, 10));
        else if (std::strcmp(argv[i], "--require-cov") == 0)
            require_cov = true;
        else if (std::strncmp(argv[i], "--sessions=", 11) == 0)
            sessions = std::atoi(argv[i] + 11);
    }
    if (sessions < 1) sessions = 1;

    DutSim sim;
    rv32::Rv32Iss iss;
    iss.set_unmapped_fault(true);
    rv32::CovCounters cov;
    AssertStats as;

    std::string err;
    uint64_t per_session = (total_target + static_cast<uint64_t>(sessions) - 1u) / static_cast<uint64_t>(sessions);
    uint64_t total_retired = 0;

    for (int s = 0; s < sessions; ++s) {
        if (!run_stress_session(sim, iss, cov, as, seed + static_cast<uint32_t>(s) * 101u, per_session, &err)) {
            std::printf("FAIL rv32_lockstep (stress session %d): %s\n", s, err.c_str());
            return 1;
        }
        total_retired += per_session;
    }

    uint64_t fault_prefix_retired = 0;
    int fault_runs = 0;
    for (int fk = 0; fk < rv32::FK_COUNT; ++fk) {
        for (int rep = 0; rep < 2; ++rep) {
            uint32_t fseed = seed + 10000u + static_cast<uint32_t>(fk * 37 + rep * 7);
            if (!run_fault_case(sim, iss, cov, as, static_cast<rv32::FaultKind>(fk), fseed,
                                &fault_prefix_retired, &err)) {
                std::printf("FAIL rv32_lockstep (fault %s rep %d): %s\n",
                            rv32::fault_kind_name(static_cast<rv32::FaultKind>(fk)), rep, err.c_str());
                return 1;
            }
            fault_runs++;
        }
    }

    uint64_t grand_retired = total_retired + fault_prefix_retired;
    std::printf("info: retired=%llu fault_cases=%d total_cycles=%llu\n",
                (unsigned long long)grand_retired, fault_runs, (unsigned long long)sim.cycle);
    std::printf("info: assert_hits st_late_w=%llu md_start=%llu win_ld_stall=%llu proviso_stall=%llu\n",
                (unsigned long long)as.hits_st_late_w,
                (unsigned long long)as.hits_md_start,
                (unsigned long long)as.hits_win_ld_stall,
                (unsigned long long)as.hits_proviso_stall);
    cov.print_table();

    std::vector<std::string> zeros;
    int nzero = cov.count_zeros(&zeros);
    if (as.hits_st_late_w == 0)     { nzero++; zeros.push_back("assert_hit_st_late_w"); }
    if (as.hits_md_start == 0)      { nzero++; zeros.push_back("assert_hit_md_start"); }
    if (as.hits_win_ld_stall == 0)  { nzero++; zeros.push_back("assert_hit_win_ld_stall"); }
    if (as.hits_proviso_stall == 0) { nzero++; zeros.push_back("assert_hit_proviso_stall"); }
    std::printf("info: coverage_zero_bins=%d\n", nzero);
    if (nzero > 0) {
        for (const auto& z : zeros)
            std::printf("  ZERO_BIN: %s\n", z.c_str());
        if (require_cov) {
            std::printf("FAIL rv32_lockstep (%d coverage bins are 0)\n", nzero);
            return 1;
        }
    }

    std::printf("PASS rv32_lockstep\n");
    return 0;
}
