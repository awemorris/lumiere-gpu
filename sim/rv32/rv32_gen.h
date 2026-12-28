// Amaterrace GPU
// Copyright (C) 2026 Awe Morris
// SPDX-License-Identifier: Zlib

// Randomized RV32IM + CP program generator covering all instruction classes,
// 7-stage pipeline hazards (forwarding, load-use, late store data, proviso),
// window / UOP FIFO backpressure, DMA overlap, interrupts, WFI, and faults.

#ifndef RV32_GEN_H
#define RV32_GEN_H

#include <cstdint>
#include <vector>

namespace rv32 {

enum FaultKind : int {
    FK_MIS_LH = 0,
    FK_MIS_LW,
    FK_MIS_SH,
    FK_MIS_SW,
    FK_UNMAP_LOAD,
    FK_UNMAP_STORE,
    FK_MIS_UNMAP_LOAD,
    FK_MIS_UNMAP_STORE,
    FK_MIS_JAL,
    FK_MIS_JALR,
    FK_MIS_BRANCH,
    FK_PC_OUT,
    FK_ILL_ZERO,
    FK_ILL_ECALL,
    FK_ILL_EBREAK,
    FK_ILL_CSRRW,
    FK_ILL_OP_F7,
    FK_ILL_IMM_SH,
    FK_ILL_LD_F3,
    FK_ILL_ST_F3,
    FK_ILL_BR_F3,
    FK_ILL_JALR_F3,
    FK_ILL_FENCE_F3,
    FK_ILL_MRET_RS1,
    FK_ILL_WFI_RD,
    FK_ILL_CUSTOM,
    FK_COUNT
};

struct GeneratedProgram {
    std::vector<uint32_t> imem;
    std::vector<uint32_t> dmem;
    bool     expects_fault        = false;
    uint32_t expected_fault_pc    = 0;
    uint8_t  expected_fault_cause = 0;
};

// Generate a self-looping randomized RV32IM + CP stress program (never faults).
GeneratedProgram generate_stress_program(uint32_t seed, int num_snippets = 650);

// Generate a randomized valid prefix followed by a specific faulting instruction
// and trailing poison instructions that must never execute.
GeneratedProgram generate_fault_program(FaultKind kind, uint32_t seed);

const char* fault_kind_name(FaultKind kind);

} // namespace rv32

#endif // RV32_GEN_H
