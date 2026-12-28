// Amaterrace GPU
// Copyright (C) 2026 Awe Morris
// SPDX-License-Identifier: Zlib

// Random RV32IM program generator covering hazards, branches, same-address
// store->load forwarding, MUL/DIV, unmapped addresses, window/UOP/DMA/WFI,
// and all fault classes.

#ifndef RV32_GEN_H
#define RV32_GEN_H

#include <cstdint>
#include <vector>

namespace rv32 {

enum FaultKind {
    FK_MIS_LH = 0,
    FK_MIS_LW,
    FK_MIS_SH,
    FK_MIS_SW,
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
    bool     expects_fault = false;
    uint32_t expected_fault_pc = 0;
    uint8_t  expected_fault_cause = 0;
};

// Generate a looping randomized stress program (does not fault).
GeneratedProgram generate_stress_program(uint32_t seed, int num_snippets = 650);

// Generate a program with a random valid prefix that ends with the requested fault.
GeneratedProgram generate_fault_program(FaultKind kind, uint32_t seed);

const char* fault_kind_name(FaultKind kind);

} // namespace rv32

#endif // RV32_GEN_H
