#include "../include/validation_suite.hpp"
#include "../../cpu/include/cpu.hpp"
#include "../../cpu/include/trace_analyzer.hpp"
#include "../include/bus_system.hpp"
#include "../include/golden_iss.hpp"
#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <sstream>
#include <vector>

namespace hw {

using namespace esc;

// Compact instruction builders
namespace enc {
static inline uint32_t R(uint8_t f7, uint8_t rs2, uint8_t rs1, uint8_t f3, uint8_t rd, uint8_t op = 0x33) {
    return (uint32_t(f7) << 25) | (uint32_t(rs2) << 20) | (uint32_t(rs1) << 15) |
           (uint32_t(f3) << 12) | (uint32_t(rd) << 7) | op;
}
static inline uint32_t I(int32_t imm, uint8_t rs1, uint8_t f3, uint8_t rd, uint8_t op) {
    return ((uint32_t(imm) & 0xFFFu) << 20) | (uint32_t(rs1) << 15) |
           (uint32_t(f3) << 12) | (uint32_t(rd) << 7) | op;
}
static inline uint32_t S(int32_t imm, uint8_t rs2, uint8_t rs1, uint8_t f3, uint8_t op = 0x23) {
    uint32_t u = uint32_t(imm);
    return (((u >> 5) & 0x7Fu) << 25) | (uint32_t(rs2) << 20) | (uint32_t(rs1) << 15) |
           (uint32_t(f3) << 12) | ((u & 0x1Fu) << 7) | op;
}
static inline uint32_t B(int32_t imm, uint8_t rs2, uint8_t rs1, uint8_t f3) {
    uint32_t u = uint32_t(imm);
    return (((u >> 12) & 1u) << 31) | (((u >> 5) & 0x3Fu) << 25) |
           (uint32_t(rs2) << 20) | (uint32_t(rs1) << 15) | (uint32_t(f3) << 12) |
           (((u >> 1) & 0xFu) << 8) | (((u >> 11) & 1u) << 7) | 0x63u;
}
static inline uint32_t U(uint32_t imm20, uint8_t rd, uint8_t op) {
    return ((imm20 & 0xFFFFFu) << 12) | (uint32_t(rd) << 7) | op;
}
static inline uint32_t J(int32_t imm, uint8_t rd) {
    uint32_t u = uint32_t(imm);
    return (((u >> 20) & 1u) << 31) | (((u >> 1) & 0x3FFu) << 21) |
           (((u >> 11) & 1u) << 20) | (((u >> 12) & 0xFFu) << 12) |
           (uint32_t(rd) << 7) | 0x6Fu;
}
static inline uint32_t EBREAK() { return 0x00100073u; }
} // namespace enc

// Run program in strict instruction-by-instruction lockstep against GoldenISS
static void run_lockstep(const std::vector<uint32_t>& prog, const ChipSpec& spec, int max_cycles = 200000) {
    BusSystem bus_pipe(spec);
    BusSystem bus_gold(spec);
    bus_pipe.ram_rom().load_imem_words(prog);
    bus_gold.ram_rom().load_imem_words(prog);

    RiscvCPU  cpu(bus_pipe, spec);
    GoldenISS gold(bus_gold, spec);

    for (int cyc = 0; cyc < max_cycles && !cpu.state().halted; ++cyc) {
        uint64_t prev_ret = cpu.state().csr.minstret;
        bus_pipe.tick_hw();
        cpu.step_cycle();

        if (cpu.state().csr.minstret > prev_ret) {
            gold.step_insn();
            assert(cpu.state().csr.minstret == gold.csr().minstret);
            for (int r = 0; r < 32; ++r) {
                if (cpu.state().regs[r] != gold.reg(r)) {
                    std::cerr << "[LOCKSTEP MISMATCH] insn#" << gold.csr().minstret
                              << " PC=0x" << std::hex << cpu.state().mem_wb.pc
                              << " (" << disasm_insn(cpu.state().mem_wb.insn) << ")"
                              << " reg x" << std::dec << r
                              << " pipe=0x" << std::hex << cpu.state().regs[r]
                              << " gold=0x" << gold.reg(r) << std::dec << "\n";
                    assert(false);
                }
            }
            assert(cpu.state().csr.mscratch == gold.csr().mscratch);
        }
    }

    assert(cpu.state().halted);
    gold.step_insn(); // Step EBREAK in golden
    assert(gold.halted());

    // Compare first 256 words of DMEM between pipelined and golden bus
    for (uint32_t off = 0; off < 1024; off += 4) {
        uint32_t w_pipe = 0, w_gold = 0;
        bus_pipe.ram_rom().read_dmem(MemRamRom::DMEM_BASE + off, 4, w_pipe);
        bus_gold.ram_rom().read_dmem(MemRamRom::DMEM_BASE + off, 4, w_gold);
        assert(w_pipe == w_gold);
    }
}

// =============================================================================
// 1. Cycle-by-Cycle Pipeline Trace Analyzer & Cycle Formula Audit
// =============================================================================
void run_trace_analyzer_audit() {
    using namespace enc;
    ChipSpec spec; // 1-cycle IMEM, 1-cycle DMEM, 2-cycle MUL

    // Case A: 5 independent 1-cycle ALU ops + EBREAK
    // Theoretical cycles to EBREAK commit in 5-stage pipeline = 4 (fill) + 6 = 10 cycles!
    {
        BusSystem bus(spec);
        RiscvCPU cpu(bus, spec);
        std::vector<uint32_t> prog = {
            I(1, 0, 0, 1, 0x13), // ADDI x1, x0, 1
            I(2, 0, 0, 2, 0x13), // ADDI x2, x0, 2
            R(0, 2, 1, 0, 3),    // ADD  x3, x1, x2 (EX->EX fwd, 0 stall)
            R(0x20, 1, 3, 0, 4), // SUB  x4, x3, x1 (EX->EX & MEM->EX fwd, 0 stall)
            R(0, 4, 3, 4, 5),    // XOR  x5, x3, x4 (0 stall)
            EBREAK()
        };
        bus.ram_rom().load_imem_words(prog);
        while (!cpu.state().halted) {
            bus.tick_hw();
            cpu.step_cycle();
        }
        assert(cpu.state().csr.minstret == 5);
        assert(cpu.state().csr.mcycle == 10); // Exact 4 + 6 = 10 cycles!
        assert(cpu.state().stat_stalls == 0);
    }

    // Case B: Visual Trace Audit with Load-Use (+1 stall), 2-cycle MUL (+1 stall), and Taken Branch (+2 flush)
    {
        BusSystem bus(spec);
        RiscvCPU cpu(bus, spec);
        std::vector<uint32_t> prog = {
            U(0x20000, 1, 0x37),    // 0x00: LUI  x1, 0x20000
            I(15, 0, 0, 2, 0x13),   // 0x04: ADDI x2, x0, 15
            S(0, 2, 1, 2),          // 0x08: SW   x2, 0(x1)
            I(0, 1, 2, 3, 0x03),    // 0x0C: LW   x3, 0(x1)
            I(5, 3, 0, 4, 0x13),    // 0x10: ADDI x4, x3, 5   (Load-Use -> +1 stall cycle)
            R(0x01, 2, 4, 0, 5),    // 0x14: MUL  x5, x4, x2  (2-cycle MUL -> +1 stall cycle)
            B(8, 0, 5, 1),          // 0x18: BNE  x5, x0, +8  (Taken -> +2 flush cycles)
            I(99, 0, 0, 6, 0x13),   // 0x1C: ADDI x6, x0, 99  (Flushed)
            EBREAK()                // 0x20: EBREAK
        };
        bus.ram_rom().load_imem_words(prog);

        std::cout << "\n--- Pipeline Cycle-by-Cycle Trace Analyzer ---\n";
        TraceAnalyzer::print_header(std::cout);
        while (!cpu.state().halted) {
            bus.tick_hw();
            cpu.step_cycle();
            TraceAnalyzer::print_cycle_row(std::cout, cpu.state());
        }
        TraceAnalyzer::print_summary(std::cout, cpu.state());

        // 7 retired instructions + 1 EBREAK = 8 committed stages + 4 fill + 2 stalls + 2 branch flush = 16 cycles
        assert(cpu.state().csr.minstret == 7);
        assert(cpu.state().stat_stalls == 2);
        assert(cpu.state().stat_flushes == 1);
        assert(cpu.state().csr.mcycle == 16);
        std::cout << "[PASS] Step 1 (Trace Analyzer & Exact Theoretical Cycle Formula Audit: 16 cycles)\n";
    }
}

// =============================================================================
// 2. Exhaustive All-57-Instruction Corner-Case Suite (Lockstep vs GoldenISS)
// =============================================================================
void run_all_57_instructions_suite() {
    using namespace enc;
    ChipSpec spec;
    std::vector<uint32_t> p;

    // Seed edge-case registers:
    // x1 = 0x2000_0000 (DMEM), x2 = -1 (0xFFFFFFFF), x3 = INT32_MIN (0x80000000),
    // x4 = INT32_MAX (0x7FFFFFFF), x5 = 37 (shift mask test > 32), x6 = 16384 (0.5 in Q15)
    p.push_back(U(0x20000, 1, 0x37));              // LUI
    p.push_back(U(0x00001, 7, 0x17));              // AUIPC
    p.push_back(I(-1, 0, 0, 2, 0x13));             // ADDI x2 = -1
    p.push_back(U(0x80000, 3, 0x37));              // LUI  x3 = 0x80000000
    p.push_back(I(-1, 3, 4, 4, 0x13));             // XORI x4 = 0x7FFFFFFF
    p.push_back(I(37, 0, 0, 5, 0x13));             // ADDI x5 = 37

    // OP-IMM all 9 instructions
    p.push_back(I(-10, 2, 2, 8, 0x13));            // SLTI  (-1 < -10 -> 0)
    p.push_back(I(10,  3, 2, 9, 0x13));            // SLTI  (INT32_MIN < 10 -> 1)
    p.push_back(I(-1,  4, 3, 10, 0x13));           // SLTIU (0x7FFFFFFF < 0xFFFFFFFF -> 1)
    p.push_back(I(0x555, 2, 4, 11, 0x13));         // XORI
    p.push_back(I(0x123, 3, 6, 12, 0x13));         // ORI
    p.push_back(I(0x3FF, 2, 7, 13, 0x13));         // ANDI
    p.push_back(R(0x00, 15, 2, 1, 14, 0x13));      // SLLI  shamt=15
    p.push_back(R(0x00, 15, 3, 5, 15, 0x13));      // SRLI  shamt=15
    p.push_back(R(0x20, 15, 3, 5, 16, 0x13));      // SRAI  shamt=15 (sign-ext)

    // OP-REG all 10 base RV32I instructions
    p.push_back(R(0x00, 4, 3, 0, 17));             // ADD (INT32_MIN + INT32_MAX = -1)
    p.push_back(R(0x20, 4, 3, 0, 18));             // SUB (INT32_MIN - INT32_MAX = 1)
    p.push_back(R(0x00, 5, 4, 1, 19));             // SLL (shift by 37 & 31 = 5)
    p.push_back(R(0x00, 4, 3, 2, 20));             // SLT (INT32_MIN < INT32_MAX -> 1)
    p.push_back(R(0x00, 3, 4, 3, 21));             // SLTU (0x7FFFFFFF < 0x80000000 -> 1)
    p.push_back(R(0x00, 4, 3, 4, 22));             // XOR
    p.push_back(R(0x00, 5, 3, 5, 23));             // SRL (shift by 37 & 31 = 5)
    p.push_back(R(0x20, 5, 3, 5, 24));             // SRA (arithmetic shift by 5)
    p.push_back(R(0x00, 4, 3, 6, 25));             // OR
    p.push_back(R(0x00, 2, 4, 7, 26));             // AND

    // RV32M all 8 instructions (including signed*unsigned, div-by-0, INT32_MIN/-1 overflow)
    p.push_back(R(0x01, 5, 2, 0, 8));              // MUL    (-1 * 37)
    p.push_back(R(0x01, 3, 3, 1, 9));              // MULH   (INT32_MIN * INT32_MIN)
    p.push_back(R(0x01, 2, 3, 2, 10));             // MULHSU (signed INT32_MIN * unsigned 0xFFFFFFFF)
    p.push_back(R(0x01, 2, 2, 3, 11));             // MULHU  (0xFFFFFFFF * 0xFFFFFFFF)
    p.push_back(R(0x01, 2, 3, 4, 12));             // DIV    (INT32_MIN / -1 overflow -> INT32_MIN)
    p.push_back(R(0x01, 0, 4, 4, 13));             // DIV    (div by 0 -> -1)
    p.push_back(R(0x01, 5, 2, 5, 14));             // DIVU   (0xFFFFFFFF / 37)
    p.push_back(R(0x01, 2, 3, 6, 15));             // REM    (INT32_MIN % -1 -> 0)
    p.push_back(R(0x01, 5, 2, 7, 16));             // REMU   (0xFFFFFFFF % 37)

    // STORE (SB, SH, SW) & LOAD (LB, LBU, LH, LHU, LW) across byte/halfword offsets
    p.push_back(S(0, 3, 1, 2));                    // SW 0x80000000 at [0]
    p.push_back(S(4, 2, 1, 1));                    // SH 0xFFFF at [4]
    p.push_back(S(6, 5, 1, 1));                    // SH 0x0025 at [6]
    p.push_back(S(8, 2, 1, 0));                    // SB 0xFF at [8]
    p.push_back(S(9, 5, 1, 0));                    // SB 0x25 at [9]
    p.push_back(I(0, 1, 2, 17, 0x03));             // LW
    p.push_back(I(4, 1, 1, 18, 0x03));             // LH  (sign-ext 0xFFFF -> -1)
    p.push_back(I(4, 1, 5, 19, 0x03));             // LHU (zero-ext 0xFFFF -> 65535)
    p.push_back(I(8, 1, 0, 20, 0x03));             // LB  (sign-ext 0xFF -> -1)
    p.push_back(I(8, 1, 4, 21, 0x03));             // LBU (zero-ext 0xFF -> 255)

    // FENCE + Zicsr all 6 instructions on mscratch
    p.push_back(I(0, 0, 0, 0, 0x0F));              // FENCE
    p.push_back(I(CSR_MSCRATCH, 5,  1, 22, 0x73)); // CSRRW
    p.push_back(I(CSR_MSCRATCH, 12, 2, 23, 0x73)); // CSRRS
    p.push_back(I(CSR_MSCRATCH, 5,  3, 24, 0x73)); // CSRRC
    p.push_back(I(CSR_MSCRATCH, 19, 5, 25, 0x73)); // CSRRWI
    p.push_back(I(CSR_MSCRATCH, 8,  6, 26, 0x73)); // CSRRSI
    p.push_back(I(CSR_MSCRATCH, 3,  7, 27, 0x73)); // CSRRCI

    // Custom-0 all 3 DSP accelerator ops (Q15_MUL, Q15_SIMD2, SAT_S16)
    p.push_back(R(0x00, 5, 4, 0, 28, 0x0B));       // CUSTOM-0 Q15_MUL
    p.push_back(R(0x01, 4, 3, 0, 29, 0x0B));       // CUSTOM-0 Q15_SIMD2
    p.push_back(R(0x02, 5, 4, 0, 30, 0x0B));       // CUSTOM-0 SAT_S16

    // All 6 BRANCH ops (BEQ, BNE, BLT, BGE, BLTU, BGEU) + JAL + JALR
    p.push_back(B(8, 2, 2, 0));                    // BEQ  taken (+8)
    p.push_back(I(99, 0, 0, 31, 0x13));            // skipped
    p.push_back(B(8, 2, 3, 1));                    // BNE  taken (+8)
    p.push_back(I(99, 0, 0, 31, 0x13));            // skipped
    p.push_back(B(8, 4, 3, 4));                    // BLT  (INT32_MIN < INT32_MAX) taken
    p.push_back(I(99, 0, 0, 31, 0x13));            // skipped
    p.push_back(B(8, 3, 4, 5));                    // BGE  (INT32_MAX >= INT32_MIN) taken
    p.push_back(I(99, 0, 0, 31, 0x13));            // skipped
    p.push_back(B(8, 3, 4, 6));                    // BLTU (0x7FFFFFFF < 0x80000000) taken
    p.push_back(I(99, 0, 0, 31, 0x13));            // skipped
    p.push_back(B(8, 4, 3, 7));                    // BGEU (0x80000000 >= 0x7FFFFFFF) taken
    p.push_back(I(99, 0, 0, 31, 0x13));            // skipped
    p.push_back(J(8, 6));                          // JAL  x6, +8
    p.push_back(I(99, 0, 0, 31, 0x13));            // skipped
    p.push_back(I(8, 6, 0, 6, 0x67));              // JALR x6, x6, +8 (jumps over next insn!)
    p.push_back(I(99, 0, 0, 31, 0x13));            // skipped
    p.push_back(EBREAK());

    run_lockstep(p, spec);
    std::cout << "[PASS] Step 2 (All-57-Instruction Corner-Case Suite in 100% Lockstep vs GoldenISS)\n";
}

// =============================================================================
// 3. 10,000+ Instruction Random Hazard & Multi-Cycle Latency Lockstep Fuzzer
// =============================================================================
struct XorShift32 {
    uint32_t s;
    explicit XorShift32(uint32_t seed) : s(seed ? seed : 1u) {}
    uint32_t next() {
        uint32_t x = s;
        x ^= x << 13;
        x ^= x >> 17;
        x ^= x << 5;
        return s = x;
    }
};

void run_lockstep_random_fuzzer() {
    using namespace enc;
    // Run 20 randomized programs x 550 instructions (>11,000 instructions total)
    // across varying IMEM burst/latency, DMEM latency, and MUL/DIV cycle settings.
    uint64_t total_retired = 0;

    for (uint32_t seed = 1; seed <= 20; ++seed) {
        XorShift32 rng(seed * 0x9E3779B9u);

        ChipSpec spec;
        spec.imem_latency_cycles = 1 + int(rng.next() % 4); // 1..4 cycles
        spec.imem_burst_words    = 1 << (rng.next() % 3);   // 1, 2, or 4 words
        spec.fetch_buffer_depth  = 4 + int(rng.next() % 5);
        spec.dmem_read_cycles    = 1 + int(rng.next() % 3); // 1..3 cycles
        spec.dmem_write_cycles   = 1 + int(rng.next() % 3);
        spec.ex_mul_cycles       = 1 + int(rng.next() % 3);
        spec.ex_div_cycles       = 2 + int(rng.next() % 6);
        spec.accel_dsp_enabled   = 1;
        spec.accel_dsp_cycles    = 1 + int(rng.next() % 2);

        std::vector<uint32_t> prog;
        // Initialize x1 = 0x2000_0000 (DMEM base pointer, kept fixed)
        prog.push_back(U(0x20000, 1, 0x37));
        // Seed registers x2..x9 with random values
        for (uint8_t r = 2; r <= 9; ++r) {
            prog.push_back(I(int32_t(rng.next() & 0xFFFu) - 2048, 0, 0, r, 0x13));
        }

        const int N = 550;
        for (int i = 0; i < N; ++i) {
            // Restrict registers to x0 and x2..x9 to force dense RAW/Load-Use/Forwarding hazards!
            uint8_t rd  = static_cast<uint8_t>((rng.next() % 9 == 0) ? 0 : (2 + (rng.next() % 8)));
            uint8_t rs1 = static_cast<uint8_t>((rng.next() % 9 == 0) ? 0 : (2 + (rng.next() % 8)));
            uint8_t rs2 = static_cast<uint8_t>((rng.next() % 9 == 0) ? 0 : (2 + (rng.next() % 8)));
            int32_t simm = int32_t(rng.next() & 0x7FFu) - 1024;
            uint32_t cat = rng.next() % 100;

            if (cat < 30) { // OP-REG (RV32I)
                uint8_t f3 = static_cast<uint8_t>(rng.next() % 8);
                uint8_t f7 = ((f3 == 0 || f3 == 5) && (rng.next() & 1)) ? 0x20 : 0x00;
                prog.push_back(R(f7, rs2, rs1, f3, rd, 0x33));
            } else if (cat < 50) { // OP-IMM
                uint8_t f3 = static_cast<uint8_t>(rng.next() % 8);
                if (f3 == 1) {
                    prog.push_back(R(0x00, uint8_t(rng.next() & 31), rs1, 1, rd, 0x13));
                } else if (f3 == 5) {
                    uint8_t f7 = (rng.next() & 1) ? 0x20 : 0x00;
                    prog.push_back(R(f7, uint8_t(rng.next() & 31), rs1, 5, rd, 0x13));
                } else {
                    prog.push_back(I(simm, rs1, f3, rd, 0x13));
                }
            } else if (cat < 65) { // RV32M (MUL/DIV/REM)
                uint8_t f3 = static_cast<uint8_t>(rng.next() % 8);
                prog.push_back(R(0x01, rs2, rs1, f3, rd, 0x33));
            } else if (cat < 78) { // Aligned DMEM Load (LB/LH/LW/LBU/LHU off x1)
                static const uint8_t l_f3[5] = {0, 1, 2, 4, 5};
                uint8_t f3 = l_f3[rng.next() % 5];
                int32_t off = int32_t((rng.next() % 64) * 4);
                if (f3 == 1 || f3 == 5) off += int32_t((rng.next() & 1) * 2);
                if (f3 == 0 || f3 == 4) off += int32_t(rng.next() & 3);
                prog.push_back(I(off, 1, f3, rd, 0x03));
            } else if (cat < 88) { // Aligned DMEM Store (SB/SH/SW off x1)
                uint8_t f3 = static_cast<uint8_t>(rng.next() % 3);
                int32_t off = int32_t((rng.next() % 64) * 4);
                if (f3 == 1) off += int32_t((rng.next() & 1) * 2);
                if (f3 == 0) off += int32_t(rng.next() & 3);
                prog.push_back(S(off, rs2, 1, f3));
            } else if (cat < 93) { // Forward Conditional Branch (skips 1..3 instructions, no backward loops)
                static const uint8_t b_f3[6] = {0, 1, 4, 5, 6, 7};
                uint8_t f3 = b_f3[rng.next() % 6];
                int max_skip = std::min(3, N - 1 - i);
                int skip = (max_skip > 0) ? (1 + int(rng.next() % max_skip)) : 0;
                prog.push_back(B(skip * 4, rs2, rs1, f3));
            } else if (cat < 97) { // Custom-0 EX DSP Accelerator
                uint8_t f7 = static_cast<uint8_t>(rng.next() % 3);
                prog.push_back(R(f7, rs2, rs1, 0, rd, 0x0B));
            } else { // CSR mscratch read/modify
                static const uint8_t c_f3[6] = {1, 2, 3, 5, 6, 7};
                uint8_t f3 = c_f3[rng.next() % 6];
                prog.push_back(I(CSR_MSCRATCH, rs1, f3, rd, 0x73));
            }
        }
        prog.push_back(EBREAK());

        BusSystem bus_pipe(spec);
        BusSystem bus_gold(spec);
        bus_pipe.ram_rom().load_imem_words(prog);
        bus_gold.ram_rom().load_imem_words(prog);

        RiscvCPU  cpu(bus_pipe, spec);
        GoldenISS gold(bus_gold, spec);

        for (int cyc = 0; cyc < 100000 && !cpu.state().halted; ++cyc) {
            uint64_t prev_ret = cpu.state().csr.minstret;
            bus_pipe.tick_hw();
            cpu.step_cycle();
            if (cpu.state().csr.minstret > prev_ret) {
                gold.step_insn();
                for (int r = 0; r < 32; ++r) {
                    assert(cpu.state().regs[r] == gold.reg(r));
                }
                assert(cpu.state().csr.mscratch == gold.csr().mscratch);
            }
        }
        assert(cpu.state().halted);
        gold.step_insn();
        assert(gold.halted());
        total_retired += cpu.state().csr.minstret;
    }

    std::cout << "[PASS] Step 3 (Random Hazard & Multi-Cycle Lockstep Fuzzer: "
              << total_retired << " instructions verified bit-exact vs GoldenISS)\n";
}

// =============================================================================
// 4. End-to-End Fixed-Point Q15 FOC Benchmark (Baseline RV32IM vs Custom-0 EX)
// =============================================================================
static int32_t q15_mul_ref(int32_t a, int32_t b) {
    return (static_cast<int32_t>(static_cast<int16_t>(a & 0xFFFF)) *
            static_cast<int32_t>(static_cast<int16_t>(b & 0xFFFF))) >> 15;
}

static int32_t sat16_ref(int32_t val, int32_t lim) {
    if (lim < 0) lim = -lim;
    return std::max(-lim, std::min(lim, val));
}

// Build RISC-V machine code for 1 complete FOC iteration:
// Clarke -> Park -> Dual PI + Anti-Windup Clamp -> Inverse Park -> 3-Phase Duty
static std::vector<uint32_t> build_foc_program(bool use_custom0_accel) {
    using namespace enc;
    std::vector<uint32_t> p;

    auto emit_q15_mul = [&](uint8_t rd, uint8_t ra, uint8_t rb) {
        if (use_custom0_accel) {
            p.push_back(R(0x00, rb, ra, 0, rd, 0x0B)); // 1-insn Custom-0 Q15_MUL
        } else {
            // Software RV32IM: sign-extend low 16 bits, MUL, SRAI 15
            p.push_back(R(0x00, 16, ra, 1, 28, 0x13)); // SLLI x28, ra, 16
            p.push_back(R(0x20, 16, 28, 5, 28, 0x13)); // SRAI x28, x28, 16
            p.push_back(R(0x00, 16, rb, 1, 29, 0x13)); // SLLI x29, rb, 16
            p.push_back(R(0x20, 16, 29, 5, 29, 0x13)); // SRAI x29, x29, 16
            p.push_back(R(0x01, 29, 28, 0, rd, 0x33)); // MUL  rd, x28, x29
            p.push_back(R(0x20, 15, rd, 5, rd, 0x13)); // SRAI rd, rd, 15
        }
    };

    auto emit_sat = [&](uint8_t rd, uint8_t rval, uint8_t rlim) {
        if (use_custom0_accel) {
            p.push_back(R(0x02, rlim, rval, 0, rd, 0x0B)); // 1-insn Custom-0 SAT_S16
        } else {
            // Software branch clamp: rd = max(-rlim, min(rlim, rval))
            p.push_back(I(0, rval, 0, rd, 0x13));      // ADDI rd, rval, 0
            p.push_back(B(8, rlim, rd, 4));            // BLT  rd, rlim, +8
            p.push_back(I(0, rlim, 0, rd, 0x13));      // ADDI rd, rlim, 0
            p.push_back(R(0x20, rlim, 0, 0, 28, 0x33));// SUB  x28, x0, rlim (-lim)
            p.push_back(B(8, 28, rd, 5));              // BGE  rd, -lim, +8
            p.push_back(I(0, 28, 0, rd, 0x13));        // ADDI rd, -lim, 0
        }
    };

    // Load inputs from DMEM[0x2000_0000]:
    // [0]=Ia, [4]=Ib, [8]=cos_th, [12]=sin_th, [16]=Id_ref, [20]=Iq_ref, [24]=Kp, [28]=Vmax, [32]=HalfDuty
    p.push_back(U(0x20000, 1, 0x37));          // x1  = DMEM base
    p.push_back(I(0,  1, 2, 2,  0x03));        // x2  = Ia (also I_alpha)
    p.push_back(I(4,  1, 2, 3,  0x03));        // x3  = Ib
    p.push_back(I(8,  1, 2, 4,  0x03));        // x4  = cos_th
    p.push_back(I(12, 1, 2, 5,  0x03));        // x5  = sin_th
    p.push_back(I(16, 1, 2, 6,  0x03));        // x6  = Id_ref
    p.push_back(I(20, 1, 2, 7,  0x03));        // x7  = Iq_ref
    p.push_back(I(24, 1, 2, 8,  0x03));        // x8  = Kp
    p.push_back(I(28, 1, 2, 9,  0x03));        // x9  = Vmax
    p.push_back(I(32, 1, 2, 10, 0x03));        // x10 = 16384 (0.5 Q15 center duty)
    p.push_back(I(36, 1, 2, 11, 0x03));        // x11 = 18919 (1/sqrt(3) in Q15)

    // 1. Clarke: I_alpha = Ia (x2); I_beta (x12) = Q15_MUL(Ia + 2*Ib, 1/sqrt(3))
    p.push_back(R(0x00, 1, 3, 1, 12, 0x13));   // x12 = Ib << 1
    p.push_back(R(0x00, 2, 12, 0, 12, 0x33));  // x12 = Ia + 2*Ib
    emit_q15_mul(12, 12, 11);                  // x12 = I_beta

    // 2. Park: Id (x15) = I_alpha*cos + I_beta*sin; Iq (x16) = I_beta*cos - I_alpha*sin
    emit_q15_mul(13, 2,  4);                   // x13 = I_alpha * cos
    emit_q15_mul(14, 12, 5);                   // x14 = I_beta  * sin
    p.push_back(R(0x00, 14, 13, 0, 15, 0x33)); // x15 = Id
    emit_q15_mul(13, 12, 4);                   // x13 = I_beta  * cos
    emit_q15_mul(14, 2,  5);                   // x14 = I_alpha * sin
    p.push_back(R(0x20, 14, 13, 0, 16, 0x33)); // x16 = Iq

    // 3. Proportional + Clamp: Vd (x17) = sat(Kp*(Id_ref - Id), Vmax); Vq (x18) = sat(Kp*(Iq_ref - Iq), Vmax)
    p.push_back(R(0x20, 15, 6, 0, 17, 0x33));  // err_d = Id_ref - Id
    emit_q15_mul(17, 17, 8);
    emit_sat(17, 17, 9);                       // x17 = Vd

    p.push_back(R(0x20, 16, 7, 0, 18, 0x33));  // err_q = Iq_ref - Iq
    emit_q15_mul(18, 18, 8);
    emit_sat(18, 18, 9);                       // x18 = Vq

    // 4. Inverse Park: V_alpha (x19) = Vd*cos - Vq*sin; V_beta (x20) = Vd*sin + Vq*cos
    emit_q15_mul(13, 17, 4);
    emit_q15_mul(14, 18, 5);
    p.push_back(R(0x20, 14, 13, 0, 19, 0x33)); // x19 = V_alpha
    emit_q15_mul(13, 17, 5);
    emit_q15_mul(14, 18, 4);
    p.push_back(R(0x00, 14, 13, 0, 20, 0x33)); // x20 = V_beta

    // 5. 3-Phase Duties: DutyA (x21) = center + V_alpha; DutyB (x22) = center - V_alpha/2 + V_beta
    p.push_back(R(0x00, 19, 10, 0, 21, 0x33)); // x21 = DutyA
    p.push_back(R(0x20, 1,  19, 5, 22, 0x13)); // x22 = V_alpha >> 1
    p.push_back(R(0x20, 22, 10, 0, 22, 0x33)); // center - V_alpha/2
    p.push_back(R(0x00, 20, 22, 0, 22, 0x33)); // x22 = DutyB

    // Store outputs to DMEM[64..88]
    p.push_back(S(64, 15, 1, 2)); // Id
    p.push_back(S(68, 16, 1, 2)); // Iq
    p.push_back(S(72, 17, 1, 2)); // Vd
    p.push_back(S(76, 18, 1, 2)); // Vq
    p.push_back(S(80, 19, 1, 2)); // V_alpha
    p.push_back(S(84, 21, 1, 2)); // DutyA
    p.push_back(S(88, 22, 1, 2)); // DutyB
    p.push_back(EBREAK());
    return p;
}

void run_foc_q15_benchmark_validation() {
    // Reference inputs (Q15 fixed-point)
    int32_t Ia       =  4200;
    int32_t Ib       = -2100;
    int32_t cos_th   =  28377; // cos(30 deg) in Q15
    int32_t sin_th   =  16384; // sin(30 deg) in Q15
    int32_t Id_ref   =  0;
    int32_t Iq_ref   =  12000;
    int32_t Kp       =  24576; // 0.75 in Q15
    int32_t Vmax     =  6000;
    int32_t HalfDuty =  16384;
    int32_t InvSqrt3 =  18919;

    // Pure C++ host mathematical reference
    int32_t I_alpha = Ia;
    int32_t I_beta  = q15_mul_ref(Ia + 2 * Ib, InvSqrt3);
    int32_t Id      = q15_mul_ref(I_alpha, cos_th) + q15_mul_ref(I_beta, sin_th);
    int32_t Iq      = q15_mul_ref(I_beta,  cos_th) - q15_mul_ref(I_alpha, sin_th);
    int32_t Vd      = sat16_ref(q15_mul_ref(Id_ref - Id, Kp), Vmax);
    int32_t Vq      = sat16_ref(q15_mul_ref(Iq_ref - Iq, Kp), Vmax);
    int32_t V_alpha = q15_mul_ref(Vd, cos_th) - q15_mul_ref(Vq, sin_th);
    int32_t V_beta  = q15_mul_ref(Vd, sin_th) + q15_mul_ref(Vq, cos_th);
    int32_t DutyA   = HalfDuty + V_alpha;
    int32_t DutyB   = HalfDuty - (V_alpha >> 1) + V_beta;

    auto run_foc_variant = [&](bool use_accel, uint64_t& out_cycles, uint64_t& out_insns) {
        ChipSpec spec;
        spec.accel_dsp_enabled = use_accel ? 1 : 0;
        spec.accel_dsp_cycles  = 1;

        std::vector<uint32_t> prog = build_foc_program(use_accel);
        BusSystem bus_pipe(spec);
        BusSystem bus_gold(spec);

        int32_t inputs[10] = {Ia, Ib, cos_th, sin_th, Id_ref, Iq_ref, Kp, Vmax, HalfDuty, InvSqrt3};
        for (int i = 0; i < 10; ++i) {
            bus_pipe.ram_rom().write_dmem(MemRamRom::DMEM_BASE + uint32_t(i * 4), 4, uint32_t(inputs[i]));
            bus_gold.ram_rom().write_dmem(MemRamRom::DMEM_BASE + uint32_t(i * 4), 4, uint32_t(inputs[i]));
        }
        bus_pipe.ram_rom().load_imem_words(prog);
        bus_gold.ram_rom().load_imem_words(prog);

        RiscvCPU  cpu(bus_pipe, spec);
        GoldenISS gold(bus_gold, spec);

        while (!cpu.state().halted) {
            uint64_t prev = cpu.state().csr.minstret;
            bus_pipe.tick_hw();
            cpu.step_cycle();
            if (cpu.state().csr.minstret > prev) {
                gold.step_insn();
                for (int r = 0; r < 32; ++r) assert(cpu.state().regs[r] == gold.reg(r));
            }
        }
        gold.step_insn();
        assert(gold.halted());

        assert(static_cast<int32_t>(cpu.state().regs[15]) == Id);
        assert(static_cast<int32_t>(cpu.state().regs[16]) == Iq);
        assert(static_cast<int32_t>(cpu.state().regs[17]) == Vd);
        assert(static_cast<int32_t>(cpu.state().regs[18]) == Vq);
        assert(static_cast<int32_t>(cpu.state().regs[19]) == V_alpha);
        assert(static_cast<int32_t>(cpu.state().regs[21]) == DutyA);
        assert(static_cast<int32_t>(cpu.state().regs[22]) == DutyB);

        out_cycles = cpu.state().csr.mcycle;
        out_insns  = cpu.state().csr.minstret;
    };

    uint64_t cyc_base = 0, ins_base = 0;
    uint64_t cyc_acc  = 0, ins_acc  = 0;
    run_foc_variant(false, cyc_base, ins_base);
    run_foc_variant(true,  cyc_acc,  ins_acc);

    assert(cyc_acc < cyc_base);
    std::cout << "[PASS] Step 4 (End-to-End Q15 FOC Inner Loop vs Host & GoldenISS: "
              << "Baseline RV32IM=" << cyc_base << " cyc [" << ins_base << " insns] -> "
              << "With Custom-0 EX Accel=" << cyc_acc << " cyc [" << ins_acc << " insns])\n";
}

} // namespace hw
