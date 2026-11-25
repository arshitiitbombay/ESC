#include "../../cpu/include/cpu.hpp"
#include "../include/bus_system.hpp"
#include "../include/validation_suite.hpp"
#include <cassert>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <vector>

// Tiny RV32IM + Custom-0 instruction encoders for clean self-contained tests
namespace asm32 {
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
    return (imm20 << 12) | (uint32_t(rd) << 7) | op;
}
static inline uint32_t J(int32_t imm, uint8_t rd) {
    uint32_t u = uint32_t(imm);
    return (((u >> 20) & 1u) << 31) | (((u >> 1) & 0x3FFu) << 21) |
           (((u >> 11) & 1u) << 20) | (((u >> 12) & 0xFFu) << 12) |
           (uint32_t(rd) << 7) | 0x6Fu;
}

static inline uint32_t ADDI(uint8_t rd, uint8_t rs1, int32_t imm) { return I(imm, rs1, 0, rd, 0x13); }
static inline uint32_t LUI(uint8_t rd, uint32_t imm20)            { return U(imm20, rd, 0x37); }
static inline uint32_t ADD(uint8_t rd, uint8_t rs1, uint8_t rs2)  { return R(0x00, rs2, rs1, 0, rd); }
static inline uint32_t SUB(uint8_t rd, uint8_t rs1, uint8_t rs2)  { return R(0x20, rs2, rs1, 0, rd); }
static inline uint32_t MUL(uint8_t rd, uint8_t rs1, uint8_t rs2)  { return R(0x01, rs2, rs1, 0, rd); }
static inline uint32_t DIV(uint8_t rd, uint8_t rs1, uint8_t rs2)  { return R(0x01, rs2, rs1, 4, rd); }
static inline uint32_t LW(uint8_t rd, uint8_t rs1, int32_t imm)   { return I(imm, rs1, 2, rd, 0x03); }
static inline uint32_t LB(uint8_t rd, uint8_t rs1, int32_t imm)   { return I(imm, rs1, 0, rd, 0x03); }
static inline uint32_t SW(uint8_t rs2, uint8_t rs1, int32_t imm)  { return S(imm, rs2, rs1, 2); }
static inline uint32_t SB(uint8_t rs2, uint8_t rs1, int32_t imm)  { return S(imm, rs2, rs1, 0); }
static inline uint32_t BNE(uint8_t rs1, uint8_t rs2, int32_t imm) { return B(imm, rs2, rs1, 1); }
static inline uint32_t JAL(uint8_t rd, int32_t imm)               { return J(imm, rd); }
static inline uint32_t JALR(uint8_t rd, uint8_t rs1, int32_t imm) { return I(imm, rs1, 0, rd, 0x67); }
static inline uint32_t CSRRW(uint8_t rd, uint16_t csr, uint8_t rs1) { return I(csr, rs1, 1, rd, 0x73); }
static inline uint32_t CSRRS(uint8_t rd, uint16_t csr, uint8_t rs1) { return I(csr, rs1, 2, rd, 0x73); }
static inline uint32_t CSRRSI(uint8_t rd, uint16_t csr, uint8_t uimm) { return I(csr, uimm, 6, rd, 0x73); }
static inline uint32_t MRET()   { return 0x30200073u; }
static inline uint32_t WFI()    { return 0x10500073u; }
static inline uint32_t NOP()    { return ADDI(0, 0, 0); }
static inline uint32_t EBREAK() { return 0x00100073u; }
static inline uint32_t CUSTOM0(uint8_t f7, uint8_t f3, uint8_t rd, uint8_t rs1, uint8_t rs2) {
    return R(f7, rs2, rs1, f3, rd, 0x0B);
}
} // namespace asm32

static void run_until_halt(esc::RiscvCPU& cpu, hw::BusSystem& bus, int max_cycles = 5000) {
    for (int i = 0; i < max_cycles && !cpu.state().halted; ++i) {
        bus.tick_hw();
        cpu.step_cycle();
    }
}

// Test 1: Forwarding, Load-Use Hazard, RV32M (MUL/DIV), Sign-Extended LB
static void test_hazards_and_rv32im(const esc::ChipSpec& base_spec) {
    using namespace asm32;
    hw::BusSystem bus(base_spec);
    esc::RiscvCPU cpu(bus, base_spec);

    std::vector<uint32_t> prog = {
        LUI(1, 0x20000),        // x1 = 0x2000_0000 (DMEM)
        ADDI(2, 0, 10),         // x2 = 10
        ADDI(3, 0, 3),          // x3 = 3
        ADD(4, 2, 3),           // EX->EX & MEM->EX fwd: x4 = 13
        MUL(5, 4, 3),           // multi-cycle MUL (2 cyc): x5 = 39
        DIV(6, 5, 2),           // multi-cycle DIV (32 cyc): x6 = 3
        SW(5, 1, 0),            // DMEM[0] = 39
        LW(7, 1, 0),            // Load-Use producer: x7 = 39
        ADD(8, 7, 6),           // Load-Use consumer (1-cyc stall + MEM_WB fwd): x8 = 42
        ADDI(9, 0, -5),         // x9 = -5 (0xFFFFFFFB)
        SB(9, 1, 4),            // DMEM[4] = 0xFB
        LB(10, 1, 4),           // x10 = -5 (sign-extended)
        EBREAK()
    };
    bus.ram_rom().load_imem_words(prog);
    run_until_halt(cpu, bus);

    assert(cpu.state().halted);
    assert(cpu.state().regs[4] == 13);
    assert(cpu.state().regs[5] == 39);
    assert(cpu.state().regs[6] == 3);
    assert(cpu.state().regs[7] == 39);
    assert(cpu.state().regs[8] == 42);
    assert(static_cast<int32_t>(cpu.state().regs[10]) == -5);
    assert(cpu.state().stat_stalls > 0);
    std::cout << "[PASS] Test 1 (Forwarding, Load-Use Stall, RV32IM, Byte Sign-Ext) | cycles="
              << cpu.state().csr.mcycle << " insns=" << cpu.state().csr.minstret
              << " stalls=" << cpu.state().stat_stalls << "\n";
}

// Test 2: Branch Loop + Flush + Prefetch Fetch Buffer Speedup on Slow IMEM
static uint64_t run_loop_with_imem(int imem_lat, int burst_words, int depth) {
    using namespace asm32;
    esc::ChipSpec spec;
    spec.imem_latency_cycles = imem_lat;
    spec.imem_burst_words    = burst_words;
    spec.fetch_buffer_depth  = depth;

    hw::BusSystem bus(spec);
    esc::RiscvCPU cpu(bus, spec);

    // Sum 1..10 in x2 using loop counter x1
    std::vector<uint32_t> prog = {
        ADDI(1, 0, 10),         // 0x00: x1 = 10
        ADDI(2, 0, 0),          // 0x04: x2 = 0
        ADD(2, 2, 1),           // 0x08: x2 += x1
        ADDI(1, 1, -1),         // 0x0C: x1--
        BNE(1, 0, -8),          // 0x10: if (x1 != 0) goto 0x08
        EBREAK()                // 0x14
    };
    bus.ram_rom().load_imem_words(prog);
    run_until_halt(cpu, bus);

    assert(cpu.state().halted);
    assert(cpu.state().regs[2] == 55);
    return cpu.state().csr.mcycle;
}

// Test 3: Vectored Interrupt (IRQ_ADC_EOC = 17), GPIO MMIO, and MRET
static void test_vectored_irq_and_gpio(const esc::ChipSpec& base_spec) {
    using namespace asm32;
    hw::BusSystem bus(base_spec);
    esc::RiscvCPU cpu(bus, base_spec);

    // Vector table starts at 0x0000_0100 (mtvec = 0x101 -> vectored mode)
    // Main program at 0x0000_0000: configures mtvec, mie (bit 17), mstatus.MIE, loops until x10 != 0
    std::vector<uint32_t> main_prog = {
        ADDI(1, 0, 0x101),      // 0x00: mtvec = 0x100 | vectored(1)
        CSRRW(0, esc::CSR_MTVEC, 1),
        LUI(2, 0x00020),        // 0x08: x2 = 1 << 17 (IRQ_ADC_EOC)
        CSRRW(0, esc::CSR_MIE, 2),
        CSRRSI(0, esc::CSR_MSTATUS, 0x8), // MIE = 1
        ADDI(10, 0, 0),         // 0x14: x10 = 0 (ISR will set x10 = 99)
        // loop: 0x18
        ADDI(11, 11, 1),        // 0x18: spin counter
        BNE(10, 0, 8),          // 0x1C: if x10 != 0 exit loop -> 0x24
        JAL(0, -8),             // 0x20: jump to 0x18
        EBREAK()                // 0x24
    };

    // Vector slot 17 is at 0x100 + 4*17 = 0x144 -> jumps to ISR at 0x200
    // ISR at 0x200: writes GPIO_OUT = 0xAA, clears IRQ 17 via 0x4000_4020, sets x10 = 99, MRET
    std::vector<uint32_t> vec17 = { JAL(0, 0x200 - 0x144) };
    std::vector<uint32_t> isr = {
        LUI(28, 0x40004),       // 0x200: x28 = PORTS_IO base (0x4000_4000)
        ADDI(29, 0, 0xAA),
        SW(29, 28, 0x04),       // GPIO_OUT = 0xAA
        LUI(30, 0x00020),       // 1 << 17
        SW(30, 28, 0x20),       // W1C clear IRQ_ADC_EOC
        ADDI(10, 0, 99),        // Signal main loop
        MRET()
    };

    bus.ram_rom().load_imem_words(main_prog, 0x000);
    bus.ram_rom().load_imem_words(vec17, 0x144);
    bus.ram_rom().load_imem_words(isr, 0x200);

    // Step 25 cycles so CPU enables MIE and enters spin loop, then fire IRQ 17!
    for (int i = 0; i < 25; ++i) {
        bus.tick_hw();
        cpu.step_cycle();
    }
    bus.gpio().assert_irq_line(esc::IRQ_ADC_EOC, true);

    run_until_halt(cpu, bus);
    assert(cpu.state().halted);
    assert(cpu.state().regs[10] == 99);
    assert(bus.gpio().gpio_out() == 0xAAu);
    assert(cpu.state().stat_irqs == 1);
    std::cout << "[PASS] Test 3 (Vectored IRQ_ADC_EOC -> GPIO Ack -> MRET) | irqs="
              << cpu.state().stat_irqs << " cycles=" << cpu.state().csr.mcycle << "\n";
}

// Test 4: Custom-0 EX-Stage Accelerator (enabled vs disabled trap)
static void test_custom_accel() {
    using namespace asm32;
    esc::ChipSpec spec;
    spec.accel_dsp_enabled = 1;
    spec.accel_dsp_cycles  = 1;

    hw::BusSystem bus(spec);
    esc::RiscvCPU cpu(bus, spec);

    // Q15_MUL: 0.5 (16384) * 0.5 (16384) >> 15 = 8192 (0.25 in Q15)
    // SAT_S16: clamp(50000, 32767) = 32767
    std::vector<uint32_t> prog = {
        LUI(1, 4),              // x1 = 16384 (4 << 12)
        CUSTOM0(0x00, 0, 3, 1, 1), // x3 = Q15_MUL(x1, x1) = 8192
        LUI(4, 12),             // x4 = 49152
        LUI(5, 8),
        ADDI(5, 5, -1),         // x5 = 32767
        CUSTOM0(0x02, 0, 6, 4, 5), // x6 = SAT_S16(49152, 32767) = 32767
        EBREAK()
    };
    bus.ram_rom().load_imem_words(prog);
    run_until_halt(cpu, bus);
    assert(cpu.state().halted);
    assert(cpu.state().regs[3] == 8192);
    assert(cpu.state().regs[6] == 32767);
    std::cout << "[PASS] Test 4 (Custom-0 EX DSP Accelerator: Q15_MUL + SAT_S16)\n";
}

// Test 5: Multi-Cycle DMEM Stalls (mem_busy), RAW on x0, and JALR with Forwarded rs1
static void test_mem_stall_jalr_and_x0() {
    using namespace asm32;
    esc::ChipSpec spec;
    spec.dmem_read_cycles  = 4;
    spec.dmem_write_cycles = 3;

    hw::BusSystem bus(spec);
    esc::RiscvCPU cpu(bus, spec);

    std::vector<uint32_t> prog = {
        ADDI(0, 0, 123),        // 0x00: write to x0 (must remain 0)
        ADDI(1, 0, 5),          // 0x04: RAW on x0 -> x1 must be 5, not 128
        LUI(2, 0x20000),        // 0x08: DMEM base
        ADDI(3, 0, 77),         // 0x0C: x3 = 77
        SW(3, 2, 0),            // 0x10: 3-cycle DMEM write
        LW(4, 2, 0),            // 0x14: 4-cycle DMEM read
        ADD(5, 4, 3),           // 0x18: Load-Use + multi-cycle MEM stall -> x5 = 154
        ADDI(6, 0, 0x30),       // 0x1C: target in x6 (forwarded into JALR)
        JALR(7, 6, 0),          // 0x20: jump to 0x30, link x7 = 0x24
        ADDI(8, 0, 999),        // 0x24: poison (must be flushed)
        NOP(),                  // 0x28
        NOP(),                  // 0x2C
        ADDI(8, 0, 11),         // 0x30: landing target -> x8 = 11
        EBREAK()                // 0x34
    };
    bus.ram_rom().load_imem_words(prog);
    run_until_halt(cpu, bus);

    assert(cpu.state().halted);
    assert(cpu.state().regs[0] == 0);
    assert(cpu.state().regs[1] == 5);
    assert(cpu.state().regs[5] == 154);
    assert(cpu.state().regs[7] == 0x24);
    assert(cpu.state().regs[8] == 11);
    std::cout << "[PASS] Test 5 (Multi-Cycle DMEM Stall, RAW on x0, Forwarded JALR) | cycles="
              << cpu.state().csr.mcycle << " stalls=" << cpu.state().stat_stalls << "\n";
}

// Test 6: Synchronous Exceptions (Misaligned Load & Disabled Custom-0) + WFI Sleep/Wake
static void test_exceptions_and_wfi() {
    using namespace asm32;

    // 6A: EXC_LOAD_MISALIGN -> trap handler verifies mcause/mtval & skips poison
    {
        esc::ChipSpec spec;
        hw::BusSystem bus(spec);
        esc::RiscvCPU cpu(bus, spec);

        std::vector<uint32_t> prog = {
            ADDI(1, 0, 0x100),          // 0x00: direct mtvec = 0x100
            CSRRW(0, esc::CSR_MTVEC, 1),
            LUI(2, 0x20000),            // 0x08: DMEM base
            LW(3, 2, 2),                // 0x0C: misaligned load 0x2000_0002 -> traps!
            ADDI(4, 0, 888),            // 0x10: poison (flushed)
            ADDI(4, 0, 22),             // 0x14: resumed here after MRET
            EBREAK()                    // 0x18
        };
        std::vector<uint32_t> trap = {
            CSRRS(10, esc::CSR_MCAUSE, 0), // 0x100: x10 = 4 (EXC_LOAD_MISALIGN)
            CSRRS(11, esc::CSR_MTVAL, 0),  // 0x104: x11 = 0x2000_0002
            CSRRS(12, esc::CSR_MEPC, 0),   // 0x108: x12 = 0x0C
            ADDI(12, 12, 8),               // 0x10C: skip faulting LW + poison
            CSRRW(0, esc::CSR_MEPC, 12),   // 0x110: write mepc (commits in WB)
            NOP(),                         // 0x114: allow CSR write to reach WB
            NOP(),                         // 0x118
            MRET()                         // 0x11C
        };
        bus.ram_rom().load_imem_words(prog, 0x000);
        bus.ram_rom().load_imem_words(trap, 0x100);
        run_until_halt(cpu, bus);

        assert(cpu.state().halted);
        assert(cpu.state().regs[10] == esc::EXC_LOAD_MISALIGN);
        assert(cpu.state().regs[11] == 0x20000002u);
        assert(cpu.state().regs[4] == 22);
    }

    // 6B: Disabled Custom-0 raises EXC_ILLEGAL_INSN (mcause = 2)
    {
        esc::ChipSpec spec;
        spec.accel_dsp_enabled = 0;
        hw::BusSystem bus(spec);
        esc::RiscvCPU cpu(bus, spec);

        std::vector<uint32_t> prog = {
            ADDI(1, 0, 0x100),
            CSRRW(0, esc::CSR_MTVEC, 1),
            CUSTOM0(0x00, 0, 3, 1, 1),  // Disabled -> EXC_ILLEGAL_INSN
            EBREAK()
        };
        std::vector<uint32_t> trap = {
            CSRRS(10, esc::CSR_MCAUSE, 0),
            EBREAK()
        };
        bus.ram_rom().load_imem_words(prog, 0x000);
        bus.ram_rom().load_imem_words(trap, 0x100);
        run_until_halt(cpu, bus);

        assert(cpu.state().halted);
        assert(cpu.state().regs[10] == esc::EXC_ILLEGAL_INSN);
    }

    // 6C: WFI sleep & wake on IRQ_MTI (MTIME >= MTIMECMP)
    {
        esc::ChipSpec spec;
        hw::BusSystem bus(spec);
        esc::RiscvCPU cpu(bus, spec);

        std::vector<uint32_t> prog = {
            LUI(20, 0x40000),              // 0x00: SYS_TIMER base
            ADDI(21, 0, 60),               // 0x04: wake at MTIME = 60
            SW(21, 20, 0x08),              // 0x08: MTIMECMP_LO = 60
            SW(0,  20, 0x0C),              // 0x0C: MTIMECMP_HI = 0
            ADDI(1, 0, 0x101),             // 0x10: vectored mtvec = 0x100 | 1
            CSRRW(0, esc::CSR_MTVEC, 1),
            ADDI(2, 0, 1 << 7),            // 0x18: enable IRQ_MTI (bit 7)
            CSRRW(0, esc::CSR_MIE, 2),
            CSRRSI(0, esc::CSR_MSTATUS, 0x8), // 0x20: global MIE = 1
            WFI(),                         // 0x24: sleep until MTIME >= 60
            NOP(),                         // 0x28
            ADDI(15, 0, 55),               // 0x2C: runs after wake + MRET
            EBREAK()                       // 0x30
        };
        // Vector 7 at 0x100 + 4*7 = 0x11C -> jump to 0x200
        std::vector<uint32_t> vec7 = { JAL(0, 0x200 - 0x11C) };
        std::vector<uint32_t> isr7 = {
            ADDI(22, 0, -1),               // 0x200: 0xFFFFFFFF
            SW(22, 20, 0x0C),              // 0x204: MTIMECMP_HI = 0xFFFFFFFF (clear IRQ_MTI)
            ADDI(14, 0, 1),                // 0x208: mark ISR ran
            MRET()                         // 0x20C
        };
        bus.ram_rom().load_imem_words(prog, 0x000);
        bus.ram_rom().load_imem_words(vec7, 0x11C);
        bus.ram_rom().load_imem_words(isr7, 0x200);
        run_until_halt(cpu, bus);

        assert(cpu.state().halted);
        assert(cpu.state().regs[14] == 1);
        assert(cpu.state().regs[15] == 55);
        assert(cpu.state().stat_irqs == 1);
        assert(cpu.state().csr.mcycle >= 60);
    }

    std::cout << "[PASS] Test 6 (Misaligned Load, Illegal Custom-0, WFI Sleep + MTI Wake)\n";
}

// Test 7: Unlisted Opcodes/Funct7/CSRs + 3 Corner-Case Hazards (CSR->CSR Fwd, Older Exc vs Branch, In-Flight IMEM Burst IRQ)
static void test_illegal_opcodes_and_corner_hazards() {
    using namespace asm32;

    // 7A: Unlisted opcode (0x53 FP), bad funct7 (0x7F in OP_REG), unknown CSR (0x999),
    //     AND older exception in EX_MEM suppressing a younger JAL in ID_EX
    {
        esc::ChipSpec spec;
        hw::BusSystem bus(spec);
        esc::RiscvCPU cpu(bus, spec);

        uint32_t bad_major_op = 0x00000053u;             // Opcode 0x53 (not in RV32IM table)
        uint32_t bad_funct7   = R(0x7F, 2, 1, 0, 3);     // Valid OP_REG (0x33), invalid funct7=0x7F
        uint32_t bad_csr      = CSRRS(4, 0x999, 0);      // Unimplemented CSR 0x999

        std::vector<uint32_t> prog = {
            ADDI(1, 0, 0x100),
            CSRRW(0, esc::CSR_MTVEC, 1),
            bad_major_op,               // 0x08: traps #1 (followed immediately by JAL!)
            JAL(15, 0x40),              // 0x0C: younger JAL in ID_EX when bad_major_op is in EX_MEM (must NOT fire!)
            bad_funct7,                 // 0x10: traps #2 (resumed here after trap #1 skips 0x08 & 0x0C)
            bad_csr,                    // 0x14: traps #3
            ADDI(20, 0, 77),            // 0x18: reached after all 3 illegal instruction traps
            EBREAK()                    // 0x1C
        };
        // Trap handler counts illegal instruction traps in x10, records last mtval in x11, advances mepc
        std::vector<uint32_t> trap = {
            CSRRS(12, esc::CSR_MCAUSE, 0),
            ADDI(10, 10, 1),            // x10++ (trap counter)
            CSRRS(11, esc::CSR_MTVAL, 0),
            CSRRS(13, esc::CSR_MEPC, 0),
            // If mepc == 0x08 (trap #1), advance by 8 to skip the younger JAL at 0x0C; else advance by 4
            ADDI(14, 0, 0x08),
            BNE(13, 14, 12),            // if mepc != 0x08 -> goto +12
            ADDI(13, 13, 8),
            JAL(0, 8),
            ADDI(13, 13, 4),
            CSRRW(0, esc::CSR_MEPC, 13),
            MRET()
        };
        bus.ram_rom().load_imem_words(prog, 0x000);
        bus.ram_rom().load_imem_words(trap, 0x100);
        run_until_halt(cpu, bus);

        assert(cpu.state().halted);
        assert(cpu.state().regs[10] == 3); // All 3 illegal instructions trapped!
        assert(cpu.state().regs[12] == esc::EXC_ILLEGAL_INSN);
        assert(cpu.state().regs[15] == 0); // Younger JAL behind bad_major_op never committed
        assert(cpu.state().regs[20] == 77);
    }

    // 7B: 0-Cycle Back-to-Back CSR -> CSR RAW Forwarding (EX_MEM -> EX and MEM_WB -> EX)
    {
        esc::ChipSpec spec;
        hw::BusSystem bus(spec);
        esc::RiscvCPU cpu(bus, spec);

        std::vector<uint32_t> prog = {
            ADDI(1, 0, 0x50),
            CSRRW(0, esc::CSR_MSCRATCH, 1),  // Writes 0x50 to mscratch
            CSRRS(2, esc::CSR_MSCRATCH, 0),  // 0-gap EX_MEM->EX CSR read: x2 must be 0x50!
            CSRRSI(3, esc::CSR_MSCRATCH, 5), // 1-gap read (x3=0x50) & set bits -> mscratch=0x55
            CSRRS(4, esc::CSR_MSCRATCH, 0),  // 0-gap EX_MEM->EX CSR read: x4 must be 0x55!
            EBREAK()
        };
        bus.ram_rom().load_imem_words(prog);
        run_until_halt(cpu, bus);

        assert(cpu.state().halted);
        assert(cpu.state().regs[2] == 0x50);
        assert(cpu.state().regs[3] == 0x50);
        assert(cpu.state().regs[4] == 0x55);
    }

    // 7C: Interrupt during in-flight IMEM burst (imem_lat=4, burst=4) right after jump
    //     Verifies oldest_uncommitted_pc uses pending_burst.front().pc (0x40), NOT fetch_pc (0x50)
    {
        esc::ChipSpec spec;
        spec.imem_latency_cycles = 4;
        spec.imem_burst_words    = 4;
        spec.fetch_buffer_depth  = 8;

        hw::BusSystem bus(spec);
        esc::RiscvCPU cpu(bus, spec);

        std::vector<uint32_t> prog0 = {
            ADDI(1, 0, 0x101),               // 0x00: vectored mtvec = 0x100 | 1
            CSRRW(0, esc::CSR_MTVEC, 1),
            LUI(2, 0x00020),                 // 0x08: enable IRQ_ADC_EOC (17)
            CSRRW(0, esc::CSR_MIE, 2),
            CSRRSI(0, esc::CSR_MSTATUS, 0x8),// 0x10: MIE = 1
            JAL(0, 0x40 - 0x14)              // 0x14: jump to 0x40 (flushes fetch queue, starts 4-cyc burst at 0x40)
        };
        // Target block at 0x40: first word (0x40) sets x5 = 123. If mepc skipped the burst to 0x50, x5 would stay 0!
        std::vector<uint32_t> prog40 = {
            ADDI(5, 0, 123),                 // 0x40: MUST execute after MRET!
            ADDI(6, 5, 1),                   // 0x44: x6 = 124
            EBREAK()                         // 0x48
        };
        std::vector<uint32_t> vec17 = { JAL(0, 0x200 - 0x144) };
        std::vector<uint32_t> isr17 = {
            LUI(28, 0x40004),
            LUI(30, 0x00020),
            SW(30, 28, 0x20),                // Clear IRQ 17
            ADDI(10, 0, 1),
            MRET()
        };
        bus.ram_rom().load_imem_words(prog0,  0x000);
        bus.ram_rom().load_imem_words(prog40, 0x040);
        bus.ram_rom().load_imem_words(vec17,  0x144);
        bus.ram_rom().load_imem_words(isr17,  0x200);

        // Step until right when the JAL redirect has started the 4-cycle burst at 0x40 (burst_pending == true)
        bool fired = false;
        for (int i = 0; i < 200 && !cpu.state().halted; ++i) {
            bus.tick_hw();
            cpu.step_cycle();
            if (!fired && cpu.state().fetch_q.burst_pending &&
                !cpu.state().fetch_q.pending_burst.empty() &&
                cpu.state().fetch_q.pending_burst.front().pc == 0x40u &&
                cpu.state().fetch_q.fifo.empty() &&
                !cpu.state().if_id.valid && !cpu.state().id_ex.valid && !cpu.state().ex_mem.valid) {
                bus.gpio().assert_irq_line(esc::IRQ_ADC_EOC, true);
                fired = true;
            }
        }
        assert(fired);
        assert(cpu.state().halted);
        assert(cpu.state().regs[10] == 1);
        assert(cpu.state().regs[5] == 123); // Proves 0x40 was NOT skipped on MRET!
        assert(cpu.state().regs[6] == 124);
    }

    std::cout << "[PASS] Test 7 (Unlisted Opcodes/Funct7/CSR, CSR->CSR Fwd, In-Flight Burst IRQ mepc)\n";
}

// Test 8: PMSM Closed-Loop Hardware Flow (RISC-V -> PWM3PH -> MotorPlant -> ADC -> IRQ_ADC_EOC -> CSV)
static void test_pmsm_pwm_motor_adc(const esc::ChipSpec& cpu_spec, const hw::MotorHwSpec& base_hw) {
    using namespace asm32;
    hw::MotorHwSpec hw_spec = base_hw;
    hw_spec.motor_type = hw::MotorType::PMSM;
    hw_spec.shunt_mode = hw::ShuntMode::INLINE;

    hw::BusSystem bus(cpu_spec, hw_spec);
    esc::RiscvCPU cpu(bus, cpu_spec);
    if (hw_spec.csv_log_enabled) {
        bus.logger().open(hw_spec.csv_log_path, hw_spec.csv_log_stride);
    }

    std::vector<uint32_t> main_prog = {
        ADDI(1, 0, 0x101),               // 0x00: mtvec = 0x100 | vectored
        CSRRW(0, esc::CSR_MTVEC, 1),     // 0x04
        LUI(2, 0x00020),                 // 0x08: 1 << 17 (IRQ_ADC_EOC)
        CSRRW(0, esc::CSR_MIE, 2),       // 0x0C
        CSRRSI(0, esc::CSR_MSTATUS, 8),  // 0x10: MIE = 1

        LUI(3, 0x40001),                 // 0x14: PWM3PH base
        ADDI(4, 0, 1250),                // 0x18: 80 kHz center-aligned @ 200 MHz
        SW(4, 3, 0x04),                  // 0x1C: PWM_PERIOD
        ADDI(4, 0, 10),                  // 0x20
        SW(4, 3, 0x08),                  // 0x24: PWM_DEADTIME
        ADDI(4, 0, 800),                 // 0x28
        SW(4, 3, 0x0C),                  // 0x2C: PWM_DUTY_A
        ADDI(4, 0, 500),                 // 0x30
        SW(4, 3, 0x10),                  // 0x34: PWM_DUTY_B
        SW(4, 3, 0x14),                  // 0x38: PWM_DUTY_C
        ADDI(4, 0, 0x3F),                // 0x3C
        SW(4, 3, 0x18),                  // 0x40: PWM_OUT_MASK = 0x3F

        LUI(5, 0x40002),                 // 0x44: ADC base
        LUI(4, 0x00010),                 // 0x48: bit 16 (EOC_IRQ_EN)
        ADDI(4, 4, 0x701),               // 0x4C: CH_MASK = 0x07 (Ia,Ib,Ic) | HW_TRIG_EN
        SW(4, 5, 0x00),                  // 0x50: ADC_CTRL

        ADDI(4, 0, 0x5),                 // 0x54: EN | ADC_TRIG_EN
        SW(4, 3, 0x00),                  // 0x58: PWM_CTRL

        ADDI(12, 0, 0),                  // 0x5C: x12 = ADC ISR count
        ADDI(13, 0, 3),                  // 0x60: stop after 3 ADC interrupts
        BNE(12, 13, 8),                  // 0x64: if x12 != 3 -> 0x6C
        EBREAK(),                        // 0x68
        JAL(0, -8)                       // 0x6C -> 0x64
    };

    std::vector<uint32_t> vec17 = { JAL(0, 0x200 - 0x144) };
    std::vector<uint32_t> isr = {
        LUI(28, 0x40002),                // 0x200: ADC base
        LW(14, 28, 0x08),                // x14 = ADC_CH0_IA
        LW(15, 28, 0x0C),                // x15 = ADC_CH1_IB
        ADDI(29, 0, 1),
        SW(29, 28, 0x04),                // W1C EOC_FLAG
        ADDI(12, 12, 1),                 // x12++
        MRET()
    };

    bus.ram_rom().load_imem_words(main_prog, 0x000);
    bus.ram_rom().load_imem_words(vec17, 0x144);
    bus.ram_rom().load_imem_words(isr, 0x200);

    bus.plant().set_mechanical_state(0.2, 0.0);
    run_until_halt(cpu, bus, 10000);
    bus.logger().close();

    assert(cpu.state().halted);
    assert(cpu.state().regs[12] == 3);
    assert(cpu.state().regs[14] > 2048); // Positive Ia sensed by ADC (> midpoint 2048)
    assert(bus.plant().state().ia > 0.5);
    std::cout << "[PASS] Test 8 (PMSM PWM->Motor->ADC IRQ->CSV) | ia=" << bus.plant().state().ia
              << "A adc_ia=" << cpu.state().regs[14] << " rpm=" << bus.plant().rpm()
              << " cycles=" << cpu.state().csr.mcycle << "\n";
}

// Test 9: BLDC 6-Step Floating Phase (Hi-Z) Authentic BEMF + Low-Side Shunt Toggle
static void test_bldc_hiz_and_shunt_toggle(const esc::ChipSpec& cpu_spec, const hw::MotorHwSpec& base_hw) {
    hw::MotorHwSpec hw_spec = base_hw;
    hw_spec.motor_type = hw::MotorType::BLDC;
    hw_spec.shunt_mode = hw::ShuntMode::LOW_SIDE;

    hw::BusSystem bus(cpu_spec, hw_spec);
    bus.plant().set_mechanical_state(0.05, 1000.0); // ~9549 RPM

    int lat = 0;
    bus.write_data(0x40001004u, 4, 1250, lat); // PWM_PERIOD
    bus.write_data(0x40001008u, 4, 10,   lat); // PWM_DEADTIME
    bus.write_data(0x4000100Cu, 4, 800,  lat); // DUTY_A
    bus.write_data(0x40001010u, 4, 0,    lat); // DUTY_B (low-side ON)
    bus.write_data(0x40001018u, 4, 0x07, lat); // OUT_MASK: C=00 (Hi-Z), B=01 (BL only), A=11 (AH+AL)
    bus.write_data(0x40001000u, 4, 0x5,  lat); // EN | ADC_TRIG_EN
    bus.write_data(0x40002000u, 4, 0x7F01, lat); // ADC HW_TRIG_EN

    for (int i = 0; i < 2000; ++i) {
        bus.tick_hw();
    }

    const hw::MotorState& ms = bus.plant().state();
    assert(std::abs(ms.ic) < 1e-3);
    assert(ms.vc > 1.0 && ms.vc < hw_spec.v_bus - 1.0);
    assert(ms.ia > 0.5 && ms.ib < -0.5);

    uint32_t adc_vc = 0;
    bus.read_data(0x40002020u, 4, adc_vc, lat);
    assert(adc_vc > 100 && adc_vc < 4000);

    std::cout << "[PASS] Test 9 (BLDC 6-Step Hi-Z Floating BEMF + Low-Side Shunt) | ia="
              << ms.ia << "A ic=" << ms.ic << "A vc=" << ms.vc << "V (adc_vc=" << adc_vc << ")\n";
}

int main() {
    esc::ChipSpec spec;
    if (!esc::load_chip_spec("spec/chip_spec.txt", spec)) {
        std::cout << "[INFO] Using built-in default ChipSpec (spec/chip_spec.txt not in CWD)\n";
    } else {
        std::cout << "[INFO] Loaded spec/chip_spec.txt (imem_lat=" << spec.imem_latency_cycles
                  << ", burst=" << spec.imem_burst_words
                  << ", accel_dsp=" << spec.accel_dsp_enabled << ")\n";
    }

    hw::MotorHwSpec hw_spec;
    if (!hw::load_motor_hw_spec("spec/motor_spec.txt", hw_spec)) {
        std::cout << "[INFO] Using built-in default MotorHwSpec (spec/motor_spec.txt not in CWD)\n";
    } else {
        std::cout << "[INFO] Loaded spec/motor_spec.txt (cpu_clk=" << (hw_spec.cpu_clk_hz / 1e6)
                  << " MHz, pwm_mult=" << hw_spec.pwm_clk_mult
                  << ", motor=" << (hw_spec.motor_type == hw::MotorType::PMSM ? "PMSM" : "BLDC")
                  << ", shunt=" << (hw_spec.shunt_mode == hw::ShuntMode::INLINE ? "INLINE" : "LOW_SIDE")
                  << ")\n";
    }

    test_hazards_and_rv32im(spec);

    uint64_t slow_no_buf = run_loop_with_imem(4, 1, 1);
    uint64_t slow_burst  = run_loop_with_imem(4, 4, 8);
    assert(slow_burst < slow_no_buf);
    std::cout << "[PASS] Test 2 (IMEM Prefetch Buffer on 4-cycle IMEM: no-buf="
              << slow_no_buf << " cycles vs burst-4=" << slow_burst << " cycles)\n";

    test_vectored_irq_and_gpio(spec);
    test_custom_accel();
    test_mem_stall_jalr_and_x0();
    test_exceptions_and_wfi();
    test_illegal_opcodes_and_corner_hazards();
    test_pmsm_pwm_motor_adc(spec, hw_spec);
    test_bldc_hiz_and_shunt_toggle(spec, hw_spec);

    hw::run_trace_analyzer_audit();
    hw::run_all_57_instructions_suite();
    hw::run_lockstep_random_fuzzer();
    hw::run_foc_q15_benchmark_validation();

    std::cout << "\nALL EMULATOR TESTS PASSED.\n";
    return 0;
}
