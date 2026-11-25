#ifndef ESC_ISA_HPP
#define ESC_ISA_HPP

#include <cstdint>

namespace esc {

// Major 7-bit RISC-V Opcodes (bits [6:0])
enum Opcode : uint8_t {
    OP_LOAD    = 0x03, // 0000011
    OP_CUSTOM0 = 0x0B, // 0001011 (Execute-stage accelerators)
    OP_FENCE   = 0x0F, // 0001111 (Treated as NOP on single in-order core)
    OP_IMM     = 0x13, // 0010011
    OP_AUIPC   = 0x17, // 0010111
    OP_STORE   = 0x23, // 0100011
    OP_CUSTOM1 = 0x2B, // 0101011 (Reserved for future R4/custom ops)
    OP_REG     = 0x33, // 0110011 (RV32I + RV32M)
    OP_LUI     = 0x37, // 0110111
    OP_BRANCH  = 0x63, // 1100011
    OP_JALR    = 0x67, // 1100111
    OP_JAL     = 0x6F, // 1101111
    OP_SYSTEM  = 0x73  // 1110011 (ECALL, EBREAK, MRET, WFI, Zicsr)
};

// Standard RISC-V Machine CSR Addresses
enum CsrAddr : uint16_t {
    CSR_MSTATUS  = 0x300,
    CSR_MIE      = 0x304,
    CSR_MTVEC    = 0x305,
    CSR_MSCRATCH = 0x340,
    CSR_MEPC     = 0x341,
    CSR_MCAUSE   = 0x342,
    CSR_MTVAL    = 0x343,
    CSR_MIP      = 0x344,
    CSR_MCYCLE   = 0xB00,
    CSR_MINSTRET = 0xB02
};

// Machine Exception / Interrupt Cause Codes
enum CauseCode : uint32_t {
    EXC_INSN_MISALIGN  = 0,
    EXC_ILLEGAL_INSN   = 2,
    EXC_BREAKPOINT     = 3,
    EXC_LOAD_MISALIGN  = 4,
    EXC_STORE_MISALIGN = 6,
    EXC_ECALL_M        = 11,

    // Interrupt bit (MSB) + IDs
    IRQ_BIT            = 0x80000000u,
    IRQ_MTI            = 7,
    IRQ_FAULT_OCP      = 16,
    IRQ_ADC_EOC        = 17,
    IRQ_COMM_TMR       = 18,
    IRQ_PWM_RELOAD     = 19,
    IRQ_THROTTLE_RX    = 20
};

// Decoded Execute Operations
enum class AluOp : uint8_t {
    NONE = 0,
    ADD, SUB, SLL, SLT, SLTU, XOR, SRL, SRA, OR, AND,
    PASS_B, // LUI / JAL / JALR link helper
    MUL, MULH, MULHSU, MULHU,
    DIV, DIVU, REM, REMU,
    CUSTOM0
};

enum class BranchOp : uint8_t {
    NONE = 0,
    JAL, JALR,
    BEQ, BNE, BLT, BGE, BLTU, BGEU
};

enum class MemOp : uint8_t {
    NONE = 0,
    LB, LH, LW, LBU, LHU,
    SB, SH, SW
};

enum class CsrOp : uint8_t {
    NONE = 0,
    RW, RS, RC, RWI, RSI, RCI,
    MRET, WFI
};

inline bool is_load_op(MemOp op) {
    return op == MemOp::LB || op == MemOp::LH || op == MemOp::LW ||
           op == MemOp::LBU || op == MemOp::LHU;
}

inline bool is_store_op(MemOp op) {
    return op == MemOp::SB || op == MemOp::SH || op == MemOp::SW;
}

// Immediate extractors matching RV32I bit-slicing
inline uint32_t imm_i(uint32_t insn) {
    return static_cast<uint32_t>(static_cast<int32_t>(insn) >> 20);
}

inline uint32_t imm_s(uint32_t insn) {
    int32_t hi = (static_cast<int32_t>(insn) >> 20) & ~0x1F;
    uint32_t lo = (insn >> 7) & 0x1F;
    return static_cast<uint32_t>(hi) | lo;
}

inline uint32_t imm_b(uint32_t insn) {
    int32_t s   = static_cast<int32_t>(insn & 0x80000000u) >> 19;
    uint32_t b11 = (insn & 0x80u) << 4;
    uint32_t b10_5 = (insn >> 20) & 0x7E0u;
    uint32_t b4_1  = (insn >> 7) & 0x1Eu;
    return static_cast<uint32_t>(s) | b11 | b10_5 | b4_1;
}

inline uint32_t imm_u(uint32_t insn) {
    return insn & 0xFFFFF000u;
}

inline uint32_t imm_j(uint32_t insn) {
    int32_t s      = static_cast<int32_t>(insn & 0x80000000u) >> 11;
    uint32_t b19_12 = insn & 0xFF000u;
    uint32_t b11    = (insn >> 9) & 0x800u;
    uint32_t b10_1  = (insn >> 20) & 0x7FEu;
    return static_cast<uint32_t>(s) | b19_12 | b11 | b10_1;
}

} // namespace esc

#endif // ESC_ISA_HPP
