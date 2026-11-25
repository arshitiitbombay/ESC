#include "../../include/ex_unit.hpp"

namespace esc {

uint32_t ex_eval_alu(AluOp op, uint32_t a, uint32_t b) {
    switch (op) {
        case AluOp::ADD:    return a + b;
        case AluOp::SUB:    return a - b;
        case AluOp::SLL:    return a << (b & 0x1Fu);
        case AluOp::SLT:    return (static_cast<int32_t>(a) < static_cast<int32_t>(b)) ? 1u : 0u;
        case AluOp::SLTU:   return (a < b) ? 1u : 0u;
        case AluOp::XOR:    return a ^ b;
        case AluOp::SRL:    return a >> (b & 0x1Fu);
        case AluOp::SRA:    return static_cast<uint32_t>(static_cast<int32_t>(a) >> (b & 0x1Fu));
        case AluOp::OR:     return a | b;
        case AluOp::AND:    return a & b;
        case AluOp::PASS_B: return b;
        default:            return 0u;
    }
}

} // namespace esc
