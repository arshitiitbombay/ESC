#include "../../include/ex_unit.hpp"

namespace esc {

uint32_t ex_eval_muldiv(AluOp op, uint32_t a, uint32_t b) {
    int32_t sa = static_cast<int32_t>(a);
    int32_t sb = static_cast<int32_t>(b);

    switch (op) {
        case AluOp::MUL: {
            int64_t p = static_cast<int64_t>(sa) * static_cast<int64_t>(sb);
            return static_cast<uint32_t>(p & 0xFFFFFFFFLL);
        }
        case AluOp::MULH: {
            int64_t p = static_cast<int64_t>(sa) * static_cast<int64_t>(sb);
            return static_cast<uint32_t>((p >> 32) & 0xFFFFFFFFLL);
        }
        case AluOp::MULHSU: {
            int64_t p = static_cast<int64_t>(sa) * static_cast<int64_t>(static_cast<uint64_t>(b));
            return static_cast<uint32_t>((p >> 32) & 0xFFFFFFFFLL);
        }
        case AluOp::MULHU: {
            uint64_t p = static_cast<uint64_t>(a) * static_cast<uint64_t>(b);
            return static_cast<uint32_t>((p >> 32) & 0xFFFFFFFFULL);
        }
        case AluOp::DIV: {
            if (b == 0) return 0xFFFFFFFFu;
            if (sa == INT32_MIN && sb == -1) return static_cast<uint32_t>(INT32_MIN);
            return static_cast<uint32_t>(sa / sb);
        }
        case AluOp::DIVU: {
            if (b == 0) return 0xFFFFFFFFu;
            return a / b;
        }
        case AluOp::REM: {
            if (b == 0) return a;
            if (sa == INT32_MIN && sb == -1) return 0u;
            return static_cast<uint32_t>(sa % sb);
        }
        case AluOp::REMU: {
            if (b == 0) return a;
            return a % b;
        }
        default:
            return 0u;
    }
}

} // namespace esc
