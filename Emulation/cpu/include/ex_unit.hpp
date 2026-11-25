#ifndef ESC_EX_UNIT_HPP
#define ESC_EX_UNIT_HPP

#include "pipeline_regs.hpp"
#include <cstdint>

namespace esc {

struct ExInput {
    uint32_t pc       = 0;
    uint32_t pc_plus4 = 0;
    uint8_t  funct3   = 0;
    uint8_t  funct7   = 0;
    uint8_t  rs1      = 0;
    uint32_t op_a     = 0; // Muxed/forwarded operand A
    uint32_t op_b     = 0; // Muxed/forwarded operand B
    uint32_t fwd_rv1  = 0; // Forwarded rs1 (for branch / CSR / addr)
    uint32_t fwd_rv2  = 0; // Forwarded rs2 (for branch / store)
    uint32_t imm      = 0;
    AluOp    alu_op   = AluOp::NONE;
    CsrOp    csr_op   = CsrOp::NONE;
    uint16_t csr_addr = 0;
    const ChipSpec* spec = nullptr;
};

struct ExOutput {
    uint32_t result    = 0;
    bool     csr_write = false;
    uint32_t csr_wdata = 0;
    bool     exc_valid = false;
    uint32_t exc_code  = 0;
    uint32_t exc_tval  = 0;
};

// Sub-unit entry points (implemented in separate files under cpu/src/ex/)
uint32_t ex_eval_alu(AluOp op, uint32_t a, uint32_t b);
uint32_t ex_eval_muldiv(AluOp op, uint32_t a, uint32_t b);
ExOutput ex_eval_csr(const ExInput& in, const CSRState& csr);
ExOutput ex_eval_accel_dsp(const ExInput& in, bool& handled);

} // namespace esc

#endif // ESC_EX_UNIT_HPP
