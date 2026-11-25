#include "../../include/ex_unit.hpp"

namespace esc {

static bool read_csr(const CSRState& csr, uint16_t addr, uint32_t& out) {
    switch (addr) {
        case CSR_MSTATUS:  out = csr.mstatus; return true;
        case CSR_MIE:      out = csr.mie; return true;
        case CSR_MTVEC:    out = csr.mtvec; return true;
        case CSR_MSCRATCH: out = csr.mscratch; return true;
        case CSR_MEPC:     out = csr.mepc; return true;
        case CSR_MCAUSE:   out = csr.mcause; return true;
        case CSR_MTVAL:    out = csr.mtval; return true;
        case CSR_MIP:      out = csr.mip; return true;
        case CSR_MCYCLE:   out = static_cast<uint32_t>(csr.mcycle & 0xFFFFFFFFULL); return true;
        case CSR_MINSTRET: out = static_cast<uint32_t>(csr.minstret & 0xFFFFFFFFULL); return true;
        default:           return false;
    }
}

ExOutput ex_eval_csr(const ExInput& in, const CSRState& csr) {
    ExOutput out;
    if (in.csr_op == CsrOp::MRET || in.csr_op == CsrOp::WFI) {
        return out;
    }

    uint32_t old_val = 0;
    if (!read_csr(csr, in.csr_addr, old_val)) {
        out.exc_valid = true;
        out.exc_code  = EXC_ILLEGAL_INSN;
        out.exc_tval  = in.csr_addr;
        return out;
    }

    out.result = old_val;
    uint32_t src = (in.csr_op == CsrOp::RWI || in.csr_op == CsrOp::RSI || in.csr_op == CsrOp::RCI)
                       ? (in.imm & 0x1Fu)
                       : in.fwd_rv1;

    switch (in.csr_op) {
        case CsrOp::RW:
        case CsrOp::RWI:
            out.csr_write = true;
            out.csr_wdata = src;
            break;
        case CsrOp::RS:
        case CsrOp::RSI:
            out.csr_write = (in.rs1 != 0);
            out.csr_wdata = old_val | src;
            break;
        case CsrOp::RC:
        case CsrOp::RCI:
            out.csr_write = (in.rs1 != 0);
            out.csr_wdata = old_val & ~src;
            break;
        default:
            break;
    }
    return out;
}

} // namespace esc
