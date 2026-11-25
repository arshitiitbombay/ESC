#include "../include/golden_iss.hpp"
#include "../../cpu/include/ex_unit.hpp"
#include <algorithm>

namespace hw {

using namespace esc;

GoldenISS::GoldenISS(BusSystem& bus, const ChipSpec& spec)
    : bus_(bus), spec_(spec) {
    reset(0);
}

void GoldenISS::reset(uint32_t boot_pc) {
    pc_ = boot_pc;
    for (int i = 0; i < 32; ++i) regs_[i] = 0;
    csr_    = CSRState{};
    halted_ = false;
}

void GoldenISS::take_trap(uint32_t cause, uint32_t tval) {
    if (cause == EXC_BREAKPOINT) {
        halted_ = true;
        return;
    }
    csr_.mepc   = pc_;
    csr_.mcause = cause;
    csr_.mtval  = tval;
    bool mie_was = (csr_.mstatus & 0x8u) != 0;
    csr_.mstatus = (csr_.mstatus & ~0x88u) | (mie_was ? 0x80u : 0u);
    pc_ = csr_.mtvec & ~0x3u;
}

bool GoldenISS::read_csr(uint16_t addr, uint32_t& out) const {
    switch (addr) {
        case CSR_MSTATUS:  out = csr_.mstatus; return true;
        case CSR_MIE:      out = csr_.mie; return true;
        case CSR_MTVEC:    out = csr_.mtvec; return true;
        case CSR_MSCRATCH: out = csr_.mscratch; return true;
        case CSR_MEPC:     out = csr_.mepc; return true;
        case CSR_MCAUSE:   out = csr_.mcause; return true;
        case CSR_MTVAL:    out = csr_.mtval; return true;
        case CSR_MIP:      out = csr_.mip; return true;
        case CSR_MCYCLE:   out = static_cast<uint32_t>(csr_.mcycle); return true;
        case CSR_MINSTRET: out = static_cast<uint32_t>(csr_.minstret); return true;
        default:           return false;
    }
}

void GoldenISS::write_csr(uint16_t addr, uint32_t val) {
    switch (addr) {
        case CSR_MSTATUS:  csr_.mstatus  = val; break;
        case CSR_MIE:      csr_.mie      = val; break;
        case CSR_MTVEC:    csr_.mtvec    = val; break;
        case CSR_MSCRATCH: csr_.mscratch = val; break;
        case CSR_MEPC:     csr_.mepc     = val; break;
        case CSR_MCAUSE:   csr_.mcause   = val; break;
        case CSR_MTVAL:    csr_.mtval    = val; break;
        default: break;
    }
}

void GoldenISS::step_insn() {
    if (halted_) return;

    uint32_t insn = 0;
    int lat = 1;
    if ((pc_ & 0x3u) != 0 || !bus_.read_imem_burst(pc_, &insn, 1, lat)) {
        take_trap(EXC_INSN_MISALIGN, pc_);
        return;
    }

    uint8_t  op  = static_cast<uint8_t>(insn & 0x7Fu);
    uint8_t  rd  = static_cast<uint8_t>((insn >> 7) & 0x1Fu);
    uint8_t  f3  = static_cast<uint8_t>((insn >> 12) & 0x7u);
    uint8_t  rs1 = static_cast<uint8_t>((insn >> 15) & 0x1Fu);
    uint8_t  rs2 = static_cast<uint8_t>((insn >> 20) & 0x1Fu);
    uint8_t  f7  = static_cast<uint8_t>((insn >> 25) & 0x7Fu);
    uint32_t rv1 = (rs1 == 0) ? 0u : regs_[rs1];
    uint32_t rv2 = (rs2 == 0) ? 0u : regs_[rs2];
    uint32_t next_pc = pc_ + 4u;

    switch (op) {
        case OP_LUI:
            if (rd != 0) regs_[rd] = imm_u(insn);
            break;
        case OP_AUIPC:
            if (rd != 0) regs_[rd] = pc_ + imm_u(insn);
            break;
        case OP_JAL:
            next_pc = pc_ + imm_j(insn);
            if (rd != 0) regs_[rd] = pc_ + 4u;
            break;
        case OP_JALR:
            if (f3 != 0) { take_trap(EXC_ILLEGAL_INSN, insn); return; }
            next_pc = (rv1 + imm_i(insn)) & ~1u;
            if (rd != 0) regs_[rd] = pc_ + 4u;
            break;
        case OP_BRANCH: {
            bool tk = false;
            switch (f3) {
                case 0: tk = (rv1 == rv2); break;
                case 1: tk = (rv1 != rv2); break;
                case 4: tk = (static_cast<int32_t>(rv1) <  static_cast<int32_t>(rv2)); break;
                case 5: tk = (static_cast<int32_t>(rv1) >= static_cast<int32_t>(rv2)); break;
                case 6: tk = (rv1 <  rv2); break;
                case 7: tk = (rv1 >= rv2); break;
                default: take_trap(EXC_ILLEGAL_INSN, insn); return;
            }
            if (tk) next_pc = pc_ + imm_b(insn);
            break;
        }
        case OP_LOAD: {
            uint8_t w = (f3 == 0 || f3 == 4) ? 1 : ((f3 == 1 || f3 == 5) ? 2 : (f3 == 2 ? 4 : 0));
            if (w == 0) { take_trap(EXC_ILLEGAL_INSN, insn); return; }
            uint32_t addr = rv1 + imm_i(insn);
            if ((w == 2 && (addr & 1u)) || (w == 4 && (addr & 3u))) {
                take_trap(EXC_LOAD_MISALIGN, addr);
                return;
            }
            uint32_t raw = 0;
            if (!bus_.read_data(addr, w, raw, lat)) {
                take_trap(EXC_LOAD_MISALIGN, addr);
                return;
            }
            uint32_t val = raw;
            if      (f3 == 0) val = static_cast<uint32_t>(static_cast<int32_t>(static_cast<int8_t>(raw & 0xFFu)));
            else if (f3 == 1) val = static_cast<uint32_t>(static_cast<int32_t>(static_cast<int16_t>(raw & 0xFFFFu)));
            else if (f3 == 4) val = raw & 0xFFu;
            else if (f3 == 5) val = raw & 0xFFFFu;
            if (rd != 0) regs_[rd] = val;
            break;
        }
        case OP_STORE: {
            uint8_t w = (f3 == 0) ? 1 : ((f3 == 1) ? 2 : (f3 == 2 ? 4 : 0));
            if (w == 0) { take_trap(EXC_ILLEGAL_INSN, insn); return; }
            uint32_t addr = rv1 + imm_s(insn);
            if ((w == 2 && (addr & 1u)) || (w == 4 && (addr & 3u))) {
                take_trap(EXC_STORE_MISALIGN, addr);
                return;
            }
            if (!bus_.write_data(addr, w, rv2, lat)) {
                take_trap(EXC_STORE_MISALIGN, addr);
                return;
            }
            break;
        }
        case OP_IMM: {
            uint32_t im = imm_i(insn);
            uint32_t res = 0;
            switch (f3) {
                case 0: res = rv1 + im; break;
                case 2: res = (static_cast<int32_t>(rv1) < static_cast<int32_t>(im)) ? 1u : 0u; break;
                case 3: res = (rv1 < im) ? 1u : 0u; break;
                case 4: res = rv1 ^ im; break;
                case 6: res = rv1 | im; break;
                case 7: res = rv1 & im; break;
                case 1:
                    if (f7 != 0x00) { take_trap(EXC_ILLEGAL_INSN, insn); return; }
                    res = rv1 << rs2;
                    break;
                case 5:
                    if      (f7 == 0x00) res = rv1 >> rs2;
                    else if (f7 == 0x20) res = static_cast<uint32_t>(static_cast<int32_t>(rv1) >> rs2);
                    else { take_trap(EXC_ILLEGAL_INSN, insn); return; }
                    break;
                default: take_trap(EXC_ILLEGAL_INSN, insn); return;
            }
            if (rd != 0) regs_[rd] = res;
            break;
        }
        case OP_REG: {
            uint32_t res = 0;
            if (f7 == 0x01) {
                AluOp mop = static_cast<AluOp>(static_cast<int>(AluOp::MUL) + f3);
                res = ex_eval_muldiv(mop, rv1, rv2);
            } else {
                AluOp aop = AluOp::NONE;
                if      (f3 == 0 && f7 == 0x00) aop = AluOp::ADD;
                else if (f3 == 0 && f7 == 0x20) aop = AluOp::SUB;
                else if (f3 == 1 && f7 == 0x00) aop = AluOp::SLL;
                else if (f3 == 2 && f7 == 0x00) aop = AluOp::SLT;
                else if (f3 == 3 && f7 == 0x00) aop = AluOp::SLTU;
                else if (f3 == 4 && f7 == 0x00) aop = AluOp::XOR;
                else if (f3 == 5 && f7 == 0x00) aop = AluOp::SRL;
                else if (f3 == 5 && f7 == 0x20) aop = AluOp::SRA;
                else if (f3 == 6 && f7 == 0x00) aop = AluOp::OR;
                else if (f3 == 7 && f7 == 0x00) aop = AluOp::AND;
                else { take_trap(EXC_ILLEGAL_INSN, insn); return; }
                res = ex_eval_alu(aop, rv1, rv2);
            }
            if (rd != 0) regs_[rd] = res;
            break;
        }
        case OP_FENCE:
            break;
        case OP_SYSTEM: {
            uint16_t csr_addr = static_cast<uint16_t>((insn >> 20) & 0xFFFu);
            if (f3 == 0) {
                if (rs1 != 0 || rd != 0) { take_trap(EXC_ILLEGAL_INSN, insn); return; }
                if      (csr_addr == 0x000) { take_trap(EXC_ECALL_M, 0); return; }
                else if (csr_addr == 0x001) { take_trap(EXC_BREAKPOINT, 0); return; }
                else if (csr_addr == 0x302) {
                    bool mpie = (csr_.mstatus & 0x80u) != 0;
                    csr_.mstatus = (csr_.mstatus & ~0x88u) | (mpie ? 0x8u : 0u) | 0x80u;
                    next_pc = csr_.mepc;
                } else if (csr_addr == 0x105) {
                    // WFI
                } else {
                    take_trap(EXC_ILLEGAL_INSN, insn);
                    return;
                }
            } else {
                if (f3 == 4) { take_trap(EXC_ILLEGAL_INSN, insn); return; }
                uint32_t old_val = 0;
                if (!read_csr(csr_addr, old_val)) {
                    take_trap(EXC_ILLEGAL_INSN, csr_addr);
                    return;
                }
                uint32_t src = (f3 >= 5) ? rs1 : rv1;
                if      (f3 == 1 || f3 == 5) write_csr(csr_addr, src);
                else if ((f3 == 2 || f3 == 6) && rs1 != 0) write_csr(csr_addr, old_val | src);
                else if ((f3 == 3 || f3 == 7) && rs1 != 0) write_csr(csr_addr, old_val & ~src);
                if (rd != 0) regs_[rd] = old_val;
            }
            break;
        }
        case OP_CUSTOM0: {
            ExInput ex_in;
            ex_in.funct3  = f3;
            ex_in.funct7  = f7;
            ex_in.fwd_rv1 = rv1;
            ex_in.fwd_rv2 = rv2;
            ex_in.spec    = &spec_;
            bool handled = false;
            ExOutput eo = ex_eval_accel_dsp(ex_in, handled);
            if (!handled) { take_trap(EXC_ILLEGAL_INSN, insn); return; }
            if (rd != 0) regs_[rd] = eo.result;
            break;
        }
        default:
            take_trap(EXC_ILLEGAL_INSN, insn);
            return;
    }

    regs_[0] = 0;
    pc_      = next_pc;
    csr_.minstret++;
}

} // namespace hw
