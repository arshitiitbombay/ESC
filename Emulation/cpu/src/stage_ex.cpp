#include "../include/cpu.hpp"
#include "../include/ex_unit.hpp"

namespace esc {

static uint32_t select_forwarded(uint32_t reg_val, FwdSrc src, const CPUState& cpu) {
    if (src == FwdSrc::EX_MEM) return cpu.ex_mem.alu_res;
    if (src == FwdSrc::MEM_WB) return cpu.mem_wb.wb_data;
    return reg_val;
}

static bool is_muldiv_op(AluOp op) {  //// Seperating RVM to RVI
    return op == AluOp::MUL || op == AluOp::MULH || op == AluOp::MULHSU || op == AluOp::MULHU ||
           op == AluOp::DIV || op == AluOp::DIVU || op == AluOp::REM    || op == AluOp::REMU;
}

void stage_ex(CPUState& cpu, const ChipSpec& spec, const HazardControl& hz, StageFeedback& fb) {
    cpu.ex_mem_next = EX_MEM_Reg{};
    fb.ex_busy       = false;
    fb.branch_taken  = false;
    fb.branch_target = 0;

    ID_EX_Reg& in = cpu.id_ex;
    if (!in.valid) {
        return;
    }

    // Latch forwarded operands into ID_EX so multi-cycle EX/MEM stalls never lose MEM_WB values
    uint32_t fwd_rv1 = select_forwarded(in.rv1, hz.fwd_rs1, cpu);
    uint32_t fwd_rv2 = select_forwarded(in.rv2, hz.fwd_rs2, cpu);
    in.rv1 = fwd_rv1;
    in.rv2 = fwd_rv2;

    //// WB runs before the Exec in the same cycle ( negative write and positive read )
    bool older_mem_exc = (cpu.ex_mem.valid && cpu.ex_mem.exc_valid) || cpu.mem_wb_next.exc_valid;
    if (fb.wb_redirect || fb.mem_busy || older_mem_exc) { //// If mem is not complete then we get invalid values as well as we cannot move forward as ex mem is occupied
        return;  ///. An exception handling
    }

    // If an exception was already flagged in IF or ID, pass directly to EX_MEM
    if (in.exc_valid) {
        cpu.ex_mem_next.valid     = true;
        cpu.ex_mem_next.pc        = in.pc;
        cpu.ex_mem_next.pc_plus4  = in.pc_plus4;
        cpu.ex_mem_next.insn      = in.insn;
        cpu.ex_mem_next.exc_valid = true;
        cpu.ex_mem_next.exc_code  = in.exc_code;
        cpu.ex_mem_next.exc_tval  = in.exc_tval;
        return;
    }

    // Handle multi-cycle Execute stall countdown
    int total_cycles = (in.ex_cycles < 1) ? 1 : in.ex_cycles;
    if (!cpu.ex_active && total_cycles > 1) {
        cpu.ex_active      = true;
        cpu.ex_cycles_left = total_cycles - 1;
        fb.ex_busy         = true;
        return;
    }
    if (cpu.ex_active) {
        if (cpu.ex_cycles_left > 1) {
            cpu.ex_cycles_left--;
            fb.ex_busy = true;
            return;
        }
        cpu.ex_active      = false;
        cpu.ex_cycles_left = 0;
    }

    // Use already-latched forwarded operands
    uint32_t op_a    = in.use_pc_a  ? in.pc  : fwd_rv1;
    uint32_t op_b    = in.use_imm_b ? in.imm : fwd_rv2;

    // Evaluate Branch / Jump
    bool taken = false;
    uint32_t target = in.pc + in.imm;
    switch (in.branch_op) {
        case BranchOp::JAL:  taken = true; break;
        case BranchOp::JALR: taken = true; target = (fwd_rv1 + in.imm) & ~1u; break;
        case BranchOp::BEQ:  taken = (fwd_rv1 == fwd_rv2); break;
        case BranchOp::BNE:  taken = (fwd_rv1 != fwd_rv2); break;
        case BranchOp::BLT:  taken = (static_cast<int32_t>(fwd_rv1) <  static_cast<int32_t>(fwd_rv2)); break;
        case BranchOp::BGE:  taken = (static_cast<int32_t>(fwd_rv1) >= static_cast<int32_t>(fwd_rv2)); break;
        case BranchOp::BLTU: taken = (fwd_rv1 <  fwd_rv2); break;
        case BranchOp::BGEU: taken = (fwd_rv1 >= fwd_rv2); break;
        default: break;
    }

    if (in.branch_op != BranchOp::NONE) {
        cpu.stat_branches++;
    }
    if (taken) {
        fb.branch_taken  = true;
        fb.branch_target = target;
    }

    // Dispatch to EX sub-unit
    EX_MEM_Reg& out = cpu.ex_mem_next;
    out.valid     = true;
    out.pc        = in.pc;
    out.pc_plus4  = in.pc_plus4;
    out.insn      = in.insn;
    out.rd        = in.rd;
    out.wb_en     = in.wb_en;
    out.mem_op    = in.mem_op;
    out.mem_wdata = fwd_rv2;
    out.is_load   = is_load_op(in.mem_op);
    out.csr_op    = in.csr_op;
    out.csr_addr  = in.csr_addr;

    if (in.branch_op == BranchOp::JAL || in.branch_op == BranchOp::JALR) {
        out.alu_res = in.pc_plus4;
    } else if (in.csr_op != CsrOp::NONE) {
        ExInput ex_in;
        ex_in.pc       = in.pc;
        ex_in.pc_plus4 = in.pc_plus4;
        ex_in.rs1      = in.rs1;
        ex_in.fwd_rv1  = fwd_rv1;
        ex_in.imm      = in.imm;
        ex_in.csr_op   = in.csr_op;
        ex_in.csr_addr = in.csr_addr;
        ex_in.spec     = &spec;

        CSRState eff_csr = cpu.csr;
        if (cpu.ex_mem.valid && cpu.ex_mem.csr_write && !cpu.ex_mem.exc_valid) {
            switch (cpu.ex_mem.csr_addr) {
                case CSR_MSTATUS:  eff_csr.mstatus  = cpu.ex_mem.csr_wdata; break;
                case CSR_MIE:      eff_csr.mie      = cpu.ex_mem.csr_wdata; break;
                case CSR_MTVEC:    eff_csr.mtvec    = cpu.ex_mem.csr_wdata; break;
                case CSR_MSCRATCH: eff_csr.mscratch = cpu.ex_mem.csr_wdata; break;
                case CSR_MEPC:     eff_csr.mepc     = cpu.ex_mem.csr_wdata; break;
                case CSR_MCAUSE:   eff_csr.mcause   = cpu.ex_mem.csr_wdata; break;
                case CSR_MTVAL:    eff_csr.mtval    = cpu.ex_mem.csr_wdata; break;
                default: break;
            }
        }

        ExOutput eo = ex_eval_csr(ex_in, eff_csr);
        out.alu_res   = eo.result;
        out.csr_write = eo.csr_write;
        out.csr_wdata = eo.csr_wdata;
        out.exc_valid = eo.exc_valid;
        out.exc_code  = eo.exc_code;
        out.exc_tval  = eo.exc_tval;
        if (eo.exc_valid) out.wb_en = false;
    } else if (in.is_custom) {
        ExInput ex_in;
        ex_in.pc       = in.pc;
        ex_in.funct3   = in.funct3;
        ex_in.funct7   = in.funct7;
        ex_in.fwd_rv1  = fwd_rv1;
        ex_in.fwd_rv2  = fwd_rv2;
        ex_in.spec     = &spec;

        bool handled = false;
        ExOutput eo = ex_eval_accel_dsp(ex_in, handled);
        if (!handled) {
            out.exc_valid = true;
            out.exc_code  = EXC_ILLEGAL_INSN;
            out.exc_tval  = in.insn;
            out.wb_en     = false;
        } else {
            out.alu_res   = eo.result;
        }
    } else if (is_muldiv_op(in.alu_op)) {
        out.alu_res = ex_eval_muldiv(in.alu_op, op_a, op_b);
    } else {
        out.alu_res = ex_eval_alu(in.alu_op, op_a, op_b);
    }
}

} // namespace esc
