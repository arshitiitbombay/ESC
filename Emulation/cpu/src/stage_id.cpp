#include "../include/cpu.hpp"

namespace esc {

void id_peek_sources(const CPUState& cpu, StageFeedback& fb) { //// To check if rs1 and rs2 are actually used and what are the values
    fb.id_rs1      = 0;
    fb.id_rs2      = 0;
    fb.id_uses_rs1 = false;
    fb.id_uses_rs2 = false;

    if (!cpu.if_id.valid || cpu.if_id.exc_valid) {
        return;
    }

    uint32_t insn   = cpu.if_id.insn;
    uint8_t  opcode = static_cast<uint8_t>(insn & 0x7Fu);
    uint8_t  funct3 = static_cast<uint8_t>((insn >> 12) & 0x7u);
    fb.id_rs1 = static_cast<uint8_t>((insn >> 15) & 0x1Fu);
    fb.id_rs2 = static_cast<uint8_t>((insn >> 20) & 0x1Fu);

    switch (opcode) {
        case OP_REG:
        case OP_BRANCH:
        case OP_STORE:
        case OP_CUSTOM0:
            fb.id_uses_rs1 = true;
            fb.id_uses_rs2 = true;
            break;
        case OP_IMM:
        case OP_LOAD:
        case OP_JALR:
            fb.id_uses_rs1 = true;
            break;
        case OP_SYSTEM:
            if (funct3 == 1 || funct3 == 2 || funct3 == 3) {
                fb.id_uses_rs1 = true;
            }
            break;
        default:
            break;
    }
}

void stage_id(CPUState& cpu, const ChipSpec& spec) {
    cpu.id_ex_next = ID_EX_Reg{};

    if (!cpu.if_id.valid) { //// NOP
        return;
    }

    ID_EX_Reg& out = cpu.id_ex_next;
    out.valid    = true;
    out.pc       = cpu.if_id.pc;
    out.pc_plus4 = cpu.if_id.pc_plus4;
    out.insn     = cpu.if_id.insn;

    if (cpu.if_id.exc_valid) {  //// exc_valid == true mean that garbage inputed so no conversion needed
        out.exc_valid = true;
        out.exc_code  = cpu.if_id.exc_code;
        out.exc_tval  = cpu.if_id.pc;
        return;
    }

    uint32_t insn = cpu.if_id.insn;
    out.opcode = static_cast<uint8_t>(insn & 0x7Fu);
    out.rd     = static_cast<uint8_t>((insn >> 7) & 0x1Fu);
    out.funct3 = static_cast<uint8_t>((insn >> 12) & 0x7u);
    out.rs1    = static_cast<uint8_t>((insn >> 15) & 0x1Fu);
    out.rs2    = static_cast<uint8_t>((insn >> 20) & 0x1Fu);
    out.funct7 = static_cast<uint8_t>((insn >> 25) & 0x7Fu);

    out.rv1    = (out.rs1 == 0) ? 0u : cpu.regs[out.rs1];
    out.rv2    = (out.rs2 == 0) ? 0u : cpu.regs[out.rs2];
    out.ex_cycles = spec.ex_alu_cycles;

    bool illegal = false;

    switch (out.opcode) {   //// Conversion taken from RISC V ISA directly
        case OP_LUI:
            out.imm       = imm_u(insn);
            out.alu_op    = AluOp::PASS_B;
            out.use_imm_b = true;
            out.wb_en     = true;
            break;

        case OP_AUIPC:
            out.imm       = imm_u(insn);
            out.alu_op    = AluOp::ADD;
            out.use_pc_a  = true;
            out.use_imm_b = true;
            out.wb_en     = true;
            break;

        case OP_JAL:
            out.imm       = imm_j(insn);
            out.branch_op = BranchOp::JAL;
            out.alu_op    = AluOp::PASS_B; // EX computes link pc_plus4
            out.wb_en     = true;
            break;

        case OP_JALR:
            if (out.funct3 != 0) { illegal = true; break; }
            out.imm       = imm_i(insn);
            out.branch_op = BranchOp::JALR;
            out.alu_op    = AluOp::PASS_B;
            out.wb_en     = true;
            break;

        case OP_BRANCH:
            out.imm = imm_b(insn);
            switch (out.funct3) {
                case 0: out.branch_op = BranchOp::BEQ;  break;
                case 1: out.branch_op = BranchOp::BNE;  break;
                case 4: out.branch_op = BranchOp::BLT;  break;
                case 5: out.branch_op = BranchOp::BGE;  break;
                case 6: out.branch_op = BranchOp::BLTU; break;
                case 7: out.branch_op = BranchOp::BGEU; break;
                default: illegal = true; break;
            }
            break;

        case OP_LOAD:
            out.imm       = imm_i(insn);
            out.alu_op    = AluOp::ADD;
            out.use_imm_b = true;
            out.wb_en     = true;
            switch (out.funct3) {
                case 0: out.mem_op = MemOp::LB;  break;
                case 1: out.mem_op = MemOp::LH;  break;
                case 2: out.mem_op = MemOp::LW;  break;
                case 4: out.mem_op = MemOp::LBU; break;
                case 5: out.mem_op = MemOp::LHU; break;
                default: illegal = true; break;
            }
            break;

        case OP_STORE:
            out.imm       = imm_s(insn);
            out.alu_op    = AluOp::ADD;
            out.use_imm_b = true;
            switch (out.funct3) {
                case 0: out.mem_op = MemOp::SB; break;
                case 1: out.mem_op = MemOp::SH; break;
                case 2: out.mem_op = MemOp::SW; break;
                default: illegal = true; break;
            }
            break;

        case OP_IMM:
            out.imm       = imm_i(insn);
            out.use_imm_b = true;
            out.wb_en     = true;
            switch (out.funct3) {
                case 0: out.alu_op = AluOp::ADD;  break;
                case 2: out.alu_op = AluOp::SLT;  break;
                case 3: out.alu_op = AluOp::SLTU; break;
                case 4: out.alu_op = AluOp::XOR;  break;
                case 6: out.alu_op = AluOp::OR;   break;
                case 7: out.alu_op = AluOp::AND;  break;
                case 1:
                    if (out.funct7 == 0x00) {
                        out.alu_op = AluOp::SLL;
                        out.imm    = out.rs2; // shamt
                    } else {
                        illegal = true;
                    }
                    break;
                case 5:
                    if (out.funct7 == 0x00) {
                        out.alu_op = AluOp::SRL;
                        out.imm    = out.rs2;
                    } else if (out.funct7 == 0x20) {
                        out.alu_op = AluOp::SRA;
                        out.imm    = out.rs2;
                    } else {
                        illegal = true;
                    }
                    break;
                default: illegal = true; break;
            }
            break;

        case OP_REG:
            out.wb_en = true;
            if (out.funct7 == 0x01) { // RV32M
                switch (out.funct3) {
                    case 0: out.alu_op = AluOp::MUL;    out.ex_cycles = spec.ex_mul_cycles; break;
                    case 1: out.alu_op = AluOp::MULH;   out.ex_cycles = spec.ex_mul_cycles; break;
                    case 2: out.alu_op = AluOp::MULHSU; out.ex_cycles = spec.ex_mul_cycles; break;
                    case 3: out.alu_op = AluOp::MULHU;  out.ex_cycles = spec.ex_mul_cycles; break;
                    case 4: out.alu_op = AluOp::DIV;    out.ex_cycles = spec.ex_div_cycles; break;
                    case 5: out.alu_op = AluOp::DIVU;   out.ex_cycles = spec.ex_div_cycles; break;
                    case 6: out.alu_op = AluOp::REM;    out.ex_cycles = spec.ex_div_cycles; break;
                    case 7: out.alu_op = AluOp::REMU;   out.ex_cycles = spec.ex_div_cycles; break;
                    default: illegal = true; break;
                }
            } else {
                switch (out.funct3) {
                    case 0:
                        if      (out.funct7 == 0x00) out.alu_op = AluOp::ADD;
                        else if (out.funct7 == 0x20) out.alu_op = AluOp::SUB;
                        else illegal = true;
                        break;
                    case 1: if (out.funct7 == 0x00) out.alu_op = AluOp::SLL;  else illegal = true; break;
                    case 2: if (out.funct7 == 0x00) out.alu_op = AluOp::SLT;  else illegal = true; break;
                    case 3: if (out.funct7 == 0x00) out.alu_op = AluOp::SLTU; else illegal = true; break;
                    case 4: if (out.funct7 == 0x00) out.alu_op = AluOp::XOR;  else illegal = true; break;
                    case 5:
                        if      (out.funct7 == 0x00) out.alu_op = AluOp::SRL;
                        else if (out.funct7 == 0x20) out.alu_op = AluOp::SRA;
                        else illegal = true;
                        break;
                    case 6: if (out.funct7 == 0x00) out.alu_op = AluOp::OR;   else illegal = true; break;
                    case 7: if (out.funct7 == 0x00) out.alu_op = AluOp::AND;  else illegal = true; break;
                    default: illegal = true; break;
                }
            }
            break;

        case OP_FENCE:
            // Treated as a harmless 1-cycle NOP on single in-order core
            out.alu_op = AluOp::NONE;
            break;

        case OP_SYSTEM:
            out.ex_cycles = spec.ex_csr_cycles;
            out.csr_addr  = static_cast<uint16_t>((insn >> 20) & 0xFFFu);
            if (out.funct3 == 0) {
                uint32_t imm12 = (insn >> 20) & 0xFFFu;
                if (out.rs1 != 0 || out.rd != 0) {
                    illegal = true;
                } else if (imm12 == 0x000u) {
                    out.exc_valid = true;
                    out.exc_code  = EXC_ECALL_M;
                } else if (imm12 == 0x001u) {
                    out.exc_valid = true;
                    out.exc_code  = EXC_BREAKPOINT;
                } else if (imm12 == 0x302u) {
                    out.csr_op = CsrOp::MRET;
                } else if (imm12 == 0x105u) {
                    out.csr_op = CsrOp::WFI;
                } else {
                    illegal = true;
                }
            } else {
                out.wb_en = true;
                out.imm   = out.rs1; // 5-bit uimm for RWI/RSI/RCI
                switch (out.funct3) {
                    case 1: out.csr_op = CsrOp::RW;  break;
                    case 2: out.csr_op = CsrOp::RS;  break;
                    case 3: out.csr_op = CsrOp::RC;  break;
                    case 5: out.csr_op = CsrOp::RWI; break;
                    case 6: out.csr_op = CsrOp::RSI; break;
                    case 7: out.csr_op = CsrOp::RCI; break;
                    default: illegal = true; break;
                }
            }
            break;

        case OP_CUSTOM0:
            if (spec.accel_dsp_enabled == 0) {
                illegal = true;
            } else {
                out.is_custom = true;
                out.alu_op    = AluOp::CUSTOM0;
                out.wb_en     = true;
                out.ex_cycles = spec.accel_dsp_cycles;
            }
            break;

        default:
            illegal = true;
            break;
    }

    if (illegal) {
        out.wb_en     = false;
        out.mem_op    = MemOp::NONE;
        out.branch_op = BranchOp::NONE;
        out.csr_op    = CsrOp::NONE;
        out.exc_valid = true;
        out.exc_code  = EXC_ILLEGAL_INSN;
        out.exc_tval  = insn;
    }
}

} // namespace esc
