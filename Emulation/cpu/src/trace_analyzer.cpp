#include "../include/trace_analyzer.hpp"
#include <iomanip>
#include <sstream>

namespace esc {

static std::string hex32(uint32_t v, int width = 8) {
    std::ostringstream ss;
    ss << "0x" << std::uppercase << std::hex << std::setw(width) << std::setfill('0') << v;
    return ss.str();
}

std::string disasm_insn(uint32_t insn) {
    uint8_t op = static_cast<uint8_t>(insn & 0x7Fu);
    uint8_t rd = static_cast<uint8_t>((insn >> 7) & 0x1Fu);
    uint8_t f3 = static_cast<uint8_t>((insn >> 12) & 0x7u);
    uint8_t r1 = static_cast<uint8_t>((insn >> 15) & 0x1Fu);
    uint8_t r2 = static_cast<uint8_t>((insn >> 20) & 0x1Fu);
    uint8_t f7 = static_cast<uint8_t>((insn >> 25) & 0x7Fu);

    std::ostringstream ss;
    switch (op) {
        case OP_LUI:   ss << "LUI x" << int(rd) << "," << hex32(imm_u(insn) >> 12, 5); break;
        case OP_AUIPC: ss << "AUIPC x" << int(rd) << "," << hex32(imm_u(insn) >> 12, 5); break;
        case OP_JAL:   ss << "JAL x" << int(rd) << "," << static_cast<int32_t>(imm_j(insn)); break;
        case OP_JALR:  ss << "JALR x" << int(rd) << ",x" << int(r1) << "," << static_cast<int32_t>(imm_i(insn)); break;
        case OP_BRANCH: {
            const char* bnames[8] = {"BEQ","BNE","?","?","BLT","BGE","BLTU","BGEU"};
            ss << bnames[f3] << " x" << int(r1) << ",x" << int(r2) << "," << static_cast<int32_t>(imm_b(insn));
            break;
        }
        case OP_LOAD: {
            const char* lnames[8] = {"LB","LH","LW","?","LBU","LHU","?","?"};
            ss << lnames[f3] << " x" << int(rd) << "," << static_cast<int32_t>(imm_i(insn)) << "(x" << int(r1) << ")";
            break;
        }
        case OP_STORE: {
            const char* snames[8] = {"SB","SH","SW","?","?","?","?","?"};
            ss << snames[f3] << " x" << int(r2) << "," << static_cast<int32_t>(imm_s(insn)) << "(x" << int(r1) << ")";
            break;
        }
        case OP_IMM: {
            if (insn == 0x00000013u) { ss << "NOP"; break; }
            const char* inames[8] = {"ADDI","SLLI","SLTI","SLTIU","XORI","SRLI","ORI","ANDI"};
            const char* nm = (f3 == 5 && f7 == 0x20) ? "SRAI" : inames[f3];
            int32_t im = (f3 == 1 || f3 == 5) ? int32_t(r2) : static_cast<int32_t>(imm_i(insn));
            ss << nm << " x" << int(rd) << ",x" << int(r1) << "," << im;
            break;
        }
        case OP_REG: {
            if (f7 == 0x01) {
                const char* mnames[8] = {"MUL","MULH","MULHSU","MULHU","DIV","DIVU","REM","REMU"};
                ss << mnames[f3] << " x" << int(rd) << ",x" << int(r1) << ",x" << int(r2);
            } else {
                const char* rnames[8] = {"ADD","SLL","SLT","SLTU","XOR","SRL","OR","AND"};
                const char* nm = (f3 == 0 && f7 == 0x20) ? "SUB" : ((f3 == 5 && f7 == 0x20) ? "SRA" : rnames[f3]);
                ss << nm << " x" << int(rd) << ",x" << int(r1) << ",x" << int(r2);
            }
            break;
        }
        case OP_FENCE: ss << "FENCE"; break;
        case OP_SYSTEM: {
            uint32_t csr = (insn >> 20) & 0xFFFu;
            if (f3 == 0) {
                if      (csr == 0x000) ss << "ECALL";
                else if (csr == 0x001) ss << "EBREAK";
                else if (csr == 0x302) ss << "MRET";
                else if (csr == 0x105) ss << "WFI";
                else ss << "SYS?";
            } else {
                const char* cnames[8] = {"?","CSRRW","CSRRS","CSRRC","?","CSRRWI","CSRRSI","CSRRCI"};
                ss << cnames[f3] << " x" << int(rd) << "," << hex32(csr, 3);
            }
            break;
        }
        case OP_CUSTOM0:
            ss << "CUST0(" << int(f7) << ") x" << int(rd) << ",x" << int(r1) << ",x" << int(r2);
            break;
        default:
            ss << "ILL(" << hex32(insn, 8) << ")";
            break;
    }
    return ss.str();
}

static std::string pad_col(const std::string& s, size_t w) {
    if (s.size() >= w) return s.substr(0, w);
    return s + std::string(w - s.size(), ' ');
}

void TraceAnalyzer::print_header(std::ostream& os) {
    os << " Cyc | IF (Queue/Fetch)   | ID (IF_ID)         | EX (ID_EX)         | MEM (EX_MEM)       | WB (MEM_WB)        \n"
       << "-----+--------------------+--------------------+--------------------+--------------------+--------------------\n";
}

void TraceAnalyzer::print_cycle_row(std::ostream& os, const CPUState& cpu) {
    std::ostringstream s_if, s_id, s_ex, s_mem, s_wb;

    s_if << "PC=" << hex32(cpu.fetch_q.fetch_pc, 4) << " q=" << cpu.fetch_q.fifo.size();
    if (cpu.fetch_q.burst_pending) s_if << "(w" << cpu.fetch_q.imem_wait_left << ")";

    if (cpu.if_id.valid) s_id << hex32(cpu.if_id.pc, 3) << ":" << disasm_insn(cpu.if_id.insn);
    else                 s_id << "bubble";

    if (cpu.id_ex.valid) {
        s_ex << hex32(cpu.id_ex.pc, 3) << ":" << disasm_insn(cpu.id_ex.insn);
        if (cpu.ex_active) s_ex << "[" << cpu.ex_cycles_left << "]";
    } else {
        s_ex << "bubble";
    }

    if (cpu.ex_mem.valid) {
        s_mem << hex32(cpu.ex_mem.pc, 3) << ":" << disasm_insn(cpu.ex_mem.insn);
        if (cpu.mem_active) s_mem << "[" << cpu.mem_cycles_left << "]";
    } else {
        s_mem << "bubble";
    }

    if (cpu.mem_wb.valid) {
        s_wb << hex32(cpu.mem_wb.pc, 3) << ":" << disasm_insn(cpu.mem_wb.insn);
        if (cpu.mem_wb.exc_valid) s_wb << "!EXC";
    } else {
        s_wb << "bubble";
    }

    os << std::setw(4) << cpu.csr.mcycle << " | "
       << pad_col(s_if.str(), 18) << " | "
       << pad_col(s_id.str(), 18) << " | "
       << pad_col(s_ex.str(), 18) << " | "
       << pad_col(s_mem.str(), 18) << " | "
       << pad_col(s_wb.str(), 18) << "\n";
}

void TraceAnalyzer::print_summary(std::ostream& os, const CPUState& cpu) {
    double cpi = (cpu.csr.minstret > 0)
                     ? (static_cast<double>(cpu.csr.mcycle) / static_cast<double>(cpu.csr.minstret))
                     : 0.0;
    os << "Summary: cycles=" << cpu.csr.mcycle
       << " retired=" << cpu.csr.minstret
       << " CPI=" << std::fixed << std::setprecision(2) << cpi
       << " stalls=" << cpu.stat_stalls
       << " flushes=" << cpu.stat_flushes
       << " branches=" << cpu.stat_branches
       << " irqs=" << cpu.stat_irqs << "\n";
}

} // namespace esc
