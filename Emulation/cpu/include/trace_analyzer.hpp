#ifndef ESC_TRACE_ANALYZER_HPP
#define ESC_TRACE_ANALYZER_HPP

#include "cpu.hpp"
#include <cstdint>
#include <ostream>
#include <string>

namespace esc {

// Disassemble a 32-bit RV32IM / Zicsr / Custom-0 instruction into a compact mnemonic string
std::string disasm_insn(uint32_t insn);

// Format a single cycle's 5-stage pipeline state as a table row
class TraceAnalyzer {
public:
    static void print_header(std::ostream& os);
    static void print_cycle_row(std::ostream& os, const CPUState& cpu);
    static void print_summary(std::ostream& os, const CPUState& cpu);
};

} // namespace esc

#endif // ESC_TRACE_ANALYZER_HPP
