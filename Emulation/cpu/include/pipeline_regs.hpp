#ifndef ESC_PIPELINE_REGS_HPP
#define ESC_PIPELINE_REGS_HPP

#include "isa.hpp"
#include <cstdint>
#include <string>
#include <vector>

namespace esc {

// Runtime cycle & accelerator parameters loaded from spec/chip_spec.txt
struct ChipSpec {
    int imem_latency_cycles = 1;
    int imem_burst_words    = 4;
    int fetch_buffer_depth  = 8;

    int dmem_read_cycles    = 1;
    int dmem_write_cycles   = 1;
    int mmio_read_cycles    = 1;
    int mmio_write_cycles   = 1;

    int ex_alu_cycles       = 1;
    int ex_mul_cycles       = 2;
    int ex_div_cycles       = 32;
    int ex_csr_cycles       = 1;

    int accel_dsp_enabled   = 1;
    int accel_dsp_cycles    = 1;
    int accel_dsp_lanes     = 2;
};

bool load_chip_spec(const std::string& path, ChipSpec& spec);

// =============================================================================
// Fetch Prefetch Queue Entry (hides multi-cycle IMEM latency in IF stage)
// =============================================================================
struct FetchEntry {
    uint32_t pc        = 0;
    uint32_t insn      = 0;
    bool     exc_valid = false;
    uint32_t exc_code  = 0;
};

struct FetchUnitState {
    uint32_t fetch_pc          = 0;     // Next PC to request from IMEM
    int      imem_wait_left    = 0;     // Cycles left for active IMEM burst
    bool     burst_pending     = false;
    std::vector<FetchEntry> pending_burst;
    std::vector<FetchEntry> fifo;       // Prefetched instructions ready for ID
};

// =============================================================================
// Inter-Stage Pipeline Register 1: IF -> ID
// =============================================================================
struct IF_ID_Reg {
    bool     valid     = false;
    uint32_t pc        = 0;
    uint32_t pc_plus4  = 0;
    uint32_t insn      = 0;
    bool     exc_valid = false;
    uint32_t exc_code  = 0;
};

// =============================================================================
// Inter-Stage Pipeline Register 2: ID -> EX
// =============================================================================
struct ID_EX_Reg {
    bool     valid      = false;
    uint32_t pc         = 0;
    uint32_t pc_plus4   = 0;
    uint32_t insn       = 0;

    uint8_t  opcode     = 0;
    uint8_t  funct3     = 0;
    uint8_t  funct7     = 0;
    uint8_t  rs1        = 0;
    uint8_t  rs2        = 0;
    uint8_t  rd         = 0;
    uint32_t rv1        = 0;
    uint32_t rv2        = 0;
    uint32_t imm        = 0;

    AluOp    alu_op     = AluOp::NONE;
    bool     use_pc_a   = false; // true = PC as ALU operand A (AUIPC, JAL)
    bool     use_imm_b  = false; // true = imm as ALU operand B
    BranchOp branch_op  = BranchOp::NONE;
    MemOp    mem_op     = MemOp::NONE;
    CsrOp    csr_op     = CsrOp::NONE;
    uint16_t csr_addr   = 0;
    bool     wb_en      = false;
    bool     is_custom  = false;
    int      ex_cycles  = 1;

    bool     exc_valid  = false;
    uint32_t exc_code   = 0;
    uint32_t exc_tval   = 0;
};

// =============================================================================
// Inter-Stage Pipeline Register 3: EX -> MEM
// =============================================================================
struct EX_MEM_Reg {
    bool     valid      = false;
    uint32_t pc         = 0;
    uint32_t pc_plus4   = 0;
    uint32_t insn       = 0;

    uint8_t  rd         = 0;
    bool     wb_en      = false;
    uint32_t alu_res    = 0; // Also effective address for LOAD/STORE
    MemOp    mem_op     = MemOp::NONE;
    uint32_t mem_wdata  = 0; // Forwarded rs2 value for STORE
    bool     is_load    = false;

    // CSR / System commit payload (applied precisely in WB)
    CsrOp    csr_op     = CsrOp::NONE;
    uint16_t csr_addr   = 0;
    uint32_t csr_wdata  = 0;
    bool     csr_write  = false;

    bool     exc_valid  = false;
    uint32_t exc_code   = 0;
    uint32_t exc_tval   = 0;
};

// =============================================================================
// Inter-Stage Pipeline Register 4: MEM -> WB
// =============================================================================
struct MEM_WB_Reg {
    bool     valid      = false;
    uint32_t pc         = 0;
    uint32_t insn       = 0;

    uint8_t  rd         = 0;
    bool     wb_en      = false;
    uint32_t wb_data    = 0;

    CsrOp    csr_op     = CsrOp::NONE;
    uint16_t csr_addr   = 0;
    uint32_t csr_wdata  = 0;
    bool     csr_write  = false;

    bool     exc_valid  = false;
    uint32_t exc_code   = 0;
    uint32_t exc_tval   = 0;
};

// =============================================================================
// Machine CSR File & Full CPU Architectural + Pipeline State
// =============================================================================
struct CSRState {
    uint32_t mstatus  = 0;
    uint32_t mie      = 0;
    uint32_t mtvec    = 0;
    uint32_t mscratch = 0;
    uint32_t mepc     = 0;
    uint32_t mcause   = 0;
    uint32_t mtval    = 0;
    uint32_t mip      = 0;
    uint64_t mcycle   = 0;
    uint64_t minstret = 0;
};

struct CPUState {
    uint32_t regs[32] = {};
    CSRState csr;

    FetchUnitState fetch_q;

    // Current & Next flip-flop banks
    IF_ID_Reg  if_id,  if_id_next;
    ID_EX_Reg  id_ex,  id_ex_next;
    EX_MEM_Reg ex_mem, ex_mem_next;
    MEM_WB_Reg mem_wb, mem_wb_next;

    // Multi-cycle execution & memory state
    int  ex_cycles_left  = 0;
    bool ex_active       = false;
    int  mem_cycles_left = 0;
    bool mem_active      = false;
    uint32_t mem_latched_data = 0;
    bool mem_latched_exc = false;
    uint32_t mem_latched_exc_code = 0;

    bool wfi_sleeping    = false;
    bool halted          = false;
    bool halt_on_ebreak  = true;  // True = EBREAK stops emulator even if mtvec != 0
    bool trace_enabled   = false;

    // Telemetry counters
    uint64_t stat_stalls   = 0;
    uint64_t stat_flushes  = 0;
    uint64_t stat_branches = 0;
    uint64_t stat_irqs     = 0;
};

} // namespace esc

#endif // ESC_PIPELINE_REGS_HPP
