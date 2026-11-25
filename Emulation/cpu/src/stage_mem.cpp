#include "../include/cpu.hpp"

namespace esc {

static uint8_t mem_width(MemOp op) {
    switch (op) {
        case MemOp::LB:
        case MemOp::LBU:
        case MemOp::SB: return 1;
        case MemOp::LH:
        case MemOp::LHU:
        case MemOp::SH: return 2;
        case MemOp::LW:
        case MemOp::SW: return 4;
        default:        return 0;
    }
}

static uint32_t format_load_data(MemOp op, uint32_t raw) {
    switch (op) {
        case MemOp::LB:  return static_cast<uint32_t>(static_cast<int32_t>(static_cast<int8_t>(raw & 0xFFu)));
        case MemOp::LBU: return raw & 0xFFu;
        case MemOp::LH:  return static_cast<uint32_t>(static_cast<int32_t>(static_cast<int16_t>(raw & 0xFFFFu)));
        case MemOp::LHU: return raw & 0xFFFFu;
        case MemOp::LW:  return raw;
        default:         return raw;
    }
}

void stage_mem(CPUState& cpu, BusIF& bus, StageFeedback& fb) {
    cpu.mem_wb_next = MEM_WB_Reg{};
    fb.mem_busy     = false;

    // Suppress speculative memory ops if WB just triggered a trap or MRET
    if (fb.wb_redirect) {
        cpu.mem_active      = false;
        cpu.mem_cycles_left = 0;
        return;
    }

    const EX_MEM_Reg& in = cpu.ex_mem;
    if (!in.valid) {  //// NOP 
        return;
    }

    // Pass exceptions or non-memory ops straight through
    if (in.exc_valid || in.mem_op == MemOp::NONE) {
        MEM_WB_Reg& out = cpu.mem_wb_next;
        out.valid     = true;
        out.pc        = in.pc;
        out.insn      = in.insn;
        out.rd        = in.rd;
        out.wb_en     = in.wb_en;
        out.wb_data   = in.alu_res;
        out.csr_op    = in.csr_op;
        out.csr_addr  = in.csr_addr;
        out.csr_wdata = in.csr_wdata;
        out.csr_write = in.csr_write;
        out.exc_valid = in.exc_valid;
        out.exc_code  = in.exc_code;
        out.exc_tval  = in.exc_tval;
        return;
    }

    uint32_t addr  = in.alu_res;
    uint8_t  width = mem_width(in.mem_op);

    // Alignment check
    if ((width == 2 && (addr & 0x1u) != 0) || (width == 4 && (addr & 0x3u) != 0)) {
        MEM_WB_Reg& out = cpu.mem_wb_next;
        out.valid     = true;
        out.pc        = in.pc;
        out.insn      = in.insn;
        out.exc_valid = true;
        out.exc_code  = in.is_load ? EXC_LOAD_MISALIGN : EXC_STORE_MISALIGN;
        out.exc_tval  = addr;
        return;
    }

    if (!cpu.mem_active) {
        int bus_lat = 1;
        uint32_t rdata = 0;
        bool ok = in.is_load
                      ? bus.read_data(addr, width, rdata, bus_lat)
                      : bus.write_data(addr, width, in.mem_wdata, bus_lat);

        cpu.mem_latched_data     = rdata;
        cpu.mem_latched_exc      = !ok;
        cpu.mem_latched_exc_code = in.is_load ? EXC_LOAD_MISALIGN : EXC_STORE_MISALIGN;

        if (bus_lat > 1) {
            cpu.mem_active      = true;
            cpu.mem_cycles_left = bus_lat - 1;
            fb.mem_busy         = true;
            return;
        }
    } else {
        if (cpu.mem_cycles_left > 1) {
            cpu.mem_cycles_left--;
            fb.mem_busy = true;
            return;
        }
        cpu.mem_active      = false;
        cpu.mem_cycles_left = 0;
    }

    MEM_WB_Reg& out = cpu.mem_wb_next;
    out.valid = true;
    out.pc    = in.pc;
    out.insn  = in.insn;
    if (cpu.mem_latched_exc) {
        out.exc_valid = true;
        out.exc_code  = cpu.mem_latched_exc_code;
        out.exc_tval  = addr;
    } else if (in.is_load) {
        out.rd      = in.rd;
        out.wb_en   = in.wb_en;
        out.wb_data = format_load_data(in.mem_op, cpu.mem_latched_data);
    }
}

} // namespace esc
