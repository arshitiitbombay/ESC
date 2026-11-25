#include "../include/cpu.hpp"

namespace esc {

static void write_csr_commit(CSRState& csr, uint16_t addr, uint32_t val) {
    switch (addr) {
        case CSR_MSTATUS:  csr.mstatus  = val; break;
        case CSR_MIE:      csr.mie      = val; break;
        case CSR_MTVEC:    csr.mtvec    = val; break;
        case CSR_MSCRATCH: csr.mscratch = val; break;
        case CSR_MEPC:     csr.mepc     = val; break;
        case CSR_MCAUSE:   csr.mcause   = val; break;
        case CSR_MTVAL:    csr.mtval    = val; break;
        default: break;
    }
}

static uint32_t select_highest_prio_irq(uint32_t pending, uint32_t& out_id) {
    static const uint32_t kPrioOrder[] = {
        IRQ_FAULT_OCP, IRQ_ADC_EOC, IRQ_COMM_TMR, IRQ_PWM_RELOAD, IRQ_MTI, IRQ_THROTTLE_RX
    };
    for (size_t i = 0; i < sizeof(kPrioOrder) / sizeof(kPrioOrder[0]); ++i) {
        uint32_t bit = 1u << kPrioOrder[i];
        if (pending & bit) {
            out_id = kPrioOrder[i];
            return bit;
        }
    }
    for (uint32_t b = 31; b < 32; --b) {
        uint32_t bit = 1u << b;
        if (pending & bit) {
            out_id = b;
            return bit;
        }
    }
    return 0u;
}

static uint32_t oldest_uncommitted_pc(const CPUState& cpu) {
    if (cpu.ex_mem.valid)           return cpu.ex_mem.pc;
    if (cpu.id_ex.valid)            return cpu.id_ex.pc;
    if (cpu.if_id.valid)            return cpu.if_id.pc;
    if (!cpu.fetch_q.fifo.empty())  return cpu.fetch_q.fifo.front().pc;
    if (cpu.fetch_q.burst_pending && !cpu.fetch_q.pending_burst.empty()) {
        return cpu.fetch_q.pending_burst.front().pc;
    }
    return cpu.fetch_q.fetch_pc;
}

void stage_wb(CPUState& cpu, BusIF& bus, StageFeedback& fb) {
    fb.wb_redirect  = false;
    fb.wb_target_pc = 0;

    bool just_trapped_or_mret = false;
    const MEM_WB_Reg& in = cpu.mem_wb;

    if (in.valid) {
        if (in.exc_valid) {
            // Halt emulator on EBREAK when halt_on_ebreak is enabled or no trap vector exists
            if (in.exc_code == EXC_BREAKPOINT &&
                (cpu.halt_on_ebreak || (cpu.csr.mtvec & ~0x3u) == 0u)) {
                cpu.halted = true;
                return;
            }

            cpu.csr.mepc   = in.pc;
            cpu.csr.mcause = in.exc_code;
            cpu.csr.mtval  = in.exc_tval;

            bool mie_was = (cpu.csr.mstatus & 0x8u) != 0;
            cpu.csr.mstatus = (cpu.csr.mstatus & ~0x88u) | (mie_was ? 0x80u : 0u); // MPIE = MIE, MIE = 0

            fb.wb_redirect       = true;
            fb.wb_target_pc      = cpu.csr.mtvec & ~0x3u;
            just_trapped_or_mret = true;
        } else {
            // Normal architectural commit
            if (in.wb_en && in.rd != 0) {
                cpu.regs[in.rd] = in.wb_data;
            }
            if (in.csr_write) {
                write_csr_commit(cpu.csr, in.csr_addr, in.csr_wdata);
            }
            cpu.csr.minstret++;

            if (in.csr_op == CsrOp::MRET) {
                bool mpie_was = (cpu.csr.mstatus & 0x80u) != 0;
                cpu.csr.mstatus = (cpu.csr.mstatus & ~0x88u) | (mpie_was ? 0x8u : 0u) | 0x80u; // MIE = MPIE, MPIE = 1
                fb.wb_redirect       = true;
                fb.wb_target_pc      = cpu.csr.mepc;
                just_trapped_or_mret = true;
            } else if (in.csr_op == CsrOp::WFI) {
                cpu.wfi_sleeping     = true;
                fb.wb_redirect       = true;
                fb.wb_target_pc      = in.pc + 4u;
                just_trapped_or_mret = true;
            }
        }
    }

    // Sample asynchronous peripheral interrupt lines
    cpu.csr.mip = bus.sample_irqs();
    uint32_t enabled_pending = cpu.csr.mip & cpu.csr.mie;

    if (enabled_pending != 0) {
        cpu.wfi_sleeping = false;
    }

    // Take interrupt if enabled, nothing mid-flight in MEM, and not already trapping
    bool global_mie = (cpu.csr.mstatus & 0x8u) != 0;
    if (!just_trapped_or_mret && !cpu.mem_active && global_mie && enabled_pending != 0) {
        uint32_t irq_id = 0;
        select_highest_prio_irq(enabled_pending, irq_id);

        cpu.csr.mepc   = oldest_uncommitted_pc(cpu);
        cpu.csr.mcause = IRQ_BIT | irq_id;
        cpu.csr.mtval  = 0;
        cpu.csr.mstatus = (cpu.csr.mstatus & ~0x88u) | 0x80u; // MPIE = 1, MIE = 0

        uint32_t base = cpu.csr.mtvec & ~0x3u;
        bool vectored = (cpu.csr.mtvec & 0x3u) == 1u;
        fb.wb_redirect  = true;
        fb.wb_target_pc = vectored ? (base + 4u * irq_id) : base;
        cpu.stat_irqs++;
    }
}

} // namespace esc
