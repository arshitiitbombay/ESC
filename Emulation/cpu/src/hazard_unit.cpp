#include "../include/hazard_unit.hpp"

namespace esc {

void compute_forwarding(const CPUState& cpu, HazardControl& hz) {
    hz.fwd_rs1 = FwdSrc::NONE;
    hz.fwd_rs2 = FwdSrc::NONE;

    if (!cpu.id_ex.valid) {
        return;
    }

    uint8_t rs1 = cpu.id_ex.rs1;
    uint8_t rs2 = cpu.id_ex.rs2;

    bool ex_mem_can_fwd = cpu.ex_mem.valid && cpu.ex_mem.wb_en &&
                          !cpu.ex_mem.is_load && !cpu.ex_mem.exc_valid &&
                          (cpu.ex_mem.rd != 0);
    bool mem_wb_can_fwd = cpu.mem_wb.valid && cpu.mem_wb.wb_en &&
                          !cpu.mem_wb.exc_valid && (cpu.mem_wb.rd != 0);

    if (rs1 != 0) {
        if (ex_mem_can_fwd && cpu.ex_mem.rd == rs1) {
            hz.fwd_rs1 = FwdSrc::EX_MEM;
        } else if (mem_wb_can_fwd && cpu.mem_wb.rd == rs1) {
            hz.fwd_rs1 = FwdSrc::MEM_WB;
        }
    }
    if (rs2 != 0) {
        if (ex_mem_can_fwd && cpu.ex_mem.rd == rs2) {
            hz.fwd_rs2 = FwdSrc::EX_MEM;
        } else if (mem_wb_can_fwd && cpu.mem_wb.rd == rs2) {
            hz.fwd_rs2 = FwdSrc::MEM_WB;
        }
    }
}

void compute_hazards(const CPUState& cpu, const StageFeedback& fb, HazardControl& hz) {
    hz.freeze_fetch_pop = false;
    hz.freeze_if_id     = false;
    hz.freeze_id_ex     = false;
    hz.freeze_ex_mem    = false;

    hz.flush_fetch_q    = false;
    hz.flush_if_id      = false;
    hz.flush_id_ex      = false;
    hz.flush_ex_mem     = false;
    hz.flush_mem_wb     = false;

    hz.redirect_pc_en   = false;
    hz.redirect_pc      = 0;

    // 1. Highest priority: WB Trap / Exception / Interrupt / MRET //// struxtural hazard
    if (fb.wb_redirect) {
        hz.flush_fetch_q  = true;
        hz.flush_if_id    = true;
        hz.flush_id_ex    = true;
        hz.flush_ex_mem   = true;
        hz.flush_mem_wb   = true;
        hz.redirect_pc_en = true;
        hz.redirect_pc    = fb.wb_target_pc;
        return;
    }

    // 2. Multi-cycle MEM wait state stall //// structural hazard
    if (fb.mem_busy) {
        hz.freeze_fetch_pop = true;
        hz.freeze_if_id     = true;
        hz.freeze_id_ex     = true;
        hz.freeze_ex_mem    = true;
        hz.flush_mem_wb     = true; // Insert bubble into MEM_WB
        return;
    }

    // 3. Multi-cycle EX stall (MUL / DIV / multi-cycle Custom-0) //// Structural Hazard
    if (fb.ex_busy) {
        hz.freeze_fetch_pop = true;
        hz.freeze_if_id     = true;
        hz.freeze_id_ex     = true;
        hz.flush_ex_mem     = true; // Insert bubble into EX_MEM
        return;
    }

    // 4. Branch / Jump taken in EX -> flush IF and ID (2-cycle penalty) /// Branch Misprediction
    if (fb.branch_taken) {
        hz.flush_fetch_q  = true;
        hz.flush_if_id    = true;
        hz.flush_id_ex    = true;
        hz.redirect_pc_en = true;
        hz.redirect_pc    = fb.branch_target;
        return;
    }

    // 5. Load-Use Data Hazard: load in ID_EX whose rd matches IF_ID source reg
    if (cpu.id_ex.valid && is_load_op(cpu.id_ex.mem_op) && cpu.id_ex.rd != 0) {
        bool hit_rs1 = fb.id_uses_rs1 && (fb.id_rs1 == cpu.id_ex.rd);
        bool hit_rs2 = fb.id_uses_rs2 && (fb.id_rs2 == cpu.id_ex.rd);
        if (hit_rs1 || hit_rs2) {
            hz.freeze_fetch_pop = true;
            hz.freeze_if_id     = true;
            hz.flush_id_ex      = true; // 1-cycle bubble into ID_EX
        }
    }
}

} // namespace esc
