#ifndef ESC_HAZARD_UNIT_HPP
#define ESC_HAZARD_UNIT_HPP

#include "pipeline_regs.hpp"
#include <cstdint>

namespace esc {

enum class FwdSrc : uint8_t {
    NONE = 0,
    EX_MEM,
    MEM_WB
};

struct StageFeedback {
    // From ID (combinational peek of IF_ID)
    uint8_t id_rs1      = 0;
    uint8_t id_rs2      = 0;
    bool    id_uses_rs1 = false;
    bool    id_uses_rs2 = false;

    // From EX
    bool     ex_busy        = false;
    bool     branch_taken   = false;
    uint32_t branch_target  = 0;

    // From MEM
    bool     mem_busy       = false;

    // From WB (highest priority: trap or MRET)
    bool     wb_redirect    = false;
    uint32_t wb_target_pc   = 0;
};

struct HazardControl {
    // Freeze controls for each pipeline boundary
    bool     freeze_fetch_pop = false; // Do not pop next insn from FetchQueue
    bool     freeze_if_id     = false; // Hold current IF_ID register
    bool     freeze_id_ex     = false; // Hold current ID_EX register
    bool     freeze_ex_mem    = false; // Hold current EX_MEM register

    // Bubble / Flush controls
    bool     flush_fetch_q    = false;
    bool     flush_if_id      = false;
    bool     flush_id_ex      = false;
    bool     flush_ex_mem     = false;
    bool     flush_mem_wb     = false;

    bool     redirect_pc_en   = false;
    uint32_t redirect_pc      = 0;

    FwdSrc   fwd_rs1          = FwdSrc::NONE;
    FwdSrc   fwd_rs2          = FwdSrc::NONE;
};

void compute_forwarding(const CPUState& cpu, HazardControl& hz);
void compute_hazards(const CPUState& cpu, const StageFeedback& fb, HazardControl& hz);

} // namespace esc

#endif // ESC_HAZARD_UNIT_HPP
