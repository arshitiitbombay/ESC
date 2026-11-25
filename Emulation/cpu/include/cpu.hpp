#ifndef ESC_CPU_HPP
#define ESC_CPU_HPP

#include "bus_if.hpp"
#include "ex_unit.hpp"
#include "hazard_unit.hpp"
#include "pipeline_regs.hpp"

namespace esc {

// Stage functions (each implemented in its own .cpp file)
void stage_if(CPUState& cpu, BusIF& bus, const ChipSpec& spec, const HazardControl& hz);
void id_peek_sources(const CPUState& cpu, StageFeedback& fb);
void stage_id(CPUState& cpu, const ChipSpec& spec);
void stage_ex(CPUState& cpu, const ChipSpec& spec, const HazardControl& hz, StageFeedback& fb);
void stage_mem(CPUState& cpu, BusIF& bus, StageFeedback& fb);
void stage_wb(CPUState& cpu, BusIF& bus, StageFeedback& fb);

class RiscvCPU {
public:
    RiscvCPU(BusIF& bus, const ChipSpec& spec);

    void reset(uint32_t boot_pc = 0x00000000u);
    void step_cycle();

    const CPUState& state() const { return state_; }
    CPUState&       mutable_state() { return state_; }
    const ChipSpec& spec() const { return spec_; }

private:
    BusIF&   bus_;
    ChipSpec spec_;
    CPUState state_;
};

} // namespace esc

#endif // ESC_CPU_HPP
