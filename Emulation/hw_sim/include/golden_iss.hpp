#ifndef ESC_HW_SIM_GOLDEN_ISS_HPP
#define ESC_HW_SIM_GOLDEN_ISS_HPP

#include "../../cpu/include/isa.hpp"
#include "../../cpu/include/pipeline_regs.hpp"
#include "bus_system.hpp"
#include <cstdint>

namespace hw {

// Pure non-pipelined 1-instruction-per-step Golden Reference Simulator.
// Zero pipeline registers, zero forwarding muxes, zero prefetch buffer.
// Used for lockstep differential verification against the 5-stage pipelined CPU.
class GoldenISS {
public:
    GoldenISS(BusSystem& bus, const esc::ChipSpec& spec);

    void reset(uint32_t boot_pc = 0);
    void step_insn();

    uint32_t pc() const { return pc_; }
    uint32_t reg(int idx) const { return regs_[idx & 0x1F]; }
    const esc::CSRState& csr() const { return csr_; }
    bool halted() const { return halted_; }

private:
    void take_trap(uint32_t cause, uint32_t tval);
    bool read_csr(uint16_t addr, uint32_t& out) const;
    void write_csr(uint16_t addr, uint32_t val);

    BusSystem&    bus_;
    esc::ChipSpec spec_;
    uint32_t      pc_       = 0;
    uint32_t      regs_[32] = {};
    esc::CSRState csr_;
    bool          halted_   = false;
};

} // namespace hw

#endif // ESC_HW_SIM_GOLDEN_ISS_HPP
