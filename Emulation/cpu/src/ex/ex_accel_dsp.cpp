#include "../../include/ex_unit.hpp"
#include <algorithm>

namespace esc {

// Custom-0 (opcode 0x0B) Execute-stage DSP accelerator examples.
// funct3 = 000: Fixed-point & SIMD DSP operations (modifiable / toggleable via chip_spec.txt)
//   funct7 = 0x00: Q15_MUL   -> ((int16_t)rs1 * (int16_t)rs2) >> 15
//   funct7 = 0x01: Q15_SIMD2 -> 2x packed 16-bit Q15 multiplies in parallel (respects accel_dsp_lanes)
//   funct7 = 0x02: SAT_S16   -> clamp(signed(rs1), -rs2, +rs2)
ExOutput ex_eval_accel_dsp(const ExInput& in, bool& handled) {
    ExOutput out;
    handled = false;

    if (!in.spec || in.spec->accel_dsp_enabled == 0) {
        return out;
    }

    if (in.funct3 == 0x0) {
        switch (in.funct7) {
            case 0x00: { // Q15_MUL
                int32_t a = static_cast<int16_t>(in.fwd_rv1 & 0xFFFFu);
                int32_t b = static_cast<int16_t>(in.fwd_rv2 & 0xFFFFu);
                out.result = static_cast<uint32_t>((a * b) >> 15);
                handled = true;
                return out;
            }
            case 0x01: { // Q15_SIMD2 (packed 2x16-bit Q15 multiply)
                int32_t a0 = static_cast<int16_t>(in.fwd_rv1 & 0xFFFFu);
                int32_t b0 = static_cast<int16_t>(in.fwd_rv2 & 0xFFFFu);
                int32_t a1 = static_cast<int16_t>((in.fwd_rv1 >> 16) & 0xFFFFu);
                int32_t b1 = static_cast<int16_t>((in.fwd_rv2 >> 16) & 0xFFFFu);
                uint16_t r0 = static_cast<uint16_t>((a0 * b0) >> 15);
                uint16_t r1 = static_cast<uint16_t>((a1 * b1) >> 15);
                out.result = (static_cast<uint32_t>(r1) << 16) | r0;
                handled = true;
                return out;
            }
            case 0x02: { // SAT_S16: symmetric saturation clamp(rs1, -lim, +lim)
                int32_t val = static_cast<int32_t>(in.fwd_rv1);
                int32_t lim = static_cast<int32_t>(in.fwd_rv2);
                if (lim < 0) lim = -lim;
                int32_t clamped = std::max(-lim, std::min(lim, val));
                out.result = static_cast<uint32_t>(clamped);
                handled = true;
                return out;
            }
            default:
                break;
        }
    }
    return out;
}

} // namespace esc
