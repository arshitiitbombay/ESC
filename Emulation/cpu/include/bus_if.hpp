#ifndef ESC_BUS_IF_HPP
#define ESC_BUS_IF_HPP

#include <cstdint>

namespace esc {

// Abstract interface between the pure RISC-V CPU core and external hw_sim devices.
// The CPU knows nothing about RAM, GPIO, PWM, ADC, or motor physics.
class BusIF {
public:
    virtual ~BusIF() {}

    // Fetch up to `count` sequential 32-bit instruction words starting at `addr`.
    // Returns false on bus fault; sets `out_latency` (in cycles) for the burst.
    virtual bool read_imem_burst(uint32_t addr, uint32_t* out_words, int count, int& out_latency) = 0;

    // Data / MMIO read (width_bytes = 1, 2, or 4).
    virtual bool read_data(uint32_t addr, uint8_t width_bytes, uint32_t& out_data, int& out_latency) = 0;

    // Data / MMIO write (width_bytes = 1, 2, or 4).
    virtual bool write_data(uint32_t addr, uint8_t width_bytes, uint32_t data, int& out_latency) = 0;

    // Sample active external interrupt lines (bit position = RISC-V mip/mcause bit).
    virtual uint32_t sample_irqs() const = 0;
};

} // namespace esc

#endif // ESC_BUS_IF_HPP
