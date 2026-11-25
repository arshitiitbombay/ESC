#include "../include/bus_system.hpp"

namespace hw {

BusSystem::BusSystem(const esc::ChipSpec& cpu_spec, const MotorHwSpec& hw_spec)
    : cpu_spec_(cpu_spec),
      hw_spec_(hw_spec),
      adc_(hw_spec),
      plant_(hw_spec) {
    reset();
}

void BusSystem::reset() {
    mem_.clear();
    gpio_.reset();
    pwm_.reset();
    adc_.reset(hw_spec_);
    comm_tmr_.reset();
    plant_.reset(hw_spec_);
    logger_.close();
    hw_cycle_ = 0;
    mtime_    = 0;
    mtimecmp_ = 0xFFFFFFFFFFFFFFFFULL;
}

void BusSystem::tick_hw() {
    hw_cycle_++;
    mtime_++;

    // 1. Advance PWM at its faster FPGA PLL clock (cpu_clk * pwm_clk_mult)
    bool adc_trig = pwm_.tick(hw_spec_.pwm_clk_mult, plant_.state().ocp_trip);

    // 2. Step 3-phase inverter + abc motor plant every `plant_substep_cycles`
    int sub = (hw_spec_.plant_substep_cycles < 1) ? 1 : hw_spec_.plant_substep_cycles;
    if ((hw_cycle_ % static_cast<uint64_t>(sub)) == 0) {
        double dt = static_cast<double>(sub) / hw_spec_.cpu_clk_hz;
        plant_.step(dt, pwm_.gates());
    }

    // 3. Advance ADC (S/H on hardware trigger + Gaussian noise + bin quantization + delay)
    adc_.tick(adc_trig, plant_.to_analog(), pwm_.gates());

    // 4. Advance BLDC commutation timer
    comm_tmr_.tick(false);

    // 5. Log CSV trace if opened
    double time_us = (static_cast<double>(hw_cycle_) / hw_spec_.cpu_clk_hz) * 1e6;
    logger_.log(hw_cycle_, time_us, plant_, pwm_, adc_);
}

bool BusSystem::read_imem_burst(uint32_t addr, uint32_t* out_words, int count, int& out_latency) {
    out_latency = cpu_spec_.imem_latency_cycles;
    for (int i = 0; i < count; ++i) {
        if (!mem_.read_imem_word(addr + static_cast<uint32_t>(i * 4), out_words[i])) {
            return (i > 0);
        }
    }
    return true;
}

bool BusSystem::read_data(uint32_t addr, uint8_t width_bytes, uint32_t& out_data, int& out_latency) {
    if (addr < MemRamRom::IMEM_SIZE) {
        out_latency = cpu_spec_.imem_latency_cycles;
        uint32_t aligned = addr & ~0x3u;
        uint32_t word = 0;
        if (!mem_.read_imem_word(aligned, word)) return false;
        uint32_t shift = (addr & 0x3u) * 8u;
        out_data = word >> shift;
        return true;
    }

    if (addr >= MemRamRom::DMEM_BASE && addr < MemRamRom::DMEM_BASE + MemRamRom::DMEM_SIZE) {
        out_latency = cpu_spec_.dmem_read_cycles;
        return mem_.read_dmem(addr, width_bytes, out_data);
    }

    if ((addr & 0xFFFF0000u) == 0x40000000u && width_bytes == 4) {
        out_latency = cpu_spec_.mmio_read_cycles;
        uint32_t block = addr & 0xFFFFF000u;
        uint32_t off   = addr & 0xFFFu;
        switch (block) {
            case 0x40000000u: // SYS_TIMER
                switch (off) {
                    case 0x00: out_data = static_cast<uint32_t>(mtime_ & 0xFFFFFFFFULL); return true;
                    case 0x04: out_data = static_cast<uint32_t>(mtime_ >> 32); return true;
                    case 0x08: out_data = static_cast<uint32_t>(mtimecmp_ & 0xFFFFFFFFULL); return true;
                    case 0x0C: out_data = static_cast<uint32_t>(mtimecmp_ >> 32); return true;
                    default: return false;
                }
            case 0x40001000u: return pwm_.read_reg(off, out_data);
            case 0x40002000u: return adc_.read_reg(off, out_data);
            case 0x40003000u: return comm_tmr_.read_reg(off, out_data);
            case 0x40004000u: return gpio_.read_reg(off, out_data);
            default: return false;
        }
    }

    return false;
}

bool BusSystem::write_data(uint32_t addr, uint8_t width_bytes, uint32_t data, int& out_latency) {
    if (addr >= MemRamRom::DMEM_BASE && addr < MemRamRom::DMEM_BASE + MemRamRom::DMEM_SIZE) {
        out_latency = cpu_spec_.dmem_write_cycles;
        return mem_.write_dmem(addr, width_bytes, data);
    }

    if ((addr & 0xFFFF0000u) == 0x40000000u && width_bytes == 4) {
        out_latency = cpu_spec_.mmio_write_cycles;
        uint32_t block = addr & 0xFFFFF000u;
        uint32_t off   = addr & 0xFFFu;
        switch (block) {
            case 0x40000000u: // SYS_TIMER
                switch (off) {
                    case 0x00: mtime_ = (mtime_ & 0xFFFFFFFF00000000ULL) | data; return true;
                    case 0x04: mtime_ = (mtime_ & 0x00000000FFFFFFFFULL) | (static_cast<uint64_t>(data) << 32); return true;
                    case 0x08: mtimecmp_ = (mtimecmp_ & 0xFFFFFFFF00000000ULL) | data; return true;
                    case 0x0C: mtimecmp_ = (mtimecmp_ & 0x00000000FFFFFFFFULL) | (static_cast<uint64_t>(data) << 32); return true;
                    default: return false;
                }
            case 0x40001000u: return pwm_.write_reg(off, data);
            case 0x40002000u: return adc_.write_reg(off, data);
            case 0x40003000u: return comm_tmr_.write_reg(off, data);
            case 0x40004000u: return gpio_.write_reg(off, data);
            default: return false;
        }
    }

    return false;
}

uint32_t BusSystem::sample_irqs() const {
    uint32_t irqs = gpio_.irq_lines();
    if (mtime_ >= mtimecmp_)    irqs |= (1u << esc::IRQ_MTI);
    if (pwm_.irq_fault())       irqs |= (1u << esc::IRQ_FAULT_OCP);
    if (adc_.irq_eoc())         irqs |= (1u << esc::IRQ_ADC_EOC);
    if (comm_tmr_.irq_pending())irqs |= (1u << esc::IRQ_COMM_TMR);
    if (pwm_.irq_reload())      irqs |= (1u << esc::IRQ_PWM_RELOAD);
    return irqs;
}

} // namespace hw
