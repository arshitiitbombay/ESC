#include "../include/bus_system.hpp"

namespace hw {

BusSystem::BusSystem(const esc::ChipSpec& spec) : spec_(spec) {
    reset();
}

void BusSystem::reset() {
    mem_.clear();
    gpio_.reset();
    mtime_    = 0;
    mtimecmp_ = 0xFFFFFFFFFFFFFFFFULL;
}

void BusSystem::tick_hw() {
    mtime_++;
}

bool BusSystem::read_imem_burst(uint32_t addr, uint32_t* out_words, int count, int& out_latency) {
    out_latency = spec_.imem_latency_cycles;
    for (int i = 0; i < count; ++i) {
        if (!mem_.read_imem_word(addr + static_cast<uint32_t>(i * 4), out_words[i])) {
            return (i > 0); // At least first word succeeded; boundary padded below
        }
    }
    return true;
}

bool BusSystem::read_data(uint32_t addr, uint8_t width_bytes, uint32_t& out_data, int& out_latency) {
    // Allow reading constants from IMEM (RODATA)
    if (addr < MemRamRom::IMEM_SIZE) {
        out_latency = spec_.imem_latency_cycles;
        uint32_t aligned = addr & ~0x3u;
        uint32_t word = 0;
        if (!mem_.read_imem_word(aligned, word)) return false;
        uint32_t shift = (addr & 0x3u) * 8u;
        out_data = word >> shift;
        return true;
    }

    if (addr >= MemRamRom::DMEM_BASE && addr < MemRamRom::DMEM_BASE + MemRamRom::DMEM_SIZE) {
        out_latency = spec_.dmem_read_cycles;
        return mem_.read_dmem(addr, width_bytes, out_data);
    }

    // MMIO Space (0x4000_xxxx, word-aligned 32-bit)
    if ((addr & 0xFFFF0000u) == 0x40000000u && width_bytes == 4) {
        out_latency = spec_.mmio_read_cycles;
        uint32_t block = addr & 0xFFFFF000u;
        uint32_t off   = addr & 0xFFFu;
        if (block == 0x40000000u) { // SYS_TIMER
            switch (off) {
                case 0x00: out_data = static_cast<uint32_t>(mtime_ & 0xFFFFFFFFULL); return true;
                case 0x04: out_data = static_cast<uint32_t>(mtime_ >> 32); return true;
                case 0x08: out_data = static_cast<uint32_t>(mtimecmp_ & 0xFFFFFFFFULL); return true;
                case 0x0C: out_data = static_cast<uint32_t>(mtimecmp_ >> 32); return true;
                default: return false;
            }
        }
        if (block == 0x40004000u) { // PORTS_IO / GPIO
            return gpio_.read_reg(off, out_data);
        }
    }

    return false;
}

bool BusSystem::write_data(uint32_t addr, uint8_t width_bytes, uint32_t data, int& out_latency) {
    if (addr >= MemRamRom::DMEM_BASE && addr < MemRamRom::DMEM_BASE + MemRamRom::DMEM_SIZE) {
        out_latency = spec_.dmem_write_cycles;
        return mem_.write_dmem(addr, width_bytes, data);
    }

    if ((addr & 0xFFFF0000u) == 0x40000000u && width_bytes == 4) {
        out_latency = spec_.mmio_write_cycles;
        uint32_t block = addr & 0xFFFFF000u;
        uint32_t off   = addr & 0xFFFu;
        if (block == 0x40000000u) { // SYS_TIMER
            switch (off) {
                case 0x00: mtime_ = (mtime_ & 0xFFFFFFFF00000000ULL) | data; return true;
                case 0x04: mtime_ = (mtime_ & 0x00000000FFFFFFFFULL) | (static_cast<uint64_t>(data) << 32); return true;
                case 0x08: mtimecmp_ = (mtimecmp_ & 0xFFFFFFFF00000000ULL) | data; return true;
                case 0x0C: mtimecmp_ = (mtimecmp_ & 0x00000000FFFFFFFFULL) | (static_cast<uint64_t>(data) << 32); return true;
                default: return false;
            }
        }
        if (block == 0x40004000u) { // PORTS_IO / GPIO
            return gpio_.write_reg(off, data);
        }
    }

    return false;
}

uint32_t BusSystem::sample_irqs() const {
    uint32_t irqs = gpio_.irq_lines();
    if (mtime_ >= mtimecmp_) {
        irqs |= (1u << esc::IRQ_MTI);
    }
    return irqs;
}

} // namespace hw
