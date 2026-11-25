#include "../include/bus_system.hpp"
#include <cstring>
#include <fstream>

namespace hw {

MemRamRom::MemRamRom()
    : imem_(IMEM_SIZE, 0), dmem_(DMEM_SIZE, 0) {}

void MemRamRom::clear() {
    std::fill(imem_.begin(), imem_.end(), 0);
    std::fill(dmem_.begin(), dmem_.end(), 0);
}

bool MemRamRom::load_imem_bin(const std::string& path) {
    std::ifstream ifs(path.c_str(), std::ios::binary);
    if (!ifs.is_open()) return false;
    ifs.read(reinterpret_cast<char*>(imem_.data()), static_cast<std::streamsize>(IMEM_SIZE));
    return true;
}

void MemRamRom::load_imem_words(const std::vector<uint32_t>& words, uint32_t offset_bytes) {
    for (size_t i = 0; i < words.size(); ++i) {
        uint32_t off = offset_bytes + static_cast<uint32_t>(i * 4);
        if (off + 4 > IMEM_SIZE) break;
        uint32_t w = words[i];
        imem_[off + 0] = static_cast<uint8_t>(w & 0xFFu);
        imem_[off + 1] = static_cast<uint8_t>((w >> 8) & 0xFFu);
        imem_[off + 2] = static_cast<uint8_t>((w >> 16) & 0xFFu);
        imem_[off + 3] = static_cast<uint8_t>((w >> 24) & 0xFFu);
    }
}

bool MemRamRom::read_imem_word(uint32_t addr, uint32_t& out_word) const {
    if ((addr & 0x3u) != 0 || addr + 4 > IMEM_SIZE) return false;
    out_word = static_cast<uint32_t>(imem_[addr + 0]) |
               (static_cast<uint32_t>(imem_[addr + 1]) << 8) |
               (static_cast<uint32_t>(imem_[addr + 2]) << 16) |
               (static_cast<uint32_t>(imem_[addr + 3]) << 24);
    return true;
}

bool MemRamRom::read_dmem(uint32_t addr, uint8_t width, uint32_t& out_data) const {
    if (addr < DMEM_BASE) return false;
    uint32_t off = addr - DMEM_BASE;
    if (off + width > DMEM_SIZE) return false;

    uint32_t val = 0;
    for (uint8_t i = 0; i < width; ++i) {
        val |= static_cast<uint32_t>(dmem_[off + i]) << (8 * i);
    }
    out_data = val;
    return true;
}

bool MemRamRom::write_dmem(uint32_t addr, uint8_t width, uint32_t data) {
    if (addr < DMEM_BASE) return false;
    uint32_t off = addr - DMEM_BASE;
    if (off + width > DMEM_SIZE) return false;

    for (uint8_t i = 0; i < width; ++i) {
        dmem_[off + i] = static_cast<uint8_t>((data >> (8 * i)) & 0xFFu);
    }
    return true;
}

} // namespace hw
