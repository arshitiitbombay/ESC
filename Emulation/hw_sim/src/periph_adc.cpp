#include "../include/periph_adc.hpp"
#include <algorithm>
#include <cmath>

namespace hw {

PeriphAdc::PeriphAdc(const MotorHwSpec& spec) : rng_(42) {
    reset(spec);
}

void PeriphAdc::reset(const MotorHwSpec& spec) {
    spec_      = spec;
    ctrl_      = 0x00007F00u; // Default CH_MASK = CH0..CH6 enabled
    eoc_flag_  = false;
    busy_      = false;
    conv_left_ = 0;
    zc_comp_   = 0;
    zc_latch_  = 0;
    for (int i = 0; i < 8; ++i) {
        ch_regs_[i]  = 0;
        ch_latch_[i] = 0;
    }
}

uint16_t PeriphAdc::quantize_bin(double val, double min_v, double max_v, double noise_sigma) {
    double noisy = val;
    if (noise_sigma > 0.0) {
        std::normal_distribution<double> dist(0.0, noise_sigma);
        noisy += dist(rng_);
    }

    int bins = (1 << spec_.adc_bits);
    double norm = (noisy - min_v) / (max_v - min_v);
    if (norm < 0.0) norm = 0.0;
    if (norm > 1.0) norm = 1.0;

    int q = static_cast<int>(std::floor(norm * (bins - 1) + 0.5));
    if (q < 0) q = 0;
    if (q >= bins) q = bins - 1;
    return static_cast<uint16_t>(q);
}

void PeriphAdc::start_conversion(const AnalogInputs& analog, const GateSignals& gates) {
    // Shunt topology toggle: LOW_SIDE only sees phase current while its low-side FET is ON
    double ia_in = (spec_.shunt_mode == ShuntMode::LOW_SIDE && !gates.al) ? 0.0 : analog.ia;
    double ib_in = (spec_.shunt_mode == ShuntMode::LOW_SIDE && !gates.bl) ? 0.0 : analog.ib;
    double ic_in = (spec_.shunt_mode == ShuntMode::LOW_SIDE && !gates.cl) ? 0.0 : analog.ic;

    ch_latch_[0] = quantize_bin(ia_in, -spec_.adc_i_max, spec_.adc_i_max, spec_.adc_i_noise_sigma);
    ch_latch_[1] = quantize_bin(ib_in, -spec_.adc_i_max, spec_.adc_i_max, spec_.adc_i_noise_sigma);
    ch_latch_[2] = quantize_bin(ic_in, -spec_.adc_i_max, spec_.adc_i_max, spec_.adc_i_noise_sigma);
    ch_latch_[3] = quantize_bin(analog.vbus, 0.0, spec_.adc_v_max, spec_.adc_v_noise_sigma);
    ch_latch_[4] = quantize_bin(analog.va,   0.0, spec_.adc_v_max, spec_.adc_v_noise_sigma);
    ch_latch_[5] = quantize_bin(analog.vb,   0.0, spec_.adc_v_max, spec_.adc_v_noise_sigma);
    ch_latch_[6] = quantize_bin(analog.vc,   0.0, spec_.adc_v_max, spec_.adc_v_noise_sigma);
    ch_latch_[7] = quantize_bin(analog.aux_temp, 0.0, 150.0, 0.1);

    double half_bus = 0.5 * analog.vbus;
    zc_latch_ = static_cast<uint8_t>(
        ((analog.va > half_bus) ? 1u : 0u) |
        ((analog.vb > half_bus) ? 2u : 0u) |
        ((analog.vc > half_bus) ? 4u : 0u));

    uint32_t mask = (ctrl_ >> 8) & 0xFFu;
    int num_ch = 0;
    for (int i = 0; i < 8; ++i) {
        if (mask & (1u << i)) num_ch++;
    }
    if (num_ch == 0) num_ch = 1;

    int total_cycles = num_ch * std::max(1, spec_.adc_conv_cycles_per_ch);
    if (total_cycles <= 1) {
        for (int i = 0; i < 8; ++i) ch_regs_[i] = ch_latch_[i];
        zc_comp_  = zc_latch_;
        busy_     = false;
        eoc_flag_ = true;
    } else {
        busy_      = true;
        conv_left_ = total_cycles - 1;
    }
}

void PeriphAdc::tick(bool hw_trig_pulse, const AnalogInputs& analog, const GateSignals& gates) {
    bool sw_start = (ctrl_ & 0x2u) != 0;
    ctrl_ &= ~0x2u; // Self-clearing SW_START

    bool hw_trig = ((ctrl_ & 0x1u) != 0) && hw_trig_pulse;

    if (!busy_ && (hw_trig || sw_start)) {
        start_conversion(analog, gates);
        return;
    }

    if (busy_) {
        if (conv_left_ > 1) {
            conv_left_--;
        } else {
            for (int i = 0; i < 8; ++i) ch_regs_[i] = ch_latch_[i];
            zc_comp_   = zc_latch_;
            busy_      = false;
            conv_left_ = 0;
            eoc_flag_  = true;
        }
    }
}

bool PeriphAdc::read_reg(uint32_t offset, uint32_t& out_data) const {
    if (offset == 0x00) {
        out_data = ctrl_;
        return true;
    }
    if (offset == 0x04) {
        out_data = (eoc_flag_ ? 1u : 0u) |
                   (busy_ ? 2u : 0u) |
                   (static_cast<uint32_t>(zc_comp_) << 8);
        return true;
    }
    if (offset >= 0x08 && offset <= 0x24 && (offset & 0x3u) == 0) {
        int ch = static_cast<int>((offset - 0x08) / 4);
        out_data = ch_regs_[ch];
        return true;
    }
    out_data = 0;
    return false;
}

bool PeriphAdc::write_reg(uint32_t offset, uint32_t data) {
    if (offset == 0x00) {
        ctrl_ = data & 0x0001FF03u;
        return true;
    }
    if (offset == 0x04) {
        if (data & 0x1u) eoc_flag_ = false; // W1C
        return true;
    }
    return false;
}

} // namespace hw
