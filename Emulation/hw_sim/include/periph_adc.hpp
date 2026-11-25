#ifndef ESC_HW_SIM_PERIPH_ADC_HPP
#define ESC_HW_SIM_PERIPH_ADC_HPP

#include "hw_spec.hpp"
#include "periph_pwm.hpp"
#include <cstdint>
#include <random>

namespace hw {

struct AnalogInputs {
    double ia = 0.0;
    double ib = 0.0;
    double ic = 0.0;
    double vbus = 24.0;
    double va = 0.0;
    double vb = 0.0;
    double vc = 0.0;
    double aux_temp = 25.0;
};

// Behavioural 8-Channel ADC (0x4000_2000)
// - No analog LPF (digital filtering runs on RISC-V CPU)
// - Adds Gaussian noise at input + simple bin quantization
// - Models per-channel SAR conversion delay before EOC IRQ
class PeriphAdc {
public:
    explicit PeriphAdc(const MotorHwSpec& spec);

    void reset(const MotorHwSpec& spec);
    bool read_reg(uint32_t offset, uint32_t& out_data) const;
    bool write_reg(uint32_t offset, uint32_t data);

    // Call once per CPU cycle; triggers S/H if hw_trig_pulse && HW_TRIG_EN
    void tick(bool hw_trig_pulse, const AnalogInputs& analog, const GateSignals& gates);

    bool irq_eoc() const { return eoc_flag_ && ((ctrl_ & (1u << 16)) != 0); }
    uint16_t raw_ch(int idx) const { return (idx >= 0 && idx < 8) ? ch_regs_[idx] : 0; }

private:
    void start_conversion(const AnalogInputs& analog, const GateSignals& gates);
    uint16_t quantize_bin(double val, double min_v, double max_v, double noise_sigma);

    MotorHwSpec spec_;
    std::mt19937 rng_;

    uint32_t ctrl_        = 0;    // [0] HW_TRIG_EN, [1] SW_START, [15:8] CH_MASK, [16] EOC_IRQ_EN
    bool     eoc_flag_    = false;
    bool     busy_        = false;
    int      conv_left_   = 0;
    uint8_t  zc_comp_     = 0;    // [2:0] = Va/Vb/Vc > Vbus/2

    uint16_t ch_regs_[8]  = {};
    uint16_t ch_latch_[8] = {};
    uint8_t  zc_latch_    = 0;
};

} // namespace hw

#endif // ESC_HW_SIM_PERIPH_ADC_HPP
