#ifndef ESC_HW_SIM_PERIPH_PWM_HPP
#define ESC_HW_SIM_PERIPH_PWM_HPP

#include <cstdint>

namespace hw {

struct GateSignals {
    bool ah = false;
    bool al = false;
    bool bh = false;
    bool bl = false;
    bool ch = false;
    bool cl = false;
};

// Behavioural 3-Phase Complementary PWM Generator (0x4000_1000)
// Runs at (cpu_clk * pwm_clk_mult) for high-resolution FPGA PWM generation.
class PeriphPwm {
public:
    void reset();
    bool read_reg(uint32_t offset, uint32_t& out_data) const;
    bool write_reg(uint32_t offset, uint32_t data);

    // Advance PWM logic by `pwm_ticks` faster-clock edges.
    // Returns true if hardware ADC trigger pulse fired during this CPU cycle.
    bool tick(int pwm_ticks, bool ocp_fault_in);

    // Force immediate hardware fault trip (e.g. Watchdog or OCP)
    void force_fault_trip();

    const GateSignals& gates() const { return gates_; }
    bool irq_reload() const { return reload_flag_; }
    bool irq_fault()  const { return fault_active_; }
    uint32_t duty_a() const { return shadow_duty_a_; }
    uint32_t duty_b() const { return shadow_duty_b_; }
    uint32_t duty_c() const { return shadow_duty_c_; }

private:
    struct PhaseDeadTime {
        bool high_on = false;
        bool low_on  = false;
        int  dt_cnt  = 0;
        void step(bool cmd_high, bool en_h, bool en_l, int deadtime, bool& out_h, bool& out_l);
    };

    uint32_t ctrl_        = 0;      // [0] EN, [1] MODE(0=PMSM,1=BLDC), [2] ADC_TRIG_EN, [3] FAULT_CLR
    uint32_t period_      = 1250;   // ARR (default 200 MHz / (2*1250) = 80 kHz center-aligned)
    uint32_t deadtime_    = 20;     // Dead-time in PWM clock ticks
    uint32_t duty_a_      = 0;
    uint32_t duty_b_      = 0;
    uint32_t duty_c_      = 0;
    uint32_t shadow_duty_a_ = 0;
    uint32_t shadow_duty_b_ = 0;
    uint32_t shadow_duty_c_ = 0;
    uint32_t out_mask_    = 0x3Fu;  // [5:0] = {CH, CL, BH, BL, AH, AL}
    uint32_t adc_trig_pt_ = 0;

    uint32_t counter_     = 0;
    bool     count_up_    = true;
    bool     fault_active_= false;
    bool     reload_flag_ = false;

    PhaseDeadTime dt_a_, dt_b_, dt_c_;
    GateSignals   gates_;
};

} // namespace hw

#endif // ESC_HW_SIM_PERIPH_PWM_HPP
