#ifndef ESC_HW_SIM_PERIPH_COMM_TMR_HPP
#define ESC_HW_SIM_PERIPH_COMM_TMR_HPP

#include <cstdint>

namespace hw {

// Commutation & Capture Timer (0x4000_3000) for BLDC 6-step 30-deg delay & RPM
class PeriphCommTmr {
public:
    void reset();
    bool read_reg(uint32_t offset, uint32_t& out_data) const;
    bool write_reg(uint32_t offset, uint32_t data);

    void tick(bool zc_event = false);
    bool irq_pending() const { return irq_flag_ && ((ctrl_ & 0x2u) != 0); }

private:
    uint32_t ctrl_       = 0; // [0] EN, [1] IRQ_EN, [2] IRQ_FLAG (W1C), [3] SW_CAP
    uint32_t cnt_        = 0;
    uint32_t last_cap_   = 0;
    uint32_t cap_period_ = 0;
    uint32_t delay_cmp_  = 0;
    bool     delay_arm_  = false;
    bool     irq_flag_   = false;
};

} // namespace hw

#endif // ESC_HW_SIM_PERIPH_COMM_TMR_HPP
