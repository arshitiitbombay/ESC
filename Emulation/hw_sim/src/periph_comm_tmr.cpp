#include "../include/periph_comm_tmr.hpp"

namespace hw {

void PeriphCommTmr::reset() {
    ctrl_       = 0;
    cnt_        = 0;
    last_cap_   = 0;
    cap_period_ = 0;
    delay_cmp_  = 0;
    delay_arm_  = false;
    irq_flag_   = false;
}

bool PeriphCommTmr::read_reg(uint32_t offset, uint32_t& out_data) const {
    switch (offset) {
        case 0x00: out_data = ctrl_ | (irq_flag_ ? 0x4u : 0u); return true;
        case 0x04: out_data = cnt_; return true;
        case 0x08: out_data = cap_period_; return true;
        case 0x0C: out_data = delay_cmp_; return true;
        default:   out_data = 0; return false;
    }
}

bool PeriphCommTmr::write_reg(uint32_t offset, uint32_t data) {
    switch (offset) {
        case 0x00:
            ctrl_ = data & 0x3u;
            if (data & 0x4u) irq_flag_ = false; // W1C
            if (data & 0x8u) {                  // SW_CAP
                cap_period_ = cnt_ - last_cap_;
                last_cap_   = cnt_;
            }
            return true;
        case 0x0C:
            delay_cmp_ = data;
            delay_arm_ = (data > 0);
            if (data == 0) irq_flag_ = true;
            return true;
        default:
            return false;
    }
}

void PeriphCommTmr::tick(bool zc_event) {
    if ((ctrl_ & 0x1u) == 0) return;

    cnt_++;
    if (zc_event) {
        cap_period_ = cnt_ - last_cap_;
        last_cap_   = cnt_;
    }
    if (delay_arm_) {
        if (delay_cmp_ > 1) {
            delay_cmp_--;
        } else {
            delay_cmp_ = 0;
            delay_arm_ = false;
            irq_flag_  = true;
        }
    }
}

} // namespace hw
