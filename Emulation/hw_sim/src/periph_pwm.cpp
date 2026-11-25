#include "../include/periph_pwm.hpp"

namespace hw {

void PeriphPwm::PhaseDeadTime::step(bool cmd_high, bool en_h, bool en_l, int deadtime,
                                    bool& out_h, bool& out_l) {
    bool want_h = en_h && cmd_high;
    bool want_l = en_l && !cmd_high;

    if (!want_h && !want_l) {
        high_on = false;
        low_on  = false;
        dt_cnt  = 0;
    } else if (want_h) {
        if (low_on) {
            low_on = false;
            dt_cnt = deadtime;
        }
        if (dt_cnt > 0) {
            dt_cnt--;
            high_on = false;
        } else {
            high_on = true;
        }
    } else { // want_l
        if (high_on) {
            high_on = false;
            dt_cnt  = deadtime;
        }
        if (dt_cnt > 0) {
            dt_cnt--;
            low_on = false;
        } else {
            low_on = true;
        }
    }

    out_h = high_on;
    out_l = low_on;
}

void PeriphPwm::reset() {
    ctrl_          = 0;
    period_        = 1250;
    deadtime_      = 20;
    duty_a_        = 0;
    duty_b_        = 0;
    duty_c_        = 0;
    shadow_duty_a_ = 0;
    shadow_duty_b_ = 0;
    shadow_duty_c_ = 0;
    out_mask_      = 0x3Fu;
    adc_trig_pt_   = 0;
    counter_       = 0;
    count_up_      = true;
    fault_active_  = false;
    reload_flag_   = false;
    dt_a_ = PhaseDeadTime{};
    dt_b_ = PhaseDeadTime{};
    dt_c_ = PhaseDeadTime{};
    gates_ = GateSignals{};
}

void PeriphPwm::force_fault_trip() {
    fault_active_ = true;
    gates_        = GateSignals{};
    dt_a_         = PhaseDeadTime{};
    dt_b_         = PhaseDeadTime{};
    dt_c_         = PhaseDeadTime{};
}

bool PeriphPwm::read_reg(uint32_t offset, uint32_t& out_data) const {
    switch (offset) {
        case 0x00: out_data = ctrl_; return true;
        case 0x04: out_data = period_; return true;
        case 0x08: out_data = deadtime_; return true;
        case 0x0C: out_data = duty_a_; return true;
        case 0x10: out_data = duty_b_; return true;
        case 0x14: out_data = duty_c_; return true;
        case 0x18: out_data = out_mask_; return true;
        case 0x1C: out_data = adc_trig_pt_; return true;
        case 0x20:
            out_data = (fault_active_ ? 1u : 0u) |
                       (reload_flag_ ? 2u : 0u) |
                       ((count_up_ ? 1u : 0u) << 8);
            return true;
        default:
            out_data = 0;
            return false;
    }
}

bool PeriphPwm::write_reg(uint32_t offset, uint32_t data) {
    switch (offset) {
        case 0x00:
            ctrl_ = data & 0x7u;
            if (data & 0x8u) fault_active_ = false; // FAULT_CLR
            return true;
        case 0x04:
            period_ = (data < 10u) ? 10u : (data & 0xFFFFu);
            return true;
        case 0x08:
            deadtime_ = data & 0x3FFu;
            return true;
        case 0x0C: duty_a_ = (data > period_) ? period_ : data; return true;
        case 0x10: duty_b_ = (data > period_) ? period_ : data; return true;
        case 0x14: duty_c_ = (data > period_) ? period_ : data; return true;
        case 0x18: out_mask_ = data & 0x3Fu; return true;
        case 0x1C: adc_trig_pt_ = (data > period_) ? period_ : data; return true;
        case 0x20:
            if (data & 0x2u) reload_flag_ = false; // W1C RELOAD_FLAG
            return true;
        default:
            return false;
    }
}

bool PeriphPwm::tick(int pwm_ticks, bool ocp_fault_in) {
    if (ocp_fault_in) {
        force_fault_trip();
    }

    if ((ctrl_ & 0x1u) == 0 || fault_active_) {
        gates_ = GateSignals{};
        return false;
    }

    bool adc_trig_fired = false;
    int ticks = (pwm_ticks < 1) ? 1 : pwm_ticks;

    for (int t = 0; t < ticks; ++t) {
        // Check carrier turnaround & ADC trigger
        if (count_up_) {
            if (counter_ >= period_) {
                counter_  = period_;
                count_up_ = false;
                if ((ctrl_ & 0x4u) && adc_trig_pt_ == period_) {
                    adc_trig_fired = true;
                }
            } else {
                counter_++;
                if ((ctrl_ & 0x4u) && adc_trig_pt_ > 0 && adc_trig_pt_ < period_ &&
                    counter_ == adc_trig_pt_) {
                    adc_trig_fired = true;
                }
            }
        } else {
            if (counter_ == 0) {
                count_up_      = true;
                shadow_duty_a_ = duty_a_;
                shadow_duty_b_ = duty_b_;
                shadow_duty_c_ = duty_c_;
                reload_flag_   = true;
                if ((ctrl_ & 0x4u) && adc_trig_pt_ == 0) {
                    adc_trig_fired = true;
                }
            } else {
                counter_--;
            }
        }

        bool cmd_a = (counter_ < shadow_duty_a_);
        bool cmd_b = (counter_ < shadow_duty_b_);
        bool cmd_c = (counter_ < shadow_duty_c_);

        dt_a_.step(cmd_a, (out_mask_ & 0x02u) != 0, (out_mask_ & 0x01u) != 0,
                   static_cast<int>(deadtime_), gates_.ah, gates_.al);
        dt_b_.step(cmd_b, (out_mask_ & 0x08u) != 0, (out_mask_ & 0x04u) != 0,
                   static_cast<int>(deadtime_), gates_.bh, gates_.bl);
        dt_c_.step(cmd_c, (out_mask_ & 0x20u) != 0, (out_mask_ & 0x10u) != 0,
                   static_cast<int>(deadtime_), gates_.ch, gates_.cl);
    }

    return adc_trig_fired;
}

} // namespace hw
