#include "../include/bus_system.hpp"
#include <iostream>

namespace hw {

void GpioPort::reset() {
    gpio_dir_  = 0;
    gpio_out_  = 0;
    gpio_in_   = 0;
    irq_lines_ = 0;
    uart_log_.clear();
}

bool GpioPort::read_reg(uint32_t offset, uint32_t& out_data) const {
    switch (offset) {
        case 0x00: out_data = gpio_dir_; return true;
        case 0x04: out_data = gpio_out_; return true;
        case 0x08: out_data = gpio_in_;  return true;
        case 0x18: out_data = 0x1u;      return true; // UART_STATUS: TX_READY=1
        case 0x20: out_data = irq_lines_; return true; // External IRQ status mirror
        default:   out_data = 0;         return false;
    }
}

bool GpioPort::write_reg(uint32_t offset, uint32_t data) {
    switch (offset) {
        case 0x00: gpio_dir_ = static_cast<uint16_t>(data & 0xFFFFu); return true;
        case 0x04: gpio_out_ = static_cast<uint16_t>(data & 0xFFFFu); return true;
        case 0x14: { // UART_TX_DATA
            char ch = static_cast<char>(data & 0xFFu);
            uart_log_.push_back(ch);
            return true;
        }
        case 0x20: // W1C external IRQ line ack (handy for GPIO/ADC testbench)
            irq_lines_ &= ~data;
            return true;
        default:
            return false;
    }
}

void GpioPort::set_input_pin(uint16_t mask, bool high) {
    if (high) gpio_in_ |= mask;
    else      gpio_in_ &= static_cast<uint16_t>(~mask);
}

void GpioPort::assert_irq_line(uint8_t irq_id, bool active) {
    if (irq_id >= 32) return;
    if (active) irq_lines_ |= (1u << irq_id);
    else        irq_lines_ &= ~(1u << irq_id);
}

} // namespace hw
