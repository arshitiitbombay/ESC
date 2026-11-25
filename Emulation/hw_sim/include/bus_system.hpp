#ifndef ESC_HW_SIM_BUS_SYSTEM_HPP
#define ESC_HW_SIM_BUS_SYSTEM_HPP

#include "../../cpu/include/bus_if.hpp"
#include "../../cpu/include/pipeline_regs.hpp"
#include "hw_spec.hpp"
#include "motor_plant.hpp"
#include "periph_adc.hpp"
#include "periph_comm_tmr.hpp"
#include "periph_pwm.hpp"
#include <cstdint>
#include <string>
#include <vector>

namespace hw {

// Simple 64 KB IMEM + 64 KB DMEM backing store
class MemRamRom {
public:
    static const uint32_t IMEM_BASE = 0x00000000u;
    static const uint32_t IMEM_SIZE = 64u * 1024u;
    static const uint32_t DMEM_BASE = 0x20000000u;
    static const uint32_t DMEM_SIZE = 64u * 1024u;

    MemRamRom();

    void clear();
    bool load_imem_bin(const std::string& path);
    void load_imem_words(const std::vector<uint32_t>& words, uint32_t offset_bytes = 0);

    bool read_imem_word(uint32_t addr, uint32_t& out_word) const;
    bool read_dmem(uint32_t addr, uint8_t width, uint32_t& out_data) const;
    bool write_dmem(uint32_t addr, uint8_t width, uint32_t data);

private:
    std::vector<uint8_t> imem_;
    std::vector<uint8_t> dmem_;
};

// Simple GPIO + External Trigger Pin + Debug UART (0x4000_4000)
class GpioPort {
public:
    void reset();
    bool read_reg(uint32_t offset, uint32_t& out_data) const;
    bool write_reg(uint32_t offset, uint32_t data);

    void set_input_pin(uint16_t mask, bool high);
    void assert_irq_line(uint8_t irq_id, bool active);
    uint32_t irq_lines() const { return irq_lines_; }

    uint16_t gpio_out() const { return gpio_out_; }
    uint16_t gpio_dir() const { return gpio_dir_; }
    const std::string& uart_log() const { return uart_log_; }

private:
    uint16_t gpio_dir_  = 0;
    uint16_t gpio_out_  = 0;
    uint16_t gpio_in_   = 0;
    uint32_t irq_lines_ = 0;
    std::string uart_log_;
};

// Top-level SoC Bus interconnecting CPU <-> Memory <-> Peripherals <-> Motor Plant
class BusSystem : public esc::BusIF {
public:
    explicit BusSystem(const esc::ChipSpec& cpu_spec,
                       const MotorHwSpec& hw_spec = MotorHwSpec());

    void reset();
    void tick_hw(); // Advances PWM, ADC, Timers, Motor Plant, and CSV logger by 1 CPU clock

    MemRamRom&     ram_rom()  { return mem_; }
    GpioPort&      gpio()     { return gpio_; }
    PeriphPwm&     pwm()      { return pwm_; }
    PeriphAdc&     adc()      { return adc_; }
    PeriphCommTmr& comm_tmr() { return comm_tmr_; }
    MotorPlant&    plant()    { return plant_; }
    CsvLogger&     logger()   { return logger_; }

    bool read_imem_burst(uint32_t addr, uint32_t* out_words, int count, int& out_latency) override;
    bool read_data(uint32_t addr, uint8_t width_bytes, uint32_t& out_data, int& out_latency) override;
    bool write_data(uint32_t addr, uint8_t width_bytes, uint32_t data, int& out_latency) override;
    uint32_t sample_irqs() const override;

private:
    esc::ChipSpec cpu_spec_;
    MotorHwSpec   hw_spec_;
    MemRamRom     mem_;
    GpioPort      gpio_;
    PeriphPwm     pwm_;
    PeriphAdc     adc_;
    PeriphCommTmr comm_tmr_;
    MotorPlant    plant_;
    CsvLogger     logger_;

    uint64_t      hw_cycle_ = 0;
    uint64_t      mtime_    = 0;
    uint64_t      mtimecmp_ = 0xFFFFFFFFFFFFFFFFULL;
};

} // namespace hw

#endif // ESC_HW_SIM_BUS_SYSTEM_HPP
