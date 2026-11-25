#ifndef ESC_HW_SIM_SPEC_HPP
#define ESC_HW_SIM_SPEC_HPP

#include <cstdint>
#include <string>

namespace hw {

enum class MotorType : int {
    PMSM = 0,
    BLDC = 1
};

enum class ShuntMode : int {
    INLINE   = 0,
    LOW_SIDE = 1
};

struct MotorHwSpec {
    double      cpu_clk_hz             = 50000000.0;
    int         pwm_clk_mult           = 4;
    int         plant_substep_cycles   = 1;

    MotorType   motor_type             = MotorType::PMSM;
    ShuntMode   shunt_mode             = ShuntMode::INLINE;

    double      v_bus                  = 24.0;
    double      r_phase                = 0.08;
    double      l_phase                = 0.000035;
    double      ke_bemf                = 0.0042;
    int         pole_pairs             = 7;
    double      j_inertia              = 0.000025;
    double      b_damping              = 0.000005;
    double      load_torque            = 0.0;
    double      plant_noise_sigma      = 0.0;
    double      ocp_current_limit      = 60.0;

    int         adc_bits               = 12;
    int         adc_conv_cycles_per_ch = 4;
    double      adc_i_max              = 60.0;
    double      adc_v_max              = 30.0;
    double      adc_i_noise_sigma      = 0.15;
    double      adc_v_noise_sigma      = 0.05;

    int         csv_log_enabled        = 1;
    std::string csv_log_path           = "sim_trace.csv";
    int         csv_log_stride         = 10;
};

bool load_motor_hw_spec(const std::string& path, MotorHwSpec& spec);

} // namespace hw

#endif // ESC_HW_SIM_SPEC_HPP
