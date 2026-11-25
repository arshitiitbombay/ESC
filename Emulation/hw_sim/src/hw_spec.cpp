#include "../include/hw_spec.hpp"
#include <fstream>

namespace hw {

static std::string trim_hw(const std::string& s) {
    size_t a = s.find_first_not_of(" \t\r\n");
    if (a == std::string::npos) return "";
    size_t b = s.find_last_not_of(" \t\r\n");
    return s.substr(a, b - a + 1);
}

bool load_motor_hw_spec(const std::string& path, MotorHwSpec& spec) {
    std::ifstream ifs(path.c_str());
    if (!ifs.is_open()) return false;

    std::string line;
    while (std::getline(ifs, line)) {
        size_t hash = line.find('#');
        if (hash != std::string::npos) line = line.substr(0, hash);
        size_t eq = line.find('=');
        if (eq == std::string::npos) continue;

        std::string key = trim_hw(line.substr(0, eq));
        std::string val = trim_hw(line.substr(eq + 1));
        if (key.empty() || val.empty()) continue;

        if      (key == "cpu_clk_hz")             spec.cpu_clk_hz             = std::stod(val);
        else if (key == "pwm_clk_mult")           spec.pwm_clk_mult           = std::stoi(val);
        else if (key == "plant_substep_cycles")   spec.plant_substep_cycles   = std::stoi(val);
        else if (key == "motor_type")             spec.motor_type             = (std::stoi(val) == 1) ? MotorType::BLDC : MotorType::PMSM;
        else if (key == "shunt_mode")             spec.shunt_mode             = (std::stoi(val) == 1) ? ShuntMode::LOW_SIDE : ShuntMode::INLINE;
        else if (key == "v_bus")                  spec.v_bus                  = std::stod(val);
        else if (key == "r_phase")                spec.r_phase                = std::stod(val);
        else if (key == "l_phase")                spec.l_phase                = std::stod(val);
        else if (key == "ke_bemf")                spec.ke_bemf                = std::stod(val);
        else if (key == "pole_pairs")             spec.pole_pairs             = std::stoi(val);
        else if (key == "j_inertia")              spec.j_inertia              = std::stod(val);
        else if (key == "b_damping")              spec.b_damping              = std::stod(val);
        else if (key == "load_torque")            spec.load_torque            = std::stod(val);
        else if (key == "plant_noise_sigma")      spec.plant_noise_sigma      = std::stod(val);
        else if (key == "ocp_current_limit")      spec.ocp_current_limit      = std::stod(val);
        else if (key == "adc_bits")               spec.adc_bits               = std::stoi(val);
        else if (key == "adc_conv_cycles_per_ch") spec.adc_conv_cycles_per_ch = std::stoi(val);
        else if (key == "adc_i_max")              spec.adc_i_max              = std::stod(val);
        else if (key == "adc_v_max")              spec.adc_v_max              = std::stod(val);
        else if (key == "adc_i_noise_sigma")      spec.adc_i_noise_sigma      = std::stod(val);
        else if (key == "adc_v_noise_sigma")      spec.adc_v_noise_sigma      = std::stod(val);
        else if (key == "csv_log_enabled")        spec.csv_log_enabled        = std::stoi(val);
        else if (key == "csv_log_path")           spec.csv_log_path           = val;
        else if (key == "csv_log_stride")         spec.csv_log_stride         = std::stoi(val);
    }
    return true;
}

} // namespace hw
