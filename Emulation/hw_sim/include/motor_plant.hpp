#ifndef ESC_HW_SIM_MOTOR_PLANT_HPP
#define ESC_HW_SIM_MOTOR_PLANT_HPP

#include "hw_spec.hpp"
#include "periph_adc.hpp"
#include "periph_pwm.hpp"
#include <cstdint>
#include <fstream>
#include <random>

namespace hw {

struct MotorState {
    double ia       = 0.0;
    double ib       = 0.0;
    double ic       = 0.0;
    double va       = 0.0;
    double vb       = 0.0;
    double vc       = 0.0;
    double vn       = 0.0;
    double ea       = 0.0;
    double eb       = 0.0;
    double ec       = 0.0;
    double theta_m  = 0.0; // Mechanical angle [rad]
    double omega_m  = 0.0; // Mechanical speed [rad/s]
    double torque_e = 0.0; // Electromagnetic torque [N*m]
    bool   ocp_trip = false;
};

// Behavioural 3-Phase Inverter + Unified abc Motor Model (PMSM & BLDC)
class MotorPlant {
public:
    explicit MotorPlant(const MotorHwSpec& spec);

    void reset(const MotorHwSpec& spec);
    void set_mechanical_state(double theta_m_rad, double omega_m_rad_s);
    void step(double dt_sec, const GateSignals& gates);

    AnalogInputs to_analog() const;
    const MotorState& state() const { return st_; }
    double rpm() const { return st_.omega_m * 60.0 / (2.0 * 3.14159265358979323846); }
    double theta_e() const;

private:
    double bemf_shape(double elec_angle) const;

    MotorHwSpec spec_;
    MotorState  st_;
    std::mt19937 rng_;
};

// Per-cycle / strided CSV waveform logger
class CsvLogger {
public:
    CsvLogger() = default;
    ~CsvLogger();

    bool open(const std::string& path, int stride);
    void log(uint64_t cycle, double time_us, const MotorPlant& plant,
             const PeriphPwm& pwm, const PeriphAdc& adc);
    void close();

private:
    std::ofstream ofs_;
    int stride_ = 1;
};

} // namespace hw

#endif // ESC_HW_SIM_MOTOR_PLANT_HPP
