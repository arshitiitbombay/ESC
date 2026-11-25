#include "../include/motor_plant.hpp"
#include <algorithm>
#include <cmath>
#include <iomanip>

namespace hw {

static constexpr double kPi    = 3.14159265358979323846;
static constexpr double kTwoPi = 2.0 * kPi;

static double wrap_2pi(double a) {
    double r = std::fmod(a, kTwoPi);
    if (r < 0.0) r += kTwoPi;
    return r;
}

MotorPlant::MotorPlant(const MotorHwSpec& spec) : rng_(1337) {
    reset(spec);
}

void MotorPlant::reset(const MotorHwSpec& spec) {
    spec_ = spec;
    st_   = MotorState{};
    st_.vn = 0.5 * spec_.v_bus;
    st_.va = st_.vn;
    st_.vb = st_.vn;
    st_.vc = st_.vn;
}

void MotorPlant::set_mechanical_state(double theta_m_rad, double omega_m_rad_s) {
    st_.theta_m = theta_m_rad;
    st_.omega_m = omega_m_rad_s;
}

double MotorPlant::theta_e() const {
    return wrap_2pi(static_cast<double>(spec_.pole_pairs) * st_.theta_m);
}

double MotorPlant::bemf_shape(double elec_angle) const {
    double phi = wrap_2pi(elec_angle);
    if (spec_.motor_type == MotorType::PMSM) {
        return -std::sin(phi);
    }

    // 120-deg flat-top trapezoidal waveform aligned with -sin(phi) zero-crossings
    const double p6  = kPi / 6.0;
    const double p56 = 5.0 * kPi / 6.0;
    const double p76 = 7.0 * kPi / 6.0;
    const double p116 = 11.0 * kPi / 6.0;

    if (phi < p6)   return -phi / p6;
    if (phi < p56)  return -1.0;
    if (phi < p76)  return -1.0 + 2.0 * (phi - p56) / (kPi / 3.0);
    if (phi < p116) return 1.0;
    return 1.0 - (phi - p116) / p6;
}

void MotorPlant::step(double dt_sec, const GateSignals& gates) {
    if (dt_sec <= 0.0) return;

    double te_rad = static_cast<double>(spec_.pole_pairs) * st_.theta_m;
    double ga = bemf_shape(te_rad);
    double gb = bemf_shape(te_rad - kTwoPi / 3.0);
    double gc = bemf_shape(te_rad - 2.0 * kTwoPi / 3.0);

    st_.ea = spec_.ke_bemf * st_.omega_m * ga;
    st_.eb = spec_.ke_bemf * st_.omega_m * gb;
    st_.ec = spec_.ke_bemf * st_.omega_m * gc;

    if (spec_.plant_noise_sigma > 0.0) {
        std::normal_distribution<double> nd(0.0, spec_.plant_noise_sigma);
        st_.ea += nd(rng_);
        st_.eb += nd(rng_);
        st_.ec += nd(rng_);
    }

    const double i_eps = 1e-4;
    double cur[3] = { st_.ia, st_.ib, st_.ic };
    double emf[3] = { st_.ea, st_.eb, st_.ec };
    bool   gh[3]  = { gates.ah, gates.bh, gates.ch };
    bool   gl[3]  = { gates.al, gates.bl, gates.cl };
    bool   hiz[3] = { false, false, false };
    bool   conn[3]= { false, false, false };
    double vph[3] = { 0.0, 0.0, 0.0 };

    int n_conn = 0;
    for (int p = 0; p < 3; ++p) {
        if (gh[p] && !gl[p]) {
            vph[p]  = spec_.v_bus;
            conn[p] = true;
            n_conn++;
        } else if (gl[p] && !gh[p]) {
            vph[p]  = 0.0;
            conn[p] = true;
            n_conn++;
        } else {
            hiz[p] = true;
            if (cur[p] > i_eps) {
                vph[p]  = spec_.v_bus; // High-side body diode freewheel
                conn[p] = true;
                n_conn++;
            } else if (cur[p] < -i_eps) {
                vph[p]  = 0.0;         // Low-side body diode freewheel
                conn[p] = true;
                n_conn++;
            }
        }
    }

    if (n_conn >= 2) {
        double sum_ve = 0.0;
        for (int p = 0; p < 3; ++p) {
            if (conn[p]) sum_ve += (vph[p] - emf[p]);
        }
        st_.vn = sum_ve / static_cast<double>(n_conn);

        for (int p = 0; p < 3; ++p) {
            if (conn[p]) {
                double di = (vph[p] - st_.vn - spec_.r_phase * cur[p] - emf[p]) / spec_.l_phase;
                double nxt = cur[p] + di * dt_sec;
                // Stop body-diode current cleanly at 0 when Hi-Z
                if (hiz[p] && ((cur[p] > 0.0 && nxt <= 0.0) || (cur[p] < 0.0 && nxt >= 0.0))) {
                    cur[p] = 0.0;
                } else {
                    cur[p] = nxt;
                }
            } else {
                cur[p] = 0.0;
                vph[p] = st_.vn + emf[p]; // Authentic floating-phase BEMF voltage
            }
        }
    } else {
        // Coasting: all phases open
        st_.vn = 0.5 * spec_.v_bus;
        for (int p = 0; p < 3; ++p) {
            cur[p] = 0.0;
            vph[p] = st_.vn + emf[p];
        }
    }

    st_.ia = cur[0];
    st_.ib = cur[1];
    st_.ic = cur[2];
    st_.va = vph[0];
    st_.vb = vph[1];
    st_.vc = vph[2];

    // Electromagnetic torque Te = Ke * (ga*ia + gb*ib + gc*ic)
    st_.torque_e = spec_.ke_bemf * (ga * st_.ia + gb * st_.ib + gc * st_.ic);

    double d_omega = (st_.torque_e - spec_.load_torque - spec_.b_damping * st_.omega_m) / spec_.j_inertia;
    st_.omega_m += d_omega * dt_sec;
    st_.theta_m  = wrap_2pi(st_.theta_m + st_.omega_m * dt_sec);

    double max_i = std::max(std::abs(st_.ia), std::max(std::abs(st_.ib), std::abs(st_.ic)));
    st_.ocp_trip = (max_i >= spec_.ocp_current_limit);
}

AnalogInputs MotorPlant::to_analog() const {
    AnalogInputs a;
    a.ia       = st_.ia;
    a.ib       = st_.ib;
    a.ic       = st_.ic;
    a.vbus     = spec_.v_bus;
    a.va       = st_.va;
    a.vb       = st_.vb;
    a.vc       = st_.vc;
    a.aux_temp = 35.0;
    return a;
}

// =============================================================================
// CsvLogger
// =============================================================================
CsvLogger::~CsvLogger() {
    close();
}

bool CsvLogger::open(const std::string& path, int stride) {
    close();
    stride_ = (stride < 1) ? 1 : stride;
    ofs_.open(path.c_str());
    if (!ofs_.is_open()) return false;
    ofs_ << "cycle,time_us,rpm,theta_e_rad,ia,ib,ic,va,vb,vc,torque_e,"
            "duty_a,duty_b,duty_c,adc_ia,adc_ib,adc_ic,adc_va,adc_vb,adc_vc\n";
    return true;
}

void CsvLogger::log(uint64_t cycle, double time_us, const MotorPlant& plant,
                    const PeriphPwm& pwm, const PeriphAdc& adc) {
    if (!ofs_.is_open() || (cycle % static_cast<uint64_t>(stride_) != 0)) {
        return;
    }
    const MotorState& s = plant.state();
    ofs_ << cycle << ","
         << std::fixed << std::setprecision(4) << time_us << ","
         << std::setprecision(2) << plant.rpm() << ","
         << std::setprecision(5) << plant.theta_e() << ","
         << std::setprecision(4) << s.ia << "," << s.ib << "," << s.ic << ","
         << std::setprecision(3) << s.va << "," << s.vb << "," << s.vc << ","
         << std::setprecision(5) << s.torque_e << ","
         << pwm.duty_a() << "," << pwm.duty_b() << "," << pwm.duty_c() << ","
         << adc.raw_ch(0) << "," << adc.raw_ch(1) << "," << adc.raw_ch(2) << ","
         << adc.raw_ch(4) << "," << adc.raw_ch(5) << "," << adc.raw_ch(6) << "\n";
}

void CsvLogger::close() {
    if (ofs_.is_open()) ofs_.close();
}

} // namespace hw
