#pragma once
#include "phoenix/plant.hpp"
#include "phoenix/rng.hpp"

namespace phoenix {

struct SensorConfig {
    double accel_sd = 0.12;
    double accel_bias = 0.02;
    double baro_sd = 0.35;
    double baro_period = 0.05;
    double gnss_sd = 1.2;
    double gnss_period = 0.20;
};

struct Measurement {
    double ax = 0, az = 0;
    double baro_z = 0;
    bool baro_fresh = false;
    double gnss_x = 0;
    bool gnss_fresh = false;
};

class Sensors {
public:
    explicit Sensors(SensorConfig c = {}) : c_(c) {}

    void reset() { t_last_baro_ = -1e9; t_last_gnss_ = -1e9; }

    Measurement sample(const State& s, const Command& u, const Config& cfg,
                       const Disturbance& d, Rng& rng) {
        Measurement z;
        double T = std::clamp(u.thrust, 0.0, cfg.thrust_max) * d.thrust_scale;
        if (s.fuel <= 0) T = 0;
        const double m = std::max(s.mass, 1e-6);
        const double ax_true = (T * std::sin(u.theta)) / m + d.wind_ax;
        const double az_true = (T * std::cos(u.theta)) / m - cfg.g;
        z.ax = ax_true + c_.accel_bias + rng.gauss(0, c_.accel_sd);
        z.az = az_true + rng.gauss(0, c_.accel_sd);
        if (s.t - t_last_baro_ >= c_.baro_period || t_last_baro_ < 0) {
            z.baro_z = s.z + rng.gauss(0, c_.baro_sd);
            z.baro_fresh = true;
            t_last_baro_ = s.t;
        }
        if (s.t - t_last_gnss_ >= c_.gnss_period || t_last_gnss_ < 0) {
            z.gnss_x = s.x + rng.gauss(0, c_.gnss_sd);
            z.gnss_fresh = true;
            t_last_gnss_ = s.t;
        }
        return z;
    }

private:
    SensorConfig c_;
    double t_last_baro_ = -1e9;
    double t_last_gnss_ = -1e9;
};

}  // namespace phoenix
