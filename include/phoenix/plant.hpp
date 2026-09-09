#pragma once
#include <algorithm>
#include <cmath>

namespace phoenix {

struct Config {
    double g = 9.80665;
    double mass_dry = 200.0;
    double isp = 300.0;
    double g0 = 9.80665;
    double dt = 0.01;
    double ground_z = 0.0;
    double thrust_max = 8000.0;
};

struct State {
    double x = 0, z = 0, vx = 0, vz = 0;
    double mass = 280, fuel = 80, t = 0;
    bool grounded = false;
};

struct Command {
    double thrust = 0;
    double theta = 0;
};

struct Disturbance {
    double wind_ax = 0;      // m/s^2 extra lateral
    double thrust_scale = 1; // 1 = healthy, 0.5 = engine-out
};

class Plant {
public:
    explicit Plant(Config cfg = {}) : cfg_(cfg) { reset(State{}); }

    void reset(State s) {
        s_ = s;
        s_.fuel = std::max(0.0, s_.fuel);
        s_.mass = cfg_.mass_dry + s_.fuel;
        s_.grounded = s_.z <= cfg_.ground_z;
    }

    void step(Command u, Disturbance d = {}) {
        if (s_.grounded) return;
        double T = std::clamp(u.thrust, 0.0, cfg_.thrust_max) * std::clamp(d.thrust_scale, 0.0, 1.0);
        if (s_.fuel <= 0) T = 0;
        const double m = std::max(s_.mass, 1e-6);
        const double ax = (T * std::sin(u.theta)) / m + d.wind_ax;
        const double az = (T * std::cos(u.theta)) / m - cfg_.g;
        s_.vx += ax * cfg_.dt;
        s_.vz += az * cfg_.dt;
        s_.x += s_.vx * cfg_.dt;
        s_.z += s_.vz * cfg_.dt;
        s_.t += cfg_.dt;
        if (T > 0) {
            const double burn = std::min(s_.fuel, (T / (cfg_.isp * cfg_.g0)) * cfg_.dt);
            s_.fuel -= burn;
            s_.mass = cfg_.mass_dry + s_.fuel;
        }
        if (s_.z <= cfg_.ground_z) {
            s_.z = cfg_.ground_z;
            s_.grounded = true;
        }
    }

    const State& state() const { return s_; }
    const Config& config() const { return cfg_; }

    static double analytic_drop_time(double h, double g) {
        return (h <= 0 || g <= 0) ? 0.0 : std::sqrt(2.0 * h / g);
    }

private:
    Config cfg_;
    State s_;
};

}  // namespace phoenix
