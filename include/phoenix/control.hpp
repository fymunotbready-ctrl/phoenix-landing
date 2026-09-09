#pragma once
#include "phoenix/plant.hpp"
#include <algorithm>
#include <cmath>

namespace phoenix {

struct PidGains {
    double kp = 0, ki = 0, kd = 0, i_limit = 40;
};

class Pid {
public:
    explicit Pid(PidGains g = {}) : g_(g) {}
    void reset() { i_ = 0; prev_ = 0; has_ = false; }
    double step(double e, double dt) {
        i_ = std::clamp(i_ + e * dt, -g_.i_limit, g_.i_limit);
        double d = 0;
        if (has_ && dt > 0) d = (e - prev_) / dt;
        prev_ = e;
        has_ = true;
        return g_.kp * e + g_.ki * i_ + g_.kd * d;
    }

private:
    PidGains g_;
    double i_ = 0, prev_ = 0;
    bool has_ = false;
};

class HoverController {
public:
    HoverController() : alt_({70, 6, 45, 25}), lat_({10, 0, 16, 8}) {}
    void reset() { alt_.reset(); lat_.reset(); }
    Command step(const State& s, const Config& cfg, double z_tgt = 20, double x_tgt = 0) {
        const double az = alt_.step(z_tgt - s.z, cfg.dt);
        const double ax = lat_.step(x_tgt - s.x, cfg.dt);
        double th = std::atan2(ax, cfg.g + az);
        th = std::clamp(th, -0.35, 0.35);
        Command u;
        u.theta = th;
        u.thrust = std::clamp(s.mass * (cfg.g + az) / std::max(std::cos(th), 0.5), 0.0, cfg.thrust_max);
        return u;
    }

private:
    Pid alt_, lat_;
};

class LandingController {
public:
    Command step(const State& s, const Config& cfg) {
        double vz_des = -0.5;
        if (s.z > 25.0) vz_des = -8.0;
        else if (s.z > 10.0) vz_des = -3.5;
        else if (s.z > 3.0) vz_des = -1.4;
        const double az = 20.0 * (vz_des - s.vz);
        const double ax = 8.0 * (0.0 - s.x) + 12.0 * (0.0 - s.vx);
        double th = std::atan2(ax, cfg.g + az);
        th = std::clamp(th, -0.42, 0.42);
        Command u;
        u.theta = th;
        u.thrust = std::clamp(s.mass * (cfg.g + az) / std::max(std::cos(th), 0.5), 0.0, cfg.thrust_max);
        return u;
    }
};

struct Score {
    bool grounded = false, soft = false, on_pad = false;
    double t = 0, x = 0, vz = 0, vx = 0, fuel = 0;
};

inline Score score_touchdown(const State& s) {
    Score sc;
    sc.grounded = s.grounded;
    sc.t = s.t;
    sc.x = s.x;
    sc.vz = s.vz;
    sc.vx = s.vx;
    sc.fuel = s.fuel;
    sc.on_pad = std::fabs(s.x) <= 2.0;
    sc.soft = s.grounded && std::fabs(s.vz) <= 2.0 && std::fabs(s.vx) <= 1.0;
    return sc;
}

}  // namespace phoenix
