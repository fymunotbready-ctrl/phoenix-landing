#pragma once
#include "phoenix/plant.hpp"
#include "phoenix/sensors.hpp"
#include <algorithm>
#include <cmath>

namespace phoenix {

struct Estimate {
    double x = 0, z = 0, vx = 0, vz = 0;
    double sigma_z = 5.0;
    double sigma_x = 5.0;
};

class Estimator {
public:
    void reset(const State& s) {
        e_.x = s.x;
        e_.z = s.z;
        e_.vx = s.vx;
        e_.vz = s.vz;
        e_.sigma_z = 1.0;
        e_.sigma_x = 2.0;
    }

    void predict(const Measurement& z, double dt) {
        e_.vx += z.ax * dt;
        e_.vz += z.az * dt;
        e_.x += e_.vx * dt;
        e_.z += e_.vz * dt;
        e_.sigma_z += 0.15 * dt;
        e_.sigma_x += 0.25 * dt;
        if (e_.z < 0) e_.z = 0;
    }

    void fuse_baro(double baro_z) {
        const double k = 0.25;
        e_.z = (1 - k) * e_.z + k * baro_z;
        e_.sigma_z = std::max(0.3, e_.sigma_z * 0.7);
    }

    void fuse_gnss(double x) {
        const double k = 0.20;
        e_.x = (1 - k) * e_.x + k * x;
        e_.vx *= 0.98;
        e_.sigma_x = std::max(0.6, e_.sigma_x * 0.85);
    }

    void fuse_vision(double x_m, double conf) {
        if (conf < 0.35) return;
        const double k = 0.45 * std::clamp(conf, 0.0, 1.0);
        e_.x = (1 - k) * e_.x + k * x_m;
        e_.sigma_x = std::max(0.35, e_.sigma_x * (1.0 - 0.5 * conf));
    }

    const Estimate& get() const { return e_; }

    State as_state(const State& truth_mass) const {
        State s = truth_mass;
        s.x = e_.x;
        s.z = e_.z;
        s.vx = e_.vx;
        s.vz = e_.vz;
        return s;
    }

private:
    Estimate e_;
};

}  // namespace phoenix
