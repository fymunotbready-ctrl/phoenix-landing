#pragma once
#include "phoenix/control.hpp"
#include "phoenix/estimator.hpp"
#include "phoenix/perception.hpp"
#include "phoenix/plant.hpp"
#include "phoenix/rng.hpp"
#include "phoenix/safety.hpp"
#include "phoenix/sensors.hpp"
#include <fstream>
#include <string>
#include <vector>

namespace phoenix {

struct Scenario {
    State s0;
    double wind_ax = 0;
    bool engine_out = false;
    double engine_out_t = 8.0;
    bool unsafe_pad = false;
    bool use_sensors = true;
    bool use_vision = true;
    bool use_safety = true;
    std::uint32_t seed = 1;
    double t_max = 90.0;
    std::string csv;
};

struct Tick {
    double t = 0, x = 0, z = 0, xhat = 0, zhat = 0;
    double thrust = 0, theta = 0, conf = 0;
    int decision = 0;
};

struct TrialResult {
    Score score;
    Decision last = Decision::Land;
    bool aborted = false;
    bool hazard_correct = false;
    std::vector<Tick> log;
};

inline TrialResult run_trial(const Scenario& sc) {
    TrialResult out;
    Config cfg;
    Plant plant(cfg);
    plant.reset(sc.s0);
    Sensors sensors;
    sensors.reset();
    Estimator est;
    est.reset(sc.s0);
    LandingController land;
    HoverController hover;
    hover.reset();
    Safety safety;
    Camera cam;
    Rng rng(sc.seed);

    std::ofstream csv;
    if (!sc.csv.empty()) {
        csv.open(sc.csv);
        csv << "t,x,z,xhat,zhat,thrust,theta,conf,decision,fuel\n";
    }

    int steps = 0;
    while (!plant.state().grounded && plant.state().t < sc.t_max && steps < 200000) {
        const State truth = plant.state();
        Disturbance d;
        d.wind_ax = sc.wind_ax;
        if (sc.engine_out && truth.t >= sc.engine_out_t) d.thrust_scale = 0.55;

        Vision vis;
        if (sc.use_vision) {
            Frame fr = render_nadir(truth, cam, sc.unsafe_pad, &rng);
            vis = detect_pad(fr, truth, cam);
        }

        Command u;
        State ctl = truth;
        if (sc.use_sensors) {
            // dummy command from last step: use gravity hover as accel source proxy
            Command probe = land.step(est.as_state(truth), cfg);
            Measurement z = sensors.sample(truth, probe, cfg, d, rng);
            est.predict(z, cfg.dt);
            if (z.baro_fresh) est.fuse_baro(z.baro_z);
            if (z.gnss_fresh) est.fuse_gnss(z.gnss_x);
            if (vis.found) est.fuse_vision(vis.x_m, vis.confidence);
            ctl = est.as_state(truth);
        }
        if (vis.found && vis.confidence > 0.35) ctl.x = vis.x_m;

        Decision dec = Decision::Land;
        if (sc.use_safety) dec = safety.decide(est.get(), vis, truth);
        out.last = dec;

        if (dec == Decision::Abort) {
            // Abort: climb / divert, then we still allow ground hit to end
            u = hover.step(ctl, cfg, ctl.z + 15.0, ctl.x + 12.0);
            out.aborted = true;
        } else if (dec == Decision::Hover) {
            u = hover.step(ctl, cfg, std::max(ctl.z, 12.0), 0.0);
        } else {
            u = land.step(ctl, cfg);
        }

        plant.step(u, d);

        Tick tk;
        tk.t = truth.t;
        tk.x = truth.x;
        tk.z = truth.z;
        tk.xhat = est.get().x;
        tk.zhat = est.get().z;
        tk.thrust = u.thrust;
        tk.theta = u.theta;
        tk.conf = vis.confidence;
        tk.decision = static_cast<int>(dec);
        out.log.push_back(tk);
        if (csv) {
            csv << truth.t << "," << truth.x << "," << truth.z << "," << est.get().x << ","
                << est.get().z << "," << u.thrust << "," << u.theta << "," << vis.confidence
                << "," << static_cast<int>(dec) << "," << truth.fuel << "\n";
        }
        ++steps;
        if (out.aborted && truth.t > sc.engine_out_t + 6.0 && truth.z > 25.0) break;
    }
    out.score = score_touchdown(plant.state());
    if (sc.unsafe_pad) out.hazard_correct = out.aborted || !out.score.soft;
    return out;
}

inline State default_start() {
    State s;
    s.z = 100;
    s.x = 8;
    s.vx = 1.5;
    s.fuel = 90;
    s.mass = 290;
    return s;
}

}  // namespace phoenix
