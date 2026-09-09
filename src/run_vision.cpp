#include "phoenix/perception.hpp"
#include "phoenix/sim.hpp"
#include <cmath>
#include <iostream>
int main() {
    using namespace phoenix;
    Rng rng(3);
    State s; s.z = 40; s.x = 5;
    Camera cam;
    Frame fr = render_nadir(s, cam, false, &rng);
    Vision v = detect_pad(fr, s, cam);
    std::cout << "Phase 4 vision unit  found=" << v.found << " x_m=" << v.x_m
              << " conf=" << v.confidence << " hazard=" << v.hazard << "\n";
    if (!v.found || std::fabs(v.x_m - 5.0) > 2.5) { std::cerr << "FAIL detect\n"; return 1; }
    if (v.hazard) { std::cerr << "FAIL false hazard\n"; return 1; }

    Frame hz = render_nadir(s, cam, true, &rng);
    Vision vh = detect_pad(hz, s, cam);
    std::cout << "  hazard frame  hazard=" << vh.hazard << " conf=" << vh.confidence << "\n";
    if (!vh.hazard) { std::cerr << "FAIL missed hazard\n"; return 1; }

    Scenario sc;
    sc.s0 = default_start();
    sc.use_sensors = true;
    sc.use_vision = true;
    sc.use_safety = false;
    sc.csv = "artifacts/vision.csv";
    sc.seed = 21;
    auto r = run_trial(sc);
    std::cout << "Phase 4 closed loop  x=" << r.score.x << " soft=" << r.score.soft
              << " pad=" << r.score.on_pad << " grounded=" << r.score.grounded << "\n";
    if (!r.score.grounded) { std::cerr << "FAIL land\n"; return 1; }
    std::cout << "PASS\n"; return 0;
}
