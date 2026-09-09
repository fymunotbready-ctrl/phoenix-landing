#include "phoenix/sim.hpp"
#include <cmath>
#include <iostream>
int main() {
    using namespace phoenix;
    Scenario sc;
    sc.s0 = default_start();
    sc.use_sensors = true;
    sc.use_vision = false;
    sc.use_safety = false;
    sc.csv = "artifacts/nav.csv";
    sc.seed = 11;
    auto r = run_trial(sc);
    std::cout << "Phase 3 noisy nav  x=" << r.score.x << " vz=" << r.score.vz
              << " soft=" << r.score.soft << " pad=" << r.score.on_pad << "\n";
    if (!r.score.grounded || std::fabs(r.score.x) > 4.0 || std::fabs(r.score.vz) > 3.5) {
        std::cerr << "FAIL (too wild under noise)\n"; return 1;
    }
    std::cout << "PASS\n"; return 0;
}
