#include "phoenix/sim.hpp"
#include <iostream>
int main() {
    using namespace phoenix;
    Scenario sc;
    sc.s0 = default_start();
    sc.use_sensors = false;
    sc.use_vision = false;
    sc.use_safety = false;
    sc.csv = "artifacts/landing.csv";
    sc.seed = 7;
    auto r = run_trial(sc);
    std::cout << "Phase 2 landing  x=" << r.score.x << " vz=" << r.score.vz
              << " soft=" << r.score.soft << " pad=" << r.score.on_pad << "\n";
    if (!r.score.grounded || !r.score.soft || !r.score.on_pad) {
        std::cerr << "FAIL\n"; return 1;
    }
    std::cout << "PASS\n"; return 0;
}
