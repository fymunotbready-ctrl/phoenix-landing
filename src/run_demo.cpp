#include "phoenix/sim.hpp"
#include "phoenix/svg.hpp"
#include <iostream>

int main() {
    using namespace phoenix;
    Scenario sc;
    sc.s0 = default_start();
    sc.use_sensors = true;
    sc.use_vision = true;
    sc.use_safety = false;  // show a landing picture; abort is in run_safety
    sc.csv = "artifacts/demo.csv";
    sc.seed = 21;
    sc.t_max = 80;
    std::cout << "PHOENIX demo — sensors + vision landing\n";
    auto r = run_trial(sc);
    write_traj_svg("artifacts/traj.svg", r.log, r.score, "PHOENIX trajectory");
    std::cout << "touchdown x=" << r.score.x << " vz=" << r.score.vz
              << " soft=" << r.score.soft << " pad=" << r.score.on_pad
              << " grounded=" << r.score.grounded << "\n";
    std::cout << "wrote artifacts/demo.csv artifacts/traj.svg\n";
    if (!r.score.grounded) {
        std::cerr << "FAIL no touchdown\n";
        return 1;
    }
    std::cout << "PASS\n";
    return 0;
}
