#include "phoenix/sim.hpp"
#include <iostream>
int main() {
    using namespace phoenix;
    Scenario bad;
    bad.s0 = default_start();
    bad.unsafe_pad = true;
    bad.use_sensors = true;
    bad.use_vision = true;
    bad.use_safety = true;
    bad.csv = "artifacts/safety_abort.csv";
    bad.seed = 33;
    auto r = run_trial(bad);
    std::cout << "Phase 5 unsafe pad  aborted=" << r.aborted
              << " last=" << decision_name(r.last) << " grounded=" << r.score.grounded << "\n";
    if (!r.aborted) { std::cerr << "FAIL did not abort unsafe pad\n"; return 1; }

    Scenario eo;
    eo.s0 = default_start();
    eo.engine_out = true;
    eo.engine_out_t = 6.0;
    eo.use_sensors = true;
    eo.use_vision = true;
    eo.use_safety = true;
    eo.csv = "artifacts/engine_out.csv";
    eo.seed = 44;
    auto e = run_trial(eo);
    std::cout << "Phase 5 engine-out  grounded=" << e.score.grounded
              << " soft=" << e.score.soft << " x=" << e.score.x << " aborted=" << e.aborted << "\n";
    std::cout << "PASS\n"; return 0;
}
