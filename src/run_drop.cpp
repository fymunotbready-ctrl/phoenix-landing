#include "phoenix/plant.hpp"
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
int main() {
    using namespace phoenix;
    Config cfg; Plant p(cfg);
    State s0; s0.z = 100; s0.fuel = 50; p.reset(s0);
    const double tan = Plant::analytic_drop_time(100, cfg.g);
    std::ofstream csv("artifacts/drop.csv");
    csv << "t,z,vz\n";
    Command c;
    while (!p.state().grounded && p.state().t < 30) {
        csv << p.state().t << "," << p.state().z << "," << p.state().vz << "\n";
        p.step(c);
    }
    const auto& s = p.state();
    const double verr = std::fabs(s.vz + std::sqrt(2 * cfg.g * 100));
    std::cout << std::fixed << std::setprecision(6);
    std::cout << "Phase 0 drop  t=" << s.t << " analytic=" << tan
              << " |dt|=" << std::fabs(s.t - tan) << " |dvz|=" << verr << "\n";
    if (!s.grounded || std::fabs(s.t - tan) > 0.03 || verr > 0.3) {
        std::cerr << "FAIL\n"; return 1;
    }
    std::cout << "PASS\n"; return 0;
}
