#include "phoenix/control.hpp"
#include "phoenix/plant.hpp"
#include <cmath>
#include <fstream>
#include <iostream>
int main() {
    using namespace phoenix;
    Config cfg; Plant p(cfg); HoverController ctl;
    State s0; s0.z = 2; s0.x = 3; s0.fuel = 60; p.reset(s0); ctl.reset();
    std::ofstream csv("artifacts/hover.csv");
    csv << "t,x,z,thrust\n";
    while (p.state().t < 20 && !p.state().grounded) {
        Command u = ctl.step(p.state(), cfg);
        csv << p.state().t << "," << p.state().x << "," << p.state().z << "," << u.thrust << "\n";
        p.step(u);
    }
    const auto& s = p.state();
    std::cout << "Phase 1 hover  z=" << s.z << " x=" << s.x << "\n";
    if (s.grounded || std::fabs(s.z - 20) > 0.6 || std::fabs(s.x) > 1.0) {
        std::cerr << "FAIL\n"; return 1;
    }
    std::cout << "PASS\n"; return 0;
}
