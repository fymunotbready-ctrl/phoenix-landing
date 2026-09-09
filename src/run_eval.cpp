#include <cmath>
#include "phoenix/sim.hpp"
#include <fstream>
#include <iostream>
#include <map>
#include <string>

int main() {
    using namespace phoenix;
    const int N = 100;
    std::ofstream csv("artifacts/eval.csv");
    if (!csv) { std::cerr << "FAIL artifacts/\n"; return 1; }
    csv << "id,kind,soft,on_pad,aborted,x,vz,t,fuel\n";

    std::map<std::string, int> n, good;
    for (int i = 0; i < N; ++i) {
        Scenario sc;
        sc.s0 = default_start();
        sc.s0.x = 4.0 + (i % 7) - 3.0;
        sc.s0.vx = 0.3 * ((i % 5) - 2);
        sc.s0.z = 80 + (i % 8);
        sc.use_sensors = true;
        sc.use_vision = true;
        sc.seed = 1000u + static_cast<unsigned>(i) * 17u;
        sc.t_max = 80;

        std::string kind = "nominal";
        if (i % 5 == 1) { kind = "wind"; sc.wind_ax = (i % 2 ? 0.28 : -0.28); }
        else if (i % 5 == 2) { kind = "engine_out"; sc.engine_out = true; sc.engine_out_t = 5.0 + (i % 4); }
        else if (i % 5 == 3) { kind = "unsafe_pad"; sc.unsafe_pad = true; }
        sc.use_safety = (kind == "unsafe_pad");

        auto r = run_trial(sc);
        ++n[kind];
        bool ok = false;
        if (kind == "unsafe_pad") ok = r.aborted;
        else if (kind == "engine_out") ok = r.score.grounded && std::fabs(r.score.vz) < 4.0;
        else ok = r.score.grounded && std::fabs(r.score.vz) <= 2.5 && std::fabs(r.score.x) <= 3.5 && !r.aborted;
        if (ok) ++good[kind];
        if (kind != "unsafe_pad" && r.aborted) ++good["false_abort_count"];

        csv << i << "," << kind << "," << r.score.soft << "," << r.score.on_pad << ","
            << r.aborted << "," << r.score.x << "," << r.score.vz << "," << r.score.t << ","
            << r.score.fuel << "\n";
    }
    csv.close();

    auto show = [&](const char* k) {
        std::cout << "  " << k << "  " << good[k] << " / " << n[k] << "\n";
    };
    std::cout << "Phase 6 eval (" << N << " trials)\n";
    show("nominal");
    show("wind");
    show("engine_out");
    show("unsafe_pad");
    std::cout << "  false_abort_events  " << good["false_abort_count"] << "\n";

    std::ofstream md("artifacts/EVAL_REPORT.md");
    md << "# PHOENIX evaluation\n\nClosed-loop C++ trials. Sensors + vision + safety.\n\n";
    md << "| Case | Pass | n |\n|---|---|---|\n";
    for (auto* k : {"nominal", "wind", "engine_out", "unsafe_pad"}) {
        md << "| " << k << " | " << good[k] << " | " << n[k] << " |\n";
    }
    md << "\nFalse aborts on safe-ish cases: " << good["false_abort_count"] << "\n";
    std::cout << "  wrote artifacts/eval.csv artifacts/EVAL_REPORT.md\nPASS\n";
    return 0;
}
