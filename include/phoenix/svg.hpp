#pragma once
#include "phoenix/sim.hpp"
#include <algorithm>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace phoenix {

inline bool write_traj_svg(const std::string& path, const std::vector<Tick>& log,
                           const Score& sc, const std::string& title) {
    if (log.empty()) return false;
    double xmin = 0, xmax = 0, zmax = 1;
    for (const auto& t : log) {
        xmin = std::min(xmin, t.x);
        xmax = std::max(xmax, t.x);
        zmax = std::max(zmax, t.z);
    }
    xmin = std::min(xmin, -6.0);
    xmax = std::max(xmax, 6.0);
    const double W = 720, H = 420, pad = 48;
    auto X = [&](double x) {
        return pad + (x - xmin) / (xmax - xmin + 1e-6) * (W - 2 * pad);
    };
    auto Y = [&](double z) {
        return H - pad - (z / (zmax + 1e-6)) * (H - 2 * pad);
    };
    std::ofstream o(path);
    if (!o) return false;
    o << "<svg xmlns='http://www.w3.org/2000/svg' width='" << W << "' height='" << H
      << "' viewBox='0 0 " << W << " " << H << "'>\n";
    o << "<rect width='100%' height='100%' fill='#0b1f33'/>\n";
    o << "<text x='24' y='28' fill='#00c2d7' font-family='sans-serif' font-size='16'>"
      << title << "</text>\n";
    std::ostringstream cap;
    cap << "x=" << sc.x << " m   vz=" << sc.vz << " m/s   t=" << sc.t << " s";
    o << "<text x='24' y='48' fill='#9bb4c4' font-family='sans-serif' font-size='12'>"
      << cap.str() << "</text>\n";
    // pad
    o << "<rect x='" << X(-2) << "' y='" << Y(0) - 6 << "' width='" << (X(2) - X(-2))
      << "' height='8' fill='#00c2d7'/>\n";
    o << "<polyline fill='none' stroke='#e8a317' stroke-width='2' points='";
    int i = 0;
    for (const auto& t : log) {
        if ((i++ % 5) != 0) continue;
        o << X(t.x) << "," << Y(t.z) << " ";
    }
    o << "'/>\n";
    if (!log.empty()) {
        o << "<circle cx='" << X(log.back().x) << "' cy='" << Y(log.back().z)
          << "' r='5' fill='#ffffff'/>\n";
    }
    o << "</svg>\n";
    return true;
}

}  // namespace phoenix
