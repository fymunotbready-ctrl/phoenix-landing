#pragma once
#include "phoenix/plant.hpp"
#include "phoenix/rng.hpp"
#include <cstdint>
#include <vector>
#include <cmath>
#include <algorithm>

namespace phoenix {

struct Camera {
    int w = 64;
    int h = 64;
    double fov_m_at_1m = 1.2;  // meters of ground width if z == 1
};

struct Vision {
    bool found = false;
    double x_m = 0;
    double confidence = 0;
    bool hazard = false;
};

struct Frame {
    int w = 64, h = 64;
    std::vector<std::uint8_t> px;
};

inline Frame render_nadir(const State& s, const Camera& cam, bool hazard_on_pad, Rng* rng) {
    Frame f;
    f.w = cam.w;
    f.h = cam.h;
    f.px.assign(cam.w * cam.h, 48);
    const double z = std::max(s.z, 0.5);
    const double width_m = cam.fov_m_at_1m * z;
    const double m_per_px = width_m / cam.w;
    auto plot = [&](double wx, double wy, int rad, std::uint8_t val) {
        const int cx = static_cast<int>((cam.w / 2.0) + (wx - s.x) / m_per_px);
        const int cy = static_cast<int>((cam.h / 2.0) - wy / m_per_px);
        for (int y = cy - rad; y <= cy + rad; ++y) {
            for (int x = cx - rad; x <= cx + rad; ++x) {
                if (x < 0 || y < 0 || x >= cam.w || y >= cam.h) continue;
                const int dx = x - cx, dy = y - cy;
                if (dx * dx + dy * dy <= rad * rad) f.px[y * cam.w + x] = val;
            }
        }
    };
    // Ground speckles
    if (rng) {
        for (int i = 0; i < 40; ++i) {
            int x = static_cast<int>(rng->uniform(0, cam.w - 1));
            int y = static_cast<int>(rng->uniform(0, cam.h - 1));
            f.px[y * cam.w + x] = static_cast<std::uint8_t>(rng->uniform(36, 70));
        }
    }
    const int pad_r = std::max(3, static_cast<int>(3.0 / m_per_px));
    plot(0.0, 0.0, pad_r, 230);  // pad at world origin
    if (hazard_on_pad) plot(0.0, 0.0, std::max(1, pad_r / 5), 6);
    return f;
}

inline Vision detect_pad(const Frame& f, const State& s, const Camera& cam) {
    Vision v;
    const double z = std::max(s.z, 0.5);
    const double width_m = cam.fov_m_at_1m * z;
    const double m_per_px = width_m / f.w;
    long sx = 0, sy = 0, n = 0, dark = 0;
    for (int y = 0; y < f.h; ++y) {
        for (int x = 0; x < f.w; ++x) {
            const auto p = f.px[y * f.w + x];
            if (p > 180) {
                sx += x;
                sy += y;
                ++n;
            }
            if (p < 12) ++dark;
        }
    }
    if (n < 8) return v;
    const double cx = sx / static_cast<double>(n);
    const double cy = sy / static_cast<double>(n);
    const double wx = (f.w / 2.0 - cx) * m_per_px;  // vehicle x if pad is at world 0
    v.found = true;
    v.x_m = wx;
    const double expected = 3.1416 * std::pow(std::max(2.0 / m_per_px, 2.0), 2);
    v.confidence = std::clamp(n / std::max(expected, 1.0), 0.0, 1.0);
    int dark_on_pad = 0;
    const int rad = std::max(3, static_cast<int>(2.0 / m_per_px));
    const int icx = static_cast<int>(cx);
    const int icy = static_cast<int>(cy);
    for (int y = icy - rad; y <= icy + rad; ++y) {
        for (int x = icx - rad; x <= icx + rad; ++x) {
            if (x < 0 || y < 0 || x >= f.w || y >= f.h) continue;
            if ((x - icx) * (x - icx) + (y - icy) * (y - icy) > rad * rad) continue;
            if (f.px[y * f.w + x] < 12) ++dark_on_pad;
        }
    }
    v.hazard = dark_on_pad >= 3;
    return v;
}

}  // namespace phoenix
