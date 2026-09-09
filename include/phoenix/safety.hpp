#pragma once
#include "phoenix/estimator.hpp"
#include "phoenix/perception.hpp"
#include "phoenix/plant.hpp"
#include <cmath>

namespace phoenix {

enum class Decision { Land, Hover, Abort };

inline const char* decision_name(Decision d) {
    if (d == Decision::Land) return "LAND";
    if (d == Decision::Hover) return "HOVER";
    return "ABORT";
}

class Safety {
public:
    Decision decide(const Estimate& e, const Vision& v, const State& mass) const {
        if (mass.fuel < 1.5 && e.z > 10.0) return Decision::Abort;
        if (v.found && v.hazard && e.z < 40.0) return Decision::Abort;
        if (e.sigma_z > 8.0 || e.sigma_x > 10.0) return Decision::Hover;
        if (e.z < 12.0 && v.found && v.confidence < 0.12) return Decision::Hover;
        return Decision::Land;
    }
};

}  // namespace phoenix
