#pragma once
#include <cstdint>
#include <cmath>
#include <random>

namespace phoenix {

class Rng {
public:
    explicit Rng(std::uint32_t seed = 1) : gen_(seed) {}
    double uniform(double a = 0, double b = 1) {
        std::uniform_real_distribution<double> d(a, b);
        return d(gen_);
    }
    double gauss(double mu = 0, double sd = 1) {
        std::normal_distribution<double> d(mu, sd);
        return d(gen_);
    }
    std::uint32_t u32() { return gen_(); }

private:
    std::mt19937 gen_;
};

}  // namespace phoenix
