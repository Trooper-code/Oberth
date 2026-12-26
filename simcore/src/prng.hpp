#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include "constants.hpp"

namespace oberth {

// Deterministic xoshiro256** PRNG seeded via SplitMix64 (docs/PHYSICS_SPEC.md § 6)
class Xoshiro256SS {
public:
    explicit Xoshiro256SS(uint64_t seed = 0x9E3779B97F4A7C15ULL) {
        reseed(seed);
    }

    static Xoshiro256SS from_stream(uint64_t campaign_seed, uint64_t mission_id, uint64_t sensor_id) {
        uint64_t s = splitmix64_next(campaign_seed ^ (mission_id * 0xBF58476D1CE4E5B9ULL));
        s = splitmix64_next(s ^ (sensor_id * 0x94D049BB133111EBULL));
        return Xoshiro256SS(s);
    }

    void reseed(uint64_t seed) {
        uint64_t z = seed;
        for (int i = 0; i < 4; ++i) {
            z += 0x9E3779B97F4A7C15ULL;
            s_[i] = splitmix64_next(z);
        }
        has_spare_ = false;
        spare_ = 0.0;
    }

    uint64_t next_u64() {
        const uint64_t result = rotl(s_[1] * 5ULL, 7) * 9ULL;
        const uint64_t t = s_[1] << 17;

        s_[2] ^= s_[0];
        s_[3] ^= s_[1];
        s_[1] ^= s_[2];
        s_[0] ^= s_[3];

        s_[2] ^= t;
        s_[3] = rotl(s_[3], 45);
        return result;
    }

    // Uniform in [0.0, 1.0)
    double next_uniform() {
        return static_cast<double>(next_u64() >> 11) * (1.0 / 9007199254740992.0);
    }

    // Standard normal N(0, 1) via deterministic Marsaglia polar method (zero sin/cos)
    double next_normal() {
        if (has_spare_) {
            has_spare_ = false;
            return spare_;
        }
        double u, v, s;
        do {
            u = 2.0 * next_uniform() - 1.0;
            v = 2.0 * next_uniform() - 1.0;
            s = u * u + v * v;
        } while (s >= 1.0 || s <= 1e-300);
        const double mul = std::sqrt(-2.0 * std::log(s) / s);
        spare_ = v * mul;
        has_spare_ = true;
        return u * mul;
    }

    const std::array<uint64_t, 4>& state() const { return s_; }
    void set_state(const std::array<uint64_t, 4>& st, bool has_spare = false, double spare = 0.0) {
        s_ = st;
        has_spare_ = has_spare;
        spare_ = spare;
    }
    bool has_spare() const { return has_spare_; }
    double spare() const { return spare_; }

private:
    static uint64_t rotl(const uint64_t x, int k) {
        return (x << k) | (x >> (64 - k));
    }

    static uint64_t splitmix64_next(uint64_t z) {
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
        return z ^ (z >> 31);
    }

    std::array<uint64_t, 4> s_{};
    bool has_spare_ = false;
    double spare_ = 0.0;
};

} // namespace oberth
