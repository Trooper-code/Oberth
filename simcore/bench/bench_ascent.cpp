#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include "simcore_c_api.h"

namespace {
std::string read_file(const std::string& path) {
    std::ifstream ifs(path);
    if (!ifs.good()) {
        std::fprintf(stderr, "Failed to open asset: %s\n", path.c_str());
        std::exit(2);
    }
    std::ostringstream oss;
    oss << ifs.rdbuf();
    return oss.str();
}
} // namespace

int main() {
    const std::string assets_dir = OBERTH_ASSETS_DIR;
    const std::string kestrel = read_file(assets_dir + "/schematics/lv01_kestrel.json");
    const std::string lua_gnc = read_file(assets_dir + "/scripts/kestrel_ascent_gnc.lua");

    sim_spawn_t sp{};
    sp.anchor_body_id = 1;
    sp.use_cartesian = 0;
    sp.launch_lat_rad = 0.0;
    sp.launch_lon_rad = 0.0;
    sp.launch_alt_m = 0.0;
    sp.launch_azimuth_rad = 1.5707963267948966;

    // Warmup run
    {
        sim_ctx_t* ctx = sim_create("{\"preset\":\"earth_moon_sun\"}", 1337ULL);
        uint64_t vid = 0;
        if (sim_spawn_vessel(ctx, kestrel.c_str(), lua_gnc.c_str(), &sp, &vid) != SIM_OK) {
            std::fprintf(stderr, "Warmup spawn failed: %s\n", sim_last_error(ctx));
            return 1;
        }
        sim_step_result_t res{};
        sim_advance(ctx, 600.0, nullptr, &res);
        sim_destroy(ctx);
    }

    // Measure 5 timed runs of 600 s powered ascent at 50 Hz
    constexpr int kRuns = 5;
    double best_ms = 1e9;
    double sum_ms = 0.0;
    sim_telem_frame_t final_st{};
    uint32_t last_substeps = 0;

    for (int r = 0; r < kRuns; ++r) {
        sim_ctx_t* ctx = sim_create("{\"preset\":\"earth_moon_sun\"}", 1337ULL);
        uint64_t vid = 0;
        sim_spawn_vessel(ctx, kestrel.c_str(), lua_gnc.c_str(), &sp, &vid);

        auto t0 = std::chrono::steady_clock::now();
        sim_step_result_t res{};
        sim_advance(ctx, 600.0, nullptr, &res);
        auto t1 = std::chrono::steady_clock::now();

        double ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
        sum_ms += ms;
        if (ms < best_ms) best_ms = ms;
        last_substeps = res.substeps_executed;
        sim_get_vessel_state(ctx, vid, &final_st);
        sim_destroy(ctx);
    }

    double avg_ms = sum_ms / static_cast<double>(kRuns);
    double rt_mult_avg = 600000.0 / avg_ms;
    double rt_mult_best = 600000.0 / best_ms;

    std::printf("=== Oberth M1a Single-Core Ascent Throughput Benchmark ===\n");
    std::printf("Simulated flight: 600.0 s at 50 Hz (30,000 ticks, %u RK4 substeps)\n", last_substeps);
    std::printf("Wall time (avg of %d): %.2f ms (%.0fx real-time)\n", kRuns, avg_ms, rt_mult_avg);
    std::printf("Wall time (best):      %.2f ms (%.0fx real-time)\n", best_ms, rt_mult_best);
    std::printf("Final orbit: alt=%.2f km, apo=%.2f km, peri=%.2f km, e=%.5f, prop_rem=%.1f kg, fails=%u\n",
                final_st.altitude_m / 1000.0,
                final_st.apoapsis_alt_m / 1000.0,
                final_st.periapsis_alt_m / 1000.0,
                final_st.eccentricity,
                final_st.propellant_remaining_kg,
                final_st.failure_flags);

    if (avg_ms >= 60.0) {
        std::fprintf(stderr, "THROUGHPUT GATE FAILED: %.2f ms >= 60.0 ms (< 10,000x real-time)\n", avg_ms);
        return 1;
    }
    return 0;
}
