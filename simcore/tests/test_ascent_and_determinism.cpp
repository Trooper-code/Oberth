#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include "simcore_c_api.h"

namespace {

std::string read_asset(const std::string& rel_path) {
    std::string full = std::string(OBERTH_ASSETS_DIR) + "/" + rel_path;
    std::ifstream ifs(full);
    REQUIRE(ifs.good());
    std::ostringstream oss;
    oss << ifs.rdbuf();
    return oss.str();
}

// Self-contained FIPS 180-4 SHA-256 for bit-exact determinism verification
struct Sha256 {
    uint32_t state[8] = {
        0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
        0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u
    };
    uint64_t bitlen = 0;
    uint8_t buf[64]{};
    size_t buflen = 0;

    static inline uint32_t rotr(uint32_t x, uint32_t n) { return (x >> n) | (x << (32 - n)); }

    void transform(const uint8_t block[64]) {
        static constexpr uint32_t k[64] = {
            0x428a2f98u,0x71374491u,0xb5c0fbcfu,0xe9b5dba5u,0x3956c25bu,0x59f111f1u,0x923f82a4u,0xab1c5ed5u,
            0xd807aa98u,0x12835b01u,0x243185beu,0x550c7dc3u,0x72be5d74u,0x80deb1feu,0x9bdc06a7u,0xc19bf174u,
            0xe49b69c1u,0xefbe4786u,0x0fc19dc6u,0x240ca1ccu,0x2de92c6fu,0x4a7484aau,0x5cb0a9dcu,0x76f988dau,
            0x983e5152u,0xa831c66du,0xb00327c8u,0xbf597fc7u,0xc6e00bf3u,0xd5a79147u,0x06ca6351u,0x14292967u,
            0x27b70a85u,0x2e1b2138u,0x4d2c6dfcu,0x53380d13u,0x650a7354u,0x766a0abbu,0x81c2c92eu,0x92722c85u,
            0xa2bfe8a1u,0xa81a664bu,0xc24b8b70u,0xc76c51a3u,0xd192e819u,0xd6990624u,0xf40e3585u,0x106aa070u,
            0x19a4c116u,0x1e376c08u,0x2748774cu,0x34b0bcb5u,0x391c0cb3u,0x4ed8aa4au,0x5b9cca4fu,0x682e6ff3u,
            0x748f82eeu,0x78a5636fu,0x84c87814u,0x8cc70208u,0x90befffau,0xa4506cebu,0xbef9a3f7u,0xc67178f2u
        };
        uint32_t w[64];
        for (int i = 0; i < 16; ++i) {
            w[i] = (uint32_t(block[i*4]) << 24) | (uint32_t(block[i*4+1]) << 16)
                 | (uint32_t(block[i*4+2]) << 8) | uint32_t(block[i*4+3]);
        }
        for (int i = 16; i < 64; ++i) {
            uint32_t s0 = rotr(w[i-15], 7) ^ rotr(w[i-15], 18) ^ (w[i-15] >> 3);
            uint32_t s1 = rotr(w[i-2], 17) ^ rotr(w[i-2], 19) ^ (w[i-2] >> 10);
            w[i] = w[i-16] + s0 + w[i-7] + s1;
        }
        uint32_t a = state[0], b = state[1], c = state[2], d = state[3];
        uint32_t e = state[4], f = state[5], g = state[6], h = state[7];
        for (int i = 0; i < 64; ++i) {
            uint32_t S1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
            uint32_t ch = (e & f) ^ ((~e) & g);
            uint32_t temp1 = h + S1 + ch + k[i] + w[i];
            uint32_t S0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
            uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            uint32_t temp2 = S0 + maj;
            h = g; g = f; f = e; e = d + temp1;
            d = c; c = b; b = a; a = temp1 + temp2;
        }
        state[0] += a; state[1] += b; state[2] += c; state[3] += d;
        state[4] += e; state[5] += f; state[6] += g; state[7] += h;
    }

    void update(const void* data, size_t len) {
        const auto* p = static_cast<const uint8_t*>(data);
        for (size_t i = 0; i < len; ++i) {
            buf[buflen++] = p[i];
            if (buflen == 64) {
                transform(buf);
                bitlen += 512;
                buflen = 0;
            }
        }
    }

    std::string hex_digest() {
        bitlen += buflen * 8;
        buf[buflen++] = 0x80;
        if (buflen > 56) {
            while (buflen < 64) buf[buflen++] = 0;
            transform(buf);
            buflen = 0;
        }
        while (buflen < 56) buf[buflen++] = 0;
        for (int i = 7; i >= 0; --i) {
            buf[buflen++] = static_cast<uint8_t>((bitlen >> (i * 8)) & 0xffu);
        }
        transform(buf);
        static const char* hex = "0123456789abcdef";
        std::string out(64, '0');
        for (int i = 0; i < 8; ++i) {
            for (int j = 0; j < 8; ++j) {
                out[i * 8 + j] = hex[(state[i] >> ((7 - j) * 4)) & 0xfu];
            }
        }
        return out;
    }
};

sim_spawn_t make_earth_pad_spawn() {
    sim_spawn_t sp{};
    sp.anchor_body_id = 1; // Earth in earth_moon_sun preset
    sp.use_cartesian = 0;
    sp.launch_lat_rad = 0.0;
    sp.launch_lon_rad = 0.0;
    sp.launch_alt_m = 0.0;
    sp.launch_azimuth_rad = 1.5707963267948966; // Due East (pi/2)
    return sp;
}

} // namespace

TEST_CASE("C11 ABI static schematic validation and celestial state query", "[c_api]") {
    std::string kestrel = read_asset("schematics/lv01_kestrel.json");
    std::vector<char> out_buf(16384, '\0');
    int32_t rc = sim_validate_schematic(kestrel.c_str(), 101325.0, 9.80665, out_buf.data(), static_cast<uint32_t>(out_buf.size()));
    REQUIRE(rc == SIM_OK);
    REQUIRE(std::string(out_buf.data()).find("\"valid\": true") != std::string::npos);

    sim_ctx_t* ctx = sim_create("{\"preset\":\"earth_moon_sun\"}", 2026ULL);
    REQUIRE(ctx != nullptr);
    sim_body_state_t bodies[8]{};
    int32_t n = sim_get_body_states(ctx, bodies, 8);
    REQUIRE(n == 3);
    REQUIRE(std::string(bodies[0].name) == "Sun");
    REQUIRE(std::string(bodies[1].name) == "Earth");
    REQUIRE(std::string(bodies[2].name) == "Moon");
    sim_destroy(ctx);
}

TEST_CASE("LV-01 Kestrel + kestrel_ascent_gnc.lua reaches 200 +/- 15 km circular Earth orbit", "[ascent][kestrel]") {
    std::string kestrel = read_asset("schematics/lv01_kestrel.json");
    std::string lua_gnc = read_asset("scripts/kestrel_ascent_gnc.lua");

    sim_ctx_t* ctx = sim_create("{\"preset\":\"earth_moon_sun\"}", 1337ULL);
    REQUIRE(ctx != nullptr);

    sim_spawn_t sp = make_earth_pad_spawn();
    uint64_t vid = 0;
    REQUIRE(sim_spawn_vessel(ctx, kestrel.c_str(), lua_gnc.c_str(), &sp, &vid) == SIM_OK);

    sim_stop_cond_t stop{};
    stop.stop_on_failure = 1;
    sim_step_result_t res{};
    REQUIRE(sim_advance(ctx, 600.0, &stop, &res) == SIM_OK);

    sim_telem_frame_t final_st{};
    REQUIRE(sim_get_vessel_state(ctx, vid, &final_st) == SIM_OK);

    INFO("Final alt=" << final_st.altitude_m / 1000.0 << " km, apo=" << final_st.apoapsis_alt_m / 1000.0
         << " km, peri=" << final_st.periapsis_alt_m / 1000.0 << " km, e=" << final_st.eccentricity
         << ", prop_rem=" << final_st.propellant_remaining_kg << " kg, fail=" << final_st.failure_flags);

    REQUIRE(final_st.failure_flags == SIM_FAIL_NONE);
    REQUIRE(final_st.periapsis_alt_m >= 185000.0);
    REQUIRE(final_st.periapsis_alt_m <= 215000.0);
    REQUIRE(final_st.apoapsis_alt_m >= 185000.0);
    REQUIRE(final_st.apoapsis_alt_m <= 215000.0);
    REQUIRE(final_st.eccentricity < 0.02);
    REQUIRE(final_st.propellant_remaining_kg > 50.0); // Positive propellant margin

    // Verify telemetry buffer recorded frames and max-Q remained below structural limit
    std::vector<sim_telem_frame_t> frames(35000);
    uint32_t count = 0;
    REQUIRE(sim_drain_telemetry(ctx, vid, frames.data(), static_cast<uint32_t>(frames.size()), &count) == SIM_OK);
    REQUIRE(count == 30000);

    double max_q = 0.0;
    for (uint32_t i = 0; i < count; ++i) {
        if (frames[i].dynamic_pressure_pa > max_q) max_q = frames[i].dynamic_pressure_pa;
    }
    REQUIRE(max_q > 5000.0);  // Actually flew through atmosphere
    REQUIRE(max_q < 65000.0); // Survived max-Q

    sim_destroy(ctx);
}

TEST_CASE("Determinism: 0.02 s step-by-step vs single 600 s batch produces bit-identical state and SHA-256", "[determinism]") {
    std::string kestrel = read_asset("schematics/lv01_kestrel.json");
    std::string lua_gnc = read_asset("scripts/kestrel_ascent_gnc.lua");
    sim_spawn_t sp = make_earth_pad_spawn();

    // Run A: Single 600 s batch
    sim_ctx_t* ctx_batch = sim_create("{\"preset\":\"earth_moon_sun\"}", 9999ULL);
    REQUIRE(ctx_batch != nullptr);
    uint64_t vid_batch = 0;
    REQUIRE(sim_spawn_vessel(ctx_batch, kestrel.c_str(), lua_gnc.c_str(), &sp, &vid_batch) == SIM_OK);
    sim_step_result_t res_batch{};
    REQUIRE(sim_advance(ctx_batch, 600.0, nullptr, &res_batch) == SIM_OK);

    sim_telem_frame_t st_batch{};
    REQUIRE(sim_get_vessel_state(ctx_batch, vid_batch, &st_batch) == SIM_OK);
    std::vector<sim_telem_frame_t> frames_batch(35000);
    uint32_t count_batch = 0;
    REQUIRE(sim_drain_telemetry(ctx_batch, vid_batch, frames_batch.data(), 35000, &count_batch) == SIM_OK);

    Sha256 sha_batch;
    sha_batch.update(frames_batch.data(), count_batch * sizeof(sim_telem_frame_t));
    std::string hash_batch = sha_batch.hex_digest();

    // Run B: 30,000 individual 0.02 s steps
    sim_ctx_t* ctx_inc = sim_create("{\"preset\":\"earth_moon_sun\"}", 9999ULL);
    REQUIRE(ctx_inc != nullptr);
    uint64_t vid_inc = 0;
    REQUIRE(sim_spawn_vessel(ctx_inc, kestrel.c_str(), lua_gnc.c_str(), &sp, &vid_inc) == SIM_OK);

    Sha256 sha_inc;
    sim_telem_frame_t chunk[16]{};
    uint32_t total_inc = 0;
    for (int i = 0; i < 30000; ++i) {
        sim_step_result_t r{};
        REQUIRE(sim_advance(ctx_inc, 0.02, nullptr, &r) == SIM_OK);
        uint32_t c = 0;
        REQUIRE(sim_drain_telemetry(ctx_inc, vid_inc, chunk, 16, &c) == SIM_OK);
        sha_inc.update(chunk, c * sizeof(sim_telem_frame_t));
        total_inc += c;
    }

    sim_telem_frame_t st_inc{};
    REQUIRE(sim_get_vessel_state(ctx_inc, vid_inc, &st_inc) == SIM_OK);
    std::string hash_inc = sha_inc.hex_digest();

    REQUIRE(count_batch == 30000);
    REQUIRE(total_inc == 30000);
    REQUIRE(std::memcmp(&st_batch, &st_inc, sizeof(sim_telem_frame_t)) == 0);
    REQUIRE(hash_batch == hash_inc);

    sim_destroy(ctx_batch);
    sim_destroy(ctx_inc);
}

TEST_CASE("Binary state serialization and deserialization checkpoint produces bit-identical continuation", "[serialization]") {
    std::string kestrel = read_asset("schematics/lv01_kestrel.json");
    // Use stateless script so checkpointing physics + PRNG + celestial state at t=10 s is exact
    const std::string stateless_lua = R"lua(
        function step(dt, sensors, cmd)
            if sensors.met < 0.05 then cmd.fire_stage(0) end
            cmd.throttle["s1_eng_cluster"] = 1.0
        end
    )lua";

    sim_spawn_t sp = make_earth_pad_spawn();
    sim_ctx_t* ctx_ref = sim_create("{\"preset\":\"earth_moon_sun\"}", 4242ULL);
    uint64_t vid = 0;
    REQUIRE(sim_spawn_vessel(ctx_ref, kestrel.c_str(), stateless_lua.c_str(), &sp, &vid) == SIM_OK);

    sim_step_result_t r{};
    REQUIRE(sim_advance(ctx_ref, 10.0, nullptr, &r) == SIM_OK);

    uint8_t* bytes = nullptr;
    size_t len = 0;
    REQUIRE(sim_serialize_state(ctx_ref, &bytes, &len) == SIM_OK);
    REQUIRE(bytes != nullptr);
    REQUIRE(len > 100);

    sim_ctx_t* ctx_restored = sim_deserialize_state(bytes, len);
    sim_free_bytes(bytes);
    REQUIRE(ctx_restored != nullptr);

    // Advance both by another 20 s
    REQUIRE(sim_advance(ctx_ref, 20.0, nullptr, &r) == SIM_OK);
    REQUIRE(sim_advance(ctx_restored, 20.0, nullptr, &r) == SIM_OK);

    sim_telem_frame_t st_ref{}, st_res{};
    REQUIRE(sim_get_vessel_state(ctx_ref, vid, &st_ref) == SIM_OK);
    REQUIRE(sim_get_vessel_state(ctx_restored, vid, &st_res) == SIM_OK);
    REQUIRE(std::memcmp(&st_ref, &st_res, sizeof(sim_telem_frame_t)) == 0);

    sim_destroy(ctx_ref);
    sim_destroy(ctx_restored);
}

TEST_CASE("Summerfield nozzle flow separation rupture triggers when firing vacuum S2 engine at sea level", "[failures][summerfield]") {
    std::string kestrel = read_asset("schematics/lv01_kestrel.json");
    const std::string bad_lua = R"lua(
        function step(dt, sensors, cmd)
            cmd.ignite["s2_eng_vac"] = true
            cmd.throttle["s2_eng_vac"] = 1.0
        end
    )lua";

    sim_ctx_t* ctx = sim_create("{\"preset\":\"earth_only\"}", 555ULL);
    sim_spawn_t sp = make_earth_pad_spawn();
    sp.anchor_body_id = 0;
    uint64_t vid = 0;
    REQUIRE(sim_spawn_vessel(ctx, kestrel.c_str(), bad_lua.c_str(), &sp, &vid) == SIM_OK);

    sim_stop_cond_t stop{};
    stop.stop_on_failure = 1;
    sim_step_result_t res{};
    REQUIRE(sim_advance(ctx, 2.0, &stop, &res) == SIM_OK);
    REQUIRE((res.stop_reason & SIM_STOP_FAILURE) != 0);
    REQUIRE((res.failure_flags & SIM_FAIL_NOZZLE_FLOW_SEPARATION) != 0);
    REQUIRE(res.dt_advanced_s < 0.5); // Ruptures after > 0.25 s

    sim_destroy(ctx);
}
