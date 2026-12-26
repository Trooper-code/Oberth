#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include "celestial.hpp"
#include "simcore_c_api.h"
#include "vessel.hpp"

namespace oberth {

struct SimContext {
    uint64_t rng_seed = 0;
    std::string config_json;
    CelestialSystem celestial;

    // Fixed deterministic tick & celestial macro-step cadence
    double base_dt_tick = 0.02;         // 50 Hz default
    double celestial_dt_c = 60.0;       // Fixed Yoshida macro-step
    uint64_t tick_count = 0;
    bool segment_initialized = false;

    uint64_t next_vessel_id = 1;
    std::vector<std::unique_ptr<Vessel>> vessels;
    std::string last_error;

    static std::unique_ptr<SimContext> create(const char* config_json, uint64_t rng_seed);

    int32_t spawn_vessel(
        const char* schematic_json,
        const char* lua_src,
        const sim_spawn_t* spawn,
        uint64_t* out_vessel_id);

    int32_t load_script(uint64_t vessel_id, const char* lua_src);

    int32_t advance(double dt_target, const sim_stop_cond_t* stop, sim_step_result_t* out_res);

    int32_t drain_telemetry(uint64_t vessel_id, sim_telem_frame_t* buf, uint32_t cap, uint32_t* out_count);

    int32_t get_vessel_state(uint64_t vessel_id, sim_telem_frame_t* out_state) const;

    int32_t get_body_states(sim_body_state_t* buf, uint32_t cap) const;

    Vessel* find_vessel(uint64_t vessel_id) const;

private:
    void ensure_celestial_covers(double t_end);
};

} // namespace oberth
