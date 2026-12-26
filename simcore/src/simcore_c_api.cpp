#include "simcore_c_api.h"

extern "C" {
#include <lua.h>
#include <lauxlib.h>
#include <lualib.h>
}

struct sim_ctx {
    uint64_t seed;
};

extern "C" {

SIMCORE_API sim_ctx_t* sim_create(const char* /*config_json*/, uint64_t rng_seed) {
    auto* ctx = new sim_ctx{rng_seed};
    return ctx;
}

SIMCORE_API void sim_destroy(sim_ctx_t* ctx) {
    delete ctx;
}

SIMCORE_API const char* sim_last_error(const sim_ctx_t* /*ctx*/) {
    return "";
}

SIMCORE_API int32_t sim_spawn_vessel(
    sim_ctx_t* /*ctx*/, const char* /*schematic_json*/, const char* /*lua_src*/,
    const sim_spawn_t* /*spawn*/, uint64_t* /*out_vessel_id*/) {
    return SIM_ERR_INTERNAL;
}

SIMCORE_API int32_t sim_load_script(sim_ctx_t* /*ctx*/, uint64_t /*vessel_id*/, const char* /*lua_src*/) {
    return SIM_ERR_INTERNAL;
}

SIMCORE_API int32_t sim_advance(
    sim_ctx_t* /*ctx*/, double /*dt_target*/, const sim_stop_cond_t* /*stop*/, sim_step_result_t* /*out_res*/) {
    return SIM_ERR_INTERNAL;
}

SIMCORE_API int32_t sim_drain_telemetry(
    sim_ctx_t* /*ctx*/, uint64_t /*vessel_id*/, sim_telem_frame_t* /*buf*/, uint32_t /*cap*/, uint32_t* /*out_count*/) {
    return SIM_ERR_INTERNAL;
}

SIMCORE_API int32_t sim_get_vessel_state(
    const sim_ctx_t* /*ctx*/, uint64_t /*vessel_id*/, sim_telem_frame_t* /*out_state*/) {
    return SIM_ERR_INTERNAL;
}

SIMCORE_API int32_t sim_get_body_states(sim_ctx_t* /*ctx*/, sim_body_state_t* /*buf*/, uint32_t /*cap*/) {
    return SIM_ERR_INTERNAL;
}

SIMCORE_API int32_t sim_validate_schematic(
    const char* /*schematic_json*/, double /*est_p0_pa*/, double /*est_g0*/, char* /*out_json_buf*/, uint32_t /*cap*/) {
    return SIM_ERR_INTERNAL;
}

SIMCORE_API int32_t sim_serialize_state(const sim_ctx_t* /*ctx*/, uint8_t** /*out_bytes*/, size_t* /*out_len*/) {
    return SIM_ERR_INTERNAL;
}

SIMCORE_API void sim_free_bytes(uint8_t* bytes) {
    delete[] bytes;
}

SIMCORE_API sim_ctx_t* sim_deserialize_state(const uint8_t* /*bytes*/, size_t /*len*/) {
    return nullptr;
}

} // extern "C"
