#include "simcore_c_api.h"
#include <cstring>
#include <memory>
#include <vector>
#include "schematic.hpp"
#include "serialization.hpp"
#include "sim_context.hpp"

struct sim_ctx {
    std::unique_ptr<oberth::SimContext> impl;
};

extern "C" {

SIMCORE_API sim_ctx_t* sim_create(const char* config_json, uint64_t rng_seed) {
    auto impl = oberth::SimContext::create(config_json, rng_seed);
    if (!impl) return nullptr;
    auto* ctx = new sim_ctx{std::move(impl)};
    return ctx;
}

SIMCORE_API void sim_destroy(sim_ctx_t* ctx) {
    delete ctx;
}

SIMCORE_API const char* sim_last_error(const sim_ctx_t* ctx) {
    if (!ctx || !ctx->impl) return "";
    return ctx->impl->last_error.c_str();
}

SIMCORE_API int32_t sim_spawn_vessel(
    sim_ctx_t* ctx,
    const char* schematic_json,
    const char* lua_src,
    const sim_spawn_t* spawn,
    uint64_t* out_vessel_id) {
    if (!ctx || !ctx->impl) return SIM_ERR_INVALID_ARG;
    return ctx->impl->spawn_vessel(schematic_json, lua_src, spawn, out_vessel_id);
}

SIMCORE_API int32_t sim_load_script(
    sim_ctx_t* ctx,
    uint64_t vessel_id,
    const char* lua_src) {
    if (!ctx || !ctx->impl) return SIM_ERR_INVALID_ARG;
    return ctx->impl->load_script(vessel_id, lua_src);
}

SIMCORE_API int32_t sim_advance(
    sim_ctx_t* ctx,
    double dt_target,
    const sim_stop_cond_t* stop,
    sim_step_result_t* out_res) {
    if (!ctx || !ctx->impl) return SIM_ERR_INVALID_ARG;
    return ctx->impl->advance(dt_target, stop, out_res);
}

SIMCORE_API int32_t sim_drain_telemetry(
    sim_ctx_t* ctx,
    uint64_t vessel_id,
    sim_telem_frame_t* buf,
    uint32_t cap,
    uint32_t* out_count) {
    if (!ctx || !ctx->impl) return SIM_ERR_INVALID_ARG;
    return ctx->impl->drain_telemetry(vessel_id, buf, cap, out_count);
}

SIMCORE_API int32_t sim_get_vessel_state(
    const sim_ctx_t* ctx,
    uint64_t vessel_id,
    sim_telem_frame_t* out_state) {
    if (!ctx || !ctx->impl) return SIM_ERR_INVALID_ARG;
    return ctx->impl->get_vessel_state(vessel_id, out_state);
}

SIMCORE_API int32_t sim_get_body_states(
    sim_ctx_t* ctx,
    sim_body_state_t* buf,
    uint32_t cap) {
    if (!ctx || !ctx->impl) return SIM_ERR_INVALID_ARG;
    return ctx->impl->get_body_states(buf, cap);
}

SIMCORE_API int32_t sim_validate_schematic(
    const char* schematic_json,
    double est_p0_pa,
    double est_g0,
    char* out_json_buf,
    uint32_t cap) {
    if (!schematic_json || !out_json_buf || cap == 0) {
        return SIM_ERR_INVALID_ARG;
    }
    auto res = oberth::validate_craft_schematic(schematic_json, est_p0_pa, est_g0);
    if (res.report_json.size() + 1 > cap) {
        return SIM_ERR_BUFFER_TOO_SMALL;
    }
    std::memcpy(out_json_buf, res.report_json.data(), res.report_json.size() + 1);
    return res.valid ? SIM_OK : SIM_ERR_VALIDATION;
}

SIMCORE_API int32_t sim_serialize_state(
    const sim_ctx_t* ctx,
    uint8_t** out_bytes,
    size_t* out_len) {
    if (!ctx || !ctx->impl || !out_bytes || !out_len) {
        return SIM_ERR_INVALID_ARG;
    }
    std::vector<uint8_t> bytes;
    if (!oberth::serialize_sim_context(*ctx->impl, bytes)) {
        return SIM_ERR_SERIALIZE;
    }
    auto* heap_buf = new uint8_t[bytes.size()];
    std::memcpy(heap_buf, bytes.data(), bytes.size());
    *out_bytes = heap_buf;
    *out_len = bytes.size();
    return SIM_OK;
}

SIMCORE_API void sim_free_bytes(uint8_t* bytes) {
    delete[] bytes;
}

SIMCORE_API sim_ctx_t* sim_deserialize_state(const uint8_t* bytes, size_t len) {
    auto impl = oberth::deserialize_sim_context(bytes, len);
    if (!impl) return nullptr;
    return new sim_ctx{std::move(impl)};
}

} // extern "C"
