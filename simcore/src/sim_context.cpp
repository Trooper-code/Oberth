#include "sim_context.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <nlohmann/json.hpp>
#include "schematic.hpp"

namespace oberth {

using json = nlohmann::json;

std::unique_ptr<SimContext> SimContext::create(const char* config_json_in, uint64_t seed) {
    auto ctx = std::make_unique<SimContext>();
    ctx->rng_seed = seed;
    ctx->config_json = (config_json_in != nullptr) ? std::string(config_json_in) : std::string{};

    std::string preset = "earth_moon_sun";
    if (!ctx->config_json.empty()) {
        try {
            auto j = json::parse(ctx->config_json);
            if (j.contains("preset") && j["preset"].is_string()) {
                preset = j["preset"].get<std::string>();
            }
            if (j.contains("tick_hz") && j["tick_hz"].is_number_integer()) {
                int hz = std::clamp(j["tick_hz"].get<int>(), 50, 100);
                ctx->base_dt_tick = 1.0 / static_cast<double>(hz);
            }
        } catch (...) {
            // Fall back to default preset on malformed config
            return nullptr;
        }
    }

    if (preset == "earth_only") {
        ctx->celestial = CelestialSystem::make_earth_only();
    } else {
        ctx->celestial = CelestialSystem::make_earth_moon_sun();
    }
    ctx->celestial_dt_c = ctx->celestial.compute_macro_dt();
    ctx->tick_count = 0;
    ctx->segment_initialized = false;
    return ctx;
}

Vessel* SimContext::find_vessel(uint64_t vessel_id) const {
    for (const auto& v : vessels) {
        if (v->id == vessel_id) return v.get();
    }
    return nullptr;
}

int32_t SimContext::spawn_vessel(
    const char* schematic_json,
    const char* lua_src,
    const sim_spawn_t* spawn,
    uint64_t* out_vessel_id) {

    if (!schematic_json || !spawn || !out_vessel_id) {
        last_error = "Invalid null argument to sim_spawn_vessel";
        return SIM_ERR_INVALID_ARG;
    }

    double est_p0 = 101325.0;
    double est_g0 = constants::g0;
    if (spawn->anchor_body_id < celestial.bodies().size()) {
        const auto& b = celestial.bodies()[spawn->anchor_body_id];
        est_p0 = b.atmosphere.enabled ? b.atmosphere.p0_pa : 0.0;
        est_g0 = b.mu / (b.radius_eq_m * b.radius_eq_m);
    }

    auto val = validate_craft_schematic(schematic_json, est_p0, est_g0);
    if (!val.valid) {
        last_error = val.errors.empty() ? "Schematic validation failed" : val.errors[0];
        return SIM_ERR_VALIDATION;
    }

    auto v = std::make_unique<Vessel>();
    const uint64_t vid = next_vessel_id++;
    std::string err;
    if (!v->initialize(vid, rng_seed, schematic_json, val.schematic, *spawn, celestial, &err)) {
        last_error = err;
        return SIM_ERR_INVALID_ARG;
    }

    if (lua_src != nullptr && lua_src[0] != '\0') {
        int32_t rc = v->load_script(lua_src, &err);
        if (rc != SIM_OK) {
            last_error = err;
            return rc;
        }
    }

    // Align base_dt_tick with vessel avionics tick rate if first vessel
    if (vessels.empty() && v->fc_tick_hz >= 50 && v->fc_tick_hz <= 100) {
        base_dt_tick = 1.0 / static_cast<double>(v->fc_tick_hz);
    }

    *out_vessel_id = vid;
    vessels.push_back(std::move(v));
    return SIM_OK;
}

int32_t SimContext::load_script(uint64_t vessel_id, const char* lua_src) {
    if (!lua_src) {
        last_error = "Null lua_src";
        return SIM_ERR_INVALID_ARG;
    }
    Vessel* v = find_vessel(vessel_id);
    if (!v) {
        last_error = "Vessel not found";
        return SIM_ERR_NOT_FOUND;
    }
    std::string err;
    int32_t rc = v->load_script(lua_src, &err);
    if (rc != SIM_OK) last_error = err;
    return rc;
}

void SimContext::ensure_celestial_covers(double t_end) {
    // Advance celestial system strictly in fixed celestial_dt_c Yoshida macro-steps
    // so calling sim_advance(0.02) x 30,000 executes identical Yoshida steps to sim_advance(600.0)
    if (!segment_initialized) {
        celestial.step_yoshida(celestial_dt_c);
        segment_initialized = true;
    }
    while (t_end > celestial.last_segment().t0 + celestial.last_segment().dt + 1e-12) {
        celestial.step_yoshida(celestial_dt_c);
    }
}

int32_t SimContext::advance(double dt_target, const sim_stop_cond_t* stop, sim_step_result_t* out_res) {
    if (dt_target < 0.0 || !std::isfinite(dt_target)) {
        last_error = "Invalid dt_target";
        return SIM_ERR_INVALID_ARG;
    }

    const double t_start = static_cast<double>(tick_count) * base_dt_tick;
    double effective_dt = dt_target;
    bool hit_event_time = false;
    if (stop && stop->next_event_time_s > 0.0 && stop->next_event_time_s < t_start + effective_dt) {
        effective_dt = std::max(0.0, stop->next_event_time_s - t_start);
        hit_event_time = true;
    }

    // Snap exact tick-multiple requests so 0.02 * 30000 and 600.0 produce identical tick counts
    const double raw_ticks = effective_dt / base_dt_tick;
    const uint64_t n_ticks = static_cast<uint64_t>(std::llround(raw_ticks));

    sim_step_result_t res{};
    res.sim_time_s = t_start;
    res.stop_reason = SIM_STOP_TARGET_TIME;

    if (n_ticks == 0) {
        if (out_res) *out_res = res;
        return SIM_OK;
    }

    // Fast path: if no vessels exist, just step celestial bodies directly
    if (vessels.empty()) {
        celestial.advance_yoshida(static_cast<double>(n_ticks) * base_dt_tick, celestial_dt_c);
        tick_count += n_ticks;
        res.sim_time_s = static_cast<double>(tick_count) * base_dt_tick;
        res.dt_advanced_s = res.sim_time_s - t_start;
        res.stop_reason = hit_event_time ? SIM_STOP_EVENT_TIME : SIM_STOP_TARGET_TIME;
        if (out_res) *out_res = res;
        return SIM_OK;
    }

    uint32_t total_substeps = 0;
    uint32_t stop_reason = SIM_STOP_NONE;

    for (uint64_t step = 0; step < n_ticks; ++step) {
        const double t0 = static_cast<double>(tick_count) * base_dt_tick;
        const double t1 = static_cast<double>(tick_count + 1) * base_dt_tick;
        ensure_celestial_covers(t1);

        for (auto& vp : vessels) {
            Vessel& v = *vp;
            total_substeps += v.step_tick(celestial, t0, base_dt_tick, true);

            const sim_telem_frame_t frame = v.build_telem_frame(celestial, t1, true);
            v.push_telemetry(frame);

            res.failure_flags |= v.failure_flags;
            res.warning_flags |= v.warning_flags;

            if (stop) {
                if (stop->stop_on_failure && v.failure_flags != SIM_FAIL_NONE) {
                    stop_reason |= SIM_STOP_FAILURE;
                    res.event_vessel_id = v.id;
                }
                if (stop->stop_on_stage_sep && v.stage_sep_event_flag) {
                    stop_reason |= SIM_STOP_STAGE_SEP;
                    res.event_vessel_id = v.id;
                }
                if (stop->stop_on_telem_full && v.telem_count >= Vessel::kMaxTelemFrames) {
                    stop_reason |= SIM_STOP_TELEM_FULL;
                    res.event_vessel_id = v.id;
                }
                if (stop->stop_on_orbit) {
                    const bool peri_ok = frame.periapsis_alt_m >= stop->target_periapsis_alt_m;
                    const bool apo_ok = (stop->target_apoapsis_alt_m <= 0.0)
                                     || (frame.apoapsis_alt_m <= stop->target_apoapsis_alt_m);
                    const bool ecc_ok = (stop->max_eccentricity <= 0.0)
                                     || (frame.eccentricity <= stop->max_eccentricity);
                    if (peri_ok && apo_ok && ecc_ok) {
                        stop_reason |= SIM_STOP_ORBIT_ACHIEVED;
                        res.event_vessel_id = v.id;
                    }
                }
            }
        }

        tick_count++;
        if (stop_reason != SIM_STOP_NONE) {
            break;
        }
    }

    if (stop_reason == SIM_STOP_NONE) {
        stop_reason = hit_event_time ? SIM_STOP_EVENT_TIME : SIM_STOP_TARGET_TIME;
    }

    res.sim_time_s = static_cast<double>(tick_count) * base_dt_tick;
    res.dt_advanced_s = res.sim_time_s - t_start;
    res.stop_reason = stop_reason;
    res.substeps_executed = total_substeps;

    if (out_res) *out_res = res;
    return SIM_OK;
}

int32_t SimContext::drain_telemetry(uint64_t vessel_id, sim_telem_frame_t* buf, uint32_t cap, uint32_t* out_count) {
    if (!buf || !out_count) return SIM_ERR_INVALID_ARG;
    Vessel* v = find_vessel(vessel_id);
    if (!v) return SIM_ERR_NOT_FOUND;
    *out_count = v->drain_telemetry(buf, cap);
    return SIM_OK;
}

int32_t SimContext::get_vessel_state(uint64_t vessel_id, sim_telem_frame_t* out_state) const {
    if (!out_state) return SIM_ERR_INVALID_ARG;
    Vessel* v = find_vessel(vessel_id);
    if (!v) return SIM_ERR_NOT_FOUND;
    const double t_now = static_cast<double>(tick_count) * base_dt_tick;
    *out_state = v->build_telem_frame(celestial, t_now, segment_initialized);
    return SIM_OK;
}

int32_t SimContext::get_body_states(sim_body_state_t* buf, uint32_t cap) const {
    if (!buf) return SIM_ERR_INVALID_ARG;
    const auto& bodies = celestial.bodies();
    const double t_now = static_cast<double>(tick_count) * base_dt_tick;
    const uint32_t count = static_cast<uint32_t>(std::min<size_t>(cap, bodies.size()));
    for (uint32_t i = 0; i < count; ++i) {
        const auto& b = bodies[i];
        sim_body_state_t& out = buf[i];
        std::memset(&out, 0, sizeof(out));
        out.body_id = b.id;
        out.has_atmosphere = b.atmosphere.enabled ? 1u : 0u;
        std::strncpy(out.name, b.name.c_str(), sizeof(out.name) - 1);
        out.mass_kg = b.mass_kg;
        out.mu = b.mu;
        out.radius_eq_m = b.radius_eq_m;
        out.j2 = b.j2;
        out.rot_rate_rad_s = b.rot_rate_rad_s;
        Vec3 pos = b.pos, vel = b.vel;
        if (segment_initialized) {
            celestial.interpolate_body(i, t_now, pos, vel);
        }
        out.pos = {pos.x, pos.y, pos.z};
        out.vel = {vel.x, vel.y, vel.z};
        out.spin_axis = {b.spin_axis.x, b.spin_axis.y, b.spin_axis.z};
    }
    return static_cast<int32_t>(count);
}

} // namespace oberth
