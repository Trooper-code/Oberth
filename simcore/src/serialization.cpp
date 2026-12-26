#include "serialization.hpp"
#include <cstring>
#include "schematic.hpp"

namespace oberth {

namespace {

constexpr uint32_t kMagic = 0x5452424Fu; // "OBRT"
constexpr uint32_t kVersion = 1u;

class BinWriter {
public:
    std::vector<uint8_t> buf;

    template <typename T>
    void write_pod(const T& v) {
        static_assert(std::is_trivially_copyable_v<T>);
        const size_t off = buf.size();
        buf.resize(off + sizeof(T));
        std::memcpy(buf.data() + off, &v, sizeof(T));
    }

    void write_bool(bool b) {
        uint8_t v = b ? 1u : 0u;
        write_pod(v);
    }

    void write_str(const std::string& s) {
        uint32_t len = static_cast<uint32_t>(s.size());
        write_pod(len);
        if (len > 0) {
            const size_t off = buf.size();
            buf.resize(off + len);
            std::memcpy(buf.data() + off, s.data(), len);
        }
    }

    void write_vec3(const Vec3& v) {
        write_pod(v.x);
        write_pod(v.y);
        write_pod(v.z);
    }

    void write_quat(const Quat& q) {
        write_pod(q.w);
        write_pod(q.x);
        write_pod(q.y);
        write_pod(q.z);
    }

    void write_prng(const Xoshiro256SS& r) {
        for (uint64_t w : r.state()) write_pod(w);
        write_bool(r.has_spare());
        write_pod(r.spare());
    }
};

class BinReader {
public:
    BinReader(const uint8_t* data, size_t len) : data_(data), len_(len), pos_(0) {}

    template <typename T>
    bool read_pod(T& out) {
        static_assert(std::is_trivially_copyable_v<T>);
        if (pos_ + sizeof(T) > len_) return false;
        std::memcpy(&out, data_ + pos_, sizeof(T));
        pos_ += sizeof(T);
        return true;
    }

    bool read_bool(bool& out) {
        uint8_t v = 0;
        if (!read_pod(v)) return false;
        out = (v != 0);
        return true;
    }

    bool read_str(std::string& out) {
        uint32_t len = 0;
        if (!read_pod(len)) return false;
        if (pos_ + len > len_) return false;
        out.assign(reinterpret_cast<const char*>(data_ + pos_), len);
        pos_ += len;
        return true;
    }

    bool read_vec3(Vec3& v) {
        return read_pod(v.x) && read_pod(v.y) && read_pod(v.z);
    }

    bool read_quat(Quat& q) {
        return read_pod(q.w) && read_pod(q.x) && read_pod(q.y) && read_pod(q.z);
    }

    bool read_prng(Xoshiro256SS& r) {
        std::array<uint64_t, 4> st{};
        for (int i = 0; i < 4; ++i) {
            if (!read_pod(st[i])) return false;
        }
        bool hs = false;
        double sp = 0.0;
        if (!read_bool(hs) || !read_pod(sp)) return false;
        r.set_state(st, hs, sp);
        return true;
    }

private:
    const uint8_t* data_;
    size_t len_;
    size_t pos_;
};

} // namespace

bool serialize_sim_context(const SimContext& ctx, std::vector<uint8_t>& out_bytes) {
    BinWriter w;
    w.write_pod(kMagic);
    w.write_pod(kVersion);
    w.write_pod(ctx.rng_seed);
    w.write_str(ctx.config_json);
    w.write_pod(ctx.base_dt_tick);
    w.write_pod(ctx.celestial_dt_c);
    w.write_pod(ctx.tick_count);
    w.write_bool(ctx.segment_initialized);
    w.write_pod(ctx.next_vessel_id);

    // Celestial state
    w.write_pod(ctx.celestial.sim_time());
    const auto& bodies = ctx.celestial.bodies();
    uint32_t nb = static_cast<uint32_t>(bodies.size());
    w.write_pod(nb);
    for (const auto& b : bodies) {
        w.write_pod(b.id);
        w.write_str(b.name);
        w.write_pod(b.mass_kg);
        w.write_pod(b.mu);
        w.write_pod(b.radius_eq_m);
        w.write_pod(b.j2);
        w.write_pod(b.rot_rate_rad_s);
        w.write_pod(b.ra0_rad);
        w.write_pod(b.dec0_rad);
        w.write_pod(b.w0_rad);
        w.write_vec3(b.spin_axis);
        w.write_vec3(b.pos);
        w.write_vec3(b.vel);

        w.write_bool(b.atmosphere.enabled);
        w.write_pod(b.atmosphere.molar_mass_kg_mol);
        w.write_pod(b.atmosphere.gamma);
        w.write_pod(b.atmosphere.p0_pa);
        w.write_pod(b.atmosphere.t0_k);
        w.write_pod(b.atmosphere.h_max_m);
        w.write_pod(b.atmosphere.sutton_graves_k);
        uint32_t nl = static_cast<uint32_t>(b.atmosphere.layers.size());
        w.write_pod(nl);
        for (const auto& l : b.atmosphere.layers) {
            w.write_pod(l);
        }
    }

    // Ephemeris segment
    const auto& seg = ctx.celestial.last_segment();
    w.write_pod(seg.t0);
    w.write_pod(seg.dt);
    uint32_t nseg = static_cast<uint32_t>(seg.pos0.size());
    w.write_pod(nseg);
    for (uint32_t i = 0; i < nseg; ++i) {
        w.write_vec3(seg.pos0[i]);
        w.write_vec3(seg.vel0[i]);
        w.write_vec3(seg.pos1[i]);
        w.write_vec3(seg.vel1[i]);
    }

    // Vessels
    uint32_t nv = static_cast<uint32_t>(ctx.vessels.size());
    w.write_pod(nv);
    for (const auto& vp : ctx.vessels) {
        const Vessel& v = *vp;
        w.write_pod(v.id);
        w.write_str(v.schematic_json);
        w.write_str(v.lua_source);
        w.write_bool(v.fc_has_script);
        w.write_pod(v.anchor_body_id);
        w.write_vec3(v.rel_pos);
        w.write_vec3(v.rel_vel);
        w.write_quat(v.att_q);
        w.write_vec3(v.omega_b);
        w.write_pod(v.met_s);
        w.write_pod(v.stage_index);
        w.write_bool(v.on_pad);
        w.write_pod(v.pad_alt_m);
        w.write_bool(v.lifted_off);

        uint32_t nn = static_cast<uint32_t>(v.node_active.size());
        w.write_pod(nn);
        for (uint32_t i = 0; i < nn; ++i) {
            w.write_bool(v.node_active[i]);
            w.write_pod(v.tank_prop_kg[i]);
        }

        uint32_t ne = static_cast<uint32_t>(v.engines.size());
        w.write_pod(ne);
        for (const auto& e : v.engines) {
            w.write_bool(e.ignited);
            w.write_bool(e.ruptured);
            w.write_pod(e.throttle);
            w.write_pod(e.gimbal_pitch_rad);
            w.write_pod(e.gimbal_yaw_rad);
            w.write_pod(e.sep_rupture_timer_s);
            w.write_pod(e.ignitions_remaining);
        }

        uint32_t nexec = static_cast<uint32_t>(v.executed_stage_events.size());
        w.write_pod(nexec);
        for (int32_t se : v.executed_stage_events) w.write_pod(se);

        w.write_pod(v.thermal_state);
        w.write_pod(v.aero_overload_timer_s);
        w.write_pod(v.battery_energy_j);
        w.write_prng(v.rng_imu);
        w.write_prng(v.rng_aux);
        w.write_vec3(v.gyro_bias_b);
        w.write_vec3(v.accel_bias_b);
        w.write_vec3(v.last_non_grav_accel_b);
        w.write_pod(v.last_thrust_n);
        w.write_pod(v.last_isp_s);
        w.write_pod(v.last_mach);
        w.write_pod(v.last_q_pa);
        w.write_pod(v.last_aoa_rad);
        w.write_pod(v.failure_flags);
        w.write_pod(v.warning_flags);

        uint32_t fc_tot = v.fc ? v.fc->total_overruns() : 0u;
        uint32_t fc_con = v.fc ? v.fc->consecutive_overruns() : 0u;
        double fc_reb = v.fc ? v.fc->reboot_timer_s() : 0.0;
        bool fc_oom = v.fc ? v.fc->oom_faulted() : false;
        w.write_pod(fc_tot);
        w.write_pod(fc_con);
        w.write_pod(fc_reb);
        w.write_bool(fc_oom);
    }

    out_bytes = std::move(w.buf);
    return true;
}

std::unique_ptr<SimContext> deserialize_sim_context(const uint8_t* bytes, size_t len) {
    if (!bytes || len < 16) return nullptr;
    BinReader r(bytes, len);

    uint32_t magic = 0, version = 0;
    if (!r.read_pod(magic) || !r.read_pod(version)) return nullptr;
    if (magic != kMagic || version != kVersion) return nullptr;

    auto ctx = std::make_unique<SimContext>();
    if (!r.read_pod(ctx->rng_seed) ||
        !r.read_str(ctx->config_json) ||
        !r.read_pod(ctx->base_dt_tick) ||
        !r.read_pod(ctx->celestial_dt_c) ||
        !r.read_pod(ctx->tick_count) ||
        !r.read_bool(ctx->segment_initialized) ||
        !r.read_pod(ctx->next_vessel_id)) {
        return nullptr;
    }

    double cel_t = 0.0;
    uint32_t nb = 0;
    if (!r.read_pod(cel_t) || !r.read_pod(nb)) return nullptr;
    ctx->celestial.set_sim_time(cel_t);

    for (uint32_t i = 0; i < nb; ++i) {
        CelestialBody b;
        if (!r.read_pod(b.id) || !r.read_str(b.name) ||
            !r.read_pod(b.mass_kg) || !r.read_pod(b.mu) ||
            !r.read_pod(b.radius_eq_m) || !r.read_pod(b.j2) ||
            !r.read_pod(b.rot_rate_rad_s) || !r.read_pod(b.ra0_rad) ||
            !r.read_pod(b.dec0_rad) || !r.read_pod(b.w0_rad) ||
            !r.read_vec3(b.spin_axis) || !r.read_vec3(b.pos) || !r.read_vec3(b.vel)) {
            return nullptr;
        }
        uint32_t nl = 0;
        if (!r.read_bool(b.atmosphere.enabled) ||
            !r.read_pod(b.atmosphere.molar_mass_kg_mol) ||
            !r.read_pod(b.atmosphere.gamma) ||
            !r.read_pod(b.atmosphere.p0_pa) ||
            !r.read_pod(b.atmosphere.t0_k) ||
            !r.read_pod(b.atmosphere.h_max_m) ||
            !r.read_pod(b.atmosphere.sutton_graves_k) ||
            !r.read_pod(nl)) {
            return nullptr;
        }
        b.atmosphere.layers.resize(nl);
        for (uint32_t l = 0; l < nl; ++l) {
            if (!r.read_pod(b.atmosphere.layers[l])) return nullptr;
        }
        ctx->celestial.add_body(std::move(b));
    }

    EphemerisSegment seg{};
    uint32_t nseg = 0;
    if (!r.read_pod(seg.t0) || !r.read_pod(seg.dt) || !r.read_pod(nseg)) return nullptr;
    seg.pos0.resize(nseg);
    seg.vel0.resize(nseg);
    seg.pos1.resize(nseg);
    seg.vel1.resize(nseg);
    for (uint32_t i = 0; i < nseg; ++i) {
        if (!r.read_vec3(seg.pos0[i]) || !r.read_vec3(seg.vel0[i]) ||
            !r.read_vec3(seg.pos1[i]) || !r.read_vec3(seg.vel1[i])) {
            return nullptr;
        }
    }
    ctx->celestial.set_last_segment(seg);

    uint32_t nv = 0;
    if (!r.read_pod(nv)) return nullptr;
    for (uint32_t vi = 0; vi < nv; ++vi) {
        uint64_t vid = 0;
        std::string sch_json, lua_src;
        bool has_script = false;
        uint32_t anchor_id = 0;
        if (!r.read_pod(vid) || !r.read_str(sch_json) || !r.read_str(lua_src) ||
            !r.read_bool(has_script) || !r.read_pod(anchor_id)) {
            return nullptr;
        }

        auto val = validate_craft_schematic(sch_json);
        if (!val.valid) return nullptr;

        sim_spawn_t dummy_spawn{};
        dummy_spawn.anchor_body_id = anchor_id;
        dummy_spawn.use_cartesian = 1;
        dummy_spawn.att_q = {1.0, 0.0, 0.0, 0.0};

        auto v = std::make_unique<Vessel>();
        if (!v->initialize(vid, ctx->rng_seed, sch_json, val.schematic, dummy_spawn, ctx->celestial, nullptr)) {
            return nullptr;
        }
        if (has_script && !lua_src.empty()) {
            if (v->load_script(lua_src, nullptr) != SIM_OK) return nullptr;
        }

        if (!r.read_vec3(v->rel_pos) || !r.read_vec3(v->rel_vel) ||
            !r.read_quat(v->att_q) || !r.read_vec3(v->omega_b) ||
            !r.read_pod(v->met_s) || !r.read_pod(v->stage_index) ||
            !r.read_bool(v->on_pad) || !r.read_pod(v->pad_alt_m) ||
            !r.read_bool(v->lifted_off)) {
            return nullptr;
        }

        uint32_t nn = 0;
        if (!r.read_pod(nn) || nn != v->node_active.size()) return nullptr;
        for (uint32_t i = 0; i < nn; ++i) {
            bool act = false;
            if (!r.read_bool(act) || !r.read_pod(v->tank_prop_kg[i])) return nullptr;
            v->node_active[i] = act;
        }

        uint32_t ne = 0;
        if (!r.read_pod(ne) || ne != v->engines.size()) return nullptr;
        for (uint32_t i = 0; i < ne; ++i) {
            auto& e = v->engines[i];
            if (!r.read_bool(e.ignited) || !r.read_bool(e.ruptured) ||
                !r.read_pod(e.throttle) || !r.read_pod(e.gimbal_pitch_rad) ||
                !r.read_pod(e.gimbal_yaw_rad) || !r.read_pod(e.sep_rupture_timer_s) ||
                !r.read_pod(e.ignitions_remaining)) {
                return nullptr;
            }
        }

        uint32_t nexec = 0;
        if (!r.read_pod(nexec)) return nullptr;
        v->executed_stage_events.resize(nexec);
        for (uint32_t i = 0; i < nexec; ++i) {
            if (!r.read_pod(v->executed_stage_events[i])) return nullptr;
        }

        uint32_t fc_tot = 0, fc_con = 0;
        double fc_reb = 0.0;
        bool fc_oom = false;
        if (!r.read_pod(v->thermal_state) ||
            !r.read_pod(v->aero_overload_timer_s) ||
            !r.read_pod(v->battery_energy_j) ||
            !r.read_prng(v->rng_imu) ||
            !r.read_prng(v->rng_aux) ||
            !r.read_vec3(v->gyro_bias_b) ||
            !r.read_vec3(v->accel_bias_b) ||
            !r.read_vec3(v->last_non_grav_accel_b) ||
            !r.read_pod(v->last_thrust_n) ||
            !r.read_pod(v->last_isp_s) ||
            !r.read_pod(v->last_mach) ||
            !r.read_pod(v->last_q_pa) ||
            !r.read_pod(v->last_aoa_rad) ||
            !r.read_pod(v->failure_flags) ||
            !r.read_pod(v->warning_flags) ||
            !r.read_pod(fc_tot) ||
            !r.read_pod(fc_con) ||
            !r.read_pod(fc_reb) ||
            !r.read_bool(fc_oom)) {
            return nullptr;
        }
        if (v->fc) {
            v->fc->restore_counters(fc_tot, fc_con, fc_reb, fc_oom);
        }
        v->recompute_mass_properties();
        ctx->vessels.push_back(std::move(v));
    }

    return ctx;
}

} // namespace oberth
