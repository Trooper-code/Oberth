#include "vessel.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace oberth {

namespace {

// Compute anchor-only direct gravity + J2 (no ephemeris lookup needed!)
inline Vec3 compute_anchor_gravity(const CelestialBody& anchor, double t, const Vec3& rel_pos) {
    const double r2 = rel_pos.norm_sq();
    if (r2 <= 1.0) return {0.0, 0.0, 0.0};
    const double inv_r = 1.0 / std::sqrt(r2);
    const double inv_r3 = inv_r * inv_r * inv_r;
    Vec3 total = rel_pos * (-anchor.mu * inv_r3);
    if (anchor.j2 != 0.0) {
        total += CelestialSystem::j2_acceleration_inertial(anchor, t, rel_pos);
    }
    return total;
}

// Compute tidal gravity from all non-anchor bodies j != anchor (evaluated once per 0.02 s substep)
Vec3 compute_tidal_gravity(
    const CelestialSystem& celestial,
    uint32_t anchor_idx,
    double t,
    const Vec3& rel_pos,
    bool use_segment) {

    const auto& bodies = celestial.bodies();
    const size_t n = bodies.size();
    if (n <= 1 || anchor_idx >= n) return {0.0, 0.0, 0.0};

    Vec3 anchor_pos{}, anchor_vel{};
    if (use_segment && celestial.last_segment().dt > 0.0) {
        celestial.interpolate_body(anchor_idx, t, anchor_pos, anchor_vel);
    } else {
        anchor_pos = bodies[anchor_idx].pos;
    }

    Vec3 total{0.0, 0.0, 0.0};
    for (size_t j = 0; j < n; ++j) {
        if (j == anchor_idx) continue;
        Vec3 bpos{}, bvel{};
        if (use_segment && celestial.last_segment().dt > 0.0) {
            celestial.interpolate_body(j, t, bpos, bvel);
        } else {
            bpos = bodies[j].pos;
        }
        const Vec3 d_anchor = anchor_pos - bpos;
        const Vec3 d_vessel = d_anchor + rel_pos;

        const double ra2 = d_anchor.norm_sq();
        const double rv2 = d_vessel.norm_sq();
        if (ra2 > 1.0 && rv2 > 1.0) {
            const double inv_ra = 1.0 / std::sqrt(ra2);
            const double inv_rv = 1.0 / std::sqrt(rv2);
            const double inv_ra3 = inv_ra * inv_ra * inv_ra;
            const double inv_rv3 = inv_rv * inv_rv * inv_rv;
            total += (d_anchor * inv_ra3 - d_vessel * inv_rv3) * bodies[j].mu;
            if (bodies[j].j2 != 0.0) {
                total += CelestialSystem::j2_acceleration_inertial(bodies[j], t, d_vessel);
            }
        }
    }
    return total;
}

// Helper: compute anchor-relative gravitational acceleration (direct anchor + tidal N-body + J2)
Vec3 compute_relative_gravity(
    const CelestialSystem& celestial,
    uint32_t anchor_idx,
    double t,
    const Vec3& rel_pos,
    bool use_segment) {

    const auto& bodies = celestial.bodies();
    if (anchor_idx >= bodies.size()) return {};
    return compute_anchor_gravity(bodies[anchor_idx], t, rel_pos)
         + compute_tidal_gravity(celestial, anchor_idx, t, rel_pos, use_segment);
}

inline Vec3 euler_omega_dot(const Vec3& I, const Vec3& omega, const Vec3& torque) {
    return {
        (torque.x - (I.z - I.y) * omega.y * omega.z) / I.x,
        (torque.y - (I.x - I.z) * omega.z * omega.x) / I.y,
        (torque.z - (I.y - I.x) * omega.x * omega.y) / I.z
    };
}

} // namespace

bool Vessel::initialize(
    uint64_t vessel_id,
    uint64_t campaign_seed,
    const std::string& raw_schematic_json,
    const CraftSchematic& validated_craft,
    const sim_spawn_t& spawn,
    const CelestialSystem& celestial,
    std::string* out_error) {

    if (celestial.bodies().empty() || spawn.anchor_body_id >= celestial.bodies().size()) {
        if (out_error) *out_error = "Invalid anchor_body_id in spawn configuration";
        return false;
    }

    id = vessel_id;
    schematic_json = raw_schematic_json;
    craft = validated_craft;
    anchor_body_id = spawn.anchor_body_id;
    met_s = 0.0;
    stage_index = 0;
    failure_flags = SIM_FAIL_NONE;
    warning_flags = SIM_WARN_NONE;
    aero_overload_timer_s = 0.0;
    stage_sep_event_flag = false;

    const size_t n = craft.nodes.size();
    node_active.assign(n, true);
    tank_prop_kg.assign(n, 0.0);
    tank_node_indices.clear();
    engines.clear();
    executed_stage_events.clear();

    SandboxConfig sb_cfg;
    sb_cfg.vessel_id = vessel_id;
    sb_cfg.ram_bytes = 2048 * 1024;
    sb_cfg.max_insns_per_tick = 50000;
    sb_cfg.tick_hz = 50;

    battery_capacity_j = 0.0;
    thermal_state = ThermalState{};
    thermal_cfg = ThermalConfig{};

    for (size_t i = 0; i < n; ++i) {
        const auto& node = craft.nodes[i];
        if (node.type == NodeType::PropellantTank) {
            tank_prop_kg[i] = node.propellant_mass_kg;
            tank_node_indices.push_back(i);
            sb_cfg.tank_ids.push_back(node.id);
        } else if (node.type == NodeType::Engine) {
            EngineRuntimeState ers;
            ers.node_idx = i;
            ers.id = node.id;
            ers.ignitions_remaining = node.ignitions_remaining;
            engines.push_back(ers);
            sb_cfg.engine_ids.push_back(node.id);
        } else if (node.type == NodeType::Avionics) {
            sb_cfg.tick_hz = std::clamp(node.tick_hz, 50, 100);
            sb_cfg.ram_bytes = static_cast<size_t>(std::max(256, node.ram_kb)) * 1024ULL;
            sb_cfg.max_insns_per_tick = std::max(1000, node.max_insns_per_tick);
            fc_tick_hz = sb_cfg.tick_hz;
        } else if (node.type == NodeType::Battery) {
            battery_capacity_j += node.capacity_wh * 3600.0;
        } else if (node.type == NodeType::Fairing || node.type == NodeType::HeatShield) {
            thermal_cfg.nose_radius_m = std::max(0.05, node.nose_radius_m);
            thermal_cfg.shield_area_m2 = 0.25 * constants::PI * node.diameter_m * node.diameter_m;
            thermal_cfg.t_fail_k = std::max(600.0, node.max_temp_k);
            thermal_cfg.q_star_j_kg = node.q_star_j_kg;
            thermal_state.ablator_mass_kg += node.ablator_mass_kg;
        }
    }
    battery_energy_j = battery_capacity_j;

    const auto& anchor = celestial.bodies()[anchor_body_id];
    if (anchor.atmosphere.enabled) {
        thermal_cfg.sutton_graves_k = anchor.atmosphere.sutton_graves_k;
        thermal_state.wall_temp_k = anchor.atmosphere.t0_k;
        thermal_state.substrate_temp_k = anchor.atmosphere.t0_k;
    }

    recompute_mass_properties();

    // Initial position, velocity, attitude
    if (spawn.use_cartesian != 0) {
        rel_pos = {spawn.rel_pos.x, spawn.rel_pos.y, spawn.rel_pos.z};
        rel_vel = {spawn.rel_vel.x, spawn.rel_vel.y, spawn.rel_vel.z};
        att_q = Quat{spawn.att_q.w, spawn.att_q.x, spawn.att_q.y, spawn.att_q.z}.normalized();
        omega_b = {spawn.omega_b.x, spawn.omega_b.y, spawn.omega_b.z};
        on_pad = false;
        lifted_off = true;
    } else {
        const double lat = spawn.launch_lat_rad;
        const double lon = spawn.launch_lon_rad;
        const double r_surf = anchor.radius_eq_m + std::max(0.0, spawn.launch_alt_m);
        const Vec3 up_b{
            std::cos(lat) * std::cos(lon),
            std::cos(lat) * std::sin(lon),
            std::sin(lat)
        };
        const Mat3 r_i2b = CelestialSystem::inertial_to_body_fixed(anchor, celestial.sim_time());
        const Vec3 up_i = r_i2b.mul_transpose(up_b).normalized();
        Vec3 east_i = anchor.spin_axis.cross(up_i);
        if (east_i.norm_sq() < 1e-12) {
            east_i = Vec3{0.0, 1.0, 0.0};
        } else {
            east_i = east_i.normalized();
        }
        const Vec3 north_i = up_i.cross(east_i).normalized();
        const double az = spawn.launch_azimuth_rad;
        const Vec3 horiz_i = (north_i * std::cos(az) + east_i * std::sin(az)).normalized();
        const Vec3 pitch_axis_i = up_i.cross(horiz_i).normalized();

        // Body +X = Up (nose), Body +Y = Launch Azimuth (East), Body +Z = Pitch axis (South)
        att_q = Quat::from_basis(up_i, horiz_i, pitch_axis_i);
        rel_pos = up_i * r_surf;
        rel_vel = (anchor.spin_axis * anchor.rot_rate_rad_s).cross(rel_pos);
        omega_b = {0.0, 0.0, 0.0};
        on_pad = true;
        pad_alt_m = std::max(0.0, spawn.launch_alt_m);
        lifted_off = false;
    }

    // Seed deterministic sensor PRNG streams
    rng_imu = Xoshiro256SS::from_stream(campaign_seed, vessel_id, 1ULL);
    rng_aux = Xoshiro256SS::from_stream(campaign_seed, vessel_id, 2ULL);
    gyro_bias_b = {0.0, 0.0, 0.0};
    accel_bias_b = {0.0, 0.0, 0.0};

    // Preallocate reusable sensor tank vector, RK4 scratch buffers & telemetry ring buffer
    sensor_buf.tanks.resize(tank_node_indices.size());
    for (size_t k = 0; k < tank_node_indices.size(); ++k) {
        sensor_buf.tanks[k].id = craft.nodes[tank_node_indices[k]].id;
    }
    rk4_prop_tmp.assign(n, 0.0);
    rk4_dm1.assign(n, 0.0);
    rk4_dm2.assign(n, 0.0);
    rk4_dm3.assign(n, 0.0);
    rk4_dm4.assign(n, 0.0);
    cmd_buf.engines_by_idx.resize(engines.size());
    telem_ring.resize(kMaxTelemFrames);
    telem_head = 0;
    telem_count = 0;

    fc = std::make_unique<LuaFlightComputer>(sb_cfg);
    fc_has_script = false;
    return true;
}

int32_t Vessel::load_script(const std::string& lua_src, std::string* out_error) {
    if (!fc) return SIM_ERR_INTERNAL;
    int32_t rc = fc->load_script(lua_src, out_error);
    if (rc == SIM_OK) {
        lua_source = lua_src;
        fc_has_script = true;
    } else if (rc == SIM_ERR_LUA_OOM) {
        failure_flags |= SIM_FAIL_FC_OOM;
    }
    return rc;
}

void Vessel::recompute_mass_properties() {
    compute_mass_and_oml(
        craft, node_active, tank_prop_kg,
        total_mass_kg, x_cm_m, inertia_diag, aero_cfg);

    dry_mass_sum_kg = 0.0;
    dry_weighted_x_kg_m = 0.0;
    total_power_draw_w = 0.0;
    has_star_tracker = false;
    has_barometer = false;
    radar_max_m = 0.0;
    double sigma_arw = 2.0e-4;
    double sigma_bg = 5.0e-5;
    double sigma_vrw = 3.0e-3;
    double sigma_ba = 1.0e-3;

    for (size_t i = 0; i < craft.nodes.size(); ++i) {
        if (!node_active[i]) continue;
        const auto& node = craft.nodes[i];
        dry_mass_sum_kg += node.dry_mass_kg;
        dry_weighted_x_kg_m += node.dry_mass_kg * node.axial_pos_m;
        total_power_draw_w += node.power_draw_w;
        if (node.type == NodeType::SensorSuite) {
            if (node.imu_grade == "navigation") {
                sigma_arw = 2.0e-5;
                sigma_bg = 5.0e-6;
                sigma_vrw = 3.0e-4;
                sigma_ba = 1.0e-4;
            }
            has_star_tracker = has_star_tracker || node.has_star_tracker;
            has_barometer = has_barometer || node.has_barometer;
            radar_max_m = std::max(radar_max_m, node.radar_altimeter_range_m);
        }
    }

    const double dt = 1.0 / static_cast<double>(std::max(1, fc_tick_hz));
    const double tau_g = 300.0;
    imu_decay = std::exp(-dt / tau_g);
    const double gm_scale = std::sqrt(std::max(0.0, 1.0 - imu_decay * imu_decay));
    imu_bg_step = sigma_bg * gm_scale;
    imu_ba_step = sigma_ba * gm_scale;
    const double inv_sqrt_dt = 1.0 / std::sqrt(dt);
    imu_gyro_white = sigma_arw * inv_sqrt_dt;
    imu_accel_white = sigma_vrw * inv_sqrt_dt;
}

void Vessel::update_dynamic_inertia_fast() {
    double total_m = dry_mass_sum_kg;
    double wx = dry_weighted_x_kg_m;
    for (size_t ti : tank_node_indices) {
        if (!node_active[ti]) continue;
        const double mp = tank_prop_kg[ti];
        total_m += mp;
        wx += mp * craft.nodes[ti].axial_pos_m;
    }
    if (total_m <= 1e-6) {
        total_mass_kg = 1.0;
        x_cm_m = 0.0;
        inertia_diag = {1.0, 1.0, 1.0};
        return;
    }
    const double xcm = wx / total_m;
    double ixx = 0.0, iyy = 0.0;
    const size_t n = craft.nodes.size();
    for (size_t i = 0; i < n; ++i) {
        if (!node_active[i]) continue;
        const auto& node = craft.nodes[i];
        double m = node.dry_mass_kg;
        if (node.type == NodeType::PropellantTank) {
            m += tank_prop_kg[i];
        }
        if (m <= 0.0) continue;
        const double r = 0.5 * std::max(0.2, node.diameter_m);
        const double l = std::max(0.2, node.length_m);
        const double dx = node.axial_pos_m - xcm;
        ixx += 0.5 * m * r * r;
        iyy += m * (0.25 * r * r + (1.0 / 12.0) * l * l + dx * dx);
    }
    total_mass_kg = total_m;
    x_cm_m = xcm;
    inertia_diag = {std::max(1.0, ixx), std::max(1.0, iyy), std::max(1.0, iyy)};
}

void Vessel::execute_stage_event(int32_t st_idx) {
    if (std::find(executed_stage_events.begin(), executed_stage_events.end(), st_idx) != executed_stage_events.end()) {
        return;
    }
    const StageEvent* ev = nullptr;
    for (const auto& se : craft.staging) {
        if (se.index == st_idx) {
            ev = &se;
            break;
        }
    }
    if (ev == nullptr) return;
    executed_stage_events.push_back(st_idx);
    if (static_cast<uint32_t>(st_idx + 1) > stage_index) {
        stage_index = static_cast<uint32_t>(st_idx + 1);
    }

    for (const auto& act : ev->actions) {
        if (act.node_idx >= craft.nodes.size() || !node_active[act.node_idx]) continue;
        if (act.op == "ignite") {
            for (auto& eng : engines) {
                if (eng.node_idx == act.node_idx && !eng.ruptured) {
                    if (eng.ignitions_remaining != 0) {
                        if (!eng.ignited && eng.ignitions_remaining > 0) {
                            eng.ignitions_remaining--;
                        }
                        eng.ignited = true;
                        if (eng.throttle < craft.nodes[eng.node_idx].engine_spec.min_throttle) {
                            eng.throttle = 1.0;
                        }
                    }
                }
            }
        } else if (act.op == "shutdown") {
            for (auto& eng : engines) {
                if (eng.node_idx == act.node_idx) {
                    eng.ignited = false;
                    eng.throttle = 0.0;
                }
            }
        } else if (act.op == "jettison") {
            node_active[act.node_idx] = false;
            recompute_mass_properties();
        } else if (act.op == "separate" || act.op == "deploy") {
            const int32_t dec_stage = craft.nodes[act.node_idx].stage;
            const double sep_imp = craft.nodes[act.node_idx].separation_impulse_ns;
            // Drop decoupler and all nodes from stages <= decoupler.stage
            // (preserving payload / upper stages strictly above dec_stage)
            bool any_above = false;
            for (size_t i = 0; i < craft.nodes.size(); ++i) {
                if (node_active[i] && craft.nodes[i].stage > dec_stage) {
                    any_above = true;
                    break;
                }
            }
            if (any_above) {
                for (size_t i = 0; i < craft.nodes.size(); ++i) {
                    if (craft.nodes[i].stage <= dec_stage) {
                        node_active[i] = false;
                        tank_prop_kg[i] = 0.0;
                    }
                }
                for (auto& eng : engines) {
                    if (!node_active[eng.node_idx]) {
                        eng.ignited = false;
                        eng.throttle = 0.0;
                    }
                }
                recompute_mass_properties();
                if (sep_imp > 0.0 && total_mass_kg > 1.0) {
                    const Vec3 nose_i = att_q.rotate(Vec3{1.0, 0.0, 0.0});
                    rel_vel += nose_i * (sep_imp / total_mass_kg);
                }
                stage_sep_event_flag = true;
            }
        }
    }
}

void Vessel::populate_sensors(const CelestialSystem& celestial, double t_now, bool use_segment) {
    const auto& anchor = celestial.bodies()[anchor_body_id];

    // First-order Gauss-Markov bias drift using precomputed constants
    gyro_bias_b.x = imu_decay * gyro_bias_b.x + imu_bg_step * rng_imu.next_normal();
    gyro_bias_b.y = imu_decay * gyro_bias_b.y + imu_bg_step * rng_imu.next_normal();
    gyro_bias_b.z = imu_decay * gyro_bias_b.z + imu_bg_step * rng_imu.next_normal();

    accel_bias_b.x = imu_decay * accel_bias_b.x + imu_ba_step * rng_imu.next_normal();
    accel_bias_b.y = imu_decay * accel_bias_b.y + imu_ba_step * rng_imu.next_normal();
    accel_bias_b.z = imu_decay * accel_bias_b.z + imu_ba_step * rng_imu.next_normal();

    sensor_buf.met_s = met_s;
    sensor_buf.imu_gyro_b = {
        omega_b.x + gyro_bias_b.x + imu_gyro_white * rng_imu.next_normal(),
        omega_b.y + gyro_bias_b.y + imu_gyro_white * rng_imu.next_normal(),
        omega_b.z + gyro_bias_b.z + imu_gyro_white * rng_imu.next_normal()
    };
    sensor_buf.imu_accel_b = {
        last_non_grav_accel_b.x + accel_bias_b.x + imu_accel_white * rng_imu.next_normal(),
        last_non_grav_accel_b.y + accel_bias_b.y + imu_accel_white * rng_imu.next_normal(),
        last_non_grav_accel_b.z + accel_bias_b.z + imu_accel_white * rng_imu.next_normal()
    };

    const double r_mag = rel_pos.norm();
    const double alt_m = r_mag - anchor.radius_eq_m;
    const AtmoSample atmo = evaluate_atmosphere(anchor.atmosphere, alt_m);

    // Barometer (docs/PHYSICS_SPEC.md § 6.3)
    if (has_barometer && atmo.in_atmosphere) {
        const double sin_a = std::sin(last_aoa_rad);
        const double p_leak = 0.02 * last_q_pa * sin_a * sin_a;
        const double p_noise = (0.001 * atmo.pressure_pa + 0.5) * rng_aux.next_normal();
        sensor_buf.baro_pa = std::max(0.1, atmo.pressure_pa + p_leak + p_noise);
    } else {
        sensor_buf.baro_pa = 0.0;
    }

    // Star tracker (docs/PHYSICS_SPEC.md § 6.2)
    const bool st_ok = has_star_tracker && (atmo.pressure_pa <= 10.0) && (omega_b.norm_sq() <= 0.0064);
    sensor_buf.star_tracker_valid = st_ok;
    if (st_ok) {
        const double sig_st = 2.4240684e-4; // 50 arcsec
        const Vec3 err{
            sig_st * rng_aux.next_normal(),
            sig_st * rng_aux.next_normal(),
            sig_st * rng_aux.next_normal()
        };
        const Quat dq = Quat{1.0, 0.5 * err.x, 0.5 * err.y, 0.5 * err.z}.normalized();
        sensor_buf.star_tracker_q = (att_q * dq).normalized();
    } else {
        sensor_buf.star_tracker_q = {1.0, 0.0, 0.0, 0.0};
    }

    // Radar altimeter (docs/PHYSICS_SPEC.md § 6.3)
    sensor_buf.radar_alt_valid = false;
    sensor_buf.radar_alt_m = 0.0;
    if (radar_max_m > 0.0 && alt_m >= 0.0 && alt_m <= radar_max_m && r_mag > 1.0) {
        const Vec3 up_i = rel_pos / r_mag;
        const Vec3 nose_i = att_q.rotate(Vec3{1.0, 0.0, 0.0});
        const double cos_tilt = std::abs(nose_i.dot(up_i));
        if (cos_tilt > 0.819152 && (alt_m / cos_tilt) <= radar_max_m) {
            const double sig_h = 0.5 + 0.002 * alt_m;
            sensor_buf.radar_alt_valid = true;
            sensor_buf.radar_alt_m = std::max(0.0, alt_m + sig_h * rng_aux.next_normal());
        }
    }

    // Tank sensors
    for (size_t k = 0; k < tank_node_indices.size(); ++k) {
        const size_t ni = tank_node_indices[k];
        const auto& tn = craft.nodes[ni];
        const double cur_m = node_active[ni] ? tank_prop_kg[ni] : 0.0;
        sensor_buf.tanks[k].mass_kg = cur_m;
        sensor_buf.tanks[k].fill_fraction = (tn.propellant_mass_kg > 0.0) ? (cur_m / tn.propellant_mass_kg) : 0.0;
        sensor_buf.tanks[k].pressure_pa = node_active[ni] ? tn.operating_pressure_pa : 0.0;
    }

    // Thermal & power
    sensor_buf.thermal_wall_temp_k = thermal_state.wall_temp_k;
    sensor_buf.thermal_ablator_frac = (thermal_state.ablator_mass_kg > 0.0) ? 1.0 : 0.0;
    sensor_buf.battery_soc = (battery_capacity_j > 0.0) ? std::clamp(battery_energy_j / battery_capacity_j, 0.0, 1.0) : 1.0;
    sensor_buf.bus_voltage_v = 24.0 + 4.0 * sensor_buf.battery_soc;
    sensor_buf.solar_draw_w = 0.0;
    sensor_buf.has_uplink_msg = false;

    (void)t_now;
    (void)use_segment;
}

void Vessel::evaluate_forces_and_torques(
    const CelestialSystem& celestial,
    double t,
    const Vec3& rel_pos_eval,
    const Vec3& rel_vel_eval,
    const Quat& att_eval,
    const Vec3& omega_eval,
    const std::vector<double>& prop_eval,
    const Vec3& tidal_grav_i,
    Vec3& out_accel_rel_i,
    Vec3& out_non_grav_accel_b,
    Vec3& out_torque_b,
    std::vector<double>& out_prop_rates,
    double& out_thrust_n,
    double& out_isp_s,
    AeroResult& out_aero,
    AtmoSample& out_atmo,
    Vec3& out_v_rel_b,
    bool& out_flow_sep_warn,
    bool& out_flow_sep_rupture_zone) {

    const auto& anchor = celestial.bodies()[anchor_body_id];
    const Vec3 a_grav_rel = compute_anchor_gravity(anchor, t, rel_pos_eval) + tidal_grav_i;

    // Fast mass & CM update using cached dry mass sum + active tanks (zero OML recomputation during RK4)
    double mass_kg = dry_mass_sum_kg;
    double wx = dry_weighted_x_kg_m;
    for (size_t ti : tank_node_indices) {
        if (!node_active[ti]) continue;
        const double mp = prop_eval[ti];
        mass_kg += mp;
        wx += mp * craft.nodes[ti].axial_pos_m;
    }
    if (mass_kg < 1.0) mass_kg = 1.0;
    const double xcm = wx / mass_kg;

    const double alt_m = rel_pos_eval.norm() - anchor.radius_eq_m;
    out_atmo = evaluate_atmosphere(anchor.atmosphere, alt_m);

    Vec3 force_b{0.0, 0.0, 0.0};
    Vec3 torque_b{0.0, 0.0, 0.0};
    if (out_atmo.in_atmosphere) {
        const Vec3 v_atm_rel = (anchor.spin_axis * anchor.rot_rate_rad_s).cross(rel_pos_eval);
        const Vec3 v_air_i = rel_vel_eval - v_atm_rel;
        out_v_rel_b = att_eval.rotate_inv(v_air_i);
        out_aero = evaluate_aerodynamics(aero_cfg, out_atmo, out_v_rel_b, xcm);
        force_b = out_aero.force_b;
        torque_b = out_aero.torque_b;
    } else {
        out_v_rel_b = {0.0, 0.0, 0.0};
        out_aero = AeroResult{};
    }

    std::fill(out_prop_rates.begin(), out_prop_rates.end(), 0.0);
    out_thrust_n = 0.0;
    double total_mdot = 0.0;
    out_flow_sep_warn = false;
    out_flow_sep_rupture_zone = false;

    // Propulsion (engines)
    for (const auto& eng : engines) {
        if (!node_active[eng.node_idx] || !eng.ignited || eng.ruptured || eng.throttle <= 0.0) {
            continue;
        }
        const auto& enode = craft.nodes[eng.node_idx];
        const auto& preset = get_propellant_preset(enode.engine_spec.preset);

        // Verify connected propellant availability
        double fuel_avail = 0.0;
        for (size_t ti : enode.fuel_tank_indices) {
            if (node_active[ti]) fuel_avail += prop_eval[ti];
        }
        double ox_avail = 0.0;
        if (preset.is_bipropellant) {
            for (size_t ti : enode.ox_tank_indices) {
                if (node_active[ti]) ox_avail += prop_eval[ti];
            }
        }
        if (fuel_avail <= 1e-6 || (preset.is_bipropellant && ox_avail <= 1e-6)) {
            continue;
        }

        const EnginePerformance perf = evaluate_engine_cached(
            enode.engine_spec, eng.throttle, out_atmo.pressure_pa,
            enode.cached_exit_mach, enode.cached_pe_over_pc, enode.cached_ve_m_s);

        if (perf.flow_sep == FlowSepRegime::Warning) {
            out_flow_sep_warn = true;
        } else if (perf.flow_sep == FlowSepRegime::RuptureZone) {
            out_flow_sep_warn = true;
            out_flow_sep_rupture_zone = true;
        }

        const double F = perf.thrust_total_n;
        const double cp = std::cos(eng.gimbal_pitch_rad);
        const double sp = std::sin(eng.gimbal_pitch_rad);
        const double cy = std::cos(eng.gimbal_yaw_rad);
        const double sy = std::sin(eng.gimbal_yaw_rad);

        // Positive gimbal_pitch_rad produces positive +Z pitch torque (tail pushed -Y -> nose pitches toward +Y)
        // Positive gimbal_yaw_rad produces positive +Y yaw torque (tail pushed +Z -> nose yaws)
        const Vec3 f_eng_b{
            F * cp * cy,
            -F * sp,
            F * cp * sy
        };
        force_b += f_eng_b;

        const Vec3 r_eng{enode.axial_pos_m - xcm, 0.0, 0.0};
        torque_b += r_eng.cross(f_eng_b);

        // Multi-engine cluster differential roll control from RCS roll command
        if (enode.engine_spec.count > 1 && enode.mount_radius_m > 0.0 && enode.gimbal_range_rad > 0.0) {
            const double roll_arm = enode.mount_radius_m;
            const double max_roll_tau = F * std::sin(std::min(enode.gimbal_range_rad, 0.05)) * roll_arm;
            torque_b.x += cmd_buf.rcs_torque_b.x * max_roll_tau;
        }

        out_thrust_n += F;
        total_mdot += perf.mdot_total_kg_s;

        // Propellant drain rates
        if (preset.is_bipropellant) {
            const double mdot_f = perf.mdot_total_kg_s / (1.0 + preset.of_ratio);
            const double mdot_ox = perf.mdot_total_kg_s - mdot_f;
            const double inv_nf = 1.0 / static_cast<double>(enode.fuel_tank_indices.size());
            const double inv_no = 1.0 / static_cast<double>(enode.ox_tank_indices.size());
            for (size_t ti : enode.fuel_tank_indices) {
                if (node_active[ti] && prop_eval[ti] > 0.0) out_prop_rates[ti] -= mdot_f * inv_nf;
            }
            for (size_t ti : enode.ox_tank_indices) {
                if (node_active[ti] && prop_eval[ti] > 0.0) out_prop_rates[ti] -= mdot_ox * inv_no;
            }
        } else {
            const double inv_nf = 1.0 / static_cast<double>(enode.fuel_tank_indices.size());
            for (size_t ti : enode.fuel_tank_indices) {
                if (node_active[ti] && prop_eval[ti] > 0.0) out_prop_rates[ti] -= perf.mdot_total_kg_s * inv_nf;
            }
        }
    }

    // RCS thrusters (3-axis reaction control torque)
    const Vec3& rcs_cmd = cmd_buf.rcs_torque_b;
    if (std::abs(rcs_cmd.x) > 1e-6 || std::abs(rcs_cmd.y) > 1e-6 || std::abs(rcs_cmd.z) > 1e-6) {
        for (size_t i = 0; i < craft.nodes.size(); ++i) {
            if (!node_active[i] || craft.nodes[i].type != NodeType::RcsThruster) continue;
            const auto& rnode = craft.nodes[i];
            double prop_avail = 0.0;
            for (size_t ti : rnode.fuel_tank_indices) {
                if (node_active[ti]) prop_avail += prop_eval[ti];
            }
            if (prop_avail <= 1e-6) continue;

            const double f_ax = rnode.thrust_per_axis_n;
            const double lever_trans = std::max(0.5, std::abs(rnode.axial_pos_m - xcm));
            const double lever_roll = std::max(0.2, rnode.arm_radius_m);

            torque_b.x += rcs_cmd.x * (2.0 * f_ax * lever_roll);
            torque_b.y += rcs_cmd.y * (f_ax * lever_trans);
            torque_b.z += rcs_cmd.z * (f_ax * lever_trans);

            // Monopropellant N2H4 Isp ~ 225 s
            const double duty = std::abs(rcs_cmd.x) + std::abs(rcs_cmd.y) + std::abs(rcs_cmd.z);
            const double mdot_rcs = (duty * f_ax) / (225.0 * constants::g0);
            const double inv_n = 1.0 / static_cast<double>(rnode.fuel_tank_indices.size());
            for (size_t ti : rnode.fuel_tank_indices) {
                if (node_active[ti] && prop_eval[ti] > 0.0) out_prop_rates[ti] -= mdot_rcs * inv_n;
            }
        }
    }

    // Light aerodynamic damping to prevent numerical chatter in zero-fin rotation
    if (out_atmo.in_atmosphere) {
        const double damp = 0.02 * out_aero.dynamic_pressure_pa * aero_cfg.ref_area_m2;
        torque_b -= omega_eval * damp;
    }

    out_isp_s = (total_mdot > 1e-9) ? (out_thrust_n / (total_mdot * constants::g0)) : 0.0;
    out_non_grav_accel_b = force_b / mass_kg;
    const Vec3 a_non_grav_i = att_eval.rotate(out_non_grav_accel_b);
    out_accel_rel_i = a_grav_rel + a_non_grav_i;
    out_torque_b = torque_b;
}

void Vessel::step_rk4_substep(const CelestialSystem& celestial, double t_sub, double h, bool use_segment) {
    const size_t n = craft.nodes.size();
    auto& prop_tmp = rk4_prop_tmp;
    auto& dm1 = rk4_dm1;
    auto& dm2 = rk4_dm2;
    auto& dm3 = rk4_dm3;
    auto& dm4 = rk4_dm4;

    // Evaluate distant tidal gravity once at substep midpoint (varies < 1e-13 m/s^2 over 0.02 s)
    const Vec3 tidal_g = compute_tidal_gravity(celestial, anchor_body_id, t_sub + 0.5 * h, rel_pos, use_segment);

    Vec3 a1, ng1, tau1, vrb1;
    AeroResult aero1{};
    AtmoSample atmo1{};
    double th1 = 0.0, isp1 = 0.0;
    bool sep_w1 = false, sep_r1 = false;

    evaluate_forces_and_torques(
        celestial, t_sub, rel_pos, rel_vel, att_q, omega_b, tank_prop_kg, tidal_g,
        a1, ng1, tau1, dm1, th1, isp1, aero1, atmo1, vrb1, sep_w1, sep_r1);

    // Record start-of-substep diagnostics
    last_non_grav_accel_b = ng1;
    last_thrust_n = th1;
    last_isp_s = isp1;
    last_mach = aero1.mach;
    last_q_pa = aero1.dynamic_pressure_pa;
    last_aoa_rad = aero1.aoa_rad;

    // Handle launchpad hold-down (zero downward penetration while thrust < weight)
    const auto& anchor = celestial.bodies()[anchor_body_id];
    const double r_mag = rel_pos.norm();
    const Vec3 up_i = (r_mag > 1.0) ? (rel_pos / r_mag) : Vec3{1.0, 0.0, 0.0};
    if (on_pad) {
        const double radial_acc = a1.dot(up_i);
        if (radial_acc <= 0.05) {
            // Remain clamped on launchpad co-rotating with planet
            const Vec3 v_pad = (anchor.spin_axis * anchor.rot_rate_rad_s).cross(rel_pos);
            rel_pos += v_pad * h;
            rel_pos = rel_pos.normalized() * (anchor.radius_eq_m + pad_alt_m);
            rel_vel = (anchor.spin_axis * anchor.rot_rate_rad_s).cross(rel_pos);
            // Rotate pad attitude with planet spin
            const Quat dq_spin = Quat::from_axis_angle(anchor.spin_axis, anchor.rot_rate_rad_s * h);
            att_q = (dq_spin * att_q).normalized();
            omega_b = {0.0, 0.0, 0.0};
            // Still drain propellant if ignited on pad!
            for (size_t i = 0; i < n; ++i) {
                if (dm1[i] != 0.0) tank_prop_kg[i] = std::max(0.0, tank_prop_kg[i] + dm1[i] * h);
            }
            // Check Summerfield separation even on pad (e.g. static fire of vacuum engine at SL!)
            if (sep_w1) warning_flags |= SIM_WARN_FLOW_SEPARATION;
            for (auto& eng : engines) {
                if (node_active[eng.node_idx] && eng.ignited && !eng.ruptured && eng.throttle > 0.0) {
                    const auto& en = craft.nodes[eng.node_idx];
                    auto perf = evaluate_engine_cached(
                        en.engine_spec, eng.throttle, atmo1.pressure_pa,
                        en.cached_exit_mach, en.cached_pe_over_pc, en.cached_ve_m_s);
                    if (perf.flow_sep == FlowSepRegime::RuptureZone) {
                        eng.sep_rupture_timer_s += h;
                        if (eng.sep_rupture_timer_s > 0.25) {
                            eng.ruptured = true;
                            eng.ignited = false;
                            eng.throttle = 0.0;
                            failure_flags |= SIM_FAIL_NOZZLE_FLOW_SEPARATION;
                        }
                    } else {
                        eng.sep_rupture_timer_s = 0.0;
                    }
                }
            }
            update_dynamic_inertia_fast();
            return;
        } else {
            on_pad = false;
            lifted_off = true;
        }
    }

    // Inject random lateral disturbance torque during flow-separation warning zone
    if (sep_w1) {
        warning_flags |= SIM_WARN_FLOW_SEPARATION;
        const double sigma_tau = 0.04 * th1 * 1.2;
        tau1.y += sigma_tau * rng_aux.next_normal();
        tau1.z += sigma_tau * rng_aux.next_normal();
    }

    const Vec3 k1_r = rel_vel;
    const Vec3 k1_v = a1;
    const Quat k1_q = att_q.derivative(omega_b);
    const Vec3 k1_w = euler_omega_dot(inertia_diag, omega_b, tau1);

    auto add_q = [](const Quat& a, const Quat& b, double s) -> Quat {
        return Quat{a.w + b.w * s, a.x + b.x * s, a.y + b.y * s, a.z + b.z * s}.normalized();
    };

    // Stage 2 (midpoint)
    for (size_t i = 0; i < n; ++i) prop_tmp[i] = std::max(0.0, tank_prop_kg[i] + 0.5 * h * dm1[i]);
    Vec3 a2, ng2, tau2, vrb2;
    AeroResult aero2{}; AtmoSample atmo2{}; double th2 = 0.0, isp2 = 0.0; bool sw2 = false, sr2 = false;
    const Vec3 r2 = rel_pos + k1_r * (0.5 * h);
    const Vec3 v2 = rel_vel + k1_v * (0.5 * h);
    const Quat q2 = add_q(att_q, k1_q, 0.5 * h);
    const Vec3 w2 = omega_b + k1_w * (0.5 * h);
    evaluate_forces_and_torques(
        celestial, t_sub + 0.5 * h, r2, v2, q2, w2, prop_tmp, tidal_g,
        a2, ng2, tau2, dm2, th2, isp2, aero2, atmo2, vrb2, sw2, sr2);
    const Vec3 k2_r = v2;
    const Vec3 k2_v = a2;
    const Quat k2_q = q2.derivative(w2);
    const Vec3 k2_w = euler_omega_dot(inertia_diag, w2, tau2);

    // Stage 3 (midpoint)
    for (size_t i = 0; i < n; ++i) prop_tmp[i] = std::max(0.0, tank_prop_kg[i] + 0.5 * h * dm2[i]);
    Vec3 a3, ng3, tau3, vrb3;
    AeroResult aero3{}; AtmoSample atmo3{}; double th3 = 0.0, isp3 = 0.0; bool sw3 = false, sr3 = false;
    const Vec3 r3 = rel_pos + k2_r * (0.5 * h);
    const Vec3 v3 = rel_vel + k2_v * (0.5 * h);
    const Quat q3 = add_q(att_q, k2_q, 0.5 * h);
    const Vec3 w3 = omega_b + k2_w * (0.5 * h);
    evaluate_forces_and_torques(
        celestial, t_sub + 0.5 * h, r3, v3, q3, w3, prop_tmp, tidal_g,
        a3, ng3, tau3, dm3, th3, isp3, aero3, atmo3, vrb3, sw3, sr3);
    const Vec3 k3_r = v3;
    const Vec3 k3_v = a3;
    const Quat k3_q = q3.derivative(w3);
    const Vec3 k3_w = euler_omega_dot(inertia_diag, w3, tau3);

    // Stage 4 (endpoint)
    for (size_t i = 0; i < n; ++i) prop_tmp[i] = std::max(0.0, tank_prop_kg[i] + h * dm3[i]);
    Vec3 a4, ng4, tau4, vrb4;
    AeroResult aero4{}; AtmoSample atmo4{}; double th4 = 0.0, isp4 = 0.0; bool sw4 = false, sr4 = false;
    const Vec3 r4 = rel_pos + k3_r * h;
    const Vec3 v4 = rel_vel + k3_v * h;
    const Quat q4 = add_q(att_q, k3_q, h);
    const Vec3 w4 = omega_b + k3_w * h;
    evaluate_forces_and_torques(
        celestial, t_sub + h, r4, v4, q4, w4, prop_tmp, tidal_g,
        a4, ng4, tau4, dm4, th4, isp4, aero4, atmo4, vrb4, sw4, sr4);
    const Vec3 k4_r = v4;
    const Vec3 k4_v = a4;
    const Quat k4_q = q4.derivative(w4);
    const Vec3 k4_w = euler_omega_dot(inertia_diag, w4, tau4);

    // Combine RK4 increments
    const double h6 = h / 6.0;
    rel_pos += (k1_r + k2_r * 2.0 + k3_r * 2.0 + k4_r) * h6;
    rel_vel += (k1_v + k2_v * 2.0 + k3_v * 2.0 + k4_v) * h6;
    att_q = Quat{
        att_q.w + (k1_q.w + 2.0 * k2_q.w + 2.0 * k3_q.w + k4_q.w) * h6,
        att_q.x + (k1_q.x + 2.0 * k2_q.x + 2.0 * k3_q.x + k4_q.x) * h6,
        att_q.y + (k1_q.y + 2.0 * k2_q.y + 2.0 * k3_q.y + k4_q.y) * h6,
        att_q.z + (k1_q.z + 2.0 * k2_q.z + 2.0 * k3_q.z + k4_q.z) * h6
    }.normalized();
    omega_b += (k1_w + k2_w * 2.0 + k3_w * 2.0 + k4_w) * h6;

    bool prop_changed = false;
    for (size_t i = 0; i < n; ++i) {
        const double dm = (dm1[i] + 2.0 * dm2[i] + 2.0 * dm3[i] + dm4[i]) * h6;
        if (dm != 0.0) {
            tank_prop_kg[i] = std::max(0.0, tank_prop_kg[i] + dm);
            prop_changed = true;
        }
    }

    // Thermal & ablation step (docs/PHYSICS_SPEC.md § 5.3)
    if (atmo1.in_atmosphere || thermal_state.wall_temp_k > 205.0) {
        const double v_rel_mag = vrb1.norm();
        const double cos_face = (v_rel_mag > 1e-6) ? std::max(0.0, vrb1.x / v_rel_mag) : 0.0;
        step_thermal_ablation(thermal_cfg, atmo1.density_kg_m3, v_rel_mag, cos_face, h, thermal_state);
        if (thermal_state.plasma_blackout) {
            warning_flags |= SIM_WARN_PLASMA_BLACKOUT;
        }
        if (thermal_state.burnthrough) {
            failure_flags |= SIM_FAIL_THERMAL_BURNTHROUGH;
        }
    }

    // Structural aerodynamic load breakup (docs/PHYSICS_SPEC.md § 5.2: > 0.1 s)
    if (aero1.q_exceeded || aero1.q_alpha_exceeded) {
        aero_overload_timer_s += h;
        if (aero_overload_timer_s > 0.1) {
            failure_flags |= SIM_FAIL_AERO_STRUCTURAL_BREAKUP;
        }
    } else {
        aero_overload_timer_s = 0.0;
    }

    // Summerfield flow separation rupture timer (> 0.25 s)
    for (auto& eng : engines) {
        if (node_active[eng.node_idx] && eng.ignited && !eng.ruptured && eng.throttle > 0.0) {
            const auto& en = craft.nodes[eng.node_idx];
            auto perf = evaluate_engine_cached(
                en.engine_spec, eng.throttle, atmo1.pressure_pa,
                en.cached_exit_mach, en.cached_pe_over_pc, en.cached_ve_m_s);
            if (perf.flow_sep == FlowSepRegime::RuptureZone) {
                eng.sep_rupture_timer_s += h;
                if (eng.sep_rupture_timer_s > 0.25) {
                    eng.ruptured = true;
                    eng.ignited = false;
                    eng.throttle = 0.0;
                    failure_flags |= SIM_FAIL_NOZZLE_FLOW_SEPARATION;
                    // Impart asymmetric rupture impulse torque
                    omega_b.z += 0.35;
                }
            } else {
                eng.sep_rupture_timer_s = 0.0;
            }
        }
    }

    // Surface impact detection after liftoff
    const double new_alt = rel_pos.norm() - anchor.radius_eq_m;
    if (lifted_off && new_alt <= 0.0) {
        const Vec3 up_now = rel_pos.normalized();
        const double v_down = -rel_vel.dot(up_now);
        if (v_down > 10.0) {
            failure_flags |= SIM_FAIL_SURFACE_IMPACT;
        }
        rel_pos = up_now * anchor.radius_eq_m;
        rel_vel = (anchor.spin_axis * anchor.rot_rate_rad_s).cross(rel_pos);
    }

    if (prop_changed) {
        update_dynamic_inertia_fast();
    }
}

void Vessel::step_verlet_coast(const CelestialSystem& celestial, double t_sub, double h, bool use_segment) {
    const Vec3 a0 = compute_relative_gravity(celestial, anchor_body_id, t_sub, rel_pos, use_segment);
    const Vec3 v_half = rel_vel + a0 * (0.5 * h);
    rel_pos += v_half * h;
    const Vec3 a1 = compute_relative_gravity(celestial, anchor_body_id, t_sub + h, rel_pos, use_segment);
    rel_vel = v_half + a1 * (0.5 * h);

    // Torque-free rigid body quaternion step
    const Quat dq = att_q.derivative(omega_b);
    att_q = Quat{att_q.w + dq.w * h, att_q.x + dq.x * h, att_q.y + dq.y * h, att_q.z + dq.z * h}.normalized();

    last_non_grav_accel_b = {0.0, 0.0, 0.0};
    last_thrust_n = 0.0;
    last_isp_s = 0.0;
    last_mach = 0.0;
    last_q_pa = 0.0;
    last_aoa_rad = 0.0;
}

uint32_t Vessel::step_tick(const CelestialSystem& celestial, double t0, double dt_tick, bool use_segment) {
    stage_sep_event_flag = false;
    warning_flags = SIM_WARN_NONE;

    // 1. Run onboard LuaJIT flight computer at tick boundary
    if (fc && fc_has_script && (failure_flags == SIM_FAIL_NONE)) {
        populate_sensors(celestial, t0, use_segment);
        std::string fc_err;
        auto st = fc->step(dt_tick, sensor_buf, cmd_buf, &fc_err, false);
        if (st == SandboxTickStatus::Ok) {
            // Apply engine commands using zero-allocation engines_by_idx
            for (size_t ei = 0; ei < engines.size(); ++ei) {
                auto& eng = engines[ei];
                if (!node_active[eng.node_idx] || eng.ruptured) {
                    eng.ignited = false;
                    eng.throttle = 0.0;
                    continue;
                }
                const auto& ec = cmd_buf.engines_by_idx[ei];
                const auto& enode = craft.nodes[eng.node_idx];

                if (ec.shutdown) {
                    eng.ignited = false;
                    eng.throttle = 0.0;
                }
                if (ec.ignite && !eng.ignited) {
                    if (eng.ignitions_remaining != 0) {
                        if (eng.ignitions_remaining > 0) eng.ignitions_remaining--;
                        eng.ignited = true;
                    }
                }
                if (eng.ignited) {
                    if (ec.throttle <= 0.0) {
                        eng.throttle = 0.0;
                    } else {
                        eng.throttle = std::clamp(ec.throttle, enode.engine_spec.min_throttle, 1.0);
                    }
                } else {
                    eng.throttle = 0.0;
                }

                // Slew-rate limited & mechanically clamped gimbal
                const double max_g = enode.gimbal_range_rad;
                const double max_dg = enode.gimbal_slew_rad_s * dt_tick;
                const double target_p = std::clamp(ec.gimbal_pitch_rad, -max_g, max_g);
                const double target_y = std::clamp(ec.gimbal_yaw_rad, -max_g, max_g);
                eng.gimbal_pitch_rad += std::clamp(target_p - eng.gimbal_pitch_rad, -max_dg, max_dg);
                eng.gimbal_yaw_rad += std::clamp(target_y - eng.gimbal_yaw_rad, -max_dg, max_dg);
            }

            // Fire requested stage events
            for (int32_t s_idx : cmd_buf.fired_stages) {
                execute_stage_event(s_idx);
            }
        } else if (st == SandboxTickStatus::Overrun) {
            warning_flags |= SIM_WARN_FC_OVERRUN;
        } else if (st == SandboxTickStatus::Rebooting) {
            warning_flags |= (SIM_WARN_FC_OVERRUN | SIM_WARN_FC_REBOOT);
        } else if (st == SandboxTickStatus::Oom) {
            failure_flags |= SIM_FAIL_FC_OOM;
        }
    }

    // Drain battery for active avionics/sensors
    battery_energy_j = std::max(0.0, battery_energy_j - total_power_draw_w * dt_tick);

    // 2. Select regime: Ballistic Vacuum Coast (Velocity Verlet) vs Active / Atmospheric / Contact (RK4)
    const auto& anchor = celestial.bodies()[anchor_body_id];
    const double alt_m = rel_pos.norm() - anchor.radius_eq_m;
    const bool in_atmo = anchor.atmosphere.enabled && (alt_m <= anchor.atmosphere.h_max_m);
    bool any_thrust = false;
    for (const auto& eng : engines) {
        if (node_active[eng.node_idx] && eng.ignited && eng.throttle > 0.0 && !eng.ruptured) {
            any_thrust = true;
            break;
        }
    }
    const bool rcs_active = (cmd_buf.rcs_torque_b.norm_sq() > 1e-6);
    const bool ballistic_coast = !any_thrust && !rcs_active && !in_atmo && !on_pad;

    uint32_t n_sub = 1;
    if (ballistic_coast) {
        step_verlet_coast(celestial, t0, dt_tick, use_segment);
    } else {
        // Adaptive substepping N_sub in [1, 16] (docs/PHYSICS_SPEC.md § 3.2B)
        const double a_mag = last_non_grav_accel_b.norm() + 9.81;
        if (a_mag * dt_tick > 5.0 || last_q_pa > 20000.0) {
            n_sub = static_cast<uint32_t>(std::ceil((a_mag * dt_tick) / 5.0));
            if (last_q_pa > 20000.0 && n_sub < 2) n_sub = 2;
            n_sub = std::clamp(n_sub, 1u, 16u);
        }
        const double h = dt_tick / static_cast<double>(n_sub);
        for (uint32_t s = 0; s < n_sub; ++s) {
            step_rk4_substep(celestial, t0 + static_cast<double>(s) * h, h, use_segment);
        }
    }

    met_s += dt_tick;

    // 3. Check split-coordinate anchor handoff with 1.25x hysteresis
    // Only evaluate non-anchor bodies when vessel is > 10 R_eq from current anchor (or multi-body close encounter)
    const double t1 = t0 + dt_tick;
    if (celestial.bodies().size() > 1 && rel_pos.norm_sq() > (100.0 * anchor.radius_eq_m * anchor.radius_eq_m)) {
        Vec3 anchor_pos{}, anchor_vel{};
        if (use_segment && celestial.last_segment().dt > 0.0) {
            celestial.interpolate_body(anchor_body_id, t1, anchor_pos, anchor_vel);
        } else {
            anchor_pos = celestial.bodies()[anchor_body_id].pos;
            anchor_vel = celestial.bodies()[anchor_body_id].vel;
        }
        const Vec3 r_bary = anchor_pos + rel_pos;
        const uint32_t new_anchor = celestial.select_anchor_body(anchor_body_id, t1, r_bary, use_segment);
        if (new_anchor != anchor_body_id) {
            Vec3 new_pos{}, new_vel{};
            if (use_segment && celestial.last_segment().dt > 0.0) {
                celestial.interpolate_body(new_anchor, t1, new_pos, new_vel);
            } else {
                new_pos = celestial.bodies()[new_anchor].pos;
                new_vel = celestial.bodies()[new_anchor].vel;
            }
            rebase_anchor(rel_pos, rel_vel, anchor_pos, anchor_vel, new_pos, new_vel);
            anchor_body_id = new_anchor;
        }
    }

    return n_sub;
}

void Vessel::compute_orbital_elements(
    const CelestialBody& anchor,
    double& out_apo_alt_m,
    double& out_peri_alt_m,
    double& out_ecc,
    double& out_inc_rad) const {

    const double r = rel_pos.norm();
    const double v2 = rel_vel.norm_sq();
    const double mu = anchor.mu;
    if (r <= 1.0 || mu <= 0.0) {
        out_apo_alt_m = 0.0;
        out_peri_alt_m = 0.0;
        out_ecc = 0.0;
        out_inc_rad = 0.0;
        return;
    }

    const Vec3 h_vec = rel_pos.cross(rel_vel);
    const double h_mag = h_vec.norm();
    const Vec3 e_vec = (rel_vel.cross(h_vec) / mu) - (rel_pos / r);
    const double ecc = e_vec.norm();
    const double energy = 0.5 * v2 - mu / r;

    out_ecc = ecc;
    out_inc_rad = (h_mag > 1e-6) ? std::acos(std::clamp(h_vec.dot(anchor.spin_axis) / h_mag, -1.0, 1.0)) : 0.0;

    if (energy < -1e-6 && ecc < 1.0) {
        const double a = -mu / (2.0 * energy);
        out_apo_alt_m = a * (1.0 + ecc) - anchor.radius_eq_m;
        out_peri_alt_m = a * (1.0 - ecc) - anchor.radius_eq_m;
    } else {
        // Hyperbolic / parabolic escape
        const double rp = (h_mag * h_mag) / (mu * (1.0 + ecc));
        out_peri_alt_m = rp - anchor.radius_eq_m;
        out_apo_alt_m = 1.0e15;
    }
}

sim_telem_frame_t Vessel::build_telem_frame(const CelestialSystem& celestial, double t_now, bool /*use_segment*/) const {
    sim_telem_frame_t f{};
    const auto& anchor = celestial.bodies()[anchor_body_id];

    f.sim_time_s = t_now;
    f.met_s = met_s;
    f.vessel_id = id;
    f.anchor_body_id = anchor_body_id;
    f.stage_index = stage_index;
    f.rel_pos = {rel_pos.x, rel_pos.y, rel_pos.z};
    f.rel_vel = {rel_vel.x, rel_vel.y, rel_vel.z};
    f.att_q = {att_q.w, att_q.x, att_q.y, att_q.z};
    f.omega_b = {omega_b.x, omega_b.y, omega_b.z};
    f.altitude_m = rel_pos.norm() - anchor.radius_eq_m;

    const Vec3 v_atm_rel = (anchor.spin_axis * anchor.rot_rate_rad_s).cross(rel_pos);
    f.speed_surface_m_s = (rel_vel - v_atm_rel).norm();
    f.speed_orbital_m_s = rel_vel.norm();
    f.mach = last_mach;
    f.dynamic_pressure_pa = last_q_pa;
    f.aoa_rad = last_aoa_rad;
    f.heat_flux_w_m2 = thermal_state.q_total_w_m2;
    f.wall_temp_k = thermal_state.wall_temp_k;
    f.ablator_remaining_kg = thermal_state.ablator_mass_kg;
    f.total_mass_kg = total_mass_kg;
    f.propellant_remaining_kg = std::max(0.0, total_mass_kg - dry_mass_sum_kg);
    f.thrust_n = last_thrust_n;
    f.isp_s = last_isp_s;

    compute_orbital_elements(anchor, f.apoapsis_alt_m, f.periapsis_alt_m, f.eccentricity, f.inclination_rad);

    f.failure_flags = failure_flags;
    f.warning_flags = warning_flags;
    f.fc_overrun_count = fc ? fc->total_overruns() : 0u;
    f.fc_mem_bytes = fc ? static_cast<uint32_t>(fc->memory_used_bytes()) : 0u;
    return f;
}

void Vessel::push_telemetry(const sim_telem_frame_t& frame) {
    if (telem_ring.empty()) return;
    if (telem_count < telem_ring.size()) {
        size_t idx = (telem_head + telem_count) % telem_ring.size();
        telem_ring[idx] = frame;
        telem_count++;
    } else {
        // Overwrite oldest when ring is full
        telem_ring[telem_head] = frame;
        telem_head = (telem_head + 1) % telem_ring.size();
    }
}

uint32_t Vessel::drain_telemetry(sim_telem_frame_t* buf, uint32_t cap) {
    if (buf == nullptr || cap == 0 || telem_count == 0) return 0;
    const uint32_t to_copy = static_cast<uint32_t>(std::min<size_t>(cap, telem_count));
    for (uint32_t i = 0; i < to_copy; ++i) {
        buf[i] = telem_ring[(telem_head + i) % telem_ring.size()];
    }
    telem_head = (telem_head + to_copy) % telem_ring.size();
    telem_count -= to_copy;
    return to_copy;
}

} // namespace oberth
