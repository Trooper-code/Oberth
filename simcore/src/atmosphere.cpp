#include "atmosphere.hpp"
#include <algorithm>
#include <cmath>

namespace oberth {

namespace {

inline double smoothstep(double t) {
    t = std::clamp(t, 0.0, 1.0);
    return t * t * (3.0 - 2.0 * t);
}

inline double hermite_interp(double u, double y0, double y1, double m0, double m1) {
    const double u2 = u * u;
    const double u3 = u2 * u;
    return (2.0 * u3 - 3.0 * u2 + 1.0) * y0
         + (u3 - 2.0 * u2 + u) * m0
         + (-2.0 * u3 + 3.0 * u2) * y1
         + (u3 - u2) * m1;
}

} // namespace

AtmoSample evaluate_atmosphere(const AtmosphereModel& atm, double alt_m) {
    AtmoSample out{};
    if (!atm.enabled || atm.layers.empty() || alt_m >= atm.h_max_m) {
        return out;
    }

    const double h = std::max(0.0, alt_m);
    const AtmoLayer* layer = &atm.layers.back();
    for (const auto& l : atm.layers) {
        if (h < l.h_top_m) {
            layer = &l;
            break;
        }
    }

    const double dh = h - layer->h_base_m;
    double T = layer->t_base_k;
    double P = layer->p_base_pa;

    if (std::abs(layer->lapse_k_per_m) < 1e-9) {
        const double H = (constants::R_u * T) / (atm.molar_mass_kg_mol * layer->g_mid);
        P = layer->p_base_pa * std::exp(-dh / H);
    } else {
        T = std::max(1.0, layer->t_base_k + layer->lapse_k_per_m * dh);
        const double exponent = -(atm.molar_mass_kg_mol * layer->g_mid) / (constants::R_u * layer->lapse_k_per_m);
        P = layer->p_base_pa * std::pow(T / layer->t_base_k, exponent);
    }

    const double rho = (P * atm.molar_mass_kg_mol) / (constants::R_u * T);
    if (rho < 1e-12) {
        return out; // Exosphere cutoff (docs/PHYSICS_SPEC.md § 5.1)
    }

    out.in_atmosphere = true;
    out.pressure_pa = P;
    out.temperature_k = T;
    out.density_kg_m3 = rho;
    out.speed_of_sound_m_s = std::sqrt(atm.gamma * (constants::R_u / atm.molar_mass_kg_mol) * T);
    return out;
}

double compute_cd0(double mach, const AeroConfig& cfg) {
    const double lambda = std::max(1.0, cfg.fineness);
    const double cd_blunt = cfg.is_blunt_body ? 1.05 : 0.0;
    const double cd_sub = 0.08 + 0.25 / lambda + cd_blunt;

    const double dcd_wave = 0.35 + 0.45 / std::pow(lambda, 0.7);
    const double cd_peak = cd_sub + dcd_wave;

    // Hypersonic modified Newtonian limit (docs/PHYSICS_SPEC.md § 5.2)
    double cd_hyp = 0.0;
    if (cfg.is_blunt_body) {
        cd_hyp = 1.50;
    } else {
        const double theta_eff = std::max(cfg.nose_half_angle_rad, 0.38);
        const double s = std::sin(theta_eff);
        cd_hyp = std::clamp(1.83 * s * s, 0.25, 0.42);
    }

    const double cd_125 = std::max(cd_hyp + 0.05, cd_sub + 0.72 * dcd_wave);

    if (mach <= 0.8) {
        return cd_sub;
    }
    if (mach <= 1.05) {
        const double u = (mach - 0.8) / (1.05 - 0.8);
        return hermite_interp(u, cd_sub, cd_peak, 0.0, 0.0);
    }

    // Supersonic Prandtl-Glauert wave-drag decay basis s(M) = 1 / sqrt(M^2 - 1)
    auto s_fn = [](double m) { return 1.0 / std::sqrt(m * m - 1.0); };
    const double s_125 = s_fn(1.25);
    const double s_50 = s_fn(5.0);
    const double ds_norm = s_125 - s_50;

    // Slope of supersonic curve at M = 1.25: d/dM (1/sqrt(M^2-1)) = -M / (M^2-1)^(3/2)
    const double dcd_dm_125 = (cd_125 - cd_hyp) * (-1.25 / std::pow(1.25 * 1.25 - 1.0, 1.5)) / ds_norm;

    if (mach <= 1.25) {
        const double span = 1.25 - 1.05;
        const double u = (mach - 1.05) / span;
        return hermite_interp(u, cd_peak, cd_125, 0.0, dcd_dm_125 * span);
    }
    if (mach <= 5.0) {
        const double w = (s_fn(mach) - s_50) / ds_norm;
        // Blend final tail smoothly to zero slope at M = 5.0
        const double blend = smoothstep((mach - 4.0) / 1.0);
        const double cd_raw = cd_hyp + (cd_125 - cd_hyp) * w;
        return cd_raw * (1.0 - blend) + cd_hyp * blend;
    }
    return cd_hyp;
}

AeroResult evaluate_aerodynamics(
    const AeroConfig& cfg,
    const AtmoSample& atmo,
    const Vec3& v_rel_b,
    double x_cm_m) {
    AeroResult res{};
    if (!atmo.in_atmosphere || atmo.density_kg_m3 <= 0.0) {
        return res;
    }

    const double speed = v_rel_b.norm();
    if (speed < 1e-6) {
        return res;
    }

    res.mach = (atmo.speed_of_sound_m_s > 0.0) ? (speed / atmo.speed_of_sound_m_s) : 0.0;
    res.dynamic_pressure_pa = 0.5 * atmo.density_kg_m3 * speed * speed;

    const Vec3 v_hat = v_rel_b / speed;
    // Axial nose is +X in body frame; cos(alpha) = v_hat.x
    const double cos_a = std::clamp(v_hat.x, -1.0, 1.0);
    res.aoa_rad = std::acos(cos_a);
    const double sin_a = std::sin(res.aoa_rad);

    // Center of pressure shifts smoothly across transonic regime
    const double cp_blend = smoothstep((res.mach - 0.8) / 0.6);
    res.x_cp_m = cfg.x_cp_subsonic_m * (1.0 - cp_blend) + cfg.x_cp_supersonic_m * cp_blend;

    // Lift & drag coefficients (docs/PHYSICS_SPEC.md § 5.2)
    const double cd0 = compute_cd0(res.mach, cfg);
    const double fin_ratio = (cfg.ref_area_m2 > 0.0) ? (cfg.fin_area_m2 / cfg.ref_area_m2) : 0.0;
    const double cl_alpha = (2.0 + 3.5 * fin_ratio) / (1.0 + 0.12 * std::min(res.mach, 6.0));
    const double cn_cross = 1.2 * std::min(cfg.fineness * 0.15, 2.5);
    const double cd_cross = 1.15 * std::min(cfg.fineness * 0.20, 3.0);
    const double ki = 0.15;

    res.cl = cl_alpha * 0.5 * std::sin(2.0 * res.aoa_rad) + cn_cross * (sin_a * sin_a) * cos_a;
    res.cd = cd0 + ki * res.cl * res.cl + cd_cross * std::abs(sin_a * sin_a * sin_a);

    const double q_s = res.dynamic_pressure_pa * cfg.ref_area_m2;
    const Vec3 f_drag = -v_hat * (q_s * res.cd);

    // Lift direction: perpendicular to v_hat in the plane of (v_hat, +X), pointing toward +X
    // (When airflow comes from nose +X and slightly +Y, v_rel_b = (+vx, +vy, 0),
    //  so lateral crossflow pushes vehicle in -Y -> lift direction has negative Y component!)
    Vec3 f_lift{0.0, 0.0, 0.0};
    Vec3 lateral_proj = Vec3{1.0, 0.0, 0.0} - v_hat * cos_a;
    const double lat_norm = lateral_proj.norm();
    if (lat_norm > 1e-9) {
        const Vec3 lift_dir = lateral_proj / lat_norm;
        f_lift = lift_dir * (q_s * res.cl);
    }

    res.force_b = f_drag + f_lift;
    const Vec3 lever{res.x_cp_m - x_cm_m, 0.0, 0.0};
    res.torque_b = lever.cross(res.force_b);

    res.q_exceeded = (cfg.max_q_pa > 0.0) && (res.dynamic_pressure_pa > cfg.max_q_pa);
    res.q_alpha_exceeded = (cfg.max_q_alpha_pa_rad > 0.0)
                        && ((res.dynamic_pressure_pa * std::abs(res.aoa_rad)) > cfg.max_q_alpha_pa_rad);
    return res;
}

void step_thermal_ablation(
    const ThermalConfig& cfg,
    double density_kg_m3,
    double v_rel_m_s,
    double cos_aoa_face,
    double dt,
    ThermalState& state) {
    if (dt <= 0.0) return;

    const double v = std::max(0.0, v_rel_m_s);
    const double rho = std::max(0.0, density_kg_m3);
    const double v3 = v * v * v;

    // Plasma communications blackout proxy (docs/PHYSICS_SPEC.md § 6.5)
    const double phi_plasma = rho * v3;
    state.plasma_blackout = (phi_plasma > 1.2e8) && (v > 3000.0);

    const double face = std::max(0.0, cos_aoa_face);
    if (rho <= 0.0 || v <= 0.0 || face <= 0.0) {
        state.q_conv_w_m2 = 0.0;
        state.q_rad_w_m2 = 0.0;
        state.q_total_w_m2 = 0.0;
        // Pure radiative cooling in vacuum/leeward
        const double tw2 = state.wall_temp_k * state.wall_temp_k;
        const double q_emit = cfg.emissivity * constants::sigma_SB * (tw2 * tw2);
        state.wall_temp_k = std::max(200.0, state.wall_temp_k - (q_emit / cfg.thermal_capacitance_j_m2_k) * dt);
        return;
    }

    // 1. Convective stagnation heat flux (Sutton-Graves, docs/PHYSICS_SPEC.md § 5.3)
    const double rn = std::max(0.02, cfg.nose_radius_m);
    state.q_conv_w_m2 = cfg.sutton_graves_k * std::sqrt(rho / rn) * v3 * face;

    // 2. Radiative stagnation heat flux (simplified Tauber-Sutton, ramps smoothly 6.5 -> 9.5 km/s)
    state.q_rad_w_m2 = 0.0;
    if (v > 6500.0) {
        const double ramp = smoothstep((v - 6500.0) / 3000.0);
        const double c_rad = 4.736e4; // Calibrated Earth shock-layer radiative scaling
        const double f_v = ramp * std::pow(v / 10000.0, 8.5) * 1.0e5;
        state.q_rad_w_m2 = c_rad * std::pow(rn, 0.5) * std::pow(rho, 1.22) * f_v * face;
    }

    state.q_total_w_m2 = state.q_conv_w_m2 + state.q_rad_w_m2;

    // 3. Thermal balance & ablation
    const double tw2 = state.wall_temp_k * state.wall_temp_k;
    const double q_rad_out = cfg.emissivity * constants::sigma_SB * (tw2 * tw2);
    const double q_net = state.q_total_w_m2 - q_rad_out;

    if (state.ablator_mass_kg > 0.0) {
        if (state.wall_temp_k < cfg.t_ablation_k) {
            state.wall_temp_k += (q_net / cfg.thermal_capacitance_j_m2_k) * dt;
            if (state.wall_temp_k >= cfg.t_ablation_k) {
                state.wall_temp_k = cfg.t_ablation_k;
            }
        }
        if (state.wall_temp_k >= cfg.t_ablation_k) {
            const double ta2 = cfg.t_ablation_k * cfg.t_ablation_k;
            const double q_emit_abl = cfg.emissivity * constants::sigma_SB * (ta2 * ta2);
            const double q_excess = std::max(0.0, state.q_total_w_m2 - q_emit_abl);
            const double mdot_abl = cfg.shield_area_m2 * q_excess / cfg.q_star_j_kg;
            const double dm = mdot_abl * dt;
            if (dm >= state.ablator_mass_kg) {
                // Ablator exhausted mid-step; remaining fraction heats substrate
                const double frac_rem = (dm > 0.0) ? (1.0 - state.ablator_mass_kg / dm) : 0.0;
                state.ablator_mass_kg = 0.0;
                state.substrate_temp_k += (q_excess / cfg.substrate_capacitance_j_m2_k) * (dt * frac_rem);
            } else {
                state.ablator_mass_kg -= dm;
                // Modest soak-back to substrate while ablator is intact
                state.substrate_temp_k += (0.015 * q_excess / cfg.substrate_capacitance_j_m2_k) * dt;
            }
        }
    } else {
        // No ablator remaining: heat goes directly into wall & structural substrate
        state.wall_temp_k = std::max(200.0, state.wall_temp_k + (q_net / cfg.thermal_capacitance_j_m2_k) * dt);
        const double ts2 = state.substrate_temp_k * state.substrate_temp_k;
        const double q_sub_emit = cfg.emissivity * constants::sigma_SB * (ts2 * ts2);
        const double q_sub_net = state.q_total_w_m2 - q_sub_emit;
        state.substrate_temp_k = std::max(200.0, state.substrate_temp_k + (q_sub_net / cfg.substrate_capacitance_j_m2_k) * dt);
    }

    if (state.ablator_mass_kg <= 0.0 && state.substrate_temp_k > cfg.t_fail_k) {
        state.burnthrough = true;
    }
}

} // namespace oberth
