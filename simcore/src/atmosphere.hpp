#pragma once

#include <cstdint>
#include "celestial.hpp"
#include "constants.hpp"

namespace oberth {

struct AtmoSample {
    bool in_atmosphere = false;
    double pressure_pa = 0.0;
    double temperature_k = 0.0;
    double density_kg_m3 = 0.0;
    double speed_of_sound_m_s = 0.0;
};

struct AeroConfig {
    double ref_area_m2 = 2.54;
    double length_m = 21.5;
    double max_diameter_m = 1.8;
    double fineness = 11.9;
    double nose_half_angle_rad = 0.28;
    double nose_radius_m = 0.18;
    bool is_blunt_body = false;
    double fin_area_m2 = 0.0;
    double x_cp_subsonic_m = 9.0;
    double x_cp_supersonic_m = 10.5;
    double max_q_pa = 65000.0;
    double max_q_alpha_pa_rad = 5500.0;
};

struct AeroResult {
    double mach = 0.0;
    double dynamic_pressure_pa = 0.0;
    double aoa_rad = 0.0;
    double cd = 0.0;
    double cl = 0.0;
    double x_cp_m = 0.0;
    Vec3 force_b{};   // Aerodynamic force in body frame (N)
    Vec3 torque_b{};  // Aerodynamic torque in body frame (N*m)
    bool q_exceeded = false;
    bool q_alpha_exceeded = false;
};

struct ThermalConfig {
    double nose_radius_m = 0.5;
    double shield_area_m2 = 2.54;
    double sutton_graves_k = 1.7415e-4;
    double emissivity = 0.85;
    double thermal_capacitance_j_m2_k = 25000.0; // Wall areal heat capacity C_th (J / (m^2 K))
    double substrate_capacitance_j_m2_k = 40000.0;
    double t_ablation_k = 1900.0;
    double q_star_j_kg = 1.8e7;                  // Effective heat of ablation (PICA default)
    double t_fail_k = 800.0;                     // Substrate burn-through temperature (Al-Li default)
};

struct ThermalState {
    double wall_temp_k = 288.15;
    double substrate_temp_k = 288.15;
    double ablator_mass_kg = 0.0;
    double q_conv_w_m2 = 0.0;
    double q_rad_w_m2 = 0.0;
    double q_total_w_m2 = 0.0;
    bool plasma_blackout = false;
    bool burnthrough = false;
};

// Layered hydrostatic atmosphere evaluation (docs/PHYSICS_SPEC.md § 5.1)
AtmoSample evaluate_atmosphere(const AtmosphereModel& atm, double alt_m);

// Smooth C1 multi-regime zero-lift drag coefficient C_D0(M) (docs/PHYSICS_SPEC.md § 5.2)
double compute_cd0(double mach, const AeroConfig& cfg);

// Full multi-regime aerodynamics in body frame (v_rel_b is air-relative velocity of vessel expressed in body frame)
AeroResult evaluate_aerodynamics(
    const AeroConfig& cfg,
    const AtmoSample& atmo,
    const Vec3& v_rel_b,
    double x_cm_m);

// Sutton-Graves + Tauber-Sutton heating & ablator depletion step (docs/PHYSICS_SPEC.md § 5.3)
void step_thermal_ablation(
    const ThermalConfig& cfg,
    double density_kg_m3,
    double v_rel_m_s,
    double cos_aoa_face,
    double dt,
    ThermalState& state);

} // namespace oberth
