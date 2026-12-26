#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <cmath>
#include "atmosphere.hpp"
#include "celestial.hpp"

using namespace oberth;
using Catch::Matchers::WithinRel;
using Catch::Matchers::WithinAbs;

TEST_CASE("Layered hydrostatic Earth US Standard Atmosphere 1976", "[atmosphere][hydrostatic]") {
    auto sys = CelestialSystem::make_earth_only();
    const auto& atm = sys.bodies()[0].atmosphere;
    REQUIRE(atm.enabled);

    auto sl = evaluate_atmosphere(atm, 0.0);
    REQUIRE(sl.in_atmosphere);
    REQUIRE_THAT(sl.pressure_pa, WithinRel(101325.0, 1e-6));
    REQUIRE_THAT(sl.temperature_k, WithinRel(288.15, 1e-6));
    REQUIRE_THAT(sl.density_kg_m3, WithinRel(1.2250, 2e-3));
    REQUIRE_THAT(sl.speed_of_sound_m_s, WithinRel(340.294, 1e-3));

    // Tropopause (11 km): T = 216.65 K, P ~ 22,632 Pa, rho ~ 0.3639 kg/m^3
    auto trop = evaluate_atmosphere(atm, 11000.0);
    REQUIRE(trop.in_atmosphere);
    REQUIRE_THAT(trop.temperature_k, WithinAbs(216.65, 0.1));
    REQUIRE_THAT(trop.pressure_pa, WithinRel(22632.0, 0.02));
    REQUIRE_THAT(trop.density_kg_m3, WithinRel(0.3639, 0.02));

    // Monotonic pressure decrease with altitude
    auto mid = evaluate_atmosphere(atm, 50000.0);
    REQUIRE(mid.in_atmosphere);
    REQUIRE(mid.pressure_pa < trop.pressure_pa);
    REQUIRE(mid.density_kg_m3 < trop.density_kg_m3);

    // Above exosphere cutoff (250 km): vacuum
    auto vac = evaluate_atmosphere(atm, 250000.0);
    REQUIRE(!vac.in_atmosphere);
    REQUIRE(vac.density_kg_m3 == 0.0);
    REQUIRE(vac.pressure_pa == 0.0);
}

TEST_CASE("Multi-regime aerodynamics: C_D0 continuity, transonic drag rise, stability torque, structural breakup", "[atmosphere][aero]") {
    AeroConfig cfg;
    cfg.ref_area_m2 = constants::PI * 0.9 * 0.9;
    cfg.length_m = 21.5;
    cfg.max_diameter_m = 1.8;
    cfg.fineness = 21.5 / 1.8;
    cfg.nose_half_angle_rad = 0.28;
    cfg.nose_radius_m = 0.18;
    cfg.is_blunt_body = false;
    cfg.x_cp_subsonic_m = 8.0;
    cfg.x_cp_supersonic_m = 9.0;
    cfg.max_q_pa = 65000.0;
    cfg.max_q_alpha_pa_rad = 5500.0;

    double cd_sub = compute_cd0(0.5, cfg);
    double cd_trans = compute_cd0(1.05, cfg);
    double cd_sup = compute_cd0(3.0, cfg);
    double cd_hyp = compute_cd0(8.0, cfg);

    // Transonic drag rise must peak higher than subsonic and high-supersonic
    REQUIRE(cd_trans > cd_sub);
    REQUIRE(cd_trans > cd_sup);
    REQUIRE(cd_hyp > 0.15);
    REQUIRE(cd_hyp < 0.60);

    // Continuity check across regime boundaries (0.8, 1.25, 5.0)
    REQUIRE_THAT(compute_cd0(0.7999, cfg), WithinRel(compute_cd0(0.8001, cfg), 5e-3));
    REQUIRE_THAT(compute_cd0(1.2499, cfg), WithinRel(compute_cd0(1.2501, cfg), 5e-3));
    REQUIRE_THAT(compute_cd0(4.9999, cfg), WithinRel(compute_cd0(5.0001, cfg), 5e-3));

    // Aerodynamic torque sign check:
    // Nose is +X. Air-relative velocity tilted slightly toward +Y means flow hits +Y side,
    // generating normal force in -Y.
    // If x_cp < x_cm (CP behind CM): (x_cp - x_cm) is (-X), F_normal is (-Y) -> (-X) x (-Y) = +Z torque,
    // which pitches nose (+X) toward +Y (into the velocity vector = STABLE!).
    auto sys = CelestialSystem::make_earth_only();
    auto sl = evaluate_atmosphere(sys.bodies()[0].atmosphere, 0.0);
    Vec3 v_rel_b{200.0, 20.0, 0.0}; // ~5.7 deg AoA
    auto stable = evaluate_aerodynamics(cfg, sl, v_rel_b, 12.0); // x_cm=12 > x_cp=8 -> stable
    REQUIRE(stable.force_b.x < 0.0); // Drag opposes +X
    REQUIRE(stable.torque_b.z > 0.0); // Restoring torque toward velocity vector

    auto unstable = evaluate_aerodynamics(cfg, sl, v_rel_b, 5.0); // x_cm=5 < x_cp=8 -> unstable
    REQUIRE(unstable.torque_b.z < 0.0); // Destabilizing pitch-up torque

    // Structural load limits: high dynamic pressure at sea level (v = 400 m/s -> q = 98 kPa > 65 kPa)
    auto over_q = evaluate_aerodynamics(cfg, sl, Vec3{400.0, 0.0, 0.0}, 10.0);
    REQUIRE(over_q.q_exceeded);

    // High q*alpha check: v = 250 m/s (q ~ 38.3 kPa < 65 kPa), AoA = 0.2 rad -> q*alpha ~ 7.66 kPa*rad > 5.5
    auto over_qa = evaluate_aerodynamics(cfg, sl, Vec3{250.0 * std::cos(0.2), 250.0 * std::sin(0.2), 0.0}, 10.0);
    REQUIRE(!over_qa.q_exceeded);
    REQUIRE(over_qa.q_alpha_exceeded);
}

TEST_CASE("Sutton-Graves convective, Tauber-Sutton radiative heating, ablation, and burn-through", "[atmosphere][thermal]") {
    ThermalConfig cfg;
    cfg.nose_radius_m = 1.0;
    cfg.shield_area_m2 = 4.0;
    cfg.sutton_graves_k = 1.7415e-4;
    cfg.t_ablation_k = 1900.0;
    cfg.q_star_j_kg = 1.8e7;
    cfg.t_fail_k = 800.0;

    // 1. Sub-radiative entry (v = 6000 m/s < 6500 m/s): purely convective Sutton-Graves
    ThermalState st_conv;
    st_conv.ablator_mass_kg = 50.0;
    double rho = 1.0e-3; // ~50 km altitude
    double v1 = 6000.0;
    step_thermal_ablation(cfg, rho, v1, 1.0, 0.1, st_conv);
    double expected_q_conv = cfg.sutton_graves_k * std::sqrt(rho / cfg.nose_radius_m) * v1 * v1 * v1;
    REQUIRE_THAT(st_conv.q_conv_w_m2, WithinRel(expected_q_conv, 1e-9));
    REQUIRE(st_conv.q_rad_w_m2 == 0.0);
    REQUIRE(st_conv.plasma_blackout); // rho * v^3 = 2.16e8 > 1.2e8 and v > 3000

    // 2. High-speed lunar return (v = 10500 m/s): radiative contribution active + ablator depletes
    ThermalState st_rad;
    st_rad.ablator_mass_kg = 5.0; // Small ablator mass so it burns through!
    for (int i = 0; i < 400; ++i) {
        step_thermal_ablation(cfg, 1.5e-3, 10500.0, 1.0, 0.1, st_rad);
    }
    REQUIRE(st_rad.q_rad_w_m2 > 0.0);
    REQUIRE(st_rad.ablator_mass_kg == 0.0);
    REQUIRE(st_rad.burnthrough);
}
