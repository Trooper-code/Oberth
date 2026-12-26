#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <cmath>
#include "propulsion.hpp"

using namespace oberth;
using Catch::Matchers::WithinRel;
using Catch::Matchers::WithinAbs;

TEST_CASE("All five propellant presets match PHYSICS_SPEC.md § 4.1", "[propulsion][presets]") {
    auto p_rp1 = parse_propellant_preset("RP1_LOX");
    auto p_ch4 = parse_propellant_preset("CH4_LOX");
    auto p_lh2 = parse_propellant_preset("LH2_LOX");
    auto p_udmh = parse_propellant_preset("UDMH_NTO");
    auto p_mono = parse_propellant_preset("MONOPROP_N2H4");

    REQUIRE(p_rp1.has_value());
    REQUIRE(p_ch4.has_value());
    REQUIRE(p_lh2.has_value());
    REQUIRE(p_udmh.has_value());
    REQUIRE(p_mono.has_value());

    const auto& rp1 = get_propellant_preset(*p_rp1);
    REQUIRE(rp1.of_ratio == 2.56);
    REQUIRE(rp1.chamber_temp_k == 3670.0);
    REQUIRE(rp1.gamma == 1.24);
    REQUIRE_THAT(rp1.molar_mass_kg_mol, WithinAbs(0.0233, 1e-12));
    REQUIRE(rp1.cstar_m_s == 1790.0);
    REQUIRE(rp1.default_ignitions == 3);

    const auto& lh2 = get_propellant_preset(*p_lh2);
    REQUIRE(lh2.cstar_m_s == 2320.0);
    REQUIRE(lh2.fuel_density_kg_m3 == 71.0);

    const auto& mono = get_propellant_preset(*p_mono);
    REQUIRE(!mono.is_bipropellant);
    REQUIRE(mono.cstar_m_s == 1310.0);
}

TEST_CASE("Newton-Raphson isentropic supersonic nozzle Mach solver accuracy", "[propulsion][nozzle]") {
    const double gammas[] = {1.21, 1.22, 1.24, 1.25, 1.30};
    const double ratios[] = {4.0, 18.0, 45.0, 85.0, 150.0};

    for (double g : gammas) {
        for (double eps : ratios) {
            double M = solve_supersonic_exit_mach(eps, g);
            REQUIRE(M > 1.0);
            double term = (2.0 / (g + 1.0)) * (1.0 + 0.5 * (g - 1.0) * M * M);
            double eps_check = (1.0 / M) * std::pow(term, (g + 1.0) / (2.0 * (g - 1.0)));
            REQUIRE_THAT(eps_check, WithinRel(eps, 1e-11));
        }
    }
}

TEST_CASE("Backpressure Isp degradation and Summerfield flow separation regimes", "[propulsion][summerfield]") {
    // LV-01 Kestrel S1 engine cluster (3x CH4_LOX, pc=15 MPa, At=0.00635, eps=18)
    EngineSpec s1{PropellantPresetId::CH4_LOX, 15e6, 0.00635, 18.0, 0.97, 0.97, 0.35, 3};
    auto s1_sl = evaluate_engine(s1, 1.0, 101325.0);
    auto s1_vac = evaluate_engine(s1, 1.0, 0.0);

    REQUIRE(s1_sl.flow_sep == FlowSepRegime::Normal);
    REQUIRE(s1_sl.pe_over_pa > 0.75);
    REQUIRE(s1_vac.thrust_total_n > s1_sl.thrust_total_n);
    REQUIRE(s1_vac.isp_s > s1_sl.isp_s);
    REQUIRE_THAT(s1_sl.isp_s, WithinRel(304.22, 1e-3));
    REQUIRE_THAT(s1_vac.isp_s, WithinRel(326.59, 1e-3));

    // LV-01 Kestrel S2 vacuum engine (eps=85) at sea level -> RuptureZone (pe/pa ~ 0.073 < 0.25)
    EngineSpec s2{PropellantPresetId::CH4_LOX, 10e6, 0.00208, 85.0, 0.97, 0.975, 0.25, 1};
    auto s2_sl = evaluate_engine(s2, 1.0, 101325.0);
    REQUIRE(s2_sl.flow_sep == FlowSepRegime::RuptureZone);
    REQUIRE(s2_sl.pe_over_pa < 0.25);

    // Warning zone: choose pa so pe/pa == 0.30 (between 0.25 and 0.35)
    double pa_warn = s2_sl.exit_pressure_pa / 0.30;
    auto s2_warn = evaluate_engine(s2, 1.0, pa_warn);
    REQUIRE(s2_warn.flow_sep == FlowSepRegime::Warning);
    // Verify 15% warning thrust degradation relative to ideal
    double f_ideal = s2_warn.mdot_single_kg_s * s2_warn.exit_velocity_m_s
                   + (s2_warn.exit_pressure_pa - pa_warn) * s2_warn.exit_area_m2;
    REQUIRE_THAT(s2_warn.thrust_single_n, WithinRel(0.85 * f_ideal, 1e-9));

    // At vacuum, S2 is normal with Isp ~ 350.4 s
    auto s2_vac = evaluate_engine(s2, 1.0, 0.0);
    REQUIRE(s2_vac.flow_sep == FlowSepRegime::Normal);
    REQUIRE_THAT(s2_vac.isp_s, WithinRel(350.436, 1e-3));
}

TEST_CASE("Parametric hoop-stress tank dry mass and engine dry mass scaling", "[propulsion][mass]") {
    auto mat = parse_material("AL_LI_2195");
    REQUIRE(mat.has_value());

    // High-pressure tank where hoop stress exceeds min_wall
    double m_hi = compute_tank_dry_mass_kg(0.9, 5.1, 3.0e6, *mat, 1.2);
    double m_lo = compute_tank_dry_mass_kg(0.9, 5.1, 3.2e5, *mat, 1.2);
    REQUIRE(m_hi > m_lo);
    REQUIRE(m_lo > 100.0);

    // Engine dry mass matches PHYSICS_SPEC.md § 4.3 formula
    double f_vac = 169085.0;
    double pc = 15e6;
    double ae = 18.0 * 0.00635;
    double expected = 18.0 + 115.0 * std::pow(f_vac / 1e5, 0.85) * std::pow(pc / 1e7, 0.22) + 42.0 * ae;
    REQUIRE_THAT(compute_engine_dry_mass_single_kg(f_vac, pc, ae), WithinRel(expected, 1e-12));
}
