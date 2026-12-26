#include "propulsion.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace oberth {

namespace {

constexpr std::array<PropellantPreset, 5> kPresets = {{
    {
        PropellantPresetId::RP1_LOX, "RP1_LOX", "RP1", "LOX", true,
        2.56, 3670.0, 1.24, 0.0233, 810.0, 1141.0, 1790.0, 3
    },
    {
        PropellantPresetId::CH4_LOX, "CH4_LOX", "LCH4", "LOX", true,
        3.60, 3550.0, 1.22, 0.0205, 422.0, 1141.0, 1860.0, -1
    },
    {
        PropellantPresetId::LH2_LOX, "LH2_LOX", "LH2", "LOX", true,
        6.00, 3450.0, 1.21, 0.0138, 71.0, 1141.0, 2320.0, -1
    },
    {
        PropellantPresetId::UDMH_NTO, "UDMH_NTO", "UDMH", "NTO", true,
        2.60, 3400.0, 1.25, 0.0228, 791.0, 1442.0, 1720.0, -1
    },
    {
        PropellantPresetId::MONOPROP_N2H4, "MONOPROP_N2H4", "N2H4", "", false,
        0.0, 1350.0, 1.30, 0.0160, 1004.0, 0.0, 1310.0, -1
    }
}};

constexpr std::array<MaterialSpec, 3> kMaterials = {{
    {"AL_LI_2195",  2710.0, 500.0e6, 0.0020, 420.0},
    {"STEEL_304L",  8000.0, 215.0e6, 0.0016, 120.0},
    {"CARBON_COMP", 1600.0, 600.0e6, 0.0022, 950.0}
}};

} // namespace

const PropellantPreset& get_propellant_preset(PropellantPresetId id) {
    const auto idx = static_cast<size_t>(id);
    return kPresets[idx < kPresets.size() ? idx : 1];
}

std::optional<PropellantPresetId> parse_propellant_preset(const std::string& name) {
    for (const auto& p : kPresets) {
        if (name == p.name) return p.id;
    }
    return std::nullopt;
}

std::optional<MaterialSpec> parse_material(const std::string& name) {
    for (const auto& m : kMaterials) {
        if (name == m.name) return m;
    }
    return std::nullopt;
}

double fluid_density_kg_m3(const std::string& fluid) {
    if (fluid == "RP1")  return 810.0;
    if (fluid == "LOX")  return 1141.0;
    if (fluid == "LCH4") return 422.0;
    if (fluid == "LH2")  return 71.0;
    if (fluid == "UDMH") return 791.0;
    if (fluid == "NTO")  return 1442.0;
    if (fluid == "N2H4") return 1004.0;
    return 0.0;
}

bool is_cryogenic_fluid(const std::string& fluid) {
    return fluid == "LOX" || fluid == "LCH4" || fluid == "LH2";
}

double solve_supersonic_exit_mach(double expansion_ratio, double gamma) {
    if (expansion_ratio <= 1.0) return 1.0;
    const double gp1 = gamma + 1.0;
    const double gm1 = gamma - 1.0;
    const double exponent = gp1 / (2.0 * gm1);

    // Good initial guess for supersonic branch (M > 1)
    double M = 1.5 + std::pow(expansion_ratio, (gm1 / gp1)) * 1.2;
    if (M < 1.05) M = 1.05;

    for (int iter = 0; iter < 100; ++iter) {
        const double term = (2.0 / gp1) * (1.0 + 0.5 * gm1 * M * M);
        const double area_ratio = (1.0 / M) * std::pow(term, exponent);
        const double f = area_ratio - expansion_ratio;
        if (std::abs(f) <= 1e-13 * expansion_ratio) {
            return M;
        }
        // d(area_ratio)/dM = area_ratio * (-1/M + exponent * (2/gp1) * gm1 * M / term)
        const double df = area_ratio * (-1.0 / M + exponent * (2.0 / gp1) * gm1 * M / term);
        if (std::abs(df) < 1e-18) break;
        double step = f / df;
        double M_next = M - step;
        if (M_next <= 1.00001) {
            M_next = 0.5 * (M + 1.00001);
        }
        if (std::abs(M_next - M) <= 1e-13 * M) {
            return M_next;
        }
        M = M_next;
    }
    return M;
}

EnginePerformance evaluate_engine(const EngineSpec& spec, double throttle, double pa_pa, double cached_exit_mach) {
    EnginePerformance out{};
    const auto& preset = get_propellant_preset(spec.preset);

    out.exit_mach = (cached_exit_mach > 1.0)
        ? cached_exit_mach
        : solve_supersonic_exit_mach(spec.expansion_ratio, preset.gamma);
    out.exit_area_m2 = spec.expansion_ratio * spec.throat_area_m2;

    if (throttle <= 0.0 || spec.count <= 0) {
        out.pe_over_pa = (pa_pa > 0.0) ? 0.0 : std::numeric_limits<double>::infinity();
        return out;
    }

    const double u = std::clamp(throttle, spec.min_throttle, 1.0);
    const double pc_eff = u * spec.chamber_pressure_pa;
    const double gamma = preset.gamma;
    const double gm1 = gamma - 1.0;

    out.mdot_single_kg_s = (pc_eff * spec.throat_area_m2) / (spec.eta_cstar * preset.cstar_m_s);
    out.mdot_total_kg_s = out.mdot_single_kg_s * static_cast<double>(spec.count);

    const double mach_term = 1.0 + 0.5 * gm1 * out.exit_mach * out.exit_mach;
    out.exit_pressure_pa = pc_eff * std::pow(mach_term, -gamma / gm1);

    const double pr_term = 1.0 - std::pow(out.exit_pressure_pa / pc_eff, gm1 / gamma);
    const double ve_ideal = std::sqrt(
        (2.0 * gamma / gm1) * (constants::R_u * preset.chamber_temp_k / preset.molar_mass_kg_mol) * std::max(0.0, pr_term)
    );
    out.exit_velocity_m_s = spec.eta_cf * ve_ideal;

    double f_single = out.mdot_single_kg_s * out.exit_velocity_m_s
                    + (out.exit_pressure_pa - pa_pa) * out.exit_area_m2;
    if (f_single < 0.0) f_single = 0.0;

    if (pa_pa > 1e-6) {
        out.pe_over_pa = out.exit_pressure_pa / pa_pa;
        if (out.pe_over_pa < 0.25) {
            out.flow_sep = FlowSepRegime::RuptureZone;
            f_single *= 0.85;
        } else if (out.pe_over_pa < 0.35) {
            out.flow_sep = FlowSepRegime::Warning;
            f_single *= 0.85;
        } else {
            out.flow_sep = FlowSepRegime::Normal;
        }
    } else {
        out.pe_over_pa = std::numeric_limits<double>::infinity();
        out.flow_sep = FlowSepRegime::Normal;
    }

    out.thrust_single_n = f_single;
    out.thrust_total_n = f_single * static_cast<double>(spec.count);
    out.isp_s = (out.mdot_single_kg_s > 0.0)
        ? (out.thrust_single_n / (out.mdot_single_kg_s * constants::g0))
        : 0.0;
    return out;
}

EnginePerformance evaluate_engine_cached(
    const EngineSpec& spec,
    double throttle,
    double pa_pa,
    double cached_exit_mach,
    double cached_pe_over_pc,
    double cached_ve_m_s) {
    EnginePerformance out{};
    const auto& preset = get_propellant_preset(spec.preset);

    out.exit_mach = cached_exit_mach;
    out.exit_area_m2 = spec.expansion_ratio * spec.throat_area_m2;

    if (throttle <= 0.0 || spec.count <= 0) {
        out.pe_over_pa = (pa_pa > 0.0) ? 0.0 : std::numeric_limits<double>::infinity();
        return out;
    }

    const double u = std::clamp(throttle, spec.min_throttle, 1.0);
    const double pc_eff = u * spec.chamber_pressure_pa;

    out.mdot_single_kg_s = (pc_eff * spec.throat_area_m2) / (spec.eta_cstar * preset.cstar_m_s);
    out.mdot_total_kg_s = out.mdot_single_kg_s * static_cast<double>(spec.count);
    out.exit_pressure_pa = pc_eff * cached_pe_over_pc;
    out.exit_velocity_m_s = cached_ve_m_s;

    double f_single = out.mdot_single_kg_s * out.exit_velocity_m_s
                    + (out.exit_pressure_pa - pa_pa) * out.exit_area_m2;
    if (f_single < 0.0) f_single = 0.0;

    if (pa_pa > 1e-6) {
        out.pe_over_pa = out.exit_pressure_pa / pa_pa;
        if (out.pe_over_pa < 0.25) {
            out.flow_sep = FlowSepRegime::RuptureZone;
            f_single *= 0.85;
        } else if (out.pe_over_pa < 0.35) {
            out.flow_sep = FlowSepRegime::Warning;
            f_single *= 0.85;
        } else {
            out.flow_sep = FlowSepRegime::Normal;
        }
    } else {
        out.pe_over_pa = std::numeric_limits<double>::infinity();
        out.flow_sep = FlowSepRegime::Normal;
    }

    out.thrust_single_n = f_single;
    out.thrust_total_n = f_single * static_cast<double>(spec.count);
    out.isp_s = (out.mdot_single_kg_s > 0.0)
        ? (out.thrust_single_n / (out.mdot_single_kg_s * constants::g0))
        : 0.0;
    return out;
}

double compute_tank_surface_area_m2(double radius_m, double length_cyl_m) {
    // Cylindrical shell + two 2:1 ellipsoidal domes (oblate spheroid a=b=R, c=R/2)
    constexpr double kE = 0.86602540378443864676; // sqrt(3)/2
    const double dome_factor = 1.0 + ((1.0 - kE * kE) / (2.0 * kE)) * std::log((1.0 + kE) / (1.0 - kE));
    const double a_domes = 2.0 * constants::PI * radius_m * radius_m * dome_factor;
    const double a_cyl = 2.0 * constants::PI * radius_m * std::max(0.0, length_cyl_m);
    return a_cyl + a_domes;
}

double compute_tank_volume_m3(double radius_m, double length_cyl_m) {
    // Cylinder + two 2:1 ellipsoidal domes (total ellipsoid volume = 4/3 * pi * R^2 * (R/2) = 2/3 * pi * R^3)
    const double v_cyl = constants::PI * radius_m * radius_m * std::max(0.0, length_cyl_m);
    const double v_domes = (2.0 / 3.0) * constants::PI * radius_m * radius_m * radius_m;
    return v_cyl + v_domes;
}

double compute_tank_dry_mass_kg(
    double radius_m,
    double length_cyl_m,
    double operating_pressure_pa,
    const MaterialSpec& mat,
    double cryo_insulation_kg_m2) {
    constexpr double kSafetyFactor = 1.4;
    constexpr double kWeldFactor = 1.18;
    const double t_hoop = (operating_pressure_pa * radius_m * kSafetyFactor) / mat.yield_strength_pa;
    const double t_wall = std::max(mat.min_wall_m, t_hoop);
    const double a_surf = compute_tank_surface_area_m2(radius_m, length_cyl_m);
    const double m_shell = mat.density_kg_m3 * a_surf * t_wall * kWeldFactor;
    const double m_insul = std::max(0.0, cryo_insulation_kg_m2) * a_surf;
    return m_shell + m_insul;
}

double compute_engine_dry_mass_single_kg(double thrust_vac_single_n, double chamber_pressure_pa, double exit_area_single_m2) {
    // docs/PHYSICS_SPEC.md § 4.3: k0 = 18 kg, kF = 115 kg, kA = 42 kg/m^2
    return 18.0
         + 115.0 * std::pow(std::max(0.0, thrust_vac_single_n) / 1.0e5, 0.85)
                 * std::pow(std::max(1.0, chamber_pressure_pa) / 1.0e7, 0.22)
         + 42.0 * std::max(0.0, exit_area_single_m2);
}

} // namespace oberth
