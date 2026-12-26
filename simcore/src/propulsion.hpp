#pragma once

#include <cstdint>
#include <optional>
#include <string>
#include "constants.hpp"

namespace oberth {

enum class PropellantPresetId : uint8_t {
    RP1_LOX = 0,
    CH4_LOX = 1,
    LH2_LOX = 2,
    UDMH_NTO = 3,
    MONOPROP_N2H4 = 4
};

struct PropellantPreset {
    PropellantPresetId id;
    const char* name;
    const char* fuel_fluid;
    const char* ox_fluid;      // "" for monopropellant
    bool is_bipropellant;
    double of_ratio;           // 0 for monoprop
    double chamber_temp_k;     // Tc (K)
    double gamma;              // Exhaust ratio of specific heats
    double molar_mass_kg_mol;  // Exhaust molar mass (kg/mol)
    double fuel_density_kg_m3;
    double ox_density_kg_m3;
    double cstar_m_s;          // Characteristic velocity c* (m/s)
    int32_t default_ignitions; // -1 = unlimited
};

struct MaterialSpec {
    const char* name;
    double density_kg_m3;
    double yield_strength_pa;
    double min_wall_m;
    double cost_per_kg_usd;
};

enum class FlowSepRegime : uint8_t {
    Normal = 0,
    Warning = 1,      // 0.25 <= pe/pa < 0.35
    RuptureZone = 2   // pe/pa < 0.25
};

struct EngineSpec {
    PropellantPresetId preset = PropellantPresetId::CH4_LOX;
    double chamber_pressure_pa = 10e6;
    double throat_area_m2 = 0.005;
    double expansion_ratio = 20.0;
    double eta_cstar = 0.97;
    double eta_cf = 0.97;
    double min_throttle = 0.3;
    int32_t count = 1;
};

struct EnginePerformance {
    double exit_mach = 1.0;
    double exit_area_m2 = 0.0;      // per single nozzle
    double exit_pressure_pa = 0.0;
    double exit_velocity_m_s = 0.0;
    double mdot_single_kg_s = 0.0;
    double mdot_total_kg_s = 0.0;
    double thrust_single_n = 0.0;
    double thrust_total_n = 0.0;
    double isp_s = 0.0;
    double pe_over_pa = 0.0;
    FlowSepRegime flow_sep = FlowSepRegime::Normal;
};

// Lookup helpers
const PropellantPreset& get_propellant_preset(PropellantPresetId id);
std::optional<PropellantPresetId> parse_propellant_preset(const std::string& name);
std::optional<MaterialSpec> parse_material(const std::string& name);
double fluid_density_kg_m3(const std::string& fluid);
bool is_cryogenic_fluid(const std::string& fluid);

// Newton-Raphson supersonic isentropic nozzle exit Mach solver (Me > 1)
double solve_supersonic_exit_mach(double expansion_ratio, double gamma);

// Evaluate engine performance at throttle u in [min_throttle, 1.0] and ambient pressure pa_pa
EnginePerformance evaluate_engine(const EngineSpec& spec, double throttle, double pa_pa, double cached_exit_mach = 0.0);

// Zero-transcendental fast path when exit_mach, pe_over_pc, and ve_m_s are precomputed at validation
EnginePerformance evaluate_engine_cached(
    const EngineSpec& spec,
    double throttle,
    double pa_pa,
    double cached_exit_mach,
    double cached_pe_over_pc,
    double cached_ve_m_s);

// Parametric dry mass models (docs/PHYSICS_SPEC.md § 4.3)
double compute_tank_surface_area_m2(double radius_m, double length_cyl_m);
double compute_tank_volume_m3(double radius_m, double length_cyl_m);
double compute_tank_dry_mass_kg(
    double radius_m,
    double length_cyl_m,
    double operating_pressure_pa,
    const MaterialSpec& mat,
    double cryo_insulation_kg_m2);

double compute_engine_dry_mass_single_kg(double thrust_vac_single_n, double chamber_pressure_pa, double exit_area_single_m2);

} // namespace oberth
