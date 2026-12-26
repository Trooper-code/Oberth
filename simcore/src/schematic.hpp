#pragma once

#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>
#include "atmosphere.hpp"
#include "constants.hpp"
#include "propulsion.hpp"

namespace oberth {

enum class NodeType : uint8_t {
    StructureTruss,
    Engine,
    PropellantTank,
    Decoupler,
    RcsThruster,
    Avionics,
    SensorSuite,
    Battery,
    SolarArray,
    Fairing,
    HeatShield,
    Payload
};

enum class EdgeKind : uint8_t {
    Structural,
    PropellantFeed,
    Power,
    Data
};

struct SchematicNode {
    std::string id;
    NodeType type = NodeType::StructureTruss;
    int32_t stage = 1;
    std::string material = "AL_LI_2195";
    double axial_pos_m = 0.0;
    double length_m = 0.5;
    double diameter_m = 1.0;

    // Computed / explicit mass
    bool has_mass_override = false;
    double mass_override_kg = 0.0;
    double dry_mass_kg = 0.0;

    // Structure limits
    double max_axial_load_n = 1.0e6;
    double max_q_pa = 65000.0;
    double max_q_alpha_pa_rad = 5500.0;

    // Engine fields
    EngineSpec engine_spec{};
    double cached_exit_mach = 1.0;
    double cached_pe_over_pc = 0.0;
    double cached_ve_m_s = 0.0;
    double mount_radius_m = 0.0;
    double gimbal_range_rad = 0.0;
    double gimbal_slew_rad_s = 0.5;
    double thrust_vac_total_n = 0.0;
    double thrust_sl_total_n = 0.0;
    double isp_vac_s = 0.0;
    double isp_sl_s = 0.0;
    double pe_over_pa_est = 0.0;
    int32_t ignitions_remaining = -1;

    // Tank fields
    std::string fluid;
    double ullage_fraction = 0.05;
    double operating_pressure_pa = 300000.0;
    double propellant_mass_kg = 0.0;
    double cryo_insulation_kg_m2 = 0.0;

    // Decoupler
    double separation_impulse_ns = 0.0;

    // RCS
    PropellantPresetId rcs_preset = PropellantPresetId::MONOPROP_N2H4;
    double arm_radius_m = 0.5;
    double thrust_per_axis_n = 0.0;

    // Avionics
    double power_draw_w = 0.0;
    int32_t tick_hz = 50;
    int32_t ram_kb = 2048;
    int32_t max_insns_per_tick = 50000;

    // Sensor suite
    std::string imu_grade = "tactical";
    bool has_star_tracker = false;
    bool has_barometer = false;
    double radar_altimeter_range_m = 0.0;
    double transponder_power_w = 0.0;
    double antenna_gain_dbi = 0.0;

    // Battery / Solar
    double capacity_wh = 0.0;
    double max_discharge_w = 0.0;
    double solar_power_w = 0.0;

    // Fairing / Heat shield
    double nose_half_angle_rad = 0.28;
    double nose_radius_m = 0.18;
    double ablator_mass_kg = 0.0;
    double max_temp_k = 1100.0;
    double q_star_j_kg = 1.8e7;

    // Connected propellant tank indices (for engines and RCS)
    std::vector<size_t> fuel_tank_indices;
    std::vector<size_t> ox_tank_indices;
};

struct SchematicEdge {
    std::string from_id;
    std::string to_id;
    size_t from_idx = 0;
    size_t to_idx = 0;
    EdgeKind kind = EdgeKind::Structural;
    std::string fluid;
};

struct StageAction {
    std::string node_id;
    size_t node_idx = 0;
    std::string op; // "ignite", "shutdown", "separate", "jettison", "deploy"
};

struct StageEvent {
    int32_t index = 0;
    std::string name;
    std::vector<StageAction> actions;
};

struct StageSummary {
    int32_t stage = 0;
    double wet_mass_kg = 0.0;
    double dry_mass_kg = 0.0;
    double stage_propellant_kg = 0.0;
    double stage_dry_mass_kg = 0.0;
    double thrust_vac_n = 0.0;
    double thrust_est_p0_n = 0.0;
    double twr_est_p0 = 0.0;
    double twr_vac = 0.0;
    double isp_vac_s = 0.0;
    double isp_est_p0_s = 0.0;
    double delta_v_vac_m_s = 0.0;
    double delta_v_est_p0_m_s = 0.0;
    double x_cm_wet_m = 0.0;
    double x_cm_dry_m = 0.0;
};

struct CraftSchematic {
    std::string schema_version;
    std::string craft_id;
    std::string name;
    std::string description;
    std::string entry_script;

    std::vector<SchematicNode> nodes;
    std::unordered_map<std::string, size_t> node_index;
    std::vector<SchematicEdge> edges;
    std::vector<StageEvent> staging;

    // Aggregate static analysis at liftoff
    double total_wet_mass_kg = 0.0;
    double total_dry_mass_kg = 0.0;
    double total_propellant_kg = 0.0;
    double total_delta_v_vac_m_s = 0.0;
    double x_cm_liftoff_m = 0.0;
    Vec3 inertia_diag_liftoff{};
    AeroConfig aero_liftoff{};
    double build_cost_usd = 0.0;

    std::vector<StageSummary> stages;
};

struct SchematicValidationResult {
    bool valid = false;
    CraftSchematic schematic;
    std::vector<std::string> errors;
    std::vector<std::string> warnings;
    std::string report_json;
};

// Parse and validate Craft Schematic DSL v1.0.0 JSON
SchematicValidationResult validate_craft_schematic(
    const std::string& schematic_json,
    double est_p0_pa = 101325.0,
    double est_g0 = constants::g0);

// Compute dynamic mass, center of mass, diagonal inertia tensor, and OML AeroConfig for a subset of active nodes
void compute_mass_and_oml(
    const CraftSchematic& craft,
    const std::vector<bool>& node_active,
    const std::vector<double>& tank_prop_kg,
    double& out_mass_kg,
    double& out_x_cm_m,
    Vec3& out_inertia_diag,
    AeroConfig& out_aero);

} // namespace oberth
