#include "schematic.hpp"
#include <algorithm>
#include <cmath>
#include <map>
#include <nlohmann/json.hpp>
#include <queue>
#include <set>

namespace oberth {

using json = nlohmann::json;

namespace {

std::optional<NodeType> parse_node_type(const std::string& t) {
    if (t == "structure_truss")  return NodeType::StructureTruss;
    if (t == "engine")           return NodeType::Engine;
    if (t == "propellant_tank")  return NodeType::PropellantTank;
    if (t == "decoupler")        return NodeType::Decoupler;
    if (t == "rcs_thruster")     return NodeType::RcsThruster;
    if (t == "avionics")         return NodeType::Avionics;
    if (t == "sensor_suite")     return NodeType::SensorSuite;
    if (t == "battery")          return NodeType::Battery;
    if (t == "solar_array")      return NodeType::SolarArray;
    if (t == "fairing")          return NodeType::Fairing;
    if (t == "heat_shield")      return NodeType::HeatShield;
    if (t == "payload")          return NodeType::Payload;
    return std::nullopt;
}

std::optional<EdgeKind> parse_edge_kind(const std::string& k) {
    if (k == "structural")      return EdgeKind::Structural;
    if (k == "propellant_feed") return EdgeKind::PropellantFeed;
    if (k == "power")           return EdgeKind::Power;
    if (k == "data")            return EdgeKind::Data;
    return std::nullopt;
}

double compute_node_dry_mass(SchematicNode& node, double est_p0_pa, std::vector<std::string>& errors) {
    if (node.has_mass_override && node.mass_override_kg > 0.0) {
        return node.mass_override_kg;
    }

    auto mat_opt = parse_material(node.material);
    MaterialSpec mat = mat_opt.value_or(MaterialSpec{"AL_LI_2195", 2710.0, 500.0e6, 0.0020, 420.0});
    if (!mat_opt.has_value() &&
        (node.type == NodeType::StructureTruss || node.type == NodeType::PropellantTank ||
         node.type == NodeType::Decoupler)) {
        errors.push_back("Node '" + node.id + "': unknown material '" + node.material + "'");
    }

    switch (node.type) {
        case NodeType::PropellantTank: {
            const double radius = 0.5 * std::max(0.05, node.diameter_m);
            return compute_tank_dry_mass_kg(
                radius, node.length_m, node.operating_pressure_pa, mat, node.cryo_insulation_kg_m2);
        }
        case NodeType::Engine: {
            const auto& preset = get_propellant_preset(node.engine_spec.preset);
            node.cached_exit_mach = solve_supersonic_exit_mach(node.engine_spec.expansion_ratio, preset.gamma);
            auto vac = evaluate_engine(node.engine_spec, 1.0, 0.0, node.cached_exit_mach);
            auto sl = evaluate_engine(node.engine_spec, 1.0, est_p0_pa, node.cached_exit_mach);
            node.cached_pe_over_pc = (node.engine_spec.chamber_pressure_pa > 0.0)
                ? (vac.exit_pressure_pa / node.engine_spec.chamber_pressure_pa)
                : 0.0;
            node.cached_ve_m_s = vac.exit_velocity_m_s;
            node.thrust_vac_total_n = vac.thrust_total_n;
            node.thrust_sl_total_n = sl.thrust_total_n;
            node.isp_vac_s = vac.isp_s;
            node.isp_sl_s = sl.isp_s;
            node.pe_over_pa_est = sl.pe_over_pa;
            const double m_single = compute_engine_dry_mass_single_kg(
                vac.thrust_single_n, node.engine_spec.chamber_pressure_pa, vac.exit_area_m2);
            return m_single * static_cast<double>(std::max(1, node.engine_spec.count));
        }
        case NodeType::StructureTruss: {
            // Skin-stringer barrel + thrust frame scaling with max axial load
            const double area = constants::PI * std::max(0.1, node.diameter_m) * std::max(0.1, node.length_m);
            const double m_shell = mat.density_kg_m3 * area * (mat.min_wall_m * 1.4);
            const double m_frame = 0.00018 * std::max(0.0, node.max_axial_load_n);
            return m_shell + m_frame;
        }
        case NodeType::Decoupler: {
            const double area = constants::PI * std::max(0.1, node.diameter_m) * std::max(0.05, node.length_m);
            const double m_shell = mat.density_kg_m3 * area * (mat.min_wall_m * 1.6) * 1.25;
            const double m_mech = 10.0 + 0.015 * std::max(0.0, node.separation_impulse_ns);
            return m_shell + m_mech;
        }
        case NodeType::RcsThruster: {
            return 6.0 + 0.12 * std::max(0.0, node.thrust_per_axis_n);
        }
        case NodeType::Avionics:
        case NodeType::SensorSuite:
        case NodeType::Battery:
        case NodeType::SolarArray:
        case NodeType::Fairing:
        case NodeType::HeatShield:
        case NodeType::Payload: {
            return std::max(0.0, node.dry_mass_kg);
        }
    }
    return 0.0;
}

double compute_node_cost_usd(const SchematicNode& node) {
    auto mat_opt = parse_material(node.material);
    const double mat_cost_kg = mat_opt.has_value() ? mat_opt->cost_per_kg_usd : 420.0;

    switch (node.type) {
        case NodeType::Engine:
            return (120000.0 + 2.2 * node.thrust_vac_total_n) * (1.0 + 0.05 * node.engine_spec.expansion_ratio / 50.0);
        case NodeType::PropellantTank:
            return 15000.0 + node.dry_mass_kg * mat_cost_kg * 1.5;
        case NodeType::StructureTruss:
        case NodeType::Decoupler:
        case NodeType::Fairing:
        case NodeType::HeatShield:
            return 8000.0 + node.dry_mass_kg * mat_cost_kg;
        case NodeType::RcsThruster:
            return 25000.0 + 300.0 * node.thrust_per_axis_n;
        case NodeType::Avionics:
            return 85000.0 + 500.0 * static_cast<double>(node.tick_hz);
        case NodeType::SensorSuite:
            return (node.imu_grade == "navigation" ? 180000.0 : 65000.0)
                 + (node.has_star_tracker ? 45000.0 : 0.0)
                 + (node.radar_altimeter_range_m > 0.0 ? 25000.0 : 0.0);
        case NodeType::Battery:
            return 12000.0 + 4.0 * node.capacity_wh;
        case NodeType::SolarArray:
            return 20000.0 + 35.0 * node.solar_power_w;
        case NodeType::Payload:
            return 250000.0 + 600.0 * node.dry_mass_kg;
    }
    return 0.0;
}

} // namespace

void compute_mass_and_oml(
    const CraftSchematic& craft,
    const std::vector<bool>& node_active,
    const std::vector<double>& tank_prop_kg,
    double& out_mass_kg,
    double& out_x_cm_m,
    Vec3& out_inertia_diag,
    AeroConfig& out_aero) {

    double total_m = 0.0;
    double weighted_x = 0.0;

    double x_min = 1e9;
    double x_max = -1e9;
    double d_max = 0.1;
    double nose_half_angle = 0.45;
    double nose_radius = 0.35;
    bool has_fairing_or_shield = false;
    bool is_blunt = false;
    double max_q = 65000.0;
    double max_q_alpha = 5500.0;

    const size_t n = craft.nodes.size();
    for (size_t i = 0; i < n; ++i) {
        if (!node_active[i]) continue;
        const auto& node = craft.nodes[i];
        double m = node.dry_mass_kg;
        if (node.type == NodeType::PropellantTank && i < tank_prop_kg.size()) {
            m += std::max(0.0, tank_prop_kg[i]);
        }
        total_m += m;
        weighted_x += m * node.axial_pos_m;

        double half_l = 0.5 * std::max(0.1, node.length_m);
        x_min = std::min(x_min, node.axial_pos_m - half_l);
        x_max = std::max(x_max, node.axial_pos_m + half_l);
        if (node.diameter_m > d_max) d_max = node.diameter_m;

        if (node.type == NodeType::StructureTruss) {
            max_q = std::min(max_q, node.max_q_pa);
            max_q_alpha = std::min(max_q_alpha, node.max_q_alpha_pa_rad);
        }
        if (node.type == NodeType::Fairing) {
            has_fairing_or_shield = true;
            nose_half_angle = node.nose_half_angle_rad;
            nose_radius = node.nose_radius_m;
            is_blunt = false;
        } else if (node.type == NodeType::HeatShield && !has_fairing_or_shield) {
            has_fairing_or_shield = true;
            nose_radius = std::max(0.4, node.nose_radius_m);
            is_blunt = true;
        }
    }

    if (total_m <= 1e-6) {
        out_mass_kg = 1.0;
        out_x_cm_m = 0.0;
        out_inertia_diag = {1.0, 1.0, 1.0};
        out_aero = {};
        return;
    }

    const double x_cm = weighted_x / total_m;
    double ixx = 0.0;
    double iyy = 0.0;
    double izz = 0.0;

    for (size_t i = 0; i < n; ++i) {
        if (!node_active[i]) continue;
        const auto& node = craft.nodes[i];
        double m = node.dry_mass_kg;
        if (node.type == NodeType::PropellantTank && i < tank_prop_kg.size()) {
            m += std::max(0.0, tank_prop_kg[i]);
        }
        if (m <= 0.0) continue;

        const double r = 0.5 * std::max(0.2, node.diameter_m);
        const double l = std::max(0.2, node.length_m);
        const double dx = node.axial_pos_m - x_cm;

        // Solid/thick-shell cylinder approximation + parallel-axis theorem
        const double local_ixx = 0.5 * m * r * r;
        const double local_itrans = m * (0.25 * r * r + (1.0 / 12.0) * l * l);
        ixx += local_ixx;
        iyy += local_itrans + m * dx * dx;
        izz += local_itrans + m * dx * dx;
    }

    out_mass_kg = total_m;
    out_x_cm_m = x_cm;
    out_inertia_diag = {std::max(1.0, ixx), std::max(1.0, iyy), std::max(1.0, izz)};

    const double total_len = std::max(0.5, x_max - x_min);
    out_aero.max_diameter_m = d_max;
    out_aero.length_m = total_len;
    out_aero.fineness = total_len / d_max;
    out_aero.ref_area_m2 = 0.25 * constants::PI * d_max * d_max;
    out_aero.nose_half_angle_rad = nose_half_angle;
    out_aero.nose_radius_m = nose_radius;
    out_aero.is_blunt_body = is_blunt;
    out_aero.fin_area_m2 = 0.0;
    // Slender launch vehicle CP sits near mid-body (~46% subsonic, ~54% supersonic from tail)
    out_aero.x_cp_subsonic_m = x_min + 0.46 * total_len;
    out_aero.x_cp_supersonic_m = x_min + 0.54 * total_len;
    out_aero.max_q_pa = max_q;
    out_aero.max_q_alpha_pa_rad = max_q_alpha;
}

SchematicValidationResult validate_craft_schematic(
    const std::string& schematic_json,
    double est_p0_pa,
    double est_g0) {

    SchematicValidationResult res;
    if (est_g0 <= 0.0) est_g0 = constants::g0;
    if (est_p0_pa < 0.0) est_p0_pa = 0.0;

    json j;
    try {
        j = json::parse(schematic_json);
    } catch (const std::exception& ex) {
        res.errors.push_back(std::string("JSON parse error: ") + ex.what());
        res.report_json = json{{"valid", false}, {"errors", res.errors}, {"warnings", res.warnings}}.dump();
        return res;
    }

    if (!j.is_object()) {
        res.errors.push_back("Schematic root must be a JSON object");
        res.report_json = json{{"valid", false}, {"errors", res.errors}, {"warnings", res.warnings}}.dump();
        return res;
    }

    auto& craft = res.schematic;
    craft.schema_version = j.value("schema_version", "");
    craft.craft_id = j.value("craft_id", "");
    craft.name = j.value("name", "");
    craft.description = j.value("description", "");

    if (craft.schema_version != "1.0.0") {
        res.errors.push_back("Unsupported schema_version '" + craft.schema_version + "' (expected '1.0.0')");
    }
    if (craft.craft_id.empty()) {
        res.errors.push_back("Missing required field 'craft_id'");
    }
    if (j.contains("flight_software") && j["flight_software"].is_object()) {
        craft.entry_script = j["flight_software"].value("entry_script", "");
    }

    if (!j.contains("nodes") || !j["nodes"].is_array() || j["nodes"].empty()) {
        res.errors.push_back("Schematic must contain a non-empty 'nodes' array");
        res.report_json = json{{"valid", false}, {"errors", res.errors}, {"warnings", res.warnings}}.dump();
        return res;
    }

    // 1. Parse nodes
    for (const auto& jn : j["nodes"]) {
        if (!jn.is_object()) {
            res.errors.push_back("Node entry must be an object");
            continue;
        }
        SchematicNode node;
        node.id = jn.value("id", "");
        if (node.id.empty()) {
            res.errors.push_back("Node missing required 'id'");
            continue;
        }
        if (craft.node_index.count(node.id) > 0) {
            res.errors.push_back("Duplicate node id '" + node.id + "'");
            continue;
        }
        std::string type_str = jn.value("type", "");
        auto type_opt = parse_node_type(type_str);
        if (!type_opt.has_value()) {
            res.errors.push_back("Node '" + node.id + "': unknown type '" + type_str + "'");
            continue;
        }
        node.type = *type_opt;
        node.stage = jn.value("stage", 1);
        node.material = jn.value("material", "AL_LI_2195");
        node.axial_pos_m = jn.value("axial_pos_m", 0.0);
        node.length_m = jn.value("length_m", 0.5);
        node.diameter_m = jn.value("diameter_m", 1.0);

        if (jn.contains("mass_override_kg") && jn["mass_override_kg"].is_number()) {
            node.has_mass_override = true;
            node.mass_override_kg = jn["mass_override_kg"].get<double>();
        }
        if (jn.contains("mass_kg") && jn["mass_kg"].is_number()) {
            node.dry_mass_kg = jn["mass_kg"].get<double>();
        }

        node.max_axial_load_n = jn.value("max_axial_load_n", 1.0e6);
        node.max_q_pa = jn.value("max_q_pa", 65000.0);
        node.max_q_alpha_pa_rad = jn.value("max_q_alpha_pa_rad", 5500.0);

        if (node.type == NodeType::Engine) {
            std::string preset_str = jn.value("propellant_preset", "");
            auto preset_opt = parse_propellant_preset(preset_str);
            if (!preset_opt.has_value()) {
                res.errors.push_back("Engine '" + node.id + "': unknown propellant_preset '" + preset_str + "'");
            } else {
                node.engine_spec.preset = *preset_opt;
                node.ignitions_remaining = get_propellant_preset(*preset_opt).default_ignitions;
            }
            node.engine_spec.count = jn.value("count", 1);
            node.engine_spec.chamber_pressure_pa = jn.value("chamber_pressure_pa", 10.0e6);
            node.engine_spec.throat_area_m2 = jn.value("throat_area_m2", 0.005);
            node.engine_spec.expansion_ratio = jn.value("expansion_ratio", 20.0);
            node.engine_spec.min_throttle = jn.value("min_throttle", 0.3);
            node.engine_spec.eta_cstar = jn.value("eta_cstar", 0.97);
            node.engine_spec.eta_cf = jn.value("eta_cf", 0.97);
            node.mount_radius_m = jn.value("mount_radius_m", 0.0);
            node.gimbal_range_rad = jn.value("gimbal_range_rad", 0.0);
            node.gimbal_slew_rad_s = jn.value("gimbal_slew_rad_s", 0.5);

            if (node.engine_spec.chamber_pressure_pa <= 0.0 ||
                node.engine_spec.throat_area_m2 <= 0.0 ||
                node.engine_spec.expansion_ratio < 1.0) {
                res.errors.push_back("Engine '" + node.id + "': invalid positive chamber_pressure/throat_area/expansion_ratio");
            }
        } else if (node.type == NodeType::PropellantTank) {
            node.fluid = jn.value("fluid", "");
            node.ullage_fraction = jn.value("ullage_fraction", 0.05);
            node.operating_pressure_pa = jn.value("operating_pressure_pa", 300000.0);
            node.propellant_mass_kg = jn.value("propellant_mass_kg", 0.0);
            node.cryo_insulation_kg_m2 = jn.value("cryo_insulation_kg_m2", 0.0);

            const double rho_f = fluid_density_kg_m3(node.fluid);
            if (rho_f <= 0.0) {
                res.errors.push_back("Tank '" + node.id + "': unknown fluid '" + node.fluid + "'");
            } else {
                const double vol_req = node.propellant_mass_kg / rho_f;
                const double vol_avail = compute_tank_volume_m3(0.5 * node.diameter_m, node.length_m)
                                       * std::max(0.01, 1.0 - node.ullage_fraction);
                if (vol_req > vol_avail * 1.01) {
                    res.errors.push_back(
                        "Tank '" + node.id + "': propellant volume exceeds internal tank capacity");
                }
            }
        } else if (node.type == NodeType::Decoupler) {
            node.separation_impulse_ns = jn.value("separation_impulse_ns", 0.0);
        } else if (node.type == NodeType::RcsThruster) {
            std::string preset_str = jn.value("propellant_preset", "MONOPROP_N2H4");
            auto preset_opt = parse_propellant_preset(preset_str);
            if (!preset_opt.has_value()) {
                res.errors.push_back("RCS '" + node.id + "': unknown propellant_preset '" + preset_str + "'");
            } else {
                node.rcs_preset = *preset_opt;
            }
            node.arm_radius_m = jn.value("arm_radius_m", 0.5);
            node.thrust_per_axis_n = jn.value("thrust_per_axis_n", 20.0);
        } else if (node.type == NodeType::Avionics) {
            node.power_draw_w = jn.value("power_draw_w", 50.0);
            node.tick_hz = jn.value("tick_hz", 50);
            node.ram_kb = jn.value("ram_kb", 2048);
            node.max_insns_per_tick = jn.value("max_insns_per_tick", 50000);
        } else if (node.type == NodeType::SensorSuite) {
            node.power_draw_w = jn.value("power_draw_w", 30.0);
            node.imu_grade = jn.value("imu_grade", "tactical");
            node.has_star_tracker = jn.value("has_star_tracker", false);
            node.has_barometer = jn.value("has_barometer", false);
            node.radar_altimeter_range_m = jn.value("radar_altimeter_range_m", 0.0);
            node.transponder_power_w = jn.value("transponder_power_w", 0.0);
            node.antenna_gain_dbi = jn.value("antenna_gain_dbi", 0.0);
        } else if (node.type == NodeType::Battery) {
            node.capacity_wh = jn.value("capacity_wh", 0.0);
            node.max_discharge_w = jn.value("max_discharge_w", 0.0);
        } else if (node.type == NodeType::SolarArray) {
            node.solar_power_w = jn.value("solar_power_w", 0.0);
        } else if (node.type == NodeType::Fairing || node.type == NodeType::HeatShield) {
            node.nose_half_angle_rad = jn.value("nose_half_angle_rad", 0.28);
            node.nose_radius_m = jn.value("nose_radius_m", 0.18);
            node.ablator_mass_kg = jn.value("ablator_mass_kg", 0.0);
            node.max_temp_k = jn.value("max_temp_k", 1100.0);
            node.q_star_j_kg = jn.value("q_star_j_kg", 1.8e7);
        } else if (node.type == NodeType::Payload) {
            node.power_draw_w = jn.value("power_draw_w", 0.0);
        }

        node.dry_mass_kg = compute_node_dry_mass(node, est_p0_pa, res.errors);
        craft.node_index[node.id] = craft.nodes.size();
        craft.nodes.push_back(std::move(node));
    }

    const size_t n = craft.nodes.size();
    if (n == 0) {
        res.errors.push_back("No valid nodes found");
        res.report_json = json{{"valid", false}, {"errors", res.errors}, {"warnings", res.warnings}}.dump();
        return res;
    }

    // 2. Parse edges
    if (!j.contains("edges") || !j["edges"].is_array()) {
        res.errors.push_back("Schematic missing required 'edges' array");
    } else {
        for (const auto& je : j["edges"]) {
            SchematicEdge edge;
            edge.from_id = je.value("from", "");
            edge.to_id = je.value("to", "");
            std::string kind_str = je.value("kind", "");
            edge.fluid = je.value("fluid", "");

            auto kind_opt = parse_edge_kind(kind_str);
            if (!kind_opt.has_value()) {
                res.errors.push_back("Edge has unknown kind '" + kind_str + "'");
                continue;
            }
            edge.kind = *kind_opt;

            auto it_from = craft.node_index.find(edge.from_id);
            auto it_to = craft.node_index.find(edge.to_id);
            if (it_from == craft.node_index.end() || it_to == craft.node_index.end()) {
                res.errors.push_back("Edge references unknown node: '" + edge.from_id + "' -> '" + edge.to_id + "'");
                continue;
            }
            edge.from_idx = it_from->second;
            edge.to_idx = it_to->second;
            craft.edges.push_back(std::move(edge));
        }
    }

    // 3. Structural DAG validation (acyclic directed + weakly connected)
    {
        std::vector<std::vector<size_t>> dir_adj(n);
        std::vector<std::vector<size_t>> undir_adj(n);
        std::vector<size_t> indegree(n, 0);

        for (const auto& e : craft.edges) {
            if (e.kind != EdgeKind::Structural) continue;
            dir_adj[e.from_idx].push_back(e.to_idx);
            indegree[e.to_idx]++;
            undir_adj[e.from_idx].push_back(e.to_idx);
            undir_adj[e.to_idx].push_back(e.from_idx);
        }

        // Kahn's topological sort for acyclicity
        std::queue<size_t> q;
        for (size_t i = 0; i < n; ++i) {
            if (indegree[i] == 0) q.push(i);
        }
        size_t visited_topo = 0;
        while (!q.empty()) {
            size_t u = q.front();
            q.pop();
            visited_topo++;
            for (size_t v : dir_adj[u]) {
                if (--indegree[v] == 0) q.push(v);
            }
        }
        if (visited_topo != n) {
            res.errors.push_back("Structural graph contains a cycle (must be a DAG)");
        }

        // Weak connectivity BFS from node 0
        std::vector<bool> vis(n, false);
        std::queue<size_t> bfs;
        vis[0] = true;
        bfs.push(0);
        size_t conn_count = 0;
        while (!bfs.empty()) {
            size_t u = bfs.front();
            bfs.pop();
            conn_count++;
            for (size_t v : undir_adj[u]) {
                if (!vis[v]) {
                    vis[v] = true;
                    bfs.push(v);
                }
            }
        }
        if (conn_count != n) {
            for (size_t i = 0; i < n; ++i) {
                if (!vis[i]) {
                    res.errors.push_back("Node '" + craft.nodes[i].id + "' is structurally disconnected");
                }
            }
        }
    }

    // 4. Propellant feed validation & binding
    for (const auto& e : craft.edges) {
        if (e.kind != EdgeKind::PropellantFeed) continue;
        const auto& src = craft.nodes[e.from_idx];
        auto& dst = craft.nodes[e.to_idx];
        if (src.type != NodeType::PropellantTank) {
            res.errors.push_back("propellant_feed source '" + src.id + "' is not a propellant_tank");
            continue;
        }
        if (src.fluid != e.fluid) {
            res.errors.push_back("propellant_feed edge fluid '" + e.fluid + "' mismatches tank '" + src.id + "' fluid '" + src.fluid + "'");
            continue;
        }
        if (dst.type == NodeType::Engine) {
            const auto& preset = get_propellant_preset(dst.engine_spec.preset);
            if (e.fluid == preset.fuel_fluid) {
                dst.fuel_tank_indices.push_back(e.from_idx);
            } else if (preset.is_bipropellant && e.fluid == preset.ox_fluid) {
                dst.ox_tank_indices.push_back(e.from_idx);
            } else {
                res.errors.push_back("propellant_feed fluid '" + e.fluid + "' incompatible with engine '" + dst.id + "' preset '" + preset.name + "'");
            }
        } else if (dst.type == NodeType::RcsThruster) {
            const auto& preset = get_propellant_preset(dst.rcs_preset);
            if (e.fluid == preset.fuel_fluid) {
                dst.fuel_tank_indices.push_back(e.from_idx);
            } else if (preset.is_bipropellant && e.fluid == preset.ox_fluid) {
                dst.ox_tank_indices.push_back(e.from_idx);
            } else {
                res.errors.push_back("propellant_feed fluid '" + e.fluid + "' incompatible with RCS '" + dst.id + "'");
            }
        } else {
            res.errors.push_back("propellant_feed destination '" + dst.id + "' is neither engine nor rcs_thruster");
        }
    }

    for (const auto& node : craft.nodes) {
        if (node.type == NodeType::Engine) {
            const auto& preset = get_propellant_preset(node.engine_spec.preset);
            if (node.fuel_tank_indices.empty()) {
                res.errors.push_back("Engine '" + node.id + "' missing fuel feed (" + preset.fuel_fluid + ")");
            }
            if (preset.is_bipropellant && node.ox_tank_indices.empty()) {
                res.errors.push_back("Engine '" + node.id + "' missing oxidizer feed (" + preset.ox_fluid + ")");
            }
            // Summerfield surface flow separation check
            if (est_p0_pa > 1.0 && node.pe_over_pa_est < 0.35) {
                std::string msg = "Engine '" + node.id + "' (stage " + std::to_string(node.stage)
                    + ") has pe/pa=" + std::to_string(node.pe_over_pa_est)
                    + " at est_p0=" + std::to_string(est_p0_pa) + " Pa (Summerfield flow separation zone)";
                if (node.stage == 1) {
                    res.warnings.push_back("STAGE1_FLOW_SEPARATION: " + msg);
                } else {
                    res.warnings.push_back("VACUUM_STAGE_SL_SEPARATION: " + msg);
                }
            }
        } else if (node.type == NodeType::RcsThruster) {
            if (node.fuel_tank_indices.empty()) {
                res.errors.push_back("RCS '" + node.id + "' missing propellant feed");
            }
        }
    }

    // 5. Power & Data reachability
    {
        std::vector<std::vector<size_t>> pwr_adj(n);
        std::vector<std::vector<size_t>> data_adj(n);
        for (const auto& e : craft.edges) {
            if (e.kind == EdgeKind::Power) pwr_adj[e.from_idx].push_back(e.to_idx);
            if (e.kind == EdgeKind::Data)  data_adj[e.from_idx].push_back(e.to_idx);
        }

        // BFS from all batteries and solar arrays along power edges
        std::vector<bool> powered(n, false);
        std::queue<size_t> pq;
        for (size_t i = 0; i < n; ++i) {
            if (craft.nodes[i].type == NodeType::Battery || craft.nodes[i].type == NodeType::SolarArray) {
                powered[i] = true;
                pq.push(i);
            }
        }
        while (!pq.empty()) {
            size_t u = pq.front();
            pq.pop();
            for (size_t v : pwr_adj[u]) {
                if (!powered[v]) {
                    powered[v] = true;
                    pq.push(v);
                }
            }
        }

        // BFS from all avionics along data edges
        std::vector<bool> has_data(n, false);
        std::queue<size_t> dq;
        bool any_avionics = false;
        for (size_t i = 0; i < n; ++i) {
            if (craft.nodes[i].type == NodeType::Avionics) {
                any_avionics = true;
                has_data[i] = true;
                dq.push(i);
            }
        }
        while (!dq.empty()) {
            size_t u = dq.front();
            dq.pop();
            for (size_t v : data_adj[u]) {
                if (!has_data[v]) {
                    has_data[v] = true;
                    dq.push(v);
                }
            }
        }

        if (!any_avionics) {
            res.errors.push_back("Schematic must contain at least one avionics node");
        }
        for (size_t i = 0; i < n; ++i) {
            const auto& node = craft.nodes[i];
            if ((node.type == NodeType::Avionics || node.type == NodeType::SensorSuite) && !powered[i]) {
                res.errors.push_back("Node '" + node.id + "' has no power path from any battery or solar_array");
            }
            if ((node.type == NodeType::Engine || node.type == NodeType::RcsThruster ||
                 node.type == NodeType::Decoupler || node.type == NodeType::SensorSuite) && !has_data[i]) {
                res.errors.push_back("Node '" + node.id + "' has no data path from avionics");
            }
        }
    }

    // 6. Staging table validation
    if (j.contains("staging") && j["staging"].is_array()) {
        const std::set<std::string> valid_ops = {"ignite", "shutdown", "separate", "jettison", "deploy"};
        for (const auto& js : j["staging"]) {
            StageEvent ev;
            ev.index = js.value("index", -1);
            ev.name = js.value("name", "");
            if (ev.index < 0) {
                res.errors.push_back("Staging event missing non-negative 'index'");
            }
            if (js.contains("actions") && js["actions"].is_array()) {
                for (const auto& ja : js["actions"]) {
                    StageAction act;
                    act.node_id = ja.value("node", "");
                    act.op = ja.value("op", "");
                    auto it = craft.node_index.find(act.node_id);
                    if (it == craft.node_index.end()) {
                        res.errors.push_back("Staging event '" + ev.name + "' references unknown node '" + act.node_id + "'");
                        continue;
                    }
                    if (valid_ops.count(act.op) == 0) {
                        res.errors.push_back("Staging event '" + ev.name + "' has invalid op '" + act.op + "'");
                        continue;
                    }
                    act.node_idx = it->second;
                    ev.actions.push_back(std::move(act));
                }
            }
            craft.staging.push_back(std::move(ev));
        }
        std::sort(craft.staging.begin(), craft.staging.end(),
            [](const StageEvent& a, const StageEvent& b) { return a.index < b.index; });
    }

    // 7. Mass, Inertia, OML, per-stage Delta-V, and Cost closure
    std::vector<bool> all_active(n, true);
    std::vector<double> full_prop(n, 0.0);
    double tot_dry = 0.0;
    double tot_prop = 0.0;
    double tot_cost = 0.0;
    std::set<int32_t> stage_nums;

    for (size_t i = 0; i < n; ++i) {
        const auto& node = craft.nodes[i];
        tot_dry += node.dry_mass_kg;
        if (node.type == NodeType::PropellantTank) {
            full_prop[i] = node.propellant_mass_kg;
            tot_prop += node.propellant_mass_kg;
        }
        tot_cost += compute_node_cost_usd(node);
        stage_nums.insert(node.stage);
    }

    craft.total_dry_mass_kg = tot_dry;
    craft.total_propellant_kg = tot_prop;
    craft.total_wet_mass_kg = tot_dry + tot_prop;
    craft.build_cost_usd = tot_cost;

    compute_mass_and_oml(
        craft, all_active, full_prop,
        craft.total_wet_mass_kg, craft.x_cm_liftoff_m,
        craft.inertia_diag_liftoff, craft.aero_liftoff);

    // Per-stage summary (for each stage that has a main engine)
    double sum_dv_vac = 0.0;
    for (int32_t st : stage_nums) {
        double f_vac = 0.0;
        double f_sl = 0.0;
        double mdot_vac = 0.0;
        double mdot_sl = 0.0;
        bool has_engine = false;

        std::vector<bool> stage_active(n, false);
        std::vector<double> stage_prop_wet(n, 0.0);
        std::vector<double> stage_prop_dry(n, 0.0);
        double st_prop = 0.0;
        double st_dry = 0.0;

        for (size_t i = 0; i < n; ++i) {
            const auto& node = craft.nodes[i];
            if (node.stage >= st) {
                stage_active[i] = true;
                if (node.type == NodeType::PropellantTank) {
                    stage_prop_wet[i] = node.propellant_mass_kg;
                    // For stage burnout, drain only main-engine propellant tanks belonging to stage `st`
                    bool is_rcs_tank = (node.fluid == "N2H4");
                    if (node.stage == st && !is_rcs_tank) {
                        st_prop += node.propellant_mass_kg;
                        stage_prop_dry[i] = 0.0;
                    } else {
                        stage_prop_dry[i] = node.propellant_mass_kg;
                    }
                }
            }
            if (node.stage == st) {
                st_dry += node.dry_mass_kg;
                if (node.type == NodeType::Engine) {
                    has_engine = true;
                    auto pv = evaluate_engine(node.engine_spec, 1.0, 0.0, node.cached_exit_mach);
                    auto ps = evaluate_engine(node.engine_spec, 1.0, est_p0_pa, node.cached_exit_mach);
                    f_vac += pv.thrust_total_n;
                    f_sl += ps.thrust_total_n;
                    mdot_vac += pv.mdot_total_kg_s;
                    mdot_sl += ps.mdot_total_kg_s;
                }
            }
        }

        if (!has_engine) continue;

        double m_wet = 0.0, m_dry = 0.0, xcm_w = 0.0, xcm_d = 0.0;
        Vec3 inertia_tmp{};
        AeroConfig aero_tmp{};
        compute_mass_and_oml(craft, stage_active, stage_prop_wet, m_wet, xcm_w, inertia_tmp, aero_tmp);
        compute_mass_and_oml(craft, stage_active, stage_prop_dry, m_dry, xcm_d, inertia_tmp, aero_tmp);

        StageSummary ss;
        ss.stage = st;
        ss.wet_mass_kg = m_wet;
        ss.dry_mass_kg = m_dry;
        ss.stage_propellant_kg = st_prop;
        ss.stage_dry_mass_kg = st_dry;
        ss.thrust_vac_n = f_vac;
        ss.thrust_est_p0_n = f_sl;
        ss.twr_vac = (m_wet > 0.0) ? (f_vac / (m_wet * est_g0)) : 0.0;
        ss.twr_est_p0 = (m_wet > 0.0) ? (f_sl / (m_wet * est_g0)) : 0.0;
        ss.isp_vac_s = (mdot_vac > 0.0) ? (f_vac / (mdot_vac * constants::g0)) : 0.0;
        ss.isp_est_p0_s = (mdot_sl > 0.0) ? (f_sl / (mdot_sl * constants::g0)) : 0.0;
        if (m_wet > m_dry && m_dry > 0.0) {
            ss.delta_v_vac_m_s = ss.isp_vac_s * constants::g0 * std::log(m_wet / m_dry);
            ss.delta_v_est_p0_m_s = ss.isp_est_p0_s * constants::g0 * std::log(m_wet / m_dry);
        }
        ss.x_cm_wet_m = xcm_w;
        ss.x_cm_dry_m = xcm_d;
        sum_dv_vac += ss.delta_v_vac_m_s;
        craft.stages.push_back(ss);
    }
    craft.total_delta_v_vac_m_s = sum_dv_vac;

    res.valid = res.errors.empty();

    // Build structured JSON validation report
    json j_stages = json::array();
    for (const auto& s : craft.stages) {
        j_stages.push_back({
            {"stage", s.stage},
            {"wet_mass_kg", s.wet_mass_kg},
            {"dry_mass_kg", s.dry_mass_kg},
            {"stage_propellant_kg", s.stage_propellant_kg},
            {"stage_dry_mass_kg", s.stage_dry_mass_kg},
            {"thrust_vac_n", s.thrust_vac_n},
            {"thrust_est_p0_n", s.thrust_est_p0_n},
            {"twr_vac", s.twr_vac},
            {"twr_est_p0", s.twr_est_p0},
            {"isp_vac_s", s.isp_vac_s},
            {"isp_est_p0_s", s.isp_est_p0_s},
            {"delta_v_vac_m_s", s.delta_v_vac_m_s},
            {"delta_v_est_p0_m_s", s.delta_v_est_p0_m_s},
            {"x_cm_wet_m", s.x_cm_wet_m},
            {"x_cm_dry_m", s.x_cm_dry_m}
        });
    }

    json report = {
        {"valid", res.valid},
        {"craft_id", craft.craft_id},
        {"name", craft.name},
        {"total_wet_mass_kg", craft.total_wet_mass_kg},
        {"total_dry_mass_kg", craft.total_dry_mass_kg},
        {"total_propellant_kg", craft.total_propellant_kg},
        {"total_delta_v_vac_m_s", craft.total_delta_v_vac_m_s},
        {"x_cm_liftoff_m", craft.x_cm_liftoff_m},
        {"x_cp_subsonic_m", craft.aero_liftoff.x_cp_subsonic_m},
        {"x_cp_supersonic_m", craft.aero_liftoff.x_cp_supersonic_m},
        {"oml_length_m", craft.aero_liftoff.length_m},
        {"oml_diameter_m", craft.aero_liftoff.max_diameter_m},
        {"fineness", craft.aero_liftoff.fineness},
        {"build_cost_usd", craft.build_cost_usd},
        {"stages", j_stages},
        {"errors", res.errors},
        {"warnings", res.warnings}
    };
    res.report_json = report.dump(2);
    return res;
}

} // namespace oberth
