#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <fstream>
#include <sstream>
#include <nlohmann/json.hpp>
#include "schematic.hpp"

using namespace oberth;
using json = nlohmann::json;

namespace {
std::string read_asset_file(const std::string& rel_path) {
    std::string full = std::string(OBERTH_ASSETS_DIR) + "/" + rel_path;
    std::ifstream ifs(full);
    REQUIRE(ifs.good());
    std::ostringstream oss;
    oss << ifs.rdbuf();
    return oss.str();
}
} // namespace

TEST_CASE("Reference LV-01 Kestrel schematic validates cleanly with realistic mass, TWR, delta-v, and cost", "[schematic][kestrel]") {
    std::string raw = read_asset_file("schematics/lv01_kestrel.json");
    auto res = validate_craft_schematic(raw, 101325.0, constants::g0);

    INFO("Errors: " << (res.errors.empty() ? "none" : res.errors[0]));
    REQUIRE(res.valid);
    REQUIRE(res.errors.empty());
    REQUIRE(res.schematic.craft_id == "lv01-kestrel-recon");
    REQUIRE(res.schematic.nodes.size() == 16);
    REQUIRE(res.schematic.staging.size() == 5);

    // Check realistic liftoff mass (~29-33 tonnes), propellant (24,000 + 3,600 + 35 = 27,635 kg)
    REQUIRE(res.schematic.total_propellant_kg == 27635.0);
    REQUIRE(res.schematic.total_wet_mass_kg > 28000.0);
    REQUIRE(res.schematic.total_wet_mass_kg < 34000.0);

    // Check vacuum delta-v (> 9,600 m/s for 200 km LEO) and liftoff TWR (> 1.3)
    REQUIRE(res.schematic.total_delta_v_vac_m_s > 9600.0);
    REQUIRE(res.schematic.stages.size() >= 2);
    REQUIRE(res.schematic.stages[0].twr_est_p0 > 1.3);
    REQUIRE(res.schematic.stages[0].twr_est_p0 < 2.0);
    REQUIRE(res.schematic.build_cost_usd > 100000.0);

    // Report JSON must parse cleanly and contain summary fields
    auto j = json::parse(res.report_json);
    REQUIRE(j["valid"].get<bool>() == true);
    REQUIRE(j["total_delta_v_vac_m_s"].get<double>() > 9600.0);
}

TEST_CASE("Schematic validator rejects structural cycles, disconnected nodes, fluid mismatches, and missing power", "[schematic][validation]") {
    std::string raw = read_asset_file("schematics/lv01_kestrel.json");

    SECTION("Structural cycle is rejected") {
        auto j = json::parse(raw);
        j["edges"].push_back({{"from", "s1_tank_lox"}, {"to", "s1_thrust_struct"}, {"kind", "structural"}});
        auto res = validate_craft_schematic(j.dump());
        REQUIRE(!res.valid);
        REQUIRE(!res.errors.empty());
    }

    SECTION("Disconnected structural node is rejected") {
        auto j = json::parse(raw);
        // Remove structural edge connecting pl_recon_sat
        auto& edges = j["edges"];
        for (auto it = edges.begin(); it != edges.end(); ++it) {
            if ((*it)["kind"] == "structural" && (*it)["to"] == "pl_recon_sat") {
                edges.erase(it);
                break;
            }
        }
        auto res = validate_craft_schematic(j.dump());
        REQUIRE(!res.valid);
    }

    SECTION("Propellant fluid mismatch is rejected") {
        auto j = json::parse(raw);
        for (auto& n : j["nodes"]) {
            if (n["id"] == "s1_tank_lch4") {
                n["fluid"] = "RP1";
            }
        }
        auto res = validate_craft_schematic(j.dump());
        REQUIRE(!res.valid);
    }

    SECTION("Missing power path to avionics is rejected") {
        auto j = json::parse(raw);
        auto& edges = j["edges"];
        for (auto it = edges.begin(); it != edges.end(); ++it) {
            if ((*it)["kind"] == "power" && (*it)["to"] == "s2_avionics") {
                edges.erase(it);
                break;
            }
        }
        auto res = validate_craft_schematic(j.dump());
        REQUIRE(!res.valid);
    }

    SECTION("Invalid staging node reference is rejected") {
        auto j = json::parse(raw);
        j["staging"][0]["actions"][0]["node"] = "nonexistent_engine";
        auto res = validate_craft_schematic(j.dump());
        REQUIRE(!res.valid);
    }
}
