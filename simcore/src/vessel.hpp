#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>
#include "atmosphere.hpp"
#include "celestial.hpp"
#include "constants.hpp"
#include "lua_sandbox.hpp"
#include "prng.hpp"
#include "propulsion.hpp"
#include "schematic.hpp"
#include "simcore_c_api.h"

namespace oberth {

struct EngineRuntimeState {
    size_t node_idx = 0;
    std::string id;
    bool ignited = false;
    bool ruptured = false;
    double throttle = 0.0;
    double gimbal_pitch_rad = 0.0;
    double gimbal_yaw_rad = 0.0;
    double sep_rupture_timer_s = 0.0;
    int32_t ignitions_remaining = -1;
};

struct Vessel {
    uint64_t id = 0;
    std::string schematic_json;
    std::string lua_source;
    CraftSchematic craft;

    // Anchor-relative split coordinates (docs/PHYSICS_SPEC.md § 2.2)
    uint32_t anchor_body_id = 0;
    Vec3 rel_pos{};
    Vec3 rel_vel{};
    Quat att_q{1.0, 0.0, 0.0, 0.0}; // Body -> Inertial
    Vec3 omega_b{};                 // Body angular velocity (rad/s)

    double met_s = 0.0;
    uint32_t stage_index = 0;
    bool on_pad = false;
    double pad_alt_m = 0.0;
    bool lifted_off = false;
    bool stage_sep_event_flag = false;

    // Active nodes & per-node propellant mass
    std::vector<bool> node_active;
    std::vector<double> tank_prop_kg;
    std::vector<size_t> tank_node_indices;
    std::vector<EngineRuntimeState> engines;
    std::vector<int32_t> executed_stage_events;

    // Dynamic mass/inertia/OML cache
    double total_mass_kg = 1.0;
    double x_cm_m = 0.0;
    Vec3 inertia_diag{1.0, 1.0, 1.0};
    AeroConfig aero_cfg{};
    double dry_mass_sum_kg = 0.0;
    double dry_weighted_x_kg_m = 0.0;
    double total_power_draw_w = 0.0;

    // Cached sensor suite parameters (updated on staging/init)
    bool has_star_tracker = false;
    bool has_barometer = false;
    double radar_max_m = 0.0;
    double imu_decay = 1.0;
    double imu_bg_step = 0.0;
    double imu_ba_step = 0.0;
    double imu_gyro_white = 0.0;
    double imu_accel_white = 0.0;

    // Preallocated RK4 scratch buffers (zero heap allocations per substep)
    std::vector<double> rk4_prop_tmp;
    std::vector<double> rk4_dm1;
    std::vector<double> rk4_dm2;
    std::vector<double> rk4_dm3;
    std::vector<double> rk4_dm4;

    // Thermal & structural failure state
    ThermalConfig thermal_cfg{};
    ThermalState thermal_state{};
    double aero_overload_timer_s = 0.0;

    // Power state
    double battery_energy_j = 0.0;
    double battery_capacity_j = 0.0;

    // Sensor noise PRNG & Gauss-Markov IMU biases (docs/PHYSICS_SPEC.md § 6.1)
    Xoshiro256SS rng_imu;
    Xoshiro256SS rng_aux;
    Vec3 gyro_bias_b{};
    Vec3 accel_bias_b{};
    Vec3 last_non_grav_accel_b{};
    double last_thrust_n = 0.0;
    double last_isp_s = 0.0;
    double last_mach = 0.0;
    double last_q_pa = 0.0;
    double last_aoa_rad = 0.0;

    // Failure & warning bitmasks
    uint32_t failure_flags = SIM_FAIL_NONE;
    uint32_t warning_flags = SIM_WARN_NONE;

    // Embedded LuaJIT flight computer & reusable I/O buffers
    int32_t fc_tick_hz = 50;
    std::unique_ptr<LuaFlightComputer> fc;
    SensorSnapshot sensor_buf{};
    ActuatorCommand cmd_buf{};
    bool fc_has_script = false;

    // Telemetry ring buffer
    std::vector<sim_telem_frame_t> telem_ring;
    size_t telem_head = 0;
    size_t telem_count = 0;
    static constexpr size_t kMaxTelemFrames = 65536;

    // Initialize vessel from validated schematic and spawn config
    bool initialize(
        uint64_t vessel_id,
        uint64_t campaign_seed,
        const std::string& raw_schematic_json,
        const CraftSchematic& validated_craft,
        const sim_spawn_t& spawn,
        const CelestialSystem& celestial,
        std::string* out_error);

    int32_t load_script(const std::string& lua_src, std::string* out_error);

    void recompute_mass_properties();
    void update_dynamic_inertia_fast();

    // Advance vessel by one control tick dt_tick inside [t0, t0 + dt_tick]
    // Returns number of RK4/Verlet substeps executed
    uint32_t step_tick(const CelestialSystem& celestial, double t0, double dt_tick, bool use_segment);

    // Build telemetry frame snapshot at time t_now
    sim_telem_frame_t build_telem_frame(const CelestialSystem& celestial, double t_now, bool use_segment) const;

    void push_telemetry(const sim_telem_frame_t& frame);
    uint32_t drain_telemetry(sim_telem_frame_t* buf, uint32_t cap);

    // Compute orbital elements relative to anchor body
    void compute_orbital_elements(
        const CelestialBody& anchor,
        double& out_apo_alt_m,
        double& out_peri_alt_m,
        double& out_ecc,
        double& out_inc_rad) const;

private:
    void execute_stage_event(int32_t stage_idx);
    void populate_sensors(const CelestialSystem& celestial, double t_now, bool use_segment);
    void step_rk4_substep(const CelestialSystem& celestial, double t_sub, double h, bool use_segment);
    void step_verlet_coast(const CelestialSystem& celestial, double t_sub, double h, bool use_segment);
    void evaluate_forces_and_torques(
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
        bool& out_flow_sep_rupture_zone);
};

} // namespace oberth
