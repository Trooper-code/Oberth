#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>
#include "constants.hpp"

struct lua_State;
struct lua_Debug;

namespace oberth {

struct SandboxConfig {
    uint64_t vessel_id = 1;
    size_t ram_bytes = 2048 * 1024;   // Default 2 MiB
    int32_t max_insns_per_tick = 50000;
    int32_t tick_hz = 50;
    std::vector<std::string> engine_ids;
    std::vector<std::string> tank_ids;
};

struct TankSensorReading {
    std::string id;
    double mass_kg = 0.0;
    double fill_fraction = 0.0;
    double pressure_pa = 0.0;
};

struct SensorSnapshot {
    double met_s = 0.0;
    Vec3 imu_accel_b{};      // Specific force in body frame (m/s^2, noisy)
    Vec3 imu_gyro_b{};       // Angular rate in body frame (rad/s, noisy)
    bool star_tracker_valid = false;
    Quat star_tracker_q{1.0, 0.0, 0.0, 0.0};
    double baro_pa = 0.0;
    bool radar_alt_valid = false;
    double radar_alt_m = 0.0;
    std::vector<TankSensorReading> tanks;
    double thermal_wall_temp_k = 288.15;
    double thermal_ablator_frac = 1.0;
    double battery_soc = 1.0;
    double bus_voltage_v = 28.0;
    double solar_draw_w = 0.0;
    bool has_uplink_msg = false;
    std::string uplink_msg;
};

struct EngineCommand {
    double throttle = 0.0;
    bool ignite = false;
    bool shutdown = false;
    double gimbal_pitch_rad = 0.0;
    double gimbal_yaw_rad = 0.0;
};

struct ActuatorCommand {
    std::unordered_map<std::string, EngineCommand> engines;
    Vec3 rcs_torque_b{};             // Normalized [-1, 1] per axis
    std::vector<int32_t> fired_stages;
    std::vector<std::pair<std::string, double>> logs;
};

enum class SandboxTickStatus : uint8_t {
    Ok = 0,
    Overrun = 1,
    Rebooting = 2,
    Oom = 3,
    RuntimeError = 4,
    NoScript = 5
};

class LuaFlightComputer {
public:
    explicit LuaFlightComputer(const SandboxConfig& cfg);
    ~LuaFlightComputer();

    LuaFlightComputer(const LuaFlightComputer&) = delete;
    LuaFlightComputer& operator=(const LuaFlightComputer&) = delete;

    // Load & compile Lua script, run optional init(config)
    // Returns 0 on success, negative sim_status_t on error
    int32_t load_script(const std::string& lua_src, std::string* out_error = nullptr);

    // Execute one onboard flight computer tick: step(dt, sensors, cmd)
    SandboxTickStatus step(double dt, const SensorSnapshot& sensors, ActuatorCommand& out_cmd, std::string* out_error = nullptr);

    size_t memory_used_bytes() const { return alloc_state_.used_bytes; }
    size_t memory_limit_bytes() const { return alloc_state_.max_bytes; }
    uint32_t total_overruns() const { return total_overruns_; }
    uint32_t consecutive_overruns() const { return consecutive_overruns_; }
    double reboot_timer_s() const { return reboot_timer_s_; }
    bool oom_faulted() const { return oom_faulted_; }
    const std::string& loaded_source() const { return loaded_source_; }

    void restore_counters(uint32_t total_ov, uint32_t consec_ov, double reboot_t, bool oom) {
        total_overruns_ = total_ov;
        consecutive_overruns_ = consec_ov;
        reboot_timer_s_ = reboot_t;
        oom_faulted_ = oom;
    }

private:
    struct AllocState {
        size_t used_bytes = 0;
        size_t max_bytes = 2048 * 1024;
        bool oom_hit = false;
    };

    static void* custom_alloc(void* ud, void* ptr, size_t osize, size_t nsize);
    static void instruction_limit_hook(lua_State* L, ::lua_Debug* ar);
    static int readonly_newindex(lua_State* L);
    static int cmd_fire_stage_cb(lua_State* L);
    static int cmd_log_cb(lua_State* L);

    bool init_vm();
    void close_vm();
    void create_sandbox_tables();
    void update_sensors_tables(const SensorSnapshot& s);
    void reset_cmd_tables();
    void read_cmd_tables(ActuatorCommand& out_cmd);

    SandboxConfig cfg_;
    AllocState alloc_state_{};
    lua_State* L_ = nullptr;
    std::string loaded_source_;

    // Registry refs for zero-allocation per-tick table updates
    int ref_step_fn_ = -1;
    int ref_sensors_proxy_ = -1;
    int ref_sensors_raw_ = -1;
    int ref_imu_raw_ = -1;
    int ref_accel_raw_ = -1;
    int ref_gyro_raw_ = -1;
    int ref_st_raw_ = -1;
    int ref_st_q_raw_ = -1;
    int ref_radar_raw_ = -1;
    int ref_prop_raw_ = -1;
    int ref_thermal_raw_ = -1;
    int ref_power_raw_ = -1;
    std::vector<int> ref_tank_raws_;

    int ref_cmd_ = -1;
    int ref_cmd_throttle_ = -1;
    int ref_cmd_ignite_ = -1;
    int ref_cmd_shutdown_ = -1;
    int ref_cmd_gimbal_ = -1;
    std::vector<int> ref_cmd_gimbal_eng_;
    int ref_cmd_rcs_ = -1;

    // Temporary per-tick capture buffers for fire_stage / log closures
    std::vector<int32_t> pending_stages_;
    std::vector<std::pair<std::string, double>> pending_logs_;

    uint32_t total_overruns_ = 0;
    uint32_t consecutive_overruns_ = 0;
    double reboot_timer_s_ = 0.0;
    bool oom_faulted_ = false;
    bool overrun_tripped_this_tick_ = false;
};

} // namespace oberth
