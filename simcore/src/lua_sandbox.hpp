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
    std::vector<EngineCommand> engines_by_idx;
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
    int32_t load_script(const std::string& lua_src, std::string* out_error = nullptr);

    // Execute one onboard flight computer tick: step(dt, sensors, cmd)
    SandboxTickStatus step(
        double dt,
        const SensorSnapshot& sensors,
        ActuatorCommand& out_cmd,
        std::string* out_error = nullptr,
        bool populate_name_map = true);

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

    // Zero-copy userdata proxy descriptor bound to `this`
    enum class ProxyKind : uint8_t {
        SensorsRoot = 0,
        SensorsImu,
        SensorsAccel,
        SensorsGyro,
        SensorsStarTracker,
        SensorsStarTrackerQ,
        SensorsRadar,
        SensorsPropellant,
        SensorsTank,
        SensorsThermal,
        SensorsPower,
        CmdRoot,
        CmdThrottle,
        CmdIgnite,
        CmdShutdown,
        CmdGimbalRoot,
        CmdGimbalEng,
        CmdRcs
    };

    struct ProxyUD {
        LuaFlightComputer* self = nullptr;
        ProxyKind kind = ProxyKind::SensorsRoot;
        uint32_t index = 0;
    };

    static void* custom_alloc(void* ud, void* ptr, size_t osize, size_t nsize);
    static void instruction_limit_hook(lua_State* L, ::lua_Debug* ar);
    static int proxy_index(lua_State* L);
    static int proxy_newindex(lua_State* L);
    static int cmd_fire_stage_cb(lua_State* L);
    static int cmd_log_cb(lua_State* L);

    bool init_vm();
    void close_vm();
    void create_sandbox_proxies();
    int make_proxy(ProxyKind kind, uint32_t index = 0);
    int find_engine_index(const char* name) const;
    int find_tank_index(const char* name) const;

    SandboxConfig cfg_;
    AllocState alloc_state_{};
    lua_State* L_ = nullptr;
    std::string loaded_source_;

    // Active per-tick pointers (zero-copy direct C++ bindings)
    const SensorSnapshot* active_sensors_ = nullptr;
    ActuatorCommand scratch_cmd_{};

    // Registry refs for reusable zero-copy proxies & step function
    int ref_proxy_mt_ = -1;
    int ref_step_fn_ = -1;
    int ref_sensors_root_ = -1;
    int ref_imu_ = -1;
    int ref_accel_ = -1;
    int ref_gyro_ = -1;
    int ref_st_ = -1;
    int ref_st_q_ = -1;
    int ref_radar_ = -1;
    int ref_prop_ = -1;
    std::vector<int> ref_tanks_;
    int ref_thermal_ = -1;
    int ref_power_ = -1;

    int ref_cmd_root_ = -1;
    int ref_cmd_throttle_ = -1;
    int ref_cmd_ignite_ = -1;
    int ref_cmd_shutdown_ = -1;
    int ref_cmd_gimbal_root_ = -1;
    std::vector<int> ref_cmd_gimbal_eng_;
    int ref_cmd_rcs_ = -1;
    int ref_cmd_fire_stage_ = -1;
    int ref_cmd_log_ = -1;

    uint32_t total_overruns_ = 0;
    uint32_t consecutive_overruns_ = 0;
    double reboot_timer_s_ = 0.0;
    bool oom_faulted_ = false;
    bool overrun_tripped_this_tick_ = false;
};

} // namespace oberth
