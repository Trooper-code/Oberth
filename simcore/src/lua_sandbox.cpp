#include "lua_sandbox.hpp"
#include "simcore_c_api.h"

#include <algorithm>
#include <cstdlib>
#include <cstring>

extern "C" {
#include <lua.h>
#include <lauxlib.h>
#include <lualib.h>
}

namespace oberth {

namespace {

static char kSelfRegistryKey = 0;

void open_lib(lua_State* L, const char* name, lua_CFunction fn) {
    lua_pushcfunction(L, fn);
    lua_pushstring(L, name);
    lua_call(L, 1, 0);
}

void set_field_number(lua_State* L, int tbl_idx, const char* key, double val) {
    lua_pushnumber(L, val);
    lua_setfield(L, tbl_idx < 0 ? tbl_idx - 1 : tbl_idx, key);
}

void set_field_bool(lua_State* L, int tbl_idx, const char* key, bool val) {
    lua_pushboolean(L, val ? 1 : 0);
    lua_setfield(L, tbl_idx < 0 ? tbl_idx - 1 : tbl_idx, key);
}

// Create a read-only proxy table backed by raw_tbl (at top of stack on entry).
// Leaves proxy table on top of stack (raw_tbl popped).
void wrap_readonly_proxy(lua_State* L, lua_CFunction newindex_fn) {
    // Stack: [..., raw_tbl]
    lua_newtable(L); // proxy
    lua_newtable(L); // metatable
    lua_pushvalue(L, -3); // raw_tbl
    lua_setfield(L, -2, "__index");
    lua_pushcfunction(L, newindex_fn);
    lua_setfield(L, -2, "__newindex");
    lua_pushboolean(L, 0);
    lua_setfield(L, -2, "__metatable"); // Hide metatable from script
    lua_setmetatable(L, -2); // proxy mt = metatable
    lua_remove(L, -2); // remove raw_tbl, leave proxy
}

} // namespace

void* LuaFlightComputer::custom_alloc(void* ud, void* ptr, size_t osize, size_t nsize) {
    auto* st = static_cast<AllocState*>(ud);
    const size_t old_bytes = (ptr == nullptr) ? 0 : osize;

    if (nsize == 0) {
        if (ptr != nullptr) {
            std::free(ptr);
            st->used_bytes = (st->used_bytes >= old_bytes) ? (st->used_bytes - old_bytes) : 0;
        }
        return nullptr;
    }

    const size_t base_bytes = (st->used_bytes >= old_bytes) ? (st->used_bytes - old_bytes) : 0;
    if (nsize > st->max_bytes || base_bytes > st->max_bytes - nsize) {
        st->oom_hit = true;
        return nullptr;
    }

    void* new_ptr = std::realloc(ptr, nsize);
    if (new_ptr == nullptr) {
        st->oom_hit = true;
        return nullptr;
    }

    st->used_bytes = base_bytes + nsize;
    return new_ptr;
}

void LuaFlightComputer::instruction_limit_hook(lua_State* L, lua_Debug* /*ar*/) {
    lua_pushlightuserdata(L, &kSelfRegistryKey);
    lua_rawget(L, LUA_REGISTRYINDEX);
    auto* self = static_cast<LuaFlightComputer*>(lua_touserdata(L, -1));
    lua_pop(L, 1);
    if (self != nullptr) {
        self->overrun_tripped_this_tick_ = true;
    }
    luaL_error(L, "WARN_FC_OVERRUN: flight computer instruction budget exceeded");
}

int LuaFlightComputer::readonly_newindex(lua_State* L) {
    return luaL_error(L, "sensors table is read-only");
}

int LuaFlightComputer::cmd_fire_stage_cb(lua_State* L) {
    lua_pushlightuserdata(L, &kSelfRegistryKey);
    lua_rawget(L, LUA_REGISTRYINDEX);
    auto* self = static_cast<LuaFlightComputer*>(lua_touserdata(L, -1));
    lua_pop(L, 1);

    int32_t stage_idx = static_cast<int32_t>(luaL_checkinteger(L, 1));
    if (self != nullptr) {
        self->pending_stages_.push_back(stage_idx);
    }
    return 0;
}

int LuaFlightComputer::cmd_log_cb(lua_State* L) {
    lua_pushlightuserdata(L, &kSelfRegistryKey);
    lua_rawget(L, LUA_REGISTRYINDEX);
    auto* self = static_cast<LuaFlightComputer*>(lua_touserdata(L, -1));
    lua_pop(L, 1);

    const char* tag = luaL_checkstring(L, 1);
    double val = luaL_checknumber(L, 2);
    if (self != nullptr && self->pending_logs_.size() < 64) {
        self->pending_logs_.emplace_back(tag ? tag : "", val);
    }
    return 0;
}

LuaFlightComputer::LuaFlightComputer(const SandboxConfig& cfg) : cfg_(cfg) {
    alloc_state_.max_bytes = std::max<size_t>(cfg.ram_bytes, 256 * 1024);
    alloc_state_.used_bytes = 0;
    alloc_state_.oom_hit = false;
}

LuaFlightComputer::~LuaFlightComputer() {
    close_vm();
}

void LuaFlightComputer::close_vm() {
    if (L_ != nullptr) {
        lua_close(L_);
        L_ = nullptr;
    }
    ref_step_fn_ = -1;
    ref_sensors_proxy_ = -1;
    ref_sensors_raw_ = -1;
    ref_imu_raw_ = -1;
    ref_accel_raw_ = -1;
    ref_gyro_raw_ = -1;
    ref_st_raw_ = -1;
    ref_st_q_raw_ = -1;
    ref_radar_raw_ = -1;
    ref_prop_raw_ = -1;
    ref_thermal_raw_ = -1;
    ref_power_raw_ = -1;
    ref_tank_raws_.clear();
    ref_cmd_ = -1;
    ref_cmd_throttle_ = -1;
    ref_cmd_ignite_ = -1;
    ref_cmd_shutdown_ = -1;
    ref_cmd_gimbal_ = -1;
    ref_cmd_gimbal_eng_.clear();
    ref_cmd_rcs_ = -1;
    alloc_state_.used_bytes = 0;
    alloc_state_.oom_hit = false;
}

bool LuaFlightComputer::init_vm() {
    close_vm();
    oom_faulted_ = false;
    L_ = lua_newstate(custom_alloc, &alloc_state_);
    if (L_ == nullptr) {
        oom_faulted_ = true;
        return false;
    }

    // Store pointer to self in registry
    lua_pushlightuserdata(L_, &kSelfRegistryKey);
    lua_pushlightuserdata(L_, this);
    lua_rawset(L_, LUA_REGISTRYINDEX);

    // Whitelisted standard libraries ONLY (docs/ARCHITECTURE.md § 4.1)
    // Explicitly NOT opening: io, os, package, debug, jit, ffi
    open_lib(L_, "", luaopen_base);
    open_lib(L_, LUA_MATHLIBNAME, luaopen_math);
    open_lib(L_, LUA_TABLIBNAME, luaopen_table);
    open_lib(L_, LUA_STRLIBNAME, luaopen_string);
    open_lib(L_, LUA_BITLIBNAME, luaopen_bit);

    // Strip unsafe base globals
    const char* blocked_globals[] = {
        "dofile", "loadfile", "collectgarbage", "getfenv", "setfenv",
        "load", "loadstring", "newproxy", "module", "require",
        "os", "io", "package", "debug", "jit", "ffi", "print"
    };
    for (const char* name : blocked_globals) {
        lua_pushnil(L_);
        lua_setglobal(L_, name);
    }

    // Strip string.dump
    lua_getglobal(L_, "string");
    if (lua_istable(L_, -1)) {
        lua_pushnil(L_);
        lua_setfield(L_, -2, "dump");
    }
    lua_pop(L_, 1);

    // Deterministic math.randomseed(vessel_id)
    lua_getglobal(L_, "math");
    if (lua_istable(L_, -1)) {
        lua_getfield(L_, -1, "randomseed");
        if (lua_isfunction(L_, -1)) {
            lua_pushnumber(L_, static_cast<double>(cfg_.vessel_id));
            lua_call(L_, 1, 0);
        } else {
            lua_pop(L_, 1);
        }
    }
    lua_pop(L_, 1);

    // Expose metadata `fc` global table
    lua_newtable(L_);
    lua_pushstring(L_, "luajit-2.1");
    lua_setfield(L_, -2, "runtime");
    lua_pushnumber(L_, static_cast<double>(cfg_.vessel_id));
    lua_setfield(L_, -2, "vessel_id");
    lua_pushnumber(L_, static_cast<double>(cfg_.tick_hz));
    lua_setfield(L_, -2, "tick_hz");
    lua_setglobal(L_, "fc");

    create_sandbox_tables();
    return !alloc_state_.oom_hit;
}

void LuaFlightComputer::create_sandbox_tables() {
    auto make_subtable = [&](int& out_raw_ref) {
        lua_newtable(L_); // raw
        lua_pushvalue(L_, -1);
        out_raw_ref = luaL_ref(L_, LUA_REGISTRYINDEX);
        wrap_readonly_proxy(L_, readonly_newindex);
        // Leaves proxy on stack
    };

    // Build sensors hierarchy
    lua_newtable(L_); // sensors_raw
    lua_pushvalue(L_, -1);
    ref_sensors_raw_ = luaL_ref(L_, LUA_REGISTRYINDEX);

    // sensors.imu = { accel_b = {x,y,z}, gyro_b = {x,y,z} }
    make_subtable(ref_imu_raw_);
    lua_rawgeti(L_, LUA_REGISTRYINDEX, ref_imu_raw_);
    make_subtable(ref_accel_raw_);
    lua_setfield(L_, -2, "accel_b");
    make_subtable(ref_gyro_raw_);
    lua_setfield(L_, -2, "gyro_b");
    lua_pop(L_, 1); // pop imu_raw
    lua_setfield(L_, -2, "imu");

    // sensors.star_tracker = { valid, q = {w,x,y,z} }
    make_subtable(ref_st_raw_);
    lua_rawgeti(L_, LUA_REGISTRYINDEX, ref_st_raw_);
    make_subtable(ref_st_q_raw_);
    lua_setfield(L_, -2, "q");
    lua_pop(L_, 1);
    lua_setfield(L_, -2, "star_tracker");

    // sensors.radar_alt_m = { valid, alt_m }
    make_subtable(ref_radar_raw_);
    lua_setfield(L_, -2, "radar_alt_m");

    // sensors.propellant = { [tank_id] = { mass_kg, fill_fraction, pressure_pa } }
    make_subtable(ref_prop_raw_);
    lua_rawgeti(L_, LUA_REGISTRYINDEX, ref_prop_raw_);
    ref_tank_raws_.resize(cfg_.tank_ids.size(), -1);
    for (size_t i = 0; i < cfg_.tank_ids.size(); ++i) {
        make_subtable(ref_tank_raws_[i]);
        lua_setfield(L_, -2, cfg_.tank_ids[i].c_str());
    }
    lua_pop(L_, 1);
    lua_setfield(L_, -2, "propellant");

    // sensors.thermal = { wall_temp_k, ablator_fraction }
    make_subtable(ref_thermal_raw_);
    lua_setfield(L_, -2, "thermal");

    // sensors.power = { battery_soc, bus_voltage_v, solar_draw_w }
    make_subtable(ref_power_raw_);
    lua_setfield(L_, -2, "power");

    // Wrap top-level sensors_raw in read-only proxy
    wrap_readonly_proxy(L_, readonly_newindex);
    ref_sensors_proxy_ = luaL_ref(L_, LUA_REGISTRYINDEX);

    // Build reusable cmd table
    lua_newtable(L_); // cmd
    lua_newtable(L_); // throttle
    lua_pushvalue(L_, -1);
    ref_cmd_throttle_ = luaL_ref(L_, LUA_REGISTRYINDEX);
    lua_setfield(L_, -2, "throttle");

    lua_newtable(L_); // ignite
    lua_pushvalue(L_, -1);
    ref_cmd_ignite_ = luaL_ref(L_, LUA_REGISTRYINDEX);
    lua_setfield(L_, -2, "ignite");

    lua_newtable(L_); // shutdown
    lua_pushvalue(L_, -1);
    ref_cmd_shutdown_ = luaL_ref(L_, LUA_REGISTRYINDEX);
    lua_setfield(L_, -2, "shutdown");

    lua_newtable(L_); // gimbal
    ref_cmd_gimbal_eng_.resize(cfg_.engine_ids.size(), -1);
    for (size_t i = 0; i < cfg_.engine_ids.size(); ++i) {
        lua_newtable(L_);
        set_field_number(L_, -1, "pitch_rad", 0.0);
        set_field_number(L_, -1, "yaw_rad", 0.0);
        lua_pushvalue(L_, -1);
        ref_cmd_gimbal_eng_[i] = luaL_ref(L_, LUA_REGISTRYINDEX);
        lua_setfield(L_, -2, cfg_.engine_ids[i].c_str());
    }
    lua_pushvalue(L_, -1);
    ref_cmd_gimbal_ = luaL_ref(L_, LUA_REGISTRYINDEX);
    lua_setfield(L_, -2, "gimbal");

    lua_newtable(L_); // rcs_torque_b
    set_field_number(L_, -1, "x", 0.0);
    set_field_number(L_, -1, "y", 0.0);
    set_field_number(L_, -1, "z", 0.0);
    lua_pushvalue(L_, -1);
    ref_cmd_rcs_ = luaL_ref(L_, LUA_REGISTRYINDEX);
    lua_setfield(L_, -2, "rcs_torque_b");

    lua_pushcfunction(L_, cmd_fire_stage_cb);
    lua_setfield(L_, -2, "fire_stage");

    lua_pushcfunction(L_, cmd_log_cb);
    lua_setfield(L_, -2, "log");

    ref_cmd_ = luaL_ref(L_, LUA_REGISTRYINDEX);
}

int32_t LuaFlightComputer::load_script(const std::string& lua_src, std::string* out_error) {
    if (!init_vm()) {
        if (out_error) *out_error = "ERR_FC_OOM: failed to initialize LuaJIT VM within RAM limit";
        return SIM_ERR_LUA_OOM;
    }

    int load_rc = luaL_loadbuffer(L_, lua_src.data(), lua_src.size(), "=flight_computer");
    if (load_rc != 0) {
        if (load_rc == LUA_ERRMEM || alloc_state_.oom_hit) {
            oom_faulted_ = true;
            if (out_error) *out_error = "ERR_FC_OOM: out of memory compiling script";
            return SIM_ERR_LUA_OOM;
        }
        const char* msg = lua_tostring(L_, -1);
        if (out_error) *out_error = msg ? msg : "Lua compile error";
        lua_pop(L_, 1);
        return SIM_ERR_LUA_COMPILE;
    }

    overrun_tripped_this_tick_ = false;
    lua_sethook(L_, instruction_limit_hook, LUA_MASKCOUNT, cfg_.max_insns_per_tick * 4);
    int run_rc = lua_pcall(L_, 0, 0, 0);
    lua_sethook(L_, nullptr, 0, 0);

    if (run_rc != 0) {
        if (run_rc == LUA_ERRMEM || alloc_state_.oom_hit) {
            oom_faulted_ = true;
            if (out_error) *out_error = "ERR_FC_OOM: out of memory loading script";
            return SIM_ERR_LUA_OOM;
        }
        const char* msg = lua_tostring(L_, -1);
        if (out_error) *out_error = msg ? msg : "Lua load runtime error";
        lua_pop(L_, 1);
        return SIM_ERR_LUA_RUNTIME;
    }

    // Optional init(config)
    lua_getglobal(L_, "init");
    if (lua_isfunction(L_, -1)) {
        lua_newtable(L_);
        set_field_number(L_, -1, "vessel_id", static_cast<double>(cfg_.vessel_id));
        set_field_number(L_, -1, "tick_hz", static_cast<double>(cfg_.tick_hz));

        overrun_tripped_this_tick_ = false;
        lua_sethook(L_, instruction_limit_hook, LUA_MASKCOUNT, cfg_.max_insns_per_tick * 4);
        int init_rc = lua_pcall(L_, 1, 0, 0);
        lua_sethook(L_, nullptr, 0, 0);

        if (init_rc != 0) {
            if (init_rc == LUA_ERRMEM || alloc_state_.oom_hit) {
                oom_faulted_ = true;
                if (out_error) *out_error = "ERR_FC_OOM: out of memory in init()";
                return SIM_ERR_LUA_OOM;
            }
            const char* msg = lua_tostring(L_, -1);
            if (out_error) *out_error = msg ? msg : "Lua init() error";
            lua_pop(L_, 1);
            return SIM_ERR_LUA_RUNTIME;
        }
    } else {
        lua_pop(L_, 1);
    }

    // Cache `step` function reference
    lua_getglobal(L_, "step");
    if (!lua_isfunction(L_, -1)) {
        lua_pop(L_, 1);
        if (out_error) *out_error = "Script must define global function step(dt, sensors, cmd)";
        return SIM_ERR_LUA_COMPILE;
    }
    ref_step_fn_ = luaL_ref(L_, LUA_REGISTRYINDEX);
    loaded_source_ = lua_src;
    return SIM_OK;
}

void LuaFlightComputer::update_sensors_tables(const SensorSnapshot& s) {
    lua_rawgeti(L_, LUA_REGISTRYINDEX, ref_sensors_raw_);
    set_field_number(L_, -1, "met", s.met_s);
    set_field_number(L_, -1, "baro_pa", s.baro_pa);
    if (s.has_uplink_msg) {
        lua_pushlstring(L_, s.uplink_msg.data(), s.uplink_msg.size());
        lua_setfield(L_, -2, "uplink_msg");
    } else {
        lua_pushnil(L_);
        lua_setfield(L_, -2, "uplink_msg");
    }
    lua_pop(L_, 1);

    lua_rawgeti(L_, LUA_REGISTRYINDEX, ref_accel_raw_);
    set_field_number(L_, -1, "x", s.imu_accel_b.x);
    set_field_number(L_, -1, "y", s.imu_accel_b.y);
    set_field_number(L_, -1, "z", s.imu_accel_b.z);
    lua_pop(L_, 1);

    lua_rawgeti(L_, LUA_REGISTRYINDEX, ref_gyro_raw_);
    set_field_number(L_, -1, "x", s.imu_gyro_b.x);
    set_field_number(L_, -1, "y", s.imu_gyro_b.y);
    set_field_number(L_, -1, "z", s.imu_gyro_b.z);
    lua_pop(L_, 1);

    lua_rawgeti(L_, LUA_REGISTRYINDEX, ref_st_raw_);
    set_field_bool(L_, -1, "valid", s.star_tracker_valid);
    lua_pop(L_, 1);

    lua_rawgeti(L_, LUA_REGISTRYINDEX, ref_st_q_raw_);
    set_field_number(L_, -1, "w", s.star_tracker_q.w);
    set_field_number(L_, -1, "x", s.star_tracker_q.x);
    set_field_number(L_, -1, "y", s.star_tracker_q.y);
    set_field_number(L_, -1, "z", s.star_tracker_q.z);
    lua_pop(L_, 1);

    lua_rawgeti(L_, LUA_REGISTRYINDEX, ref_radar_raw_);
    set_field_bool(L_, -1, "valid", s.radar_alt_valid);
    set_field_number(L_, -1, "alt_m", s.radar_alt_m);
    lua_pop(L_, 1);

    // Update propellant tank sensors in-place (ordered matching cfg_.tank_ids)
    for (size_t i = 0; i < cfg_.tank_ids.size(); ++i) {
        if (ref_tank_raws_[i] < 0) continue;
        double mass = 0.0, frac = 0.0, press = 0.0;
        if (i < s.tanks.size() && s.tanks[i].id == cfg_.tank_ids[i]) {
            mass = s.tanks[i].mass_kg;
            frac = s.tanks[i].fill_fraction;
            press = s.tanks[i].pressure_pa;
        } else {
            for (const auto& t : s.tanks) {
                if (t.id == cfg_.tank_ids[i]) {
                    mass = t.mass_kg;
                    frac = t.fill_fraction;
                    press = t.pressure_pa;
                    break;
                }
            }
        }
        lua_rawgeti(L_, LUA_REGISTRYINDEX, ref_tank_raws_[i]);
        set_field_number(L_, -1, "mass_kg", mass);
        set_field_number(L_, -1, "fill_fraction", frac);
        set_field_number(L_, -1, "pressure_pa", press);
        lua_pop(L_, 1);
    }

    lua_rawgeti(L_, LUA_REGISTRYINDEX, ref_thermal_raw_);
    set_field_number(L_, -1, "wall_temp_k", s.thermal_wall_temp_k);
    set_field_number(L_, -1, "ablator_fraction", s.thermal_ablator_frac);
    lua_pop(L_, 1);

    lua_rawgeti(L_, LUA_REGISTRYINDEX, ref_power_raw_);
    set_field_number(L_, -1, "battery_soc", s.battery_soc);
    set_field_number(L_, -1, "bus_voltage_v", s.bus_voltage_v);
    set_field_number(L_, -1, "solar_draw_w", s.solar_draw_w);
    lua_pop(L_, 1);
}

void LuaFlightComputer::reset_cmd_tables() {
    pending_stages_.clear();
    pending_logs_.clear();

    lua_rawgeti(L_, LUA_REGISTRYINDEX, ref_cmd_throttle_);
    lua_rawgeti(L_, LUA_REGISTRYINDEX, ref_cmd_ignite_);
    lua_rawgeti(L_, LUA_REGISTRYINDEX, ref_cmd_shutdown_);
    for (size_t i = 0; i < cfg_.engine_ids.size(); ++i) {
        const char* eid = cfg_.engine_ids[i].c_str();
        set_field_number(L_, -3, eid, 0.0);
        set_field_bool(L_, -2, eid, false);
        set_field_bool(L_, -1, eid, false);

        if (ref_cmd_gimbal_eng_[i] >= 0) {
            lua_rawgeti(L_, LUA_REGISTRYINDEX, ref_cmd_gimbal_eng_[i]);
            set_field_number(L_, -1, "pitch_rad", 0.0);
            set_field_number(L_, -1, "yaw_rad", 0.0);
            lua_pop(L_, 1);
        }
    }
    lua_pop(L_, 3);

    lua_rawgeti(L_, LUA_REGISTRYINDEX, ref_cmd_rcs_);
    set_field_number(L_, -1, "x", 0.0);
    set_field_number(L_, -1, "y", 0.0);
    set_field_number(L_, -1, "z", 0.0);
    lua_pop(L_, 1);
}

void LuaFlightComputer::read_cmd_tables(ActuatorCommand& out_cmd) {
    lua_rawgeti(L_, LUA_REGISTRYINDEX, ref_cmd_throttle_);
    lua_rawgeti(L_, LUA_REGISTRYINDEX, ref_cmd_ignite_);
    lua_rawgeti(L_, LUA_REGISTRYINDEX, ref_cmd_shutdown_);
    lua_rawgeti(L_, LUA_REGISTRYINDEX, ref_cmd_gimbal_);

    for (const auto& eid : cfg_.engine_ids) {
        EngineCommand ec{};
        const char* key = eid.c_str();

        lua_getfield(L_, -4, key);
        if (lua_isnumber(L_, -1)) ec.throttle = lua_tonumber(L_, -1);
        lua_pop(L_, 1);

        lua_getfield(L_, -3, key);
        ec.ignite = lua_toboolean(L_, -1) != 0;
        lua_pop(L_, 1);

        lua_getfield(L_, -2, key);
        ec.shutdown = lua_toboolean(L_, -1) != 0;
        lua_pop(L_, 1);

        lua_getfield(L_, -1, key);
        if (lua_istable(L_, -1)) {
            lua_getfield(L_, -1, "pitch_rad");
            if (lua_isnumber(L_, -1)) ec.gimbal_pitch_rad = lua_tonumber(L_, -1);
            lua_pop(L_, 1);

            lua_getfield(L_, -1, "yaw_rad");
            if (lua_isnumber(L_, -1)) ec.gimbal_yaw_rad = lua_tonumber(L_, -1);
            lua_pop(L_, 1);
        }
        lua_pop(L_, 1);

        out_cmd.engines[eid] = ec;
    }
    lua_pop(L_, 4);

    lua_rawgeti(L_, LUA_REGISTRYINDEX, ref_cmd_rcs_);
    lua_getfield(L_, -1, "x");
    if (lua_isnumber(L_, -1)) out_cmd.rcs_torque_b.x = std::clamp(lua_tonumber(L_, -1), -1.0, 1.0);
    lua_pop(L_, 1);
    lua_getfield(L_, -1, "y");
    if (lua_isnumber(L_, -1)) out_cmd.rcs_torque_b.y = std::clamp(lua_tonumber(L_, -1), -1.0, 1.0);
    lua_pop(L_, 1);
    lua_getfield(L_, -1, "z");
    if (lua_isnumber(L_, -1)) out_cmd.rcs_torque_b.z = std::clamp(lua_tonumber(L_, -1), -1.0, 1.0);
    lua_pop(L_, 1);
    lua_pop(L_, 1);

    out_cmd.fired_stages = pending_stages_;
    out_cmd.logs = pending_logs_;
}

SandboxTickStatus LuaFlightComputer::step(
    double dt,
    const SensorSnapshot& sensors,
    ActuatorCommand& out_cmd,
    std::string* out_error) {

    if (oom_faulted_) {
        if (out_error) *out_error = "ERR_FC_OOM: flight computer halted after OOM";
        return SandboxTickStatus::Oom;
    }
    if (L_ == nullptr || ref_step_fn_ < 0) {
        return SandboxTickStatus::NoScript;
    }
    if (reboot_timer_s_ > 0.0) {
        reboot_timer_s_ = std::max(0.0, reboot_timer_s_ - dt);
        return SandboxTickStatus::Rebooting;
    }

    update_sensors_tables(sensors);
    reset_cmd_tables();

    if (alloc_state_.oom_hit) {
        oom_faulted_ = true;
        if (out_error) *out_error = "ERR_FC_OOM: memory limit exceeded preparing tick";
        return SandboxTickStatus::Oom;
    }

    lua_rawgeti(L_, LUA_REGISTRYINDEX, ref_step_fn_);
    lua_pushnumber(L_, dt);
    lua_rawgeti(L_, LUA_REGISTRYINDEX, ref_sensors_proxy_);
    lua_rawgeti(L_, LUA_REGISTRYINDEX, ref_cmd_);

    overrun_tripped_this_tick_ = false;
    lua_sethook(L_, instruction_limit_hook, LUA_MASKCOUNT, cfg_.max_insns_per_tick);
    int rc = lua_pcall(L_, 3, 0, 0);
    lua_sethook(L_, nullptr, 0, 0);

    if (rc != 0) {
        if (rc == LUA_ERRMEM || alloc_state_.oom_hit) {
            oom_faulted_ = true;
            if (out_error) *out_error = "ERR_FC_OOM: flight computer exceeded RAM limit";
            lua_settop(L_, 0);
            return SandboxTickStatus::Oom;
        }
        const char* msg = lua_tostring(L_, -1);
        if (out_error) *out_error = msg ? msg : "Lua runtime error";
        lua_pop(L_, 1);

        if (overrun_tripped_this_tick_) {
            total_overruns_++;
            consecutive_overruns_++;
            if (consecutive_overruns_ >= 10) {
                consecutive_overruns_ = 0;
                reboot_timer_s_ = 2.0; // 2.0 s watchdog reboot dead-time
                return SandboxTickStatus::Rebooting;
            }
            return SandboxTickStatus::Overrun;
        }
        return SandboxTickStatus::RuntimeError;
    }

    consecutive_overruns_ = 0;
    read_cmd_tables(out_cmd);
    return SandboxTickStatus::Ok;
}

} // namespace oberth
