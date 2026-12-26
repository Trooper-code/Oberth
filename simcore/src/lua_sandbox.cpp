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

void LuaFlightComputer::instruction_limit_hook(lua_State* L, ::lua_Debug* /*ar*/) {
    lua_pushlightuserdata(L, &kSelfRegistryKey);
    lua_rawget(L, LUA_REGISTRYINDEX);
    auto* self = static_cast<LuaFlightComputer*>(lua_touserdata(L, -1));
    lua_pop(L, 1);
    if (self != nullptr) {
        self->overrun_tripped_this_tick_ = true;
    }
    luaL_error(L, "WARN_FC_OVERRUN: flight computer instruction budget exceeded");
}

int LuaFlightComputer::find_engine_index(const char* name) const {
    if (!name) return -1;
    for (size_t i = 0; i < cfg_.engine_ids.size(); ++i) {
        if (cfg_.engine_ids[i] == name) return static_cast<int>(i);
    }
    return -1;
}

int LuaFlightComputer::find_tank_index(const char* name) const {
    if (!name) return -1;
    for (size_t i = 0; i < cfg_.tank_ids.size(); ++i) {
        if (cfg_.tank_ids[i] == name) return static_cast<int>(i);
    }
    return -1;
}

int LuaFlightComputer::proxy_index(lua_State* L) {
    auto* ud = static_cast<ProxyUD*>(lua_touserdata(L, 1));
    const char* key = lua_tostring(L, 2);
    if (!ud || !ud->self || !key) {
        lua_pushnil(L);
        return 1;
    }
    auto* self = ud->self;
    const SensorSnapshot* s = self->active_sensors_;

    switch (ud->kind) {
        case ProxyKind::SensorsRoot:
            if (key[0] == 'm' && std::strcmp(key, "met") == 0) {
                lua_pushnumber(L, s ? s->met_s : 0.0);
                return 1;
            }
            if (key[0] == 'b' && std::strcmp(key, "baro_pa") == 0) {
                lua_pushnumber(L, s ? s->baro_pa : 0.0);
                return 1;
            }
            if (key[0] == 'i' && std::strcmp(key, "imu") == 0) {
                lua_rawgeti(L, LUA_REGISTRYINDEX, self->ref_imu_);
                return 1;
            }
            if (key[0] == 's' && std::strcmp(key, "star_tracker") == 0) {
                lua_rawgeti(L, LUA_REGISTRYINDEX, self->ref_st_);
                return 1;
            }
            if (key[0] == 'p' && std::strcmp(key, "propellant") == 0) {
                lua_rawgeti(L, LUA_REGISTRYINDEX, self->ref_prop_);
                return 1;
            }
            if (key[0] == 'r' && std::strcmp(key, "radar_alt_m") == 0) {
                lua_rawgeti(L, LUA_REGISTRYINDEX, self->ref_radar_);
                return 1;
            }
            if (key[0] == 't' && std::strcmp(key, "thermal") == 0) {
                lua_rawgeti(L, LUA_REGISTRYINDEX, self->ref_thermal_);
                return 1;
            }
            if (key[0] == 'p' && std::strcmp(key, "power") == 0) {
                lua_rawgeti(L, LUA_REGISTRYINDEX, self->ref_power_);
                return 1;
            }
            if (key[0] == 'u' && std::strcmp(key, "uplink_msg") == 0) {
                if (s && s->has_uplink_msg) {
                    lua_pushlstring(L, s->uplink_msg.data(), s->uplink_msg.size());
                } else {
                    lua_pushnil(L);
                }
                return 1;
            }
            lua_pushnil(L);
            return 1;

        case ProxyKind::SensorsImu:
            if (std::strcmp(key, "accel_b") == 0) {
                lua_rawgeti(L, LUA_REGISTRYINDEX, self->ref_accel_);
                return 1;
            }
            if (std::strcmp(key, "gyro_b") == 0) {
                lua_rawgeti(L, LUA_REGISTRYINDEX, self->ref_gyro_);
                return 1;
            }
            lua_pushnil(L);
            return 1;

        case ProxyKind::SensorsAccel:
            if (!s) { lua_pushnumber(L, 0.0); return 1; }
            if (key[0] == 'x' && key[1] == '\0') { lua_pushnumber(L, s->imu_accel_b.x); return 1; }
            if (key[0] == 'y' && key[1] == '\0') { lua_pushnumber(L, s->imu_accel_b.y); return 1; }
            if (key[0] == 'z' && key[1] == '\0') { lua_pushnumber(L, s->imu_accel_b.z); return 1; }
            lua_pushnil(L);
            return 1;

        case ProxyKind::SensorsGyro:
            if (!s) { lua_pushnumber(L, 0.0); return 1; }
            if (key[0] == 'x' && key[1] == '\0') { lua_pushnumber(L, s->imu_gyro_b.x); return 1; }
            if (key[0] == 'y' && key[1] == '\0') { lua_pushnumber(L, s->imu_gyro_b.y); return 1; }
            if (key[0] == 'z' && key[1] == '\0') { lua_pushnumber(L, s->imu_gyro_b.z); return 1; }
            lua_pushnil(L);
            return 1;

        case ProxyKind::SensorsStarTracker:
            if (key[0] == 'v' && std::strcmp(key, "valid") == 0) {
                lua_pushboolean(L, (s && s->star_tracker_valid) ? 1 : 0);
                return 1;
            }
            if (key[0] == 'q' && key[1] == '\0') {
                lua_rawgeti(L, LUA_REGISTRYINDEX, self->ref_st_q_);
                return 1;
            }
            lua_pushnil(L);
            return 1;

        case ProxyKind::SensorsStarTrackerQ:
            if (!s) { lua_pushnumber(L, 0.0); return 1; }
            if (key[0] == 'w' && key[1] == '\0') { lua_pushnumber(L, s->star_tracker_q.w); return 1; }
            if (key[0] == 'x' && key[1] == '\0') { lua_pushnumber(L, s->star_tracker_q.x); return 1; }
            if (key[0] == 'y' && key[1] == '\0') { lua_pushnumber(L, s->star_tracker_q.y); return 1; }
            if (key[0] == 'z' && key[1] == '\0') { lua_pushnumber(L, s->star_tracker_q.z); return 1; }
            lua_pushnil(L);
            return 1;

        case ProxyKind::SensorsRadar:
            if (std::strcmp(key, "valid") == 0) {
                lua_pushboolean(L, (s && s->radar_alt_valid) ? 1 : 0);
                return 1;
            }
            if (std::strcmp(key, "alt_m") == 0) {
                lua_pushnumber(L, s ? s->radar_alt_m : 0.0);
                return 1;
            }
            lua_pushnil(L);
            return 1;

        case ProxyKind::SensorsPropellant: {
            int idx = self->find_tank_index(key);
            if (idx >= 0 && static_cast<size_t>(idx) < self->ref_tanks_.size()) {
                lua_rawgeti(L, LUA_REGISTRYINDEX, self->ref_tanks_[static_cast<size_t>(idx)]);
                return 1;
            }
            lua_pushnil(L);
            return 1;
        }

        case ProxyKind::SensorsTank: {
            double mass = 0.0, frac = 0.0, press = 0.0;
            if (s && ud->index < s->tanks.size()) {
                const auto& t = s->tanks[ud->index];
                mass = t.mass_kg;
                frac = t.fill_fraction;
                press = t.pressure_pa;
            }
            if (key[0] == 'f' && std::strcmp(key, "fill_fraction") == 0) { lua_pushnumber(L, frac); return 1; }
            if (key[0] == 'm' && std::strcmp(key, "mass_kg") == 0)       { lua_pushnumber(L, mass); return 1; }
            if (key[0] == 'p' && std::strcmp(key, "pressure_pa") == 0)   { lua_pushnumber(L, press); return 1; }
            lua_pushnil(L);
            return 1;
        }

        case ProxyKind::SensorsThermal:
            if (std::strcmp(key, "wall_temp_k") == 0)      { lua_pushnumber(L, s ? s->thermal_wall_temp_k : 0.0); return 1; }
            if (std::strcmp(key, "ablator_fraction") == 0) { lua_pushnumber(L, s ? s->thermal_ablator_frac : 0.0); return 1; }
            lua_pushnil(L);
            return 1;

        case ProxyKind::SensorsPower:
            if (std::strcmp(key, "battery_soc") == 0)   { lua_pushnumber(L, s ? s->battery_soc : 0.0); return 1; }
            if (std::strcmp(key, "bus_voltage_v") == 0) { lua_pushnumber(L, s ? s->bus_voltage_v : 0.0); return 1; }
            if (std::strcmp(key, "solar_draw_w") == 0)  { lua_pushnumber(L, s ? s->solar_draw_w : 0.0); return 1; }
            lua_pushnil(L);
            return 1;

        case ProxyKind::CmdRoot:
            if (key[0] == 't' && std::strcmp(key, "throttle") == 0)     { lua_rawgeti(L, LUA_REGISTRYINDEX, self->ref_cmd_throttle_); return 1; }
            if (key[0] == 'i' && std::strcmp(key, "ignite") == 0)       { lua_rawgeti(L, LUA_REGISTRYINDEX, self->ref_cmd_ignite_); return 1; }
            if (key[0] == 's' && std::strcmp(key, "shutdown") == 0)     { lua_rawgeti(L, LUA_REGISTRYINDEX, self->ref_cmd_shutdown_); return 1; }
            if (key[0] == 'g' && std::strcmp(key, "gimbal") == 0)       { lua_rawgeti(L, LUA_REGISTRYINDEX, self->ref_cmd_gimbal_root_); return 1; }
            if (key[0] == 'r' && std::strcmp(key, "rcs_torque_b") == 0) { lua_rawgeti(L, LUA_REGISTRYINDEX, self->ref_cmd_rcs_); return 1; }
            if (key[0] == 'f' && std::strcmp(key, "fire_stage") == 0)   { lua_rawgeti(L, LUA_REGISTRYINDEX, self->ref_cmd_fire_stage_); return 1; }
            if (key[0] == 'l' && std::strcmp(key, "log") == 0)          { lua_rawgeti(L, LUA_REGISTRYINDEX, self->ref_cmd_log_); return 1; }
            lua_pushnil(L);
            return 1;

        case ProxyKind::CmdGimbalRoot: {
            int idx = self->find_engine_index(key);
            if (idx >= 0 && static_cast<size_t>(idx) < self->ref_cmd_gimbal_eng_.size()) {
                lua_rawgeti(L, LUA_REGISTRYINDEX, self->ref_cmd_gimbal_eng_[static_cast<size_t>(idx)]);
                return 1;
            }
            lua_pushnil(L);
            return 1;
        }

        default:
            lua_pushnil(L);
            return 1;
    }
}

int LuaFlightComputer::proxy_newindex(lua_State* L) {
    auto* ud = static_cast<ProxyUD*>(lua_touserdata(L, 1));
    const char* key = lua_tostring(L, 2);
    if (!ud || !ud->self || !key) {
        return luaL_error(L, "invalid proxy write");
    }
    auto* self = ud->self;

    // All sensor proxies are strictly read-only
    if (static_cast<uint8_t>(ud->kind) <= static_cast<uint8_t>(ProxyKind::SensorsPower)) {
        return luaL_error(L, "sensors table is read-only");
    }

    switch (ud->kind) {
        case ProxyKind::CmdThrottle: {
            int idx = self->find_engine_index(key);
            if (idx >= 0 && static_cast<size_t>(idx) < self->scratch_cmd_.engines_by_idx.size()) {
                self->scratch_cmd_.engines_by_idx[static_cast<size_t>(idx)].throttle = luaL_checknumber(L, 3);
            }
            return 0;
        }
        case ProxyKind::CmdIgnite: {
            int idx = self->find_engine_index(key);
            if (idx >= 0 && static_cast<size_t>(idx) < self->scratch_cmd_.engines_by_idx.size()) {
                self->scratch_cmd_.engines_by_idx[static_cast<size_t>(idx)].ignite = (lua_toboolean(L, 3) != 0);
            }
            return 0;
        }
        case ProxyKind::CmdShutdown: {
            int idx = self->find_engine_index(key);
            if (idx >= 0 && static_cast<size_t>(idx) < self->scratch_cmd_.engines_by_idx.size()) {
                self->scratch_cmd_.engines_by_idx[static_cast<size_t>(idx)].shutdown = (lua_toboolean(L, 3) != 0);
            }
            return 0;
        }
        case ProxyKind::CmdGimbalEng: {
            if (ud->index < self->scratch_cmd_.engines_by_idx.size()) {
                auto& ec = self->scratch_cmd_.engines_by_idx[ud->index];
                if (key[0] == 'p' && std::strcmp(key, "pitch_rad") == 0) {
                    ec.gimbal_pitch_rad = luaL_checknumber(L, 3);
                } else if (key[0] == 'y' && std::strcmp(key, "yaw_rad") == 0) {
                    ec.gimbal_yaw_rad = luaL_checknumber(L, 3);
                }
            }
            return 0;
        }
        case ProxyKind::CmdRcs: {
            double v = std::clamp(luaL_checknumber(L, 3), -1.0, 1.0);
            if (key[0] == 'x' && key[1] == '\0') self->scratch_cmd_.rcs_torque_b.x = v;
            else if (key[0] == 'y' && key[1] == '\0') self->scratch_cmd_.rcs_torque_b.y = v;
            else if (key[0] == 'z' && key[1] == '\0') self->scratch_cmd_.rcs_torque_b.z = v;
            return 0;
        }
        default:
            return luaL_error(L, "cmd subtable is not directly assignable");
    }
}

int LuaFlightComputer::cmd_fire_stage_cb(lua_State* L) {
    lua_pushlightuserdata(L, &kSelfRegistryKey);
    lua_rawget(L, LUA_REGISTRYINDEX);
    auto* self = static_cast<LuaFlightComputer*>(lua_touserdata(L, -1));
    lua_pop(L, 1);

    int32_t stage_idx = static_cast<int32_t>(luaL_checkinteger(L, 1));
    if (self != nullptr) {
        self->scratch_cmd_.fired_stages.push_back(stage_idx);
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
    if (self != nullptr && self->scratch_cmd_.logs.size() < 64) {
        self->scratch_cmd_.logs.emplace_back(tag ? tag : "", val);
    }
    return 0;
}

LuaFlightComputer::LuaFlightComputer(const SandboxConfig& cfg) : cfg_(cfg) {
    alloc_state_.max_bytes = std::max<size_t>(cfg.ram_bytes, 256 * 1024);
    alloc_state_.used_bytes = 0;
    alloc_state_.oom_hit = false;
    scratch_cmd_.engines_by_idx.resize(cfg.engine_ids.size());
}

LuaFlightComputer::~LuaFlightComputer() {
    close_vm();
}

void LuaFlightComputer::close_vm() {
    if (L_ != nullptr) {
        lua_close(L_);
        L_ = nullptr;
    }
    ref_proxy_mt_ = -1;
    ref_step_fn_ = -1;
    ref_sensors_root_ = -1;
    ref_imu_ = -1;
    ref_accel_ = -1;
    ref_gyro_ = -1;
    ref_st_ = -1;
    ref_st_q_ = -1;
    ref_radar_ = -1;
    ref_prop_ = -1;
    ref_tanks_.clear();
    ref_thermal_ = -1;
    ref_power_ = -1;
    ref_cmd_root_ = -1;
    ref_cmd_throttle_ = -1;
    ref_cmd_ignite_ = -1;
    ref_cmd_shutdown_ = -1;
    ref_cmd_gimbal_root_ = -1;
    ref_cmd_gimbal_eng_.clear();
    ref_cmd_rcs_ = -1;
    ref_cmd_fire_stage_ = -1;
    ref_cmd_log_ = -1;
    alloc_state_.used_bytes = 0;
    alloc_state_.oom_hit = false;
}

int LuaFlightComputer::make_proxy(ProxyKind kind, uint32_t index) {
    auto* ud = static_cast<ProxyUD*>(lua_newuserdata(L_, sizeof(ProxyUD)));
    ud->self = this;
    ud->kind = kind;
    ud->index = index;
    lua_rawgeti(L_, LUA_REGISTRYINDEX, ref_proxy_mt_);
    lua_setmetatable(L_, -2);
    return luaL_ref(L_, LUA_REGISTRYINDEX);
}

void LuaFlightComputer::create_sandbox_proxies() {
    lua_newtable(L_);
    lua_pushcfunction(L_, proxy_index);
    lua_setfield(L_, -2, "__index");
    lua_pushcfunction(L_, proxy_newindex);
    lua_setfield(L_, -2, "__newindex");
    lua_pushboolean(L_, 0);
    lua_setfield(L_, -2, "__metatable");
    ref_proxy_mt_ = luaL_ref(L_, LUA_REGISTRYINDEX);

    ref_sensors_root_ = make_proxy(ProxyKind::SensorsRoot);
    ref_imu_          = make_proxy(ProxyKind::SensorsImu);
    ref_accel_        = make_proxy(ProxyKind::SensorsAccel);
    ref_gyro_         = make_proxy(ProxyKind::SensorsGyro);
    ref_st_           = make_proxy(ProxyKind::SensorsStarTracker);
    ref_st_q_         = make_proxy(ProxyKind::SensorsStarTrackerQ);
    ref_radar_        = make_proxy(ProxyKind::SensorsRadar);
    ref_prop_         = make_proxy(ProxyKind::SensorsPropellant);
    ref_tanks_.resize(cfg_.tank_ids.size());
    for (size_t i = 0; i < cfg_.tank_ids.size(); ++i) {
        ref_tanks_[i] = make_proxy(ProxyKind::SensorsTank, static_cast<uint32_t>(i));
    }
    ref_thermal_      = make_proxy(ProxyKind::SensorsThermal);
    ref_power_        = make_proxy(ProxyKind::SensorsPower);

    ref_cmd_root_        = make_proxy(ProxyKind::CmdRoot);
    ref_cmd_throttle_    = make_proxy(ProxyKind::CmdThrottle);
    ref_cmd_ignite_      = make_proxy(ProxyKind::CmdIgnite);
    ref_cmd_shutdown_    = make_proxy(ProxyKind::CmdShutdown);
    ref_cmd_gimbal_root_ = make_proxy(ProxyKind::CmdGimbalRoot);
    ref_cmd_gimbal_eng_.resize(cfg_.engine_ids.size());
    for (size_t i = 0; i < cfg_.engine_ids.size(); ++i) {
        ref_cmd_gimbal_eng_[i] = make_proxy(ProxyKind::CmdGimbalEng, static_cast<uint32_t>(i));
    }
    ref_cmd_rcs_ = make_proxy(ProxyKind::CmdRcs);

    lua_pushcfunction(L_, cmd_fire_stage_cb);
    ref_cmd_fire_stage_ = luaL_ref(L_, LUA_REGISTRYINDEX);
    lua_pushcfunction(L_, cmd_log_cb);
    ref_cmd_log_ = luaL_ref(L_, LUA_REGISTRYINDEX);
}

bool LuaFlightComputer::init_vm() {
    close_vm();
    oom_faulted_ = false;
    L_ = lua_newstate(custom_alloc, &alloc_state_);
    if (L_ == nullptr) {
        oom_faulted_ = true;
        return false;
    }

    lua_pushlightuserdata(L_, &kSelfRegistryKey);
    lua_pushlightuserdata(L_, this);
    lua_rawset(L_, LUA_REGISTRYINDEX);

    // Whitelisted standard libraries ONLY (docs/ARCHITECTURE.md § 4.1)
    open_lib(L_, "", luaopen_base);
    open_lib(L_, LUA_MATHLIBNAME, luaopen_math);
    open_lib(L_, LUA_TABLIBNAME, luaopen_table);
    open_lib(L_, LUA_STRLIBNAME, luaopen_string);
    open_lib(L_, LUA_BITLIBNAME, luaopen_bit);

    const char* blocked_globals[] = {
        "dofile", "loadfile", "collectgarbage", "getfenv", "setfenv",
        "load", "loadstring", "newproxy", "module", "require",
        "os", "io", "package", "debug", "jit", "ffi", "print"
    };
    for (const char* name : blocked_globals) {
        lua_pushnil(L_);
        lua_setglobal(L_, name);
    }

    lua_getglobal(L_, "string");
    if (lua_istable(L_, -1)) {
        lua_pushnil(L_);
        lua_setfield(L_, -2, "dump");
    }
    lua_pop(L_, 1);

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

    lua_newtable(L_);
    lua_pushstring(L_, "luajit-2.1");
    lua_setfield(L_, -2, "runtime");
    lua_pushnumber(L_, static_cast<double>(cfg_.vessel_id));
    lua_setfield(L_, -2, "vessel_id");
    lua_pushnumber(L_, static_cast<double>(cfg_.tick_hz));
    lua_setfield(L_, -2, "tick_hz");
    lua_setglobal(L_, "fc");

    create_sandbox_proxies();
    return !alloc_state_.oom_hit;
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

SandboxTickStatus LuaFlightComputer::step(
    double dt,
    const SensorSnapshot& sensors,
    ActuatorCommand& out_cmd,
    std::string* out_error,
    bool populate_name_map) {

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

    // Zero-copy bind C++ sensor struct and reset C++ scratch command struct (zero reallocations)
    active_sensors_ = &sensors;
    if (scratch_cmd_.engines_by_idx.size() != cfg_.engine_ids.size()) {
        scratch_cmd_.engines_by_idx.resize(cfg_.engine_ids.size());
    }
    std::fill(scratch_cmd_.engines_by_idx.begin(), scratch_cmd_.engines_by_idx.end(), EngineCommand{});
    scratch_cmd_.rcs_torque_b = {0.0, 0.0, 0.0};
    scratch_cmd_.fired_stages.clear();
    scratch_cmd_.logs.clear();

    lua_rawgeti(L_, LUA_REGISTRYINDEX, ref_step_fn_);
    lua_pushnumber(L_, dt);
    lua_rawgeti(L_, LUA_REGISTRYINDEX, ref_sensors_root_);
    lua_rawgeti(L_, LUA_REGISTRYINDEX, ref_cmd_root_);

    overrun_tripped_this_tick_ = false;
    lua_sethook(L_, instruction_limit_hook, LUA_MASKCOUNT, cfg_.max_insns_per_tick);
    int rc = lua_pcall(L_, 3, 0, 0);
    active_sensors_ = nullptr;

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
                reboot_timer_s_ = 2.0;
                return SandboxTickStatus::Rebooting;
            }
            return SandboxTickStatus::Overrun;
        }
        return SandboxTickStatus::RuntimeError;
    }

    consecutive_overruns_ = 0;
    if (out_cmd.engines_by_idx.size() != scratch_cmd_.engines_by_idx.size()) {
        out_cmd.engines_by_idx.resize(scratch_cmd_.engines_by_idx.size());
    }
    for (size_t i = 0; i < scratch_cmd_.engines_by_idx.size(); ++i) {
        out_cmd.engines_by_idx[i] = scratch_cmd_.engines_by_idx[i];
    }
    out_cmd.rcs_torque_b = scratch_cmd_.rcs_torque_b;
    if (!scratch_cmd_.fired_stages.empty()) {
        out_cmd.fired_stages = scratch_cmd_.fired_stages;
    } else {
        out_cmd.fired_stages.clear();
    }
    if (!scratch_cmd_.logs.empty()) {
        out_cmd.logs = scratch_cmd_.logs;
    } else {
        out_cmd.logs.clear();
    }
    if (populate_name_map) {
        for (size_t i = 0; i < cfg_.engine_ids.size(); ++i) {
            out_cmd.engines[cfg_.engine_ids[i]] = scratch_cmd_.engines_by_idx[i];
        }
    }
    return SandboxTickStatus::Ok;
}

} // namespace oberth
