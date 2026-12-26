#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include "lua_sandbox.hpp"
#include "simcore_c_api.h"

using namespace oberth;
using Catch::Matchers::WithinAbs;

namespace {
SandboxConfig make_test_cfg() {
    SandboxConfig cfg;
    cfg.vessel_id = 7;
    cfg.ram_bytes = 2048 * 1024;
    cfg.max_insns_per_tick = 20000;
    cfg.tick_hz = 50;
    cfg.engine_ids = {"s1_eng_cluster", "s2_eng_vac"};
    cfg.tank_ids = {"s1_tank_lch4", "s1_tank_lox"};
    return cfg;
}
} // namespace

TEST_CASE("LuaJIT sandbox strips dangerous libraries: os, io, package, require, debug, ffi, dofile, loadfile", "[sandbox][security]") {
    LuaFlightComputer fc(make_test_cfg());

    const std::string probe = R"lua(
        function init(config)
            assert(os == nil, "os must be nil")
            assert(io == nil, "io must be nil")
            assert(package == nil, "package must be nil")
            assert(require == nil, "require must be nil")
            assert(debug == nil, "debug must be nil")
            assert(ffi == nil, "ffi must be nil")
            assert(jit == nil, "jit must be nil")
            assert(dofile == nil, "dofile must be nil")
            assert(loadfile == nil, "loadfile must be nil")
            assert(collectgarbage == nil, "collectgarbage must be nil")
            assert(getfenv == nil, "getfenv must be nil")
            assert(setfenv == nil, "setfenv must be nil")
        end
        function step(dt, sensors, cmd) end
    )lua";

    std::string err;
    REQUIRE(fc.load_script(probe, &err) == SIM_OK);

    // Explicitly attempting os.execute, require('ffi'), and ffi.cdef must fail cleanly inside step
    const char* attacks[] = {
        "function step(dt, s, c) os.execute('echo pwned') end",
        "function step(dt, s, c) local f = require('ffi'); f.cdef('int x;') end",
        "function step(dt, s, c) ffi.C.exit(1) end"
    };
    SensorSnapshot snap{};
    ActuatorCommand cmd{};
    for (const char* atk : attacks) {
        LuaFlightComputer atk_fc(make_test_cfg());
        REQUIRE(atk_fc.load_script(atk, &err) == SIM_OK);
        auto st = atk_fc.step(0.02, snap, cmd, &err);
        REQUIRE(st == SandboxTickStatus::RuntimeError);
        REQUIRE(!err.empty());
    }
}

TEST_CASE("LuaJIT sandbox traps infinite loops with instruction hook and triggers 10-tick watchdog reboot", "[sandbox][overrun]") {
    LuaFlightComputer fc(make_test_cfg());
    std::string err;
    const std::string inf_loop = R"lua(
        function step(dt, sensors, cmd)
            cmd.throttle["s1_eng_cluster"] = 1.0
            while true do end
        end
    )lua";
    REQUIRE(fc.load_script(inf_loop, &err) == SIM_OK);

    SensorSnapshot snap{};
    ActuatorCommand cmd{};

    // First 9 overruns return Overrun and skip actuator update
    for (int i = 0; i < 9; ++i) {
        cmd = {};
        auto st = fc.step(0.02, snap, cmd, &err);
        REQUIRE(st == SandboxTickStatus::Overrun);
        REQUIRE(cmd.engines["s1_eng_cluster"].throttle == 0.0); // Skipped actuator update
    }

    // 10th consecutive overrun triggers 2.0 s watchdog reboot
    auto st10 = fc.step(0.02, snap, cmd, &err);
    REQUIRE(st10 == SandboxTickStatus::Rebooting);
    REQUIRE(fc.reboot_timer_s() > 1.9);

    // Subsequent tick during reboot returns Rebooting without executing script
    auto st11 = fc.step(0.02, snap, cmd, &err);
    REQUIRE(st11 == SandboxTickStatus::Rebooting);
}

TEST_CASE("LuaJIT sandbox traps > 2 MiB heap allocation cleanly via custom lua_Alloc", "[sandbox][oom]") {
    LuaFlightComputer fc(make_test_cfg());
    std::string err;
    const std::string mem_bomb = R"lua(
        local hold = {}
        local chunk = string.rep("A", 65536)
        function step(dt, sensors, cmd)
            for i = 1, 100 do
                hold[#hold + 1] = chunk .. tostring(i)
            end
        end
    )lua";
    REQUIRE(fc.load_script(mem_bomb, &err) == SIM_OK);

    SensorSnapshot snap{};
    ActuatorCommand cmd{};
    auto st = fc.step(0.02, snap, cmd, &err);
    REQUIRE(st == SandboxTickStatus::Oom);
    REQUIRE(fc.oom_faulted());
    REQUIRE(fc.memory_used_bytes() <= fc.memory_limit_bytes());
}

TEST_CASE("LuaJIT flight computer enforces read-only sensors and writes actuator commands cleanly", "[sandbox][api]") {
    LuaFlightComputer fc(make_test_cfg());
    std::string err;

    // 1. Read-only sensors enforcement
    const std::string write_sensors = R"lua(
        function step(dt, sensors, cmd)
            sensors.met = 999.0
        end
    )lua";
    REQUIRE(fc.load_script(write_sensors, &err) == SIM_OK);
    SensorSnapshot snap{};
    snap.met_s = 12.5;
    ActuatorCommand cmd{};
    REQUIRE(fc.step(0.02, snap, cmd, &err) == SandboxTickStatus::RuntimeError);

    // 2. Normal GNC script reads sensors and emits throttle, ignite, gimbal, RCS, stage, and log
    const std::string gnc = R"lua(
        local started = false
        function init(config)
            started = true
        end
        function step(dt, sensors, cmd)
            if started and sensors.met >= 10.0 and sensors.baro_pa > 50000.0 then
                cmd.ignite["s1_eng_cluster"] = true
                cmd.throttle["s1_eng_cluster"] = 0.85
                cmd.gimbal["s1_eng_cluster"].pitch_rad = 0.05
                cmd.gimbal["s1_eng_cluster"].yaw_rad = -0.02
                cmd.rcs_torque_b.x = 0.5
                cmd.rcs_torque_b.y = -0.25
                cmd.rcs_torque_b.z = 0.1
                cmd.fire_stage(0)
                cmd.log("met_check", sensors.met)
            end
        end
    )lua";
    REQUIRE(fc.load_script(gnc, &err) == SIM_OK);

    snap.met_s = 10.5;
    snap.baro_pa = 101325.0;
    snap.tanks = {{"s1_tank_lch4", 5000.0, 0.95, 320000.0}, {"s1_tank_lox", 18000.0, 0.96, 350000.0}};
    cmd = {};
    REQUIRE(fc.step(0.02, snap, cmd, &err) == SandboxTickStatus::Ok);
    REQUIRE(cmd.engines["s1_eng_cluster"].ignite == true);
    REQUIRE_THAT(cmd.engines["s1_eng_cluster"].throttle, WithinAbs(0.85, 1e-12));
    REQUIRE_THAT(cmd.engines["s1_eng_cluster"].gimbal_pitch_rad, WithinAbs(0.05, 1e-12));
    REQUIRE_THAT(cmd.engines["s1_eng_cluster"].gimbal_yaw_rad, WithinAbs(-0.02, 1e-12));
    REQUIRE_THAT(cmd.rcs_torque_b.x, WithinAbs(0.5, 1e-12));
    REQUIRE_THAT(cmd.rcs_torque_b.y, WithinAbs(-0.25, 1e-12));
    REQUIRE_THAT(cmd.rcs_torque_b.z, WithinAbs(0.1, 1e-12));
    REQUIRE(cmd.fired_stages.size() == 1);
    REQUIRE(cmd.fired_stages[0] == 0);
    REQUIRE(cmd.logs.size() == 1);
    REQUIRE(cmd.logs[0].first == "met_check");
    REQUIRE_THAT(cmd.logs[0].second, WithinAbs(10.5, 1e-12));
}
