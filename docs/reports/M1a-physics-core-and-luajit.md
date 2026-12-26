# Report: M1a-physics-core-and-luajit

**Prompt:** `docs/prompts/M1a-physics-core-and-luajit.md`
**Branch:** `m1a-physics-core-and-luajit` (from `main`) · **Last commit:** `27b36c2` (prior to this report commit)
**Status:** done

## Tool versions
| Tool | Version used | Matches HANDOFF.md? |
|------|--------------|---------------------|
| git | `2.98.0` | yes |
| g++ (GCC) | `16.2.1` | yes |
| cmake | `4.3.0` | yes |
| ninja | `1.13.2` | yes |
| make | `4.4.1` | yes |
| luajit (system) | `2.1.1767980792` | yes (note: `libsimcore.so` statically links FetchContent LuaJIT `v2.1` commit `b82d612` per `D5`) |
| python3 | `3.15.3` | yes |

Process skills used: `test-driven-development` (Red–Green–Refactor per module) and `verification-before-completion`.

## What changed
- `CMakeLists.txt`, `simcore/CMakeLists.txt`, `simcore/include/simcore_c_api.h`: Scaffolded C++20/C11 CMake + Ninja project with `-O3 -fno-fast-math -ffp-contract=off -Wall -Wextra -Werror -Wpedantic`, FetchContent static PIC LuaJIT 2.1 (`-DLUAJIT_ENABLE_GC64`), `nlohmann/json v3.12.0`, `Catch2 v3.8.1`, and flat C11 ABI (`e75ec88`, `eee6dfd`).
- `simcore/src/constants.hpp`, `simcore/src/prng.hpp`, `simcore/src/celestial.hpp`, `simcore/src/celestial.cpp`, `simcore/tests/test_celestial.cpp`: Implemented exact SI constants, deterministic `xoshiro256**` PRNG (Marsaglia polar Gaussian), 4th-order Yoshida symplectic celestial integrator with Kahan compensated summation, displacement-form cubic Hermite ephemeris interpolation, vector-form zonal `J2`, body-fixed rotation frames, and split-coordinate anchor handoff hysteresis (`a4ef6a0`, `eee6dfd`).
- `simcore/src/propulsion.hpp`, `simcore/src/propulsion.cpp`, `simcore/tests/test_propulsion.cpp`: Implemented all 5 propellant presets (`RP1_LOX`, `CH4_LOX`, `LH2_LOX`, `UDMH_NTO`, `MONOPROP_N2H4`), Newton–Raphson supersonic nozzle exit Mach solver, cached-invariant backpressure thrust/`Isp`, Summerfield flow-separation regimes, and hoop-stress tank + engine dry-mass scaling (`680ce1f`, `eee6dfd`).
- `simcore/src/atmosphere.hpp`, `simcore/src/atmosphere.cpp`, `simcore/tests/test_atmosphere.cpp`: Implemented Earth US Standard Atmosphere 1976 hydrostatic layers, smooth multi-regime `C_D0(M)` / `C_L` / `x_CP` torque / `q_max` & `(q·alpha)_max` breakup, and Sutton–Graves convective + Tauber–Sutton radiative reentry heating with ablator depletion and burn-through (`70d9e2e`, `eee6dfd`).
- `simcore/src/schematic.hpp`, `simcore/src/schematic.cpp`, `simcore/tests/test_schematic.cpp`, `assets/schematics/lv01_kestrel.json`: Implemented Craft Schematic DSL v1.0.0 DAG validator (structural acyclicity/connectivity, propellant feed chemistry, power/data reachability, mass/inertia/OML/cost/staging closure) and stored reference `LV-01 Kestrel` JSON (`c914e09`, `eee6dfd`).
- `simcore/src/lua_sandbox.hpp`, `simcore/src/lua_sandbox.cpp`, `simcore/tests/test_lua_sandbox.cpp`: Implemented hardened per-vessel LuaJIT 2.1 flight computer sandbox with stripped standard libraries, custom `lua_Alloc` 2 MiB RAM cap, `lua_sethook` `LUA_MASKCOUNT` instruction cap + 10-tick watchdog reboot, and zero-copy read-only `sensors` / write-only `cmd` userdata proxies (`2408ea9`, `eee6dfd`).
- `simcore/src/vessel.hpp`, `simcore/src/vessel.cpp`, `simcore/src/sim_context.hpp`, `simcore/src/sim_context.cpp`, `simcore/src/serialization.hpp`, `simcore/src/serialization.cpp`, `simcore/src/simcore_c_api.cpp`, `assets/scripts/kestrel_ascent_gnc.lua`, `simcore/tests/test_ascent_and_determinism.cpp`, `simcore/bench/bench_ascent.cpp`: Implemented 6-DOF RK4/Verlet vessel dynamics, noisy onboard sensors, strapdown INS + gravity-turn + circularization GNC script, deterministic binary checkpoint serialization, full C11 ABI, determinism/ascent tests, and Release single-core throughput benchmark (`eee6dfd`).
- `docs/research/physics-core-verification.md`, `docs/research/INDEX.md`: Recorded all stamped confirmed verification results and indexed them (`27b36c2`).

## Findings
| Finding | Status | Evidence |
|---------|--------|----------|
| `libsimcore.so` compiles cleanly under GCC 16.2.1 with static FetchContent LuaJIT 2.1 (`b82d612`) and zero GPU/windowing dependencies | confirmed | `ldd build/libsimcore.so` lists only `linux-vdso`, `libstdc++`, `libm`, `libgcc_s`, `libc`, `ld-linux` |
| 3-body Sun–Earth–Moon 100-year Yoshida (`dt_c = 60 s`) achieves relative energy drift `2.150e-16` (`< 1e-11` gate) | confirmed | `ctest` test #8 (`simcore/tests/test_celestial.cpp`) + compensated Yoshida run (`5.14 s`) |
| Displacement-form cubic Hermite interpolation avoids 1-ULP quantization cancellation at `1 AU` (`< 1e-4 m`, `< 1e-6 m/s`) | confirmed | `ctest` test #6 (`simcore/tests/test_celestial.cpp`) |
| All 5 propellant presets, Newton–Raphson exit Mach (`< 1e-11`), backpressure `Isp`, Summerfield rupture (`> 0.25 s`), and hoop-stress/engine dry mass match `PHYSICS_SPEC.md` | confirmed | `ctest` tests #9–#12, #26 (`test_propulsion.cpp`, `test_ascent_and_determinism.cpp`) |
| Hydrostatic Earth 1976 atmosphere, multi-regime aero (`C_D0`, `x_CP` stability, `q_max`/`q·alpha`), and Sutton–Graves/Tauber–Sutton ablation match `PHYSICS_SPEC.md` | confirmed | `ctest` tests #13–#15 (`simcore/tests/test_atmosphere.cpp`) |
| `LV-01 Kestrel` validates cleanly (`30,286.2 kg` wet, `10,113.6 m/s` vac Δv, `TWR_sl = 1.591`, `\$3,303,634`) and reaches `188.96 × 202.56 km` circular Earth orbit (`e = 0.00103`, `556.18 kg` prop margin, `max_q = 35.7 kPa`, `0` fails) under noisy-sensor LuaJIT GNC | confirmed | `ctest` tests #16–#17, #22–#23 (`test_schematic.cpp`, `test_ascent_and_determinism.cpp`) |
| LuaJIT 2.1 sandbox cleanly traps `os.execute`, `require`, `ffi`, `io`, `debug`, `dofile`, `loadfile`, read-only `sensors` writes, infinite loops (+ 10-tick watchdog reboot), and `> 2 MiB` heap allocations without crashing host | confirmed | `ctest` tests #18–#21 (`simcore/tests/test_lua_sandbox.cpp`) |
| Stepping `600 s` in `0.02 s` increments vs. single `600 s` `sim_advance` batch produces bit-identical final `sim_telem_frame_t` and telemetry SHA-256; binary serialize/deserialize roundtrip produces bit-identical continuation | confirmed | `ctest` tests #24–#25 (`simcore/tests/test_ascent_and_determinism.cpp`) |
| 600 s powered ascent at 50 Hz executes in `52.79 ms` avg (`11,365x` RT) / `52.33 ms` best (`11,467x` RT) on 1 CPU core (`< 60 ms` / `>= 10,000x` gate) | confirmed | `./build/bench_ascent` and `ctest` test #27 |

Written to: `docs/research/physics-core-verification.md` (all 11 confirmed findings stamped `[confirmed @ m1a-physics-core-and-luajit | g++ (GCC)=16.2.1, cmake=4.3.0, ninja=1.13.2]`, indexed in `docs/research/INDEX.md`)

## Tests
```
$ cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release && cmake --build build && ctest --test-dir build --output-on-failure
100% tests passed, 0 tests failed out of 27
Total Test time (real) =   5.80 sec

$ ./build/bench_ascent
=== Oberth M1a Single-Core Ascent Throughput Benchmark ===
Simulated flight: 600.0 s at 50 Hz (30,000 ticks, 32871 RK4 substeps)
Wall time (avg of 5): 52.79 ms (11365x real-time)
Wall time (best):      52.33 ms (11467x real-time)
Final orbit: alt=201.92 km, apo=202.56 km, peri=188.96 km, e=0.00103, prop_rem=556.2 kg, fails=0

$ ldd build/libsimcore.so
	linux-vdso.so.1
	libstdc++.so.6 => /lib64/libstdc++.so.6
	libm.so.6 => /lib64/libm.so.6
	libgcc_s.so.1 => /lib64/libgcc_s.so.1
	libc.so.6 => /lib64/libc.so.6
	/lib64/ld-linux-x86-64.so.2

$ python3 scripts/check-research.py && python3 scripts/check-safe-to-publish.py
Version drift: none (11 stamped fact(s) checked).
Research index: every entry resolves.
Safe to publish: checked 48 file(s).
```

## Open questions
- None for M1a. For `M1b` (C# orchestrator P/Invoke), `simcore/include/simcore_c_api.h` adds helper functions `sim_get_vessel_state`, `sim_free_bytes`, and `sim_last_error` alongside all 10 functions listed in `docs/ARCHITECTURE.md` § 3; note also that `sim_deserialize_state` restores full C++ physics/PRNG/celestial state and reloads Lua source cleanly (preserving stateless or re-initialized Lua VMs; serializing arbitrary live LuaJIT VM closures mid-script is deferred unless needed in M2+).
