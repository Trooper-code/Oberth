# M1a-physics-core-and-luajit: C++20/23 Headless Physics Core, C11 ABI & LuaJIT 2.1 Sandbox

## Read first
- `AGENTS.md` (standing rules, including your agent-specific section)
- `docs/HANDOFF.md`, sections "How it works now" and "Tool versions"
- `docs/MILESTONES.md`, section M1a
- `docs/research/INDEX.md`, then `docs/PHYSICS_SPEC.md`, `docs/ARCHITECTURE.md` (§ 3, § 4, § 6), and `docs/ROADMAP.md` (§ Milestone 1)
- `docs/DECISIONS.md` entries `D1`, `D3`, `D4`, `D5`

## Goal
Build and verify the zero-GPU C++20/23 headless physics core (`libsimcore.so`), its flat C11 ABI (`simcore_c_api.h`), the embedded sandboxed LuaJIT 2.1 flight computer, the Craft Schematic v1.0.0 JSON validator, and the reference `LV-01 Kestrel` two-stage ascent test passing all Milestone 1 physics, determinism, sandbox, and `>= 10,000x` throughput gates.

## Branch
`m1a-physics-core-and-luajit`, branched from `main`.

## Known facts
| Fact | Status | Evidence |
|------|--------|----------|
| Project is named **Oberth** (`https://github.com/Trooper-code/Oberth`), MIT License, Linux-first | confirmed | `LICENSE` on `origin/main`, `docs/DECISIONS.md` (`D4`) |
| Physics equations, SI constants, Yoshidas/RK4 integrators, parametric propulsion, aero, and Sutton–Graves heating are specified in `docs/PHYSICS_SPEC.md` | unverified | `docs/PHYSICS_SPEC.md` (design spec, not yet compiled or tested) |
| Craft Schematic DSL v1.0.0 and reference `LV-01 Kestrel` vehicle JSON are specified in `docs/ARCHITECTURE.md` § 6 | unverified | `docs/ARCHITECTURE.md` (JSON syntax validated; flight physics not yet tested) |
| C11 ABI (`simcore_c_api.h`) and LuaJIT 2.1 sandbox API (`fc` global / `init` & `step`) are specified in `docs/ARCHITECTURE.md` § 3–4 | unverified | `docs/ARCHITECTURE.md` (design spec) |

## Tasks
1. **Scaffold C++20/23 CMake/Ninja project under `simcore/`**:
   - Configure CMake + Ninja (`-O2`/`-O3`, `-fno-fast-math`, strict IEEE-754 `f64`, `-Wall -Wextra -Werror`) producing `libsimcore.so` with zero rendering/GPU/windowing dependencies.
   - Fetch and statically link LuaJIT 2.1 (per `D5`) and a lightweight MIT JSON library (`nlohmann/json` via `FetchContent`) + unit test framework (`Catch2` or `GoogleTest` via `FetchContent`).
2. **Implement N-body celestial + 6-DOF vessel physics (`docs/PHYSICS_SPEC.md`)**:
   - Exact SI constants, anchor-relative split coordinates ($\mathbf{r}_{\text{anchor}} + \Delta\mathbf{r}$) with hysteresis anchor handoff, body-fixed rotation frames.
   - 4th-order Yoshida symplectic celestial integrator + cubic Hermite ephemeris interpolation + $J_2$ oblateness perturbation.
   - Vessel Velocity Verlet (ballistic vacuum coast) + RK4 (active/atmospheric/contact) with quaternion kinematics, dynamic inertia/CM, and adaptive substepping.
   - Parametric propulsion (`RP1_LOX`, `CH4_LOX`, `LH2_LOX`, `UDMH_NTO`, `MONOPROP_N2H4`), Newton–Raphson isentropic nozzle solver, backpressure $I_{sp}$, Summerfield flow-separation warning/rupture, and hoop-stress tank + engine dry-mass scaling.
   - Layered hydrostatic atmosphere, multi-regime aerodynamics ($C_D, C_L, x_{CP}$ torque, $q_{\max}$ and $(q\alpha)_{\max}$ breakup), and Sutton–Graves / Tauber–Sutton heating + ablator depletion.
   - Deterministic `xoshiro256**` PRNG streams and binary state checkpoint serialization/deserialization.
3. **Implement Craft Schematic DSL v1.0.0 validator & `LV-01 Kestrel` fixture**:
   - Parse and validate DAG connectivity (structural, propellant feeds, power, data), mass/inertia closure, nozzle flow separation at assumed surface pressure, staging table, and build cost.
   - Store the reference `LV-01 Kestrel` JSON in `assets/schematics/lv01_kestrel.json` and a working LuaJIT gravity-turn ascent script in `assets/scripts/kestrel_ascent_gnc.lua`.
4. **Implement embedded LuaJIT 2.1 flight computer sandbox (`docs/ARCHITECTURE.md` § 4)**:
   - Per-vessel VM (`50–100 Hz`), `lua_sethook` instruction cap (`max_insns_per_tick`), custom `lua_Alloc` heap cap (`ram_kb`, default `2048 KiB`), stripped standard libraries (no `io`, `os`, `package`, `debug`, `ffi`, `dofile`, `loadfile`).
   - Read-only `sensors` table and write-only `cmd` table driving engines, gimbal, RCS, staging, and flight recorder log.
5. **Expose flat C11 ABI (`simcore/include/simcore_c_api.h`)**:
   - Implement `sim_create`, `sim_destroy`, `sim_spawn_vessel`, `sim_load_script`, `sim_advance`, `sim_drain_telemetry`, `sim_get_body_states`, `sim_validate_schematic`, `sim_serialize_state`, `sim_deserialize_state`.
6. **Write comprehensive test suite & benchmark executable**:
   - Verify all Milestone 1 physics/sandbox/throughput gates below and record every confirmed result in `docs/research/physics-core-verification.md` (with stamps and an entry in `docs/research/INDEX.md`).

## Tools
- `test-driven-development`: write failing unit tests for integrators, nozzle math, atmosphere, schematic validation, and LuaJIT sandbox traps before implementing each module.
- `verification-before-completion`: run `ctest`, `ldd`, determinism hash comparison, and the throughput benchmark before claiming done.

## Task-specific constraints
- Keep `libsimcore.so` 100% free of rendering, OpenGL, Vulkan, X11, Wayland, or GUI dependencies.
- Never use `-ffast-math` or non-deterministic `std::random_device` inside physics ticks.
- Do **not** scaffold the C# orchestrator or Vite dashboard in this branch (those belong to `M1b` and `M1c`).
- All code and comments must be clean, MIT-compatible, and readable by outside open-source contributors.

## Stop and report if
- The `AGENTS.md` stop conditions are met (3 failed attempts, missing access/packages, contradicts a confirmed fact, task much bigger than expected), or:
- LuaJIT 2.1 `FetchContent` fails to compile under GCC 16 on Fedora 45 after 3 attempts (report exact compiler error and whether system `luajit-devel` resolves it).
- `LV-01 Kestrel` cannot reach a `200 +/- 15 km` circular Earth orbit due to a mass/propulsion spec contradiction in `docs/ARCHITECTURE.md` or `docs/PHYSICS_SPEC.md` (report exact $\Delta v$/loss breakdown rather than faking parameters).

## Acceptance checks
- `cmake -B build -G Ninja -DCMAKE_BUILD_TYPE=Release && cmake --build build && ctest --test-dir build --output-on-failure` passes 100%.
- `ldd build/libsimcore.so` confirms zero GPU/graphics/windowing dependencies.
- **Energy conservation test:** 3-body Sun–Earth–Moon Yoshida run for 100 simulated years achieves $|\Delta E / E_0| < 10^{-11}$.
- **Ascent verification:** Reference `LV-01 Kestrel` + `kestrel_ascent_gnc.lua` reaches a stable `200 +/- 15 km` circular Earth orbit (`e < 0.02`, positive propellant margin, survives max-Q).
- **Determinism test:** Identical launch stepped in `0.02 s` increments vs. single `600 s` `sim_advance` batch produces bit-identical final vessel state and telemetry SHA-256 hash.
- **Throughput gate:** 600 s powered ascent at 50 Hz executes in `< 60 ms` wall time (`>= 10,000x` real-time) on a single CPU core in Release build.
- **Sandbox trap tests:** Unit tests prove `os.execute`, `require`, `ffi`, infinite loops, and `> 2 MiB` table allocations are trapped cleanly without crashing the host process.
- `python3 scripts/check-safe-to-publish.py` and `python3 scripts/check-research.py` pass with exit code 0.
- Every finding in the report cites exact commands, outputs, and tool versions.

## Report
Write `docs/reports/M1a-physics-core-and-luajit.md` using `docs/reports/TEMPLATE.md`, validate it with `python3 scripts/check-report.py docs/reports/M1a-physics-core-and-luajit.md`, commit it on `m1a-physics-core-and-luajit`, push if a remote is authenticated, and reply with its path plus a 3-line summary.
