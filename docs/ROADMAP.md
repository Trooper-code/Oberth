# Engineering Roadmap & Milestones — `<PROJECT_NAME>`

> **Status:** Foundational Specification v1.0  
> **Delivery Model:** Feature branch + Pull Request per milestone; strict Linux CI verification before merge  
> **License:** MIT

This roadmap sequences `<PROJECT_NAME>` into five shippable milestones. Every milestone produces a runnable, testable artifact and must pass all quantitative **Definition of Done (DoD)** acceptance gates before moving to the next phase.

---

## Milestone 1: Headless Physics Core, LuaJIT GNC, Tier 0/1 MCP & 2D Telemetry Dashboard

**Goal:** Prove the full vertical slice end-to-end on Linux—designing a parametric two-stage rocket in JSON, validating it, running a static fire, launching it under a LuaJIT gravity-turn script inside the C++20/23 N-body physics core, and inspecting live/post-flight telemetry on a 2D Vite/Tauri dashboard.

### Scope & Deliverables
1. **C++20/23 Headless Physics Core (`libsimcore.so`, CMake + Ninja):**
   - 4th-order Yoshida symplectic celestial integrator + cubic Hermite ephemeris interpolation + $J_2$ oblateness.
   - Anchor-relative split coordinates ($\mathbf{r}_{\text{anchor}} + \Delta\mathbf{r}$) for floating-origin precision.
   - Vessel RK4 active-flight + Velocity Verlet coast propagators (6-DOF rigid body + dynamic inertia/CM).
   - Parametric propulsion (`RP1_LOX`, `CH4_LOX`, `LH2_LOX`, `UDMH_NTO`, `MONOPROP_N2H4`), isentropic nozzle solver, backpressure $I_{sp}$, and Summerfield flow-separation failure.
   - Layered hydrostatic atmosphere, multi-regime aerodynamics ($C_D, C_L$, $x_{CP}$ torque, $q_{\max}$ breakup), and Sutton–Graves stagnation heating + ablator depletion.
   - Flat C11 ABI (`simcore_c_api.h`) with deterministic `xoshiro256**` PRNG and binary state serialization.
2. **Embedded LuaJIT 2.1 Flight Computer Sandbox:**
   - Per-vessel sandboxed VM (`50–100 Hz`), instruction-count hook, custom heap cap (`2 MiB`), stripped standard libraries, read-only `sensors` and write-only `cmd` tables.
3. **Craft Schematic DSL v1.0.0 Validator:**
   - JSON/YAML DAG parser, structural/propellant/power connectivity checks, hoop-stress tank dry mass, engine dry mass, and staging table validation.
   - Reference vehicle (`LV-01 Kestrel`) + reference LuaJIT ascent script.
4. **C# (.NET) Orchestrator (Foundation):**
   - `[LibraryImport]` P/Invoke wrapper to `libsimcore.so`.
   - Campaign state ledger (budget, launchpad turnaround clock, Tier 0 → Tier 1 auto-unlock).
   - Sandboxed `math_scratchpad` (`bubblewrap` + `seccomp-bpf`), Tier 0 tools (`ground_telescope` basic stub/Earth-Moon, `schematic_validate`, `static_fire_test`, `launch_vehicle`), and Tier 1 tools (`fetch_flight_telemetry`, altitude-bounded `fit_atmosphere_profile`).
   - MCP Server (`stdio` + Streamable HTTP) and WebSocket/REST hub.
5. **Vite + TypeScript (+ Tauri 2) Dashboard (Milestone 1 UI):**
   - 2D orbital map (Canvas/WebGL2, zoom/pan, vessel trajectory trail, body atmosphere ring).
   - Live/replay telemetry charts (altitude, velocity, Mach, $q$, heat flux, propellant mass, pitch/AoA).
   - Read-only/JSON Craft Schematic DAG viewer & validation panel.
   - Basic Mission Control log & play/pause/time-warp (`1×`–`1000×`) controls.

### Key Risks & Mitigations
- *FFI overhead killing warp speed:* Mitigated by `sim_advance` batch stepping in C++ (zero per-tick FFI crossings).
- *Non-determinism across builds:* Enforce `-fno-fast-math`, fixed IEEE-754 rounding, and explicit PRNG stream separation from day 1.

### Definition of Done (Acceptance Gates)
- [ ] **Zero-GPU Build:** `libsimcore.so` compiles cleanly on Linux with zero graphics/windowing dependencies (`ldd libsimcore.so` shows only libc/libm/libstdc++/luajit).
- [ ] **Energy Conservation Test:** 3-body Sun–Earth–Moon Yoshida run for 100 simulated years achieves $|\Delta E / E_0| < 10^{-11}$.
- [ ] **Ascent Verification:** Reference `LV-01 Kestrel` + LuaJIT gravity-turn script reaches a stable $200 \pm 15\text{ km}$ circular Earth orbit with positive propellant margin and survives max-$Q$.
- [ ] **Determinism Verification:** Running the same launch at `1×` real-time vs. `10,000×` headless warp produces bit-identical final vessel state and telemetry hashes.
- [ ] **Throughput Gate:** Headless ascent (600 s simulated powered flight at 50 Hz) completes in `< 60 ms` wall time ($\ge 10{,}000\times$ real-time) on a single CPU core.
- [ ] **Sandbox Escape Tests:** Automated unit tests confirm LuaJIT scripts attempting `os.execute`, infinite loops, or `> 2 MiB` allocations are cleanly trapped without crashing the host.
- [ ] **End-to-End MCP Smoke Test:** External MCP client executes `schematic_validate` → `static_fire_test` → `launch_vehicle` → unlocks Tier 1 → calls `fetch_flight_telemetry` and `fit_atmosphere_profile` (verifying `ERR_ALTITUDE_EXTRAPOLATION_FORBIDDEN` above `h_max_measured`).

---

## Milestone 2: Full-Scale Sol, Tier 2 Digital Twin Isolation, Noisy Sensors & Zero-HITL Runner

**Goal:** Deliver a complete, contamination-resistant, scientifically faithful **Track A (Full-Scale Sol)** benchmark with full epistemic separation between Ground Truth and agent Digital Twins, realistic sensor noise, light-speed delay, and automated scoring.

### Scope & Deliverables
1. **Full-Scale Sol System Dataset (J2000.0):**
   - Sun, Mercury, Venus, Earth (+ Moon), Mars (+ Phobos/Deimos), Jupiter (+ Galilean moons), Saturn (+ Titan), Uranus, Neptune—with real $\mu$, $R_{\text{eq}}$, $J_2$, axial obliquity, rotation rates, and multi-layer atmospheres (Earth, Venus, Mars, Titan, gas giants).
2. **Full Sensor Noise, Occultation & Blackout Stack:**
   - Gauss–Markov IMU gyro/accelerometer drift, star-tracker blinding cones & slew smear, radar altimeter range/tilt caps, barometer dynamic-pressure leakage, optical telescope diffraction/seeing/daylight limits, and plasma blackout ($\Phi_{\text{plasma}} > 1.2 \times 10^8\text{ W/m}^2$).
3. **Process-Isolated Tier 2 Digital Twin & Astrodynamics:**
   - Dedicated `simcore-twin-worker` OS process initialized *only* from serialized agent `WorldModel` JSON.
   - Tier 2 MCP tools: `update_world_model`, `run_digital_twin_sim`, `propagator_query` (N-body ballistic propagation, universal-variable Lambert solver, porkchop grid, closest-approach finder).
   - Light-speed communications delay queue (`uplink_queue` / `downlink_queue`) with iterative light-time solver and body occultation checks.
4. **Zero-HITL Benchmark Harness & Automated Scorer:**
   - CLI runner (`bench-run`) supporting any MCP client or OpenAI-compatible endpoint (cloud APIs and local servers such as llama.cpp / LM Studio / vLLM).
   - SHA-256 hash-chained `campaign_audit.jsonl` logger and deterministic replay verifier.
   - Full scoring engine implementing the Section 8 rubric ($S_{\text{obj}}, S_{\text{eff}}, S_{\text{cost}}, S_{\text{time}}, S_{\text{sci}}, P_{\text{integrity}}$).
   - Standard Track A scenarios: *LEO Insertion*, *Lunar Flyby & Impact*, *Lunar Soft Landing*, *Mars Transfer & Aerocapture*.

### Definition of Done (Acceptance Gates)
- [ ] **Sol Ephemeris Accuracy:** 10-year J2000 propagation of Earth, Moon, and Mars matches JPL Horizons reference state vectors within $< 0.05\%$ positional tolerance.
- [ ] **Epistemic Drift Proof:** Automated integration test intentionally introduces a 15% error in the agent's `WorldModel` atmospheric scale height and proves `run_digital_twin_sim` diverges measurably from Ground Truth while sharing zero process memory.
- [ ] **Comms Delay & Blackout Proof:** Automated test verifies a Mars-distance uplink experiences exact $d/c$ delay, drops during planetary occultation, and drops during peak Earth/Mars entry plasma blackout.
- [ ] **Baseline Agent Run:** At least one automated end-to-end Zero-HITL benchmark run (using a reference scripted or LLM agent) completes *LEO Insertion* from Tier 0 → Tier 2, outputs a signed audit log, and passes independent replay verification with identical score.

---

## Milestone 3: Procedural Exotic Star Systems, Fog-of-War Discovery Loop & Tier 3 Deep-Space Ops

**Goal:** Deliver **Track B (Anti-Contamination Procedural Benchmark)** with dynamically verified binary stars, binary planets, and super-Earths, full Fog-of-War discovery scoring, and Tier 3 multi-vessel deep-space tooling.

### Scope & Deliverables
1. **Procedural Star System Generator (`simcore-sysgen`):**
   - Deterministic 64-bit seeded generator for all 5 archetypes: `SUPER_EARTH_SINGLE`, `BINARY_PLANET_HOME`, `CLOSE_BINARY_STARS`, `TIDALLY_LOCKED_RESONANT`, `ECCENTRIC_MOONS`.
   - Automated 5-gate stability validator: Holman–Wiegert critical radii, mutual Hill separation ($\ge 8.5\,R_{H,m}$), Roche clearance ($> 2.6\,R_{\text{Roche}}$), chemical launchability & Jeans escape checks, and 100-orbit Yoshida numerical stability verification.
2. **Full Fog-of-War Discovery Pipeline:**
   - Complete `ground_telescope` astrometry + radial velocity spectrograph + sky survey catalog.
   - `FogOfWarSanitizer` verified against every MCP endpoint to guarantee zero leakage of true planetary parameters.
   - `S_sci` automated grader comparing final agent `WorldModel` ($\hat{\mu}, \hat{R}, \hat{J}_2, \hat{H}_0$, 30-day blind ephemeris) against Ground Truth.
3. **Tier 3 Deep-Space Operations Tools:**
   - `fleet_schedule` (multi-vessel campaign clock advancement, relay-hop DSN comms window calculator).
   - `parametric_trade_sweep` (parallelized multi-core Digital Twin parameter sweep up to 64 cases).
   - `uplink_flight_script` (in-flight LuaJIT hot-patching and guidance parameter updates over light-time queue).
4. **Dashboard Upgrades:**
   - Dual-layer Observer Mode on the 2D orbital map: toggle between **Ground Truth** and **Agent Estimated WorldModel** orbits to visually diagnose scientific discovery drift!
   - Binary barycenter & rotating-frame (co-rotating synodic) view toggle for visualizing figure-8 and Lagrange trajectories.

### Definition of Done (Acceptance Gates)
- [ ] **Generator Yield & Stability:** 100 consecutive seeds across all 5 archetypes pass all 5 stability gates with zero collisions, ejections, or $> 10\%$ semimajor-axis drift over 100 orbits.
- [ ] **Zero-Leak Security Audit:** Fuzzing/inspection test suite verifies that no Tier 0–3 MCP tool payload in Fog-of-War mode contains exact un-noised Ground-Truth $\mu, R, J_2,$ or unmeasured atmospheric layers.
- [ ] **Binary Planet Mission Proof:** Reference agent/script discovers a `BINARY_PLANET_HOME` system from Tier 0 (sounding rocket + telescope → Tier 1/2 `WorldModel` → Tier 3 relay + transfer) and achieves a Silver (`>= 650`) composite score including $S_{\text{sci}} \ge 0.80$.
- [ ] **Trade Sweep Performance:** 64-case `parametric_trade_sweep` of a 600 s ascent executes in `< 1.5 s` wall time on an 8-core Linux CPU.

---

## Milestone 4: Human Pilot + AI Mission Control Flight Room & Visual Schematic CAD Editor

**Goal:** Turn `<PROJECT_NAME>` into a rich, playable human engineering simulator featuring a multi-agent AI Mission Control room (**FIDO**, **EECOM**, **GUIDO**, **CAPCOM**) and an interactive node-based Craft Schematic CAD editor.

### Scope & Deliverables
1. **AI Mission Control Multi-Agent Orchestration:**
   - Role-scoped MCP connection manager enforcing the Section 7 permission matrix for `FIDO`, `EECOM`, `GUIDO`, and `CAPCOM`.
   - Real-time caution/warning annunciator bus pushing threshold alerts to subscribed roles and the dashboard.
   - **CAPCOM Approval Queue:** Staged `uplink_flight_script` proposals with diff viewer, predicted Digital-Twin trajectory preview, light-time ETA countdown, and one-click Pilot Approve/Reject buttons.
   - Support for mixing models per seat (e.g., local quantized model for EECOM telemetry monitoring + frontier model for FIDO/GUIDO planning).
2. **Human Flight Controls:**
   - Live manual throttle/gimbal/RCS/staging override when link latency and LOS permit, seamlessly blending with onboard LuaJIT autopilot modes.
   - Interactive maneuver-node planner backed by the Digital Twin propagator.
3. **Visual Parametric Schematic CAD Editor (Vite/Tauri):**
   - Interactive DAG node/edge canvas + 2D side-profile rocket cross-section renderer generated live from tank/engine/fairing dimensions.
   - Live sliders for chamber pressure, expansion ratio, tank diameters/lengths, and ablator thickness with instant `schematic_validate` feedback ($\Delta v$, TWR, $p_e/p_a$, $x_{CM}$ vs. $x_{CP}$ stability marker, build cost).
   - Export/import 100% compatible Craft Schematic JSON/YAML shared seamlessly with AI benchmark mode.

### Definition of Done (Acceptance Gates)
- [ ] **Least-Privilege Enforcement:** Automated security tests confirm `FIDO` and `EECOM` receive `ERR_ROLE_PERMISSION_DENIED` on `uplink_flight_script`, and `GUIDO` uplinks cannot reach a vessel until the human pilot approves via CAPCOM.
- [ ] **Interactive CAD Closure:** Designing a two-stage launcher visually in the dashboard exports a valid v1.0.0 JSON schematic that flies identically in headless benchmark mode.
- [ ] **Live Mission Control Playtest:** Human pilot flies an Earth-to-Moon or binary-planet mission at `1×`–`100×` warp with all four AI officers connected over MCP, receiving live burn callouts from FIDO, thermal/power alerts from EECOM, and approving at least one GUIDO script uplink in flight.

---

## Milestone 5: Decoupled 3D Viewport & Expanded Physics Fidelity

**Goal:** Attach an optional, cleanly decoupled 3D visualization client without adding a single rendering dependency to `libsimcore`, and activate higher-fidelity modular physics plugins for advanced engineering campaigns.

### Scope & Deliverables
1. **Decoupled 3D Renderer Client:**
   - WebGPU / Three.js (or native Rust/Bevy/wgpu via Tauri) optional 3D viewport subscribing solely to the existing C# WebSocket state stream and schematic geometry metadata.
   - Procedural parametric meshes for tanks, nozzles, trusses, fairings, exhaust plumes (expansion-ratio/ambient-pressure reactive!), reentry plasma glow, and planetary atmospheres.
   - Floating-origin camera rendering using anchor-relative coordinates (zero 3D jitter at interplanetary scales).
2. **Expanded Modular Physics Plugins (`libsimcore`):**
   - `IPropellantModel`: Cryogenic boil-off (radiation heat leak vs. insulation mass) and zero-g ullage settling (requiring RCS ullage burn before main-engine vacuum restarts).
   - `IForceModel`: Higher-order gravity harmonics ($J_3, J_4, C_{22}, S_{22}$ for Moon/asteroids) and solar radiation pressure (SRP).
   - `IStructuralModel`: Axial/bending aeroelastic stress modes and stage-coupling loads.
   - `IThermalModel`: Multi-node spacecraft thermal balance (solar flux, planetary albedo/IR, radiator sizing, eclipse battery cold-soak).

### Definition of Done (Acceptance Gates)
- [ ] **Strict Headless Isolation Preserved:** `libsimcore.so` remains 100% free of rendering dependencies; headless benchmark throughput remains $\ge 10{,}000\times$ real-time when Milestone 5 fidelity flags are in balanced mode.
- [ ] **3D Parity:** Any Mission replay recorded in headless Mode 1 plays back smoothly at 60 FPS in the 3D viewport with accurate attitude quaternions, staging separation, and reentry plasma visualization.
- [ ] **High-Fidelity Physics Tests:** Unit tests verify LH2 boil-off rate over a 30-day coast, un-settled vacuum ignition failure without ullage thrust, and lunar mascon ($C_{22}/J_3$) low-orbit perturbation.
