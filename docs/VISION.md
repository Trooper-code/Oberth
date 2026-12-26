# Vision & Problem Statement — `<PROJECT_NAME>`

> **Status:** Foundational Specification v1.0  
> **License:** MIT  
> **Target Platform:** Linux-first (x86_64 / ARM64), portable C++20/23 + .NET + TypeScript stack  
> **Naming Note:** `<PROJECT_NAME>` is used as a placeholder throughout the documentation suite until a final working name is selected from Section 5 below.

---

## 1. The Problem With Current Spaceflight Benchmarks

Evaluating autonomous AI agents on real engineering and scientific discovery requires an environment where **memorization fails and first-principles reasoning is mandatory**. Existing spaceflight simulators and agent harnesses fail this test in four structural ways:

1. **Wiki Contamination & Memorization:**
   - Benchmarks built on Kerbal Space Program (KSP) or static Earth-only presets are thoroughly saturated in LLM pretraining corpora. An agent does not need to calculate Kerbin's scale height ($H \approx 5{,}600\text{ m}$), Mun transfer $\Delta v$ ($\approx 860\text{ m/s}$), or optimal gravity-turn pitch schedules—it simply recites forum guides and kRPC boilerplate from memory.
2. **Patched-Conic Simplifications:**
   - Two-body patched conics eliminate the richest classes of orbital mechanics problems: Lagrange-point station-keeping, low-energy ballistic captures, $J_2$ sun-synchronous precession, three-body perturbation drift, and binary systems orbiting an empty-space barycenter.
3. **Lego-Part Abstraction vs. Engineering Tradeoffs:**
   - Pre-baked parts with arbitrary static stats (`"Mainsail"`, `"FL-T800"`) reduce vehicle design to discrete part-picking. Real aerospace engineering is continuous constrained optimization: trading nozzle expansion ratio against sea-level flow separation, chamber pressure against turbopump dry mass, tank pressure against hoop-stress wall thickness, and ablator mass against reentry peak heat flux.
4. **Real-Time Rendering Bottlenecks & Unrealistic Control Loops:**
   - Coupling simulation ticks to a 60 FPS 3D game engine makes Monte Carlo optimization and large-scale LLM evaluation prohibitively slow.
   - Worse, many LLM-in-the-loop harnesses let a language model emit raw throttle/steering commands every 0.5 seconds over zero-latency links—bypassing both the physics of light-speed communications delay and the real engineering discipline of writing deterministic onboard Guidance, Navigation, and Control (GNC) flight software.

`<PROJECT_NAME>` is designed from the ground up to solve all four flaws simultaneously, while remaining genuinely fun, legible, and rewarding for human players.

---

## 2. Core Thesis

`<PROJECT_NAME>` is an **AI-first, real-physics spaceflight simulator and autonomous aerospace engineering benchmark** that unifies two traditionally separate worlds under one deterministic physics engine and one declarative vehicle format:

1. **An Anti-Contamination Scientific & Engineering Benchmark** where frontier cloud models or local quantized LLMs must discover the physics of unknown star systems from noisy telemetry, build their own mathematical world models, design parametric rockets from scratch, and write deterministic onboard LuaJIT flight software to execute missions under real budgets, clocks, and light-speed delays.
2. **A Human-Playable Spaceflight Sandbox with AI Mission Control** where a human engineer designs vehicles and flies missions alongside specialized AI flight-room officers (**FIDO**, **EECOM**, **GUIDO**, **CAPCOM**) connected over the exact same Model Context Protocol (MCP) interface.

Everything in `<PROJECT_NAME>` obeys one invariant: **the physics engine is never simplified to accommodate an agent or a player, and no agent is ever granted access to ground-truth world parameters it has not physically measured.**

---

## 3. Mode 1: Zero-HITL Autonomous AI Benchmark Mode

In Zero-HITL (Zero Human-in-the-Loop) mode, an AI agent—whether a cloud frontier model or a local quantized model exposed via MCP or OpenAI-compatible tool endpoints—is dropped into a campaign with a fixed monetary budget, a launchpad turnaround clock, a mission deadline, and a set of scored objectives (e.g., *establish stable low orbit*, *characterize companion body mass and atmosphere*, *land a 250 kg science package intact on a binary moon*, *execute a sample return*).

### 3.1 Two Benchmark Tracks

| Track | Environment | Primary Capabilities Tested |
| :--- | :--- | :--- |
| **Track A: Full-Scale Sol** | Real-scale Sun, planets, and major moons (`f64` N-body + $J_2$ + real atmospheres), J2000-aligned ephemeris | Real-scale rocket engineering ($\sim 9.3\text{ km/s}$ to LEO), real propulsion tradeoffs, interplanetary Lambert timing, reentry thermal management, GNC scripting |
| **Track B: Procedural Exotic Systems (Anti-Contamination)** | Deterministically seeded, dynamically verified star systems: binary stars, binary planets with empty-space barycenters, high-G super-Earths, tidally locked worlds, eccentric moons | Scientific method under Fog of War, experimental design (sounding rockets & recon probes), system identification from noisy sensors, non-Keplerian N-body navigation |

### 3.2 Fog of War & Scientific Discovery Loop

In Track B (and optionally in "Blind Sol" challenge runs), the agent begins at **Tier 0** with **zero wiki data**:
- It knows only basic pad-level measurements at its launch site (local surface gravity $g_0$, local surface pressure $P_0$, local temperature $T_0$, and a noisy ground-based optical/spectroscopic telescope).
- It does **not** know the planet's radius $R$, gravitational parameter $\mu$, $J_2$ oblateness, rotation rate $\omega$, atmospheric scale height $H(h)$, composition/molar mass $M$, or the exact ephemerides of neighboring moons and companion stars.
- To learn these parameters, the agent must act as a scientist and test engineer:
  1. Take time-separated `ground_telescope` observations to estimate orbital periods, angular diameters, and crude ephemerides.
  2. Design and fly low-cost **sounding rockets** and **suborbital probes** carrying barometers, thermocouples, IMUs, and radar altimeters.
  3. Fit empirical atmospheric models **strictly up to the maximum altitude physically flown** (`fit_atmosphere_profile`).
  4. Fly orbital reconnaissance missions to resolve $\mu$, $J_2$, and deep-space ephemerides via Doppler/optical tracking.
  5. Only after measuring the environment can it accurately size orbital launchers, heat shields, and landers.

### 3.3 Ground Truth vs. Digital Twin Isolation

A defining architectural principle of `<PROJECT_NAME>` is **epistemic separation**:
- **Ground Truth Engine:** Holds the true planetary parameters, true atmospheric layers, and true N-body state. Executes actual `launch_vehicle` and `static_fire_test` calls, returning only **noisy, delayed, plasma-blackout-filtered sensor telemetry**.
- **Digital Twin Engine (Tier 2+):** When an agent runs dry-run trajectory simulations (`run_digital_twin_sim`), Lambert solvers (`propagator_query`), or parameter sweeps (`parametric_trade_sweep`), the orchestrator instantiates an isolated copy of the C++ physics core populated **exclusively from the agent's own estimated `WorldModel`**.
- **Consequence:** If the agent mis-estimated atmospheric molar mass by 15% or forgot to measure $J_2$ precession, its Digital Twin will predict a clean orbital insertion while the real vehicle burns up or reenters prematurely. Good science directly pays off in engineering reliability.

### 3.4 Data-Gated Tool Progression (Tier 0 → Tier 3)

Capabilities are not handed out on turn 1, nor gated behind arbitrary game points. They unlock strictly when the agent produces verifiable physical telemetry:

- **Tier 0 (Ground Zero):** Sandboxed numerical math (`math_scratchpad`), noisy ground telescope (`ground_telescope`), schematic structural/propulsion validator (`schematic_validate`), pad static-fire tests (`static_fire_test`), and live launches (`launch_vehicle`).
- **Tier 1 (Atmospheric & Flight Forensics):** Unlocks after ≥ 1 flight returns valid telemetry above 1 km altitude. Adds `fetch_flight_telemetry` and altitude-bounded `fit_atmosphere_profile`.
- **Tier 2 (Digital Twin & Ephemeris):** Unlocks after fitting ≥ 1 atmospheric profile (or sounding above the sensible atmosphere) and gathering ≥ 3 time-separated astrometric/orbital tracking observations. Adds `update_world_model`, `run_digital_twin_sim`, and `propagator_query`.
- **Tier 3 (Deep-Space Operations):** Unlocks after achieving a verified closed orbit (≥ 1 complete revolution above sensible atmosphere) with an active communications transponder/relay. Adds `fleet_schedule`, `parametric_trade_sweep`, and light-speed-delayed `uplink_flight_script`.

### 3.5 Anti-Cheat & Fairness Constraints

- **Hard Resource Budgets:** Every static fire, vehicle build, propellant load, and telescope allocation deducts from a finite campaign budget and advances the campaign clock (manufacturing lead time + launchpad turnaround).
- **Light-Speed Communications Delay:** Commands and script uplinks travel at $c = 299{,}792{,}458\text{ m/s}$ and fail during planetary occultation or reentry plasma blackouts. Agents **cannot** close 50 Hz thruster loops with LLM tokens; they must write and uplink deterministic **LuaJIT** onboard GNC scripts.
- **Noisy Sensors & Physical Failures:** IMU gyro/accelerometer bias drift, star-tracker blinding cones, radar altimeter range caps, nozzle flow-separation destruction, max-Q structural failure, and heat-shield burn-through.
- **Strict Sandboxing:** `math_scratchpad` and vessel LuaJIT VMs run with strict CPU/RAM quotas and zero visibility into Ground-Truth memory or host filesystems. All benchmark runs produce a cryptographically chained audit log for reproducible verification.

---

## 4. Mode 2: Human Pilot + AI Mission Control Mode

`<PROJECT_NAME>` is not a dry CLI harness—it is a playable, deeply engaging spaceflight simulator where humans and AI agents share the exact same universe, physics engine, and craft schematic format.

### 4.1 Human Workflow
- **Design:** Author or visually edit parametric vehicle schematics (tank geometry, propellant chemistry, engine chamber pressure & expansion ratio, staging DAG, heat-shield thickness) in the Vite/Tauri dashboard.
- **Fly:** Launch and fly missions at 1× real-time (or smooth time-warp up to 10,000×), either executing onboard LuaJIT guidance scripts, issuing manual throttle/attitude overrides (when within comms latency), or coordinating multi-vessel missions on the 2D orbital map (with a decoupled 3D viewport planned in Milestone 5).
- **Inspect:** Compare live telemetry curves (dynamic pressure $q$, Mach, stagnation heat flux, propellant margins, apoapsis/periapsis) against planned flight profiles in real time.

### 4.2 AI Mission Control Flight Room (MCP Multi-Agent)
Humans can optionally staff a virtual Mission Control room with up to four specialized AI officers—backed by any MCP-compatible cloud or local LLM—each scoped with least-privilege tool permissions and dedicated telemetry subscriptions:

| Callsign | Full Title | Primary Responsibility in Flight |
| :--- | :--- | :--- |
| **FIDO** | Flight Dynamics Officer | Computes launch windows, Lambert transfers, mid-course corrections, orbital insertion burn parameters, and periapsis/apoapsis safety margins. |
| **EECOM** | Electrical, Environmental & Consumables Manager | Monitors propellant residuals, oxidizer/fuel boil-off and mixture margins, battery state of charge, solar generation, thermal loads, and ablator depletion. |
| **GUIDO** | Guidance, Navigation & Control Officer | Monitors IMU drift, star-tracker health, attitude error, and aerodynamic loads; authors and validates patched LuaJIT GNC scripts for uplink. |
| **CAPCOM** | Capsule Communicator | Synthesizes inputs from FIDO, EECOM, and GUIDO into concise, prioritized callouts for the human pilot (e.g., *"Go for staging"*, *"Max-Q approaching"*, *"Uplink window closes in 90 seconds"*), and stages approved uplinks. |

**Safety Gate:** In Human Mode, no AI officer can autonomously trigger destructive commands (stage separation, flight termination, or overwriting active flight software) without explicit human approval via the CAPCOM confirmation queue—unless the player explicitly enables "Autonomous Flight Director" authority for a given phase.

---

## 5. Candidate Working Names

Below are five concise, aerospace-authentic, memorable, non-trademarked working names pitched for `<PROJECT_NAME>`:

1. **`VisViva`** — Named after the vis-viva orbital energy equation ($v^2 = \mu(2/r - 1/a)$); immediately signals first-principles orbital math and real-physics rigor.
2. **`Barycenter`** — Spotlights the simulator's signature anti-memorization hook: true N-body physics and binary worlds orbiting empty-space centers of mass.
3. **`Apsides`** — The classical astronomical term for orbital extremes (periapsis and apoapsis); short, crisp, and equally natural as a game title and an AI benchmark name.
4. **`Oberth`** — Honors Hermann Oberth and the Oberth effect, reflecting a system that rewards mathematical insight and high-efficiency trajectory design over brute force.
5. **`Ephemeris`** — Ties directly to the Fog-of-War discovery loop, where agents and players must construct their own celestial ephemerides from raw, noisy observations before navigating deep space.

---

## 6. Design Non-Goals (Explicit Boundaries)

To keep scope focused and engineering quality high, `<PROJECT_NAME>` explicitly avoids:
- **No proprietary or copyrighted assets** (100% open source under MIT License; procedural/parametric geometry and clean data formats).
- **No rendering-coupled physics** (the C++ physics core compiles and passes all tests with zero GPU, OpenGL, Vulkan, or windowing dependencies).
- **No magic game-balance tweaks** (no "reaction wheels with infinite torque," no "atmospheres that end abruptly at 70 km on a tiny 600 km planet," and no hidden auto-aim).
- **No Milestone 1 3D engine distraction** (Milestone 1 ships a fast, crisp 2D orbital map, live telemetry plots, and schematic DAG viewer/editor; 3D rendering attaches cleanly as an optional client in Milestone 5).
