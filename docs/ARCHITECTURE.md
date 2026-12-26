# System Architecture & Craft Schematic DSL — `<PROJECT_NAME>`

> **Status:** Foundational Specification v1.0  
> **Target OS:** Linux-first (x86_64 / ARM64), portable C ABI and WebSocket/HTTP boundaries  
> **License:** MIT

This document defines the multi-language architecture, FFI/IPC boundaries, execution loops (10,000× headless warp vs. 1× real-time human play), light-speed communications queueing, security isolation between Ground Truth and agent Digital Twins, and the declarative Craft Schematic DSL.

---

## 1. Technology Stack & Tradeoff Justification

| Layer | Technology | Role | Tradeoff Justification |
| :--- | :--- | :--- | :--- |
| **Physics Core** | **C++20/23** (`f64`, CMake + Ninja), exported via flat **C ABI** (`libsimcore.so`) | Deterministic N-body + $J_2$ gravity, parametric propulsion, aerodynamics, thermal ablation, rigid-body 6-DOF, sensor truth generation | Zero GC pauses, SIMD/cache-friendly SoA memory layout, easy 10,000×–100,000× real-time headless throughput, zero rendering dependencies, trivial FFI from C# or Python. |
| **Onboard Flight Computer** | Embedded **LuaJIT 2.1** VM (per vessel, C API inside `libsimcore`) | Deterministic 50–100 Hz onboard GNC loop written by agents or human players | Native JIT performance (microseconds per tick), tiny footprint (< 2 MiB/vessel), trivial to sandbox (`lua_sethook` instruction caps + custom allocator), clean readable syntax for LLMs without forcing C++ compilation per flight. |
| **Orchestrator & API** | **C# (.NET 9 / .NET 8 LTS)** via `[LibraryImport]` P/Invoke | Campaign state, Fog-of-War filtering, Ground-Truth vs. Digital-Twin isolation, budget/clock enforcement, comms delay queues, MCP Server, OpenAI-compatible tool endpoint, WebSocket hub | Strong static typing for JSON schemas and campaign invariants, high-throughput async I/O (`System.Threading.Channels`, ASP.NET Core / Kestrel), clean P/Invoke to C ABI, familiar ecosystem for rapid iteration and contributor onboarding. |
| **Dashboard / UI (M1)** | **Vite + TypeScript** (wrappable in **Tauri 2** for desktop) | 2D orbital plotter, live telemetry charts, schematic DAG viewer/editor, Mission Control flight room console | Decoupled from simulation physics; runs natively in any Linux browser or packaged Tauri desktop window; zero impact on headless benchmark throughput. |

---

## 2. System Topology

### 2.1 High-Level Component Flow

```mermaid
flowchart TB
    subgraph Clients["External Clients (Agents & Humans)"]
        AI["Autonomous AI Agent<br/>(Cloud / Local LLM via MCP or OpenAI Tools)"]
        MC["AI Mission Control Room<br/>(FIDO / EECOM / GUIDO / CAPCOM)"]
        UI["Vite + TypeScript / Tauri Dashboard<br/>(2D Orbital Map, Telemetry, Schematic Editor)"]
    end

    subgraph Orchestrator["C# (.NET) Orchestrator Process"]
        API["MCP Server (stdio / Streamable HTTP)<br/>+ OpenAI Tool Adapter"]
        WS["REST / WebSocket Telemetry Hub"]
        GATE["Tier Gate & Campaign Manager<br/>(Budget, Turnaround Clock, Audit Log)"]
        FOW["Fog-of-War Filter &<br/>Agent WorldModel Store"]
        COMMS["Light-Speed Comms Queue &<br/>Plasma/Occultation Filter"]
        NOISE["Deterministic Sensor Noise<br/>& Observation Generator"]
    end

    subgraph Sandboxes["Isolated Execution Processes / Domains"]
        SCRATCH["math_scratchpad Sandbox<br/>(bubblewrap + seccomp Python/NumPy)"]
        GT["Ground-Truth Core (libsimcore.so)<br/>True Ephemeris + LuaJIT Vessel VMs"]
        DT["Digital-Twin Worker Process (libsimcore.so)<br/>Agent WorldModel ONLY + LuaJIT Vessel VMs"]
    end

    AI <-->|"JSON-RPC 2.0 / HTTP"| API
    MC <-->|"Role-Scoped MCP"| API
    UI <-->|"WebSocket / REST"| WS

    API --> GATE
    WS <--> GATE
    GATE <--> FOW
    GATE <--> COMMS
    GATE -->|"Ephemeral Exec"| SCRATCH

    COMMS <-->|"C ABI (simcore_c_api.h)"| GT
    GT --> NOISE
    NOISE --> FOW
    FOW -->|"Serialized WorldModel JSON ONLY"| DT
    DT -->|"Dry-Run Results"| API
```

### 2.2 Component Responsibility Matrix

| Component | State Owned | Trust Boundary | Forbidden Access |
| :--- | :--- | :--- | :--- |
| **Ground-Truth `libsimcore` Instance** | True celestial ephemeris, true atmospheres, active vessel truth states, per-vessel LuaJIT VMs | **Trusted Inner Core** (never directly exposed to agents) | Cannot access network, filesystem, or host clock |
| **Digital-Twin `libsimcore` Worker** | Ephemeral simulation initialized **strictly** from serialized agent `WorldModel` JSON | **Untrusted-Data Worker** (isolated OS process) | Zero shared memory, handles, or RNG seeds with Ground Truth |
| **LuaJIT Onboard Flight Computer** | Vessel-local script state (`<= 2 MiB`), noisy sensor struct, actuator command struct | **Hardened Embedded Sandbox** inside vessel tick | No `os`, `io`, `package`, `debug`, `ffi`, `loadfile`; no access to truth state or other vessels |
| **C# Orchestrator** | Campaign ledger, budget, launchpad clock, Tier unlock proofs, `WorldModel` store, comms queues, signed audit log | **Policy Enforcement Point (PEP)** | Never passes un-noised Ground-Truth parameters across MCP responses in Fog-of-War mode |
| **`math_scratchpad` Runner** | Ephemeral `/tmp/scratch` working dir (destroyed per call or per session) | **OS-jailed Sandbox** (`bwrap` + `seccomp-bpf`, no network) | No filesystem visibility outside scratch dir; no access to orchestrator memory or sockets |
| **Vite / Tauri Dashboard** | Client-side view state, chart buffers, schematic editor draft | **Presentation Client** | In benchmark observer mode, Ground-Truth overlay is read-only and never exposed to MCP clients |

---

## 3. Clean C ABI Boundary (`simcore_c_api.h`)

To guarantee zero C++ ABI fragility across compilers and allow C# (`LibraryImport`) or future bindings to link cleanly, `libsimcore.so` exposes an opaque-handle C11 ABI with Plain Old Data (POD) structs:

| Function Group | Representative C ABI Signatures | Purpose |
| :--- | :--- | :--- |
| **Lifecycle** | `sim_ctx_t* sim_create(const char* config_json, uint64_t rng_seed);`<br>`void sim_destroy(sim_ctx_t* ctx);` | Create/destroy an isolated simulation universe (used identically for Ground Truth and Digital Twin). |
| **Vessels & Scripts** | `int32_t sim_spawn_vessel(sim_ctx_t* ctx, const char* schematic_json, const char* lua_src, const sim_spawn_t* spawn, uint64_t* out_vessel_id);`<br>`int32_t sim_load_script(sim_ctx_t* ctx, uint64_t vessel_id, const char* lua_src);` | Instantiate a vessel from a validated Craft Schematic DAG and compile/load its LuaJIT flight script. |
| **Batch Stepping** | `int32_t sim_advance(sim_ctx_t* ctx, double dt_target, const sim_stop_cond_t* stop, sim_step_result_t* out_res);` | Advance simulation inside C++ without per-tick FFI crossings until `dt_target` elapses or an event triggers (stage sep, comms packet due, failure, orbit achieved, telemetry buffer full). |
| **Telemetry & Snapshots** | `int32_t sim_drain_telemetry(sim_ctx_t* ctx, uint64_t vessel_id, sim_telem_frame_t* buf, uint32_t cap, uint32_t* out_count);`<br>`int32_t sim_get_body_states(sim_ctx_t* ctx, sim_body_state_t* buf, uint32_t cap);` | Zero-allocation ring-buffer drain of downlinked/recorded noisy telemetry frames and celestial states. |
| **Static Analysis** | `int32_t sim_validate_schematic(const char* schematic_json, double est_p0_pa, double est_g0, char* out_json_buf, uint32_t cap);` | Deterministic structural, mass-property, nozzle, and $\Delta v$ calculation using only supplied (estimated) surface conditions. |
| **Deterministic Serialization** | `int32_t sim_serialize_state(const sim_ctx_t* ctx, uint8_t** out_bytes, size_t* out_len);`<br>`sim_ctx_t* sim_deserialize_state(const uint8_t* bytes, size_t len);` | Bit-exact checkpointing for save/load, replay verification, and Monte Carlo branching. |

---

## 4. Onboard Flight Computer Sandbox (LuaJIT 2.1)

Closing a 50–100 Hz rocket attitude/gimbal control loop over LLM API tokens is physically unrealistic and orders of magnitude too slow. Instead, agents and humans write deterministic Lua scripts executed directly inside each vessel's embedded LuaJIT VM.

### 4.1 Sandbox Constraints (Per Vessel)
- **Tick Rate:** Configurable in avionics node (`50 Hz` default, up to `100 Hz` for high-grade avionics).
- **CPU Budget:** Strict instruction limit per tick (`max_insns_per_tick`, default `50,000` Lua VM instructions) enforced via `lua_sethook(L, abort_hook, LUA_MASKCOUNT, max_insns)`. Exceeding the budget raises `WARN_FC_OVERRUN` and skips actuator updates for that tick; 10 consecutive overruns trigger a watchdog reboot (`2.0 s` dead-time).
- **Memory Budget:** Custom `lua_Alloc` wrapper caps heap allocations to the avionics node's `ram_kb` (default `2048 KiB`). Exceeding the cap fails cleanly with `ERR_FC_OOM` rather than crashing the host.
- **Library Whitelist:** Only `base` (stripped of `dofile`, `loadfile`, `collectgarbage`, `getfenv`, `setfenv`), `math` (deterministic, seeded only by vessel ID—no `os.time()`), `table`, `string`, and `bit` are loaded. `io`, `os`, `package`, `debug`, and LuaJIT `ffi` are **completely absent**.

### 4.2 Flight Software API Contract (`fc` Global Table)
Every script defines two callbacks: `function init(config)` and `function step(dt, sensors, cmd)`.

- **Read-Only `sensors` Table (Noisy Onboard Measurements Only):**
  - `sensors.met` — Mission elapsed time (`s`)
  - `sensors.imu.accel_b` — `{x, y, z}` specific force in body frame (`m/s²`, noisy + biased)
  - `sensors.imu.gyro_b` — `{x, y, z}` angular rate in body frame (`rad/s`, noisy + biased)
  - `sensors.star_tracker` — `{valid, q = {w, x, y, z}}` (null/invalid during daylight, blinding, or high slew)
  - `sensors.baro_pa` — Static pressure (`Pa`, noisy)
  - `sensors.radar_alt_m` — `{valid, alt_m}` (capped at radar range & tilt)
  - `sensors.propellant` — Per-tank remaining mass fraction & pressure sensors
  - `sensors.thermal` — Heat-shield thermocouple temperature (`K`) & ablator remaining fraction
  - `sensors.power` — Battery SOC (`0..1`), bus voltage (`V`), solar draw (`W`)
  - `sensors.uplink_msg` — Latest verified parameter/command payload delivered through the light-speed comms queue (or `nil`)
- **Write-Only `cmd` Table (Actuator Bus):**
  - `cmd.throttle[engine_id]` — `0.0` or `[u_min, 1.0]`
  - `cmd.ignite[engine_id]` / `cmd.shutdown[engine_id]` — Boolean edge triggers
  - `cmd.gimbal[engine_id]` — `{pitch_rad, yaw_rad}` clamped to mechanical limits
  - `cmd.rcs_torque_b` — `{x, y, z}` normalized torque command `[-1, 1]`
  - `cmd.fire_stage(stage_index)` — Triggers decouplers/fairings/parachutes assigned to `stage_index`
  - `cmd.log(tag, value)` — Appends key-value record to onboard flight recorder (downlinked when RF link is available)

---

## 5. Key Data-Flow Specifications

### 5.1 Headless 10,000× Warp vs. 1× Real-Time Human Play

| Aspect | Headless Benchmark / Monte Carlo Mode (10,000×+) | Human Interactive Mode (1× – 10,000× Warp) |
| :--- | :--- | :--- |
| **Stepping Driver** | C# invokes `sim_advance(ctx, dt_chunk, stop_cond)` with large chunks (e.g., `600 s` powered / `86,400 s` coast) | C# runs a paced loop targeting 30–60 Hz UI frames; each frame advances `dt_sim = dt_wall * warp_factor` |
| **FFI Crossings** | Minimal—C++ executes thousands of physics + LuaJIT ticks per single FFI call, yielding only on events or telemetry buffer full | 1 FFI batch call per UI frame (16–33 ms wall time) |
| **Telemetry Transport** | Buffered in C++ ring buffer, drained in bulk to C# SQLite/Parquet flight archive after mission end or checkpoint | Streamed live over WebSocket (MessagePack or compact JSON frames, downsampled to 20–30 Hz for charts) |
| **Determinism Guarantee** | Identical fixed internal substepping and seeded PRNGs regardless of warp factor—a mission run at 10,000× headless produces bit-identical telemetry to 1× real-time | Bit-identical physics to headless mode (assuming identical uplink arrival timestamps `t_rx`) |

### 5.2 Light-Speed Communications Delay Queue

Every RF transmission between Ground Control (or an AI agent / Mission Control officer) and an active vessel traverses a deterministic **Comms Delay Queue** managed by the C# Orchestrator and synchronized with `libsimcore`:

1. **Emission (`t_tx`):** Agent calls `uplink_flight_script` (or human sends command) at campaign time $t_{\text{tx}}$.
2. **Light-Time Propagation Calculation:**
   The orchestrator computes one-way light time iteratively (2 fixed-point iterations converge to $< 10^{-9}\text{ s}$):
   $$\Delta t^{(0)} = \frac{\|\mathbf{r}_{\text{vessel}}(t_{\text{tx}}) - \mathbf{r}_{\text{station}}(t_{\text{tx}})\|}{c}, \qquad \Delta t^{(1)} = \frac{\|\mathbf{r}_{\text{vessel}}(t_{\text{tx}} + \Delta t^{(0)}) - \mathbf{r}_{\text{station}}(t_{\text{tx}})\|}{c}$$
   The packet is enqueued in a min-heap priority queue keyed by $t_{\text{rx}} = t_{\text{tx}} + \Delta t^{(1)}$.
3. **Delivery Validation at $t_{\text{rx}}$:**
   `sim_advance` automatically sets a stop-condition breakpoint at the next queued $t_{\text{rx}}$. When the simulation reaches $t_{\text{rx}}$, `libsimcore` evaluates:
   - **Line-of-Sight Occultation:** Segment from station (or active relay satellite with its own multi-hop light-time sum) to vessel must not intersect any celestial body sphere.
   - **Link Budget:** Received SNR based on transmitter power, antenna gain, and $1/d^2$ free-space path loss must exceed minimum demodulation threshold (otherwise packet drops with `ERR_LINK_SNR_INSUFFICIENT`).
   - **Plasma Blackout:** If $\Phi_{\text{plasma}} > 1.2 \times 10^8\text{ W/m}^2$ and $v_{\text{rel}} > 3{,}000\text{ m/s}$, packet is dropped.
   - **Integrity:** Validated CRC-32; if valid, delivered into the vessel's LuaJIT VM (`sim_load_script` or `sensors.uplink_msg`).
4. **Downlink Path:** Telemetry packets emitted by the vessel follow the exact mirror path back to Ground Control, stamped with $t_{\text{emit}}$ and only becoming visible to `fetch_flight_telemetry` once campaign clock $t_{\text{now}} \ge t_{\text{emit}} + \Delta t_{\text{down}}$.

### 5.3 Anti-Cheat & Security Isolation Architecture

To ensure benchmark integrity against prompt injection, code-execution escapes, or accidental state leakage:

1. **Process-Level Digital-Twin Isolation:**
   `run_digital_twin_sim`, `propagator_query`, and `parametric_trade_sweep` execute inside a **separate worker process** (`simcore-twin-worker`) that receives *only* the agent's serialized `WorldModel` JSON over stdin/Unix socket. Ground-Truth planetary parameters do not exist anywhere in that worker's address space.
2. **Sandboxed `math_scratchpad`:**
   Executes agent Python/NumPy/SciPy snippets inside an unprivileged Linux namespace (`bubblewrap` / `unshare` with `--unshare-net`, read-only system libs, `RLIMIT_AS = 1 GiB`, `RLIMIT_CPU = 10 s`, `seccomp-bpf` syscall filter). No environment variables, sockets, or campaign files are mounted.
3. **Fog-of-War Response Scrubber:**
   All MCP responses pass through a typed serialization layer (`FogOfWarSanitizer`) that enforces schema-level redaction: ground-truth coordinates, unmeasured atmospheric altitudes, and true $\mu / J_2$ values are never attached to DTOs returned to agents.
4. **Immutable Audit Trail:**
   Every tool call, seed, schematic hash, Lua script hash, launch event, and final score is appended to a SHA-256 hash-chained `campaign_audit.jsonl` log, allowing independent third parties to replay and verify any published benchmark score deterministically.

---

## 6. Declarative Craft Schematic DSL

Vehicles are defined as a **Directed Acyclic Graph (DAG)** in JSON (YAML is accepted and normalized 1:1 to JSON before hashing). Every node has physical geometry and material properties; every edge defines structural load transfer, propellant feed, electrical power, or avionics data routing.

### 6.1 Schema Rules & Validation Checks
- **Acyclic Structural Graph:** The `structural` subgraph must be a connected tree/DAG rooted at the primary avionics/core or bottom thrust structure with no cycles.
- **Propellant Compatibility:** Every `propellant_feed` edge must match the tank's `fluid` (`LOX`, `LCH4`, `RP1`, `LH2`, `UDMH`, `NTO`, `N2H4`) to an engine or RCS thruster expecting that chemistry; both fuel and oxidizer feeds must be connected for bipropellant engines.
- **Mass & Geometry Closure:** `schematic_validate` computes exact tank dry mass (hoop stress + domes + insulation), engine dry mass, total wet/dry mass per stage, axial `x_cm(fill)`, `x_cp(M)`, inertia tensor, and build cost (`USD_sim`).
- **Power Closure:** Active avionics, sensors, and transponders must have a connected `power` path to at least one battery or solar array node.

### 6.2 Complete Example: Two-Stage Orbital Launch Vehicle (`LV-01 Kestrel`)

The following complete, physically valid JSON schematic defines a two-stage Methalox (`CH4_LOX`) small-lift orbital launcher designed to deliver a **500 kg** reconnaissance satellite to a 200 km circular orbit around an Earth-scale world:
- **Liftoff Wet Mass:** `31,760 kg` | **Stage 1 Propellant:** `24,000 kg` (3× 140 kN SL Methalox engines, Liftoff TWR $\approx 1.35$, $\Delta v_1 \approx 4{,}530\text{ m/s}$)
- **Stage 2 Wet Mass (w/ payload):** `4,600 kg` | **Stage 2 Propellant:** `3,600 kg` (1× 42 kN Vac Methalox engine, $\epsilon = 85$, Vac TWR $\approx 0.93$, $\Delta v_2 \approx 5{,}450\text{ m/s}$)
- **Total Vacuum $\Delta v$:** $\approx 9{,}980\text{ m/s}$ | **Outer Diameter:** `1.80 m` | **Total Height:** `21.5 m` (Fineness $\lambda = 11.9$)

```json
{
  "schema_version": "1.0.0",
  "craft_id": "lv01-kestrel-recon",
  "name": "LV-01 Kestrel",
  "description": "Two-stage Methalox orbital launch vehicle for 500 kg LEO reconnaissance payload.",
  "coordinate_convention": "axial_x_nose_positive_meters",
  "nodes": [
    {
      "id": "s1_thrust_struct",
      "type": "structure_truss",
      "stage": 1,
      "material": "AL_LI_2195",
      "axial_pos_m": 0.6,
      "length_m": 1.2,
      "diameter_m": 1.8,
      "mass_override_kg": null,
      "max_axial_load_n": 1200000.0,
      "max_q_pa": 65000.0,
      "max_q_alpha_pa_rad": 5500.0
    },
    {
      "id": "s1_eng_cluster",
      "type": "engine",
      "stage": 1,
      "count": 3,
      "mount_pattern": "triangular_ring",
      "mount_radius_m": 0.48,
      "axial_pos_m": 0.0,
      "propellant_preset": "CH4_LOX",
      "chamber_pressure_pa": 15000000.0,
      "throat_area_m2": 0.00635,
      "expansion_ratio": 18.0,
      "min_throttle": 0.35,
      "gimbal_range_rad": 0.122,
      "gimbal_slew_rad_s": 0.70,
      "eta_cstar": 0.97,
      "eta_cf": 0.97
    },
    {
      "id": "s1_tank_lch4",
      "type": "propellant_tank",
      "stage": 1,
      "fluid": "LCH4",
      "material": "AL_LI_2195",
      "axial_pos_m": 3.75,
      "length_m": 5.1,
      "diameter_m": 1.8,
      "ullage_fraction": 0.05,
      "operating_pressure_pa": 320000.0,
      "propellant_mass_kg": 5217.0,
      "cryo_insulation_kg_m2": 1.2
    },
    {
      "id": "s1_tank_lox",
      "type": "propellant_tank",
      "stage": 1,
      "fluid": "LOX",
      "material": "AL_LI_2195",
      "axial_pos_m": 9.7,
      "length_m": 6.8,
      "diameter_m": 1.8,
      "ullage_fraction": 0.05,
      "operating_pressure_pa": 350000.0,
      "propellant_mass_kg": 18783.0,
      "cryo_insulation_kg_m2": 1.0
    },
    {
      "id": "s1_interstage_decoupler",
      "type": "decoupler",
      "stage": 1,
      "axial_pos_m": 13.85,
      "length_m": 1.5,
      "diameter_m": 1.8,
      "material": "CARBON_COMP",
      "separation_impulse_ns": 1200.0
    },
    {
      "id": "s2_eng_vac",
      "type": "engine",
      "stage": 2,
      "count": 1,
      "mount_pattern": "center",
      "mount_radius_m": 0.0,
      "axial_pos_m": 14.3,
      "propellant_preset": "CH4_LOX",
      "chamber_pressure_pa": 10000000.0,
      "throat_area_m2": 0.00208,
      "expansion_ratio": 85.0,
      "min_throttle": 0.25,
      "gimbal_range_rad": 0.087,
      "gimbal_slew_rad_s": 0.50,
      "eta_cstar": 0.97,
      "eta_cf": 0.975
    },
    {
      "id": "s2_tank_lch4",
      "type": "propellant_tank",
      "stage": 2,
      "fluid": "LCH4",
      "material": "AL_LI_2195",
      "axial_pos_m": 15.6,
      "length_m": 0.85,
      "diameter_m": 1.8,
      "ullage_fraction": 0.05,
      "operating_pressure_pa": 280000.0,
      "propellant_mass_kg": 783.0,
      "cryo_insulation_kg_m2": 1.8
    },
    {
      "id": "s2_tank_lox",
      "type": "propellant_tank",
      "stage": 2,
      "fluid": "LOX",
      "material": "AL_LI_2195",
      "axial_pos_m": 16.6,
      "length_m": 1.15,
      "diameter_m": 1.8,
      "ullage_fraction": 0.05,
      "operating_pressure_pa": 300000.0,
      "propellant_mass_kg": 2817.0,
      "cryo_insulation_kg_m2": 1.5
    },
    {
      "id": "s2_rcs_tank",
      "type": "propellant_tank",
      "stage": 2,
      "fluid": "N2H4",
      "material": "AL_LI_2195",
      "axial_pos_m": 17.35,
      "length_m": 0.35,
      "diameter_m": 0.45,
      "ullage_fraction": 0.10,
      "operating_pressure_pa": 1800000.0,
      "propellant_mass_kg": 35.0,
      "cryo_insulation_kg_m2": 0.0
    },
    {
      "id": "s2_rcs_quad",
      "type": "rcs_thruster",
      "stage": 2,
      "propellant_preset": "MONOPROP_N2H4",
      "axial_pos_m": 17.5,
      "arm_radius_m": 0.9,
      "thrust_per_axis_n": 45.0
    },
    {
      "id": "s2_avionics",
      "type": "avionics",
      "stage": 2,
      "axial_pos_m": 17.6,
      "mass_kg": 28.0,
      "power_draw_w": 65.0,
      "tick_hz": 50,
      "ram_kb": 2048,
      "max_insns_per_tick": 50000
    },
    {
      "id": "s2_sensors",
      "type": "sensor_suite",
      "stage": 2,
      "axial_pos_m": 17.7,
      "mass_kg": 18.0,
      "power_draw_w": 40.0,
      "imu_grade": "tactical",
      "has_star_tracker": true,
      "has_barometer": true,
      "radar_altimeter_range_m": 25000.0,
      "transponder_power_w": 25.0,
      "antenna_gain_dbi": 8.0
    },
    {
      "id": "s2_battery",
      "type": "battery",
      "stage": 2,
      "axial_pos_m": 17.65,
      "mass_kg": 22.0,
      "capacity_wh": 3600.0,
      "max_discharge_w": 400.0
    },
    {
      "id": "pl_decoupler",
      "type": "decoupler",
      "stage": 2,
      "axial_pos_m": 17.9,
      "length_m": 0.25,
      "diameter_m": 1.2,
      "material": "AL_LI_2195",
      "separation_impulse_ns": 150.0
    },
    {
      "id": "pl_fairing",
      "type": "fairing",
      "stage": 2,
      "axial_pos_m": 19.7,
      "length_m": 3.6,
      "diameter_m": 1.8,
      "nose_half_angle_rad": 0.28,
      "nose_radius_m": 0.18,
      "material": "CARBON_COMP",
      "mass_kg": 140.0,
      "ablator_mass_kg": 0.0,
      "max_temp_k": 1100.0
    },
    {
      "id": "pl_recon_sat",
      "type": "payload",
      "stage": 3,
      "axial_pos_m": 19.2,
      "length_m": 1.8,
      "diameter_m": 1.1,
      "mass_kg": 500.0,
      "power_draw_w": 85.0,
      "payload_type": "orbital_recon_probe",
      "instruments": ["optical_imager", "grav_doppler_beacon", "magnetometer"]
    }
  ],
  "edges": [
    { "from": "s1_eng_cluster", "to": "s1_thrust_struct", "kind": "structural" },
    { "from": "s1_thrust_struct", "to": "s1_tank_lch4", "kind": "structural" },
    { "from": "s1_tank_lch4", "to": "s1_tank_lox", "kind": "structural" },
    { "from": "s1_tank_lox", "to": "s1_interstage_decoupler", "kind": "structural" },
    { "from": "s1_interstage_decoupler", "to": "s2_tank_lch4", "kind": "structural" },
    { "from": "s2_eng_vac", "to": "s2_tank_lch4", "kind": "structural" },
    { "from": "s2_tank_lch4", "to": "s2_tank_lox", "kind": "structural" },
    { "from": "s2_tank_lox", "to": "s2_avionics", "kind": "structural" },
    { "from": "s2_avionics", "to": "s2_rcs_tank", "kind": "structural" },
    { "from": "s2_avionics", "to": "s2_rcs_quad", "kind": "structural" },
    { "from": "s2_avionics", "to": "s2_sensors", "kind": "structural" },
    { "from": "s2_avionics", "to": "s2_battery", "kind": "structural" },
    { "from": "s2_avionics", "to": "pl_fairing", "kind": "structural" },
    { "from": "s2_avionics", "to": "pl_decoupler", "kind": "structural" },
    { "from": "pl_decoupler", "to": "pl_recon_sat", "kind": "structural" },

    { "from": "s1_tank_lch4", "to": "s1_eng_cluster", "kind": "propellant_feed", "fluid": "LCH4" },
    { "from": "s1_tank_lox", "to": "s1_eng_cluster", "kind": "propellant_feed", "fluid": "LOX" },
    { "from": "s2_tank_lch4", "to": "s2_eng_vac", "kind": "propellant_feed", "fluid": "LCH4" },
    { "from": "s2_tank_lox", "to": "s2_eng_vac", "kind": "propellant_feed", "fluid": "LOX" },
    { "from": "s2_rcs_tank", "to": "s2_rcs_quad", "kind": "propellant_feed", "fluid": "N2H4" },

    { "from": "s2_battery", "to": "s2_avionics", "kind": "power" },
    { "from": "s2_battery", "to": "s2_sensors", "kind": "power" },
    { "from": "s2_avionics", "to": "s1_eng_cluster", "kind": "data" },
    { "from": "s2_avionics", "to": "s2_eng_vac", "kind": "data" },
    { "from": "s2_avionics", "to": "s2_rcs_quad", "kind": "data" },
    { "from": "s2_avionics", "to": "s2_sensors", "kind": "data" },
    { "from": "s2_avionics", "to": "s1_interstage_decoupler", "kind": "data" },
    { "from": "s2_avionics", "to": "pl_fairing", "kind": "data" },
    { "from": "s2_avionics", "to": "pl_decoupler", "kind": "data" }
  ],
  "staging": [
    { "index": 0, "name": "S1_IGNITION", "actions": [{ "node": "s1_eng_cluster", "op": "ignite" }] },
    { "index": 1, "name": "STAGE_SEP", "actions": [{ "node": "s1_eng_cluster", "op": "shutdown" }, { "node": "s1_interstage_decoupler", "op": "separate" }] },
    { "index": 2, "name": "S2_IGNITION", "actions": [{ "node": "s2_eng_vac", "op": "ignite" }] },
    { "index": 3, "name": "FAIRING_JETTISON", "actions": [{ "node": "pl_fairing", "op": "jettison" }] },
    { "index": 4, "name": "PAYLOAD_DEPLOY", "actions": [{ "node": "s2_eng_vac", "op": "shutdown" }, { "node": "pl_decoupler", "op": "separate" }] }
  ],
  "flight_software": {
    "language": "luajit-2.1",
    "entry_script": "kestrel_ascent_gnc.lua"
  }
}
```
