# `<PROJECT_NAME>`

**An open-source, AI-first, real-physics spaceflight simulator and autonomous aerospace engineering benchmark—also playable by humans with AI Mission Control.**

> **Status:** Foundational Specification Phase (Documentation Suite v1.0)  
> **License:** MIT  
> **Primary Target:** Linux (x86_64 / ARM64) — portable headless C++ core + .NET orchestrator + Web/Tauri dashboard

---

## Core Thesis

Existing spaceflight benchmarks suffer from wiki memorization, patched-conic shortcuts, pre-baked Lego parts, and unrealistic token-by-token thruster control loops. `<PROJECT_NAME>` fixes all four with a single deterministic, real-scale N-body physics engine shared across two modes:

1. **Zero-HITL Autonomous AI Benchmark Mode (Anti-Contamination):**
   - Drop any cloud frontier or local quantized LLM (via **MCP** or **OpenAI-compatible tool endpoints**) into **Full-Scale Sol** or a **procedurally generated exotic star system** (binary stars, binary planets with empty-space barycenters, high-G super-Earths, tidally locked resonant worlds).
   - **Fog of War & Scientific Discovery:** Agents start with zero wiki data in procedural systems. They must observe skies via noisy telescopes, fly sounding rockets, fit empirical atmospheric profiles strictly up to altitudes physically flown, and construct their own estimated `WorldModel`.
   - **Epistemic Isolation (Ground Truth vs. Digital Twin):** Dry-run simulations and Lambert solvers execute on an isolated **Digital Twin** populated strictly from the agent's estimated `WorldModel`—never Ground Truth. Bad science causes real trajectories to fail.
   - **Data-Gated Progression (Tier 0 → Tier 3):** Tools unlock strictly from verified telemetry proofs under hard budgets, turnaround clocks, noisy sensors, plasma blackouts, and light-speed communications delays.
2. **Human Pilot + AI Mission Control Mode:**
   - Humans design parametric rockets using the exact same declarative **Craft Schematic DAG (JSON/YAML)** and fly missions alongside up to four role-scoped AI flight controllers (**FIDO**, **EECOM**, **GUIDO**, **CAPCOM**) connected over MCP, with human approval gates on uplinks.

---

## Architecture at a Glance

Milestone 1 targets a **100% decoupled headless physics core + 2D Web/Tauri telemetry, orbital map, and schematic dashboard** (3D visualization attaches cleanly in Milestone 5 without touching the physics core).

| Subsystem | Technology | Key Responsibility |
| :--- | :--- | :--- |
| **Physics Core (`libsimcore.so`)** | **C++20/23** (`f64`, CMake/Ninja, C11 ABI) | Deterministic 4th-order Yoshida N-body + $J_2$, anchor-relative split coordinates, RK4 powered/aero/thermal flight, parametric propulsion; zero GPU dependencies; `10,000×+` real-time headless throughput. |
| **Onboard Flight Computer** | Embedded **LuaJIT 2.1** Sandbox (`50–100 Hz`) | Deterministic onboard GNC scripts written and uplinked by agents/humans; strict per-tick instruction cap, `2 MiB` RAM cap, stripped standard library. |
| **Orchestrator & API** | **C# (.NET 9 / .NET 8 LTS)** | Campaign budgets & clocks, Tier 0–3 gates, Fog-of-War sanitizer, isolated Digital-Twin worker dispatch, light-speed comms delay queue, MCP Server, OpenAI tool adapter, WebSocket hub. |
| **Dashboard / UI (M1)** | **Vite + TypeScript** (wrappable in **Tauri 2**) | 2D orbital plotter (Ground Truth vs. Agent `WorldModel` overlay), live telemetry charts, Craft Schematic DAG viewer/editor, Mission Control flight room console. |

---

## Documentation Index

All foundational specifications are internally consistent and cover the exact equations, schemas, trust boundaries, and milestone acceptance gates:

| Document | Contents |
| :--- | :--- |
| [**`docs/VISION.md`**](docs/VISION.md) | Problem statement, Zero-HITL Benchmark & Human + AI Mission Control modes, non-goals, and **5 candidate working names** (`VisViva`, `Barycenter`, `Apsides`, `Oberth`, `Ephemeris`). |
| [**`docs/ARCHITECTURE.md`**](docs/ARCHITECTURE.md) | System topology, C ABI (`simcore_c_api.h`), LuaJIT sandbox contract, 10,000× headless vs. 1× real-time data flows, light-speed comms delay queue, security isolation, and complete **Craft Schematic JSON DSL** example (`LV-01 Kestrel`). |
| [**`docs/PHYSICS_SPEC.md`**](docs/PHYSICS_SPEC.md) | SI constants, anchor-relative split coordinates, 4th-order Yoshida + RK4 integrators, $J_2$, parametric propulsion & Summerfield flow separation, layered atmospheres, multi-regime aero, Sutton–Graves heating & ablation, sensor noise/blackouts, procedural star-system stability gates, and Milestone 5 fidelity hooks. |
| [**`docs/MCP_API.md`**](docs/MCP_API.md) | Tier 0 → Tier 3 data-gated progression matrix, exact JSON schemas & error envelopes for all 13 MCP tools, Mission Control role permissions (`FIDO`/`EECOM`/`GUIDO`/`CAPCOM`), and quantitative **Benchmark Scoring Rubric**. |
| [**`docs/ROADMAP.md`**](docs/ROADMAP.md) | Five phased, shippable milestones (M1 → M5) with risk mitigations and quantitative **Definition of Done** acceptance gates. |

---

## License

This project is open source under the **MIT License**. No copyrighted game assets, ROMs, or proprietary datasets are included.
