# Decisions

One entry per real architectural or project choice. Newest first. Before reopening a settled choice, read its entry; if new facts change the answer, add a new entry that supersedes the old one rather than editing history.

## D4 · 2026-12-25 · Candidate project name (`Oberth` vs. `Ephemeris`)
**Status:** proposed (awaiting user confirmation)
**Decided:** Recommend adopting **`Oberth`** and replacing `<PROJECT_NAME>` across all docs and repo slug.
**Rejected:**
- `Ephemeris`: Taken in space games/simulators — an upcoming 4X/real-time physics space warfare game on Steam is titled *Ephemeris* (by Tuomas Pöyhtäri), and `Canleskis/ephemeris-explorer` is an existing open-source Rust/Bevy N-body orbital simulator on GitHub.
**Why:** Web search confirmed `Oberth` has no conflicting Steam spaceflight game or major GitHub spaceflight simulator/benchmark (only conceptual references to the Oberth effect and a ship name in *X4: Foundations*). See [VISION.md § 5](VISION.md#5-candidate-working-names).
**Revisit if:** The user prefers another candidate (`VisViva`, `Barycenter`, `Apsides`) or a compound name.
**Supersedes:** nothing

## D3 · 2026-12-25 · Milestone 1 visual target: Headless physics + 2D dashboard first (defer 3D to M5)
**Status:** agreed
**Decided:** Build a 100% rendering-decoupled C++ physics core and a 2D Vite/TypeScript (Tauri-wrappable) telemetry, orbital-map, and schematic dashboard in Milestone 1; attach an optional 3D viewport only in Milestone 5.
**Rejected:**
- Coupling physics to a 3D game engine (Unity/Godot/Bevy) from Milestone 1: slows headless Monte Carlo/AI benchmark runs and couples physics ticks to frame rendering.
**Why:** Core thesis requires `10,000x+` real-time headless throughput and clean CI testing with zero GPU dependencies (unverified until M1 throughput gate passes). See [VISION.md § 6](VISION.md#6-design-non-goals-explicit-boundaries) and [ROADMAP.md § Milestone 1](ROADMAP.md#milestone-1-headless-physics-core-luajit-gnc-tier-01-mcp--2d-telemetry-dashboard).
**Revisit if:** User decides 3D inspection is required earlier than Milestone 5.
**Supersedes:** nothing

## D2 · 2026-12-25 · Epistemic isolation (Ground Truth vs. Digital Twin) and data-gated Tier 0–3 tools
**Status:** agreed
**Decided:** Isolate Ground-Truth simulation from agent Digital-Twin dry runs (initialized solely from the agent's serialized `WorldModel` JSON) and unlock Tier 0 → Tier 3 MCP tools strictly from verifiable physical telemetry proofs.
**Rejected:**
- Exposing Ground-Truth parameters or giving all orbital planning tools on turn 1: enables wiki memorization and removes the scientific discovery loop.
**Why:** Prevents benchmark contamination and rewards real system identification (unverified in code until M2/M3). See [ARCHITECTURE.md § 5.3](ARCHITECTURE.md#53-anti-cheat--security-isolation-architecture) and [MCP_API.md § 1](MCP_API.md#1-data-gated-tool-progression-matrix).
**Revisit if:** Track A (Known Sol) requires a quick-start sandbox mode that starts at Tier 2.
**Supersedes:** nothing

## D1 · 2026-12-25 · Core multi-language technology stack (Linux-first, MIT)
**Status:** agreed
**Decided:** Use C++20/23 (`f64`, CMake/Ninja, C11 ABI `libsimcore.so`) for physics, embedded LuaJIT 2.1 (`50–100 Hz`) for sandboxed onboard vessel flight software, C# (.NET) for orchestration/campaign/MCP/OpenAI endpoints, and Vite + TypeScript (wrappable in Tauri 2) for the UI.
**Rejected:**
- Pure Python physics core: cannot sustain `10,000x+` real-time N-body + 6-DOF powered flight.
- Closing 50 Hz thruster loops directly with LLM tokens: violates light-speed latency and burns excessive tokens.
**Why:** Balances deterministic native physics throughput, fast sandboxed GNC scripting, strongly typed API orchestration, and clean UI decoupling (unverified until M1 build). See [ARCHITECTURE.md § 1](ARCHITECTURE.md#1-technology-stack--tradeoff-justification).
**Revisit if:** Open M1 questions (.NET 8 LTS vs .NET 9, LuaJIT `FetchContent` vs system, `bwrap` vs fallback, Tauri timing) reveal Linux distro packaging blockers.
**Supersedes:** nothing
