# Milestones

Detailed scope, technical risks, and quantitative Definition of Done acceptance gates for every milestone live in [docs/ROADMAP.md](ROADMAP.md). Milestone 1 is broken into three reviewable sub-milestones (`M1a`, `M1b`, `M1c`), each on its own feature branch.

## Next
- **User**: Sign in to GitHub in the terminal via `gh auth login --web -h github.com -p https` (using Firefox), push `main` (`git push -u origin main`), and confirm ready to dispatch `M1a`.
- **Worker (after auth/push)**: `docs/prompts/M1a-physics-core-and-luajit.md` on branch `m1a-physics-core-and-luajit` (from `main`).

## Milestones
| # | Milestone | Status | Tag |
|---|-----------|--------|-----|
| M0 | Foundational specification suite v1.0, `Oberth` lock-in & coordinator adoption | done | |
| M1a | C++20/23 headless physics core (`libsimcore.so`), C11 ABI, embedded LuaJIT 2.1 sandbox, Craft Schematic validator & `LV-01 Kestrel` ascent tests | ready | |
| M1b | C# (.NET 10 LTS) orchestrator, P/Invoke bridge, Tier 0/1 MCP server, `bwrap` `math_scratchpad` & WebSocket/REST hub | planned | |
| M1c | Vite + TypeScript 2D orbital plotter, live telemetry charts, Craft Schematic DAG viewer & optional Tauri 2 wrap | planned | |
| M2 | Full-Scale Sol, Tier 2 Digital Twin isolation, noisy sensors, light-speed comms & Zero-HITL runner ([ROADMAP § M2](ROADMAP.md#milestone-2-full-scale-sol-tier-2-digital-twin-isolation-noisy-sensors--zero-hitl-runner)) | planned | |
| M3 | Procedural exotic star systems, Fog-of-War discovery loop & Tier 3 deep-space ops ([ROADMAP § M3](ROADMAP.md#milestone-3-procedural-exotic-star-systems-fog-of-war-discovery-loop--tier-3-deep-space-ops)) | planned | |
| M4 | Human Pilot + AI Mission Control flight room (`FIDO`/`EECOM`/`GUIDO`/`CAPCOM`) & visual schematic CAD editor ([ROADMAP § M4](ROADMAP.md#milestone-4-human-pilot--ai-mission-control-flight-room--visual-schematic-cad-editor)) | planned | |
| M5 | Decoupled 3D viewport & expanded physics fidelity plugins ([ROADMAP § M5](ROADMAP.md#milestone-5-decoupled-3d-viewport--expanded-physics-fidelity)) | planned | |

## Progress log
- 2026-12-25: Locked in project name **Oberth** (`https://github.com/Trooper-code/Oberth`), rebased onto `origin/main` (MIT `LICENSE`), installed Linux M1 toolchains (`gcc-c++`, `cmake`, `make`, `dotnet-sdk-10.0`, `nodejs`/`npm`, `gh`, `numpy`/`scipy`), finalized `D4`/`D5`, and drafted `docs/prompts/M1a-physics-core-and-luajit.md`.
- 2026-12-25: Authored foundational specification suite v1.0 (`README.md`, `docs/VISION.md`, `docs/ARCHITECTURE.md`, `docs/PHYSICS_SPEC.md`, `docs/MCP_API.md`, `docs/ROADMAP.md`) and adopted project with `agent-coordinator`.
