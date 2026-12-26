# Milestones

Detailed scope, technical risks, and quantitative Definition of Done acceptance gates for every milestone live in [docs/ROADMAP.md](ROADMAP.md).

## Next
- **User**: Confirm final project name (`Oberth` is clear; `Ephemeris` is taken by an upcoming Steam 4X game and `Canleskis/ephemeris-explorer`) and confirm the open Milestone 1 setup choices in `docs/DECISIONS.md` (`.NET 9` vs `.NET 8 LTS`, LuaJIT `FetchContent` vs system, `bwrap` sandbox, Tauri timing, and whether to install missing Linux build toolchains).
- **Coordinator (after confirmation)**: Finalize naming across docs, create `docs/prompts/M1-physics-core-and-scaffold.md`, run `check-prompt.py`, and dispatch the first M1 worker.

## Milestones
| # | Milestone | Status | Tag |
|---|-----------|--------|-----|
| M0 | Foundational specification suite & coordinator adoption | done | |
| M1 | Headless C++ N-body core, LuaJIT GNC, Craft Schematic DSL, Tier 0/1 MCP & 2D Vite/Tauri dashboard ([ROADMAP § M1](ROADMAP.md#milestone-1-headless-physics-core-luajit-gnc-tier-01-mcp--2d-telemetry-dashboard)) | planned | |
| M2 | Full-Scale Sol, Tier 2 Digital Twin isolation, noisy sensors, light-speed comms & Zero-HITL runner ([ROADMAP § M2](ROADMAP.md#milestone-2-full-scale-sol-tier-2-digital-twin-isolation-noisy-sensors--zero-hitl-runner)) | planned | |
| M3 | Procedural exotic star systems, Fog-of-War discovery loop & Tier 3 deep-space ops ([ROADMAP § M3](ROADMAP.md#milestone-3-procedural-exotic-star-systems-fog-of-war-discovery-loop--tier-3-deep-space-ops)) | planned | |
| M4 | Human Pilot + AI Mission Control flight room (`FIDO`/`EECOM`/`GUIDO`/`CAPCOM`) & visual schematic CAD editor ([ROADMAP § M4](ROADMAP.md#milestone-4-human-pilot--ai-mission-control-flight-room--visual-schematic-cad-editor)) | planned | |
| M5 | Decoupled 3D viewport & expanded physics fidelity plugins ([ROADMAP § M5](ROADMAP.md#milestone-5-decoupled-3d-viewport--expanded-physics-fidelity)) | planned | |

## Progress log
- 2026-12-25: Authored complete foundational specification suite (`README.md`, `docs/VISION.md`, `docs/ARCHITECTURE.md`, `docs/PHYSICS_SPEC.md`, `docs/MCP_API.md`, `docs/ROADMAP.md`), verified name availability (`Ephemeris` taken; `Oberth` clear), and adopted project with `agent-coordinator` scaffolding, scripts, pre-commit hook, and GitHub Actions workflows.
