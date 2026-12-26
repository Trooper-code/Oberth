# `<PROJECT_NAME>` handoff

## Setup
| What | Where |
|------|-------|
| Repo | `/home/trooper/.gemini/antigravity/scratch/spaceflight-benchmark` |
| Coding agent | Antigravity (rules: `AGENTS.md`) |
| Test data (never committed) | none yet (procedural/synthetic fixtures only; MIT open source) |
| Reviewer sternness | `direct` |

## Tool versions
| Tool | Version |
|------|---------|
| git | `2.98.0` |
| python3 | `3.15.3` |
| ninja | `1.13.2` |
| luajit | installed (system `/usr/bin/luajit`; verify exact version before M1) |
| bubblewrap (`bwrap`) | `0.13.1` |
| g++ / clang++ | not yet installed on host (needed for M1) |
| cmake | not yet installed on host (needed for M1) |
| dotnet | not yet installed on host (needed for M1) |
| node / npm | not yet installed on host (needed for M1) |

## How it works now
Foundational specification suite v1.0 is complete (`README.md`, `docs/VISION.md`, `docs/ARCHITECTURE.md`, `docs/PHYSICS_SPEC.md`, `docs/MCP_API.md`, `docs/ROADMAP.md`) and adopted under `agent-coordinator`. Zero source code or build files exist yet (strict docs-only phase complete). All physics equations, schemas, and architecture choices are currently **unverified** design specs indexed in `docs/research/INDEX.md`; key choices live in `docs/DECISIONS.md`.

## Where it stops
Awaiting user confirmation before starting Milestone 1 implementation:
1. Confirm final project name (`Oberth` is clear; `Ephemeris` is taken on Steam and GitHub).
2. Confirm M1 tooling choices: `.NET 9` vs `.NET 8 LTS`, LuaJIT `FetchContent` vs system lib, `bwrap` sandbox, Tauri timing, and permission to install missing Linux build toolchains (`g++`/`cmake`/`dotnet`/`node`).

## In progress
- No worker dispatched yet (waiting on user decisions above before writing `docs/prompts/<M1-slug>.md`).

## Rules
- Keep `libsimcore.so` 100% free of rendering/GPU dependencies and strictly deterministic (`-fno-fast-math`, `f64`).
- Never expose un-noised Ground-Truth parameters to Digital-Twin workers or Fog-of-War MCP responses.
- Every milestone gets its own feature branch and PR; the user tests and merges to `main`.
- Run `python3 scripts/check-safe-to-publish.py` and `python3 scripts/check-handoff.py` before commits.

## First thing to do
1. Read `docs/MILESTONES.md` and `docs/DECISIONS.md` (`D4`).
2. Once the user confirms the project name (`Oberth`) and M1 toolchain choices, update `<PROJECT_NAME>` across all docs, finalize `D4`/`D1` in `docs/DECISIONS.md`, and install missing Linux toolchains if approved.
3. Write `docs/prompts/<M1-slug>.md`, validate it with `python3 scripts/check-prompt.py`, commit, and dispatch a single M1 worker subagent.

## Lessons
- Always check Steam and GitHub before finalizing a project name (`Ephemeris` collided with an upcoming Steam space game and an existing Rust/Bevy N-body sim `Canleskis/ephemeris-explorer`).

[Paste the coding agent's latest summary here]
