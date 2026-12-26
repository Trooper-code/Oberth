# Oberth handoff

## Setup
| What | Where |
|------|-------|
| Repo | `/home/trooper/.gemini/antigravity/scratch/Oberth` (`origin`: `https://github.com/Trooper-code/Oberth.git`) |
| Coding agent | Antigravity (rules: `AGENTS.md`) |
| Test data (never committed) | none yet (procedural/synthetic fixtures only; MIT open source) |
| Reviewer sternness | `direct` |

## Tool versions
| Tool | Version |
|------|---------|
| git | `2.98.0` |
| gh | `2.104.0` |
| g++ (GCC) | `16.2.1` |
| cmake | `4.3.0` |
| ninja | `1.13.2` |
| make | `4.4.1` |
| luajit (system) | `2.1.1767980792` |
| dotnet (LTS) | `10.0.116` |
| node / npm | `v22.23.4` / `10.9.9` |
| python3 / numpy / scipy | `3.15.3` / `2.5.5` / `1.18.0` |
| bubblewrap (`bwrap`) | `0.13.1` |

## How it works now
Project **Oberth** is locked in, rebased cleanly onto `origin/main` (MIT `LICENSE`), and adopted under `agent-coordinator`. Foundational specification suite v1.0 (`README.md`, `docs/VISION.md`, `docs/ARCHITECTURE.md`, `docs/PHYSICS_SPEC.md`, `docs/MCP_API.md`, `docs/ROADMAP.md`) is complete and indexed in `docs/research/INDEX.md` (all design specs currently **unverified** until code tests run). Key choices (`D1`–`D5`) are recorded in `docs/DECISIONS.md`. Full Linux M1 toolchains are installed.

## Where it stops
Ready for terminal GitHub sign-in (`gh auth login --web -h github.com -p https`), initial `git push -u origin main`, and dispatching the first Milestone 1a worker (`docs/prompts/M1a-physics-core-and-luajit.md`).

## In progress
- Ready to dispatch: `docs/prompts/M1a-physics-core-and-luajit.md` on branch `m1a-physics-core-and-luajit` (from `main`).
  Report (when done): `docs/reports/M1a-physics-core-and-luajit.md` on that branch.

## Rules
- Keep `libsimcore.so` 100% free of rendering/GPU dependencies and strictly deterministic (`-fno-fast-math`, `f64`).
- Never expose un-noised Ground-Truth parameters to Digital-Twin workers or Fog-of-War MCP responses.
- Every milestone gets its own feature branch and PR; the user tests and merges to `main`.
- Run `python3 scripts/check-safe-to-publish.py`, `python3 scripts/check-research.py`, and `python3 scripts/check-handoff.py` before commits.

## First thing to do
1. Confirm `gh auth status` is authenticated and `main` is pushed to `https://github.com/Trooper-code/Oberth`.
2. Dispatch a single Antigravity worker subagent on `docs/prompts/M1a-physics-core-and-luajit.md` (`m1a-physics-core-and-luajit`).
3. Review `docs/reports/M1a-physics-core-and-luajit.md` against `check-report.py`, re-run `ctest`/`ldd`/throughput tests, and give Josh test steps.

## Lessons
- Always check Steam and GitHub before finalizing a project name (`Ephemeris` collided with an upcoming Steam space game and `Canleskis/ephemeris-explorer`).
- Convert `scripts/hooks/pre-commit` from CRLF to LF on Linux or `/bin/sh` fails to execute the hook.

[Paste the coding agent's latest summary here]
