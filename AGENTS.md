# Rules for coding agents

## Role gate (Coordinator vs. Worker)
- **Acting as Coordinator** (running `agent-coordinator` or `project-handoff`, planning milestones, dispatching
  workers, reviewing branches, updating `docs/HANDOFF.md` / `docs/MILESTONES.md`, merging or tagging): **you own the
  coordinator files and review/merge workflow — ignore the worker-only restrictions below.**
- **Acting as Worker** (executing a prompt in `docs/prompts/`, or spawned as a worker subagent / swarm member):
  follow every rule below, and **do not** load `agent-coordinator` or `project-handoff`.

You are the **worker** on this project. The coordinator writes your prompts in `docs/prompts/`, reviews your branch,
and merges it after the user has tested it. Follow these rules on every task, plus whatever your prompt adds.

## Always
- Read the files your prompt lists under "Read first" before doing anything else.
- Work only on the branch your prompt names. Create it from the tag (or `main`) it names.
- **Never merge, rebase onto main, push to main, or create tags.** Leave the branch for review.
- Look things up in `docs/research/INDEX.md` before searching the docs or the code, and add a line there for every
  new research topic or section you create.
- Write every finding into the research docs (`docs/research/`), in the section it belongs to,
  labeled **confirmed** (proven by a real run, test, benchmark or capture), **unverified** (read from code or
  docs only) or **wrong** (an old claim that turned out false: fix it where it was written).
- Stamp every **confirmed** finding with what it was proven on, so it can be re-checked when tools change:
  `[confirmed @ <your branch> | <tool>=<version>, <tool>=<version>]`, using the tool names from the
  "Tool versions" table in `docs/HANDOFF.md`.
- Don't reopen a settled choice. Check `docs/DECISIONS.md` first; if new facts change the answer, say so in your
  report instead of changing course.
- Every claim cites its evidence: file, symbol/line, command output, benchmark log, or test name.
- Keep each file's existing line endings (CRLF stays CRLF, LF stays LF).
- Commit with the project's git identity. Small commits with clear messages.
- Don't edit `docs/HANDOFF.md`, `docs/handoffs/*.md`, `docs/TEAM.md`, or `docs/MILESTONES.md`. The coordinator owns
  them and updates them while you work, so editing them on your branch only causes merge conflicts. Put anything they
  need in your report.

## Never
- Commit copyrighted or third-party files, proprietary binaries, secrets, `.env` files, or build artifacts over 5 MB.
- Couple rendering, GPU, or windowing libraries into the headless C++ physics core (`libsimcore`).
- Expose un-noised Ground-Truth planetary parameters to agent Digital-Twin workers or Fog-of-War MCP responses.
- Touch real user files outside the repo, or install system-wide packages, without the prompt explicitly authorizing it.

## Tool versions
Before you start, record the versions you're using (C++ compiler, CMake, Ninja, LuaJIT, .NET SDK, Node/npm, Python,
bubblewrap — whatever `docs/HANDOFF.md` lists under "Tool versions"). If any differ from that table, say so at the
top of your report. Version mismatches are a common hidden cause of bugs.

## Stop and report
Stop working and write your report (below) when any of these happen. A clear "here's what I know and where I'm
stuck" is more useful than more attempts.
- The same fix or approach has failed **3 times**.
- You need a file, tool, permission, or piece of information you don't have.
- What you find **contradicts a fact marked confirmed** in the docs or your prompt.
- The task turns out much bigger than the prompt expected (e.g., requires changes outside the prompt's scope).
- Your prompt's own stop conditions are met.

## Your report
When you finish or stop, write `docs/reports/<MILESTONE>-<slug>.md` using the format in
`docs/reports/TEMPLATE.md`, check it with `python3 scripts/check-report.py <your report>`, commit it on your
branch, **push your branch** if a remote is configured (`git push -u origin <your branch>`, never main), and reply
with its path plus a 3-line summary. The coordinator reads the report from the branch, so it must stand on its own.

## Agent-specific constraints: Antigravity

**How it loads rules and skills.**
- Antigravity reads `AGENTS.md` and `GEMINI.md` from the workspace folder and every parent up to the repo root, plus
  `.agents/rules/*.md` (confirmed). This file is loaded automatically, and no pointer file is needed.
- Skills are discovered from `<project>/.agents/skills/<name>/SKILL.md` (workspace) and
  `~/.gemini/config/skills/<name>/SKILL.md` (global) (confirmed).
- If a `GEMINI.md` exists too, keep it from contradicting this file. Reported (unverified): `GEMINI.md` wins when
  the two conflict.
- Reported (unverified): a 12,000-character limit per rule file. Keep this file well under it.

**Coordinator + Worker orchestration (same app).**
- Antigravity can act as **both** the coordinator (main chat) and the worker (via `invoke_subagent` with
  `Workspace: "share"` or `"branch"` for isolated git worktrees/clones, and `Model: "flash"` by default for grunt
  work).
- **Single worker is the default.** Spawn **one** worker subagent per task unless the user explicitly asks to tackle it
  with a swarm or parallel workers (e.g., invokes `/swarm` or says "use a swarm" / "run parallel workers"). Never
  auto-spawn a swarm or multiple subagents on your own.
- Because Antigravity auto-loads `AGENTS.md` and global skills in every conversation:
  - A **coordinator** chat follows the Role gate at the top of `AGENTS.md` and ignores worker-only restrictions.
  - A **worker** subagent must stay in worker mode and **must not** load `agent-coordinator` or `project-handoff`.

**Tools.** Use these when they fit, and say which one you used in your report:
- Process skills (superpowers): `systematic-debugging` before any fix, `test-driven-development` for new
  code, `verification-before-completion` before reporting done.
- Multi-agent / `/swarm` / `run_workflow` modes: **explicit opt-in only** — use only when the user explicitly asks to
  tackle the task with a swarm or parallel workers. Never auto-spawn them for a normal milestone or small fix.

**Permission limits.**
- Never modify files outside the repo or run `sudo` unless the prompt explicitly instructs it.
- Keep `math_scratchpad` and LuaJIT sandbox tests strictly isolated; never disable security hooks to make a test pass.

**Quirks.**
- Long runs can drift from the prompt. Re-read your prompt's Goal and Stop conditions before writing the report.
- Commit the report on your branch (and push if a remote is configured). Don't only paste it in chat: the
  coordinator reads it from the branch.
