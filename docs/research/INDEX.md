# Research index

One line per topic pointing to the specification or research doc section where it lives. All baseline specs start as **unverified** until proven by tests, benchmarks, or captures during implementation.

| Topic | Where | Status |
|-------|-------|--------|
| Problem statement & dual-mode vision | [VISION.md § Core Thesis](../VISION.md#2-core-thesis) | unverified |
| Candidate working names | [VISION.md § Candidate Working Names](../VISION.md#5-candidate-working-names) | unverified |
| Tech stack & system topology | [ARCHITECTURE.md § System Topology](../ARCHITECTURE.md#2-system-topology) | unverified |
| C11 ABI (`simcore_c_api.h`) boundary | [ARCHITECTURE.md § Clean C ABI Boundary](../ARCHITECTURE.md#3-clean-c-abi-boundary-simcore_c_apih) | unverified |
| LuaJIT 2.1 onboard flight computer sandbox | [ARCHITECTURE.md § Onboard Flight Computer Sandbox](../ARCHITECTURE.md#4-onboard-flight-computer-sandbox-luajit-21) | unverified |
| Comms delay queue & anti-cheat isolation | [ARCHITECTURE.md § Key Data-Flow Specifications](../ARCHITECTURE.md#5-key-data-flow-specifications) | unverified |
| Declarative Craft Schematic DSL (`LV-01 Kestrel`) | [ARCHITECTURE.md § Declarative Craft Schematic DSL](../ARCHITECTURE.md#6-declarative-craft-schematic-dsl) | unverified |
| Coordinate systems & floating-origin split coords | [PHYSICS_SPEC.md § Coordinate Systems](../PHYSICS_SPEC.md#2-coordinate-systems--precision-management) | unverified |
| N-body Yoshida + J2 + RK4 integrators | [PHYSICS_SPEC.md § Gravity & Orbital Mechanics](../PHYSICS_SPEC.md#3-gravity--orbital-mechanics) | unverified |
| Parametric propulsion & flow separation | [PHYSICS_SPEC.md § Parametric Propulsion](../PHYSICS_SPEC.md#4-parametric-propulsion--structural-mass-model) | unverified |
| Atmospheres, aerodynamics & reentry ablation | [PHYSICS_SPEC.md § Atmospheric, Aerodynamic & Thermal Models](../PHYSICS_SPEC.md#5-atmospheric-aerodynamic--thermal-models) | unverified |
| Sensor noise, occultation & plasma blackout | [PHYSICS_SPEC.md § Sensor Noise & Failures](../PHYSICS_SPEC.md#6-sensor-noise-comms-blackout--failure-models) | unverified |
| Procedural star system generator & stability gates | [PHYSICS_SPEC.md § Procedural Star System Generator](../PHYSICS_SPEC.md#7-procedural-star-system-generator--stability-rules) | unverified |
| Tier 0–3 data-gated MCP tool schemas | [MCP_API.md § Data-Gated Tool Progression](../MCP_API.md#1-data-gated-tool-progression-matrix) | unverified |
| Mission Control roles (`FIDO`/`EECOM`/`GUIDO`/`CAPCOM`) | [MCP_API.md § Mission Control Roles](../MCP_API.md#7-mission-control-roles-human-mode) | unverified |
| Benchmark scoring rubric | [MCP_API.md § Benchmark Scoring Rubric](../MCP_API.md#8-benchmark-scoring-rubric) | unverified |
| Milestone roadmap & DoD gates | [ROADMAP.md § Milestone 1](../ROADMAP.md#milestone-1-headless-physics-core-luajit-gnc-tier-01-mcp--2d-telemetry-dashboard) | unverified |
| M1a physics core, LuaJIT sandbox, ascent & throughput verification | [physics-core-verification.md § Build & Zero-GPU Isolation](physics-core-verification.md#build--zero-gpu-isolation) | confirmed |
