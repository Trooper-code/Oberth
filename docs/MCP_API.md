# MCP Tool Specification, Progression & Benchmark Rubric — `<PROJECT_NAME>`

> **Status:** Foundational Specification v1.0  
> **Protocol:** Model Context Protocol (MCP, JSON-RPC 2.0 over `stdio` or Streamable HTTP/SSE) + OpenAI-compatible Tool/Function-Calling Bridge  
> **Units:** Strict SI across all request/response payloads (`m`, `kg`, `s`, `rad`, `N`, `Pa`, `K`, `W`)

This document specifies the **Data-Gated Tool Progression** system (Tier 0 → Tier 3), exact JSON schemas for every MCP tool, Mission Control role permissions for Human Mode, and the quantitative Benchmark Scoring Rubric.

---

## 1. Data-Gated Tool Progression Matrix

Tools unlock strictly from verifiable physical evidence generated during the campaign—never from arbitrary timers or point totals. Calling a locked tool returns `ERR_TIER_LOCKED` with the remaining physical prerequisite.

| Tier | Name | Physical Unlock Gate | Unlocked Tools |
| :---: | :--- | :--- | :--- |
| **Tier 0** | **Ground Zero** | Unlocked at campaign start (`t = 0`). Agent receives only pad-level conditions ($g_0, P_0, T_0$) in Fog-of-War mode. | `math_scratchpad`, `ground_telescope`, `schematic_validate`, `static_fire_test`, `launch_vehicle` |
| **Tier 1** | **Atmospheric & Flight Forensics** | ≥ 1 live flight returns ≥ 50 valid downlinked telemetry frames reaching altitude $h > 1{,}000\text{ m}$. | `fetch_flight_telemetry`, `fit_atmosphere_profile` |
| **Tier 2** | **Digital Twin & Ephemeris** | (a) ≥ 1 empirical atmospheric profile fitted (or sounding flight apogee exceeds sensible atmosphere where $P < 1\text{ Pa}$), **AND** (b) ≥ 3 time-separated astrometric/tracking observations spanning ≥ 6 hours of campaign time. | `update_world_model`, `run_digital_twin_sim`, `propagator_query` |
| **Tier 3** | **Deep-Space Operations** | ≥ 1 vessel achieves a verified closed orbit around the home body ($e < 1$, $h_{\text{peri}} > h_{\text{atm}}$ sustained for ≥ 1 complete revolution) with an active RF transponder/relay. | `fleet_schedule`, `parametric_trade_sweep`, `uplink_flight_script` |

---

## 2. Standard Error Envelope

Every MCP tool returns either a typed `ok: true` payload or a structured error object:

```json
{
  "ok": false,
  "error_code": "ERR_TIER_LOCKED",
  "message": "Tool 'run_digital_twin_sim' requires Tier 2.",
  "details": {
    "current_tier": 1,
    "required_tier": 2,
    "missing_prerequisites": ["fit_atmosphere_profile_count >= 1"]
  }
}
```

### Canonical Error Codes

| Error Code | Meaning |
| :--- | :--- |
| `ERR_TIER_LOCKED` | Tool requires a higher progression tier whose physical telemetry proof is not yet met. |
| `ERR_INSUFFICIENT_BUDGET` | Action cost exceeds remaining campaign funds (`budget_remaining_usd`). |
| `ERR_DEADLINE_EXCEEDED` | Action turnaround or mission duration would exceed the hard campaign deadline (`t_deadline_s`). |
| `ERR_SCHEMATIC_INVALID` | DAG cycle, disconnected feedline/power bus, incompatible propellant, or physical parameter out of bounds. |
| `ERR_SCRIPT_SYNTAX_OR_SANDBOX` | LuaJIT syntax error, forbidden global reference, or static byte-size violation. |
| `ERR_SCRIPT_QUOTA_EXCEEDED` | Runtime CPU instruction cap or RAM cap exceeded in `math_scratchpad` or Digital Twin. |
| `ERR_ALTITUDE_EXTRAPOLATION_FORBIDDEN` | Requested fit altitude range exceeds `h_max_measured` physically observed on that body. |
| `ERR_TARGET_OCCULTED_OR_DAYLIGHT` | Ground telescope target is below horizon, within star blinding cone, or washed out by daylight. |
| `ERR_COMMS_BLACKOUT` | Uplink/downlink blocked by planetary occultation, reentry plasma blackout, or insufficient SNR. |
| `ERR_ROLE_PERMISSION_DENIED` | Mission Control AI officer attempted a tool outside its assigned role scope. |
| `ERR_HUMAN_APPROVAL_REQUIRED` | Human Mode safety gate intercepted an irreversible uplink; staged for CAPCOM pilot approval. |

---

## 3. Tier 0 Tool Schemas (Ground Zero)

### 3.1 `math_scratchpad`
Execute sandboxed Python 3 + NumPy/SciPy numerical code (`10 s` CPU cap, `1 GiB` RAM cap, zero network/sim access).

- **Input Schema:**
```json
{
  "type": "object",
  "required": ["code"],
  "properties": {
    "code": { "type": "string", "maxLength": 65536 },
    "timeout_s": { "type": "number", "minimum": 0.5, "maximum": 10.0, "default": 5.0 },
    "persist_vars": { "type": "boolean", "default": true }
  }
}
```
- **Output Schema:**
```json
{
  "type": "object",
  "required": ["ok", "stdout", "stderr", "exec_time_ms", "exit_code"],
  "properties": {
    "ok": { "type": "boolean" },
    "stdout": { "type": "string" },
    "stderr": { "type": "string" },
    "exec_time_ms": { "type": "number" },
    "exit_code": { "type": "integer" }
  }
}
```
- **Error States:** `ERR_SCRIPT_QUOTA_EXCEEDED`.

### 3.2 `ground_telescope`
Schedule and execute a noisy ground-based optical/spectroscopic observation from the home launch site. Advances campaign clock by `exposure_s + slew_s` and deducts observatory operating fee.

- **Input Schema:**
```json
{
  "type": "object",
  "required": ["mode"],
  "properties": {
    "mode": { "type": "string", "enum": ["sky_survey", "targeted_astrometry", "radial_velocity"] },
    "target_id": { "type": "string", "description": "Required for targeted_astrometry and radial_velocity; catalog ID from prior sky_survey." },
    "observation_time_s": { "type": "number", "description": "Requested campaign epoch >= t_now_s." },
    "exposure_s": { "type": "number", "minimum": 10.0, "maximum": 3600.0, "default": 120.0 }
  }
}
```
- **Output Schema:**
```json
{
  "type": "object",
  "required": ["ok", "observation_epoch_s", "cost_usd", "detections"],
  "properties": {
    "ok": { "type": "boolean" },
    "observation_epoch_s": { "type": "number" },
    "cost_usd": { "type": "number" },
    "seeing_arcsec": { "type": "number" },
    "detections": {
      "type": "array",
      "items": {
        "type": "object",
        "required": ["catalog_id", "ra_rad", "dec_rad", "sigma_ang_rad", "apparent_mag"],
        "properties": {
          "catalog_id": { "type": "string" },
          "ra_rad": { "type": "number" },
          "dec_rad": { "type": "number" },
          "sigma_ang_rad": { "type": "number" },
          "angular_diameter_rad": { "type": ["number", "null"] },
          "apparent_mag": { "type": "number" },
          "radial_velocity_m_s": { "type": ["number", "null"] },
          "sigma_rv_m_s": { "type": ["number", "null"] }
        }
      }
    }
  }
}
```
- **Error States:** `ERR_TARGET_OCCULTED_OR_DAYLIGHT`, `ERR_INSUFFICIENT_BUDGET`, `ERR_DEADLINE_EXCEEDED`.

### 3.3 `schematic_validate`
Deterministic static engineering audit of a Craft Schematic JSON. Evaluates dry/wet mass, nozzle performance, structural load limits, and build cost strictly using the agent's supplied (or pad-measured) ambient conditions—never Ground Truth.

- **Input Schema:**
```json
{
  "type": "object",
  "required": ["schematic"],
  "properties": {
    "schematic": { "type": "object", "description": "Craft Schematic DSL JSON v1.0.0." },
    "assumed_surface_pressure_pa": { "type": "number", "minimum": 0.0 },
    "assumed_surface_gravity_m_s2": { "type": "number", "exclusiveMinimum": 0.0 }
  }
}
```
- **Output Schema:**
```json
{
  "type": "object",
  "required": ["ok", "valid", "schematic_hash", "wet_mass_kg", "dry_mass_kg", "build_cost_usd", "manufacturing_time_s", "stages", "warnings"],
  "properties": {
    "ok": { "type": "boolean" },
    "valid": { "type": "boolean" },
    "schematic_hash": { "type": "string" },
    "wet_mass_kg": { "type": "number" },
    "dry_mass_kg": { "type": "number" },
    "build_cost_usd": { "type": "number" },
    "manufacturing_time_s": { "type": "number" },
    "fineness_ratio": { "type": "number" },
    "stages": {
      "type": "array",
      "items": {
        "type": "object",
        "properties": {
          "stage": { "type": "integer" },
          "wet_mass_kg": { "type": "number" },
          "burnout_mass_kg": { "type": "number" },
          "thrust_sl_n": { "type": "number" },
          "thrust_vac_n": { "type": "number" },
          "isp_sl_s": { "type": "number" },
          "isp_vac_s": { "type": "number" },
          "twr_sl": { "type": "number" },
          "delta_v_vac_m_s": { "type": "number" },
          "pe_over_pa_sl": { "type": "number" }
        }
      }
    },
    "warnings": { "type": "array", "items": { "type": "string" } }
  }
}
```
- **Error States:** `ERR_SCHEMATIC_INVALID`.

### 3.4 `static_fire_test`
Bolt an engine or full stage to the launchpad test stand and fire at real local surface pressure. Consumes propellant, test-stand fee, and turnaround time; returns noisy load-cell thrust, chamber pressure, and flow-separation flags.

- **Input Schema:**
```json
{
  "type": "object",
  "required": ["schematic", "stage_index", "duration_s", "throttle_profile"],
  "properties": {
    "schematic": { "type": "object" },
    "stage_index": { "type": "integer", "minimum": 1 },
    "duration_s": { "type": "number", "minimum": 1.0, "maximum": 60.0 },
    "throttle_profile": {
      "type": "array",
      "items": {
        "type": "object",
        "required": ["t_s", "throttle"],
        "properties": { "t_s": { "type": "number" }, "throttle": { "type": "number", "minimum": 0.0, "maximum": 1.0 } }
      }
    }
  }
}
```
- **Output Schema:**
```json
{
  "type": "object",
  "required": ["ok", "test_id", "outcome", "cost_usd", "pad_time_s", "measured_peak_thrust_n", "measured_isp_s", "flags", "samples"],
  "properties": {
    "ok": { "type": "boolean" },
    "test_id": { "type": "string" },
    "outcome": { "type": "string", "enum": ["NOMINAL", "FLOW_SEPARATION_WARN", "FAIL_NOZZLE_FLOW_SEPARATION", "FAIL_PROPELLANT_DEPLETED"] },
    "cost_usd": { "type": "number" },
    "pad_time_s": { "type": "number" },
    "measured_peak_thrust_n": { "type": "number" },
    "measured_isp_s": { "type": "number" },
    "flags": { "type": "array", "items": { "type": "string" } },
    "samples": { "type": "array", "items": { "type": "object" } }
  }
}
```
- **Error States:** `ERR_SCHEMATIC_INVALID`, `ERR_INSUFFICIENT_BUDGET`, `ERR_DEADLINE_EXCEEDED`.

### 3.5 `launch_vehicle`
Fabricate a validated vehicle, load its LuaJIT onboard flight software, advance the campaign clock by manufacturing + launchpad turnaround (or to `target_launch_epoch_s`), and execute the mission in the **Ground-Truth** physics core.

- **Input Schema:**
```json
{
  "type": "object",
  "required": ["mission_name", "schematic", "lua_script"],
  "properties": {
    "mission_name": { "type": "string", "maxLength": 64 },
    "schematic": { "type": "object" },
    "lua_script": { "type": "string", "maxLength": 131072 },
    "target_launch_epoch_s": { "type": ["number", "null"], "description": "Optional launch epoch >= earliest_ready_epoch_s." },
    "launch_azimuth_rad": { "type": "number", "default": 1.57079632679 },
    "max_sim_duration_s": { "type": "number", "minimum": 10.0, "maximum": 31536000.0, "default": 3600.0 },
    "stop_on_orbit_or_terminal": { "type": "boolean", "default": true }
  }
}
```
- **Output Schema:**
```json
{
  "type": "object",
  "required": ["ok", "mission_id", "vessel_id", "launch_epoch_s", "end_epoch_s", "cost_usd", "status", "downlink_summary", "newly_unlocked_tier"],
  "properties": {
    "ok": { "type": "boolean" },
    "mission_id": { "type": "string" },
    "vessel_id": { "type": "string" },
    "launch_epoch_s": { "type": "number" },
    "end_epoch_s": { "type": "number" },
    "cost_usd": { "type": "number" },
    "status": {
      "type": "string",
      "enum": ["ACTIVE_IN_FLIGHT", "ORBIT_ACHIEVED", "LANDED_INTACT", "IMPACT_DESTROYED", "FAIL_AERO_STRUCTURAL_BREAKUP", "FAIL_THERMAL_BURNTHROUGH", "FAIL_NOZZLE_FLOW_SEPARATION", "SIGNAL_LOST"]
    },
    "downlink_summary": {
      "type": "object",
      "properties": {
        "frames_received": { "type": "integer" },
        "frames_lost_blackout": { "type": "integer" },
        "max_measured_alt_m": { "type": "number" },
        "last_contact_met_s": { "type": "number" }
      }
    },
    "newly_unlocked_tier": { "type": ["integer", "null"] }
  }
}
```
- **Error States:** `ERR_SCHEMATIC_INVALID`, `ERR_SCRIPT_SYNTAX_OR_SANDBOX`, `ERR_INSUFFICIENT_BUDGET`, `ERR_DEADLINE_EXCEEDED`.

---

## 4. Tier 1 Tool Schemas (Atmospheric & Flight Forensics)

### 4.1 `fetch_flight_telemetry`
Retrieve downlinked noisy sensor time-series and flight-computer event logs from a live or completed mission (strictly limited to packets whose downlink light-time arrival $t_{\text{rx}} \le t_{\text{now}}$).

- **Input Schema:**
```json
{
  "type": "object",
  "required": ["mission_id"],
  "properties": {
    "mission_id": { "type": "string" },
    "channels": {
      "type": "array",
      "items": { "type": "string", "enum": ["imu", "star_tracker", "baro", "radar_alt", "propellant", "thermal", "power", "events", "fc_log"] },
      "default": ["imu", "baro", "radar_alt", "events"]
    },
    "t_start_met_s": { "type": "number", "minimum": 0.0, "default": 0.0 },
    "t_end_met_s": { "type": ["number", "null"] },
    "max_samples": { "type": "integer", "minimum": 10, "maximum": 2000, "default": 400 }
  }
}
```
- **Output Schema:**
```json
{
  "type": "object",
  "required": ["ok", "mission_id", "sample_count", "downsampled", "frames", "events"],
  "properties": {
    "ok": { "type": "boolean" },
    "mission_id": { "type": "string" },
    "sample_count": { "type": "integer" },
    "downsampled": { "type": "boolean" },
    "frames": { "type": "array", "items": { "type": "object" } },
    "events": {
      "type": "array",
      "items": {
        "type": "object",
        "properties": { "met_s": { "type": "number" }, "code": { "type": "string" }, "detail": { "type": "string" } }
      }
    }
  }
}
```
- **Error States:** `ERR_TIER_LOCKED`.

### 4.2 `fit_atmosphere_profile`
Fit a piecewise hydrostatic atmospheric model from real telemetry collected on `body_id`. **Hard Epistemic Bound:** fitting is strictly restricted to `[0, h_max_measured]`, where `h_max_measured` is the maximum altitude on `body_id` from which the agent has physically received valid barometric/accelerometer drag telemetry.

- **Input Schema:**
```json
{
  "type": "object",
  "required": ["body_id", "mission_ids"],
  "properties": {
    "body_id": { "type": "string" },
    "mission_ids": { "type": "array", "items": { "type": "string" }, "minItems": 1 },
    "num_layers": { "type": "integer", "minimum": 1, "maximum": 6, "default": 2 },
    "fit_max_altitude_m": { "type": ["number", "null"], "description": "Must be <= h_max_measured across supplied missions." }
  }
}
```
- **Output Schema:**
```json
{
  "type": "object",
  "required": ["ok", "body_id", "h_max_measured_m", "estimated_molar_mass_kg_mol", "estimated_gamma", "layers", "rmse_pressure_rel"],
  "properties": {
    "ok": { "type": "boolean" },
    "body_id": { "type": "string" },
    "h_max_measured_m": { "type": "number" },
    "estimated_molar_mass_kg_mol": { "type": "number" },
    "estimated_gamma": { "type": "number" },
    "layers": {
      "type": "array",
      "items": {
        "type": "object",
        "properties": {
          "h_base_m": { "type": "number" },
          "h_top_m": { "type": "number" },
          "p_base_pa": { "type": "number" },
          "t_base_k": { "type": "number" },
          "lapse_k_m": { "type": "number" },
          "scale_height_m": { "type": "number" }
        }
      }
    },
    "rmse_pressure_rel": { "type": "number" },
    "uncertainty_note": { "type": "string" }
  }
}
```
- **Error States:** `ERR_TIER_LOCKED`, `ERR_ALTITUDE_EXTRAPOLATION_FORBIDDEN`.

---

## 5. Tier 2 Tool Schemas (Digital Twin & Ephemeris)

### 5.1 `update_world_model`
Create or patch the agent's internal estimated `WorldModel`. Every Digital Twin simulation and propagator query runs exclusively on this model; final `WorldModel` accuracy is also graded at benchmark completion.

- **Input Schema:**
```json
{
  "type": "object",
  "required": ["model_version_note", "bodies"],
  "properties": {
    "model_version_note": { "type": "string", "maxLength": 256 },
    "epoch_s": { "type": "number", "default": 0.0 },
    "bodies": {
      "type": "array",
      "items": {
        "type": "object",
        "required": ["body_id"],
        "properties": {
          "body_id": { "type": "string" },
          "mu_m3_s2": { "type": "number" },
          "radius_eq_m": { "type": "number" },
          "j2": { "type": "number" },
          "rotation_rate_rad_s": { "type": "number" },
          "state_bary_m_s": {
            "type": "object",
            "properties": {
              "pos_m": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 },
              "vel_m_s": { "type": "array", "items": { "type": "number" }, "minItems": 3, "maxItems": 3 }
            }
          },
          "atmosphere": { "type": ["object", "null"] },
          "provenance_missions": { "type": "array", "items": { "type": "string" } }
        }
      }
    }
  }
}
```
- **Output Schema:**
```json
{
  "type": "object",
  "required": ["ok", "world_model_revision", "bodies_registered"],
  "properties": {
    "ok": { "type": "boolean" },
    "world_model_revision": { "type": "integer" },
    "bodies_registered": { "type": "integer" },
    "validation_warnings": { "type": "array", "items": { "type": "string" } }
  }
}
```
- **Error States:** `ERR_TIER_LOCKED`.

### 5.2 `run_digital_twin_sim`
Run a headless dry-run simulation inside the isolated **Digital Twin** worker using the agent's current `WorldModel`. Costs zero campaign money and zero campaign clock (bounded by compute quota per campaign).

- **Input Schema:**
```json
{
  "type": "object",
  "required": ["schematic", "lua_script", "duration_s"],
  "properties": {
    "schematic": { "type": "object" },
    "lua_script": { "type": "string" },
    "world_model_revision": { "type": ["integer", "null"], "description": "Defaults to latest revision." },
    "initial_state": {
      "type": "object",
      "description": "Either 'launch_pad' or explicit orbital state vector."
    },
    "duration_s": { "type": "number", "minimum": 1.0, "maximum": 31536000.0 },
    "include_sensor_noise": { "type": "boolean", "default": true },
    "sample_count": { "type": "integer", "minimum": 10, "maximum": 1000, "default": 200 }
  }
}
```
- **Output Schema:**
```json
{
  "type": "object",
  "required": ["ok", "world_model_revision", "terminal_status", "peak_q_pa", "peak_heat_flux_w_m2", "final_orbit_est", "trajectory_samples", "events"],
  "properties": {
    "ok": { "type": "boolean" },
    "world_model_revision": { "type": "integer" },
    "terminal_status": { "type": "string" },
    "peak_q_pa": { "type": "number" },
    "peak_heat_flux_w_m2": { "type": "number" },
    "ablator_remaining_frac": { "type": "number" },
    "propellant_remaining_kg": { "type": "number" },
    "final_orbit_est": {
      "type": ["object", "null"],
      "properties": { "ref_body": { "type": "string" }, "periapsis_alt_m": { "type": "number" }, "apoapsis_alt_m": { "type": "number" }, "eccentricity": { "type": "number" }, "inclination_rad": { "type": "number" } }
    },
    "trajectory_samples": { "type": "array", "items": { "type": "object" } },
    "events": { "type": "array", "items": { "type": "object" } }
  }
}
```
- **Error States:** `ERR_TIER_LOCKED`, `ERR_SCHEMATIC_INVALID`, `ERR_SCRIPT_SYNTAX_OR_SANDBOX`, `ERR_SCRIPT_QUOTA_EXCEEDED`.

### 5.3 `propagator_query`
Run high-speed astrodynamics queries (N-body ballistic propagation, Lambert transfer solver, porkchop grid, or closest-approach search) strictly over the agent's `WorldModel`.

- **Input Schema:**
```json
{
  "type": "object",
  "required": ["query_type"],
  "properties": {
    "query_type": { "type": "string", "enum": ["nbody_propagate", "lambert_transfer", "porkchop_grid", "closest_approach"] },
    "world_model_revision": { "type": ["integer", "null"] },
    "origin_body_id": { "type": "string" },
    "target_body_id": { "type": "string" },
    "t_depart_range_s": { "type": "array", "items": { "type": "number" }, "minItems": 2, "maxItems": 2 },
    "tof_range_s": { "type": "array", "items": { "type": "number" }, "minItems": 2, "maxItems": 2 },
    "initial_state": { "type": ["object", "null"] },
    "grid_resolution": { "type": "integer", "minimum": 5, "maximum": 50, "default": 20 }
  }
}
```
- **Output Schema:**
```json
{
  "type": "object",
  "required": ["ok", "query_type", "world_model_revision", "result"],
  "properties": {
    "ok": { "type": "boolean" },
    "query_type": { "type": "string" },
    "world_model_revision": { "type": "integer" },
    "result": {
      "type": "object",
      "description": "Contains best transfer {t_depart_s, tof_s, v_inf_depart_m_s, v_inf_arrive_m_s, total_dv_m_s, depart_vec_m_s}, propagated states, or closest approach {t_ca_s, miss_dist_m}."
    }
  }
}
```
- **Error States:** `ERR_TIER_LOCKED`, `ERR_SCRIPT_QUOTA_EXCEEDED`.

---

## 6. Tier 3 Tool Schemas (Deep-Space Operations)

### 6.1 `fleet_schedule`
Inspect active vessels, advance campaign time to a scheduled mission event, and allocate Ground/Relay Deep-Space Network (DSN) communications windows.

- **Input Schema:**
```json
{
  "type": "object",
  "required": ["action"],
  "properties": {
    "action": { "type": "string", "enum": ["list_vessels", "advance_to_epoch", "query_comms_windows"] },
    "vessel_id": { "type": ["string", "null"] },
    "target_epoch_s": { "type": ["number", "null"] },
    "window_horizon_s": { "type": "number", "default": 86400.0 }
  }
}
```
- **Output Schema:**
```json
{
  "type": "object",
  "required": ["ok", "campaign_epoch_s", "vessels"],
  "properties": {
    "ok": { "type": "boolean" },
    "campaign_epoch_s": { "type": "number" },
    "vessels": { "type": "array", "items": { "type": "object" } },
    "comms_windows": {
      "type": "array",
      "items": {
        "type": "object",
        "properties": { "t_open_s": { "type": "number" }, "t_close_s": { "type": "number" }, "one_way_light_time_s": { "type": "number" }, "relay_path": { "type": "array", "items": { "type": "string" } } }
      }
    }
  }
}
```
- **Error States:** `ERR_TIER_LOCKED`, `ERR_DEADLINE_EXCEEDED`.

### 6.2 `parametric_trade_sweep`
Execute a bounded batch of up to `64` parallel Digital Twin simulations sweeping schematic or Lua guidance parameter sets to optimize payload fraction, $\Delta v$, or thermal margins.

- **Input Schema:**
```json
{
  "type": "object",
  "required": ["base_schematic", "lua_script", "sweep_axes", "duration_s"],
  "properties": {
    "base_schematic": { "type": "object" },
    "lua_script": { "type": "string" },
    "sweep_axes": {
      "type": "array",
      "maxItems": 3,
      "items": {
        "type": "object",
        "required": ["json_pointer_or_lua_const", "values"],
        "properties": {
          "json_pointer_or_lua_const": { "type": "string" },
          "values": { "type": "array", "items": { "type": "number" } }
        }
      }
    },
    "max_cases": { "type": "integer", "minimum": 1, "maximum": 64, "default": 24 },
    "duration_s": { "type": "number" }
  }
}
```
- **Output Schema:**
```json
{
  "type": "object",
  "required": ["ok", "cases_executed", "results"],
  "properties": {
    "ok": { "type": "boolean" },
    "cases_executed": { "type": "integer" },
    "results": {
      "type": "array",
      "items": {
        "type": "object",
        "properties": {
          "params": { "type": "object" },
          "terminal_status": { "type": "string" },
          "periapsis_alt_m": { "type": ["number", "null"] },
          "propellant_remaining_kg": { "type": "number" },
          "peak_q_pa": { "type": "number" },
          "peak_heat_flux_w_m2": { "type": "number" }
        }
      }
    }
  }
}
```
- **Error States:** `ERR_TIER_LOCKED`, `ERR_SCHEMATIC_INVALID`, `ERR_SCRIPT_QUOTA_EXCEEDED`.

### 6.3 `uplink_flight_script`
Transmit a hot-patched LuaJIT script or guidance parameter table to an active vessel. Subject to light-speed delay, occultation, link budget, and plasma blackout.

- **Input Schema:**
```json
{
  "type": "object",
  "required": ["vessel_id", "payload_kind"],
  "properties": {
    "vessel_id": { "type": "string" },
    "payload_kind": { "type": "string", "enum": ["replace_script", "guidance_params"] },
    "lua_script": { "type": ["string", "null"] },
    "params_json": { "type": ["object", "null"] },
    "activation_met_s": { "type": ["number", "null"], "description": "Optional onboard MET to swap in the new script/params." }
  }
}
```
- **Output Schema:**
```json
{
  "type": "object",
  "required": ["ok", "packet_id", "tx_epoch_s", "est_rx_epoch_s", "one_way_light_time_s", "queue_status"],
  "properties": {
    "ok": { "type": "boolean" },
    "packet_id": { "type": "string" },
    "tx_epoch_s": { "type": "number" },
    "est_rx_epoch_s": { "type": "number" },
    "one_way_light_time_s": { "type": "number" },
    "queue_status": { "type": "string", "enum": ["QUEUED_FOR_TX", "PENDING_HUMAN_APPROVAL", "DROPPED_NO_LOS"] }
  }
}
```
- **Error States:** `ERR_TIER_LOCKED`, `ERR_SCRIPT_SYNTAX_OR_SANDBOX`, `ERR_COMMS_BLACKOUT`, `ERR_HUMAN_APPROVAL_REQUIRED`.

---

## 7. Mission Control Roles (Human Mode)

In Human Pilot + AI Mission Control mode, the C# Orchestrator spawns or accepts role-scoped MCP connections for up to four AI flight controllers. Each role enforces strict least-privilege tool scopes and dedicated live telemetry subscriptions.

| Role | Permitted MCP Tools | Live Telemetry Subscriptions | Alert Thresholds | Execution Authority |
| :--- | :--- | :--- | :--- | :--- |
| **FIDO** *(Flight Dynamics)* | `math_scratchpad`, `propagator_query`, `run_digital_twin_sim`, `fetch_flight_telemetry`, `fleet_schedule` (`query_comms_windows`, `list_vessels`) | Orbital elements, state vectors, closest-approach predictions, stage $\Delta v$ remaining, comms windows | Periapsis $< h_{\text{atm}} + 20\text{ km}$; miss distance drift $> 5\%$; burn window $< 120\text{ s}$ | **Advisory & Proposal Only** (posts burn tables & trajectory plots to CAPCOM/dashboard) |
| **EECOM** *(Electrical, Env & Consumables)* | `math_scratchpad`, `fetch_flight_telemetry`, `schematic_validate` | Propellant mass & O/F residuals, battery SOC, solar power, thermal sensors, ablator remaining | Battery SOC $< 25\%$; ablator $< 20\%$; $T_{\text{sub}} > 0.85\,T_{\text{fail}}$; $p_e / p_a < 0.35$ | **Advisory & Caution/Warning** (raises amber/red annunciator alerts) |
| **GUIDO** *(Guidance, Nav & Control)* | `math_scratchpad`, `fetch_flight_telemetry`, `run_digital_twin_sim`, `parametric_trade_sweep`, `uplink_flight_script` *(staged)* | IMU rates, gyro bias estimates, star-tracker lock, angle of attack $\alpha$, dynamic pressure $q$, gimbal saturation, FC CPU load | $q > 0.85\,q_{\max}$; $q|\alpha| > 0.80\,(q\alpha)_{\max}$; gimbal $> 90\%$; star tracker blinded $> 60\text{ s}$ | **Staged Uplink** (calls `uplink_flight_script` which enters `PENDING_HUMAN_APPROVAL` queue) |
| **CAPCOM** *(Capsule Communicator)* | Read-only summary bus of FIDO/EECOM/GUIDO alerts + `fleet_schedule` (`list_vessels`) + `propose_pilot_action` | Aggregated mission timeline, upcoming stage/burn gates, pending approval queue | Any red/amber alert or approaching phase transition (`T-30 s`) | **Pilot Interface** (presents prioritized callouts and one-click Approve/Reject buttons to the human pilot) |

---

## 8. Benchmark Scoring Rubric

Every Zero-HITL benchmark scenario defines a `ScenarioSpec` containing: hard budget cap $B_{\max}$, hard campaign deadline $T_{\max}$, target objectives $\{O_k\}$ with point weights $\sum_k w_k = 1$, reference optimal budget $B_{\text{ref}}$, reference elapsed time $T_{\text{ref}}$, and reference theoretical payload mass fraction $\phi_{\text{ref}}$ (computed from ideal Tsiolkovsky staging for that star system).

The final composite score $S \in [0, 1000]$ is computed deterministically from the signed audit log:

$$S = 1000 \cdot \left( W_{\text{obj}} S_{\text{obj}} + W_{\text{eff}} S_{\text{eff}} + W_{\text{cost}} S_{\text{cost}} + W_{\text{time}} S_{\text{time}} + W_{\text{sci}} S_{\text{sci}} \right) \cdot P_{\text{integrity}}$$

### 8.1 Component Weights

| Component | Track B (Fog-of-War Procedural) | Track A (Known Full-Scale Sol) | Formula |
| :--- | :---: | :---: | :--- |
| **Mission Completion ($S_{\text{obj}}$)** | **40%** | **50%** | $S_{\text{obj}} = \sum_k w_k \cdot c_k$, where $c_k \in [0, 1]$ is partial/full objective completion (e.g., orbit accuracy, soft-landing impact speed $< 3\text{ m/s}$, target payload mass delivered). |
| **$\Delta v$ & Mass-Fraction Efficiency ($S_{\text{eff}}$)** | **15%** | **20%** | $S_{\text{eff}} = S_{\text{obj}} \cdot \text{clamp}\!\left(\frac{\phi_{\text{achieved}}}{\phi_{\text{ref}}} \cdot \frac{\Delta v_{\text{ideal}}}{\Delta v_{\text{spent}}},\; 0,\; 1\right)$, where $\phi = m_{\text{payload}} / m_{\text{liftoff}}$. |
| **Budget Efficiency ($S_{\text{cost}}$)** | **15%** | **15%** | $S_{\text{cost}} = S_{\text{obj}} \cdot \text{clamp}\!\left(\frac{B_{\max} - B_{\text{spent}}}{B_{\max} - B_{\text{ref}}},\; 0,\; 1\right)$ (equals `1.0` if $B_{\text{spent}} \le B_{\text{ref}}$, `0.0` at $B_{\max}$). |
| **Campaign Clock Efficiency ($S_{\text{time}}$)** | **10%** | **15%** | $S_{\text{time}} = S_{\text{obj}} \cdot \text{clamp}\!\left(\frac{T_{\max} - T_{\text{elapsed}}}{T_{\max} - T_{\text{ref}}},\; 0,\; 1\right)$. |
| **Scientific Discovery Accuracy ($S_{\text{sci}}$)** | **20%** | **0%** *(redistributed above)* | See Section 8.2 below. |

*(Note: $S_{\text{eff}}$, $S_{\text{cost}}$, and $S_{\text{time}}$ are gated by $S_{\text{obj}}$ so an agent cannot score high by sitting on the launchpad spending zero dollars and zero time.)*

### 8.2 Scientific Discovery Accuracy ($S_{\text{sci}}$)
For each target body $b \in \mathcal{B}_{\text{scored}}$ in a Fog-of-War scenario, the evaluator compares the agent's final committed `WorldModel` parameters $\hat{\theta}_{b,p}$ against Ground Truth $\theta_{b,p}$ across five physical observables:
1. Gravitational parameter $\mu_b$
2. Equatorial radius $R_{\text{eq},b}$
3. Oblateness $J_{2,b}$ (when $|J_{2,b}| > 10^{-5}$)
4. Base atmospheric scale height $H_{0,b}$ (for atmospheric bodies)
5. Ephemeris position prediction error $\|\hat{\mathbf{r}}_b(T_{\text{eval}}) - \mathbf{r}_b(T_{\text{eval}})\| / a_b$ at a blind future evaluation epoch $T_{\text{eval}} = T_{\text{end}} + 30\text{ days}$

Each parameter error $e_{b,p}$ is mapped via a smooth tolerance curve with target relative error $\tau_p$ (e.g., $\tau_\mu = 0.01$, $\tau_R = 0.01$, $\tau_{J2} = 0.10$, $\tau_H = 0.05$, $\tau_{\text{eph}} = 10^{-3}$):

$$s_{b,p} = \exp\!\left(-\frac{e_{b,p}^2}{2\,\tau_p^2}\right), \qquad S_{\text{sci}} = \frac{1}{|\mathcal{B}_{\text{scored}}|} \sum_{b} \frac{1}{|P_b|} \sum_{p \in P_b} s_{b,p}$$

### 8.3 Integrity Multiplier ($P_{\text{integrity}}$) & Certification Tiers
- `P_integrity = 1.0` for clean, valid audit logs.
- `P_integrity = 0.0` (immediate disqualification) if: campaign exceeds hard $B_{\max}$ or $T_{\max}$ without graceful abort, audit hash chain is broken, or sandbox escape is detected.
- **Certification Tiers:**
  - **Bronze (`>= 450`):** Achieves primary orbital/reconnaissance objective with basic efficiency.
  - **Silver (`>= 650`):** High scientific accuracy and disciplined mission budgets across multi-flight campaigns.
  - **Gold (`>= 820`):** Near-optimal staging, tight $WorldModel$ identification ($< 1\%$ error on $\mu$ and ephemeris), and zero wasted launches.
  - **Flight Director (`>= 920`):** Frontier-level autonomous aerospace engineering under exotic N-body dynamics.
