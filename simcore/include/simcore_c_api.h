#ifndef OBERTH_SIMCORE_C_API_H
#define OBERTH_SIMCORE_C_API_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(_WIN32) || defined(__CYGWIN__)
  #ifdef SIMCORE_EXPORTS
    #define SIMCORE_API __declspec(dllexport)
  #else
    #define SIMCORE_API __declspec(dllimport)
  #endif
#elif defined(__GNUC__) && __GNUC__ >= 4
  #define SIMCORE_API __attribute__((visibility("default")))
#else
  #define SIMCORE_API
#endif

typedef struct sim_ctx sim_ctx_t;

/* Return / error codes */
typedef enum sim_status {
    SIM_OK = 0,
    SIM_ERR_INVALID_ARG = -1,
    SIM_ERR_PARSE = -2,
    SIM_ERR_VALIDATION = -3,
    SIM_ERR_NOT_FOUND = -4,
    SIM_ERR_BUFFER_TOO_SMALL = -5,
    SIM_ERR_LUA_COMPILE = -6,
    SIM_ERR_LUA_RUNTIME = -7,
    SIM_ERR_LUA_OOM = -8,
    SIM_ERR_SERIALIZE = -9,
    SIM_ERR_INTERNAL = -10
} sim_status_t;

/* Stop reason bitmask returned in sim_step_result_t.stop_reason */
typedef enum sim_stop_reason {
    SIM_STOP_NONE = 0,
    SIM_STOP_TARGET_TIME = 1 << 0,
    SIM_STOP_STAGE_SEP = 1 << 1,
    SIM_STOP_FAILURE = 1 << 2,
    SIM_STOP_ORBIT_ACHIEVED = 1 << 3,
    SIM_STOP_TELEM_FULL = 1 << 4,
    SIM_STOP_EVENT_TIME = 1 << 5
} sim_stop_reason_t;

/* Vessel failure bitmask */
typedef enum sim_failure_flag {
    SIM_FAIL_NONE = 0,
    SIM_FAIL_NOZZLE_FLOW_SEPARATION = 1 << 0,
    SIM_FAIL_AERO_STRUCTURAL_BREAKUP = 1 << 1,
    SIM_FAIL_THERMAL_BURNTHROUGH = 1 << 2,
    SIM_FAIL_SURFACE_IMPACT = 1 << 3,
    SIM_FAIL_FC_OOM = 1 << 4
} sim_failure_flag_t;

/* Vessel warning bitmask */
typedef enum sim_warning_flag {
    SIM_WARN_NONE = 0,
    SIM_WARN_FLOW_SEPARATION = 1 << 0,
    SIM_WARN_FC_OVERRUN = 1 << 1,
    SIM_WARN_FC_REBOOT = 1 << 2,
    SIM_WARN_PLASMA_BLACKOUT = 1 << 3
} sim_warning_flag_t;

typedef struct sim_vec3 {
    double x;
    double y;
    double z;
} sim_vec3_t;

/* Hamilton unit quaternion q = [w, x, y, z] rotating body -> inertial */
typedef struct sim_quat {
    double w;
    double x;
    double y;
    double z;
} sim_quat_t;

typedef struct sim_spawn {
    uint32_t anchor_body_id;
    uint32_t use_cartesian;          /* 0 = surface (lat/lon/alt), 1 = anchor-relative Cartesian */
    double launch_lat_rad;           /* Planetocentric latitude (rad) when use_cartesian == 0 */
    double launch_lon_rad;           /* Planetocentric longitude (rad) when use_cartesian == 0 */
    double launch_alt_m;             /* Altitude above equatorial radius (m) when use_cartesian == 0 */
    double launch_azimuth_rad;       /* Launch heading clockwise from North (rad, e.g. pi/2 = East) */
    sim_vec3_t rel_pos;              /* Anchor-relative position (m) when use_cartesian == 1 */
    sim_vec3_t rel_vel;              /* Anchor-relative velocity (m/s) when use_cartesian == 1 */
    sim_quat_t att_q;                /* Initial body->inertial quaternion when use_cartesian == 1 */
    sim_vec3_t omega_b;              /* Initial body angular velocity (rad/s) */
} sim_spawn_t;

typedef struct sim_stop_cond {
    uint32_t stop_on_failure;
    uint32_t stop_on_stage_sep;
    uint32_t stop_on_orbit;
    uint32_t stop_on_telem_full;
    double target_periapsis_alt_m;   /* Used when stop_on_orbit != 0 */
    double target_apoapsis_alt_m;    /* Used when stop_on_orbit != 0 (0 = ignore upper bound) */
    double max_eccentricity;         /* Used when stop_on_orbit != 0 (e.g. 0.02) */
    double next_event_time_s;        /* Absolute sim_time breakpoint (<= 0 disables) */
} sim_stop_cond_t;

typedef struct sim_step_result {
    double sim_time_s;
    double dt_advanced_s;
    uint32_t stop_reason;
    uint32_t failure_flags;
    uint32_t warning_flags;
    uint32_t substeps_executed;
    uint64_t event_vessel_id;
} sim_step_result_t;

typedef struct sim_body_state {
    uint32_t body_id;
    uint32_t has_atmosphere;
    char name[64];
    double mass_kg;
    double mu;
    double radius_eq_m;
    double j2;
    double rot_rate_rad_s;
    sim_vec3_t pos;
    sim_vec3_t vel;
    sim_vec3_t spin_axis;
} sim_body_state_t;

typedef struct sim_telem_frame {
    double sim_time_s;
    double met_s;
    uint64_t vessel_id;
    uint32_t anchor_body_id;
    uint32_t stage_index;
    sim_vec3_t rel_pos;
    sim_vec3_t rel_vel;
    sim_quat_t att_q;
    sim_vec3_t omega_b;
    double altitude_m;
    double speed_surface_m_s;
    double speed_orbital_m_s;
    double mach;
    double dynamic_pressure_pa;
    double aoa_rad;
    double heat_flux_w_m2;
    double wall_temp_k;
    double ablator_remaining_kg;
    double total_mass_kg;
    double propellant_remaining_kg;
    double thrust_n;
    double isp_s;
    double apoapsis_alt_m;
    double periapsis_alt_m;
    double eccentricity;
    double inclination_rad;
    uint32_t failure_flags;
    uint32_t warning_flags;
    uint32_t fc_overrun_count;
    uint32_t fc_mem_bytes;
} sim_telem_frame_t;

/* Lifecycle */
SIMCORE_API sim_ctx_t* sim_create(const char* config_json, uint64_t rng_seed);
SIMCORE_API void sim_destroy(sim_ctx_t* ctx);
SIMCORE_API const char* sim_last_error(const sim_ctx_t* ctx);

/* Vessels & LuaJIT Flight Computer Scripts */
SIMCORE_API int32_t sim_spawn_vessel(
    sim_ctx_t* ctx,
    const char* schematic_json,
    const char* lua_src,
    const sim_spawn_t* spawn,
    uint64_t* out_vessel_id);

SIMCORE_API int32_t sim_load_script(
    sim_ctx_t* ctx,
    uint64_t vessel_id,
    const char* lua_src);

/* Batch Stepping */
SIMCORE_API int32_t sim_advance(
    sim_ctx_t* ctx,
    double dt_target,
    const sim_stop_cond_t* stop,
    sim_step_result_t* out_res);

/* Telemetry & Celestial Snapshots */
SIMCORE_API int32_t sim_drain_telemetry(
    sim_ctx_t* ctx,
    uint64_t vessel_id,
    sim_telem_frame_t* buf,
    uint32_t cap,
    uint32_t* out_count);

SIMCORE_API int32_t sim_get_vessel_state(
    const sim_ctx_t* ctx,
    uint64_t vessel_id,
    sim_telem_frame_t* out_state);

SIMCORE_API int32_t sim_get_body_states(
    sim_ctx_t* ctx,
    sim_body_state_t* buf,
    uint32_t cap);

/* Static Craft Schematic Analysis */
SIMCORE_API int32_t sim_validate_schematic(
    const char* schematic_json,
    double est_p0_pa,
    double est_g0,
    char* out_json_buf,
    uint32_t cap);

/* Deterministic Binary State Serialization */
SIMCORE_API int32_t sim_serialize_state(
    const sim_ctx_t* ctx,
    uint8_t** out_bytes,
    size_t* out_len);

SIMCORE_API void sim_free_bytes(uint8_t* bytes);

SIMCORE_API sim_ctx_t* sim_deserialize_state(
    const uint8_t* bytes,
    size_t len);

#ifdef __cplusplus
}
#endif

#endif /* OBERTH_SIMCORE_C_API_H */
