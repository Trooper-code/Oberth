#pragma once

#include <cstdint>
#include <string>
#include <vector>
#include "constants.hpp"

namespace oberth {

struct AtmoLayer {
    double h_base_m = 0.0;      // Base altitude of layer (m)
    double h_top_m = 0.0;       // Top altitude of layer (m)
    double lapse_k_per_m = 0.0; // dT/dh (K/m)
    double t_base_k = 288.15;   // Precomputed base temperature (K)
    double p_base_pa = 101325.0;// Precomputed base pressure (Pa)
    double g_mid = 9.80665;     // Midpoint gravity g(h_mid) (m/s^2)
};

struct AtmosphereModel {
    bool enabled = false;
    double molar_mass_kg_mol = 0.0289644; // Air default
    double gamma = 1.4;
    double p0_pa = 101325.0;
    double t0_k = 288.15;
    double h_max_m = 200000.0;
    double sutton_graves_k = 1.7415e-4;   // N2/O2 default (kg^0.5 / m)
    std::vector<AtmoLayer> layers;
};

struct CelestialBody {
    uint32_t id = 0;
    std::string name;
    double mass_kg = 0.0;
    double mu = 0.0;              // G * mass_kg (exact or explicit GM)
    double radius_eq_m = 1.0;
    double j2 = 0.0;
    double rot_rate_rad_s = 0.0;  // Spin angular rate (rad/s)
    double ra0_rad = 0.0;         // Spin axis right ascension (rad)
    double dec0_rad = constants::PI * 0.5; // Spin axis declination (rad, +Z default)
    double w0_rad = 0.0;          // Prime meridian angle at t = 0 (rad)
    Vec3 spin_axis{0.0, 0.0, 1.0};

    Vec3 pos{};                   // Barycentric inertial position (m)
    Vec3 vel{};                   // Barycentric inertial velocity (m/s)

    AtmosphereModel atmosphere;
};

struct EphemerisSegment {
    double t0 = 0.0;
    double dt = 0.0;
    std::vector<Vec3> pos0;
    std::vector<Vec3> vel0;
    std::vector<Vec3> pos1;
    std::vector<Vec3> vel1;
};

class CelestialSystem {
public:
    CelestialSystem() = default;

    // Built-in presets
    static CelestialSystem make_earth_moon_sun();
    static CelestialSystem make_earth_only();

    void add_body(CelestialBody body);
    const std::vector<CelestialBody>& bodies() const { return bodies_; }
    std::vector<CelestialBody>& bodies_mut() { return bodies_; }

    double sim_time() const { return sim_time_; }
    void set_sim_time(double t) { sim_time_ = t; }

    // Compute recommended macro-step dt_c = min(60.0, T_min / 2000)
    double compute_macro_dt() const;

    // Advance all celestial bodies by dt using 4th-order Yoshida symplectic integrator
    // Populates last_segment_ for cubic Hermite interpolation over [t0, t0 + dt]
    void step_yoshida(double dt);

    // Advance by total_dt using macro-steps of size <= max_dt
    void advance_yoshida(double total_dt, double max_dt = 60.0);

    // Cubic Hermite interpolation of body i at time t inside last_segment_
    void interpolate_body(size_t idx, double t, Vec3& out_pos, Vec3& out_vel) const;

    // Total mechanical energy (kinetic + gravitational potential) of N-body system
    double total_energy() const;

    // Body-fixed frame rotation matrix R_{I -> B}(t)
    static Mat3 inertial_to_body_fixed(const CelestialBody& body, double t);

    // Atmospheric co-rotation velocity v_atm(r) = v_i + (omega_i * s_i) x (r - r_i)
    static Vec3 atmosphere_velocity(const CelestialBody& body, const Vec3& body_pos, const Vec3& body_vel, const Vec3& r_bary);

    // Zonal J2 oblateness acceleration in inertial frame for a vessel offset d = r - r_body
    static Vec3 j2_acceleration_inertial(const CelestialBody& body, double t, const Vec3& d_inertial);

    // Total gravitational acceleration (N-body point mass + J2 within 25*R_eq) on a vessel at barycentric r_bary
    Vec3 vessel_gravity_at(double t, const Vec3& r_bary, bool use_segment = false) const;

    // Anchor handoff rule with 1.25x hysteresis (returns new anchor index, or current if unchanged)
    uint32_t select_anchor_body(uint32_t current_anchor, double t, const Vec3& r_bary, bool use_segment = false) const;

    const EphemerisSegment& last_segment() const { return last_segment_; }
    void set_last_segment(const EphemerisSegment& seg) { last_segment_ = seg; }

private:
    void compute_mutual_accelerations(const std::vector<Vec3>& pos, std::vector<Vec3>& acc) const;

    std::vector<CelestialBody> bodies_;
    double sim_time_ = 0.0;
    EphemerisSegment last_segment_;
};

// Rebase split coordinates cleanly when switching anchor body
void rebase_anchor(
    Vec3& rel_pos,
    Vec3& rel_vel,
    const Vec3& old_anchor_pos,
    const Vec3& old_anchor_vel,
    const Vec3& new_anchor_pos,
    const Vec3& new_anchor_vel);

} // namespace oberth
