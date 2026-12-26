#include "celestial.hpp"
#include <algorithm>
#include <cmath>
#include <limits>

namespace oberth {

namespace {

// Exact 4th-order Yoshida symplectic coefficients (docs/PHYSICS_SPEC.md § 3.2A)
constexpr double kCbrt2 = 1.25992104989487316476721060727822835;
constexpr double kW1 = 1.0 / (2.0 - kCbrt2);
constexpr double kW0 = -kCbrt2 / (2.0 - kCbrt2);
constexpr double kC[4] = {
    0.5 * kW1,
    0.5 * (kW0 + kW1),
    0.5 * (kW0 + kW1),
    0.5 * kW1
};
constexpr double kD[4] = {
    kW1,
    kW0,
    kW1,
    0.0
};

// Build Earth US Standard Atmosphere 1976 layers (up to 150 km exosphere cutoff)
AtmosphereModel make_earth_atmosphere(double mu_earth, double r_eq) {
    AtmosphereModel atm;
    atm.enabled = true;
    atm.molar_mass_kg_mol = 0.0289644;
    atm.gamma = 1.4;
    atm.p0_pa = 101325.0;
    atm.t0_k = 288.15;
    atm.h_max_m = 200000.0;
    atm.sutton_graves_k = 1.7415e-4;

    struct RawLayer { double h_base; double h_top; double lapse; };
    const RawLayer raw[] = {
        {0.0,      11000.0, -0.0065},
        {11000.0,  20000.0,  0.0},
        {20000.0,  32000.0,  0.0010},
        {32000.0,  47000.0,  0.0028},
        {47000.0,  51000.0,  0.0},
        {51000.0,  71000.0, -0.0028},
        {71000.0,  86000.0, -0.0020},
        {86000.0, 200000.0,  0.0}
    };

    double T = atm.t0_k;
    double P = atm.p0_pa;
    for (const auto& r : raw) {
        AtmoLayer layer;
        layer.h_base_m = r.h_base;
        layer.h_top_m = r.h_top;
        layer.lapse_k_per_m = r.lapse;
        layer.t_base_k = T;
        layer.p_base_pa = P;
        double h_mid = 0.5 * (r.h_base + r.h_top);
        double r_mid = r_eq + h_mid;
        layer.g_mid = mu_earth / (r_mid * r_mid);
        atm.layers.push_back(layer);

        double dh = r.h_top - r.h_base;
        if (std::abs(r.lapse) < 1e-9) {
            double H = (constants::R_u * T) / (atm.molar_mass_kg_mol * layer.g_mid);
            P = P * std::exp(-dh / H);
        } else {
            double T_next = T + r.lapse * dh;
            double exponent = -(atm.molar_mass_kg_mol * layer.g_mid) / (constants::R_u * r.lapse);
            P = P * std::pow(T_next / T, exponent);
            T = T_next;
        }
    }
    return atm;
}

CelestialBody make_earth_body(uint32_t id) {
    CelestialBody earth;
    earth.id = id;
    earth.name = "Earth";
    earth.mu = 3.986004418e14;
    earth.mass_kg = earth.mu / constants::G;
    earth.radius_eq_m = 6378137.0;
    earth.j2 = 1.08262668e-3;
    earth.rot_rate_rad_s = 7.2921150e-5;
    earth.ra0_rad = 0.0;
    earth.dec0_rad = constants::PI * 0.5;
    earth.w0_rad = 0.0;
    earth.spin_axis = {0.0, 0.0, 1.0};
    earth.atmosphere = make_earth_atmosphere(earth.mu, earth.radius_eq_m);
    return earth;
}

inline void kahan_add(Vec3& sum, Vec3& comp, const Vec3& delta) {
    Vec3 y = delta - comp;
    Vec3 t = sum + y;
    comp = (t - sum) - y;
    sum = t;
}

} // namespace

CelestialSystem CelestialSystem::make_earth_only() {
    CelestialSystem sys;
    sys.add_body(make_earth_body(0));
    return sys;
}

CelestialSystem CelestialSystem::make_earth_moon_sun() {
    CelestialSystem sys;

    CelestialBody sun;
    sun.id = 0;
    sun.name = "Sun";
    sun.mu = 1.32712440018e20;
    sun.mass_kg = sun.mu / constants::G;
    sun.radius_eq_m = 6.957e8;
    sun.j2 = 0.0;
    sun.rot_rate_rad_s = 2.8653296e-6;
    sun.spin_axis = {0.0, 0.0, 1.0};

    CelestialBody earth = make_earth_body(1);

    CelestialBody moon;
    moon.id = 2;
    moon.name = "Moon";
    moon.mu = 4.9048695e12;
    moon.mass_kg = moon.mu / constants::G;
    moon.radius_eq_m = 1737400.0;
    moon.j2 = 2.027e-4;
    moon.rot_rate_rad_s = 2.6616995e-6;
    moon.spin_axis = {0.0, 0.0, 1.0};

    // Place Earth-Moon barycenter at 1 AU in +X with circular heliocentric velocity in +Y
    const double a_em_sun = constants::AU;
    const double m_em = earth.mass_kg + moon.mass_kg;
    const double mu_tot_sun = constants::G * (sun.mass_kg + m_em);
    const double v_emb = std::sqrt(mu_tot_sun / a_em_sun);

    const Vec3 emb_pos{a_em_sun, 0.0, 0.0};
    const Vec3 emb_vel{0.0, v_emb, 0.0};

    // Place Moon at 384,400 km from Earth, inclined 5.145 deg to ecliptic
    const double a_moon = 384400000.0;
    const double v_moon_rel = std::sqrt((earth.mu + moon.mu) / a_moon);
    const double inc = 5.145 * constants::DEG_TO_RAD;

    const Vec3 r_rel{a_moon, 0.0, 0.0};
    const Vec3 v_rel{0.0, v_moon_rel * std::cos(inc), v_moon_rel * std::sin(inc)};

    const double frac_e = moon.mass_kg / m_em;
    const double frac_m = earth.mass_kg / m_em;

    sun.pos = {0.0, 0.0, 0.0};
    sun.vel = {0.0, 0.0, 0.0};
    earth.pos = emb_pos - r_rel * frac_e;
    earth.vel = emb_vel - v_rel * frac_e;
    moon.pos = emb_pos + r_rel * frac_m;
    moon.vel = emb_vel + v_rel * frac_m;

    // Shift to exact zero barycenter position and momentum
    const double m_total = sun.mass_kg + earth.mass_kg + moon.mass_kg;
    Vec3 cm_pos = (sun.pos * sun.mass_kg + earth.pos * earth.mass_kg + moon.pos * moon.mass_kg) / m_total;
    Vec3 cm_vel = (sun.vel * sun.mass_kg + earth.vel * earth.mass_kg + moon.vel * moon.mass_kg) / m_total;

    sun.pos -= cm_pos;
    sun.vel -= cm_vel;
    earth.pos -= cm_pos;
    earth.vel -= cm_vel;
    moon.pos -= cm_pos;
    moon.vel -= cm_vel;

    sys.add_body(sun);
    sys.add_body(earth);
    sys.add_body(moon);
    return sys;
}

void CelestialSystem::add_body(CelestialBody body) {
    if (body.mu <= 0.0 && body.mass_kg > 0.0) {
        body.mu = constants::G * body.mass_kg;
    } else if (body.mass_kg <= 0.0 && body.mu > 0.0) {
        body.mass_kg = body.mu / constants::G;
    }
    if (body.spin_axis.norm_sq() < 1e-12) {
        body.spin_axis = {
            std::cos(body.dec0_rad) * std::cos(body.ra0_rad),
            std::cos(body.dec0_rad) * std::sin(body.ra0_rad),
            std::sin(body.dec0_rad)
        };
    }
    body.spin_axis = body.spin_axis.normalized();
    bodies_.push_back(std::move(body));
}

double CelestialSystem::compute_macro_dt() const {
    double t_min = std::numeric_limits<double>::infinity();
    const size_t n = bodies_.size();
    for (size_t i = 0; i < n; ++i) {
        for (size_t j = i + 1; j < n; ++j) {
            Vec3 dr = bodies_[j].pos - bodies_[i].pos;
            Vec3 dv = bodies_[j].vel - bodies_[i].vel;
            double r = dr.norm();
            if (r <= 0.0) continue;
            double mu_pair = bodies_[i].mu + bodies_[j].mu;
            // Specific orbital energy of pair
            double eps = 0.5 * dv.norm_sq() - mu_pair / r;
            if (eps < 0.0) {
                double a = -mu_pair / (2.0 * eps);
                double period = constants::TWO_PI * std::sqrt((a * a * a) / mu_pair);
                if (period < t_min) t_min = period;
            }
        }
    }
    if (!std::isfinite(t_min)) {
        return 60.0;
    }
    return std::min(60.0, t_min / 2000.0);
}

void CelestialSystem::compute_mutual_accelerations(const std::vector<Vec3>& pos, std::vector<Vec3>& acc) const {
    const size_t n = bodies_.size();
    for (size_t i = 0; i < n; ++i) {
        acc[i] = {0.0, 0.0, 0.0};
    }
    for (size_t i = 0; i < n; ++i) {
        for (size_t j = i + 1; j < n; ++j) {
            Vec3 d = pos[j] - pos[i];
            double r2 = d.norm_sq();
            double inv_r = 1.0 / std::sqrt(r2);
            double inv_r3 = inv_r * inv_r * inv_r;
            acc[i] += d * (bodies_[j].mu * inv_r3);
            acc[j] -= d * (bodies_[i].mu * inv_r3);
        }
    }
}

void CelestialSystem::step_yoshida(double dt) {
    const size_t n = bodies_.size();
    last_segment_.t0 = sim_time_;
    last_segment_.dt = dt;
    last_segment_.pos0.resize(n);
    last_segment_.vel0.resize(n);
    last_segment_.pos1.resize(n);
    last_segment_.vel1.resize(n);

    std::vector<Vec3> pos(n);
    std::vector<Vec3> vel(n);
    std::vector<Vec3> acc(n);

    for (size_t i = 0; i < n; ++i) {
        pos[i] = bodies_[i].pos;
        vel[i] = bodies_[i].vel;
        last_segment_.pos0[i] = pos[i];
        last_segment_.vel0[i] = vel[i];
    }

    if (n > 1 && dt != 0.0) {
        for (int k = 0; k < 4; ++k) {
            const double c_dt = kC[k] * dt;
            for (size_t i = 0; i < n; ++i) {
                pos[i] += vel[i] * c_dt;
            }
            if (k < 3) {
                compute_mutual_accelerations(pos, acc);
                const double d_dt = kD[k] * dt;
                for (size_t i = 0; i < n; ++i) {
                    vel[i] += acc[i] * d_dt;
                }
            }
        }
    } else if (n == 1 && dt != 0.0) {
        pos[0] += vel[0] * dt;
    }

    for (size_t i = 0; i < n; ++i) {
        bodies_[i].pos = pos[i];
        bodies_[i].vel = vel[i];
        last_segment_.pos1[i] = pos[i];
        last_segment_.vel1[i] = vel[i];
    }
    sim_time_ += dt;
}

void CelestialSystem::advance_yoshida(double total_dt, double max_dt) {
    if (total_dt <= 0.0) return;
    if (max_dt <= 0.0) max_dt = 60.0;

    const size_t n = bodies_.size();
    const uint64_t num_steps = static_cast<uint64_t>(std::ceil(total_dt / max_dt));
    const double dt = total_dt / static_cast<double>(num_steps);

    if (num_steps == 1) {
        step_yoshida(dt);
        return;
    }

    // Tight zero-allocation compensated Yoshida loop for multi-decade conservation
    std::vector<Vec3> pos(n), vel(n), acc(n);
    std::vector<Vec3> pos_comp(n), vel_comp(n);
    std::vector<double> mu(n);
    for (size_t i = 0; i < n; ++i) {
        pos[i] = bodies_[i].pos;
        vel[i] = bodies_[i].vel;
        mu[i] = bodies_[i].mu;
    }

    const double c_dt[4] = {kC[0] * dt, kC[1] * dt, kC[2] * dt, kC[3] * dt};
    const double d_dt[3] = {kD[0] * dt, kD[1] * dt, kD[2] * dt};

    last_segment_.pos0.resize(n);
    last_segment_.vel0.resize(n);
    last_segment_.pos1.resize(n);
    last_segment_.vel1.resize(n);

    for (uint64_t step = 0; step < num_steps; ++step) {
        if (step + 1 == num_steps) {
            last_segment_.t0 = sim_time_ + static_cast<double>(step) * dt;
            last_segment_.dt = dt;
            for (size_t i = 0; i < n; ++i) {
                last_segment_.pos0[i] = pos[i];
                last_segment_.vel0[i] = vel[i];
            }
        }

        if (n > 1) {
            for (int k = 0; k < 4; ++k) {
                const double ck = c_dt[k];
                for (size_t i = 0; i < n; ++i) {
                    kahan_add(pos[i], pos_comp[i], vel[i] * ck);
                }
                if (k < 3) {
                    for (size_t i = 0; i < n; ++i) acc[i] = {0.0, 0.0, 0.0};
                    for (size_t i = 0; i < n; ++i) {
                        for (size_t j = i + 1; j < n; ++j) {
                            Vec3 d = pos[j] - pos[i];
                            double r2 = d.norm_sq();
                            double inv_r = 1.0 / std::sqrt(r2);
                            double inv_r3 = inv_r * inv_r * inv_r;
                            acc[i] += d * (mu[j] * inv_r3);
                            acc[j] -= d * (mu[i] * inv_r3);
                        }
                    }
                    const double dk = d_dt[k];
                    for (size_t i = 0; i < n; ++i) {
                        kahan_add(vel[i], vel_comp[i], acc[i] * dk);
                    }
                }
            }
        } else if (n == 1) {
            kahan_add(pos[0], pos_comp[0], vel[0] * dt);
        }
    }

    for (size_t i = 0; i < n; ++i) {
        bodies_[i].pos = pos[i];
        bodies_[i].vel = vel[i];
        last_segment_.pos1[i] = pos[i];
        last_segment_.vel1[i] = vel[i];
    }
    sim_time_ += total_dt;
}

void CelestialSystem::interpolate_body(size_t idx, double t, Vec3& out_pos, Vec3& out_vel) const {
    if (idx >= bodies_.size()) {
        out_pos = {};
        out_vel = {};
        return;
    }
    if (last_segment_.dt <= 0.0 || idx >= last_segment_.pos0.size()) {
        out_pos = bodies_[idx].pos;
        out_vel = bodies_[idx].vel;
        return;
    }
    const double dt = last_segment_.dt;
    double u = (t - last_segment_.t0) / dt;
    u = std::clamp(u, 0.0, 1.0);
    const double u2 = u * u;
    const double u3 = u2 * u;

    const double h10 = u3 - 2.0 * u2 + u;
    const double h01 = -2.0 * u3 + 3.0 * u2;
    const double h11 = u3 - u2;

    const Vec3& p0 = last_segment_.pos0[idx];
    const Vec3& v0 = last_segment_.vel0[idx];
    const Vec3& p1 = last_segment_.pos1[idx];
    const Vec3& v1 = last_segment_.vel1[idx];
    const Vec3 dp = p1 - p0;

    // Displacement form avoids catastrophic cancellation at large barycentric radii (e.g. 1+ AU)
    out_pos = p0 + (dp * h01 + v0 * (h10 * dt) + v1 * (h11 * dt));

    const double dh10 = 3.0 * u2 - 4.0 * u + 1.0;
    const double dh01 = -6.0 * u2 + 6.0 * u;
    const double dh11 = 3.0 * u2 - 2.0 * u;

    out_vel = dp * (dh01 / dt) + v0 * dh10 + v1 * dh11;
}

double CelestialSystem::total_energy() const {
    const size_t n = bodies_.size();
    double kinetic = 0.0;
    double potential = 0.0;
    for (size_t i = 0; i < n; ++i) {
        kinetic += 0.5 * bodies_[i].mass_kg * bodies_[i].vel.norm_sq();
        for (size_t j = i + 1; j < n; ++j) {
            double r = (bodies_[j].pos - bodies_[i].pos).norm();
            if (r > 0.0) {
                // Use mu_i * m_j to match exact force law
                potential -= bodies_[i].mu * bodies_[j].mass_kg / r;
            }
        }
    }
    return kinetic + potential;
}

Mat3 CelestialSystem::inertial_to_body_fixed(const CelestialBody& body, double t) {
    const double theta = body.w0_rad + body.rot_rate_rad_s * t;
    const Vec3 s = body.spin_axis.normalized();

    // Fast exact path when spin axis is aligned with inertial +Z
    if (std::abs(s.x) < 1e-12 && std::abs(s.y) < 1e-12 && s.z > 0.0) {
        const double c = std::cos(theta);
        const double sn = std::sin(theta);
        Mat3 R;
        R.m[0][0] = c;   R.m[0][1] = sn;  R.m[0][2] = 0.0;
        R.m[1][0] = -sn; R.m[1][1] = c;   R.m[1][2] = 0.0;
        R.m[2][0] = 0.0; R.m[2][1] = 0.0; R.m[2][2] = 1.0;
        return R;
    }

    // General spin axis: build orthonormal triad (x0, y0, s) and rotate by -theta about s
    Vec3 ref = (std::abs(s.z) < 0.9) ? Vec3{0.0, 0.0, 1.0} : Vec3{1.0, 0.0, 0.0};
    Vec3 x0 = ref.cross(s).normalized();
    Vec3 y0 = s.cross(x0).normalized();

    const double c = std::cos(theta);
    const double sn = std::sin(theta);
    Vec3 bx = x0 * c + y0 * sn;
    Vec3 by = -x0 * sn + y0 * c;

    Mat3 R;
    R.m[0][0] = bx.x; R.m[0][1] = bx.y; R.m[0][2] = bx.z;
    R.m[1][0] = by.x; R.m[1][1] = by.y; R.m[1][2] = by.z;
    R.m[2][0] = s.x;  R.m[2][1] = s.y;  R.m[2][2] = s.z;
    return R;
}

Vec3 CelestialSystem::atmosphere_velocity(
    const CelestialBody& body,
    const Vec3& body_pos,
    const Vec3& body_vel,
    const Vec3& r_bary) {
    Vec3 omega_vec = body.spin_axis * body.rot_rate_rad_s;
    return body_vel + omega_vec.cross(r_bary - body_pos);
}

Vec3 CelestialSystem::j2_acceleration_inertial(const CelestialBody& body, double /*t*/, const Vec3& d_inertial) {
    if (body.j2 == 0.0) return {0.0, 0.0, 0.0};
    const double r2 = d_inertial.norm_sq();
    const double max_r = 25.0 * body.radius_eq_m;
    if (r2 <= 0.0 || r2 >= max_r * max_r) {
        return {0.0, 0.0, 0.0};
    }

    // Zonal J2 harmonic is axially symmetric about spin_axis:
    // a_J2 = -(3/2) * J2 * mu * R_eq^2 / r^5 * [ (1 - 5*(z_b/r)^2) * d + 2 * z_b * spin_axis ]
    const Vec3& s = body.spin_axis;
    const double zb = d_inertial.dot(s);
    const double inv_r2 = 1.0 / r2;
    const double inv_r = std::sqrt(inv_r2);
    const double inv_r5 = inv_r2 * inv_r2 * inv_r;
    const double z2_r2 = (zb * zb) * inv_r2;
    const double factor = -1.5 * body.j2 * body.mu * (body.radius_eq_m * body.radius_eq_m) * inv_r5;
    const double c_d = factor * (1.0 - 5.0 * z2_r2);
    const double c_s = factor * (2.0 * zb);

    return d_inertial * c_d + s * c_s;
}

Vec3 CelestialSystem::vessel_gravity_at(double t, const Vec3& r_bary, bool use_segment) const {
    Vec3 total{0.0, 0.0, 0.0};
    const size_t n = bodies_.size();
    for (size_t i = 0; i < n; ++i) {
        Vec3 bpos, bvel;
        if (use_segment && last_segment_.dt > 0.0) {
            interpolate_body(i, t, bpos, bvel);
        } else {
            bpos = bodies_[i].pos;
        }
        Vec3 d = r_bary - bpos;
        double r2 = d.norm_sq();
        if (r2 <= 0.0) continue;
        double inv_r = 1.0 / std::sqrt(r2);
        double inv_r3 = inv_r * inv_r * inv_r;
        total -= d * (bodies_[i].mu * inv_r3);
        if (bodies_[i].j2 != 0.0) {
            total += j2_acceleration_inertial(bodies_[i], t, d);
        }
    }
    return total;
}

uint32_t CelestialSystem::select_anchor_body(uint32_t current_anchor, double t, const Vec3& r_bary, bool use_segment) const {
    const size_t n = bodies_.size();
    if (n == 0) return 0;
    if (current_anchor >= n) current_anchor = 0;

    auto body_grav_mag = [&](size_t i) -> double {
        Vec3 bpos, bvel;
        if (use_segment && last_segment_.dt > 0.0) {
            interpolate_body(i, t, bpos, bvel);
        } else {
            bpos = bodies_[i].pos;
        }
        double r2 = (r_bary - bpos).norm_sq();
        if (r2 <= 0.0) return std::numeric_limits<double>::infinity();
        return bodies_[i].mu / r2;
    };

    const double curr_g = body_grav_mag(current_anchor);
    uint32_t best = current_anchor;
    double best_g = curr_g * 1.25; // 1.25x hysteresis threshold (docs/PHYSICS_SPEC.md § 2.2)

    for (size_t i = 0; i < n; ++i) {
        if (i == current_anchor) continue;
        double g = body_grav_mag(i);
        if (g > best_g) {
            best_g = g;
            best = static_cast<uint32_t>(i);
        }
    }
    return best;
}

void rebase_anchor(
    Vec3& rel_pos,
    Vec3& rel_vel,
    const Vec3& old_anchor_pos,
    const Vec3& old_anchor_vel,
    const Vec3& new_anchor_pos,
    const Vec3& new_anchor_vel) {
    rel_pos += (old_anchor_pos - new_anchor_pos);
    rel_vel += (old_anchor_vel - new_anchor_vel);
}

} // namespace oberth
