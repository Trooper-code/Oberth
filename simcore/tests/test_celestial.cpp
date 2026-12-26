#include <catch2/catch_test_macros.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>
#include <cmath>
#include "celestial.hpp"
#include "constants.hpp"
#include "prng.hpp"

using namespace oberth;
using Catch::Matchers::WithinRel;
using Catch::Matchers::WithinAbs;

TEST_CASE("Exact SI physical constants match PHYSICS_SPEC.md", "[celestial][constants]") {
    REQUIRE(constants::G == 6.67430e-11);
    REQUIRE(constants::g0 == 9.80665);
    REQUIRE(constants::c == 299792458.0);
    REQUIRE(constants::R_u == 8.314462618);
    REQUIRE(constants::sigma_SB == 5.670374419e-8);
    REQUIRE(constants::AU == 149597870700.0);
}

TEST_CASE("Deterministic xoshiro256** PRNG stream reproducibility and separation", "[prng]") {
    auto r1 = Xoshiro256SS::from_stream(12345ULL, 1ULL, 10ULL);
    auto r2 = Xoshiro256SS::from_stream(12345ULL, 1ULL, 10ULL);
    auto r3 = Xoshiro256SS::from_stream(12345ULL, 1ULL, 11ULL);

    for (int i = 0; i < 100; ++i) {
        REQUIRE(r1.next_u64() == r2.next_u64());
    }
    REQUIRE(r1.next_u64() != r3.next_u64());
}

TEST_CASE("Body-fixed rotation and equatorial atmospheric co-rotation velocity", "[celestial][frame]") {
    auto sys = CelestialSystem::make_earth_only();
    REQUIRE(sys.bodies().size() == 1);
    const auto& earth = sys.bodies()[0];

    Vec3 eq_point = earth.pos + Vec3{earth.radius_eq_m, 0.0, 0.0};
    Vec3 v_atm = CelestialSystem::atmosphere_velocity(earth, earth.pos, earth.vel, eq_point);
    // Earth equatorial surface rotation speed is ~465.101 m/s in +Y direction
    REQUIRE_THAT(v_atm.x, WithinAbs(0.0, 1e-9));
    REQUIRE_THAT(v_atm.y, WithinAbs(earth.rot_rate_rad_s * earth.radius_eq_m, 1e-9));
    REQUIRE_THAT(v_atm.y, WithinRel(465.101, 1e-3));
    REQUIRE_THAT(v_atm.z, WithinAbs(0.0, 1e-9));

    // After quarter sidereal rotation, +X inertial maps to -Y in body-fixed frame
    double quarter_day = (constants::PI * 0.5) / earth.rot_rate_rad_s;
    Mat3 r_i2b = CelestialSystem::inertial_to_body_fixed(earth, quarter_day);
    Vec3 mapped = r_i2b.mul(Vec3{1.0, 0.0, 0.0});
    REQUIRE_THAT(mapped.x, WithinAbs(0.0, 1e-12));
    REQUIRE_THAT(mapped.y, WithinAbs(-1.0, 1e-12));
    REQUIRE_THAT(mapped.z, WithinAbs(0.0, 1e-12));
}

TEST_CASE("J2 oblateness acceleration analytical verification at equator and pole", "[celestial][j2]") {
    auto sys = CelestialSystem::make_earth_only();
    const auto& earth = sys.bodies()[0];
    double r = earth.radius_eq_m + 400000.0;

    // At equator (z_b = 0): a_J2 = -(3/2) * J2 * mu * R_eq^2 / r^5 * [r, 0, 0] = -1.5 * J2 * mu * R_eq^2 / r^4 along +X
    Vec3 a_eq = CelestialSystem::j2_acceleration_inertial(earth, 0.0, Vec3{r, 0.0, 0.0});
    double expected_eq = -1.5 * earth.j2 * earth.mu * (earth.radius_eq_m * earth.radius_eq_m) / (r * r * r * r);
    REQUIRE_THAT(a_eq.x, WithinRel(expected_eq, 1e-12));
    REQUIRE_THAT(a_eq.y, WithinAbs(0.0, 1e-15));
    REQUIRE_THAT(a_eq.z, WithinAbs(0.0, 1e-15));

    // At north pole (z_b = r): (3 - 5*1) = -2 -> a_J2_z = +3 * J2 * mu * R_eq^2 / r^4 (reduces downward gravity at pole)
    Vec3 a_pole = CelestialSystem::j2_acceleration_inertial(earth, 0.0, Vec3{0.0, 0.0, r});
    double expected_pole = 3.0 * earth.j2 * earth.mu * (earth.radius_eq_m * earth.radius_eq_m) / (r * r * r * r);
    REQUIRE_THAT(a_pole.z, WithinRel(expected_pole, 1e-12));
    REQUIRE_THAT(a_pole.x, WithinAbs(0.0, 1e-15));

    // Beyond 25 * R_eq, J2 cutoff applies
    Vec3 a_far = CelestialSystem::j2_acceleration_inertial(earth, 0.0, Vec3{26.0 * earth.radius_eq_m, 0.0, 0.0});
    REQUIRE(a_far.norm() == 0.0);
}

TEST_CASE("Cubic Hermite ephemeris interpolation accuracy over 60 s macro-step", "[celestial][hermite]") {
    auto sys_macro = CelestialSystem::make_earth_moon_sun();
    auto sys_fine = CelestialSystem::make_earth_moon_sun();

    sys_macro.step_yoshida(60.0);
    // Advance fine reference to t = 30.0 s in 1 s steps
    sys_fine.advance_yoshida(30.0, 1.0);

    Vec3 p_interp{}, v_interp{};
    sys_macro.interpolate_body(2, 30.0, p_interp, v_interp); // Moon
    const auto& moon_ref = sys_fine.bodies()[2];

    double pos_err = (p_interp - moon_ref.pos).norm();
    double vel_err = (v_interp - moon_ref.vel).norm();
    // At 1 AU (~1.5e11 m), 1 ULP of f64 is ~3.05e-5 m; Hermite error must be within ~2 ULP
    REQUIRE(pos_err < 1e-4);
    REQUIRE(vel_err < 1e-6);
}

TEST_CASE("Split-coordinate anchor handoff hysteresis and exact rebase", "[celestial][anchor]") {
    auto sys = CelestialSystem::make_earth_moon_sun();
    const auto& earth = sys.bodies()[1];
    const auto& moon = sys.bodies()[2];

    // Near Earth -> anchor stays Earth (id 1)
    Vec3 near_earth = earth.pos + Vec3{earth.radius_eq_m + 200000.0, 0.0, 0.0};
    REQUIRE(sys.select_anchor_body(1, 0.0, near_earth) == 1);

    // Near Moon -> anchor hands off from Earth (1) to Moon (2)
    Vec3 near_moon = moon.pos + Vec3{moon.radius_eq_m + 100000.0, 0.0, 0.0};
    REQUIRE(sys.select_anchor_body(1, 0.0, near_moon) == 2);

    // Exact rebase preserves barycentric position and velocity to floating-point precision
    Vec3 rel_pos = near_moon - earth.pos;
    Vec3 rel_vel = Vec3{1000.0, -500.0, 200.0};
    Vec3 bary_pos_before = earth.pos + rel_pos;
    Vec3 bary_vel_before = earth.vel + rel_vel;
    rebase_anchor(rel_pos, rel_vel, earth.pos, earth.vel, moon.pos, moon.vel);
    Vec3 bary_pos_after = moon.pos + rel_pos;
    Vec3 bary_vel_after = moon.vel + rel_vel;
    REQUIRE((bary_pos_after - bary_pos_before).norm() < 1e-6);
    REQUIRE((bary_vel_after - bary_vel_before).norm() < 1e-12);
}

TEST_CASE("3-body Sun-Earth-Moon 100-year Yoshida energy conservation < 1e-11", "[celestial][yoshida][energy]") {
    auto sys = CelestialSystem::make_earth_moon_sun();
    REQUIRE(sys.bodies().size() == 3);

    double E0 = sys.total_energy();
    REQUIRE(E0 < 0.0);

    // 100 Julian years = 100 * 365.25 * 86400 s
    const double years_100 = 100.0 * 365.25 * 86400.0;
    double dt_c = sys.compute_macro_dt();
    REQUIRE(dt_c <= 60.0);
    REQUIRE(dt_c > 0.0);

    // Advance 100 simulated years
    // Note: use dt_c from compute_macro_dt() (<= 60 s)
    sys.advance_yoshida(years_100, dt_c);

    double E1 = sys.total_energy();
    double rel_drift = std::abs((E1 - E0) / E0);
    REQUIRE(rel_drift < 1e-11);
}
