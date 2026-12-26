#pragma once

#include <cmath>
#include <cstdint>

namespace oberth {

// Exact compile-time SI physical constants (docs/PHYSICS_SPEC.md § 1)
namespace constants {
inline constexpr double G = 6.67430e-11;          // m^3 kg^-1 s^-2
inline constexpr double g0 = 9.80665;             // m s^-2
inline constexpr double c = 299792458.0;          // m s^-1
inline constexpr double R_u = 8.314462618;        // J mol^-1 K^-1
inline constexpr double sigma_SB = 5.670374419e-8;// W m^-2 K^-4
inline constexpr double AU = 149597870700.0;      // m
inline constexpr double PI = 3.14159265358979323846;
inline constexpr double TWO_PI = 2.0 * PI;
inline constexpr double DEG_TO_RAD = PI / 180.0;
inline constexpr double RAD_TO_DEG = 180.0 / PI;
} // namespace constants

struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    constexpr Vec3() = default;
    constexpr Vec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}

    constexpr Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
    constexpr Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
    constexpr Vec3 operator-() const { return {-x, -y, -z}; }
    constexpr Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
    constexpr Vec3 operator/(double s) const { return {x / s, y / s, z / s}; }

    Vec3& operator+=(const Vec3& o) { x += o.x; y += o.y; z += o.z; return *this; }
    Vec3& operator-=(const Vec3& o) { x -= o.x; y -= o.y; z -= o.z; return *this; }
    Vec3& operator*=(double s) { x *= s; y *= s; z *= s; return *this; }

    constexpr double dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
    constexpr Vec3 cross(const Vec3& o) const {
        return {y * o.z - z * o.y, z * o.x - x * o.z, x * o.y - y * o.x};
    }
    constexpr double norm_sq() const { return x * x + y * y + z * z; }
    double norm() const { return std::sqrt(norm_sq()); }
    Vec3 normalized() const {
        double n = norm();
        if (n <= 0.0) return {0.0, 0.0, 0.0};
        return {x / n, y / n, z / n};
    }
};

constexpr Vec3 operator*(double s, const Vec3& v) { return v * s; }

// 3x3 row-major matrix
struct Mat3 {
    double m[3][3] = {
        {1.0, 0.0, 0.0},
        {0.0, 1.0, 0.0},
        {0.0, 0.0, 1.0}
    };

    Vec3 mul(const Vec3& v) const {
        return {
            m[0][0] * v.x + m[0][1] * v.y + m[0][2] * v.z,
            m[1][0] * v.x + m[1][1] * v.y + m[1][2] * v.z,
            m[2][0] * v.x + m[2][1] * v.y + m[2][2] * v.z
        };
    }

    Vec3 mul_transpose(const Vec3& v) const {
        return {
            m[0][0] * v.x + m[1][0] * v.y + m[2][0] * v.z,
            m[0][1] * v.x + m[1][1] * v.y + m[2][1] * v.z,
            m[0][2] * v.x + m[1][2] * v.y + m[2][2] * v.z
        };
    }

    Mat3 transpose() const {
        Mat3 r;
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                r.m[i][j] = m[j][i];
        return r;
    }

    static Mat3 from_axis_angle(const Vec3& axis, double angle_rad) {
        Vec3 u = axis.normalized();
        double c = std::cos(angle_rad);
        double s = std::sin(angle_rad);
        double omc = 1.0 - c;
        Mat3 r;
        r.m[0][0] = c + u.x * u.x * omc;
        r.m[0][1] = u.x * u.y * omc - u.z * s;
        r.m[0][2] = u.x * u.z * omc + u.y * s;
        r.m[1][0] = u.y * u.x * omc + u.z * s;
        r.m[1][1] = c + u.y * u.y * omc;
        r.m[1][2] = u.y * u.z * omc - u.x * s;
        r.m[2][0] = u.z * u.x * omc - u.y * s;
        r.m[2][1] = u.z * u.y * omc + u.x * s;
        r.m[2][2] = c + u.z * u.z * omc;
        return r;
    }
};

// Hamilton unit quaternion q = [w, x, y, z] representing rotation Body -> Inertial
struct Quat {
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    constexpr Quat() = default;
    constexpr Quat(double w_, double x_, double y_, double z_) : w(w_), x(x_), y(y_), z(z_) {}

    constexpr Quat operator*(const Quat& r) const {
        return {
            w * r.w - x * r.x - y * r.y - z * r.z,
            w * r.x + x * r.w + y * r.z - z * r.y,
            w * r.y - x * r.z + y * r.w + z * r.x,
            w * r.z + x * r.y - y * r.x + z * r.w
        };
    }

    constexpr Quat conjugate() const { return {w, -x, -y, -z}; }

    Quat normalized() const {
        double n = std::sqrt(w * w + x * x + y * y + z * z);
        if (n <= 0.0) return {1.0, 0.0, 0.0, 0.0};
        return {w / n, x / n, y / n, z / n};
    }

    // Rotate vector from Body frame to Inertial frame
    Vec3 rotate(const Vec3& v) const {
        Vec3 qv{x, y, z};
        Vec3 t = 2.0 * qv.cross(v);
        return v + w * t + qv.cross(t);
    }

    // Rotate vector from Inertial frame to Body frame (inverse rotation)
    Vec3 rotate_inv(const Vec3& v) const {
        return conjugate().rotate(v);
    }

    // Quaternion time derivative q_dot = 0.5 * q * [0, omega_b]
    Quat derivative(const Vec3& omega_b) const {
        Quat wq{0.0, omega_b.x, omega_b.y, omega_b.z};
        Quat dq = (*this) * wq;
        return {0.5 * dq.w, 0.5 * dq.x, 0.5 * dq.y, 0.5 * dq.z};
    }

    static Quat from_axis_angle(const Vec3& axis, double angle_rad) {
        Vec3 u = axis.normalized();
        double half = 0.5 * angle_rad;
        double s = std::sin(half);
        return {std::cos(half), u.x * s, u.y * s, u.z * s};
    }

    // Construct quaternion whose columns (Body +X, +Y, +Z in Inertial frame) are orthonormal basis vectors
    static Quat from_basis(const Vec3& bx, const Vec3& by, const Vec3& bz) {
        double m00 = bx.x, m01 = by.x, m02 = bz.x;
        double m10 = bx.y, m11 = by.y, m12 = bz.y;
        double m20 = bx.z, m21 = by.z, m22 = bz.z;
        double trace = m00 + m11 + m22;
        Quat q;
        if (trace > 0.0) {
            double s = std::sqrt(trace + 1.0) * 2.0;
            q.w = 0.25 * s;
            q.x = (m21 - m12) / s;
            q.y = (m02 - m20) / s;
            q.z = (m10 - m01) / s;
        } else if (m00 > m11 && m00 > m22) {
            double s = std::sqrt(1.0 + m00 - m11 - m22) * 2.0;
            q.w = (m21 - m12) / s;
            q.x = 0.25 * s;
            q.y = (m01 + m10) / s;
            q.z = (m02 + m20) / s;
        } else if (m11 > m22) {
            double s = std::sqrt(1.0 + m11 - m00 - m22) * 2.0;
            q.w = (m02 - m20) / s;
            q.x = (m01 + m10) / s;
            q.y = 0.25 * s;
            q.z = (m12 + m21) / s;
        } else {
            double s = std::sqrt(1.0 + m22 - m00 - m11) * 2.0;
            q.w = (m10 - m01) / s;
            q.x = (m02 + m20) / s;
            q.y = (m12 + m21) / s;
            q.z = 0.25 * s;
        }
        return q.normalized();
    }
};

} // namespace oberth
