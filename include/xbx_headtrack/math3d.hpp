#pragma once

#include <algorithm>
#include <array>
#include <cmath>

namespace xbx_headtrack {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;

struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

struct Mat3 {
    // Row-major 3x3 matrix
    double m[3][3] = {
        {1.0, 0.0, 0.0},
        {0.0, 1.0, 0.0},
        {0.0, 0.0, 1.0},
    };
};

inline Mat3 identity_mat3() {
    return Mat3{};
}

// OpenCV camera frame (+X right, +Y down, +Z forward toward pilot)
// -> Pilot / X-Plane frame (+X right, +Y up, +Z aft)
inline Mat3 cam_to_pilot_mat3() {
    Mat3 r{};
    r.m[0][0] = -1.0; r.m[0][1] =  0.0; r.m[0][2] = 0.0;
    r.m[1][0] =  0.0; r.m[1][1] = -1.0; r.m[1][2] = 0.0;
    r.m[2][0] =  0.0; r.m[2][1] =  0.0; r.m[2][2] = 1.0;
    return r;
}

inline Vec3 v_add(const Vec3& a, const Vec3& b) {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}

inline Vec3 v_sub(const Vec3& a, const Vec3& b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}

inline Vec3 v_scale(const Vec3& a, double s) {
    return {a.x * s, a.y * s, a.z * s};
}

inline double v_dot(const Vec3& a, const Vec3& b) {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline Vec3 v_cross(const Vec3& a, const Vec3& b) {
    return {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x,
    };
}

inline double v_norm(const Vec3& a) {
    return std::sqrt(a.x * a.x + a.y * a.y + a.z * a.z);
}

inline double v_dist(const Vec3& a, const Vec3& b) {
    return v_norm(v_sub(a, b));
}

inline bool v_unit(const Vec3& a, Vec3& out) {
    const double n = v_norm(a);
    if (n < 1e-15) return false;
    out = {a.x / n, a.y / n, a.z / n};
    return true;
}

inline Mat3 m_transpose(const Mat3& a) {
    Mat3 r{};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            r.m[i][j] = a.m[j][i];
    return r;
}

inline Mat3 m_mul(const Mat3& a, const Mat3& b) {
    Mat3 r{};
    for (int i = 0; i < 3; ++i) {
        for (int j = 0; j < 3; ++j) {
            r.m[i][j] = a.m[i][0] * b.m[0][j] +
                        a.m[i][1] * b.m[1][j] +
                        a.m[i][2] * b.m[2][j];
        }
    }
    return r;
}

inline Vec3 m_vec(const Mat3& a, const Vec3& v) {
    return {
        a.m[0][0] * v.x + a.m[0][1] * v.y + a.m[0][2] * v.z,
        a.m[1][0] * v.x + a.m[1][1] * v.y + a.m[1][2] * v.z,
        a.m[2][0] * v.x + a.m[2][1] * v.y + a.m[2][2] * v.z,
    };
}

inline double m_det(const Mat3& a) {
    Vec3 r0{a.m[0][0], a.m[0][1], a.m[0][2]};
    Vec3 r1{a.m[1][0], a.m[1][1], a.m[1][2]};
    Vec3 r2{a.m[2][0], a.m[2][1], a.m[2][2]};
    return v_dot(r0, v_cross(r1, r2));
}

inline Mat3 m_from_cols(const Vec3& c0, const Vec3& c1, const Vec3& c2) {
    Mat3 r{};
    r.m[0][0] = c0.x; r.m[0][1] = c1.x; r.m[0][2] = c2.x;
    r.m[1][0] = c0.y; r.m[1][1] = c1.y; r.m[1][2] = c2.y;
    r.m[2][0] = c0.z; r.m[2][1] = c1.z; r.m[2][2] = c2.z;
    return r;
}

inline Mat3 rot_x(double rad) {
    const double c = std::cos(rad), s = std::sin(rad);
    Mat3 r{};
    r.m[0][0] = 1.0; r.m[0][1] = 0.0; r.m[0][2] = 0.0;
    r.m[1][0] = 0.0; r.m[1][1] =   c; r.m[1][2] =  -s;
    r.m[2][0] = 0.0; r.m[2][1] =   s; r.m[2][2] =   c;
    return r;
}

inline Mat3 rot_y(double rad) {
    const double c = std::cos(rad), s = std::sin(rad);
    Mat3 r{};
    r.m[0][0] =   c; r.m[0][1] = 0.0; r.m[0][2] =   s;
    r.m[1][0] = 0.0; r.m[1][1] = 1.0; r.m[1][2] = 0.0;
    r.m[2][0] =  -s; r.m[2][1] = 0.0; r.m[2][2] =   c;
    return r;
}

inline Mat3 rot_z(double rad) {
    const double c = std::cos(rad), s = std::sin(rad);
    Mat3 r{};
    r.m[0][0] =   c; r.m[0][1] =  -s; r.m[0][2] = 0.0;
    r.m[1][0] =   s; r.m[1][1] =   c; r.m[1][2] = 0.0;
    r.m[2][0] = 0.0; r.m[2][1] = 0.0; r.m[2][2] = 1.0;
    return r;
}

// Build Pilot-frame rotation matrix R = Ry(-yaw) @ Rx(+pitch) @ Rz(-roll)
inline Mat3 euler_to_mat3(double yaw_deg, double pitch_deg, double roll_deg) {
    return m_mul(m_mul(rot_y(-yaw_deg * kDegToRad), rot_x(pitch_deg * kDegToRad)),
                 rot_z(-roll_deg * kDegToRad));
}

// Extract (yaw_deg, pitch_deg, roll_deg) from R = Ry(-yaw) @ Rx(+pitch) @ Rz(-roll)
inline void mat3_to_euler(const Mat3& r, double& yaw_deg, double& pitch_deg, double& roll_deg) {
    const double sp = std::clamp(-r.m[1][2], -1.0, 1.0);
    const double pitch = std::asin(sp);
    double yaw = 0.0;
    double roll = 0.0;
    if (std::fabs(std::cos(pitch)) > 1e-7) {
        yaw = std::atan2(-r.m[0][2], r.m[2][2]);
        roll = std::atan2(-r.m[1][0], r.m[1][1]);
    } else {
        yaw = std::atan2(r.m[2][0], r.m[0][0]);
        roll = 0.0;
    }
    yaw_deg = yaw * kRadToDeg;
    pitch_deg = pitch * kRadToDeg;
    roll_deg = roll * kRadToDeg;
}

inline double rotation_angle_deg(const Mat3& r1, const Mat3& r2) {
    const Mat3 rel = m_mul(m_transpose(r1), r2);
    const double tr = rel.m[0][0] + rel.m[1][1] + rel.m[2][2];
    const double cos_theta = std::clamp(0.5 * (tr - 1.0), -1.0, 1.0);
    return std::acos(cos_theta) * kRadToDeg;
}

inline double wrap_deg(double deg) {
    double r = std::fmod(deg + 180.0, 360.0);
    if (r < 0.0) r += 360.0;
    return r - 180.0;
}

}  // namespace xbx_headtrack
