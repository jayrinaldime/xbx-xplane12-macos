#include "xbx_headtrack/p3p_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <limits>

namespace xbx_headtrack {

namespace {

std::vector<double> poly_mul(const std::vector<double>& a, const std::vector<double>& b) {
    std::vector<double> out(a.size() + b.size() - 1, 0.0);
    for (size_t i = 0; i < a.size(); ++i)
        for (size_t j = 0; j < b.size(); ++j)
            out[i + j] += a[i] * b[j];
    return out;
}

std::vector<double> poly_add(const std::vector<double>& a, const std::vector<double>& b) {
    const size_t n = std::max(a.size(), b.size());
    std::vector<double> out(n, 0.0);
    for (size_t i = 0; i < a.size(); ++i) out[i] += a[i];
    for (size_t i = 0; i < b.size(); ++i) out[i] += b[i];
    return out;
}

std::complex<double> poly_eval(const std::vector<double>& c, std::complex<double> z) {
    std::complex<double> acc(0.0, 0.0);
    for (size_t i = c.size(); i-- > 0;) {
        acc = acc * z + c[i];
    }
    return acc;
}

std::vector<double> solve_real_positive_roots(std::vector<double> c) {
    while (c.size() > 1 && std::fabs(c.back()) < 1e-14) {
        c.pop_back();
    }
    const int deg = static_cast<int>(c.size()) - 1;
    if (deg <= 0) return {};
    if (deg == 1) {
        const double r = -c[0] / c[1];
        return (r > 1e-9) ? std::vector<double>{r} : std::vector<double>{};
    }
    if (deg == 2) {
        const double disc = c[1] * c[1] - 4.0 * c[2] * c[0];
        if (disc < -1e-10) return {};
        const double sq = std::sqrt(std::max(0.0, disc));
        std::vector<double> out;
        const double r1 = (-c[1] - sq) / (2.0 * c[2]);
        const double r2 = (-c[1] + sq) / (2.0 * c[2]);
        if (r1 > 1e-9) out.push_back(r1);
        if (r2 > 1e-9 && (out.empty() || std::fabs(r2 - r1) > 1e-7)) out.push_back(r2);
        return out;
    }

    const double lead = c.back();
    std::vector<double> monic(c.size());
    for (size_t i = 0; i < c.size(); ++i) monic[i] = c[i] / lead;

    double max_coeff = 0.0;
    for (size_t i = 0; i + 1 < monic.size(); ++i) {
        max_coeff = std::max(max_coeff, std::fabs(monic[i]));
    }
    const double radius = std::min(1.0 + max_coeff, 10.0);

    std::vector<std::complex<double>> z(deg);
    for (int k = 0; k < deg; ++k) {
        const double ang = 0.37 + 2.0 * kPi * k / static_cast<double>(deg);
        z[k] = std::complex<double>(radius * std::cos(ang), radius * std::sin(ang));
    }

    for (int iter = 0; iter < 120; ++iter) {
        double max_step = 0.0;
        for (int i = 0; i < deg; ++i) {
            const auto zi = z[i];
            std::complex<double> denom(1.0, 0.0);
            for (int j = 0; j < deg; ++j) {
                if (i == j) continue;
                auto diff = zi - z[j];
                if (std::abs(diff) < 1e-15) diff = std::complex<double>(1e-12, 1e-12);
                denom *= diff;
            }
            const auto step = poly_eval(monic, zi) / denom;
            z[i] = zi - step;
            max_step = std::max(max_step, std::abs(step));
        }
        if (max_step < 1e-13) break;
    }

    std::vector<double> deriv(deg);
    for (int k = 1; k <= deg; ++k) deriv[k - 1] = static_cast<double>(k) * monic[k];

    std::vector<double> roots_out;
    for (const auto& zk : z) {
        if (std::fabs(zk.imag()) < 1e-5 && zk.real() > 1e-7) {
            double x = zk.real();
            for (int n = 0; n < 6; ++n) {
                const double fx = poly_eval(monic, std::complex<double>(x, 0.0)).real();
                const double dfx = poly_eval(deriv, std::complex<double>(x, 0.0)).real();
                if (std::fabs(dfx) < 1e-15) break;
                x -= fx / dfx;
            }
            if (x > 1e-7 && std::fabs(poly_eval(monic, std::complex<double>(x, 0.0)).real()) < 1e-6) {
                bool dup = false;
                for (double prev : roots_out) {
                    if (std::fabs(x - prev) < 1e-6) {
                        dup = true;
                        break;
                    }
                }
                if (!dup) roots_out.push_back(x);
            }
        }
    }
    return roots_out;
}

bool solve_3x3(double a[3][3], const double b[3], double x[3]) {
    double m[3][4];
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) m[r][c] = a[r][c];
        m[r][3] = b[r];
    }
    for (int col = 0; col < 3; ++col) {
        int piv = col;
        for (int r = col + 1; r < 3; ++r) {
            if (std::fabs(m[r][col]) > std::fabs(m[piv][col])) piv = r;
        }
        if (std::fabs(m[piv][col]) < 1e-15) return false;
        if (piv != col) {
            for (int k = 0; k < 4; ++k) std::swap(m[col][k], m[piv][k]);
        }
        const double diag = m[col][col];
        for (int r = col + 1; r < 3; ++r) {
            const double factor = m[r][col] / diag;
            for (int k = col; k < 4; ++k) m[r][k] -= factor * m[col][k];
        }
    }
    for (int r = 2; r >= 0; --r) {
        double s = m[r][3];
        for (int k = r + 1; k < 3; ++k) s -= m[r][k] * x[k];
        x[r] = s / m[r][r];
    }
    return true;
}

void refine_depths(double& s0, double& s1, double& s2,
                   double a2, double b2, double c2,
                   double cos_a, double cos_b, double cos_g) {
    for (int iter = 0; iter < 4; ++iter) {
        const double f1 = s1 * s1 + s2 * s2 - 2.0 * s1 * s2 * cos_a - a2;
        const double f2 = s0 * s0 + s2 * s2 - 2.0 * s0 * s2 * cos_b - b2;
        const double f3 = s0 * s0 + s1 * s1 - 2.0 * s0 * s1 * cos_g - c2;
        if (std::max({std::fabs(f1), std::fabs(f2), std::fabs(f3)}) < 1e-10) break;
        double jac[3][3] = {
            {0.0, 2.0 * (s1 - s2 * cos_a), 2.0 * (s2 - s1 * cos_a)},
            {2.0 * (s0 - s2 * cos_b), 0.0, 2.0 * (s2 - s0 * cos_b)},
            {2.0 * (s0 - s1 * cos_g), 2.0 * (s1 - s0 * cos_g), 0.0},
        };
        const double rhs[3] = {-f1, -f2, -f3};
        double delta[3] = {0.0, 0.0, 0.0};
        if (!solve_3x3(jac, rhs, delta)) break;
        const double ns0 = s0 + delta[0];
        const double ns1 = s1 + delta[1];
        const double ns2 = s2 + delta[2];
        if (ns0 <= 0.0 || ns1 <= 0.0 || ns2 <= 0.0) break;
        s0 = ns0; s1 = ns1; s2 = ns2;
    }
}

bool align_triangle_rigid(const std::array<Vec3, 3>& model_pts,
                          const std::array<Vec3, 3>& cam_pts,
                          Mat3& r_cam, Vec3& t_cam) {
    Vec3 e1, e3, n1, n3;
    if (!v_unit(v_sub(model_pts[1], model_pts[0]), e1)) return false;
    if (!v_unit(v_cross(v_sub(model_pts[1], model_pts[0]), v_sub(model_pts[2], model_pts[0])), e3))
        return false;
    const Vec3 e2 = v_cross(e3, e1);
    const Mat3 m_model = m_from_cols(e1, e2, e3);

    if (!v_unit(v_sub(cam_pts[1], cam_pts[0]), n1)) return false;
    if (!v_unit(v_cross(v_sub(cam_pts[1], cam_pts[0]), v_sub(cam_pts[2], cam_pts[0])), n3))
        return false;
    const Vec3 n2 = v_cross(n3, n1);
    const Mat3 m_cam = m_from_cols(n1, n2, n3);

    r_cam = m_mul(m_cam, m_transpose(m_model));
    const Vec3 p_bar = v_scale(v_add(v_add(model_pts[0], model_pts[1]), model_pts[2]), 1.0 / 3.0);
    const Vec3 q_bar = v_scale(v_add(v_add(cam_pts[0], cam_pts[1]), cam_pts[2]), 1.0 / 3.0);
    t_cam = v_sub(q_bar, m_vec(r_cam, p_bar));
    return true;
}

double blob_dist_sq(double u1, double v1, double u2, double v2) {
    const double du = u1 - u2;
    const double dv = v1 - v2;
    return du * du + dv * dv;
}

}  // namespace

std::vector<P3PSolution> solve_p3p(
    const std::array<Vec3, 3>& model_pts,
    const std::array<Vec3, 3>& unit_rays_cam,
    double max_dist_err_mm) {
    Vec3 f0, f1, f2;
    if (!v_unit(unit_rays_cam[0], f0) ||
        !v_unit(unit_rays_cam[1], f1) ||
        !v_unit(unit_rays_cam[2], f2)) {
        return {};
    }

    const double a = v_dist(model_pts[1], model_pts[2]);
    const double b = v_dist(model_pts[0], model_pts[2]);
    const double c = v_dist(model_pts[0], model_pts[1]);
    if (std::min({a, b, c}) < 1e-6) return {};

    const double a2 = a * a, b2 = b * b, c2 = c * c;
    const double cos_a = std::clamp(v_dot(f1, f2), -1.0, 1.0);
    const double cos_b = std::clamp(v_dot(f0, f2), -1.0, 1.0);
    const double cos_g = std::clamp(v_dot(f0, f1), -1.0, 1.0);

    const double k1 = a2 / b2;
    const double k2 = c2 / b2;
    const double p = k1 - k2;

    const std::vector<double> poly_n = {-(1.0 + p), 2.0 * p * cos_b, 1.0 - p};
    const std::vector<double> poly_d = {-2.0 * cos_g, 2.0 * cos_a};
    const std::vector<double> poly_m = {1.0 - k2, 2.0 * k2 * cos_b, -k2};

    const auto t1 = poly_mul(poly_n, poly_n);
    auto t2 = poly_mul(poly_n, poly_d);
    for (double& x : t2) x *= -2.0 * cos_g;
    const auto t3 = poly_mul(poly_m, poly_mul(poly_d, poly_d));
    const auto quartic = poly_add(poly_add(t1, t2), t3);

    const auto v_roots = solve_real_positive_roots(quartic);

    std::vector<std::pair<double, double>> uv_candidates;
    for (double v : v_roots) {
        const double denom = poly_d[0] + poly_d[1] * v;
        if (std::fabs(denom) > 1e-10) {
            const double num = poly_n[0] + poly_n[1] * v + poly_n[2] * v * v;
            const double u = num / denom;
            if (u > 1e-7) uv_candidates.emplace_back(u, v);
        }
    }

    if (std::fabs(cos_a) > 1e-9) {
        const double v_deg = cos_g / cos_a;
        const double n_deg = poly_n[0] + poly_n[1] * v_deg + poly_n[2] * v_deg * v_deg;
        if (v_deg > 1e-7 && std::fabs(n_deg) < 1e-7) {
            const double c_term = 1.0 - k2 + 2.0 * k2 * cos_b * v_deg - k2 * v_deg * v_deg;
            const double disc = cos_g * cos_g - c_term;
            if (disc >= -1e-10) {
                const double sq = std::sqrt(std::max(0.0, disc));
                if (cos_g - sq > 1e-7) uv_candidates.emplace_back(cos_g - sq, v_deg);
                if (cos_g + sq > 1e-7) uv_candidates.emplace_back(cos_g + sq, v_deg);
            }
        }
    }

    std::vector<P3PSolution> solutions;
    for (const auto& [u, v] : uv_candidates) {
        const double denom_s0 = 1.0 + v * v - 2.0 * v * cos_b;
        if (denom_s0 <= 1e-12) continue;
        double s0 = std::sqrt(b2 / denom_s0);
        double s1 = u * s0;
        double s2 = v * s0;
        refine_depths(s0, s1, s2, a2, b2, c2, cos_a, cos_b, cos_g);

        const Vec3 q0 = v_scale(f0, s0);
        const Vec3 q1 = v_scale(f1, s1);
        const Vec3 q2 = v_scale(f2, s2);

        const double err = std::max({
            std::fabs(v_dist(q1, q2) - a),
            std::fabs(v_dist(q0, q2) - b),
            std::fabs(v_dist(q0, q1) - c),
        });
        if (err > max_dist_err_mm) continue;

        bool dup = false;
        for (const auto& ex : solutions) {
            if (std::max({std::fabs(s0 - ex.depths_mm[0]),
                          std::fabs(s1 - ex.depths_mm[1]),
                          std::fabs(s2 - ex.depths_mm[2])}) < 1e-2) {
                dup = true;
                break;
            }
        }
        if (dup) continue;

        if (v_norm(v_cross(v_sub(q1, q0), v_sub(q2, q0))) < 1e-6) continue;

        Mat3 r_cam{};
        Vec3 t_cam{};
        if (!align_triangle_rigid(model_pts, {{q0, q1, q2}}, r_cam, t_cam)) continue;
        if (m_det(r_cam) < 0.99) continue;

        P3PSolution sol{};
        sol.r_cam = r_cam;
        sol.t_cam = t_cam;
        sol.depths_mm = {s0, s1, s2};
        sol.max_distance_err_mm = err;
        solutions.push_back(sol);
    }

    return solutions;
}

// --- OneEuroScalar & OneEuro6DoF ---

OneEuroScalar::OneEuroScalar(double min_cutoff_hz, double beta, double d_cutoff_hz, bool is_angle_deg)
    : min_cutoff_hz_(min_cutoff_hz),
      beta_(beta),
      d_cutoff_hz_(d_cutoff_hz),
      is_angle_deg_(is_angle_deg) {}

double OneEuroScalar::smoothing_alpha(double cutoff_hz, double dt) {
    const double tau = 1.0 / (2.0 * kPi * std::max(cutoff_hz, 1e-6));
    return 1.0 / (1.0 + tau / std::max(dt, 1e-6));
}

void OneEuroScalar::reset() {
    initialized_ = false;
    x_prev_ = 0.0;
    dx_prev_ = 0.0;
}

void OneEuroScalar::reset(double value) {
    initialized_ = true;
    x_prev_ = value;
    dx_prev_ = 0.0;
}

double OneEuroScalar::update(double x, double dt) {
    if (!initialized_ || dt <= 0.0) {
        initialized_ = true;
        x_prev_ = x;
        dx_prev_ = 0.0;
        return x;
    }
    const double diff = is_angle_deg_ ? wrap_deg(x - x_prev_) : (x - x_prev_);
    const double dx = diff / dt;

    const double a_d = smoothing_alpha(d_cutoff_hz_, dt);
    const double dx_hat = a_d * dx + (1.0 - a_d) * dx_prev_;

    const double cutoff = min_cutoff_hz_ + beta_ * std::fabs(dx_hat);
    const double a = smoothing_alpha(cutoff, dt);
    double x_hat = x_prev_ + a * diff;
    if (is_angle_deg_) x_hat = wrap_deg(x_hat);

    x_prev_ = x_hat;
    dx_prev_ = dx_hat;
    return x_hat;
}

OneEuro6DoF::OneEuro6DoF(const OneEuroConfig& cfg) {
    configure(cfg);
}

void OneEuro6DoF::configure(const OneEuroConfig& cfg) {
    yaw_ = OneEuroScalar(cfg.rot_min_cutoff_hz, cfg.rot_beta, cfg.rot_d_cutoff_hz, true);
    pitch_ = OneEuroScalar(cfg.rot_min_cutoff_hz, cfg.rot_beta, cfg.rot_d_cutoff_hz, true);
    roll_ = OneEuroScalar(cfg.rot_min_cutoff_hz, cfg.rot_beta, cfg.rot_d_cutoff_hz, true);
    x_ = OneEuroScalar(cfg.pos_min_cutoff_hz, cfg.pos_beta, cfg.pos_d_cutoff_hz, false);
    y_ = OneEuroScalar(cfg.pos_min_cutoff_hz, cfg.pos_beta, cfg.pos_d_cutoff_hz, false);
    z_ = OneEuroScalar(cfg.pos_min_cutoff_hz, cfg.pos_beta, cfg.pos_d_cutoff_hz, false);
}

void OneEuro6DoF::reset() {
    yaw_.reset(); pitch_.reset(); roll_.reset();
    x_.reset(); y_.reset(); z_.reset();
}

void OneEuro6DoF::reset(double yaw, double pitch, double roll, double x, double y, double z) {
    yaw_.reset(yaw); pitch_.reset(pitch); roll_.reset(roll);
    x_.reset(x); y_.reset(y); z_.reset(z);
}

void OneEuro6DoF::update(double& yaw, double& pitch, double& roll,
                         double& x, double& y, double& z, double dt) {
    yaw = yaw_.update(yaw, dt);
    pitch = pitch_.update(pitch, dt);
    roll = roll_.update(roll, dt);
    x = x_.update(x, dt);
    y = y_.update(y, dt);
    z = z_.update(z, dt);
}

// --- HeadTracker6DoF ---

HeadTracker6DoF::HeadTracker6DoF(const CameraIntrinsics& cam, const ClipModel& clip)
    : camera_(cam),
      clip_(clip),
      cold_start_ref_r_(euler_to_mat3(0.0, 45.0, 0.0)),
      pivot_offset_mm_(clip.pivot_offset_mm) {}

void HeadTracker6DoF::reset() {
    has_last_pose_ = false;
    neutral_r_.reset();
    neutral_t_.reset();
}

void HeadTracker6DoF::set_neutral_reference(const std::optional<Mat3>& r_neutral,
                                            const std::optional<Vec3>& t_neutral,
                                            const Vec3& pivot_offset_mm) {
    neutral_r_ = r_neutral;
    neutral_t_ = t_neutral;
    pivot_offset_mm_ = pivot_offset_mm;
}

std::array<Blob2D, 3> HeadTracker6DoF::label_triplet_cold_start(const std::array<Blob2D, 3>& sel) const {
    int top_idx = 0;
    for (int i = 1; i < 3; ++i) {
        const double vi = camera_.flip_y ? -sel[i].v : sel[i].v;
        const double vt = camera_.flip_y ? -sel[top_idx].v : sel[top_idx].v;
        if (vi < vt) top_idx = i;
    }
    Blob2D rem[2];
    int k = 0;
    for (int i = 0; i < 3; ++i) {
        if (i != top_idx) rem[k++] = sel[i];
    }
    if (camera_.flip_x) {
        if (rem[1].u < rem[0].u) std::swap(rem[0], rem[1]);
    } else {
        if (rem[1].u > rem[0].u) std::swap(rem[0], rem[1]);
    }
    return {{sel[top_idx], rem[0], rem[1]}};
}

std::optional<std::array<Blob2D, 3>> HeadTracker6DoF::associate_cold_start(
    const std::vector<Blob2D>& blobs) const {
    if (blobs.size() < 3) return std::nullopt;
    if (blobs.size() == 3) {
        return label_triplet_cold_start({{blobs[0], blobs[1], blobs[2]}});
    }

    std::vector<Blob2D> pool = blobs;
    std::sort(pool.begin(), pool.end(),
              [](const Blob2D& a, const Blob2D& b) { return a.area > b.area; });
    if (pool.size() > 8) pool.resize(8);

    double best_cost = std::numeric_limits<double>::infinity();
    std::optional<std::array<Blob2D, 3>> best_triplet;

    const size_t n = pool.size();
    for (size_t i = 0; i < n; ++i) {
        for (size_t j = i + 1; j < n; ++j) {
            for (size_t k = j + 1; k < n; ++k) {
                const auto assigned = label_triplet_cold_start({{pool[i], pool[j], pool[k]}});
                Vec3 r0, r1, r2;
                if (!camera_.unproject_ray_cam(assigned[0].u, assigned[0].v, r0) ||
                    !camera_.unproject_ray_cam(assigned[1].u, assigned[1].v, r1) ||
                    !camera_.unproject_ray_cam(assigned[2].u, assigned[2].v, r2)) {
                    continue;
                }
                const auto raw_sols = solve_p3p(clip_.points_mm, {{r0, r1, r2}});
                if (raw_sols.empty()) continue;

                std::vector<Pose6DoF> cands;
                cands.reserve(raw_sols.size());
                for (const auto& s : raw_sols) {
                    cands.push_back(to_pilot_pose(s, assigned, static_cast<int>(raw_sols.size())));
                }
                const auto best = select_best_candidate(cands, nullptr);
                if (!best.has_value()) continue;

                const double cost = rotation_angle_deg(cold_start_ref_r_, best->r_pilot) +
                                    0.015 * std::fabs(best->z_mm - 650.0) +
                                    5.0 * best->reproj_err_px;
                if (cost < best_cost) {
                    best_cost = cost;
                    best_triplet = assigned;
                }
            }
        }
    }

    if (best_triplet.has_value()) return best_triplet;
    return label_triplet_cold_start({{pool[0], pool[1], pool[2]}});
}

std::optional<std::array<Blob2D, 3>> HeadTracker6DoF::associate_from_previous(
    const std::vector<Blob2D>& blobs, const Pose6DoF& prev) const {
    if (blobs.size() < 3) return std::nullopt;
    const auto world_pts = clip_.transform_points(prev.r_pilot, prev.t_pilot);
    double pred_u[3], pred_v[3];
    for (int i = 0; i < 3; ++i) {
        if (!camera_.project_pilot_point(world_pts[i], pred_u[i], pred_v[i])) {
            return std::nullopt;
        }
    }

    std::vector<Blob2D> scored = blobs;
    if (scored.size() > 8) {
        std::sort(scored.begin(), scored.end(), [&](const Blob2D& a, const Blob2D& b) {
            const double da = std::min({blob_dist_sq(a.u, a.v, pred_u[0], pred_v[0]),
                                        blob_dist_sq(a.u, a.v, pred_u[1], pred_v[1]),
                                        blob_dist_sq(a.u, a.v, pred_u[2], pred_v[2])});
            const double db = std::min({blob_dist_sq(b.u, b.v, pred_u[0], pred_v[0]),
                                        blob_dist_sq(b.u, b.v, pred_u[1], pred_v[1]),
                                        blob_dist_sq(b.u, b.v, pred_u[2], pred_v[2])});
            return da < db;
        });
        scored.resize(8);
    }

    const double max_sq = max_match_px_ * max_match_px_;
    double best_cost = std::numeric_limits<double>::infinity();
    std::optional<std::array<Blob2D, 3>> best_triplet;

    const size_t n = scored.size();
    for (size_t i = 0; i < n; ++i) {
        const double d0 = blob_dist_sq(scored[i].u, scored[i].v, pred_u[0], pred_v[0]);
        if (d0 > max_sq) continue;
        for (size_t j = 0; j < n; ++j) {
            if (j == i) continue;
            const double d1 = blob_dist_sq(scored[j].u, scored[j].v, pred_u[1], pred_v[1]);
            if (d1 > max_sq) continue;
            for (size_t k = 0; k < n; ++k) {
                if (k == i || k == j) continue;
                const double d2 = blob_dist_sq(scored[k].u, scored[k].v, pred_u[2], pred_v[2]);
                if (d2 > max_sq) continue;
                const double cost = d0 + d1 + d2;
                if (cost < best_cost) {
                    best_cost = cost;
                    best_triplet = std::array<Blob2D, 3>{{scored[i], scored[j], scored[k]}};
                }
            }
        }
    }

    return best_triplet;
}

Pose6DoF HeadTracker6DoF::to_pilot_pose(const P3PSolution& sol,
                                        const std::array<Blob2D, 3>& assigned,
                                        int num_candidates) const {
    const Mat3 r_c2p = cam_to_pilot_mat3();
    Pose6DoF p{};
    p.r_pilot = m_mul(r_c2p, sol.r_cam);
    p.t_pilot = m_vec(r_c2p, sol.t_cam);
    mat3_to_euler(p.r_pilot, p.yaw_deg, p.pitch_deg, p.roll_deg);
    p.x_mm = p.t_pilot.x;
    p.y_mm = p.t_pilot.y;
    p.z_mm = p.t_pilot.z;
    p.num_candidates = num_candidates;

    const auto world_pts = clip_.transform_points(p.r_pilot, p.t_pilot);
    double sum_sq = 0.0;
    for (int i = 0; i < 3; ++i) {
        double pu = 0.0, pv = 0.0;
        if (camera_.project_pilot_point(world_pts[i], pu, pv)) {
            sum_sq += blob_dist_sq(pu, pv, assigned[i].u, assigned[i].v);
        } else {
            sum_sq += 1e6;
        }
    }
    p.reproj_err_px = std::sqrt(sum_sq / 3.0);
    return p;
}

std::optional<Pose6DoF> HeadTracker6DoF::select_best_candidate(
    const std::vector<Pose6DoF>& candidates, const Pose6DoF* prev_pose) const {
    std::vector<const Pose6DoF*> plausible;
    for (const auto& c : candidates) {
        if (c.z_mm >= min_depth_mm_ && c.z_mm <= max_depth_mm_) {
            plausible.push_back(&c);
        }
    }
    if (plausible.empty()) return std::nullopt;

    const Mat3 ref_r = neutral_r_.has_value() ? *neutral_r_ : cold_start_ref_r_;

    auto neck_delta = [&](const Pose6DoF& pose, Vec3& out) -> bool {
        if (!neutral_r_.has_value() || !neutral_t_.has_value()) return false;
        const Mat3 r_head = m_mul(pose.r_pilot, m_transpose(*neutral_r_));
        const Vec3 dt_clip = v_sub(pose.t_pilot, *neutral_t_);
        out = v_add(dt_clip, v_sub(m_vec(r_head, pivot_offset_mm_), pivot_offset_mm_));
        return true;
    };

    auto envelope_penalty = [&](const Pose6DoF& c) -> double {
        if (!neutral_r_.has_value()) return 0.0;
        double hy = 0.0, hp = 0.0, hr = 0.0;
        mat3_to_euler(m_mul(c.r_pilot, m_transpose(*neutral_r_)), hy, hp, hr);
        if (std::fabs(hy) > 95.0 || std::fabs(hp) > 72.0 || std::fabs(hr) > 65.0) {
            return 5000.0;
        }
        return 0.0;
    };

    const Pose6DoF* best = plausible[0];
    double best_cost = std::numeric_limits<double>::infinity();

    if (prev_pose != nullptr) {
        Vec3 prev_neck{};
        const bool has_prev_neck = neck_delta(*prev_pose, prev_neck);
        for (const Pose6DoF* c : plausible) {
            double cost = rotation_angle_deg(prev_pose->r_pilot, c->r_pilot) * 3.0 +
                          v_dist(prev_pose->t_pilot, c->t_pilot) +
                          envelope_penalty(*c);
            if (has_prev_neck) {
                Vec3 cand_neck{};
                if (neck_delta(*c, cand_neck)) {
                    cost += 1.5 * v_dist(prev_neck, cand_neck);
                }
            }
            if (cost < best_cost) {
                best_cost = cost;
                best = c;
            }
        }
        return *best;
    }

    for (const Pose6DoF* c : plausible) {
        const double cost = rotation_angle_deg(ref_r, c->r_pilot) +
                            0.01 * std::fabs(c->z_mm - 650.0) +
                            envelope_penalty(*c);
        if (cost < best_cost) {
            best_cost = cost;
            best = c;
        }
    }
    return *best;
}

std::optional<Pose6DoF> HeadTracker6DoF::update(const std::vector<Blob2D>& blobs) {
    if (blobs.size() < 3) return std::nullopt;

    std::optional<std::array<Blob2D, 3>> assigned;
    if (has_last_pose_) {
        assigned = associate_from_previous(blobs, last_pose_);
    }

    bool used_cold_start = false;
    if (!assigned.has_value()) {
        assigned = associate_cold_start(blobs);
        used_cold_start = true;
    }
    if (!assigned.has_value()) return std::nullopt;

    Vec3 r0, r1, r2;
    if (!camera_.unproject_ray_cam((*assigned)[0].u, (*assigned)[0].v, r0) ||
        !camera_.unproject_ray_cam((*assigned)[1].u, (*assigned)[1].v, r1) ||
        !camera_.unproject_ray_cam((*assigned)[2].u, (*assigned)[2].v, r2)) {
        return std::nullopt;
    }

    const auto raw_sols = solve_p3p(clip_.points_mm, {{r0, r1, r2}});
    if (raw_sols.empty()) return std::nullopt;

    std::vector<Pose6DoF> cands;
    cands.reserve(raw_sols.size());
    for (const auto& s : raw_sols) {
        cands.push_back(to_pilot_pose(s, *assigned, static_cast<int>(raw_sols.size())));
    }

    const Pose6DoF* ref_pose = (used_cold_start || !has_last_pose_) ? nullptr : &last_pose_;
    const auto best = select_best_candidate(cands, ref_pose);
    if (best.has_value()) {
        last_pose_ = *best;
        has_last_pose_ = true;
    }
    return best;
}

// --- HeadTrackingPipeline ---

HeadTrackingPipeline::HeadTrackingPipeline(const CameraIntrinsics& cam, const ClipModel& clip)
    : camera_(cam),
      clip_(clip),
      tracker_(cam, clip),
      pivot_offset_mm_(clip.pivot_offset_mm) {}

void HeadTrackingPipeline::reset() {
    tracker_.reset();
    filter_.reset();
    has_neutral_ = false;
    has_last_world_ = false;
    has_last_output_ = false;
    occluded_frames_ = 0;
    accum_occluded_dt_ = 0.0;
    needs_reacquire_ = false;
    reacquire_sec_ = 0.0;
}

bool HeadTrackingPipeline::recenter() {
    if (!has_last_world_) return false;
    neutral_r_ = last_world_r_;
    neutral_t_ = last_world_t_;
    has_neutral_ = true;
    tracker_.set_neutral_reference(neutral_r_, neutral_t_, pivot_offset_mm_);
    needs_reacquire_ = false;
    reacquire_sec_ = 0.0;
    occluded_frames_ = 0;
    accum_occluded_dt_ = 0.0;
    filter_.reset(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);

    last_output_ = HeadPose6DoFOutput{};
    last_output_.tracking_valid = true;
    has_last_output_ = true;
    return true;
}

void HeadTrackingPipeline::apply_recenter_and_pivot(
    const Mat3& r_world, const Vec3& t_world,
    double& yaw, double& pitch, double& roll,
    double& tx, double& ty, double& tz) const {
    const Mat3 r0 = has_neutral_ ? neutral_r_ : identity_mat3();
    const Vec3 t0 = has_neutral_ ? neutral_t_ : Vec3{};

    const Mat3 r_head = m_mul(r_world, m_transpose(r0));
    mat3_to_euler(r_head, yaw, pitch, roll);

    const Vec3 dt_clip = v_sub(t_world, t0);
    const Vec3 pivot_comp = v_sub(m_vec(r_head, pivot_offset_mm_), pivot_offset_mm_);
    const Vec3 dt_neck = v_add(dt_clip, pivot_comp);
    tx = dt_neck.x;
    ty = dt_neck.y;
    tz = dt_neck.z;
}

std::optional<HeadPose6DoFOutput> HeadTrackingPipeline::update(
    const std::vector<Blob2D>& blobs, double dt, bool auto_center_first_frame) {
    if (dt <= 0.0) dt = 1.0 / camera_.frame_rate_hz;

    auto pose = tracker_.update(blobs);
    if (pose.has_value() && pose->reproj_err_px > max_reproj_err_px_) {
        pose.reset();
    }

    if (!pose.has_value()) {
        occluded_frames_++;
        accum_occluded_dt_ += dt;
        if (has_last_output_ && reacquire_confirm_sec_ > 0.0) {
            needs_reacquire_ = true;
            reacquire_sec_ = 0.0;
        }
        if (accum_occluded_dt_ > 0.5) {
            tracker_.clear_last_pose();
        }
        if (has_last_output_) {
            // D-013: Hold last valid pose indefinitely while tracking is lost.
            HeadPose6DoFOutput held = last_output_;
            held.tracking_valid = false;
            held.reacquiring = false;
            held.occluded_frames = occluded_frames_;
            return held;
        }
        return std::nullopt;
    }

    double effective_dt = dt + accum_occluded_dt_;
    occluded_frames_ = 0;
    accum_occluded_dt_ = 0.0;

    last_world_r_ = pose->r_pilot;
    last_world_t_ = pose->t_pilot;
    has_last_world_ = true;

    if (auto_center_first_frame && !has_neutral_) {
        recenter();
        return last_output_;
    }

    double yaw = 0.0, pitch = 0.0, roll = 0.0;
    double tx = 0.0, ty = 0.0, tz = 0.0;
    apply_recenter_and_pivot(last_world_r_, last_world_t_, yaw, pitch, roll, tx, ty, tz);

    if (needs_reacquire_ && has_last_output_ && reacquire_confirm_sec_ > 0.0) {
        reacquire_sec_ += dt;
        if (reacquire_sec_ < reacquire_confirm_sec_) {
            HeadPose6DoFOutput held = last_output_;
            held.tracking_valid = false;
            held.reacquiring = true;
            held.occluded_frames = 0;
            return held;
        }
        needs_reacquire_ = false;
        reacquire_sec_ = 0.0;
        filter_.reset(yaw, pitch, roll, tx, ty, tz);
        effective_dt = dt;
    }

    if (enable_smoothing_) {
        filter_.update(yaw, pitch, roll, tx, ty, tz, effective_dt);
    }

    if (rotation_only_3dof_) {
        tx = 0.0; ty = 0.0; tz = 0.0;
    }

    HeadPose6DoFOutput out{};
    out.yaw_deg = yaw;
    out.pitch_deg = pitch;
    out.roll_deg = roll;
    out.x_mm = tx;
    out.y_mm = ty;
    out.z_mm = tz;
    out.tracking_valid = true;
    out.reacquiring = false;
    out.occluded_frames = 0;
    last_output_ = out;
    has_last_output_ = true;
    return out;
}

}  // namespace xbx_headtrack
