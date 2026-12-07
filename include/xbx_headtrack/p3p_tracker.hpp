#pragma once

#include "xbx_headtrack/math3d.hpp"

#include <array>
#include <optional>
#include <vector>

namespace xbx_headtrack {

struct Blob2D {
    double u = 0.0;
    double v = 0.0;
    double area = 0.0;
};

struct CameraIntrinsics {
    double width_px = 640.0;
    double height_px = 480.0;
    double cx_px = 320.0;
    double cy_px = 240.0;
    double fx_px = 665.0;
    double fy_px = 665.0;
    double frame_rate_hz = 120.0;
    bool flip_x = false;
    bool flip_y = false;

    bool unproject_ray_cam(double u, double v, Vec3& out_ray) const {
        const double du = flip_x ? (cx_px - u) : (u - cx_px);
        const double dv = flip_y ? (cy_px - v) : (v - cy_px);
        return v_unit({du / fx_px, dv / fy_px, 1.0}, out_ray);
    }

    bool project_pilot_point(const Vec3& pt_pilot, double& out_u, double& out_v) const {
        const Vec3 pt_cam = m_vec(cam_to_pilot_mat3(), pt_pilot);
        if (pt_cam.z <= 1e-6) return false;
        const double xn = pt_cam.x / pt_cam.z;
        const double yn = pt_cam.y / pt_cam.z;
        out_u = flip_x ? (cx_px - fx_px * xn) : (cx_px + fx_px * xn);
        out_v = flip_y ? (cy_px - fy_px * yn) : (cy_px + fy_px * yn);
        return true;
    }
};

struct ClipModel {
    // Default passive TrackClip (top, left_pilot, right_pilot) in mm
    std::array<Vec3, 3> points_mm = {{
        {0.0, 110.7082, 0.0},
        {-34.8105, 0.0, 0.0},
        {34.8105, 0.0, 0.0},
    }};
    Vec3 pivot_offset_mm = {0.0, -120.0, 160.0};

    std::array<Vec3, 3> transform_points(const Mat3& r_pilot, const Vec3& t_pilot) const {
        return {{
            v_add(m_vec(r_pilot, points_mm[0]), t_pilot),
            v_add(m_vec(r_pilot, points_mm[1]), t_pilot),
            v_add(m_vec(r_pilot, points_mm[2]), t_pilot),
        }};
    }
};

struct P3PSolution {
    Mat3 r_cam{};
    Vec3 t_cam{};
    std::array<double, 3> depths_mm = {0.0, 0.0, 0.0};
    double max_distance_err_mm = 0.0;
};

std::vector<P3PSolution> solve_p3p(
    const std::array<Vec3, 3>& model_pts,
    const std::array<Vec3, 3>& unit_rays_cam,
    double max_dist_err_mm = 1e-4);

struct Pose6DoF {
    double yaw_deg = 0.0;
    double pitch_deg = 0.0;
    double roll_deg = 0.0;
    double x_mm = 0.0;
    double y_mm = 0.0;
    double z_mm = 0.0;
    Mat3 r_pilot{};
    Vec3 t_pilot{};
    double reproj_err_px = 0.0;
    int num_candidates = 0;
};

struct OneEuroConfig {
    double rot_min_cutoff_hz = 1.2;
    double rot_beta = 0.08;
    double rot_d_cutoff_hz = 1.0;
    double pos_min_cutoff_hz = 1.5;
    double pos_beta = 0.03;
    double pos_d_cutoff_hz = 1.0;
};

class OneEuroScalar {
public:
    OneEuroScalar(double min_cutoff_hz = 1.2,
                  double beta = 0.08,
                  double d_cutoff_hz = 1.0,
                  bool is_angle_deg = false);

    void reset();
    void reset(double value);
    double update(double x, double dt);

private:
    static double smoothing_alpha(double cutoff_hz, double dt);

    double min_cutoff_hz_;
    double beta_;
    double d_cutoff_hz_;
    bool is_angle_deg_;
    bool initialized_ = false;
    double x_prev_ = 0.0;
    double dx_prev_ = 0.0;
};

class OneEuro6DoF {
public:
    explicit OneEuro6DoF(const OneEuroConfig& cfg = OneEuroConfig{});

    void configure(const OneEuroConfig& cfg);
    void reset();
    void reset(double yaw, double pitch, double roll, double x, double y, double z);
    void update(double& yaw, double& pitch, double& roll,
                double& x, double& y, double& z, double dt);

private:
    OneEuroScalar yaw_;
    OneEuroScalar pitch_;
    OneEuroScalar roll_;
    OneEuroScalar x_;
    OneEuroScalar y_;
    OneEuroScalar z_;
};

class HeadTracker6DoF {
public:
    explicit HeadTracker6DoF(const CameraIntrinsics& cam = CameraIntrinsics{},
                             const ClipModel& clip = ClipModel{});

    void reset();
    void clear_last_pose() { has_last_pose_ = false; }
    void set_neutral_reference(const std::optional<Mat3>& r_neutral,
                               const std::optional<Vec3>& t_neutral,
                               const Vec3& pivot_offset_mm);

    std::optional<Pose6DoF> update(const std::vector<Blob2D>& blobs);

private:
    std::array<Blob2D, 3> label_triplet_cold_start(const std::array<Blob2D, 3>& sel) const;
    std::optional<std::array<Blob2D, 3>> associate_cold_start(const std::vector<Blob2D>& blobs) const;
    std::optional<std::array<Blob2D, 3>> associate_from_previous(const std::vector<Blob2D>& blobs,
                                                                 const Pose6DoF& prev) const;
    Pose6DoF to_pilot_pose(const P3PSolution& sol,
                           const std::array<Blob2D, 3>& assigned,
                           int num_candidates) const;
    std::optional<Pose6DoF> select_best_candidate(const std::vector<Pose6DoF>& candidates,
                                                  const Pose6DoF* prev_pose) const;

    CameraIntrinsics camera_;
    ClipModel clip_;
    double min_depth_mm_ = 150.0;
    double max_depth_mm_ = 2500.0;
    double max_match_px_ = 80.0;
    Mat3 cold_start_ref_r_;

    bool has_last_pose_ = false;
    Pose6DoF last_pose_{};
    std::optional<Mat3> neutral_r_;
    std::optional<Vec3> neutral_t_;
    Vec3 pivot_offset_mm_;
};

struct HeadPose6DoFOutput {
    double yaw_deg = 0.0;
    double pitch_deg = 0.0;
    double roll_deg = 0.0;
    double x_mm = 0.0;
    double y_mm = 0.0;
    double z_mm = 0.0;
    bool tracking_valid = false;
    bool reacquiring = false;
    int occluded_frames = 0;
};

class HeadTrackingPipeline {
public:
    explicit HeadTrackingPipeline(const CameraIntrinsics& cam = CameraIntrinsics{},
                                  const ClipModel& clip = ClipModel{});

    void reset();
    bool recenter();
    bool is_centered() const { return has_neutral_; }

    void set_smoothing(bool enabled) { enable_smoothing_ = enabled; }
    void set_filter_config(const OneEuroConfig& cfg) { filter_.configure(cfg); }
    void set_reacquire_confirm_sec(double sec) { reacquire_confirm_sec_ = std::max(0.0, sec); }
    void set_rotation_only_3dof(bool enabled) { rotation_only_3dof_ = enabled; }

    std::optional<HeadPose6DoFOutput> update(const std::vector<Blob2D>& blobs,
                                             double dt,
                                             bool auto_center_first_frame = true);

private:
    void apply_recenter_and_pivot(const Mat3& r_world, const Vec3& t_world,
                                  double& yaw, double& pitch, double& roll,
                                  double& tx, double& ty, double& tz) const;

    CameraIntrinsics camera_;
    ClipModel clip_;
    HeadTracker6DoF tracker_;
    OneEuro6DoF filter_;

    Vec3 pivot_offset_mm_;
    double reacquire_confirm_sec_ = 3.0;
    double max_reproj_err_px_ = 6.0;
    bool enable_smoothing_ = true;
    bool rotation_only_3dof_ = false;

    bool has_neutral_ = false;
    Mat3 neutral_r_{};
    Vec3 neutral_t_{};

    bool has_last_world_ = false;
    Mat3 last_world_r_{};
    Vec3 last_world_t_{};

    bool has_last_output_ = false;
    HeadPose6DoFOutput last_output_{};
    int occluded_frames_ = 0;
    double accum_occluded_dt_ = 0.0;
    bool needs_reacquire_ = false;
    double reacquire_sec_ = 0.0;
};

}  // namespace xbx_headtrack
