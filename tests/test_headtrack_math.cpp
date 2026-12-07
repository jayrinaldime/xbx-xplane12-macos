#include "xbx_headtrack/curves.hpp"
#include "xbx_headtrack/math3d.hpp"
#include "xbx_headtrack/p3p_tracker.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <vector>

using namespace xbx_headtrack;

namespace {

int g_failures = 0;

void check(bool cond, const char* msg) {
    if (!cond) {
        std::fprintf(stderr, "FAIL: %s\n", msg);
        ++g_failures;
    }
}

std::vector<Blob2D> synthesize_blobs(const CameraIntrinsics& cam,
                                     const ClipModel& clip,
                                     const Mat3& r_pilot,
                                     const Vec3& t_pilot) {
    const auto pts = clip.transform_points(r_pilot, t_pilot);
    std::vector<Blob2D> out;
    for (int i = 0; i < 3; ++i) {
        double u = 0.0, v = 0.0;
        if (cam.project_pilot_point(pts[i], u, v)) {
            out.push_back({u, v, 80.0});
        }
    }
    return out;
}

void test_p3p_and_pipeline() {
    CameraIntrinsics cam{};
    ClipModel clip{};
    HeadTrackingPipeline pipe(cam, clip);
    pipe.set_smoothing(false);
    pipe.set_reacquire_confirm_sec(0.5);

    // Realistic neutral cap brim tilted back 45 deg, camera mounted above head (y = -80 mm, z = 650 mm)
    const Mat3 r_neutral = euler_to_mat3(0.0, 45.0, 0.0);
    const Vec3 t_neutral = {0.0, -80.0, 650.0};

    // Frame 0: cold start + glare blob (ISSUE-03 + ISSUE-07)
    auto blobs0 = synthesize_blobs(cam, clip, r_neutral, t_neutral);
    blobs0.push_back({100.0, 100.0, 500.0});  // huge stray glare dot
    auto out0 = pipe.update(blobs0, 1.0 / 120.0, true);
    check(out0.has_value() && out0->tracking_valid, "cold-start auto-recenter succeeds with glare");
    check(std::fabs(out0->yaw_deg) < 1e-4 && std::fabs(out0->pitch_deg) < 1e-4, "neutral pose is zeroed");

    // Frame 1: pure head rotation (+25 yaw right, -12 pitch down, +8 roll right) around neck pivot
    const Mat3 r_head = euler_to_mat3(25.0, -12.0, 8.0);
    const Mat3 r_world = m_mul(r_head, r_neutral);
    const Vec3 p = clip.pivot_offset_mm;
    const Vec3 t_world = v_add(t_neutral, v_sub(p, m_vec(r_head, p)));
    auto blobs1 = synthesize_blobs(cam, clip, r_world, t_world);
    auto out1 = pipe.update(blobs1, 1.0 / 120.0, false);
    check(out1.has_value() && out1->tracking_valid, "rotated pose tracked cleanly");
    check(std::fabs(out1->yaw_deg - 25.0) < 0.05, "yaw matches +25 deg");
    check(std::fabs(out1->pitch_deg - (-12.0)) < 0.05, "pitch matches -12 deg");
    check(std::fabs(out1->roll_deg - 8.0) < 0.05, "roll matches +8 deg");
    check(std::fabs(out1->x_mm) < 0.5 && std::fabs(out1->y_mm) < 0.5 && std::fabs(out1->z_mm) < 0.5,
          "neck-pivot compensation cancels pure rotation translation");

    // Occlusion hold (D-013): empty frames hold last pose indefinitely
    auto held = pipe.update({}, 1.0 / 120.0, false);
    check(held.has_value() && !held->tracking_valid && std::fabs(held->yaw_deg - 25.0) < 0.05,
          "occlusion holds last valid pose");

    // Re-acquisition requires continuous valid frames for reacquire_confirm_sec (0.5 s)
    auto reacq = pipe.update(blobs0, 0.2, false);
    check(reacq.has_value() && reacq->reacquiring && std::fabs(reacq->yaw_deg - 25.0) < 0.05,
          "reacquiring holds previous pose before confirmation window elapses");
    auto resumed = pipe.update(blobs0, 0.35, false);
    check(resumed.has_value() && resumed->tracking_valid && std::fabs(resumed->yaw_deg) < 0.1,
          "tracking resumes cleanly after confirmation window");
}

void test_curves() {
    auto prof = TrackingProfile::make_xreal_xbx_1to1();
    check(std::fabs(prof.yaw.evaluate(0.4)) < 1e-6, "yaw deadzone zeros small input");
    check(std::fabs(prof.yaw.evaluate(20.5) - 20.0) < 1e-4, "yaw 1:1 segment matches");
    check(std::fabs(prof.yaw.evaluate(-20.5) - (-20.0)) < 1e-4, "yaw negative symmetry matches");
    check(std::fabs(prof.roll.evaluate(11.5) - 5.0) < 1e-4, "roll 0.5x scale matches");
    check(std::fabs(prof.yaw.evaluate(200.0) - 170.0) < 1e-4, "yaw max_out clamp matches");
}

}  // namespace

int main() {
    test_p3p_and_pipeline();
    test_curves();
    if (g_failures == 0) {
        std::printf("ALL C++ XBX HEADTRACK MATH & CURVE TESTS PASSED\n");
        return 0;
    }
    std::fprintf(stderr, "%d TEST(S) FAILED\n", g_failures);
    return 1;
}
