#include "xbx_headtrack/curves.hpp"

#include <algorithm>
#include <cmath>

namespace xbx_headtrack {

double AxisCurve::evaluate(double value) const {
    if (!enabled) return 0.0;

    const double sign = (value < 0.0) ? -1.0 : 1.0;
    const double mag = std::fabs(value);
    const double dz = std::max(0.0, deadzone);
    if (mag <= dz) return 0.0;

    const double eff = mag - dz;
    double mapped = eff;

    if (!points.empty()) {
        std::vector<std::pair<double, double>> pts = points;
        std::sort(pts.begin(), pts.end(),
                  [](const auto& a, const auto& b) { return a.first < b.first; });
        if (pts.front().first > 0.0) {
            pts.insert(pts.begin(), {0.0, 0.0});
        }
        if (eff <= pts.front().first) {
            mapped = pts.front().second;
        } else if (eff >= pts.back().first) {
            if (pts.size() >= 2 && pts.back().first > pts[pts.size() - 2].first) {
                const double slope =
                    (pts.back().second - pts[pts.size() - 2].second) /
                    (pts.back().first - pts[pts.size() - 2].first);
                mapped = pts.back().second + slope * (eff - pts.back().first);
            } else {
                mapped = pts.back().second;
            }
        } else {
            for (size_t i = 0; i + 1 < pts.size(); ++i) {
                const double x0 = pts[i].first, y0 = pts[i].second;
                const double x1 = pts[i + 1].first, y1 = pts[i + 1].second;
                if (eff >= x0 && eff <= x1) {
                    const double t = (x1 > x0) ? (eff - x0) / (x1 - x0) : 0.0;
                    mapped = y0 + t * (y1 - y0);
                    break;
                }
            }
        }
    }

    double out = sign * mapped * scale;
    if (invert) out = -out;
    return std::clamp(out, min_out, max_out);
}

void TrackingProfile::map_6dof(double in_yaw, double in_pitch, double in_roll,
                               double in_x, double in_y, double in_z,
                               double& out_yaw, double& out_pitch, double& out_roll,
                               double& out_x, double& out_y, double& out_z) const {
    out_yaw = yaw.evaluate(in_yaw);
    out_pitch = pitch.evaluate(in_pitch);
    out_roll = roll.evaluate(in_roll);
    out_x = x.evaluate(in_x);
    out_y = y.evaluate(in_y);
    out_z = z.evaluate(in_z);
}

TrackingProfile TrackingProfile::make_raw_1to1() {
    TrackingProfile p;
    p.name = "raw_1to1";
    p.description = "Direct 1:1 unscaled response";
    p.yaw   = {true, false, 0.0, 1.0, {}, -175.0, 175.0};
    p.pitch = {true, false, 0.0, 1.0, {}, -85.0, 85.0};
    p.roll  = {true, false, 0.0, 1.0, {}, -45.0, 45.0};
    p.x     = {true, false, 0.0, 1.0, {}, -300.0, 300.0};
    p.y     = {true, false, 0.0, 1.0, {}, -200.0, 200.0};
    p.z     = {true, false, 0.0, 1.0, {}, -300.0, 300.0};
    return p;
}

TrackingProfile TrackingProfile::make_xreal_xbx_1to1() {
    // Matches config/profiles/xreal_xbx_1to1.json
    TrackingProfile p;
    p.name = "xreal_xbx_1to1";
    p.description = "Close to 1:1 head-locked response tuned for XREAL xbx AR glasses";
    p.yaw   = {true, false, 0.5, 1.0, {{0.0, 0.0}, {20.0, 20.0}, {45.0, 50.0}, {70.0, 95.0}}, -170.0, 170.0};
    p.pitch = {true, false, 0.5, 1.0, {{0.0, 0.0}, {20.0, 20.0}, {40.0, 45.0}}, -65.0, 75.0};
    p.roll  = {true, false, 1.5, 0.5, {{0.0, 0.0}, {30.0, 30.0}}, -25.0, 25.0};
    p.x     = {true, false, 2.0, 1.0, {{0.0, 0.0}, {150.0, 150.0}}, -220.0, 220.0};
    p.y     = {true, false, 2.0, 1.0, {{0.0, 0.0}, {120.0, 120.0}}, -150.0, 150.0};
    p.z     = {true, false, 3.0, 1.0, {{0.0, 0.0}, {200.0, 200.0}}, -220.0, 150.0};
    return p;
}

TrackingProfile TrackingProfile::make_xplane12_desk() {
    // Matches config/profiles/xplane12_desk.json (amplified for fixed desk monitor)
    TrackingProfile p;
    p.name = "xplane12_desk";
    p.description = "Amplified TrackIR-style curves for X-Plane 12 on a desk monitor";
    p.yaw   = {true, false, 1.0, 1.0, {{0.0, 0.0}, {10.0, 25.0}, {25.0, 90.0}, {40.0, 165.0}}, -175.0, 175.0};
    p.pitch = {true, false, 1.0, 1.0, {{0.0, 0.0}, {10.0, 22.0}, {25.0, 65.0}}, -65.0, 75.0};
    p.roll  = {true, false, 2.0, 0.5, {{0.0, 0.0}, {25.0, 25.0}}, -25.0, 25.0};
    p.x     = {true, false, 3.0, 1.2, {{0.0, 0.0}, {120.0, 180.0}}, -250.0, 250.0};
    p.y     = {true, false, 3.0, 1.2, {{0.0, 0.0}, {100.0, 140.0}}, -150.0, 150.0};
    p.z     = {true, false, 4.0, 1.2, {{0.0, 0.0}, {150.0, 200.0}}, -250.0, 150.0};
    return p;
}

}  // namespace xbx_headtrack
