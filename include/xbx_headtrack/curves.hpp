#pragma once

#include <string>
#include <utility>
#include <vector>

namespace xbx_headtrack {

struct AxisCurve {
    bool enabled = true;
    bool invert = false;
    double deadzone = 0.0;
    double scale = 1.0;
    std::vector<std::pair<double, double>> points;  // sorted ascending by input_abs >= 0
    double min_out = -180.0;
    double max_out = 180.0;

    double evaluate(double value) const;
};

struct TrackingProfile {
    std::string name = "xreal_xbx_1to1";
    std::string description;
    AxisCurve yaw;
    AxisCurve pitch;
    AxisCurve roll;
    AxisCurve x;
    AxisCurve y;
    AxisCurve z;

    void map_6dof(double in_yaw, double in_pitch, double in_roll,
                  double in_x, double in_y, double in_z,
                  double& out_yaw, double& out_pitch, double& out_roll,
                  double& out_x, double& out_y, double& out_z) const;

    static TrackingProfile make_raw_1to1();
    static TrackingProfile make_xreal_xbx_1to1();
    static TrackingProfile make_xplane12_desk();
};

}  // namespace xbx_headtrack
