#include "XPLMCamera.h"
#include "XPLMDataAccess.h"
#include "XPLMDefs.h"
#include "XPLMPlugin.h"
#include "XPLMProcessing.h"
#include "XPLMUtilities.h"

#include "xbx_headtrack/math3d.hpp"
#include "xbx_headtrack/tracking_manager.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>

namespace {

constexpr const char* kPluginName = "XBXHeadTrack";
constexpr const char* kPluginSig  = "com.xbx.headtrack";
constexpr const char* kPluginDesc = "Native macOS Head Tracker (XREAL xbx 3DoF & TrackIR 5 6DoF)";

// X-Plane 12 enum values for sim/graphics/view/view_type
constexpr int kViewTypeChase      = 1017;
constexpr int kViewTypeCircle     = 1018;
constexpr int kViewType3DCockpit  = 1026;

enum class ExternalCamMode {
    None = 0,
    Circle = 1,  // Shift+4: world-aligned orbit around aircraft
    Chase = 2,   // Shift+8: aircraft-heading/pitch-aligned orbit around aircraft
};

struct PluginState {
    // Camera & view DataRefs
    XPLMDataRef dr_head_x = nullptr;
    XPLMDataRef dr_head_y = nullptr;
    XPLMDataRef dr_head_z = nullptr;
    XPLMDataRef dr_head_psi = nullptr;
    XPLMDataRef dr_head_the = nullptr;
    XPLMDataRef dr_head_phi = nullptr;
    XPLMDataRef dr_acf_pe_x = nullptr;
    XPLMDataRef dr_acf_pe_y = nullptr;
    XPLMDataRef dr_acf_pe_z = nullptr;
    XPLMDataRef dr_view_type = nullptr;
    XPLMDataRef dr_view_external = nullptr;

    // Aircraft world position & attitude DataRefs (for Circle / Chase camera orbit)
    XPLMDataRef dr_ac_x = nullptr;
    XPLMDataRef dr_ac_y = nullptr;
    XPLMDataRef dr_ac_z = nullptr;
    XPLMDataRef dr_ac_psi = nullptr;
    XPLMDataRef dr_ac_theta = nullptr;
    XPLMDataRef dr_ac_phi = nullptr;

    // Custom X-Plane commands (bindable to Honeycomb Echo buttons & keyboard)
    XPLMCommandRef cmd_recenter = nullptr;
    XPLMCommandRef cmd_toggle_pause = nullptr;
    XPLMCommandRef cmd_cycle_source = nullptr;

    // Native X-Plane commands (hooked/triggered for Circle/Chase/3D Cockpit & glasses Zoom)
    XPLMCommandRef cmd_xp_3d_cockpit = nullptr;
    XPLMCommandRef cmd_xp_circle = nullptr;
    XPLMCommandRef cmd_xp_chase = nullptr;
    XPLMCommandRef cmd_xp_zoom_in = nullptr;
    XPLMCommandRef cmd_xp_zoom_out = nullptr;

    XPLMFlightLoopID flight_loop_id = nullptr;
    std::unique_ptr<xbx_headtrack::TrackingManager> manager;

    bool paused = false;
    bool track_external_views = true;  // Enable head tracking in Circle (Shift+4) & Chase (Shift+8)

    // Aircraft default 3D cockpit seat baseline
    bool seat_initialized = false;
    bool pending_auto_recenter = true;
    float base_x = 0.0f;
    float base_y = 0.0f;
    float base_z = 0.0f;
    float base_the = 0.0f;

    // Track last written values so user arrow-key seat moves are preserved in 6DoF mode
    bool wrote_6dof_last_frame = false;
    float last_written_x = 0.0f;
    float last_written_y = 0.0f;
    float last_written_z = 0.0f;

    // External view (Circle / Chase) camera controller state
    ExternalCamMode ext_mode = ExternalCamMode::None;
    ExternalCamMode pending_ext_mode = ExternalCamMode::None;
    int ext_capture_delay = 0;
    bool ext_controlling = false;
    float ext_dist_m = 25.0f;
    float ext_base_heading = 0.0f;  // World heading (Circle) or aircraft-relative heading (Chase)
    float ext_base_pitch = -10.0f;  // World pitch (Circle) or aircraft-relative pitch (Chase)
    float ext_zoom = 1.0f;

    // Short-click timed zoom pulse in 3D cockpit (so long-press +/- never accidentally zooms)
    int glasses_zoom_in_frames = 0;
    int glasses_zoom_out_frames = 0;

    // Host-side button hold state machine (indices 1=Menu/X, 2=+Up, 3=-Down)
    bool btn_down[4] = {false, false, false, false};
    bool btn_hold_fired[4] = {false, false, false, false};
    bool btn_saw_down[4] = {false, false, false, false};
    std::chrono::steady_clock::time_point btn_down_time[4]{};

    bool logged_first_drive = false;
    bool was_in_3d_cockpit = false;
    int last_view_type = -1;
};

PluginState g_state;

void log_info(const std::string& msg) {
    std::string line = "[XBXHeadTrack] " + msg + "\n";
    XPLMDebugString(line.c_str());
}

void flush_manager_logs() {
    if (!g_state.manager) return;
    const auto logs = g_state.manager->drain_logs();
    for (const auto& m : logs) {
        log_info(m);
    }
}

void release_glasses_zoom_holds() {
    if (g_state.glasses_zoom_in_frames > 0 && g_state.cmd_xp_zoom_in) {
        XPLMCommandEnd(g_state.cmd_xp_zoom_in);
    }
    if (g_state.glasses_zoom_out_frames > 0 && g_state.cmd_xp_zoom_out) {
        XPLMCommandEnd(g_state.cmd_xp_zoom_out);
    }
    g_state.glasses_zoom_in_frames = 0;
    g_state.glasses_zoom_out_frames = 0;
}

void tick_glasses_zoom_pulses() {
    if (g_state.glasses_zoom_in_frames > 0) {
        --g_state.glasses_zoom_in_frames;
        if (g_state.glasses_zoom_in_frames == 0 && g_state.cmd_xp_zoom_in) {
            XPLMCommandEnd(g_state.cmd_xp_zoom_in);
        }
    }
    if (g_state.glasses_zoom_out_frames > 0) {
        --g_state.glasses_zoom_out_frames;
        if (g_state.glasses_zoom_out_frames == 0 && g_state.cmd_xp_zoom_out) {
            XPLMCommandEnd(g_state.cmd_xp_zoom_out);
        }
    }
}

void release_external_camera() {
    if (g_state.ext_controlling) {
        XPLMDontControlCamera();
        g_state.ext_controlling = false;
    }
    g_state.ext_mode = ExternalCamMode::None;
    g_state.pending_ext_mode = ExternalCamMode::None;
    g_state.ext_capture_delay = 0;
}

void reset_cockpit_baseline() {
    g_state.seat_initialized = false;
    g_state.pending_auto_recenter = true;
    g_state.wrote_6dof_last_frame = false;
    g_state.logged_first_drive = false;
    release_external_camera();
}

void set_paused_state(bool paused, const char* source) {
    g_state.paused = paused;
    g_state.wrote_6dof_last_frame = false;
    if (paused && g_state.ext_controlling) {
        XPLMDontControlCamera();
        g_state.ext_controlling = false;
    }
    if (g_state.manager) {
        g_state.manager->set_paused(paused);
    }
    log_info(std::string(source) + (paused
                                        ? " -> PAUSED (view unlocked for mouse/keyboard)."
                                        : " -> RESUMED."));
}

int external_cam_cb(XPLMCameraPosition_t* outCam, int inIsLosingControl, void* /*inRefcon*/) {
    if (inIsLosingControl || !outCam) {
        g_state.ext_controlling = false;
        g_state.ext_mode = ExternalCamMode::None;
        return 0;
    }

    if (!g_state.manager || g_state.paused || !g_state.track_external_views ||
        g_state.ext_mode == ExternalCamMode::None) {
        g_state.ext_controlling = false;
        return 0;
    }

    const auto pose = g_state.manager->get_pose();
    if (!pose.valid) {
        return 1;
    }

    const double ac_x = g_state.dr_ac_x ? XPLMGetDatad(g_state.dr_ac_x) : 0.0;
    const double ac_y = g_state.dr_ac_y ? XPLMGetDatad(g_state.dr_ac_y) : 0.0;
    const double ac_z = g_state.dr_ac_z ? XPLMGetDatad(g_state.dr_ac_z) : 0.0;
    const double ac_psi = g_state.dr_ac_psi ? static_cast<double>(XPLMGetDataf(g_state.dr_ac_psi)) : 0.0;
    const double ac_theta = g_state.dr_ac_theta ? static_cast<double>(XPLMGetDataf(g_state.dr_ac_theta)) : 0.0;

    // Amplify external orbit slightly (1.5x yaw, 1.2x pitch) so looking around the aircraft feels effortless
    double heading_deg = 0.0;
    double pitch_deg = 0.0;
    if (g_state.ext_mode == ExternalCamMode::Chase) {
        heading_deg = ac_psi + static_cast<double>(g_state.ext_base_heading) +
                      static_cast<double>(pose.yaw_deg) * 1.5;
        pitch_deg = ac_theta + static_cast<double>(g_state.ext_base_pitch) +
                    static_cast<double>(pose.pitch_deg) * 1.2;
    } else {
        // Circle (world-aligned horizon orbit around aircraft)
        heading_deg = static_cast<double>(g_state.ext_base_heading) +
                      static_cast<double>(pose.yaw_deg) * 1.5;
        pitch_deg = static_cast<double>(g_state.ext_base_pitch) +
                    static_cast<double>(pose.pitch_deg) * 1.2;
    }
    pitch_deg = std::clamp(pitch_deg, -85.0, 85.0);

    // X-Plane OpenGL camera forward unit vector for (heading CW from -Z, pitch up):
    //   fx = +sin(H) * cos(P), fy = +sin(P), fz = -cos(H) * cos(P)
    const double h_rad = heading_deg * xbx_headtrack::kDegToRad;
    const double p_rad = pitch_deg * xbx_headtrack::kDegToRad;
    const double cp = std::cos(p_rad);
    const double fx = std::sin(h_rad) * cp;
    const double fy = std::sin(p_rad);
    const double fz = -std::cos(h_rad) * cp;

    // Allow 6DoF Z lean to nudge external camera distance slightly when TrackIR/Hybrid is active
    const double dist = std::clamp(
        static_cast<double>(g_state.ext_dist_m) + static_cast<double>(pose.z_mm) * 0.02,
        4.0, 250.0);

    outCam->x = static_cast<float>(ac_x - dist * fx);
    outCam->y = static_cast<float>(ac_y - dist * fy);
    outCam->z = static_cast<float>(ac_z - dist * fz);
    outCam->heading = static_cast<float>(heading_deg);
    outCam->pitch = static_cast<float>(pitch_deg);
    outCam->roll = 0.0f;
    outCam->zoom = g_state.ext_zoom;
    return 1;
}

void engage_external_camera(ExternalCamMode mode) {
    if (!g_state.track_external_views || g_state.paused) return;

    XPLMCameraPosition_t cam{};
    XPLMReadCameraPosition(&cam);

    const double ac_x = g_state.dr_ac_x ? XPLMGetDatad(g_state.dr_ac_x) : 0.0;
    const double ac_y = g_state.dr_ac_y ? XPLMGetDatad(g_state.dr_ac_y) : 0.0;
    const double ac_z = g_state.dr_ac_z ? XPLMGetDatad(g_state.dr_ac_z) : 0.0;
    const double ac_psi = g_state.dr_ac_psi ? static_cast<double>(XPLMGetDataf(g_state.dr_ac_psi)) : 0.0;
    const double ac_theta = g_state.dr_ac_theta ? static_cast<double>(XPLMGetDataf(g_state.dr_ac_theta)) : 0.0;

    const double dx = ac_x - static_cast<double>(cam.x);
    const double dy = ac_y - static_cast<double>(cam.y);
    const double dz = ac_z - static_cast<double>(cam.z);
    double dist = std::sqrt(dx * dx + dy * dy + dz * dz);
    if (dist < 4.0 || dist > 250.0) dist = 25.0;

    g_state.ext_dist_m = static_cast<float>(dist);
    g_state.ext_zoom = (cam.zoom >= 0.5f && cam.zoom <= 10.0f) ? cam.zoom : 1.0f;
    g_state.ext_mode = mode;

    if (mode == ExternalCamMode::Chase) {
        g_state.ext_base_heading = static_cast<float>(xbx_headtrack::wrap_deg(static_cast<double>(cam.heading) - ac_psi));
        g_state.ext_base_pitch = static_cast<float>(static_cast<double>(cam.pitch) - ac_theta);
    } else {
        g_state.ext_base_heading = cam.heading;
        g_state.ext_base_pitch = cam.pitch;
    }

    g_state.ext_controlling = true;
    XPLMControlCamera(xplm_ControlCameraUntilViewChanges, external_cam_cb, nullptr);

    char buf[256];
    std::snprintf(
        buf, sizeof(buf),
        "Engaged external head-tracking camera (%s, dist=%.1f m, base_hdg=%.1f, base_pitch=%.1f).",
        mode == ExternalCamMode::Chase ? "Chase / Shift+8" : "Circle / Shift+4",
        g_state.ext_dist_m, g_state.ext_base_heading, g_state.ext_base_pitch);
    log_info(buf);
}

void trigger_glasses_short_click(uint8_t btn, bool in_3d_cockpit) {
    if (btn == 1) {
        if (g_state.manager) {
            g_state.manager->recenter();
            g_state.pending_auto_recenter = false;
            log_info("XREAL Menu/X click -> recentered.");
        }
    } else if (btn == 2) {
        if (g_state.ext_controlling) {
            g_state.ext_dist_m = std::clamp(g_state.ext_dist_m * 0.80f, 4.0f, 250.0f);
            char buf[128];
            std::snprintf(buf, sizeof(buf), "XREAL + click -> external camera closer (%.1f m).",
                          g_state.ext_dist_m);
            log_info(buf);
        } else if (in_3d_cockpit && g_state.cmd_xp_zoom_in) {
            if (g_state.glasses_zoom_in_frames == 0) {
                XPLMCommandBegin(g_state.cmd_xp_zoom_in);
            }
            g_state.glasses_zoom_in_frames = 6;
        }
    } else if (btn == 3) {
        if (g_state.ext_controlling) {
            g_state.ext_dist_m = std::clamp(g_state.ext_dist_m * 1.25f, 4.0f, 250.0f);
            char buf[128];
            std::snprintf(buf, sizeof(buf), "XREAL - click -> external camera farther (%.1f m).",
                          g_state.ext_dist_m);
            log_info(buf);
        } else if (in_3d_cockpit && g_state.cmd_xp_zoom_out) {
            if (g_state.glasses_zoom_out_frames == 0) {
                XPLMCommandBegin(g_state.cmd_xp_zoom_out);
            }
            g_state.glasses_zoom_out_frames = 6;
        }
    }
}

void trigger_glasses_hold(uint8_t btn) {
    release_glasses_zoom_holds();
    release_external_camera();
    if (btn == 1 && g_state.cmd_xp_3d_cockpit) {
        XPLMCommandOnce(g_state.cmd_xp_3d_cockpit);
        log_info("XREAL Menu/X HOLD -> 3D Cockpit (W).");
    } else if (btn == 2 && g_state.cmd_xp_circle) {
        XPLMCommandOnce(g_state.cmd_xp_circle);
        g_state.pending_ext_mode = ExternalCamMode::Circle;
        g_state.ext_capture_delay = 2;
        log_info("XREAL + HOLD -> Circle view (Shift+4).");
    } else if (btn == 3 && g_state.cmd_xp_chase) {
        XPLMCommandOnce(g_state.cmd_xp_chase);
        g_state.pending_ext_mode = ExternalCamMode::Chase;
        g_state.ext_capture_delay = 2;
        log_info("XREAL - HOLD -> Chase view (Shift+8).");
    }
}

void process_glasses_buttons(bool in_3d_cockpit) {
    tick_glasses_zoom_pulses();
    if (!g_state.manager) return;

    const auto now = std::chrono::steady_clock::now();
    constexpr int kHoldThresholdMs = 450;

    const auto events = g_state.manager->drain_button_events();
    for (const auto& ev : events) {
        if (ev.button < 1 || ev.button > 3) continue;
        const uint8_t b = ev.button;

        char dbg[96];
        std::snprintf(dbg, sizeof(dbg), "XREAL raw button: btn=%u event=%u", b, ev.event);
        log_info(dbg);

        if (ev.event == 16) {
            // Physical button DOWN
            g_state.btn_saw_down[b] = true;
            g_state.btn_down[b] = true;
            g_state.btn_hold_fired[b] = false;
            g_state.btn_down_time[b] = now;
        } else if (ev.event == 17) {
            // Physical button UP
            if (g_state.btn_down[b] && !g_state.btn_hold_fired[b]) {
                trigger_glasses_short_click(b, in_3d_cockpit);
            }
            g_state.btn_down[b] = false;
            g_state.btn_hold_fired[b] = false;
        } else if (ev.event == 3) {
            // Firmware long-press event (fire if our host timer hasn't already fired)
            if (!g_state.btn_hold_fired[b]) {
                g_state.btn_hold_fired[b] = true;
                trigger_glasses_hold(b);
            }
        } else if (ev.event == 1) {
            // Firmware short-click event: only use as fallback if firmware never sent down(16)/up(17)
            if (!g_state.btn_saw_down[b] && !g_state.btn_hold_fired[b]) {
                trigger_glasses_short_click(b, in_3d_cockpit);
            }
        }
    }

    // Host-side 450 ms hold timer for any button currently held down
    for (uint8_t b = 1; b <= 3; ++b) {
        if (g_state.btn_down[b] && !g_state.btn_hold_fired[b]) {
            const auto held_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                now - g_state.btn_down_time[b]).count();
            if (held_ms >= kHoldThresholdMs) {
                g_state.btn_hold_fired[b] = true;
                trigger_glasses_hold(b);
            }
        }
    }
}

int cmd_recenter_cb(XPLMCommandRef /*inCommand*/, XPLMCommandPhase inPhase, void* /*inRefcon*/) {
    if (inPhase == xplm_CommandBegin && g_state.manager) {
        g_state.manager->recenter();
        g_state.pending_auto_recenter = false;
        log_info("Command: trackir5/recenter -> recentered head tracking.");
    }
    return 0;
}

int cmd_toggle_pause_cb(XPLMCommandRef /*inCommand*/, XPLMCommandPhase inPhase, void* /*inRefcon*/) {
    if (inPhase == xplm_CommandBegin) {
        set_paused_state(!g_state.paused, "Command: trackir5/toggle_pause");
    }
    return 0;
}

int cmd_cycle_source_cb(XPLMCommandRef /*inCommand*/, XPLMCommandPhase inPhase, void* /*inRefcon*/) {
    if (inPhase == xplm_CommandBegin && g_state.manager) {
        const int next = (static_cast<int>(g_state.manager->source_mode()) + 1) % 4;
        const auto next_mode = static_cast<xbx_headtrack::TrackingSourceMode>(next);
        g_state.manager->set_source_mode(next_mode);
        g_state.logged_first_drive = false;
        log_info(std::string("Command: trackir5/cycle_source -> ") +
                 xbx_headtrack::source_mode_name(next_mode));
    }
    return 0;
}

// Observe X-Plane's built-in Shift+4 (Circle) and Shift+8 (Chase) commands (inBefore = 0)
int xp_circle_after_cb(XPLMCommandRef /*inCommand*/, XPLMCommandPhase inPhase, void* /*inRefcon*/) {
    if (inPhase == xplm_CommandBegin && g_state.track_external_views && !g_state.paused) {
        g_state.pending_ext_mode = ExternalCamMode::Circle;
        g_state.ext_capture_delay = 2;
    }
    return 1;
}

int xp_chase_after_cb(XPLMCommandRef /*inCommand*/, XPLMCommandPhase inPhase, void* /*inRefcon*/) {
    if (inPhase == xplm_CommandBegin && g_state.track_external_views && !g_state.paused) {
        g_state.pending_ext_mode = ExternalCamMode::Chase;
        g_state.ext_capture_delay = 2;
    }
    return 1;
}

float flight_loop_cb(float /*inElapsedSinceLastCall*/,
                     float /*inElapsedTimeSinceLastFlightLoop*/,
                     int /*inCounter*/,
                     void* /*inRefcon*/) {
    flush_manager_logs();

    if (!g_state.manager || !g_state.dr_view_type || !g_state.dr_head_psi) {
        return -1.0f;
    }

    const int view_type = XPLMGetDatai(g_state.dr_view_type);
    const int is_external = g_state.dr_view_external ? XPLMGetDatai(g_state.dr_view_external) : 0;
    const bool in_3d_cockpit = (view_type == kViewType3DCockpit) && (is_external == 0);

    // Process XREAL physical buttons (Menu/X long-press, Up/+, Down/-) on X-Plane's main thread
    process_glasses_buttons(in_3d_cockpit);

    if (view_type != g_state.last_view_type) {
        g_state.last_view_type = view_type;
        char buf[128];
        std::snprintf(buf, sizeof(buf), "View changed: view_type=%d, external=%d", view_type, is_external);
        log_info(buf);
    }

    if (g_state.paused) {
        g_state.wrote_6dof_last_frame = false;
        return -1.0f;
    }

    // Handle pending Circle / Chase engagement after X-Plane places its default camera
    if (g_state.pending_ext_mode != ExternalCamMode::None) {
        if (g_state.ext_capture_delay > 0) {
            --g_state.ext_capture_delay;
        } else {
            const auto mode = g_state.pending_ext_mode;
            g_state.pending_ext_mode = ExternalCamMode::None;
            if (!in_3d_cockpit) {
                engage_external_camera(mode);
            }
        }
    } else if (!in_3d_cockpit && !g_state.ext_controlling && g_state.track_external_views) {
        // Fallback auto-engage if user unpaused while already in Circle or Chase
        if (view_type == kViewTypeCircle) {
            engage_external_camera(ExternalCamMode::Circle);
        } else if (view_type == kViewTypeChase) {
            engage_external_camera(ExternalCamMode::Chase);
        }
    }

    if (!in_3d_cockpit) {
        if (g_state.was_in_3d_cockpit) {
            g_state.was_in_3d_cockpit = false;
            g_state.wrote_6dof_last_frame = false;
            release_glasses_zoom_holds();
        }
        return -1.0f;
    }

    // Entered 3D cockpit view!
    if (!g_state.was_in_3d_cockpit) {
        g_state.was_in_3d_cockpit = true;
        g_state.wrote_6dof_last_frame = false;
    }

    // Capture aircraft's default 3D cockpit seat position & default pitch once after plane load.
    if (!g_state.seat_initialized) {
        g_state.base_x = g_state.dr_head_x ? XPLMGetDataf(g_state.dr_head_x) : 0.0f;
        g_state.base_y = g_state.dr_head_y ? XPLMGetDataf(g_state.dr_head_y) : 0.0f;
        g_state.base_z = g_state.dr_head_z ? XPLMGetDataf(g_state.dr_head_z) : 0.0f;
        g_state.base_the = g_state.dr_head_the ? XPLMGetDataf(g_state.dr_head_the) : 0.0f;
        if (std::fabs(g_state.base_the) > 35.0f) {
            g_state.base_the = 0.0f;
        }
        g_state.seat_initialized = true;

        char buf[256];
        std::snprintf(
            buf, sizeof(buf),
            "Captured 3D cockpit baseline: seat=(%.3f, %.3f, %.3f) m, default_pitch=%.1f deg",
            g_state.base_x, g_state.base_y, g_state.base_z, g_state.base_the);
        log_info(buf);
    }

    const auto pose = g_state.manager->get_pose();
    if (!pose.valid) {
        g_state.wrote_6dof_last_frame = false;
        return -1.0f;
    }

    if (g_state.pending_auto_recenter) {
        g_state.manager->recenter();
        g_state.pending_auto_recenter = false;
        log_info(std::string("Auto-recentered cockpit view on active backend: ") +
                 xbx_headtrack::source_mode_name(pose.active_backend));
        return -1.0f;
    }

    XPLMSetDataf(g_state.dr_head_psi, pose.yaw_deg);
    XPLMSetDataf(g_state.dr_head_the, g_state.base_the + pose.pitch_deg);
    XPLMSetDataf(g_state.dr_head_phi, pose.roll_deg);

    if (pose.has_6dof && g_state.dr_head_x && g_state.dr_head_y && g_state.dr_head_z) {
        const float cur_x = XPLMGetDataf(g_state.dr_head_x);
        const float cur_y = XPLMGetDataf(g_state.dr_head_y);
        const float cur_z = XPLMGetDataf(g_state.dr_head_z);

        if (g_state.wrote_6dof_last_frame) {
            const float dx = cur_x - g_state.last_written_x;
            const float dy = cur_y - g_state.last_written_y;
            const float dz = cur_z - g_state.last_written_z;
            if (std::fabs(dx) > 1e-4f && std::fabs(dx) < 2.0f) g_state.base_x += dx;
            if (std::fabs(dy) > 1e-4f && std::fabs(dy) < 2.0f) g_state.base_y += dy;
            if (std::fabs(dz) > 1e-4f && std::fabs(dz) < 2.0f) g_state.base_z += dz;
        }

        const float target_x = g_state.base_x + pose.x_mm * 0.001f;
        const float target_y = g_state.base_y + pose.y_mm * 0.001f;
        const float target_z = g_state.base_z + pose.z_mm * 0.001f;

        XPLMSetDataf(g_state.dr_head_x, target_x);
        XPLMSetDataf(g_state.dr_head_y, target_y);
        XPLMSetDataf(g_state.dr_head_z, target_z);

        g_state.last_written_x = target_x;
        g_state.last_written_y = target_y;
        g_state.last_written_z = target_z;
        g_state.wrote_6dof_last_frame = true;
    } else {
        g_state.wrote_6dof_last_frame = false;
    }

    if (!g_state.logged_first_drive) {
        g_state.logged_first_drive = true;
        char buf[256];
        std::snprintf(
            buf, sizeof(buf),
            "Driving 3D cockpit pilots_head_* via %s (%s, profile=%s).",
            xbx_headtrack::source_mode_name(pose.active_backend),
            pose.has_6dof ? "6DoF" : "3DoF",
            g_state.manager->profile().name.c_str());
        log_info(buf);
    }

    return -1.0f;
}

}  // namespace

PLUGIN_API int XPluginStart(char* outName, char* outSig, char* outDesc) {
    std::snprintf(outName, 256, "%s", kPluginName);
    std::snprintf(outSig, 256, "%s", kPluginSig);
    std::snprintf(outDesc, 256, "%s", kPluginDesc);

    XPLMEnableFeature("XPLM_USE_NATIVE_PATHS", 1);

    int xplane_ver = 0;
    int xplm_ver = 0;
    XPLMHostApplicationID host_id = 0;
    XPLMGetVersions(&xplane_ver, &xplm_ver, &host_id);

    // Look up X-Plane 12 camera, view & aircraft position DataRefs
    g_state.dr_head_x = XPLMFindDataRef("sim/graphics/view/pilots_head_x");
    g_state.dr_head_y = XPLMFindDataRef("sim/graphics/view/pilots_head_y");
    g_state.dr_head_z = XPLMFindDataRef("sim/graphics/view/pilots_head_z");
    g_state.dr_head_psi = XPLMFindDataRef("sim/graphics/view/pilots_head_psi");
    g_state.dr_head_the = XPLMFindDataRef("sim/graphics/view/pilots_head_the");
    g_state.dr_head_phi = XPLMFindDataRef("sim/graphics/view/pilots_head_phi");
    g_state.dr_acf_pe_x = XPLMFindDataRef("sim/aircraft/view/acf_peX");
    g_state.dr_acf_pe_y = XPLMFindDataRef("sim/aircraft/view/acf_peY");
    g_state.dr_acf_pe_z = XPLMFindDataRef("sim/aircraft/view/acf_peZ");
    g_state.dr_view_type = XPLMFindDataRef("sim/graphics/view/view_type");
    g_state.dr_view_external = XPLMFindDataRef("sim/graphics/view/view_is_external");

    g_state.dr_ac_x = XPLMFindDataRef("sim/flightmodel/position/local_x");
    g_state.dr_ac_y = XPLMFindDataRef("sim/flightmodel/position/local_y");
    g_state.dr_ac_z = XPLMFindDataRef("sim/flightmodel/position/local_z");
    g_state.dr_ac_psi = XPLMFindDataRef("sim/flightmodel/position/psi");
    g_state.dr_ac_theta = XPLMFindDataRef("sim/flightmodel/position/theta");
    g_state.dr_ac_phi = XPLMFindDataRef("sim/flightmodel/position/phi");

    g_state.manager = std::make_unique<xbx_headtrack::TrackingManager>();

    // Register custom commands for Honeycomb Echo / joystick / keyboard bindings
    g_state.cmd_recenter = XPLMCreateCommand(
        "xbx_headtrack/recenter", "XBXHeadTrack: Recenter head tracking");
    g_state.cmd_toggle_pause = XPLMCreateCommand(
        "xbx_headtrack/toggle_pause", "XBXHeadTrack: Pause/Resume head tracking");
    g_state.cmd_cycle_source = XPLMCreateCommand(
        "xbx_headtrack/cycle_source", "XBXHeadTrack: Cycle tracking source (Auto/XREAL/TrackIR/Hybrid)");

    if (g_state.cmd_recenter) {
        XPLMRegisterCommandHandler(g_state.cmd_recenter, cmd_recenter_cb, 1, nullptr);
    }
    if (g_state.cmd_toggle_pause) {
        XPLMRegisterCommandHandler(g_state.cmd_toggle_pause, cmd_toggle_pause_cb, 1, nullptr);
    }
    if (g_state.cmd_cycle_source) {
        XPLMRegisterCommandHandler(g_state.cmd_cycle_source, cmd_cycle_source_cb, 1, nullptr);
    }

    // Hook native Circle (Shift+4) & Chase (Shift+8) commands + look up 3D Cockpit & Zoom commands
    g_state.cmd_xp_3d_cockpit = XPLMFindCommand("sim/view/3d_cockpit_cmnd_look");
    g_state.cmd_xp_circle = XPLMFindCommand("sim/view/circle");
    g_state.cmd_xp_chase = XPLMFindCommand("sim/view/chase");
    g_state.cmd_xp_zoom_in = XPLMFindCommand("sim/general/zoom_in_fast");
    g_state.cmd_xp_zoom_out = XPLMFindCommand("sim/general/zoom_out_fast");
    if (g_state.cmd_xp_circle) {
        XPLMRegisterCommandHandler(g_state.cmd_xp_circle, xp_circle_after_cb, 0, nullptr);
    }
    if (g_state.cmd_xp_chase) {
        XPLMRegisterCommandHandler(g_state.cmd_xp_chase, xp_chase_after_cb, 0, nullptr);
    }

    char buf[256];
    std::snprintf(
        buf, sizeof(buf),
        "Loaded (arm64, X-Plane %d, XPLM %d). DataRefs=%s, ExternalCircleChase=%s, XREALButtons=ON.",
        xplane_ver, xplm_ver,
        (g_state.dr_head_psi && g_state.dr_view_type) ? "OK" : "MISSING",
        (g_state.cmd_xp_circle && g_state.cmd_xp_chase) ? "ON" : "OFF");
    log_info(buf);

    return 1;
}

PLUGIN_API void XPluginStop(void) {
    release_glasses_zoom_holds();
    release_external_camera();

    if (g_state.cmd_xp_circle) {
        XPLMUnregisterCommandHandler(g_state.cmd_xp_circle, xp_circle_after_cb, 0, nullptr);
    }
    if (g_state.cmd_xp_chase) {
        XPLMUnregisterCommandHandler(g_state.cmd_xp_chase, xp_chase_after_cb, 0, nullptr);
    }
    if (g_state.cmd_recenter) {
        XPLMUnregisterCommandHandler(g_state.cmd_recenter, cmd_recenter_cb, 1, nullptr);
        g_state.cmd_recenter = nullptr;
    }
    if (g_state.cmd_toggle_pause) {
        XPLMUnregisterCommandHandler(g_state.cmd_toggle_pause, cmd_toggle_pause_cb, 1, nullptr);
        g_state.cmd_toggle_pause = nullptr;
    }
    if (g_state.cmd_cycle_source) {
        XPLMUnregisterCommandHandler(g_state.cmd_cycle_source, cmd_cycle_source_cb, 1, nullptr);
        g_state.cmd_cycle_source = nullptr;
    }
    if (g_state.flight_loop_id) {
        XPLMDestroyFlightLoop(g_state.flight_loop_id);
        g_state.flight_loop_id = nullptr;
    }
    if (g_state.manager) {
        g_state.manager->stop();
        flush_manager_logs();
        g_state.manager.reset();
    }
    log_info("Unloaded cleanly.");
}

PLUGIN_API int XPluginEnable(void) {
    reset_cockpit_baseline();
    g_state.paused = false;
    g_state.was_in_3d_cockpit = false;
    g_state.last_view_type = -1;

    if (g_state.manager) {
        g_state.manager->set_paused(false);
        g_state.manager->start();
    }

    if (!g_state.flight_loop_id) {
        XPLMCreateFlightLoop_t params{};
        params.structSize = sizeof(params);
        params.phase = xplm_FlightLoop_Phase_AfterFlightModel;
        params.callbackFunc = flight_loop_cb;
        params.refcon = nullptr;
        g_state.flight_loop_id = XPLMCreateFlightLoop(&params);
    }
    if (g_state.flight_loop_id) {
        XPLMScheduleFlightLoop(g_state.flight_loop_id, -1.0f, 1);
    }

    log_info("Enabled (flight loop active, zero-config auto-detect started).");
    return 1;
}

PLUGIN_API void XPluginDisable(void) {
    release_glasses_zoom_holds();
    release_external_camera();

    if (g_state.flight_loop_id) {
        XPLMScheduleFlightLoop(g_state.flight_loop_id, 0.0f, 0);
    }
    if (g_state.manager) {
        g_state.manager->stop();
        flush_manager_logs();
    }
    g_state.wrote_6dof_last_frame = false;
    log_info("Disabled cleanly.");
}

PLUGIN_API void XPluginReceiveMessage(XPLMPluginID /*inFromWho*/, int inMessage, void* inParam) {
    if (inMessage == XPLM_MSG_PLANE_LOADED && inParam == nullptr) {
        reset_cockpit_baseline();
        log_info("User aircraft loaded -> reset 3D cockpit seat baseline & queued auto-recenter.");
    }
}
