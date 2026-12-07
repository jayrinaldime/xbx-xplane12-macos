#pragma once

#include "xbx_headtrack/curves.hpp"
#include "xbx_headtrack/p3p_tracker.hpp"

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace xbx_headtrack {

enum class TrackingSourceMode {
    Auto = 0,
    Xreal3DoF = 1,
    TrackIR6DoF = 2,
    Hybrid = 3,
};

inline const char* source_mode_name(TrackingSourceMode m) {
    switch (m) {
        case TrackingSourceMode::Auto:        return "Auto";
        case TrackingSourceMode::Xreal3DoF:   return "XREAL xbx 3DoF";
        case TrackingSourceMode::TrackIR6DoF: return "TrackIR 5 6DoF";
        case TrackingSourceMode::Hybrid:      return "Hybrid (TrackIR 5 + XREAL IMU)";
    }
    return "Unknown";
}

struct PoseSnapshot {
    float yaw_deg = 0.0f;
    float pitch_deg = 0.0f;
    float roll_deg = 0.0f;
    float x_mm = 0.0f;
    float y_mm = 0.0f;
    float z_mm = 0.0f;

    bool valid = false;
    bool has_6dof = false;
    bool xreal_connected = false;
    bool trackir_connected = false;
    bool trackir_locked = false;
    uint64_t xreal_samples = 0;
    uint64_t tir_frames = 0;
    uint64_t menu_clicks = 0;
    TrackingSourceMode active_backend = TrackingSourceMode::Auto;
};

struct GlassButtonEvent {
    uint8_t button = 0;  // 1=Menu/X, 2=Up/+, 3=Down/-
    uint8_t event = 0;   // 16=down, 17=up, 1=click, 3=long press
};

class TrackingManager {
public:
    TrackingManager();
    ~TrackingManager();

    TrackingManager(const TrackingManager&) = delete;
    TrackingManager& operator=(const TrackingManager&) = delete;

    void start();
    void stop();

    void set_source_mode(TrackingSourceMode mode);
    TrackingSourceMode source_mode() const;

    void set_profile(const TrackingProfile& profile);
    TrackingProfile profile() const;

    void set_rotation_only_3dof(bool enabled);
    bool rotation_only_3dof() const { return rotation_only_3dof_.load(); }

    void set_paused(bool paused) { paused_.store(paused); }
    bool is_paused() const { return paused_.load(); }

    void recenter();

    // Thread-safe, sub-microsecond read for X-Plane flight loop.
    PoseSnapshot get_pose() const;

    // Drain any queued log lines to flush on X-Plane's main thread via XPLMDebugString.
    std::vector<std::string> drain_logs();

    // Drain any queued XREAL glasses physical button events for main-thread XPLM handling.
    std::vector<GlassButtonEvent> drain_button_events();

private:
    void push_log(const std::string& msg);
    void supervisor_loop();
    void tir_reader_loop();

    struct Impl;
    Impl* impl_ = nullptr;

    std::atomic<bool> running_{false};
    std::atomic<bool> stop_requested_{false};
    std::atomic<int> requested_mode_{static_cast<int>(TrackingSourceMode::Auto)};
    std::atomic<bool> rotation_only_3dof_{false};
    std::atomic<bool> paused_{false};

    std::thread supervisor_thread_;
    std::thread tir_thread_;
    std::atomic<bool> tir_thread_active_{false};
    std::atomic<bool> tir_stop_requested_{false};

    mutable std::mutex profile_mu_;
    TrackingProfile profile_;

    mutable std::mutex log_mu_;
    std::vector<std::string> pending_logs_;

    mutable std::mutex btn_mu_;
    std::vector<GlassButtonEvent> pending_buttons_;
};

}  // namespace xbx_headtrack
