#include "xbx_headtrack/tracking_manager.hpp"

#include "xbx_headtrack/math3d.hpp"
#include "trackir5/device.hpp"
#include "xreal_xbx/ahrs.hpp"
#include "xreal_xbx/device.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>

namespace xbx_headtrack {

struct TrackingManager::Impl {
    // XREAL xbx state
    xreal_xbx::Device xreal_dev;
    mutable std::mutex xreal_mu;
    xreal_xbx::Ahrs3DoF xreal_ahrs;
    std::atomic<bool> xreal_connected{false};
    std::atomic<uint64_t> menu_clicks{0};
    std::atomic<uint64_t> xreal_connect_ns{0};

    // TrackIR 5 state
    mutable std::mutex tir_mu;
    HeadTrackingPipeline tir_pipeline;
    HeadPose6DoFOutput tir_pose{};
    bool tir_has_pose = false;
    std::atomic<bool> tir_connected{false};
    std::atomic<bool> tir_locked{false};
    std::atomic<uint64_t> tir_frames{0};

    // Hybrid drift anchor: slowly aligns IMU yaw to optical TrackIR 5 yaw
    mutable std::mutex hybrid_mu;
    double hybrid_yaw_corr_deg = 0.0;
    uint64_t hybrid_last_ns = 0;
};

TrackingManager::TrackingManager()
    : impl_(new Impl()),
      profile_(TrackingProfile::make_xreal_xbx_1to1()) {}

TrackingManager::~TrackingManager() {
    stop();
    delete impl_;
    impl_ = nullptr;
}

void TrackingManager::push_log(const std::string& msg) {
    std::lock_guard<std::mutex> lk(log_mu_);
    if (pending_logs_.size() < 128) {
        pending_logs_.push_back(msg);
    }
}

std::vector<std::string> TrackingManager::drain_logs() {
    std::lock_guard<std::mutex> lk(log_mu_);
    std::vector<std::string> out;
    out.swap(pending_logs_);
    return out;
}

std::vector<GlassButtonEvent> TrackingManager::drain_button_events() {
    std::lock_guard<std::mutex> lk(btn_mu_);
    std::vector<GlassButtonEvent> out;
    out.swap(pending_buttons_);
    return out;
}

void TrackingManager::set_source_mode(TrackingSourceMode mode) {
    requested_mode_.store(static_cast<int>(mode));
    push_log(std::string("Source mode set to: ") + source_mode_name(mode));
}

TrackingSourceMode TrackingManager::source_mode() const {
    return static_cast<TrackingSourceMode>(requested_mode_.load());
}

void TrackingManager::set_profile(const TrackingProfile& profile) {
    std::lock_guard<std::mutex> lk(profile_mu_);
    profile_ = profile;
}

TrackingProfile TrackingManager::profile() const {
    std::lock_guard<std::mutex> lk(profile_mu_);
    return profile_;
}

void TrackingManager::set_rotation_only_3dof(bool enabled) {
    rotation_only_3dof_.store(enabled);
    std::lock_guard<std::mutex> lk(impl_->tir_mu);
    impl_->tir_pipeline.set_rotation_only_3dof(enabled);
}

void TrackingManager::recenter() {
    {
        std::lock_guard<std::mutex> lk(impl_->xreal_mu);
        impl_->xreal_ahrs.recenter();
    }
    {
        std::lock_guard<std::mutex> lk(impl_->tir_mu);
        impl_->tir_pipeline.recenter();
    }
    {
        std::lock_guard<std::mutex> lk(impl_->hybrid_mu);
        impl_->hybrid_yaw_corr_deg = 0.0;
    }
}

void TrackingManager::start() {
    if (running_.exchange(true)) return;
    stop_requested_.store(false);
    tir_stop_requested_.store(false);
    supervisor_thread_ = std::thread(&TrackingManager::supervisor_loop, this);
}

void TrackingManager::stop() {
    if (!running_.exchange(false)) return;
    stop_requested_.store(true);
    tir_stop_requested_.store(true);

    if (supervisor_thread_.joinable()) {
        supervisor_thread_.join();
    }
    if (tir_thread_.joinable()) {
        tir_thread_.join();
    }

    // Ensure XREAL xbx is closed cleanly (stops IMU + heartbeat, preserves DP video).
    impl_->xreal_dev.close();
    impl_->xreal_connected.store(false);
    impl_->tir_connected.store(false);
    impl_->tir_locked.store(false);
}

void TrackingManager::supervisor_loop() {
    using clock = std::chrono::steady_clock;
    uint64_t last_xreal_pkts = 0;
    auto last_xreal_progress = clock::now();
    bool logged_no_device = false;

    while (!stop_requested_.load()) {
        const auto mode = source_mode();
        const bool want_xreal = (mode != TrackingSourceMode::TrackIR6DoF);
        const bool want_tir   = (mode != TrackingSourceMode::Xreal3DoF);

        // --- 1. Manage XREAL xbx connection ---
        if (!want_xreal && impl_->xreal_connected.load()) {
            impl_->xreal_dev.close();
            impl_->xreal_connected.store(false);
            push_log("XREAL xbx closed (disabled by source mode).");
        } else if (want_xreal && !impl_->xreal_connected.load()) {
            const auto ifaces = xreal_xbx::Device::enumerate();
            if (!ifaces.empty()) {
                impl_->xreal_connect_ns.store(xreal_xbx::monotonic_time_ns());
                impl_->xreal_dev.set_button_callback([this](const xreal_xbx::ButtonEvent& ev) {
                    // Ignore any stale queued button press within 600 ms of connect.
                    const uint64_t since_ns =
                        (ev.host_monotonic_ns >= impl_->xreal_connect_ns.load())
                            ? (ev.host_monotonic_ns - impl_->xreal_connect_ns.load())
                            : 0;
                    if (since_ns < 600'000'000ULL) return;

                    if (ev.button == 1 && ev.event == 1) {
                        impl_->menu_clicks.fetch_add(1, std::memory_order_relaxed);
                    }

                    std::lock_guard<std::mutex> lk(btn_mu_);
                    if (pending_buttons_.size() < 64) {
                        pending_buttons_.push_back({ev.button, ev.event});
                    }
                });
                if (impl_->xreal_dev.open_mcu(true)) {
                    {
                        std::lock_guard<std::mutex> lk(impl_->xreal_mu);
                        impl_->xreal_ahrs.reset();
                    }
                    if (impl_->xreal_dev.start_imu([this](const xreal_xbx::ImuSample& s) {
                            std::lock_guard<std::mutex> lk(impl_->xreal_mu);
                            impl_->xreal_ahrs.update(s);
                        })) {
                        impl_->xreal_connected.store(true);
                        last_xreal_pkts = 0;
                        last_xreal_progress = clock::now();
                        logged_no_device = false;
                        char buf[256];
                        std::snprintf(
                            buf, sizeof(buf),
                            "XREAL xbx connected (PID 0x%04X, fw=%s) — 1 kHz 3DoF IMU active.",
                            impl_->xreal_dev.product_id(),
                            impl_->xreal_dev.firmware_version().c_str());
                        push_log(buf);
                    } else {
                        push_log("XREAL xbx IMU start failed: " + impl_->xreal_dev.last_error());
                        impl_->xreal_dev.close();
                    }
                } else {
                    push_log("XREAL xbx MCU open failed: " + impl_->xreal_dev.last_error());
                }
            }
        } else if (want_xreal && impl_->xreal_connected.load()) {
            const uint64_t pkts = impl_->xreal_dev.imu_packet_count();
            if (pkts != last_xreal_pkts) {
                last_xreal_pkts = pkts;
                last_xreal_progress = clock::now();
            } else {
                const auto stalled_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                    clock::now() - last_xreal_progress).count();
                if (stalled_ms > 2500) {
                    push_log("XREAL xbx IMU stream stalled/disconnected — closing for auto-reconnect.");
                    impl_->xreal_dev.close();
                    impl_->xreal_connected.store(false);
                }
            }
        }

        // --- 2. Manage TrackIR 5 worker thread ---
        if (!want_tir && tir_thread_active_.load()) {
            tir_stop_requested_.store(true);
            if (tir_thread_.joinable()) tir_thread_.join();
            tir_thread_active_.store(false);
            tir_stop_requested_.store(false);
        } else if (want_tir && !tir_thread_active_.load()) {
            // Quick read-only USB probe before spawning TrackIR 5 worker
            trackir5::Device probe;
            const auto devs = probe.enumerate();
            if (!devs.empty()) {
                if (tir_thread_.joinable()) tir_thread_.join();
                tir_stop_requested_.store(false);
                tir_thread_active_.store(true);
                logged_no_device = false;
                tir_thread_ = std::thread(&TrackingManager::tir_reader_loop, this);
            }
        }

        if (!impl_->xreal_connected.load() && !impl_->tir_connected.load() && !logged_no_device) {
            push_log("Waiting for head tracker hardware (XREAL xbx or TrackIR 5)...");
            logged_no_device = true;
        }

        // Sleep in short slices so stop() returns promptly (< 50 ms).
        for (int i = 0; i < 20 && !stop_requested_.load(); ++i) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
        }
    }
}

void TrackingManager::tir_reader_loop() {
    trackir5::Device dev;
    std::string err;

    if (!dev.open(0, &err)) {
        push_log("TrackIR 5 open failed: " + err);
        tir_thread_active_.store(false);
        return;
    }

    const uint16_t pid = dev.info().pid;
    const std::string fw_path = trackir5::Device::default_firmware_path(pid);
    trackir5::StatusReply status{};
    if (!dev.ensure_firmware_loaded(fw_path, false, &status, &err)) {
        push_log("TrackIR 5 firmware load failed (" + fw_path + "): " + err);
        dev.close();
        tir_thread_active_.store(false);
        return;
    }

    trackir5::CameraConfig cfg{};
    cfg.threshold = 150;
    cfg.exposure = 479;
    cfg.ir_intensity = 10;
    cfg.status_led_mask = trackir5::kLedRightGreen;
    cfg.status_led_bright = 0;
    cfg.video_mode = trackir5::VideoMode::PrecisionSegment;

    if (!dev.configure(cfg, &err) || !dev.start_streaming(&err)) {
        push_log("TrackIR 5 configure/start failed: " + err);
        dev.stop_and_shutdown(true);
        dev.close();
        tir_thread_active_.store(false);
        return;
    }

    {
        std::lock_guard<std::mutex> lk(impl_->tir_mu);
        impl_->tir_pipeline.reset();
        impl_->tir_pipeline.set_reacquire_confirm_sec(3.0);
        impl_->tir_pipeline.set_rotation_only_3dof(rotation_only_3dof_.load());
        impl_->tir_has_pose = false;
    }
    impl_->tir_connected.store(true);
    push_log("TrackIR 5 connected (PID 0x0158) — 120 Hz 6DoF optical tracking active.");

    auto last_t = std::chrono::steady_clock::now();
    trackir5::Frame frame{};
    std::vector<Blob2D> blobs;
    blobs.reserve(16);
    uint8_t last_led_mask = trackir5::kLedRightGreen;

    while (!stop_requested_.load() && !tir_stop_requested_.load()) {
        const int rc = dev.read_frame(frame, 100, nullptr, &err);
        if (rc == 1) {
            impl_->tir_frames.fetch_add(1, std::memory_order_relaxed);
            const auto now = std::chrono::steady_clock::now();
            double dt = std::chrono::duration<double>(now - last_t).count();
            last_t = now;
            if (dt <= 0.0005 || dt > 0.25) dt = 1.0 / 120.0;

            blobs.clear();
            for (const auto& b : frame.blobs) {
                blobs.push_back({b.x, b.y, static_cast<double>(b.area)});
            }

            std::optional<HeadPose6DoFOutput> out;
            {
                std::lock_guard<std::mutex> lk(impl_->tir_mu);
                out = impl_->tir_pipeline.update(blobs, dt, true);
                if (out.has_value()) {
                    impl_->tir_pose = *out;
                    impl_->tir_has_pose = true;
                }
            }
            const bool locked = out.has_value() && out->tracking_valid;
            impl_->tir_locked.store(locked);

            const uint8_t desired_led = paused_.load()
                ? trackir5::kLedRed
                : (locked ? trackir5::kLedBothGreen : trackir5::kLedRightGreen);
            if (desired_led != last_led_mask) {
                dev.set_status_leds(desired_led, 0);
                last_led_mask = desired_led;
            }

            // Update Hybrid yaw drift anchor when both XREAL IMU and TrackIR 5 are locked
            if (locked && impl_->xreal_connected.load() && std::fabs(out->yaw_deg) < 45.0) {
                xreal_xbx::Pose3DoF xp{};
                {
                    std::lock_guard<std::mutex> lk(impl_->xreal_mu);
                    xp = impl_->xreal_ahrs.pose();
                }
                if (xp.sample_count > 0) {
                    std::lock_guard<std::mutex> lk(impl_->hybrid_mu);
                    const double err_yaw = wrap_deg(out->yaw_deg - (xp.yaw_deg + impl_->hybrid_yaw_corr_deg));
                    const double alpha = 1.0 - std::exp(-dt / 2.0);  // tau = 2.0 s gentle drift pull
                    impl_->hybrid_yaw_corr_deg = wrap_deg(impl_->hybrid_yaw_corr_deg + alpha * err_yaw);
                }
            }
        } else if (rc < 0) {
            push_log("TrackIR 5 USB disconnect/stall — shutting down handle for auto-reconnect.");
            break;
        }
    }

    // Mandatory clean shutdown: IR LEDs & status LEDs OFF, idle FPGA!
    dev.stop_and_shutdown(true);
    dev.close();
    impl_->tir_connected.store(false);
    impl_->tir_locked.store(false);
    push_log("TrackIR 5 stopped cleanly (IR LEDs OFF).");
    tir_thread_active_.store(false);
}

PoseSnapshot TrackingManager::get_pose() const {
    PoseSnapshot snap{};
    snap.xreal_connected = impl_->xreal_connected.load();
    snap.trackir_connected = impl_->tir_connected.load();
    snap.trackir_locked = impl_->tir_locked.load();
    snap.tir_frames = impl_->tir_frames.load(std::memory_order_relaxed);
    snap.menu_clicks = impl_->menu_clicks.load(std::memory_order_relaxed);

    xreal_xbx::Pose3DoF xp{};
    if (snap.xreal_connected) {
        std::lock_guard<std::mutex> lk(impl_->xreal_mu);
        xp = impl_->xreal_ahrs.pose();
    }
    snap.xreal_samples = xp.sample_count;

    HeadPose6DoFOutput tp{};
    bool tir_has_pose = false;
    if (snap.trackir_connected) {
        std::lock_guard<std::mutex> lk(impl_->tir_mu);
        tp = impl_->tir_pose;
        tir_has_pose = impl_->tir_has_pose;
    }

    const auto mode = source_mode();
    const bool xreal_ready = snap.xreal_connected && xp.sample_count > 0;
    const bool tir_ready = snap.trackir_connected && tir_has_pose;

    // Select active backend per D-016 & D-017
    TrackingSourceMode chosen = TrackingSourceMode::Auto;
    if (mode == TrackingSourceMode::Xreal3DoF) {
        chosen = TrackingSourceMode::Xreal3DoF;
    } else if (mode == TrackingSourceMode::TrackIR6DoF) {
        chosen = TrackingSourceMode::TrackIR6DoF;
    } else if (mode == TrackingSourceMode::Hybrid) {
        chosen = (xreal_ready && tir_ready) ? TrackingSourceMode::Hybrid
               : xreal_ready                ? TrackingSourceMode::Xreal3DoF
                                            : TrackingSourceMode::TrackIR6DoF;
    } else {
        // Auto: Hybrid if both ready, XREAL 3DoF if XREAL ready, TrackIR 6DoF if TrackIR ready
        if (xreal_ready && tir_ready) {
            chosen = TrackingSourceMode::Hybrid;
        } else if (xreal_ready) {
            chosen = TrackingSourceMode::Xreal3DoF;
        } else if (tir_ready) {
            chosen = TrackingSourceMode::TrackIR6DoF;
        }
    }

    snap.active_backend = chosen;

    double raw_yaw = 0.0, raw_pitch = 0.0, raw_roll = 0.0;
    double raw_x = 0.0, raw_y = 0.0, raw_z = 0.0;

    if (chosen == TrackingSourceMode::Xreal3DoF && xreal_ready) {
        raw_yaw = xp.yaw_deg;
        raw_pitch = xp.pitch_deg;
        raw_roll = xp.roll_deg;
        snap.valid = true;
        snap.has_6dof = false;
    } else if (chosen == TrackingSourceMode::TrackIR6DoF && tir_ready) {
        raw_yaw = tp.yaw_deg;
        raw_pitch = tp.pitch_deg;
        raw_roll = tp.roll_deg;
        raw_x = tp.x_mm;
        raw_y = tp.y_mm;
        raw_z = tp.z_mm;
        snap.valid = true;
        snap.has_6dof = !rotation_only_3dof_.load();
    } else if (chosen == TrackingSourceMode::Hybrid && xreal_ready && tir_ready) {
        double yaw_corr = 0.0;
        {
            std::lock_guard<std::mutex> lk(impl_->hybrid_mu);
            yaw_corr = impl_->hybrid_yaw_corr_deg;
        }
        raw_yaw = wrap_deg(static_cast<double>(xp.yaw_deg) + yaw_corr);
        raw_pitch = xp.pitch_deg;
        raw_roll = xp.roll_deg;
        raw_x = tp.x_mm;
        raw_y = tp.y_mm;
        raw_z = tp.z_mm;
        snap.valid = true;
        snap.has_6dof = !rotation_only_3dof_.load();
    } else {
        snap.valid = false;
        return snap;
    }

    // Apply response curve profile
    double out_yaw = 0.0, out_pitch = 0.0, out_roll = 0.0;
    double out_x = 0.0, out_y = 0.0, out_z = 0.0;
    {
        std::lock_guard<std::mutex> lk(profile_mu_);
        profile_.map_6dof(raw_yaw, raw_pitch, raw_roll, raw_x, raw_y, raw_z,
                          out_yaw, out_pitch, out_roll, out_x, out_y, out_z);
    }

    snap.yaw_deg = static_cast<float>(out_yaw);
    snap.pitch_deg = static_cast<float>(out_pitch);
    snap.roll_deg = static_cast<float>(out_roll);
    if (snap.has_6dof) {
        snap.x_mm = static_cast<float>(out_x);
        snap.y_mm = static_cast<float>(out_y);
        snap.z_mm = static_cast<float>(out_z);
    } else {
        snap.x_mm = 0.0f;
        snap.y_mm = 0.0f;
        snap.z_mm = 0.0f;
    }

    return snap;
}

}  // namespace xbx_headtrack
