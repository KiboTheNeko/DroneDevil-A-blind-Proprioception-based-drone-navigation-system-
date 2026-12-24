#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace drone_est {

struct ForwardIrConfig {
    float min_range_m = 0.04f;
    float max_range_m = 0.80f;
    float warn_dist_m = 0.45f;
    float stop_dist_m = 0.22f;
    float max_brake_pitch_rad = 0.20f;
    float lpf_alpha = 0.25f;
};

struct ForwardIrState {
    float dist_m = 0.80f;
    bool obstacle_near = false;
    bool braking = false;
    float pitch_override_rad = 0.0f;
};

class ForwardIrGuard {
public:
    explicit ForwardIrGuard(const ForwardIrConfig& cfg = {}) : cfg_(cfg), dist_lpf_(cfg.max_range_m) {}

    ForwardIrState filterPitch(float raw_ir_m, float desired_pitch_rad) {
        const float clamped = std::clamp(raw_ir_m, cfg_.min_range_m, cfg_.max_range_m);
        dist_lpf_ += cfg_.lpf_alpha * (clamped - dist_lpf_);

        ForwardIrState out;
        out.dist_m = dist_lpf_;
        out.pitch_override_rad = desired_pitch_rad;

        if (dist_lpf_ < cfg_.warn_dist_m) {
            out.obstacle_near = true;
            const float span = std::max(0.05f, cfg_.warn_dist_m - cfg_.stop_dist_m);
            const float allow_frac = std::clamp((dist_lpf_ - cfg_.stop_dist_m) / span, 0.0f, 1.0f);
            out.pitch_override_rad = std::min(desired_pitch_rad, allow_frac * std::max(0.0f, desired_pitch_rad));
        }
        if (dist_lpf_ < cfg_.stop_dist_m) {
            out.braking = true;
            const float pen = std::clamp((cfg_.stop_dist_m - dist_lpf_) /
                                         std::max(0.04f, cfg_.stop_dist_m - cfg_.min_range_m), 0.0f, 1.0f);
            out.pitch_override_rad = std::min(out.pitch_override_rad, -pen * cfg_.max_brake_pitch_rad);
        }
        return out;
    }

private:
    ForwardIrConfig cfg_;
    float dist_lpf_ = 0.80f;
};

struct AeroCurrentConfig {
    float v_bus_nom = 3.9f;        // 1S LiPo nominal
    float i_idle_a = 0.08f;        // 8520 coreless no-load current
    float k_i = 18.0f;             // Calibrate on static thrust stand: I = i_idle + k_i * T^(3/2) / V
    float lpf_alpha = 0.15f;
    float ige_drop_thresh_a = -0.10f;
    float asym_thresh_a = 0.14f;
};

enum class AeroRegime : uint8_t {
    FreeAir = 0,
    GroundOrCeilingEffect,
    FrontWallOrHeadwind,
    LateralWallOrCrosswind
};

struct AeroCurrentOutput {
    std::array<float, 4> i_meas_a{};
    std::array<float, 4> i_delta_a{};
    float mean_delta_a = 0.0f;
    float diff_front_rear_a = 0.0f;
    float diff_left_right_a = 0.0f;
    float power_total_w = 0.0f;
    AeroRegime regime = AeroRegime::FreeAir;
};

class MotorCurrentAeroObserver {
public:
    explicit MotorCurrentAeroObserver(const AeroCurrentConfig& cfg = {}) : cfg_(cfg) {}

    AeroCurrentOutput update(const std::array<float, 4>& i_meas_a,
                             const std::array<float, 4>& thrust_per_motor_n,
                             float v_bus_v) {
        const float safe_v = std::max(v_bus_v, 3.0f);
        AeroCurrentOutput out;
        out.i_meas_a = i_meas_a;
        float sum_delta = 0.0f, sum_i = 0.0f;

        for (size_t i = 0; i < 4; ++i) {
            const float t = std::max(0.0f, thrust_per_motor_n[i]);
            const float i_nom = cfg_.i_idle_a + cfg_.k_i * (t * std::sqrt(t)) / safe_v;
            const float delta = i_meas_a[i] - i_nom;
            delta_lpf_[i] += cfg_.lpf_alpha * (delta - delta_lpf_[i]);
            out.i_delta_a[i] = delta_lpf_[i];
            sum_delta += delta_lpf_[i];
            sum_i += i_meas_a[i];
        }
        out.mean_delta_a = 0.25f * sum_delta;
        out.diff_front_rear_a = (delta_lpf_[0] + delta_lpf_[3]) - (delta_lpf_[1] + delta_lpf_[2]);
        out.diff_left_right_a = (delta_lpf_[0] + delta_lpf_[1]) - (delta_lpf_[2] + delta_lpf_[3]);
        out.power_total_w = sum_i * safe_v;

        if (std::fabs(out.diff_front_rear_a) > cfg_.asym_thresh_a) out.regime = AeroRegime::FrontWallOrHeadwind;
        else if (std::fabs(out.diff_left_right_a) > cfg_.asym_thresh_a) out.regime = AeroRegime::LateralWallOrCrosswind;
        else if (out.mean_delta_a < cfg_.ige_drop_thresh_a) out.regime = AeroRegime::GroundOrCeilingEffect;
        else out.regime = AeroRegime::FreeAir;
        return out;
    }

private:
    AeroCurrentConfig cfg_;
    std::array<float, 4> delta_lpf_{};
};

} // namespace drone_est
