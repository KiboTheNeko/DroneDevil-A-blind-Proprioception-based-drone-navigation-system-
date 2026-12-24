#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace drone_est {

struct TofMeasurement {
    uint64_t timestamp_us = 0;
    float range_m = 0.0f;         // Raw ToF distance along sensor axis
    float hw_sigma_m = 0.015f;    // Sensor-reported uncertainty
    bool valid = false;
};

struct KfConfig {
    float dt_nominal_s = 0.004f;          // 250 Hz Webots basicTimeStep=4ms
    float tof_delay_s = 0.020f;           // 20 ms VL53L1X I2C + integration lag
    float max_tof_range_m = 3.8f;
    float min_cos_tilt = 0.5f;

    float q_accel_base = 0.25f;
    float q_bias = 2e-4f;
    float r_tof_base = 0.0004f;

    float iae_alpha = 0.92f;
    float r_min = 1e-4f;
    float r_max = 0.25f;
    float q_accel_min = 0.05f;
    float q_accel_max = 10.0f;

    float mahalanobis_gate_sq = 12.25f;   // 3.5 sigma floor-step rejection
    float floor_step_gate_m = 0.18f;      // Hold active rejection even as P grows open-loop
    uint8_t max_consecutive_rejects = 25; // ~0.5 s at 50 Hz before accepting permanent surface shift
};

struct KfDiagnostics {
    float z_m = 0.0f;
    float vz_mps = 0.0f;
    float bias_mps2 = 0.0f;
    float innovation_m = 0.0f;
    float mahalanobis_sq = 0.0f;
    float r_adapted = 0.0f;
    float q_accel_adapted = 0.0f;
    bool tof_accepted = false;
};

class AdaptiveAltitudeKF {
public:
    static constexpr size_t kHistorySize = 32;

    explicit AdaptiveAltitudeKF(const KfConfig& cfg = {}) : cfg_(cfg) {
        reset(0.0f);
    }

    void reset(float initial_z_m = 0.0f) {
        x_ = {initial_z_m, 0.0f, 0.0f};
        P_ = {{
            {0.02f, 0.0f, 0.0f},
            {0.0f, 0.05f, 0.0f},
            {0.0f, 0.0f, 0.05f}
        }};
        r_adapt_ = cfg_.r_tof_base;
        q_accel_adapt_ = cfg_.q_accel_base;
        innov_var_ema_ = cfg_.r_tof_base;
        accel_mean_ema_ = 0.0f;
        accel_var_ema_ = cfg_.q_accel_base;
        consecutive_rejects_ = 0;
        hist_head_ = 0;
        hist_count_ = 0;
        last_az_world_ = 0.0f;
        diag_ = {};
        diag_.z_m = initial_z_m;
    }

    void predict(uint64_t timestamp_us, float az_world_mps2, float dt_s) {
        if (!std::isfinite(az_world_mps2) || dt_s <= 0.0f || dt_s > 0.1f) {
            return;
        }
        last_az_world_ = az_world_mps2;

        // Online IMU vibration tracker -> adapt Q_accel
        const float diff = az_world_mps2 - accel_mean_ema_;
        accel_mean_ema_ += 0.02f * diff;
        accel_var_ema_ = 0.98f * accel_var_ema_ + 0.02f * (diff * diff);
        q_accel_adapt_ = std::clamp(cfg_.q_accel_base + 0.25f * accel_var_ema_,
                                    cfg_.q_accel_min, cfg_.q_accel_max);

        // State propagation
        const float a_corr = az_world_mps2 - x_[2];
        const float dt2 = 0.5f * dt_s * dt_s;
        x_[0] += x_[1] * dt_s + a_corr * dt2;
        x_[1] += a_corr * dt_s;

        // Covariance propagation
        const std::array<std::array<float, 3>, 3> F = {{
            {1.0f, dt_s, -dt2},
            {0.0f, 1.0f, -dt_s},
            {0.0f, 0.0f, 1.0f}
        }};

        std::array<std::array<float, 3>, 3> FP{};
        for (size_t i = 0; i < 3; ++i) {
            for (size_t j = 0; j < 3; ++j) {
                FP[i][j] = F[i][0] * P_[0][j] + F[i][1] * P_[1][j] + F[i][2] * P_[2][j];
            }
        }

        std::array<std::array<float, 3>, 3> P_next{};
        for (size_t i = 0; i < 3; ++i) {
            for (size_t j = 0; j < 3; ++j) {
                P_next[i][j] = FP[i][0] * F[j][0] + FP[i][1] * F[j][1] + FP[i][2] * F[j][2];
            }
        }

        const float dt3 = dt_s * dt_s * dt_s;
        const float dt4 = dt3 * dt_s;
        P_next[0][0] += 0.25f * dt4 * q_accel_adapt_;
        P_next[0][1] += 0.50f * dt3 * q_accel_adapt_;
        P_next[1][0] += 0.50f * dt3 * q_accel_adapt_;
        P_next[1][1] += dt_s * dt_s * q_accel_adapt_;
        P_next[2][2] += cfg_.q_bias * dt_s;

        enforceSymmetry(P_next);
        P_ = P_next;

        history_[hist_head_] = {timestamp_us, x_[0]};
        hist_head_ = (hist_head_ + 1) % kHistorySize;
        if (hist_count_ < kHistorySize) {
            ++hist_count_;
        }

        syncDiagnostics(diag_.tof_accepted);
    }

    bool updateTof(const TofMeasurement& meas, float cos_tilt) {
        if (!meas.valid || !std::isfinite(meas.range_m) ||
            meas.range_m <= 0.0f || meas.range_m > cfg_.max_tof_range_m ||
            cos_tilt < cfg_.min_cos_tilt) {
            syncDiagnostics(false);
            return false;
        }

        const float z_meas = meas.range_m * cos_tilt;
        const uint64_t delay_us = static_cast<uint64_t>(cfg_.tof_delay_s * 1e6f);
        const uint64_t target_ts = (meas.timestamp_us > delay_us) ? (meas.timestamp_us - delay_us) : 0;
        const float z_delayed = lookupDelayedZ(target_ts);

        const float nu = z_meas - z_delayed;
        const float tilt_scale = 1.0f / (cos_tilt * cos_tilt);
        const float hw_var = std::max(meas.hw_sigma_m * meas.hw_sigma_m, cfg_.r_tof_base);
        const float r_prior = std::clamp(std::max(r_adapt_, hw_var) * tilt_scale,
                                         cfg_.r_min, cfg_.r_max);

        const float S = P_[0][0] + r_prior;
        if (S <= 1e-9f) {
            return false;
        }

        const float mahal_sq = (nu * nu) / S;
        diag_.innovation_m = nu;
        diag_.mahalanobis_sq = mahal_sq;

        const bool step_reject = (consecutive_rejects_ > 0) && (std::fabs(nu) > cfg_.floor_step_gate_m);
        if ((mahal_sq > cfg_.mahalanobis_gate_sq || step_reject) &&
            consecutive_rejects_ < cfg_.max_consecutive_rejects) {
            ++consecutive_rejects_;
            syncDiagnostics(false);
            return false;
        }
        consecutive_rejects_ = 0;

        const std::array<float, 3> K = {P_[0][0] / S, P_[1][0] / S, P_[2][0] / S};
        x_[0] += K[0] * nu;
        x_[1] += K[1] * nu;
        x_[2] += K[2] * nu;

        std::array<std::array<float, 3>, 3> I_KH = {{
            {1.0f - K[0], 0.0f, 0.0f},
            {-K[1],       1.0f, 0.0f},
            {-K[2],       0.0f, 1.0f}
        }};

        std::array<std::array<float, 3>, 3> tmp{};
        for (size_t i = 0; i < 3; ++i) {
            for (size_t j = 0; j < 3; ++j) {
                tmp[i][j] = I_KH[i][0] * P_[0][j] + I_KH[i][1] * P_[1][j] + I_KH[i][2] * P_[2][j];
            }
        }

        std::array<std::array<float, 3>, 3> P_upd{};
        for (size_t i = 0; i < 3; ++i) {
            for (size_t j = 0; j < 3; ++j) {
                P_upd[i][j] = tmp[i][0] * I_KH[j][0] + tmp[i][1] * I_KH[j][1] +
                              tmp[i][2] * I_KH[j][2] + K[i] * r_prior * K[j];
            }
        }
        enforceSymmetry(P_upd);
        P_ = P_upd;

        innov_var_ema_ = cfg_.iae_alpha * innov_var_ema_ + (1.0f - cfg_.iae_alpha) * (nu * nu);
        const float r_est = innov_var_ema_ - P_[0][0];
        if (r_est > 0.0f) {
            r_adapt_ = std::clamp(0.85f * r_adapt_ + 0.15f * r_est, cfg_.r_min, cfg_.r_max);
        }

        syncDiagnostics(true);
        return true;
    }

    float z() const { return x_[0]; }
    float vz() const { return x_[1]; }
    float accelBias() const { return x_[2]; }
    float correctedWorldAccelZ() const { return last_az_world_ - x_[2]; }
    const KfDiagnostics& diagnostics() const { return diag_; }

private:
    struct HistEntry {
        uint64_t timestamp_us = 0;
        float z_m = 0.0f;
    };

    float lookupDelayedZ(uint64_t target_ts) const {
        if (hist_count_ == 0) return x_[0];
        size_t best_idx = (hist_head_ + kHistorySize - 1) % kHistorySize;
        for (size_t k = 0; k < hist_count_; ++k) {
            const size_t idx = (hist_head_ + kHistorySize - 1 - k) % kHistorySize;
            best_idx = idx;
            if (history_[idx].timestamp_us <= target_ts) break;
        }
        return history_[best_idx].z_m;
    }

    static void enforceSymmetry(std::array<std::array<float, 3>, 3>& M) {
        for (size_t i = 0; i < 3; ++i) {
            M[i][i] = std::max(M[i][i], 1e-7f);
            for (size_t j = i + 1; j < 3; ++j) {
                const float avg = 0.5f * (M[i][j] + M[j][i]);
                M[i][j] = avg;
                M[j][i] = avg;
            }
        }
    }

    void syncDiagnostics(bool accepted) {
        diag_.z_m = x_[0];
        diag_.vz_mps = x_[1];
        diag_.bias_mps2 = x_[2];
        diag_.r_adapted = r_adapt_;
        diag_.q_accel_adapted = q_accel_adapt_;
        diag_.tof_accepted = accepted;
    }

    KfConfig cfg_;
    std::array<float, 3> x_{};
    std::array<std::array<float, 3>, 3> P_{};
    std::array<HistEntry, kHistorySize> history_{};
    size_t hist_head_ = 0;
    size_t hist_count_ = 0;

    float r_adapt_ = 0.0f;
    float q_accel_adapt_ = 0.0f;
    float innov_var_ema_ = 0.0f;
    float accel_mean_ema_ = 0.0f;
    float accel_var_ema_ = 0.0f;
    float last_az_world_ = 0.0f;
    uint8_t consecutive_rejects_ = 0;
    KfDiagnostics diag_{};
};

struct GroundEffectConfig {
    float mass_kg = 1.0f;
    float rotor_radius_m = 0.127f;
    float gravity_mps2 = 9.81f;

    float c_a_init = 0.35f;            // Starts slightly off true 0.50 to show online adaptation
    float c_b = 1.6f;
    float c_a_min = 0.0f;
    float c_a_max = 0.85f;

    float active_height_ratio = 3.0f;
    float min_airborne_z_m = 0.08f;        // Freeze C_a updates below contact height
    float min_airborne_thrust_frac = 0.55f; // Freeze C_a updates when thrust < 0.55*m*g
    float ca_adapt_rate = 0.20f;
    float dob_cutoff_hz = 2.0f;
    float max_res_accel_mps2 = 2.5f;
};

struct GroundEffectOutput {
    float thrust_compensated_n = 0.0f;
    float ige_ratio = 1.0f;
    float c_a_est = 0.0f;
    float residual_accel_mps2 = 0.0f;
};

class GroundEffectCompensator {
public:
    explicit GroundEffectCompensator(const GroundEffectConfig& cfg)
        : cfg_(cfg), c_a_(cfg.c_a_init) {}

    void reset() {
        c_a_ = cfg_.c_a_init;
        res_accel_lpf_ = 0.0f;
    }

    GroundEffectOutput compute(float desired_thrust_n,
                               float prev_applied_thrust_n,
                               float z_est_m,
                               float az_corr_mps2,
                               float cos_tilt,
                               float dt_s) {
        const float z_clamped = std::max(z_est_m, 0.0f);
        const float phi_z = std::exp(-(cfg_.c_b / cfg_.rotor_radius_m) * z_clamped);

        const float safe_cos = std::max(cos_tilt, 0.5f);
        const float a_oge_nom = (prev_applied_thrust_n * safe_cos) / cfg_.mass_kg - cfg_.gravity_mps2;
        const float a_dist_obs = az_corr_mps2 - a_oge_nom;

        const float a_ige_pred = (c_a_ * phi_z) * (prev_applied_thrust_n * safe_cos) / cfg_.mass_kg;
        const float a_res_inst = a_dist_obs - a_ige_pred;

        const float weight_n = cfg_.mass_kg * cfg_.gravity_mps2;
        if (z_clamped >= cfg_.min_airborne_z_m &&
            z_clamped < cfg_.active_height_ratio * cfg_.rotor_radius_m &&
            prev_applied_thrust_n >= cfg_.min_airborne_thrust_frac * weight_n &&
            dt_s > 0.0f) {
            const float regressor = phi_z * (prev_applied_thrust_n * safe_cos) / cfg_.mass_kg;
            const float norm_denom = 1.0f + regressor * regressor;
            c_a_ += (cfg_.ca_adapt_rate * regressor * a_res_inst / norm_denom) * dt_s;
            c_a_ = std::clamp(c_a_, cfg_.c_a_min, cfg_.c_a_max);
        }

        const float rc = 1.0f / (2.0f * 3.14159265f * cfg_.dob_cutoff_hz);
        const float alpha = dt_s / (rc + dt_s);
        res_accel_lpf_ += alpha * (a_res_inst - res_accel_lpf_);
        res_accel_lpf_ = std::clamp(res_accel_lpf_, -cfg_.max_res_accel_mps2, cfg_.max_res_accel_mps2);

        const float gamma_updated = 1.0f + c_a_ * phi_z;
        const float thrust_comp = std::max(0.0f, (desired_thrust_n - cfg_.mass_kg * res_accel_lpf_) / gamma_updated);

        return {thrust_comp, gamma_updated, c_a_, res_accel_lpf_};
    }

private:
    GroundEffectConfig cfg_;
    float c_a_ = 0.35f;
    float res_accel_lpf_ = 0.0f;
};

} // namespace drone_est
