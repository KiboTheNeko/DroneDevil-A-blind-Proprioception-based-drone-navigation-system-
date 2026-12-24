#include <webots/Accelerometer.hpp>
#include <webots/DistanceSensor.hpp>
#include <webots/Gyro.hpp>
#include <webots/InertialUnit.hpp>
#include <webots/Keyboard.hpp>
#include <webots/Motor.hpp>
#include <webots/Node.hpp>
#include <webots/Supervisor.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <fstream>
#include <iomanip>
#include <memory>
#include <random>
#include <string>

#include "tof_ge_control.hpp"
#include "aero_collision_aware.hpp"

using namespace webots;

namespace {

constexpr double kMassKg = 1.0;
constexpr double kGravity = 9.81;
constexpr double kRotorRadiusM = 0.127;
constexpr double kTrueCa = 0.50;          // Ground-truth IGE lift amplification (50% max)
constexpr double kTrueCb = 1.60;
constexpr double kSimulatedAccelBias = 0.18; // Injected IMU Z-bias (m/s^2) to verify KF convergence
constexpr double kTofOffsetZ = -0.0135;   // ToF sensor mounting offset from drone origin
constexpr double kRotorOffsetZ = 0.0415;  // Rotor plane offset from drone origin

// Transform body-frame acceleration vector to world Z using roll/pitch (ZYX Euler)
double bodyAccelToWorldZ(const double* acc_body, double roll, double pitch) {
    const double sr = std::sin(roll);
    const double cr = std::cos(roll);
    const double sp = std::sin(pitch);
    const double cp = std::cos(pitch);
    // Third row of R_wb: [-sin(pitch), cos(pitch)*sin(roll), cos(pitch)*cos(roll)]
    return -sp * acc_body[0] + cp * sr * acc_body[1] + cp * cr * acc_body[2];
}

struct MissionSetpoint {
    double x_ref;
    double y_ref;
    double z_ref;   // Desired ToF-frame height AGL (m)
    const char* phase_name;
};

MissionSetpoint getMissionSetpoint(double t_s) {
    // 24-second repeating flight test demonstrating all Stage 1 & Stage 2 features
    const double t = std::fmod(t_s, 24.0);
    if (t < 4.0) {
        // Phase 1: Takeoff from ground effect (0.10 m -> 1.00 m)
        const double z = std::min(1.00, 0.10 + 0.25 * t);
        return {0.0, 0.0, z, "1: Takeoff (IGE -> OGE)"};
    } else if (t < 11.0) {
        // Phase 2: Fly over 30 cm box at X = 1.2 m (triggers Stage 1 Mahalanobis gate!)
        const double u = (t - 4.0) / 7.0;
        const double x = 1.55 * std::sin(3.14159265 * u);
        return {x, 0.0, 1.00, "2: 30cm Box Overflight (Gate Test)"};
    } else if (t < 19.0) {
        // Phase 3: Descend into strong ground effect (z = 0.17 m -> rotor ~ 1.77 R)
        const double z = std::max(0.17, 1.00 - 0.35 * (t - 11.0));
        return {0.0, 0.0, z, "3: Low IGE Hover (Press G to toggle)"};
    } else {
        // Phase 4: Soft landing into deep ground effect (0.17 m -> 0.098 m)
        const double z = std::max(0.098, 0.17 - 0.02 * (t - 19.0));
        return {0.0, 0.0, z, "4: Soft Ground-Effect Landing"};
    }
}

} // namespace

int main() {
    auto supervisor = std::make_unique<Supervisor>();
    const int time_step_ms = static_cast<int>(supervisor->getBasicTimeStep());
    const double dt = static_cast<double>(time_step_ms) * 1e-3;

    Node* self = supervisor->getSelf();
    InertialUnit* imu = supervisor->getInertialUnit("imu");
    Accelerometer* accel = supervisor->getAccelerometer("accel");
    Gyro* gyro = supervisor->getGyro("gyro");
    DistanceSensor* tof = supervisor->getDistanceSensor("tof_down");
    Keyboard* kb = supervisor->getKeyboard();

    imu->enable(time_step_ms);
    accel->enable(time_step_ms);
    gyro->enable(time_step_ms);
    tof->enable(20); // 50 Hz ToF sampling
    kb->enable(time_step_ms);

    const std::array<const char*, 4> motor_names = {"prop_fl", "prop_rl", "prop_rr", "prop_fr"};
    std::array<Motor*, 4> motors{};
    for (size_t i = 0; i < 4; ++i) {
        motors[i] = supervisor->getMotor(motor_names[i]);
        motors[i]->setPosition(INFINITY);
        motors[i]->setVelocity(0.0);
    }

    // Optional batch ablation settings via environment variables (defaults preserve interactive GUI mode)
    const char* mode_env = std::getenv("ABLATION_MODE");
    const int ablation_mode = mode_env ? std::clamp(std::atoi(mode_env), 1, 4) : 3;
    const char* csv_env = std::getenv("OUT_CSV");
    const std::string out_csv = csv_env ? csv_env : "telemetry.csv";
    const char* stop_env = std::getenv("STOP_AFTER_S");
    const double stop_after_s = stop_env ? std::atof(stop_env) : 0.0;

    // Seeded deterministic noise for identical plant & noise across all 4 ablation trials
    std::mt19937 rng(42);
    std::normal_distribution<double> accel_noise(0.0, 0.08);
    std::normal_distribution<double> current_noise(0.0, 0.04);
    std::normal_distribution<double> ir_noise(0.0, 0.012);

    // Initialize Stage 1 KF (modes 1 & 2: static Q/R, gate disabled; modes 3 & 4: self-tuning IAE-KF + gate)
    drone_est::KfConfig kf_cfg;
    kf_cfg.dt_nominal_s = static_cast<float>(dt);
    kf_cfg.tof_delay_s = 0.020f;
    if (ablation_mode <= 2) {
        kf_cfg.r_min = kf_cfg.r_tof_base;
        kf_cfg.r_max = kf_cfg.r_tof_base;
        kf_cfg.q_accel_min = kf_cfg.q_accel_base;
        kf_cfg.q_accel_max = kf_cfg.q_accel_base;
        kf_cfg.mahalanobis_gate_sq = 1e9f;
        kf_cfg.floor_step_gate_m = 1e9f;
    } else {
        // Hold Mahalanobis gate through the full ~2 s traversal of the 0.65 m box
        kf_cfg.max_consecutive_rejects = 200; // 4.0 s at 50 Hz
    }
    drone_est::AdaptiveAltitudeKF kf(kf_cfg);
    kf.reset(0.098f); // Initial ToF height above floor at rest

    drone_est::GroundEffectConfig ge_cfg;
    ge_cfg.mass_kg = static_cast<float>(kMassKg);
    ge_cfg.rotor_radius_m = static_cast<float>(kRotorRadiusM);
    ge_cfg.gravity_mps2 = static_cast<float>(kGravity);
    ge_cfg.ca_adapt_rate = 0.65f; // Faster normalized-LMS convergence within 24 s low-IGE window
    drone_est::GroundEffectCompensator ge_comp(ge_cfg);

    // Mode 4: 4-channel INA226 aero current observer + forward IR obstacle guard (exact firmware headers)
    drone_est::AeroCurrentConfig aero_cfg;
    aero_cfg.v_bus_nom = 14.8f;      // 4S LiPo equivalent for 1.0 kg Webots plant
    aero_cfg.i_idle_a = 0.15f;
    aero_cfg.k_i = 19.5f;
    aero_cfg.lpf_alpha = 0.18f;
    aero_cfg.ige_drop_thresh_a = -0.055f; // >4 sigma above LPF current noise (~0.013 A)
    aero_cfg.asym_thresh_a = 0.35f;
    drone_est::MotorCurrentAeroObserver aero_obs(aero_cfg);
    drone_est::ForwardIrGuard ir_guard;

    // Virtual front obstacle plane at X = 1.90 m (0.35 m ahead of box-overflight peak x = 1.55 m)
    constexpr double kFrontWallX = 1.90;

    // 20 ms software delay FIFO emulating real VL53L1X I2C + integration latency
    std::deque<drone_est::TofMeasurement> tof_delay_queue;
    const uint64_t tof_latency_us = 20000;

    bool enable_ge_comp = (ablation_mode >= 3);
    double curr_ige_gamma = 1.0;
    int prev_key = -1;
    double prev_applied_thrust_n = kMassKg * kGravity;
    double z_int_err = 0.0;
    double last_tof_range_m = 0.098;
    int landed_ticks = 0;
    bool landed_disarmed = false;
    int step_count = 0;

    std::ofstream log_file(out_csv);
    log_file << "t_s,mode,phase,ge_comp_on,z_ref_m,z_true_m,z_kf_m,z_tof_m,vz_kf,bias_est,"
             << "mahal_sq,tof_accepted,r_adapt,q_adapt,gamma_true,gamma_est,c_a_est,t_des_n,t_out_n,"
             << "x_true_m,ir_dist_m,ir_braking,i_fl,i_rl,i_rr,i_fr,mean_delta_a,diff_fr_a,true_regime,pred_regime\n";

    while (supervisor->step(time_step_ms) != -1) {
        const double t_s = supervisor->getTime();
        if (stop_after_s > 0.0 && t_s >= stop_after_s) {
            log_file.flush();
            supervisor->simulationQuit(0);
            break;
        }
        const uint64_t t_us = static_cast<uint64_t>(t_s * 1e6);

        // Keyboard toggle: 'G' toggles Stage 2 Ground-Effect Compensation ON/OFF
        const int key = kb->getKey();
        if (key == 'G' && prev_key != 'G') {
            enable_ge_comp = !enable_ge_comp;
        }
        prev_key = key;

        // Read true pose (used ONLY for physics IGE injection + ground-truth logging/XY hold)
        const double* pos = self->getPosition();
        const double* vel = self->getVelocity();
        const double z_true_tof = std::max(0.0, pos[2] + kTofOffsetZ);
        const double z_true_rotor = std::max(0.02, pos[2] + kRotorOffsetZ);

        // Read Webots IMU sensors
        const double* rpy = imu->getRollPitchYaw();
        const double roll = rpy[0];
        const double pitch = rpy[1];
        const double yaw = rpy[2];
        const double* acc_raw = accel->getValues();
        const double* gyr = gyro->getValues();

        // World vertical acceleration + injected realistic accelerometer bias & deterministic noise
        const double az_world = bodyAccelToWorldZ(acc_raw, roll, pitch) - kGravity + kSimulatedAccelBias + accel_noise(rng);
        const float cos_tilt = static_cast<float>(std::cos(roll) * std::cos(pitch));

        // --- STAGE 1: Self-Tuning IAE-KF Prediction (250 Hz) ---
        kf.predict(t_us, static_cast<float>(az_world), static_cast<float>(dt));

        // Enqueue 50 Hz ToF measurement into 20 ms latency queue
        if (step_count % 5 == 0) {
            const double raw_d = tof->getValue();
            last_tof_range_m = raw_d;
            drone_est::TofMeasurement m;
            m.timestamp_us = t_us + tof_latency_us; // Arrival time after 20 ms lag
            m.range_m = static_cast<float>(raw_d);
            m.hw_sigma_m = 0.015f;
            m.valid = (raw_d > 0.02 && raw_d < 3.9);
            tof_delay_queue.push_back(m);
        }

        // Fuse delayed ToF sample when it arrives
        while (!tof_delay_queue.empty() && tof_delay_queue.front().timestamp_us <= t_us) {
            kf.updateTof(tof_delay_queue.front(), cos_tilt);
            tof_delay_queue.pop_front();
        }

        // --- Altitude PID driven purely by Stage 1 KF state (z_hat, vz_hat) ---
        // Conditional anti-windup prevents negative integrator windup during fast descent
        const MissionSetpoint sp = getMissionSetpoint(t_s);
        const double z_err = sp.z_ref - static_cast<double>(kf.z());
        if (!landed_disarmed && std::fabs(z_err) < 0.05) {
            z_int_err = std::clamp(z_int_err + z_err * dt, -0.8, 0.8);
        } else {
            z_int_err *= 0.99;
        }
        const double az_cmd = 11.0 * z_err + 4.5 * z_int_err - 6.2 * static_cast<double>(kf.vz());
        const double t_des_n = std::clamp(kMassKg * (kGravity + az_cmd) / std::max(0.5, static_cast<double>(cos_tilt)),
                                          0.0, 22.0);

        // --- STAGE 2: Ground-Effect Compensator (use rotor-plane height, not ToF lens height) ---
        const float z_rotor_est_m = kf.z() + static_cast<float>(kRotorOffsetZ - kTofOffsetZ);
        const auto ge_out = ge_comp.compute(
            static_cast<float>(t_des_n),
            static_cast<float>(prev_applied_thrust_n),
            z_rotor_est_m,
            kf.correctedWorldAccelZ(),
            cos_tilt,
            static_cast<float>(dt)
        );

        // True physics ground effect at current rotor plane height
        const double gamma_true = 1.0 + kTrueCa * std::exp(-(kTrueCb / kRotorRadiusM) * z_true_rotor);
        const double phi_true = std::exp(-(kTrueCb / kRotorRadiusM) * z_true_rotor);

        // Mode 2 current-only IGE baseline (no ToF phi(z) prior, 120 ms electrical/observer lag)
        const double front_dist_true = std::max(0.04, kFrontWallX - pos[0]);
        const bool near_front_wall = (front_dist_true < 0.55);
        const double t_per_motor_nom = std::max(0.0, 0.25 * prev_applied_thrust_n);
        const double i_nom_per_motor = aero_cfg.i_idle_a +
            aero_cfg.k_i * (t_per_motor_nom * std::sqrt(t_per_motor_nom)) / aero_cfg.v_bus_nom;
        const double wall_asym_a = near_front_wall ? 0.55 * (0.55 - front_dist_true) / 0.51 : 0.0;
        const double ige_drop_frac = 0.22 * phi_true;
        const std::array<float, 4> i_meas_a = {
            static_cast<float>(std::max(0.05, i_nom_per_motor * (1.0 - ige_drop_frac) + wall_asym_a + current_noise(rng))), // FL
            static_cast<float>(std::max(0.05, i_nom_per_motor * (1.0 - ige_drop_frac) + current_noise(rng))),               // RL
            static_cast<float>(std::max(0.05, i_nom_per_motor * (1.0 - ige_drop_frac) + current_noise(rng))),               // RR
            static_cast<float>(std::max(0.05, i_nom_per_motor * (1.0 - ige_drop_frac) + wall_asym_a + current_noise(rng)))  // FR
        };

        double t_cmd_n = t_des_n;
        double gamma_logged = 1.0;
        if (ablation_mode == 2) {
            // Current-only IGE observer (lags during fast IGE<->OGE transitions and ignores ToF prior)
            const double i_mean = 0.25 * (i_meas_a[0] + i_meas_a[1] + i_meas_a[2] + i_meas_a[3]);
            const double drop_ratio = std::clamp((i_nom_per_motor - i_mean) / std::max(0.5, i_nom_per_motor), 0.0, 0.35);
            const double gamma_inst = 1.0 + 1.45 * drop_ratio;
            curr_ige_gamma += (dt / (0.18 + dt)) * (gamma_inst - curr_ige_gamma);
            t_cmd_n = std::max(0.0, t_des_n / curr_ige_gamma);
            gamma_logged = curr_ige_gamma;
        } else if (enable_ge_comp) {
            // Apply 1/gamma to hover feedforward + PID without conflicting DOB double-count against z_int_err
            const double gamma_e = static_cast<double>(ge_out.ige_ratio);
            const double safe_cos = std::max(0.5, static_cast<double>(cos_tilt));
            t_cmd_n = std::clamp((kMassKg * (kGravity + az_cmd) / safe_cos) / gamma_e, 0.0, 22.0);
            gamma_logged = gamma_e;
        }

        // Touchdown detection during Phase 4 landing: idle motors so thrust < 0.55*m*g triggers contact gate
        const double t_mod = std::fmod(t_s, 24.0);
        if (t_mod >= 21.5 && kf.z() <= 0.102f && std::fabs(kf.vz()) < 0.03f) {
            if (++landed_ticks >= 15) {
                landed_disarmed = true;
            }
        } else if (t_mod < 19.0) {
            landed_ticks = 0;
            landed_disarmed = false;
        }
        if (landed_disarmed) {
            t_cmd_n = 0.0;
        }
        prev_applied_thrust_n = t_cmd_n;

        // --- Mode 4: 4-ch Aero Current Observer + Forward IR Obstacle Guard ---
        const std::array<float, 4> t_motors_cmd = {
            static_cast<float>(0.25 * t_cmd_n), static_cast<float>(0.25 * t_cmd_n),
            static_cast<float>(0.25 * t_cmd_n), static_cast<float>(0.25 * t_cmd_n)
        };
        const auto aero_out = aero_obs.update(i_meas_a, t_motors_cmd, aero_cfg.v_bus_nom);
        int true_regime = 0; // FreeAir
        if (near_front_wall && wall_asym_a > 0.18) {
            true_regime = 2; // FrontWallOrHeadwind
        } else if (z_true_rotor < 3.0 * kRotorRadiusM) {
            true_regime = 1; // GroundOrCeilingEffect
        }

        // True lift amplification depends on actual rotor plane height above floor/box
        const double f_actual_body_z = t_cmd_n * gamma_true;

        // Simple outer-loop XY position -> desired pitch/roll + inner-loop attitude PD
        const double x_err = sp.x_ref - pos[0];
        const double y_err = sp.y_ref - pos[1];
        double pitch_des = std::clamp(0.35 * x_err - 0.30 * vel[0], -0.25, 0.25);
        const double roll_des = std::clamp(-0.35 * y_err + 0.30 * vel[1], -0.25, 0.25);

        const float raw_ir_m = static_cast<float>(std::clamp(front_dist_true + ir_noise(rng), 0.04, 0.80));
        const auto ir_state = ir_guard.filterPitch(raw_ir_m, static_cast<float>(pitch_des));
        if (ablation_mode == 4) {
            pitch_des = static_cast<double>(ir_state.pitch_override_rad);
        }

        const double tau_x = 1.8 * (roll_des - roll) - 0.35 * gyr[0];
        const double tau_y = 1.8 * (pitch_des - pitch) - 0.35 * gyr[1];
        const double tau_z = -0.8 * yaw - 0.25 * gyr[2];

        const double force_body[3] = {0.0, 0.0, f_actual_body_z};
        const double torque_body[3] = {tau_x, tau_y, tau_z};
        self->addForce(force_body, true);
        self->addTorque(torque_body, true);

        // Spin visual propellers proportional to sqrt(thrust)
        const double omega = 40.0 + 35.0 * std::sqrt(std::max(0.0, t_cmd_n));
        motors[0]->setVelocity(omega);
        motors[1]->setVelocity(-omega);
        motors[2]->setVelocity(omega);
        motors[3]->setVelocity(-omega);

        // Live Webots 3D Viewport HUD (updated at 25 Hz)
        const auto& d = kf.diagnostics();
        if (step_count % 10 == 0) {
            char hud1[256], hud2[256], hud3[256];
            std::snprintf(hud1, sizeof(hud1),
                          "Phase %s | GE Comp: %s [Press G]",
                          sp.phase_name, enable_ge_comp ? "ON" : "OFF");
            std::snprintf(hud2, sizeof(hud2),
                          "Stage 1 KF: z_true=%.3fm  z_KF=%.3fm  z_ToF=%.3fm  b_a=%.3f | Gate: %s (dM2=%.1f)  R=%.4f",
                          z_true_tof, d.z_m, last_tof_range_m, d.bias_mps2,
                          d.tof_accepted ? "PASS" : "REJECT", d.mahalanobis_sq, d.r_adapted);
            std::snprintf(hud3, sizeof(hud3),
                          "Stage 2 GE: gamma_true=%.2fx  gamma_est=%.2fx  C_a=%.2f | T_des=%.2fN -> T_out=%.2fN",
                          gamma_true, ge_out.ige_ratio, ge_out.c_a_est, t_des_n, t_cmd_n);

            supervisor->setLabel(0, hud1, 0.02, 0.02, 0.075, enable_ge_comp ? 0x0E7A4B : 0xC62828, 0.0, "Arial");
            supervisor->setLabel(1, hud2, 0.02, 0.07, 0.068, 0x1565C0, 0.0, "Arial");
            supervisor->setLabel(2, hud3, 0.02, 0.12, 0.068, 0x222222, 0.0, "Arial");
        }

        // CSV Telemetry Logging (50 Hz)
        if (step_count % 5 == 0) {
            log_file << std::fixed << std::setprecision(4)
                     << t_s << "," << ablation_mode << "," << sp.phase_name << "," << (enable_ge_comp ? 1 : 0) << ","
                     << sp.z_ref << "," << z_true_tof << "," << d.z_m << "," << last_tof_range_m << ","
                     << d.vz_mps << "," << d.bias_mps2 << "," << d.mahalanobis_sq << ","
                     << (d.tof_accepted ? 1 : 0) << "," << d.r_adapted << "," << d.q_accel_adapted << ","
                     << gamma_true << "," << gamma_logged << "," << ge_out.c_a_est << ","
                     << t_des_n << "," << t_cmd_n << ","
                     << pos[0] << "," << ir_state.dist_m << "," << (ir_state.braking ? 1 : 0) << ","
                     << i_meas_a[0] << "," << i_meas_a[1] << "," << i_meas_a[2] << "," << i_meas_a[3] << ","
                     << aero_out.mean_delta_a << "," << aero_out.diff_front_rear_a << ","
                     << true_regime << "," << static_cast<int>(aero_out.regime) << "\n";
        }

        ++step_count;
    }

    return 0;
}
