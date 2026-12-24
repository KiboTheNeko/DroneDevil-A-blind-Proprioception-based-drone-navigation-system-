#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <esp_now.h>
#include <MPU6050.h>
#include <VL53L1X.h>
#include <INA226.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>

#include "pin_config.hpp"
#include "tof_ge_control.hpp"
#include "aero_collision_aware.hpp"

// ESP-NOW RC packet (compatible with ESP32 Multi-TX)
#pragma pack(push, 1)
struct EspNowRcPacket {
    uint16_t magic;    // 0xA55A
    uint8_t  flags;    // bit0: arm, bit1: alt_hold, bit2: ge_comp
    float    roll;     // [-1, 1]
    float    pitch;    // [-1, 1]
    float    throttle; // [-1, 1]
    float    yaw;      // [-1, 1]
};
#pragma pack(pop)

static volatile bool g_rc_fresh = false;
static EspNowRcPacket g_rc_rx{};
static uint32_t g_last_rc_ms = 0;

static MPU6050 g_imu(hw::kAddrMpu6050);
static VL53L1X g_tof;
static INA226 g_ina[4] = {
    INA226(hw::kAddrInaFL), INA226(hw::kAddrInaRL),
    INA226(hw::kAddrInaRR), INA226(hw::kAddrInaFR)
};

static drone_est::AdaptiveAltitudeKF g_kf;
static drone_est::GroundEffectCompensator g_ge({
    .mass_kg = hw::kMassKg,
    .rotor_radius_m = hw::kRotorRadiusM,
    .gravity_mps2 = 9.81f,
    .c_a_init = 0.42f,
    .c_b = 1.6f
});
static drone_est::ForwardIrGuard g_ir_guard;
static drone_est::MotorCurrentAeroObserver g_aero;

static float g_roll = 0.0f, g_pitch = 0.0f, g_yaw = 0.0f;
static float g_z_sp = 0.35f, g_z_int = 0.0f, g_prev_thrust_n = hw::kMassKg * 9.81f;
static uint32_t g_last_loop_us = 0;
static uint32_t g_loop_count = 0;

static void onEspNowRecv(const esp_now_recv_info*, const uint8_t* data, int len) {
    if (len != static_cast<int>(sizeof(EspNowRcPacket))) return;
    EspNowRcPacket pkt{};
    std::memcpy(&pkt, data, sizeof(pkt));
    if (pkt.magic == 0xA55A) {
        g_rc_rx = pkt;
        g_last_rc_ms = millis();
        g_rc_fresh = true;
    }
}

static constexpr uint8_t kMotorPins[4] = {
    hw::kPinMotorFL, hw::kPinMotorRL, hw::kPinMotorRR, hw::kPinMotorFR
};

static void writeMotorPwm(uint8_t ch, float thrust_n) {
    const float duty_01 = std::clamp(thrust_n / (0.25f * hw::kMaxThrustN), 0.0f, 1.0f);
    ledcWriteChannel(ch, static_cast<uint32_t>(duty_01 * ((1u << hw::kPwmBits) - 1u)));
}

static float readForwardIrMeters() {
    // Sharp GP2Y0A41SK0F / GP2Y0A21YK0F inverse-voltage curve (scaled for 10k/10k divider)
    const float v_adc = (analogReadMilliVolts(hw::kPinIrFrontAdc) * 1e-3f) * 2.0f;
    if (v_adc < 0.35f) return 0.80f;
    return std::clamp(0.27f / std::max(0.10f, v_adc - 0.10f), 0.04f, 0.80f);
}

void setup() {
    Serial.begin(115200);
    pinMode(hw::kPinTofXshut, OUTPUT);
    digitalWrite(hw::kPinTofXshut, HIGH);

    // Configure 4x 20 kHz LEDC PWM channels for AO3400A coreless drivers
    for (uint8_t ch = 0; ch < 4; ++ch) {
        ledcAttachChannel(kMotorPins[ch], hw::kPwmFreqHz, hw::kPwmBits, ch);
        ledcWriteChannel(ch, 0);
    }

    Wire.begin(hw::kPinI2cSda, hw::kPinI2cScl, 400000);
    g_imu.initialize();
    g_imu.setFullScaleAccelRange(MPU6050_ACCEL_FS_4);
    g_imu.setFullScaleGyroRange(MPU6050_GYRO_FS_500);

    g_tof.setTimeout(50);
    if (g_tof.init()) {
        g_tof.setDistanceMode(VL53L1X::Short);
        g_tof.setMeasurementTimingBudget(20000); // 50 Hz
        g_tof.startContinuous(20);
    }

    for (auto& ina : g_ina) {
        if (ina.begin()) {
            ina.setMaxCurrentShunt(4.0f, hw::kShuntOhms);
        }
    }

    WiFi.mode(WIFI_STA);
    if (esp_now_init() == ESP_OK) {
        esp_now_register_recv_cb(onEspNowRecv);
    }

    g_kf.reset(0.03f);
    g_last_loop_us = micros();
}

void loop() {
    const uint32_t now_us = micros();
    const float dt = (now_us - g_last_loop_us) * 1e-6f;
    if (dt < 0.004f) return; // 250 Hz fixed flight loop
    g_last_loop_us = now_us;

    // 1. Read MPU-6050 IMU & complementary attitude
    int16_t ax_r, ay_r, az_r, gx_r, gy_r, gz_r;
    g_imu.getMotion6(&ax_r, &ay_r, &az_r, &gx_r, &gy_r, &gz_r);
    const float ax = (ax_r / 8192.0f) * 9.81f;
    const float ay = (ay_r / 8192.0f) * 9.81f;
    const float az = (az_r / 8192.0f) * 9.81f;
    const float gx = (gx_r / 65.5f) * 0.0174533f;
    const float gy = (gy_r / 65.5f) * 0.0174533f;
    const float gz = (gz_r / 65.5f) * 0.0174533f;

    const float roll_acc = std::atan2(ay, az);
    const float pitch_acc = std::atan2(-ax, std::sqrt(ay * ay + az * az));
    g_roll = 0.98f * (g_roll + gx * dt) + 0.02f * roll_acc;
    g_pitch = 0.98f * (g_pitch + gy * dt) + 0.02f * pitch_acc;
    g_yaw += gz * dt;

    const float sr = std::sin(g_roll), cr = std::cos(g_roll);
    const float sp = std::sin(g_pitch), cp = std::cos(g_pitch);
    const float az_world = (-sp * ax + cp * sr * ay + cp * cr * az) - 9.81f;
    const float cos_tilt = cp * cr;

    // 2. Stage 1: Self-Tuning IAE-KF Predict (250 Hz) + ToF Update (50 Hz)
    g_kf.predict(now_us, az_world, dt);
    if (g_tof.dataReady()) {
        const uint16_t mm = g_tof.read(false);
        drone_est::TofMeasurement m{
            now_us, mm * 0.001f, 0.015f,
            (g_tof.ranging_data.range_status == VL53L1X::RangeValid)
        };
        g_kf.updateTof(m, cos_tilt);
    }

    // 3. RC Failsafe + Forward IR Guard
    const bool rc_alive = (millis() - g_last_rc_ms) < 300;
    const bool armed = rc_alive && ((g_rc_rx.flags & 0x01) != 0);
    const bool ge_on = !rc_alive || ((g_rc_rx.flags & 0x04) != 0);

    float roll_des = rc_alive ? g_rc_rx.roll * 0.30f : 0.0f;
    float pitch_des = rc_alive ? g_rc_rx.pitch * 0.30f : 0.0f;
    const auto ir = g_ir_guard.filterPitch(readForwardIrMeters(), pitch_des);
    pitch_des = ir.pitch_override_rad;

    if (!armed) {
        for (uint8_t ch = 0; ch < 4; ++ch) ledcWriteChannel(ch, 0);
        g_z_int = 0.0f;
        g_z_sp = g_kf.z();
        return;
    }

    // 4. Altitude PID + Stage 2 Ground-Effect Compensation
    if (std::fabs(g_rc_rx.throttle) > 0.08f) {
        g_z_sp = std::clamp(g_z_sp + g_rc_rx.throttle * 0.8f * dt, 0.04f, 2.5f);
    }
    const float z_err = g_z_sp - g_kf.z();
    g_z_int = std::clamp(g_z_int + z_err * dt, -0.5f, 0.5f);
    const float az_cmd = 6.0f * z_err + 1.0f * g_z_int - 3.8f * g_kf.vz();
    const float t_des = std::clamp(hw::kMassKg * (9.81f + az_cmd) / std::max(0.5f, cos_tilt), 0.0f, hw::kMaxThrustN);

    const auto ge_out = g_ge.compute(t_des, g_prev_thrust_n, g_kf.z(), g_kf.correctedWorldAccelZ(), cos_tilt, dt);
    const float t_tot = ge_on ? ge_out.thrust_compensated_n : t_des;
    g_prev_thrust_n = t_tot;

    // 5. Attitude PD + X-Quad Motor Mixing
    const float u_r = 0.14f * (roll_des - g_roll) - 0.025f * gx;
    const float u_p = 0.14f * (pitch_des - g_pitch) - 0.025f * gy;
    const float u_y = -0.06f * (g_rc_rx.yaw * 1.5f - gz);

    const std::array<float, 4> t_m = {
        0.25f * t_tot + u_r - u_p - u_y, // FL (+Y left)
        0.25f * t_tot + u_r + u_p + u_y, // RL (+Y left)
        0.25f * t_tot - u_r + u_p - u_y, // RR (-Y right)
        0.25f * t_tot - u_r - u_p + u_y  // FR (-Y right)
    };
    for (uint8_t ch = 0; ch < 4; ++ch) writeMotorPwm(ch, t_m[ch]);

    // 6. 4-Ch INA226 Aerodynamic Current Observer (50 Hz) + CSV Telemetry
    if (++g_loop_count % 5 == 0) {
        std::array<float, 4> i_a{};
        for (uint8_t i = 0; i < 4; ++i) i_a[i] = g_ina[i].getCurrent();
        const float v_bus = std::max(3.0f, g_ina[0].getBusVoltage());
        const auto aero = g_aero.update(i_a, t_m, v_bus);

        Serial.printf("%.3f,%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%u\n",
                      g_kf.z(), ir.dist_m, ge_out.ige_ratio, ge_out.c_a_est,
                      i_a[0], i_a[1], i_a[2], i_a[3], static_cast<unsigned>(aero.regime));
    }
}
