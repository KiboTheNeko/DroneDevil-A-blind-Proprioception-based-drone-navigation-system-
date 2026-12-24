#pragma once
#include <cstdint>

namespace hw {
// Safe non-strapping GPIOs on ESP32-C3 SuperMini (GPIO2, GPIO8, GPIO9 left untouched)
constexpr uint8_t kPinMotorFL = 0;   // LEDC Ch 0 -> Q1 (AO3400A)
constexpr uint8_t kPinMotorRL = 1;   // LEDC Ch 1 -> Q2 (AO3400A)
constexpr uint8_t kPinMotorRR = 3;   // LEDC Ch 2 -> Q3 (AO3400A)
constexpr uint8_t kPinMotorFR = 10;  // LEDC Ch 3 -> Q4 (AO3400A)

constexpr uint8_t kPinIrFrontAdc = 4; // ADC1_CH4 (via 10k/10k divider -> 0..2.5V)
constexpr uint8_t kPinTofXshut   = 5; // VL53L1X XSHUT
constexpr uint8_t kPinI2cSda     = 6; // Shared 400 kHz I2C SDA (4.7k pull-up)
constexpr uint8_t kPinI2cScl     = 7; // Shared 400 kHz I2C SCL (4.7k pull-up)

// Unique 7-bit I2C addresses on shared bus
constexpr uint8_t kAddrMpu6050 = 0x68;
constexpr uint8_t kAddrVl53l1x = 0x29;
constexpr uint8_t kAddrInaFL   = 0x40; // A1=GND, A0=GND
constexpr uint8_t kAddrInaRL   = 0x41; // A1=GND, A0=VS
constexpr uint8_t kAddrInaRR   = 0x42; // A1=VS,  A0=GND
constexpr uint8_t kAddrInaFR   = 0x43; // A1=VS,  A0=VS

// 1S 8520 Coreless Micro-Quad Physical Parameters (55 mm props)
constexpr float kShuntOhms     = 0.020f;  // 20 mOhm 1206 SMD shunts (max 4.0A @ 80mV)
constexpr float kMassKg        = 0.058f;  // ~58 g AUW (1S 550 mAh LiPo)
constexpr float kRotorRadiusM  = 0.0275f; // 55 mm propeller -> R = 27.5 mm
constexpr float kMaxThrustN    = 1.28f;   // ~130 g total thrust (4x 8520 @ 4.2V)
constexpr uint32_t kPwmFreqHz  = 20000;   // 20 kHz silent coreless PWM
constexpr uint8_t  kPwmBits    = 10;      // 0..1023 resolution
} // namespace hw
