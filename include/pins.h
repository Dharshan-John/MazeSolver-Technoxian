#ifndef PINS_H
#define PINS_H
#include <cstdint>

// ================================================================
//  pins.h  —  GPIO assignments for ESP32 + TB6612FNG + encoders
//             + 5× VL53L0X + MPU-6050
//
//  [VERIFY] = confirm against your actual PCB traces before flash
//
//  Conflicts fixed from original:
//   • GPIO 24 → does NOT exist on ESP32 (was MOTORA_PWM)
//   • GPIO 21 → was shared between MOTORA_DIR2 and I2C_SDA
//   • GPIO 18 → was shared between MOTORB_PWM and ENCODER_B2
//   • GPIO 25 → was shared between MOTORA_DIR1 and TOF2_XSHUT
//   • GPIO  1 → TX0 / GPIO 3 → RX0 : avoided for XSHUT pins
// ================================================================

namespace Pins {

    // ── TB6612FNG Motor Driver ──────────────────────────────────
    // Left motor  (A side)
    constexpr uint8_t MOTORA_PWM   = 32;   // [VERIFY] LEDC-capable
    constexpr uint8_t MOTORA_DIR1  = 33;   // [VERIFY] AIN1
    constexpr uint8_t MOTORA_DIR2  = 26;   // [VERIFY] AIN2
    // Right motor (B side)
    constexpr uint8_t MOTORB_PWM   = 27;   // [VERIFY] LEDC-capable
    constexpr uint8_t MOTORB_DIR1  = 14;   // [VERIFY] BIN1
    constexpr uint8_t MOTORB_DIR2  = 12;   // [VERIFY] BIN2
    // Shared standby (HIGH = driver active)
    constexpr uint8_t MOTOR_STBY   = 25;   // [VERIFY] STBY

    // ── Quadrature Encoders ─────────────────────────────────────
    // Input-only GPIOs (34-39) are perfect for encoders — no pull-ups needed
    constexpr uint8_t ENCODER_A1   = 34;   // Left  encoder channel A
    constexpr uint8_t ENCODER_A2   = 35;   // Left  encoder channel B
    constexpr uint8_t ENCODER_B1   = 39;   // Right encoder channel A
    constexpr uint8_t ENCODER_B2   = 36;   // Right encoder channel B

    // ── I²C Bus (shared by all VL53L0X sensors + MPU-6050) ─────
    constexpr uint8_t I2C_SDA      = 21;
    constexpr uint8_t I2C_SCL      = 22;

    // ── VL53L0X XSHUT pins (one per sensor) ─────────────────────
    // Pull LOW  = sensor OFF (tri-state I²C, address 0x29)
    // Pull HIGH = sensor ON  (then set unique address before next)
    constexpr uint8_t TOF_XSHUT_F  = 13;   // Front
    constexpr uint8_t TOF_XSHUT_L  = 15;   // Left
    constexpr uint8_t TOF_XSHUT_R  =  5;   // Right
    constexpr uint8_t TOF_XSHUT_FL =  4;   // Front-Left  diagonal
    constexpr uint8_t TOF_XSHUT_FR = 16;   // Front-Right diagonal

    // ── MPU-6050 ────────────────────────────────────────────────
    constexpr uint8_t MPU_INT      = 19;   // interrupt (optional)

    // ── UI ──────────────────────────────────────────────────────
    constexpr uint8_t LED          =  2;
    constexpr uint8_t BUTTON       =  0;   // Boot button, active-LOW

}

// ── LEDC PWM channels (ESP32 hardware PWM) ──────────────────────
#define LEDC_CH_LEFT    0
#define LEDC_CH_RIGHT   1
#define LEDC_FREQ_HZ    20000   // 20 kHz — inaudible
#define LEDC_BITS       8       // 0-255

#endif
