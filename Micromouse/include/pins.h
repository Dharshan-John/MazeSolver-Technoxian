#ifndef PINS_H
#define PINS_H
#include <cstdint>

// ================================================================
//  pins.h  —  GPIO assignments read directly from PCB schematic
//             (ESP32-DEVKIT-V1, 30-pin)
// ================================================================

namespace Pins {

    // ── TB6612FNG Motor Driver ──────────────────────────────────
    constexpr uint8_t MOTORA_PWM   = 26;   // PA  → D26
    constexpr uint8_t MOTORA_DIR1  = 32;   // AI2 → D32 (swapped: left motor was reversed)
    constexpr uint8_t MOTORA_DIR2  = 27;   // AI1 → D27
    constexpr uint8_t MOTORB_PWM   = 18;   // PB  → D18
    constexpr uint8_t MOTORB_DIR1  = 19;   // BI1 → D19
    constexpr uint8_t MOTORB_DIR2  = 23;   // BI2 → D23
    // MOTOR_STBY is hardwired to 3V3 on PCB — always active, not a GPIO

    // ── Encoders (single channel A — direction from motor command) ──
    constexpr uint8_t ENCODER_A1   = 34;   // EA1 → D34  (Left)
    constexpr uint8_t ENCODER_B1   = 36;   // EB1 → VP   (Right)

    // ── I²C Bus ─────────────────────────────────────────────────
    constexpr uint8_t I2C_SDA      = 21;   // D21
    constexpr uint8_t I2C_SCL      = 22;   // D22

    // ── VL53L0X XSHUT pins (confirmed physical positions) ───────
    constexpr uint8_t TOF_XSHUT_F  = 16;   // Front       → RX2
    constexpr uint8_t TOF_XSHUT_L  = 14;   // Left        → D14
    constexpr uint8_t TOF_XSHUT_R  = 17;   // Right       → TX2
    constexpr uint8_t TOF_XSHUT_FL = 25;   // Front-Left  → D25
    constexpr uint8_t TOF_XSHUT_FR = 13;   // Front-Right → D13

    // ── UI ──────────────────────────────────────────────────────
    constexpr uint8_t LED          =  2;   // onboard LED
    constexpr uint8_t BUTTON       =  4;   // external button at D4 (active-LOW, pull-up)

}

#define LEDC_CH_LEFT    0
#define LEDC_CH_RIGHT   1
#define LEDC_FREQ_HZ    20000
#define LEDC_BITS       8

#endif
