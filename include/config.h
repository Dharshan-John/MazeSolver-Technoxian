#ifndef CONFIG_H
#define CONFIG_H
#include <cstdint>

// ================================================================
//  config.h  —  Tuning constants for the Maze Solver
//  [CAL] = calibrate on your actual hardware before competition
// ================================================================

namespace Config {

    // ── Raw motor PWM limits ─────────────────────────────────────
    constexpr int BASE_SPEED  = 100;   // PWM during explore (0-255)
    constexpr int MAX_SPEED   = 255;
    constexpr int TURN_SPEED  = 140;   // PWM during in-place turns

    // ── PID: wall-centering (side ToF error in mm) ───────────────
    constexpr float POSITION_Kp  = 1.5f;
    constexpr float POSITION_Ki  = 0.0f;
    constexpr float POSITION_Kd  = 0.1f;

    // ── PID: heading-hold (IMU yaw error in degrees) ─────────────
    constexpr float ORIENTATION_Kp  = 2.0f;
    constexpr float ORIENTATION_Ki  = 0.0f;
    constexpr float ORIENTATION_Kd  = 0.2f;

    // ── Maze geometry ────────────────────────────────────────────
    constexpr float CELL_MM          = 180.0f; // [CAL] cell side length
    constexpr float WALL_THRESHOLD   = 80.0f;  // mm: below = wall present
    constexpr float SIDE_SETPOINT    = 75.0f;  // mm: desired side clearance
    constexpr float DIAG_SETPOINT    = 90.0f;  // mm: diagonal clearance

    // ── Encoder & wheel geometry ─────────────────────────────────
    // [CAL] Push robot exactly 1 m, read encoder count, set:
    //       TICKS_PER_REV = count / (1000 / CELL_MM)
    constexpr int   TICKS_PER_REV   = 520;
    constexpr float WHEEL_DIAM_MM   = 43.0f;   // [CAL]
    constexpr float WHEEL_BASE_MM   = 100.0f;  // [CAL] centre-to-centre
    constexpr float MM_PER_TICK     = 3.14159f * WHEEL_DIAM_MM / TICKS_PER_REV;

    // ── Speed profiles (PWM 0-255) ───────────────────────────────
    constexpr int   EXPLORE_PWM     = 130;   // exploration speed
    constexpr int   SPRINT_PWM      = 220;   // speed-run
    constexpr int   TURN_PWM        = 140;   // in-place turn
    constexpr int   MIN_PWM         =  30;   // ramp-down floor

    // ── Control loop ─────────────────────────────────────────────
    constexpr int   CTRL_DT_MS      = 5;         // 200 Hz
    constexpr float CTRL_DT_S       = 0.005f;

    // ── VL53L0X I²C addresses ────────────────────────────────────
    // Assigned sequentially at boot via XSHUT pins
    constexpr uint8_t TOF_ADDR_F    = 0x30;  // Front
    constexpr uint8_t TOF_ADDR_L    = 0x31;  // Left
    constexpr uint8_t TOF_ADDR_R    = 0x32;  // Right
    constexpr uint8_t TOF_ADDR_FL   = 0x33;  // Front-Left  diagonal
    constexpr uint8_t TOF_ADDR_FR   = 0x34;  // Front-Right diagonal

    // ── MPU-6050 ─────────────────────────────────────────────────
    constexpr uint8_t GYRO_ADDR     = 0x68;

    // ── Encoder + IMU fusion weight for turns ────────────────────
    // fused = IMU_WEIGHT*imu + (1-IMU_WEIGHT)*encoder
    constexpr float IMU_WEIGHT      = 0.95f;

}

#endif
