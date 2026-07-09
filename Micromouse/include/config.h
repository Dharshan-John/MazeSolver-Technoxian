#ifndef CONFIG_H
#define CONFIG_H
#include <cstdint>

// ================================================================
//  config.h  —  Tuning constants for the Maze Solver
//  [CAL] = calibrate on your actual hardware before competition
// ================================================================

namespace Config {

    // ── Maze size — THE single knob for 8×8 vs 16×16 ────────────
    // Technoxian 8×8 (25 cm cells): MAZE_N = 8
    // Classic micromouse 16×16 (18 cm cells): MAZE_N = 16, then at the
    // venue set Cell MM ≈ 180 and re-run Cal WallStop / Wall Thresh on
    // the dashboard (those live in flash, not here).
    // Goal is always the centre 2×2 block, derived automatically:
    //   8×8  → (3,3)(3,4)(4,3)(4,4)     16×16 → (7,7)(7,8)(8,7)(8,8)
    constexpr int MAZE_N  = 8;
    constexpr int GOAL_LO = MAZE_N / 2 - 1;
    constexpr int GOAL_HI = MAZE_N / 2;
    static_assert(MAZE_N == 8 || MAZE_N == 16, "MAZE_N must be 8 or 16");

    // ── Raw motor PWM limits ─────────────────────────────────────
    constexpr int BASE_SPEED  = 100;   // PWM during explore (0-255)
    constexpr int MAX_SPEED   = 255;
    constexpr int TURN_SPEED  = 95;    // PWM during in-place turns [CAL: verified at 90°]

    // ── Motor trim — right motor is 3.2% faster than left ────────
    // Multiply right-motor PWM by this to balance straight travel.
    // Formula: LEFT_ticks / RIGHT_ticks = 3872/3998 = 0.969 [CAL]
    constexpr float MOTOR_TRIM_RIGHT = 0.970f;  // [CAL] L=1635 R=1613 → 0.947×(1635/1613)

    // ── PID: wall-centering (side ToF error in mm) ───────────────
    constexpr float POSITION_Kp  = 0.5f;  // wall safety only — danger zone approach
    constexpr float POSITION_Ki  = 0.0f;
    constexpr float POSITION_Kd  = 0.0f;  // OFF — ToF derivative is noise-amplified

    // ── PID: heading-hold (IMU yaw error in degrees) ─────────────
    constexpr float ORIENTATION_Kp  = 2.0f;
    constexpr float ORIENTATION_Ki  = 0.0f;
    constexpr float ORIENTATION_Kd  = 0.2f;

    // ── Maze geometry ────────────────────────────────────────────
    constexpr float CELL_MM          = 255.0f;  // [CAL] default forward distance per cell
    constexpr float WALL_THRESHOLD   = 190.0f; // mm: default for g_wallThresholdMM (dashboard-tunable, saved to flash)
    constexpr float SIDE_SETPOINT    =  93.0f; // mm: centered L/R distance [CAL: L=97 R=89 avg]
    constexpr float DIAG_SETPOINT    = 190.0f; // mm: diagonal setpoint [CAL: FL=183 FR=197]

    // ── Wall-centering safety margins ────────────────────────────
    // Wall PID only activates when robot is this close to a wall.
    // Bot=10cm, cell=24cm → nominal clearance ~70mm each side.
    // DANGER_MM: trigger if wall < this (robot drifted ~30mm off-centre)
    // DEAD_MM: ignore errors smaller than this (ToF noise ~10-15mm)
    constexpr float WALL_DANGER_MM   =  82.0f; // mm: (legacy) hard danger distance
    constexpr float WALL_DEAD_MM     =  10.0f; // mm: dead zone — below this = treat as 0
    constexpr float WALL_STOP_MM     =  80.0f; // [CAL] front sensor reading at cell-centre stop when wall ahead
    // Continuous wall-centering: a side wall is "present" (and usable as a
    // straightness reference) whenever its ToF reads below this. Bigger than
    // the ~93 mm centred distance so centering runs across the WHOLE corridor,
    // not just when already dangerously close — this is what stops small
    // heading tilts from snowballing into a wall crash.
    constexpr float WALL_PRESENT_MM  = 150.0f;
    constexpr float WALL_CENTER_CLAMP=  40.0f; // mm: cap the centering error fed to Kp

    // ── Encoder & wheel geometry ─────────────────────────────────
    // Single channel, RISING only. To re-measure: drive/push the robot a
    // known distance, read the tick count, MM_PER_TICK = distance / ticks.
    //   Current calibration: 250 mm / 1566 avg ticks = 0.15964
    // (An older note said 0.16824 — that was stale and is gone. This
    //  value scales every drive AND the encoder term in turns, so keep
    //  it consistent with your hardware.)
    constexpr float MM_PER_TICK     = 0.15964f;  // [CAL] 250mm / 1566 ticks
    constexpr float WHEEL_DIAM_MM   = 43.0f;
    constexpr float WHEEL_BASE_MM   = 100.0f;  // [CAL] wheel centre-to-centre

    // ── Speed profiles (PWM 0-255) ───────────────────────────────
    constexpr int   EXPLORE_PWM     = 130;   // exploration speed
    constexpr int   SPRINT_PWM      = 180;   // speed-run
    constexpr int   TURN_PWM        =  95;   // in-place turn [CAL: verified at 90°]
    constexpr int   MIN_PWM         =  30;   // ramp-down floor

    // ── Trapezoidal speed profile ────────────────────────────────
    // Decel ramps PWM to DECEL_FLOOR_PWM over the last DECEL_MM of a
    // move, so stop distance is nearly the same at explore and sprint
    // PWM. Runtime-tunable on the dashboard ("Decel MM", 0 = off).
    // NOTE: decel removes most of the ~9mm coast that CELL_MM was
    // measured with — if cells come up short, raise Cell MM (~+8)
    // on the dashboard or set Decel MM = 0.
    constexpr float DECEL_MM        = 50.0f;
    constexpr int   DECEL_FLOOR_PWM = 70;    // low enough for a soft stop,
                                             // high enough not to stall

    // ── Turn accuracy ────────────────────────────────────────────
    // Primary knob is the FEED-FORWARD target angle: dashboard "Turn Angle"
    // (default TURN_ANGLE). If a commanded 90 lands at 92, set it to 88 and
    // it lands on 90 — deterministic, no flaky feedback needed.
    // The correction pass is only a GROSS safety net (fires above TURN_TRIG)
    // so it never fights small feed-forward trims on this stiction-limited,
    // single-channel-encoder hardware.
    constexpr float TURN_ANGLE      = 90.0f;  // feed-forward target for a 90° turn
    constexpr float TURN_EARLY_STOP = 7.0f;   // stop the main spin this many ° early
    constexpr float TURN_TRIG       = 5.0f;   // only correct GROSS errors above this
    constexpr float TURN_TOL        = 2.0f;   // finish once within this of target
    constexpr int   TURN_CORR_PWM   = 65;     // correction / slow-approach speed
    constexpr float TURN_SLOW_BAND  = 25.0f;  // ° before target: ramp PWM down for a
                                              // consistent low-speed exit every time
    constexpr float TURN_COAST_S    = 0.05f;  // rate-comp: stop early by (yawRate×this) so
                                              // a faster spin brakes sooner → same landing
    constexpr float TURN_STILL_DPS  = 3.0f;   // |yaw rate| below this counts as "stopped",
                                              // used to capture a clean gyro zero pre-turn

    // ── Active braking (repeatable stops, less coast variance) ───
    // A brief counter-drive pulse before the short-brake actively cancels
    // momentum, so the robot ends at the same spot/angle regardless of
    // battery voltage or approach speed. The small fixed offset it adds is
    // absorbed by the Cell MM calibration.
    constexpr int   BRAKE_PWM       = 120;
    constexpr int   BRAKE_MS        = 30;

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
