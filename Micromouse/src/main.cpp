#include <Arduino.h>
#include "pins.h"
#include "config.h"
#include "robot.h"
#include "maze.h"
#include "floodfill.h"
#include "sensors.h"
#include "encoders.h"
#include "motor.h"

// ================================================================
//  main.cpp  —  Top-level state machine for Maze Solver
//
//  States:
//    IDLE        — wait for button press
//    EXPLORE     — flood fill + wall sensing, reach goal center
//    RETURN_HOME — navigate back to start (0,0) on known map
//    SPEED_RUN   — sprint pre-computed fastest path to center
//    DONE        — blink LED, do nothing
//
//  Motion primitives:
//    driveCell(pwm)         — move exactly one cell forward
//    executeTurn(from, to)  — pivot in-place to new heading
//
//  Coordinate system:
//    (0,0) = start cell, robot initially faces NORTH
//    X increases EAST, Y increases NORTH
// ================================================================

// ── Robot pose ───────────────────────────────────────────────────
static int              robotX   = 0;
static int              robotY   = 0;
static robot::Direction heading  = robot::NORTH;

// ── State machine ────────────────────────────────────────────────
enum class State { IDLE, EXPLORE, RETURN_HOME, SPEED_RUN, DONE };
static State state = State::IDLE;

// ── Direction helpers ─────────────────────────────────────────────

// Convert heading-relative FRONT/LEFT/RIGHT to absolute direction
static robot::Direction absoluteDir(robot::Direction rel,
                                    robot::Direction head) {
    return static_cast<robot::Direction>(((int)rel + (int)head) % 4);
}

// Offset (dx, dy) for each absolute direction
static const int8_t DX[4] = { 0,  1,  0, -1 };  // N E S W
static const int8_t DY[4] = { 1,  0, -1,  0 };

// ── Update robot position after a forward step ───────────────────
static void advancePosition() {
    robotX += DX[(int)heading];
    robotY += DY[(int)heading];
}

// ── driveCell ────────────────────────────────────────────────────
// Move exactly one cell (CELL_MM) forward at given PWM.
// Uses encoder odometry for distance, wall-centering PID + IMU
// heading hold for lateral correction.
static void driveCell(int pwm) {
    Encoders::resetEncoders();
    Sensors::resetHeading();

    const int targetTicks = (int)(Config::CELL_MM / Config::MM_PER_TICK);

    float wallIErr  = 0.0f;
    float wallPrev  = 0.0f;

    while (true) {
        Sensors::update();

        int16_t L = Encoders::getLeftEncoderCount();
        int16_t R = Encoders::getRightEncoderCount();
        int avg   = ((int)L + (int)R) / 2;

        if (avg >= targetTicks) break;

        // ── Wall-centering PID (mm error from lateral ToF sensors)
        float wallErr  = Sensors::getCellCenterError();
        wallIErr      += wallErr * Config::CTRL_DT_S;
        float wallDErr = (wallErr - wallPrev) / Config::CTRL_DT_S;
        wallPrev       = wallErr;
        float wallCorr = Config::POSITION_Kp  * wallErr
                       + Config::POSITION_Ki  * wallIErr
                       + Config::POSITION_Kd  * wallDErr;

        // ── IMU heading-hold (proportional only is sufficient)
        float yawErr  = Sensors::getHeading();
        float imuCorr = Config::ORIENTATION_Kp * yawErr;

        float corr = wallCorr + imuCorr;
        corr = constrain(corr, -60.0f, 60.0f);

        Motors::setMotorSpeed((int)(pwm + corr), (int)(pwm - corr));
        delay(Config::CTRL_DT_MS);
    }

    Motors::stopMotors();
    delay(20);
}

// ── executeTurn ──────────────────────────────────────────────────
// Pivot in-place from `from` direction to `to` direction.
// Uses encoder + IMU complementary fusion (95 % IMU, 5 % encoder).
static void executeTurn(robot::Direction from, robot::Direction to) {
    if (from == to) return;

    int diff = ((int)to - (int)from + 4) % 4;
    // diff == 1: right 90°   diff == 3: left 90°   diff == 2: 180°
    bool isLeft   = (diff == 3);
    bool isUturn  = (diff == 2);
    float target  = isUturn ? 180.0f : 90.0f;

    // For a U-turn we spin right (clockwise) the full 180°
    int leftPwm  = isLeft ? -Config::TURN_PWM :  Config::TURN_PWM;
    int rightPwm = isLeft ?  Config::TURN_PWM : -Config::TURN_PWM;

    Encoders::resetEncoders();
    Sensors::resetHeading();

    while (true) {
        Sensors::update();

        int16_t L = Encoders::getLeftEncoderCount();
        int16_t R = Encoders::getRightEncoderCount();

        // Encoder angle: differential drive geometry
        float encAngle = (float)((int)R - (int)L) * Config::MM_PER_TICK
                        / Config::WHEEL_BASE_MM * (180.0f / 3.14159f);
        float imuAngle = Sensors::getHeading();

        // For left turn, both encoder and IMU report negative — take abs
        if (isLeft) { encAngle = -encAngle; imuAngle = -imuAngle; }

        float fused = Config::IMU_WEIGHT * fabsf(imuAngle)
                    + (1.0f - Config::IMU_WEIGHT) * fabsf(encAngle);

        if (fused >= target - 2.0f) break;   // 2° tolerance

        Motors::setMotorSpeed(leftPwm, rightPwm);
        delay(Config::CTRL_DT_MS);
    }

    Motors::stopMotors();
    delay(30);
    heading = to;
}

// ── Sense walls around current cell and record them ──────────────
static void recordWalls() {
    Sensors::update();

    // Front wall
    if (Sensors::hasWallFront()) {
        robot::Direction d = heading;
        Maze::setWall((uint8_t)robotX, (uint8_t)robotY, d);
    }
    // Left wall (heading rotated -90°)
    {
        robot::Direction d = static_cast<robot::Direction>(((int)heading + 3) % 4);
        if (Sensors::hasWallLeft())
            Maze::setWall((uint8_t)robotX, (uint8_t)robotY, d);
    }
    // Right wall (heading rotated +90°)
    {
        robot::Direction d = static_cast<robot::Direction>(((int)heading + 1) % 4);
        if (Sensors::hasWallRight())
            Maze::setWall((uint8_t)robotX, (uint8_t)robotY, d);
    }
}

// ── Check if robot is at a goal cell (any of 4 centre cells) ─────
static bool atGoal() {
    return (robotX == 7 || robotX == 8) && (robotY == 7 || robotY == 8);
}

// ── EXPLORE phase: one step ───────────────────────────────────────
static void exploreStep() {
    recordWalls();
    Maze::markVisited((uint8_t)robotX, (uint8_t)robotY);
    floodfill::runFloodFill();

    robot::Direction next = floodfill::suggestBestDirection(robotX, robotY, heading);
    executeTurn(heading, next);
    driveCell(Config::EXPLORE_PWM);
    advancePosition();

    if (atGoal()) {
        Serial.printf("[EXPLORE] Goal reached at (%d,%d)!\n", robotX, robotY);
        state = State::RETURN_HOME;
        floodfill::runFloodFillHome();
    }
}

// ── RETURN_HOME phase: one step ───────────────────────────────────
static void returnStep() {
    Maze::markVisited((uint8_t)robotX, (uint8_t)robotY);

    robot::Direction next = floodfill::suggestBestDirection(robotX, robotY, heading);
    executeTurn(heading, next);
    driveCell(Config::EXPLORE_PWM);
    advancePosition();

    if (robotX == 0 && robotY == 0) {
        Serial.println(F("[RETURN] At start. Launching speed run."));
        state = State::SPEED_RUN;
        // Precompute fastest path → re-seed flood fill to goal
        floodfill::runFloodFill();
    }
}

// ── SPEED_RUN phase: sprint straight to goal ─────────────────────
// Consecutive same-direction steps are merged into one long driveCell
// call (distance proportional to the run length).
static void speedRun() {
    // Build sequence of directions from (0,0) to goal
    static robot::Direction path[256];
    static int              pathLen = 0;

    // Build path on first call
    if (pathLen == 0) {
        int px = 0, py = 0;
        robot::Direction ph = robot::NORTH;
        int safety = 0;
        while (!((px == 7 || px == 8) && (py == 7 || py == 8))
               && safety < 256) {
            robot::Direction nd = floodfill::suggestBestDirection(px, py, ph);
            path[pathLen++] = nd;
            px += DX[(int)nd];
            py += DY[(int)nd];
            ph = nd;
            safety++;
        }
        Serial.printf("[SPRINT] Path length: %d steps\n", pathLen);
    }

    // Execute path with straight-line merging
    int idx = 0;
    robotX = 0; robotY = 0; heading = robot::NORTH;

    while (idx < pathLen) {
        robot::Direction d = path[idx];
        // Count consecutive same direction
        int run = 0;
        while (idx + run < pathLen && path[idx + run] == d) run++;

        executeTurn(heading, d);

        // Drive `run` cells at sprint speed
        Encoders::resetEncoders();
        Sensors::resetHeading();
        const int ticks = (int)(Config::CELL_MM * run / Config::MM_PER_TICK);

        float wallIErr = 0.0f, wallPrev = 0.0f;
        while (true) {
            Sensors::update();
            int16_t L = Encoders::getLeftEncoderCount();
            int16_t R = Encoders::getRightEncoderCount();
            if (((int)L + (int)R) / 2 >= ticks) break;

            float wallErr  = Sensors::getCellCenterError();
            wallIErr      += wallErr * Config::CTRL_DT_S;
            float wallDErr = (wallErr - wallPrev) / Config::CTRL_DT_S;
            wallPrev       = wallErr;
            float wallCorr = Config::POSITION_Kp * wallErr
                           + Config::POSITION_Ki * wallIErr
                           + Config::POSITION_Kd * wallDErr;
            float imuCorr  = Config::ORIENTATION_Kp * Sensors::getHeading();
            float corr     = constrain(wallCorr + imuCorr, -60.0f, 60.0f);

            Motors::setMotorSpeed((int)(Config::SPRINT_PWM + corr),
                                  (int)(Config::SPRINT_PWM - corr));
            delay(Config::CTRL_DT_MS);
        }
        Motors::stopMotors();
        delay(15);

        // Update logical position
        for (int k = 0; k < run; k++) {
            robotX += DX[(int)d];
            robotY += DY[(int)d];
        }
        heading = d;
        idx += run;
    }

    Serial.println(F("[SPRINT] Done!"));
    state = State::DONE;
}

// ================================================================
//  setup
// ================================================================
void setup() {
    Serial.begin(115200);
    delay(200);
    Serial.println(F("\n=== Maze Solver — Technoxian ==="));

    // LED + button
    pinMode(Pins::LED,    OUTPUT);
    pinMode(Pins::BUTTON, INPUT_PULLUP);

    // Subsystems
    Motors::initMotors();
    Encoders::initEncoders();
    Sensors::init();   // blocks ~2 s for gyro calibration
    Maze::init();
    floodfill::runFloodFill();

    Serial.println(F("[READY] Press BOOT button to start."));
    digitalWrite(Pins::LED, HIGH);
}

// ================================================================
//  loop
// ================================================================
void loop() {
    switch (state) {

        case State::IDLE:
            // Wait for button press (active LOW — it's the BOOT button)
            if (digitalRead(Pins::BUTTON) == LOW) {
                delay(50);   // debounce
                if (digitalRead(Pins::BUTTON) == LOW) {
                    digitalWrite(Pins::LED, LOW);
                    Serial.println(F("[GO] Starting exploration."));
                    state = State::EXPLORE;
                }
            }
            break;

        case State::EXPLORE:
            exploreStep();
            break;

        case State::RETURN_HOME:
            returnStep();
            break;

        case State::SPEED_RUN:
            speedRun();
            break;

        case State::DONE:
            // Fast blink to signal completion
            digitalWrite(Pins::LED, HIGH); delay(100);
            digitalWrite(Pins::LED, LOW);  delay(100);
            break;
    }
}
