#include "sensors.h"
#include "pins.h"
#include "config.h"
#include <Wire.h>
#include <VL53L0X.h>
#include <Arduino.h>

// ================================================================
//  sensors.cpp  —  5× VL53L0X ToF  +  MPU-6050 IMU
//
//  VL53L0X init sequence:
//    All XSHUT pins LOW → bring up one at a time → assign unique
//    I²C address → move to next. This lets 5 sensors share one bus.
//
//  ToF reads are NON-BLOCKING: sensors free-run in continuous mode
//  (20 ms period) and update() only pulls a value when the sensor's
//  data-ready flag is set. A blocking readRangeContinuousMillimeters()
//  spin-waits up to 20 ms PER SENSOR — that capped the control loop
//  at ~40 Hz. Non-blocking polling keeps update() under ~1 ms so the
//  real loop rate matches Config::CTRL_DT_MS (200 Hz), which is what
//  makes heading-hold work at sprint PWM.
//
//  MPU-6050:
//    Direct I²C register access (no library needed).
//    Gyro-Z integrated every update() call for yaw tracking.
// ================================================================

// Runtime-tunable wall threshold (dashboard, saved to flash)
float g_wallThresholdMM = Config::WALL_THRESHOLD;

namespace Sensors {

    // ── 5 VL53L0X sensor objects ─────────────────────────────────
    static VL53L0X tof[5];
    static bool    ready    = false;  // guards update() before init()
    static uint8_t failMask = 0;      // bit i set = sensor i failed init
    static uint8_t warnMask = 0;      // bit i set = works, but XSHUT wire broken
    static const char* TOF_LABEL[5] = {"F", "L", "R", "FL", "FR"};

    // True if any I2C device ACKs at addr
    static bool i2cPing(uint8_t addr) {
        Wire.beginTransmission(addr);
        return Wire.endTransmission() == 0;
    }

    // ── I2C bus recovery ──────────────────────────────────────────
    // Error 263 (ESP_ERR_TIMEOUT) on every read means the bus is WEDGED:
    // a slave (e.g. a VL53L0X that was reset mid-read, or one browning out)
    // is holding SDA low, so the ESP32 can never start a transaction.
    // The standard un-stick: bit-bang up to 9 clock pulses on SCL so the
    // stuck slave finishes its byte and releases SDA, then issue a STOP.
    // Must run BEFORE Wire.begin() takes the pins. Returns true if SDA is
    // free (high) at the end.
    static bool i2cBusRecover() {
        pinMode(Pins::I2C_SCL, OUTPUT_OPEN_DRAIN);
        pinMode(Pins::I2C_SDA, INPUT_PULLUP);
        digitalWrite(Pins::I2C_SCL, HIGH);
        delayMicroseconds(5);
        for (int i = 0; i < 9 && digitalRead(Pins::I2C_SDA) == LOW; i++) {
            digitalWrite(Pins::I2C_SCL, LOW);  delayMicroseconds(5);
            digitalWrite(Pins::I2C_SCL, HIGH); delayMicroseconds(5);
        }
        // STOP condition: SDA low→high while SCL is high
        pinMode(Pins::I2C_SDA, OUTPUT_OPEN_DRAIN);
        digitalWrite(Pins::I2C_SDA, LOW);  delayMicroseconds(5);
        digitalWrite(Pins::I2C_SCL, HIGH); delayMicroseconds(5);
        digitalWrite(Pins::I2C_SDA, HIGH); delayMicroseconds(5);
        bool sdaFree = digitalRead(Pins::I2C_SDA) == HIGH;
        Serial.printf("[I2C] bus recovery: SDA %s\n", sdaFree ? "released (ok)" : "STILL LOW - power/wiring fault");
        return sdaFree;
    }

    // Prints every address that ACKs — the fastest way to see what the bot
    // can actually talk to. Expect 0x68 (MPU) plus 0x29 for any awake ToF.
    static void i2cScan() {
        Serial.print(F("[I2C] scan:"));
        int n = 0;
        for (uint8_t a = 1; a < 127; a++) {
            if (i2cPing(a)) { Serial.printf(" 0x%02X", a); n++; }
        }
        if (!n) Serial.print(F(" NOTHING responds - check ToF 3V3/GND & SDA/SCL pull-ups"));
        Serial.println();
    }

    // Sensor configuration table: XSHUT pin, target I²C address
    struct TofCfg { uint8_t xshut; uint8_t addr; };
    static const TofCfg TOF_CFG[5] = {
        { Pins::TOF_XSHUT_F,  Config::TOF_ADDR_F  },
        { Pins::TOF_XSHUT_L,  Config::TOF_ADDR_L  },
        { Pins::TOF_XSHUT_R,  Config::TOF_ADDR_R  },
        { Pins::TOF_XSHUT_FL, Config::TOF_ADDR_FL },
        { Pins::TOF_XSHUT_FR, Config::TOF_ADDR_FR },
    };

    // ── Cached sensor readings ────────────────────────────────────
    static uint16_t rawDist[5] = {2000, 2000, 2000, 2000, 2000};

    // ── IMU state ─────────────────────────────────────────────────
    static float    yawAccum  = 0.0f;
    static float    yawBase   = 0.0f;
    static int16_t  gzOffset  = 0;
    static float    yawRate   = 0.0f;   // cached °/s from last update()
    static uint32_t lastUs    = 0;

    // ── Internal helpers ─────────────────────────────────────────
    static int16_t readRawGZ() {
        Wire.beginTransmission(Config::GYRO_ADDR);
        Wire.write(0x47);   // GYRO_ZOUT_H register
        Wire.endTransmission(false);
        Wire.requestFrom((uint8_t)Config::GYRO_ADDR, (uint8_t)2);
        if (Wire.available() < 2) return 0;
        return (int16_t)((Wire.read() << 8) | Wire.read());
    }

    static void initIMU() {
        // Wake up MPU-6050 (clear SLEEP bit in PWR_MGMT_1)
        Wire.beginTransmission(Config::GYRO_ADDR);
        Wire.write(0x6B); Wire.write(0x00);
        Wire.endTransmission();

        // Gyro full-scale = ±500 dps (65.5 LSB/°/s)
        // ±250 would saturate at fast turns (~424°/s for this robot)
        Wire.beginTransmission(Config::GYRO_ADDR);
        Wire.write(0x1B); Wire.write(0x08);
        Wire.endTransmission();

        // Digital low-pass filter = 42 Hz (kills vibration noise)
        Wire.beginTransmission(Config::GYRO_ADDR);
        Wire.write(0x1A); Wire.write(0x03);
        Wire.endTransmission();

        // Sample rate divider: 1 kHz / (1+4) = 200 Hz
        Wire.beginTransmission(Config::GYRO_ADDR);
        Wire.write(0x19); Wire.write(0x04);
        Wire.endTransmission();

        lastUs = micros();
    }

    // ── Public interface ─────────────────────────────────────────

    bool init() {
        // Un-stick a wedged bus BEFORE Wire takes the pins. If a ToF is
        // holding SDA low (the cause of the all-sensors "Error 263" timeout),
        // this releases it; if SDA stays low afterwards it's a power/wiring
        // fault, not software — the log line says which.
        i2cBusRecover();

        Wire.begin(Pins::I2C_SDA, Pins::I2C_SCL);
        Wire.setClock(400000UL);
        // NOTE: do NOT call Wire.setTimeOut() here. On the arduino-esp32 3.x
        // core (the "new" IDF5 I2C driver this project builds against),
        // setTimeOut() is broken — it either clamps to a huge value or makes
        // otherwise-normal transactions return ESP_ERR_INVALID_STATE, which
        // showed up as ALL 5 ToF sensors failing init() every time. See
        // espressif/arduino-esp32#11374. Leave the driver's own timeout
        // handling alone; the per-sensor retry loop below already recovers
        // from a slow/glitchy bus without needing this.

        // What's actually on the bus right now (before we wake any ToF).
        // Expect at least 0x68 (MPU-6050). No 0x29 yet — all ToF are asleep.
        i2cScan();

        // ── VL53L0X: shut all sensors down (resets any prior addresses) ─
        for (int i = 0; i < 5; i++) {
            pinMode(TOF_CFG[i].xshut, OUTPUT);
            digitalWrite(TOF_CFG[i].xshut, LOW);
        }
        delay(50);

        // ── Definitive XSHUT wiring test ─────────────────────────
        // With EVERY XSHUT held low, no VL53L0X may answer. Any that do have
        // a dead XSHUT connection (stuck permanently awake). The recovery
        // below can rescue ONE such sensor; two or more cannot be separated
        // in software (they collide on the shared bus), so we report the
        // exact count — that number is how many XSHUT wires to fix.
        {
            int stuck = 0;
            for (uint8_t a = 0x29; a <= 0x35; a++) if (i2cPing(a)) stuck++;
            if (stuck == 0) {
                Serial.println(F("[XSHUT] all ToF reset cleanly - wiring OK"));
            } else if (stuck == 1) {
                Serial.println(F("[XSHUT] 1 ToF ignores XSHUT - recoverable (1 broken wire)"));
            } else {
                Serial.printf("[XSHUT] %d ToF ignore XSHUT reset -> %d broken XSHUT wire(s). "
                              "Only ONE can be auto-recovered; fix the wiring.\n", stuck, stuck);
            }
        }

        // ── Stuck-XSHUT detection ────────────────────────────────
        // With every XSHUT held low, no ToF may ACK on the bus. Any
        // responder is a sensor whose XSHUT wire is broken (always
        // awake). Left alone it hijacks another sensor's bring-up at
        // 0x29 and BOTH end up on one address (two sensors' readings
        // merged into one tile). Park it on a spare address now, then
        // adopt it into whichever slot fails bring-up below — the bot
        // stays fully functional on a broken XSHUT wire.
        const uint8_t TEMP_ADDR = 0x35;
        VL53L0X parked;
        bool stuckParked = false;
        {
            const uint8_t scan[7] = { 0x29, Config::TOF_ADDR_F, Config::TOF_ADDR_L,
                                      Config::TOF_ADDR_R, Config::TOF_ADDR_FL,
                                      Config::TOF_ADDR_FR, TEMP_ADDR };
            for (int k = 0; k < 7; k++) {
                if (!i2cPing(scan[k])) continue;
                parked.setAddress(scan[k]);    // attach object to the stuck device
                parked.setAddress(TEMP_ADDR);  // move it off the boot address
                stuckParked = i2cPing(TEMP_ADDR);
                Serial.printf("[WARN] ToF ignoring XSHUT @0x%02X -> parked @0x%02X\n",
                              scan[k], TEMP_ADDR);
                break;
            }
        }

        // ── VL53L0X: bring up one at a time, assign unique address ─
        // A sensor that fails gets 3 attempts with a full XSHUT reset
        // between them (covers slow power-rail rise / marginal wiring).
        // A sensor that still fails is left held in reset and flagged in
        // failMask — NEVER halt here: the dashboard must stay alive so
        // the failure is visible and Init Sensors can be retried.
        failMask = 0;
        warnMask = 0;
        for (int i = 0; i < 5; i++) {
            // Re-init support: XSHUT LOW hardware-resets the sensor to the
            // factory address 0x29, but the driver object still remembers
            // the custom address from the previous init() — reconstruct it
            // so it probes 0x29 again. Without this, every re-init "loses"
            // all previously-working sensors.
            tof[i] = VL53L0X();
            bool ok = false;
            for (int attempt = 0; attempt < 3 && !ok; attempt++) {
                if (attempt) {
                    digitalWrite(TOF_CFG[i].xshut, LOW);
                    delay(20);
                }
                digitalWrite(TOF_CFG[i].xshut, HIGH);
                delay(attempt ? 30 : 10);
                ok = tof[i].init();
            }
            if (!ok && stuckParked) {
                // This slot's sensor never appeared at 0x29 — it must be
                // the stuck-XSHUT one we parked. Adopt it into this slot.
                tof[i] = parked;
                if (tof[i].init()) {
                    stuckParked = false;
                    warnMask |= (1 << i);
                    ok = true;
                    Serial.printf("[WARN] ToF-%s XSHUT wire broken - recovered via fallback. FIX THE WIRE!\n",
                                  TOF_LABEL[i]);
                } else {
                    tof[i] = VL53L0X();
                }
            }
            if (!ok) {
                failMask |= (1 << i);
                digitalWrite(TOF_CFG[i].xshut, LOW);  // keep dead sensor off the bus
                rawDist[i] = 2000;
                Serial.printf("[FAIL] ToF-%s not found (3 tries)\n", TOF_LABEL[i]);
                continue;
            }
            tof[i].setAddress(TOF_CFG[i].addr);
            tof[i].setTimeout(50);
            tof[i].setMeasurementTimingBudget(20000); // 20 ms
            tof[i].startContinuous(20);
            Serial.printf("[OK]  ToF-%s @ 0x%02X\n", TOF_LABEL[i], TOF_CFG[i].addr);
        }

        // ── MPU-6050 ─────────────────────────────────────────────
        initIMU();
        Serial.println(F("[OK]  MPU-6050"));
        // ready even on partial failure: the surviving sensors + IMU
        // stream to the dashboard, which is how you find the dead one.
        ready = true;
        return failMask == 0;
    }

    bool isReady() { return ready; }
    uint8_t getFailMask() { return failMask; }
    uint8_t getWarnMask() { return warnMask; }
    const char* tofLabel(int i) { return (i >= 0 && i < 5) ? TOF_LABEL[i] : "?"; }

    // Full gyro-offset calibration. Robot must be perfectly still.
    // samples × 5 ms — e.g. 600 samples = 3 s. Returns the offset so
    // the caller can persist it to flash.
    int16_t calibrateGyro(uint16_t samples) {
        Serial.print(F("  Calibrating gyro (keep still)"));
        int32_t sum = 0;
        for (uint16_t i = 0; i < samples; i++) {
            sum += readRawGZ();
            if (i % 100 == 0) Serial.print('.');
            delay(5);
        }
        gzOffset = (int16_t)(sum / samples);
        Serial.printf(" offset=%d LSB (%.4f°/s)\n", gzOffset, gzOffset / 65.5f);
        return gzOffset;
    }

    int16_t getGyroOffset()            { return gzOffset; }
    void    setGyroOffset(int16_t off) { gzOffset = off; }

    void update() {
        if (!ready) return;   // I²C/sensors not initialised yet

        // Non-blocking ToF poll: only fetch a range when the sensor's
        // data-ready interrupt flag is set; otherwise keep last value.
        // Sensors free-run at 20 ms, loop runs at 5 ms, so each read
        // is at most 20 ms old — same freshness as blocking, no stall.
        for (int i = 0; i < 5; i++) {
            if (failMask & (1 << i)) continue;   // dead sensor: stays at 2000
            if ((tof[i].readReg(VL53L0X::RESULT_INTERRUPT_STATUS) & 0x07) != 0) {
                uint16_t r = tof[i].readReg16Bit(VL53L0X::RESULT_RANGE_STATUS + 10);
                tof[i].writeReg(VL53L0X::SYSTEM_INTERRUPT_CLEAR, 0x01);
                rawDist[i] = (r > 2000) ? 2000 : r;   // cap out-of-range
            }
        }

        // Integrate gyro-Z for yaw
        uint32_t now = micros();
        float dt = (float)(now - lastUs) * 1e-6f;
        lastUs = now;
        if (dt > 0.1f) dt = 0.005f;   // clamp stale first call

        int16_t gz = readRawGZ() - gzOffset;
        yawRate   = gz / 65.5f;          // 65.5 LSB/°/s at ±500 dps
        yawAccum += yawRate * dt;
    }

    // ── ToF getters ───────────────────────────────────────────────
    uint16_t getDistFront()     { return rawDist[0]; }
    uint16_t getDistLeft()      { return rawDist[1]; }
    uint16_t getDistRight()     { return rawDist[2]; }
    uint16_t getDistLeftDiag()  { return rawDist[3]; }
    uint16_t getDistRightDiag() { return rawDist[4]; }

    // ── IMU getters ───────────────────────────────────────────────
    float getHeading()   { return yawAccum - yawBase; }
    float getYawRate()   { return yawRate; }   // cached — no I²C traffic
    float getGyroRateZ() { return (readRawGZ() - gzOffset) / 65.5f; }

    // resetHeading: called at the start of every driveForward() and doTurn().
    // Robot is always stationary here, so we take 10 fresh gyro samples to
    // update gzOffset dynamically. Eliminates bias drift that built up over
    // the previous cell. 50ms cost — fine since we're already stopped.
    void resetHeading() {
        int32_t sum = 0;
        for (int i = 0; i < 10; i++) {
            sum += readRawGZ();
            delay(5);
        }
        gzOffset = (int16_t)(sum / 10);
        yawBase  = yawAccum;
    }

    // ── Wall presence predicates ──────────────────────────────────
    bool hasWallFront() { return rawDist[0] < g_wallThresholdMM; }
    bool hasWallLeft()  { return rawDist[1] < g_wallThresholdMM; }
    bool hasWallRight() { return rawDist[2] < g_wallThresholdMM; }

    // ── 5-sensor wall-centering error (mm) ───────────────────────
    // CONTINUOUS centering: whenever a side wall is present (closer than
    // WALL_PRESENT_MM) it is used as an absolute straightness reference,
    // across the whole corridor — not just when dangerously close. This is
    // what keeps a small heading tilt from accumulating cell-to-cell and
    // eventually driving into a wall. In open cells (no side walls) it
    // returns 0 and IMU heading-hold carries that stretch.
    //
    // Dead zone (WALL_DEAD_MM) rejects VL53L0X shot noise (~10-15mm).
    // Returns: +ve = too far left (steer right), -ve = too far right (steer left)
    float getCellCenterError() {
        const float SET     = Config::SIDE_SETPOINT;      // centred distance to a side wall
        const float PRESENT = Config::WALL_PRESENT_MM;    // wall present if closer than this
        const float DEAD    = Config::WALL_DEAD_MM;
        const float CLAMP   = Config::WALL_CENTER_CLAMP;

        float L = (float)rawDist[1];
        float R = (float)rawDist[2];
        bool  wL = L < PRESENT;
        bool  wR = R < PRESENT;

        float raw = 0.0f;
        if (wL && wR) {
            raw = (R - L) * 0.5f;      // both walls → steer to the midline
        } else if (wL) {
            raw = SET - L;             // only left wall → hold setpoint distance from it
        } else if (wR) {
            raw = R - SET;             // only right wall → hold setpoint distance from it
        } else {
            // No side walls: use forward-diagonals for early centering if
            // both see a wall ahead, else leave it to IMU heading-hold.
            float FL = (float)rawDist[3];
            float FR = (float)rawDist[4];
            const float DP = PRESENT + 70.0f;   // diagonals sit farther by geometry
            if (FL < DP && FR < DP) raw = (FR - FL) * 0.3f;
            else return 0.0f;
        }

        if (fabsf(raw) < DEAD) return 0.0f;
        if (raw >  CLAMP) raw =  CLAMP;   // never command a violent swerve
        if (raw < -CLAMP) raw = -CLAMP;
        return raw;   // caller applies POSITION_Kp (update() is already 200Hz)
    }

}
