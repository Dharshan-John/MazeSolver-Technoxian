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
//  MPU-6050:
//    Direct I²C register access (no library needed).
//    Gyro-Z integrated every update() call for yaw tracking.
// ================================================================

namespace Sensors {

    // ── 5 VL53L0X sensor objects ─────────────────────────────────
    static VL53L0X tof[5];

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

    static bool initIMU() {

        // ── WHO_AM_I check — confirms MPU-6050 is on the bus
        Wire.beginTransmission(Config::GYRO_ADDR);
        if(Wire.endTransmission() != 0){
            Serial.println(F("[FAIL] MPU-6050 not found!"));
            return false;
        }

        // Wake up MPU-6050 (clear SLEEP bit in PWR_MGMT_1)
        Wire.beginTransmission(Config::GYRO_ADDR);
        Wire.write(0x6B); Wire.write(0x00);
        Wire.endTransmission();

        // Gyro full-scale = ±500 dps (GYRO_CONFIG: bits[4:3] = 01 → 0x08)
        Wire.beginTransmission(Config::GYRO_ADDR);
        Wire.write(0x1B); Wire.write(0x08);
        Wire.endTransmission();

        // Digital low-pass filter = 42 Hz (CONFIG register 0x1A, DLPF_CFG = 3)
        Wire.beginTransmission(Config::GYRO_ADDR);
        Wire.write(0x1A); Wire.write(0x03);
        Wire.endTransmission();

        // Sample rate divider: 1 kHz / (1+4) = 200 Hz
        Wire.beginTransmission(Config::GYRO_ADDR);
        Wire.write(0x19); Wire.write(0x04);
        Wire.endTransmission();

        // Calibrate gyro offset (keep robot perfectly still for ~2 s)
        Serial.print(F("  Calibrating gyro"));
        int32_t sum = 0;
        const int N = 400;
        for (int i = 0; i < N; i++) {
            sum += readRawGZ();
            if (i % 80 == 0) Serial.print('.');
            delay(5);
        }
        gzOffset = (int16_t)(sum / N);
        Serial.printf(" offset=%d LSB\n", gzOffset);

    // FIX 3: sanity check — ±500 dps range = 65.5 LSB/dps
    // A stationary robot should have offset well under 1000 LSB (~15 dps).
    // If it's larger, the chip is moving, still booting, or fault
        if(abs(gzOffset) > 100){
            Serial.println(F("[WARN] Gyro offset is large — check MPU-6050 orientation!"));
            return false;
        }
        lastUs = micros();
        return true;
    }

    // ── Public interface ─────────────────────────────────────────

    bool init() {
        Wire.begin(Pins::I2C_SDA, Pins::I2C_SCL);
        Wire.setClock(400000UL);

        // ── VL53L0X: shut all sensors down ───────────────────────
        for (int i = 0; i < 5; i++) {
            pinMode(TOF_CFG[i].xshut, OUTPUT);
            digitalWrite(TOF_CFG[i].xshut, LOW);
        }
        delay(10);

        // ── VL53L0X: bring up one at a time, assign unique address ─
        const char* labels[] = {"F", "L", "R", "FL", "FR"};
        for (int i = 0; i < 5; i++) {
            digitalWrite(TOF_CFG[i].xshut, HIGH);
            delay(5);

            if (!tof[i].init()) {
                Serial.printf("[FAIL] ToF-%s not found!\n", labels[i]);
                // Halt with fast blink
                while (true) {
                    digitalWrite(Pins::LED, HIGH); delay(100);
                    digitalWrite(Pins::LED, LOW);  delay(100);
                }
            }
            tof[i].setAddress(TOF_CFG[i].addr);
            tof[i].setTimeout(50);
            tof[i].setMeasurementTimingBudget(20000); // 20 ms
            tof[i].startContinuous(20);
            Serial.printf("[OK]  ToF-%s @ 0x%02X\n", labels[i], TOF_CFG[i].addr);
        }

        // ── MPU-6050 ─────────────────────────────────────────────
        if(!initIMU()){
            Serial.println(F("[FAIL] MPU-6050 init failed!"));
            return false;
        }
        Serial.println(F("[OK]  MPU-6050"));
        return false;
    }

    void update() {
        // Read all 5 ToF sensors (non-blocking continuous mode)
        for (int i = 0; i < 5; i++) {
            uint16_t r = tof[i].readRangeContinuousMillimeters();
            rawDist[i] = (r > 2000) ? 2000 : r;   // cap timeouts
        }

        // Integrate gyro-Z for yaw
        uint32_t now = micros();
        float dt = (float)(now - lastUs) * 1e-6f;
        lastUs = now;
        if (dt > 0.1f) dt = 0.005f;   // clamp stale first call

        int16_t gz = readRawGZ() - gzOffset;
        yawAccum += (gz / 65.5f) * dt;   // 65.5 LSB per deg/s at ±500 dps
    }

    // ── ToF getters ───────────────────────────────────────────────
    uint16_t getDistFront()     { return rawDist[0]; }
    uint16_t getDistLeft()      { return rawDist[1]; }
    uint16_t getDistRight()     { return rawDist[2]; }
    uint16_t getDistLeftDiag()  { return rawDist[3]; }
    uint16_t getDistRightDiag() { return rawDist[4]; }

    // ── IMU getters ───────────────────────────────────────────────
    float getHeading()    { return yawAccum - yawBase; }
    float getGyroRateZ()  { return (readRawGZ() - gzOffset) / 65.5f; }
    void  resetHeading()  { yawBase = yawAccum; }

    // ── Wall presence predicates ──────────────────────────────────
    bool hasWallFront() { return rawDist[0] < Config::WALL_THRESHOLD; }
    bool hasWallLeft()  { return rawDist[1] < Config::WALL_THRESHOLD; }
    bool hasWallRight() { return rawDist[2] < Config::WALL_THRESHOLD; }

    // ── 5-sensor wall-centering error (mm) ───────────────────────
    // Returns signed error:  +ve = robot too far left  → steer right
    //                        -ve = robot too far right → steer left
    // Priority: bilateral L+R > single wall > diagonal pair > IMU only
    float getCellCenterError() {
        bool hL  = rawDist[1] < 160;
        bool hR  = rawDist[2] < 160;
        bool hFL = rawDist[3] < 140;
        bool hFR = rawDist[4] < 140;

        if (hL && hR)
            return (float)rawDist[1] - (float)rawDist[2];

        if (hL)
            return (float)rawDist[1] - Config::SIDE_SETPOINT;

        if (hR)
            return Config::SIDE_SETPOINT - (float)rawDist[2];

        if (hFL && hFR)
            return ((float)rawDist[3] - (float)rawDist[4]) * 0.6f;

        if (hFL)
            return ((float)rawDist[3] - Config::DIAG_SETPOINT) * 0.6f;

        if (hFR)
            return (Config::DIAG_SETPOINT - (float)rawDist[4]) * 0.6f;

        return 0.0f;   // open space — IMU heading hold takes over
    }

}
