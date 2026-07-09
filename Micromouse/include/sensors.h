
#ifndef SENSORS_H
#define SENSORS_H
#include<cstdint>

// Runtime-tunable wall-detect threshold (dashboard, saved to flash)
extern float g_wallThresholdMM;

namespace Sensors {

    // Initialisation and Calibration
    bool init();                             // false if any ToF failed (see getFailMask)
    bool isReady();                          // true after init() — even partial, so the
                                             // dashboard can show the surviving sensors
    uint8_t getFailMask();                   // bit i set = ToF i failed init
    uint8_t getWarnMask();                   // bit i set = ToF i works but its
                                             // XSHUT wire is broken (fix it!)
    const char* tofLabel(int i);             // "F","L","R","FL","FR"
    void update();

    // Gyro offset calibration & persistence hooks
    int16_t calibrateGyro(uint16_t samples); // robot must be still; returns offset
    int16_t getGyroOffset();
    void    setGyroOffset(int16_t off);      // restore a saved offset

    // TOF Distance Readings
    uint16_t getDistFront();
    uint16_t getDistLeftDiag();
    uint16_t getDistRightDiag();
    uint16_t getDistLeft();
    uint16_t getDistRight();

    // IMU Functions
    float getHeading();
    float getYawRate();       // cached °/s from last update() — no I²C read
    float getGyroRateZ();     // fresh I²C read — avoid in control loops
    void resetHeading();

    bool hasWallFront();
    bool hasWallLeft();
    bool hasWallRight();

    float getCellCenterError();

}

#endif
