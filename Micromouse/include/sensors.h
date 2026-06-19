
#ifndef SENSORS_H
#define SENSORS_H
#include<cstdint>

namespace Sensors {
    
    // Initialisation and Calibration
    void init();
    void update();

    // TOF Distance Readings
    uint16_t getDistFront();
    uint16_t getDistLeftDiag();
    uint16_t getDistRightDiag();
    uint16_t getDistLeft();
    uint16_t getDistRight();

    // IMU Functions
    float getHeading();
    float getGyroRateZ();
    void resetHeading();

    bool hasWallFront();
    bool hasWallLeft();
    bool hasWallRight();

    float getCellCenterError();

}

#endif