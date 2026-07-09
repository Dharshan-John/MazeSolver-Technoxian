
#ifndef MOTORS_H
#define MOTORS_H
#include<cstdint>

extern float g_motorTrimRight;   // runtime-tunable via dashboard

namespace Motors {
    void initMotors();
    void setMotorSpeed(int16_t leftspeed, int16_t rightspeed);
    void stopMotors();
}

#endif