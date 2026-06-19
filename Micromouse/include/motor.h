
#ifndef MOTORS_H
#define MOTORS_H
#include<cstdint>

namespace Motors {
    void initMotors();
    void setMotorSpeed(int16_t leftspeed, int16_t rightspeed);
    void stopMotors();
}

#endif