
#ifndef ENCODERS_H
#define ENCODERS_H
#include<cstdint>

namespace Encoders {
    void initEncoders();
    int16_t getLeftEncoderCount();
    int16_t getRightEncoderCount();
    void resetEncoders();
}

#endif