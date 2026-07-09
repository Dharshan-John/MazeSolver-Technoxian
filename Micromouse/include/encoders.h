
#ifndef ENCODERS_H
#define ENCODERS_H
#include<cstdint>

namespace Encoders {
    void initEncoders();
    int32_t getLeftEncoderCount();
    int32_t getRightEncoderCount();
    void resetEncoders();
}

#endif
