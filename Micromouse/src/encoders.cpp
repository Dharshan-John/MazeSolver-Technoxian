#include "encoders.h"
#include "pins.h"
#include <Arduino.h>

// ================================================================
//  encoders.cpp  —  Single-channel encoder (channel A, RISING only)
//
//  Matches calibration test code: MM_PER_TICK = 0.16824 mm/pulse
//  Direction is inferred from motor command — not from encoder.
//  GPIO 34 (left) and GPIO 36/VP (right) are input-only, no pull-ups.
// ================================================================

namespace Encoders {

    static volatile int32_t leftCount  = 0;
    static volatile int32_t rightCount = 0;

    static void IRAM_ATTR isrLeft()  { leftCount++;  }
    static void IRAM_ATTR isrRight() { rightCount++; }

    void initEncoders() {
        pinMode(Pins::ENCODER_A1, INPUT);
        pinMode(Pins::ENCODER_B1, INPUT);

        attachInterrupt(digitalPinToInterrupt(Pins::ENCODER_A1), isrLeft,  RISING);
        attachInterrupt(digitalPinToInterrupt(Pins::ENCODER_B1), isrRight, RISING);

        leftCount  = 0;
        rightCount = 0;
    }

    int32_t getLeftEncoderCount() {
        noInterrupts();
        int32_t v = leftCount;
        interrupts();
        return v;
    }

    int32_t getRightEncoderCount() {
        noInterrupts();
        int32_t v = rightCount;
        interrupts();
        return v;
    }

    void resetEncoders() {
        noInterrupts();
        leftCount  = 0;
        rightCount = 0;
        interrupts();
    }

}
