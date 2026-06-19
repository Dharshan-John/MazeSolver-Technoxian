#include "encoders.h"
#include "pins.h"
#include <Arduino.h>

// ================================================================
//  encoders.cpp  —  Quadrature encoder reading via GPIO interrupts
//
//  Hardware:
//    Left  motor encoder: A1=GPIO34, A2=GPIO35
//    Right motor encoder: B1=GPIO39, B2=GPIO36
//
//  GPIO 34-39 are input-only on ESP32 — no internal pull-ups.
//  Use external 10kΩ pull-ups to 3.3V on your PCB.
//
//  ISR placement:
//    IRAM_ATTR forces ISRs into IRAM so they execute even when
//    the flash cache is being accessed by another task.
//
//  Decoding strategy:
//    Interrupt on CHANGE of channel A; sample channel B to get
//    direction. This gives 2× resolution (rising + falling of A).
// ================================================================

namespace Encoders {

    // Volatile because they're written in ISR, read in main loop
    static volatile int32_t leftCount  = 0;
    static volatile int32_t rightCount = 0;

    // ── Interrupt Service Routines ────────────────────────────────

    static void IRAM_ATTR isrLeftA() {
        bool A = digitalRead(Pins::ENCODER_A1);
        bool B = digitalRead(Pins::ENCODER_A2);
        // Clockwise (forward) if A and B are same on rising edge
        if (A == B) leftCount++;
        else        leftCount--;
    }

    static void IRAM_ATTR isrRightA() {
        bool A = digitalRead(Pins::ENCODER_B1);
        bool B = digitalRead(Pins::ENCODER_B2);
        // Right motor wired in mirror orientation — invert so positive
        // means forward for both motors.
        if (A != B) rightCount++;
        else        rightCount--;
    }

    // ── Public interface ─────────────────────────────────────────

    void initEncoders() {
        // Input-only pins (34-39) don't support INPUT_PULLUP —
        // external pull-ups must be on the PCB.
        pinMode(Pins::ENCODER_A1, INPUT);
        pinMode(Pins::ENCODER_A2, INPUT);
        pinMode(Pins::ENCODER_B1, INPUT);
        pinMode(Pins::ENCODER_B2, INPUT);

        attachInterrupt(digitalPinToInterrupt(Pins::ENCODER_A1),
                        isrLeftA,  CHANGE);
        attachInterrupt(digitalPinToInterrupt(Pins::ENCODER_B1),
                        isrRightA, CHANGE);

        leftCount  = 0;
        rightCount = 0;
    }

    int16_t getLeftEncoderCount() {
        noInterrupts();
        int32_t v = leftCount;
        interrupts();
        return (int16_t)v;   // saturates at ±32767 — fine for one cell
    }

    int16_t getRightEncoderCount() {
        noInterrupts();
        int32_t v = rightCount;
        interrupts();
        return (int16_t)v;
    }

    void resetEncoders() {
        noInterrupts();
        leftCount  = 0;
        rightCount = 0;
        interrupts();
    }

}
