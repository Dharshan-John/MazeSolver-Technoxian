
#ifndef PINS_H
#define PINS_H
#include<cstdint>

namespace Pins{

    constexpr uint8_t MOTORA_PWM_PINA = 24;
    constexpr uint8_t MOTORA_DIR_PIN1 = 25;
    constexpr uint8_t MOTORA_DIR_PIN2 = 21;

    constexpr uint8_t MOTORB_PWM_PINB = 18;
    constexpr uint8_t MOTORB_DIR_PIN1 = 19;
    constexpr uint8_t MOTORB_DIR_PIN2 = 23;

    constexpr uint8_t ENCODER_A1_PIN = 34;
    constexpr uint8_t ENCODER_A2_PIN = 35;
    constexpr uint8_t ENCODER_B1_PIN = 17;
    constexpr uint8_t ENCODER_B2_PIN = 18;

    constexpr uint8_t I2C_SDA_PIN = 21;
    constexpr uint8_t I2C_SCL_PIN = 22;

    constexpr uint8_t TOF1_INT_PIN = 14;
    constexpr uint8_t TOF2_INT_PIN = 25;
    constexpr uint8_t TOF3_INT_PIN = 3;
    constexpr uint8_t TOF4_INT_PIN = 13;
    constexpr uint8_t TOF5_INT_PIN = 1;
    
}

#endif