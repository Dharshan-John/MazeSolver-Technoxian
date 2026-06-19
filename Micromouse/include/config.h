
#ifndef CONFIG_H
#define CONFIG_H
#include<cstdint>

namespace Config {

    constexpr int BASE_SPEED = 100;
    constexpr int MAX_SPEED = 255;
    constexpr int TURN_SPEED = 150;

    constexpr float POSITION_Kp = 1.5f;
    constexpr float POSITION_Ki = 0.0f;
    constexpr float POSITION_Kd = 0.1f;

    constexpr float ORIENTATION_Kp = 2.0f;
    constexpr float ORIENTATION_Ki = 0.0f;
    constexpr float ORIENTATION_Kd = 0.2f;

    constexpr uint8_t TOF1_ADDRESS = 0x29;
    constexpr uint8_t TOF2_ADDRESS = 0x30;
    constexpr uint8_t TOF3_ADDRESS = 0x31;
    constexpr uint8_t TOF4_ADDRESS = 0x32;
    constexpr uint8_t TOF5_ADDRESS = 0x33;

    constexpr uint8_t GYRO_I2C_ADDRESS = 0x68;

}

#endif