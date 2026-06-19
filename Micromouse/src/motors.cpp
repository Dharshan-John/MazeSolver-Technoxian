
#include "motor.h"
#include "pins.h"
#include "config.h"
#include <Arduino.h>

namespace Motors{
    void initMotors(){
        // STBY must be HIGH for TB6612FNG to be active
        pinMode(Pins::MOTOR_STBY,    OUTPUT);
        digitalWrite(Pins::MOTOR_STBY, HIGH);

        pinMode(Pins::MOTORA_PWM,  OUTPUT);
        pinMode(Pins::MOTORA_DIR1, OUTPUT);
        pinMode(Pins::MOTORA_DIR2, OUTPUT);

        pinMode(Pins::MOTORB_PWM,  OUTPUT);
        pinMode(Pins::MOTORB_DIR1, OUTPUT);
        pinMode(Pins::MOTORB_DIR2, OUTPUT);

        // Motors start completely stopped
        stopMotors();
    }

    void setMotorSpeed(int16_t leftspeed, int16_t rightspeed){
        leftspeed  = constrain(leftspeed,  -Config::MAX_SPEED, Config::MAX_SPEED);
        rightspeed = constrain(rightspeed, -Config::MAX_SPEED, Config::MAX_SPEED);

        if(leftspeed >= 0){
            digitalWrite(Pins::MOTORA_DIR1, HIGH);
            digitalWrite(Pins::MOTORA_DIR2, LOW);
            analogWrite(Pins::MOTORA_PWM, leftspeed);
        } else {
            digitalWrite(Pins::MOTORA_DIR1, LOW);
            digitalWrite(Pins::MOTORA_DIR2, HIGH);
            analogWrite(Pins::MOTORA_PWM, -leftspeed);
        }

        if(rightspeed >= 0){
            digitalWrite(Pins::MOTORB_DIR1, HIGH);
            digitalWrite(Pins::MOTORB_DIR2, LOW);
            analogWrite(Pins::MOTORB_PWM, rightspeed);
        } else {
            digitalWrite(Pins::MOTORB_DIR1, LOW);
            digitalWrite(Pins::MOTORB_DIR2, HIGH);
            analogWrite(Pins::MOTORB_PWM, -rightspeed);
        }
    }

    void stopMotors(){
        analogWrite(Pins::MOTORA_PWM, 0);
        analogWrite(Pins::MOTORB_PWM, 0);
        digitalWrite(Pins::MOTORA_DIR1, LOW);
        digitalWrite(Pins::MOTORA_DIR2, LOW);
        digitalWrite(Pins::MOTORB_DIR1, LOW);
        digitalWrite(Pins::MOTORB_DIR2, LOW);
    }
}
