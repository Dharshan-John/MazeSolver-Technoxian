
#include "motor.h"
#include "pins.h"
#include "config.h"
#include <Arduino.h>

namespace Motors{
    void initMotors(){
        pinMode(Pins::MOTORA_PWM_PINA, OUTPUT);
        pinMode(Pins::MOTORA_DIR_PIN1, OUTPUT);
        pinMode(Pins::MOTORA_DIR_PIN2, OUTPUT);

        pinMode(Pins::MOTORB_PWM_PINB, OUTPUT);
        pinMode(Pins::MOTORB_DIR_PIN1, OUTPUT);
        pinMode(Pins::MOTORB_DIR_PIN2, OUTPUT);
        // Motors start completely stopped
        stopMotors();
    }

    void setMotorSpeed(int16_t leftspeed, int16_t rightspeed){
        // Set direction for left motor
        leftspeed = constrain(leftspeed, -Config::MAX_SPEED, Config::MAX_SPEED);
        rightspeed = constrain(rightspeed, -Config::MAX_SPEED, Config::MAX_SPEED);

        if(leftspeed >= 0){
            digitalWrite(Pins::MOTORA_DIR_PIN1, HIGH);
            digitalWrite(Pins::MOTORA_DIR_PIN2, LOW);
            analogWrite(Pins::MOTORA_PWM_PINA, leftspeed);
        } else {
            digitalWrite(Pins::MOTORA_DIR_PIN1, LOW);
            digitalWrite(Pins::MOTORA_DIR_PIN2, HIGH);
            analogWrite(Pins::MOTORA_PWM_PINA, -leftspeed);
        }

        if(rightspeed >= 0){
            digitalWrite(Pins::MOTORB_DIR_PIN1, HIGH);
            digitalWrite(Pins::MOTORB_DIR_PIN2, LOW);
            analogWrite(Pins::MOTORB_PWM_PINB, rightspeed);
        } else {
            digitalWrite(Pins::MOTORB_DIR_PIN1, LOW);
            digitalWrite(Pins::MOTORB_DIR_PIN2, HIGH);
            analogWrite(Pins::MOTORB_PWM_PINB, -rightspeed);
        }
    }

    void stopMotors(){
        analogWrite(Pins::MOTORA_PWM_PINA, 0);
        analogWrite(Pins::MOTORB_PWM_PINB, 0);
        digitalWrite(Pins::MOTORA_DIR_PIN1, LOW);
        digitalWrite(Pins::MOTORA_DIR_PIN2, LOW);
        digitalWrite(Pins::MOTORB_DIR_PIN1, LOW);
        digitalWrite(Pins::MOTORB_DIR_PIN2, LOW);
    }
}
