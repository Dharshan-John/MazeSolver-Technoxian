
#include "motor.h"
#include "pins.h"
#include "config.h"
#include <Arduino.h>

// Runtime-tunable trim — dashboard can update this without reflash
float g_motorTrimRight = Config::MOTOR_TRIM_RIGHT;

namespace Motors{
    void initMotors(){
        // STBY is hardwired to 3V3 on PCB — no GPIO needed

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
        // Apply trim: right motor is slightly faster, scale it down
        rightspeed = (int16_t)(rightspeed * g_motorTrimRight);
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
        // TB6612FNG SHORT BRAKE: IN1=H IN2=H PWM=H → motor windings shorted → hard stop
        // Much less coast than coast mode (IN1=L IN2=L PWM=0)
        digitalWrite(Pins::MOTORA_DIR1, HIGH);
        digitalWrite(Pins::MOTORA_DIR2, HIGH);
        analogWrite(Pins::MOTORA_PWM, 255);
        digitalWrite(Pins::MOTORB_DIR1, HIGH);
        digitalWrite(Pins::MOTORB_DIR2, HIGH);
        analogWrite(Pins::MOTORB_PWM, 255);
    }
}
