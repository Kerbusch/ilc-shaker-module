//
// Created by daan on 3-12-2025.
//

#ifndef ILC_SHAKER_MOTORCONTROL_HPP
#define ILC_SHAKER_MOTORCONTROL_HPP

#include <Arduino.h>
#include "Config.hpp"

extern volatile bool stepperRunning;
extern volatile uint32_t currentStepFreq;
extern volatile bool stepState;
extern const int STEP_Pin;

class MotorControl {
    // Shaking state
    enum ShakeState {
        RUNNING,
        STOP_COMMAND_RECEIVED,
        BRAKING,
        STOPPED,
        MANUAL_MODE,
        ACCELERATING,
        DECELERATING,
        DECELERATING_TO_STOP,
        DECELERATING_TO_STOP_AT_HOME,
        STOPPED_AND_NOT_LOCKED,
        DECELERATING_TO_HOME,
        HOMING_CRAWL,
        ECO_MODE = 90,
        BOOT_PROCESS_RUNNING = 99
    }
            shake_state = STOPPED;

public:
    MotorControl();

    void update();

    void shakeOn(int speed = 0, int duration = 0);
    void shakeOff();

    // Stop functions
    void stopSmooth(); // Stops shaking within the defined deceleration time, go to the home position and locks in place.
    void stopImmediate(); // Shaker stops immediately at an undefined position ignoring the defined deceleration time.
    void goHome(); // Moves the shaker to the home position without shaking.

    // Enable and disable motor power (for manual adjustment)
     void enableMotorPower();
     void disableMotorPower();


    int getActualSpeed();

    int getTargetSpeed() const;

    void setTargetSpeed(int targetSpeed);

    int getSpeedMin() const;

    int getSpeedMax() const;

    int getAcceleration() const;

    void setAcceleration(int acceleration);

    int getAccelerationMax() const;

    int getAccelerationMin() const;

    ShakeState getShakeState() const;

    void setDirection(bool dir);

private:
    // Shake acceleration in RPM/s
    int acceleration = 5;
    int acceleration_min = MIN_ACCELERATION;
    int acceleration_max = MAX_ACCELERATION;

    // Shake target speed
    int target_speed = 50;
    int const speed_min = MIN_RPM;
    int const speed_max = MAX_RPM;

    // Current RPM
    float current_rpm = 0;
    uint32_t last_update_us = 0;
    uint32_t cruise_start_ms = 0;


    // Shake time remaining
    int shake_time_duration = 0;
    int shake_time_start = 0;

    // Shaking direction
    bool direction = true; // true = clockwise, false = counter-clockwise

    uint32_t lastStepMicros = 0;
    uint32_t stepIntervalMicros = 0;
};


#endif //ILC_SHAKER_MOTORCONTROL_HPP
