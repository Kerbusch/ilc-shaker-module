//
// Created by daan on 3-12-2025.
//

#include "MotorControl.hpp"
#include <Wire.h>
#include "Config.hpp"

extern void startStepGenerator();
extern void stopStepGenerator();
extern void setStepFrequency(float stepsPerSecond);

// ---- AS5600 ----
static uint16_t readAS5600() {
    Wire.beginTransmission(0x36);
    Wire.write(0x0C);               // ANGLE register
    Wire.endTransmission(false);
    Wire.requestFrom(0x36, 2);

    uint16_t angle = Wire.read() << 8;
    angle |= Wire.read();
    return angle & 0x0FFF;          // 12-bit
}

// shortest signed distance (-2048 .. +2047)
static int16_t angleError(uint16_t current, uint16_t target) {
    int16_t d = target - current;
    if (d > 2048)  d -= 4096;
    if (d < -2048) d += 4096;
    return d;
}

MotorControl::MotorControl() {}
// todo: implement constructor logic

void MotorControl::update() {
    // ---------- Real dt ----------
    uint32_t now_us = micros();

    if (last_update_us == 0) {
        last_update_us = now_us;
        return;
    }

    float dt = (now_us - last_update_us) * 1e-6f;
    last_update_us = now_us;

    // Hard safety clamps (critical)
    if (dt < 0.0001f) dt = 0.0001f;  // 100 µs
    if (dt > 0.05f)   dt = 0.05f;    // 50 ms

    // ---------- State machine ----------
    switch (shake_state) {

        case ACCELERATING:
            current_rpm += acceleration * dt;
            if (current_rpm >= target_speed) {
                current_rpm = target_speed;
                shake_state = RUNNING;
            }
            break;

        case RUNNING:
            // hold speed
            break;

        case DECELERATING:
            current_rpm -= acceleration * dt;
            if (current_rpm <= 0.0f) {
                current_rpm = 0.0f;
                shake_state = STOPPED;
            }
            break;

        case DECELERATING_TO_STOP:
            current_rpm -= acceleration * dt;
            if (current_rpm <= CRAWL_RPM) {
                current_rpm = CRAWL_RPM;
                shake_state = DECELERATING_TO_STOP_AT_HOME;
            }
            break;

        case DECELERATING_TO_STOP_AT_HOME: {
            current_rpm -= acceleration * dt;
            if (current_rpm <= CRAWL_RPM) {
                current_rpm = CRAWL_RPM;
                shake_state = DECELERATING_TO_STOP_AT_HOME;
            }

            // Crawl while checking absolute position
            current_rpm = CRAWL_RPM;

            uint16_t angle = readAS5600();
            int16_t err = angleError(angle, HOME_ANGLE);

            Serial1.print("[MC] angle=");
            Serial1.print(angle);
            Serial1.print("[MC] err=");
            Serial1.print(err);

            if (abs(err) <= ANGLE_TOLERANCE) {
                current_rpm = 0.0f;
                shake_state = STOPPED;
            }
            break;
        }

        case DECELERATING_TO_HOME: {

            // Decelerate from current speed
            current_rpm -= acceleration * dt;

            if (current_rpm <= CRAWL_RPM) {
                current_rpm = CRAWL_RPM;
                shake_state = HOMING_CRAWL;
            }

            break;
        }

        case HOMING_CRAWL: {

            // Read absolute position
            uint16_t angle = readAS5600();
            int16_t err = angleError(angle, HOME_ANGLE);

            // Debug
            Serial1.print("[MC] angle=");
            Serial1.print(angle);
            Serial1.print(" err=");
            Serial1.println(err);

            // Select direction toward home
            if (err > 0) {
                setDirection(true);
            } else {
                setDirection(false);
            }

            // Constant crawl speed
            current_rpm = CRAWL_RPM;

            // Stop at home
            if (abs(err) <= ANGLE_TOLERANCE) {
                current_rpm = 0.0f;
                stopStepGenerator();
                shake_state = STOPPED;
            }

            break;
        }

        case STOPPED:
        case STOPPED_AND_NOT_LOCKED:
            current_rpm = 0.0f;
            stopStepGenerator();
            shake_state = STOPPED;

        case ECO_MODE:
        case MANUAL_MODE:
        case BOOT_PROCESS_RUNNING:
        default:
            current_rpm = 0.0f;
            break;
    }

    // ---------- Safety clamps ----------
    if (current_rpm < 0.0f) current_rpm = 0.0f;
    if (current_rpm > speed_max) current_rpm = speed_max;

    // ---------- Step generation (TCC) ----------
    // Hysteresis settings to avoid transient dips killing the motor during accel
    const float MIN_STEPS_PER_SEC = 5.0f;   // previous absolute floor
    const uint8_t UNDER_LIMIT_HYST = 3;    // require N consecutive under-limit cycles to stop
    static uint8_t underLimitCounter = 0;

    if (current_rpm >= 1.0f) {
        float stepsPerSec = (current_rpm * STEPS_PER_REV) / 60.0f;

        // Debug: print periodic status (throttled)
        static uint16_t dbgCounter = 0;
        dbgCounter++;
        if ((dbgCounter & 0x3F) == 0) { // every 64 updates
//            Serial1.print("[MC] rpm=");
//            Serial1.print(current_rpm);
//            Serial1.print(" target=");
//            Serial1.print(target_speed);
//            Serial1.print(" steps/s=");
//            Serial1.print(stepsPerSec);
//            Serial1.print(" underCnt=");
//            Serial1.println(underLimitCounter);
        }

        // Absolute safety floor with hysteresis
        if (stepsPerSec < MIN_STEPS_PER_SEC) {
            // increment debounce counter; only stop when it stays below threshold
            underLimitCounter++;
            if (underLimitCounter >= UNDER_LIMIT_HYST) {
                // give up and stop generator after stable low condition
//                Serial1.println("[MC] stepsPerSec under threshold - stopping generator");
                stopStepGenerator();
                // optionally disable motor power to save energy / avoid heating
                // disableMotorPower(); // uncomment if desired
            }
            // don't attempt to start/update generator while below threshold
            return;
        } else {
            // reset counter on a good frequency
            underLimitCounter = 0;
        }

        // Ensure driver is enabled before starting pulses
//        Serial1.println("[MC] enabling motor and requesting frequency");
        enableMotorPower();

        // Request frequency and start generator
//        Serial1.print("[MC] setStepFrequency ");
//        Serial1.println(stepsPerSec);
        setStepFrequency(stepsPerSec);

        // startStepGenerator is idempotent (wrapper will start if not running)
//        Serial1.println("[MC] startStepGenerator()");
        startStepGenerator();
    } else {
        // below 1 rpm -> stop generator immediately
//        Serial1.println("[MC] rpm < 1 -> stopStepGenerator()");
        stopStepGenerator();
    }
}

void MotorControl::shakeOn(int speed, int duration) {
    if (speed > 0) target_speed = speed;
    if (duration > 0) shake_time_duration = duration;

    // Debug
//    Serial1.print("[MotorControl] shakeOn called, target_speed=");
//    Serial1.println(target_speed);

    // Seed safe initial speed
    current_rpm = 1.0f;

    shake_state = ACCELERATING;
}

void MotorControl::shakeOff() {
    current_rpm = 0;
    shake_state = DECELERATING_TO_STOP;
}

void MotorControl::stopSmooth() {
    shake_state = DECELERATING_TO_STOP;
}

void MotorControl::stopImmediate() {
    current_rpm = 0;
    shake_state = STOPPED_AND_NOT_LOCKED;
}

void MotorControl::goHome() {
    shake_state = DECELERATING_TO_HOME;
}

int MotorControl::getActualSpeed() {
    return current_rpm;
}

int MotorControl::getTargetSpeed() const {
    return target_speed;
}

void MotorControl::setTargetSpeed(int _target_speed) {
    target_speed = constrain(_target_speed, speed_min, speed_max);
}

int MotorControl::getSpeedMin() const {
    return speed_min;
}

int MotorControl::getSpeedMax() const {
    return speed_max;
}

MotorControl::ShakeState MotorControl::getShakeState() const {
    return shake_state;
}

int MotorControl::getAcceleration() const {
    return acceleration;
}

void MotorControl::setAcceleration(int _acceleration) {
    acceleration = constrain(_acceleration, acceleration_min, acceleration_max);
}

int MotorControl::getAccelerationMax() const {
    return acceleration_max;
}

int MotorControl::getAccelerationMin() const {
    return acceleration_min;
}

void MotorControl::enableMotorPower() {
    digitalWrite(ENABLE_PIN, LOW);
//    Serial1.print("[MC] enableMotorPower -> pin ");
//    Serial1.print(ENABLE_PIN);
//    Serial1.println(" set LOW");
}

void MotorControl::disableMotorPower() {
    digitalWrite(ENABLE_PIN, HIGH);
//    Serial1.println("[MC] disableMotorPower -> pin set HIGH");
    shake_state = ECO_MODE;
}

void MotorControl::setDirection(bool dir) {
    if (current_rpm == 0) {
        digitalWrite(DIR_PIN, dir);
    }
}