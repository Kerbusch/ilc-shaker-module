//
// Created by daan on 3-12-2025.
//

#ifndef ILC_SHAKER_CONFIG_HPP
#define ILC_SHAKER_CONFIG_HPP

// Pin definitions
#define DIR_PIN     5
#define STEP_PIN    6
#define ENABLE_PIN  9
#define SLEEP_PIN   10

// Motor configuration
//#define STEPDIVIDE 1
//#define STEPANGLE 1.8
//#define STEPSPERROTATION ((360 / STEPANGLE) * STEPDIVIDE)
#define DEFAULT_DIRECTION false // false = CW, true = CCW

#define STEPS_PER_REV 1600 // 200 * 8  // 200 steps/rev motor with 1.8° step angle and 8x microstepping

#define CRAWL_RPM 1

// Homing
#define HOME_ANGLE 0 // Home position angle in range 0 - 4095
#define ANGLE_TOLERANCE 100 // Tolerance for homing in angle units (0-4095)

// Timer configuration
#define TIMER_CLOCK (48000000UL / 1024)


// BioShake protocol constants
#define FIRMWARE_VERSION "1.8.00"
#define DEVICE_MODEL "Q.MTP-BIOSHAKE COMPATIBLE"
#define SERIAL_NUMBER "0000012345"
#define MIN_RPM 1
#define MAX_RPM 450
#define MIN_ACCELERATION 0
#define MAX_ACCELERATION 30

// Oscillation constants
#define DEFAULT_SHAKE_INTERVAL 100
#define MIN_SHAKE_INTERVAL 50
#define MAX_SHAKE_INTERVAL 1000


#endif //ILC_SHAKER_CONFIG_HPP
