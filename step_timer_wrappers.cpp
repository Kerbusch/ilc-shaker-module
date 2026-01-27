#include <Arduino.h>
#include "Config.hpp"
#include "StepTimer.hpp"

// These externs refer to the globals defined in main.cpp
extern volatile bool stepperRunning;
extern volatile uint32_t currentStepFreq;

// Wrapper implementations

void startStepGenerator() {
//    Serial1.print("[W] startStepGenerator called (currentStepFreq=");
//    Serial1.print(currentStepFreq);
//    Serial1.print(" stepperRunning=");
//    Serial1.print(stepperRunning);
//    Serial1.println(")");

    // Only start the timer if it is not already running
    if (!stepperRunning) {
        uint32_t freq = currentStepFreq ? currentStepFreq : 1;
//        Serial1.print("[W] starting timer at ");
//        Serial1.println(freq);
        startStepTimer(freq);
    } else {
//        Serial1.println("[W] startStepGenerator: timer already running, skip start");
    }
}

void stopStepGenerator() {
//    Serial1.println("[W] stopStepGenerator called");
    stopStepTimer();
}

void setStepFrequency(float stepsPerSec) {
//    Serial1.print("[W] setStepFrequency called: ");
//    Serial1.println(stepsPerSec);
    if (stepsPerSec <= 0.0f) {
        stopStepGenerator();
        return;
    }

    uint32_t freq = (uint32_t)(stepsPerSec + 0.5f);
    if (freq == 0) {
        stopStepGenerator();
        return;
    }

    currentStepFreq = freq;

    if (stepperRunning) {
//        Serial1.print("[W] updateStepTimerFrequency -> ");
//        Serial1.println(freq);
        updateStepTimerFrequency(freq);
    } else {
//        Serial1.print("[W] startStepTimer -> ");
//        Serial1.println(freq);
        startStepTimer(freq);
    }
}