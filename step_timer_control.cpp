#include <Arduino.h>
#include "wiring_private.h"
#include "Config.hpp"
#include "StepTimer.hpp"

// Globals defined in main.cpp (one definition only)
extern volatile bool stepState;
extern volatile bool stepperRunning;
extern volatile uint32_t currentStepFreq;

// Initialize TC4 and related state once
void initStepTimer() {
//    Serial1.println("[T] initStepTimer()");
    // Configure generic clock for TC4/TC5 (GCLK0)
    GCLK->CLKCTRL.reg = GCLK_CLKCTRL_ID(GCM_TC4_TC5) | GCLK_CLKCTRL_GEN_GCLK0 | GCLK_CLKCTRL_CLKEN;
    while (GCLK->STATUS.bit.SYNCBUSY) {}

    // Reset TC4
    TC4->COUNT16.CTRLA.reg = TC_CTRLA_SWRST;
    while (TC4->COUNT16.CTRLA.bit.SWRST || TC4->COUNT16.STATUS.bit.SYNCBUSY) {}

    // Set 16-bit mode and match frequency wave generation (MFRQ)
    TC4->COUNT16.CTRLA.reg = TC_CTRLA_MODE_COUNT16 | TC_CTRLA_WAVEGEN_MFRQ;
    while (TC4->COUNT16.STATUS.bit.SYNCBUSY) {}

    // Clear interrupts and flags
    TC4->COUNT16.INTENCLR.reg = TC_INTENCLR_MASK;
    TC4->COUNT16.INTFLAG.reg = TC_INTFLAG_MASK;

    // Ensure NVIC state is clean for TC4
    NVIC_DisableIRQ(TC4_IRQn);
    NVIC_ClearPendingIRQ(TC4_IRQn);
    // NVIC will be enabled when starting the timer
}

void startStepTimer(uint32_t freq) {
//    Serial1.print("[T] startStepTimer freq=");
//    Serial1.println(freq);

    if (freq == 0) return;

    uint32_t cc = (48000000UL / (2UL * freq));
    if (cc > 0) cc -= 1;
    if (cc == 0) cc = 1;
    if (cc > 0xFFFF) cc = 0xFFFF;

//    Serial1.print("[T] computed CC=");
//    Serial1.println(cc);

    static bool timerInitialized = false;
    if (!timerInitialized) {
        initStepTimer();
        timerInitialized = true;
    }

    // Set CC and wait for sync
    TC4->COUNT16.CC[0].reg = (uint16_t)cc;
    while (TC4->COUNT16.STATUS.bit.SYNCBUSY) {}

    // Clear any pending flags and enable match interrupt
    TC4->COUNT16.INTFLAG.reg = TC_INTFLAG_MC0;       // clear match flag
    TC4->COUNT16.INTENSET.reg = TC_INTENSET_MC0;     // enable match interrupt

    // Reset counter
    TC4->COUNT16.COUNT.reg = 0;
    while (TC4->COUNT16.STATUS.bit.SYNCBUSY) {}

    // Enable NVIC for TC4
    NVIC_ClearPendingIRQ(TC4_IRQn);
    NVIC_EnableIRQ(TC4_IRQn);

    // Enable timer (use prescaler DIV1)
    TC4->COUNT16.CTRLA.reg |= TC_CTRLA_PRESCALER_DIV1;
    TC4->COUNT16.CTRLA.reg |= TC_CTRLA_ENABLE;
    while (TC4->COUNT16.STATUS.bit.SYNCBUSY) {}

    // Update globals (defined in main.cpp)
    stepperRunning = true;
    currentStepFreq = freq;

//    Serial1.println("[T] timer started");
}

void stopStepTimer() {
//    Serial1.println("[T] stopStepTimer()");

    // Disable TC4 interrupts and timer
    TC4->COUNT16.INTENCLR.reg = TC_INTENCLR_MC0;
    // Disable timer
    TC4->COUNT16.CTRLA.reg &= ~TC_CTRLA_ENABLE;
    while (TC4->COUNT16.STATUS.bit.SYNCBUSY) {}

    // Clear pending flags
    TC4->COUNT16.INTFLAG.reg = TC_INTFLAG_MC0;

    // Disable NVIC so no stray handler runs
    NVIC_DisableIRQ(TC4_IRQn);

    // Update globals (defined in main.cpp)
    stepperRunning = false;
    currentStepFreq = 0;
    stepState = false;

    // Force STEP pin low
    digitalWrite(STEP_PIN, LOW);

//    Serial1.println("[T] timer stopped");
}

void updateStepTimerFrequency(uint32_t freq) {
//    Serial1.print("[T] updateStepTimerFrequency freq=");
//    Serial1.println(freq);

    if (freq == 0) {
        stopStepTimer();
        return;
    }

    if (!stepperRunning) {
        // start fresh
        startStepTimer(freq);
        return;
    }

    uint32_t cc = (48000000UL / (2UL * freq));
    if (cc > 0) cc -= 1;
    if (cc == 0) cc = 1;
    if (cc > 0xFFFF) cc = 0xFFFF;

    // Update CC register and wait for sync
    TC4->COUNT16.CC[0].reg = (uint16_t)cc;
    while (TC4->COUNT16.STATUS.bit.SYNCBUSY) {}

    // Update remembered frequency
    currentStepFreq = freq;

//    Serial1.println("[T] CC updated");
}

// TC4 IRQ Handler — minimal and fast using port toggle
extern "C" void TC4_Handler(void) {
    // Check match flag
    if (TC4->COUNT16.INTFLAG.bit.MC0) {
        TC4->COUNT16.INTFLAG.bit.MC0 = 1; // clear flag (write 1 to clear)

        // Fast toggle using PORT OUTTGL instead of digitalWrite
        uint32_t port = g_APinDescription[STEP_PIN].ulPort;
        uint32_t pin  = g_APinDescription[STEP_PIN].ulPin;
        PORT->Group[port].OUTTGL.reg = (1u << pin);

        // Keep stepState in sync
        stepState = !stepState;
    }
}