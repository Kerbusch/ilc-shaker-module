#include <Arduino.h>
#include <Wire.h>
#include "wiring_private.h"

#include "Config.hpp"
#include "MotorControl.hpp"
#include "Protocol.hpp"

MotorControl motorControl;
Protocol protocol(&motorControl);

// heartbeat led
unsigned long lastBlinkMs = 0;
bool ledState = false;

void setupTCC0ForStep() {
    // Enable TCC0 clock
    GCLK->CLKCTRL.reg =
            GCLK_CLKCTRL_CLKEN |
            GCLK_CLKCTRL_GEN_GCLK0 |
            GCLK_CLKCTRL_ID_TCC0_TCC1;
    while (GCLK->STATUS.bit.SYNCBUSY);

    // Route TCC0 waveform to STEP pin
    pinPeripheral(STEP_PIN, PIO_TIMER_ALT);

    // Disable TCC0
    TCC0->CTRLA.bit.ENABLE = 0;
    while (TCC0->SYNCBUSY.bit.ENABLE);

    // Normal PWM mode
    TCC0->WAVE.reg = TCC_WAVE_WAVEGEN_NPWM;
    while (TCC0->SYNCBUSY.bit.WAVE);

    // Prescaler: DIV1 (48 MHz)
    TCC0->CTRLA.reg =
            TCC_CTRLA_PRESCALER_DIV1 |
            TCC_CTRLA_PRESCSYNC_PRESC;

    // Initial period (~1 kHz)
    TCC0->PER.reg = 48000;
    while (TCC0->SYNCBUSY.bit.PER);

    // 50% duty on CC[2] (pin 6)
    TCC0->CC[2].reg = TCC0->PER.reg / 2;
    while (TCC0->SYNCBUSY.bit.CC2);
}


void startStepGenerator() {
    TCC0->CTRLA.bit.ENABLE = 1;
    while (TCC0->SYNCBUSY.bit.ENABLE);
}

void stopStepGenerator() {
    TCC0->CTRLA.bit.ENABLE = 0;
    while (TCC0->SYNCBUSY.bit.ENABLE);
}

void setStepFrequency(float stepsPerSecond) {
    if (stepsPerSecond <= 0) {
        stopStepGenerator();
        return;
    }

    uint32_t period = 48000000UL / stepsPerSecond;

    // Safety clamp
    if (period < 100) period = 100;
    if (period > 0xFFFFFF) period = 0xFFFFFF;

    TCC0->PER.reg = period;
    while (TCC0->SYNCBUSY.bit.PER);

    TCC0->CC[2].reg = period / 2;
    while (TCC0->SYNCBUSY.bit.CC2);
}

void setup() {
    delay(500);   // important on SAMD

    pinMode(12, OUTPUT);
    digitalWrite(12, LOW);
    delay(100);

    Wire.begin();
    delay(100);

    Serial1.begin(9600);
    delay(100);              // REQUIRED
    Serial1.print("\r\n");   // optional wake-up


    pinMode(DIR_PIN, OUTPUT);
    pinMode(STEP_PIN, OUTPUT);
    pinMode(ENABLE_PIN, OUTPUT);
    digitalWrite(ENABLE_PIN, LOW);

    delay(500);

    setupTCC0ForStep();
    stopStepGenerator();
}


void loop() {
    static uint32_t loopCounter = 0;

    loopCounter++;
    if (loopCounter >= 50000) {   // purely CPU-based
        loopCounter = 0;
        digitalWrite(12, !digitalRead(12));
    }

    motorControl.update();
    protocol.update();
}