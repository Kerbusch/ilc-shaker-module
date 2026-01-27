#include <Arduino.h>
#include <Wire.h>

#include "Config.hpp"
#include "MotorControl.hpp"
#include "Protocol.hpp"

// Define timer/stepper globals (one definition only)
volatile bool stepState = false;          // toggled by ISR
volatile bool stepperRunning = false;     // whether timer is running
volatile uint32_t currentStepFreq = 0;    // steps per second

MotorControl motorControl;
Protocol protocol(&motorControl);

// Heartbeat LED
unsigned long lastBlinkMs = 0;
const uint32_t BLINK_INTERVAL_MS = 500;
bool ledState = false;

void setup() {
    // Small startup delays are important on SAMD
    delay(500);

    // Heartbeat LED pin (board example used 12)
    pinMode(12, OUTPUT);
    digitalWrite(12, LOW);
    delay(100);

    // I2C
    Wire.begin();
    delay(100);

    // Serial for protocol (Serial1 on Feather M0)
    Serial1.begin(9600);
    delay(100);              // REQUIRED for stable Serial on SAMD
    Serial1.print("\r\n");   // optional wake-up

    // Motor pins (from Config.hpp)
    pinMode(DIR_PIN, OUTPUT);
    pinMode(STEP_PIN, OUTPUT);
    pinMode(ENABLE_PIN, OUTPUT);

    // Typical A4988: ENABLE is active-low; set to LOW to enable driver.
    digitalWrite(ENABLE_PIN, LOW);

    // Ensure STEP starts low
    digitalWrite(STEP_PIN, LOW);

    delay(500);

//    digitalWrite(ENABLE_PIN, LOW); // enable driver (adjust for active-low)
//    digitalWrite(STEP_PIN, LOW);
//    startStepTimer(200); // 200 steps/sec test
//
//    // --- TEMP DIAGNOSTIC CODE (remove when done) ---
//
//    Serial1.println("DIAG: STEP_PIN check");
//
//    // 1) Verify STEP pin by direct manual toggle (visible)
//    pinMode(STEP_PIN, OUTPUT);
//    digitalWrite(STEP_PIN, LOW);
//    delay(200);
//    Serial1.println("DIAG: manual toggle HIGH");
//    digitalWrite(STEP_PIN, HIGH);   // Should be visible as HIGH on a multimeter / LED (with resistor)
//    delay(200);
//    Serial1.println("DIAG: manual toggle LOW");
//    digitalWrite(STEP_PIN, LOW);
//    delay(200);
//
//    // 2) Print g_APinDescription details for the STEP pin to confirm mapping
//    if (STEP_PIN < PINS_COUNT) {
//        Serial1.print("DIAG: g_APinDescription pin = ");
//        Serial1.print(g_APinDescription[STEP_PIN].ulPin);
//        Serial1.print(" port = ");
//        Serial1.println(g_APinDescription[STEP_PIN].ulPort);
//    } else {
//        Serial1.println("DIAG: STEP_PIN >= PINS_COUNT (invalid pin)");
//    }
//
//    // 3) Try starting the stepper timer at a very low frequency (5 Hz) so you can see it blink
//    // This tests the timer + ISR toggle path (OUTTGL toggles pin in ISR)
//    Serial1.println("DIAG: startStepTimer(5)");
//    startStepTimer(5);   // 5 steps/sec -> visible blinks
//
//    // Wait a few seconds to observe pulses (or measure with meter/oscilloscope)
//    delay(5000);
//
//    // Stop timer and report
//    stopStepTimer();
//    Serial1.println("DIAG: stopStepTimer()");
//    // --- END TEMP DIAGNOSTIC CODE ---
}

void loop() {
    // Heartbeat (non-blocking)
    unsigned long now = millis();
    if (now - lastBlinkMs >= BLINK_INTERVAL_MS) {
        lastBlinkMs = now;
        ledState = !ledState;
        digitalWrite(12, ledState ? HIGH : LOW);
    }

    // Update high-level modules
    motorControl.update();
    protocol.update();

    // Help the scheduler / yield on SAMD
    yield();
}