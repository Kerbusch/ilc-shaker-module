#include "DRV8825.h"

// Include custom header files
#include "MotorControl.h"
#include "Protocol.h"
#include "Oscillation.h"
#include "AS5600Sensor.h"

// Pin definitions
const int STEP_Pin = 6;
const int n_Enable_Pin = 7;
const int n_Sleep_Pin = 8;
const int DIR_Pin = 5;
// const int Button_Pin = 19;

// Motor configuration
#define STEPDIVIDE 1
#define STEPANGLE (1.8)
#define STEPSPERROTATION ((360/STEPANGLE)*STEPDIVIDE)
#define SPEEDUNDERLIMIT 1
#define SPEEDUPPERLIMIT 450

// BioShake protocol constants
#define FIRMWARE_VERSION "1.8.00"
#define DEVICE_MODEL "Q.MTP-BIOSHAKE COMPATIBLE"
#define MIN_RPM 1
#define MAX_RPM 450
#define MIN_ACC 0
#define MAX_ACC 30

// Shaking protocol parameters
#define DEFAULT_SHAKE_INTERVAL 100  // milliseconds between direction changes
#define MIN_SHAKE_INTERVAL 50       // fastest oscillation
#define MAX_SHAKE_INTERVAL 1000     // slowest oscillation

// State variables
volatile int setting = 0;
int basicspeed = 40;
int debouncetime = 500;
volatile int first_trigger = 0;
volatile int speedremember = 0;

// BioShake protocol variables
int targetSpeed = 0;
int actualSpeed = 0;
int acceleration = 5;
bool shaking = false;
bool motorEnabled = false;
int shakeState = 3; // 0=active, 1=stop detect, 2=braking, 3=home position
String serialBuffer = "";

// Shaking protocol variables
bool currentDirection = false;  // false = CW, true = CCW
unsigned long lastDirectionChange = 0;
int shakeInterval = DEFAULT_SHAKE_INTERVAL;  // Time between direction changes in ms
float orbitDiameter = 2.0;  // Simulated orbit diameter in mm (for reference)
bool oscillationMode = false;  // false = continuous rotation, true = bidirectional oscillation

// Timer/stepper control globals
volatile bool stepState = false;          // toggled in ISR
volatile bool stepperRunning = false;     // whether the timer is enabled
volatile uint32_t currentStepFreq = 0;    // current steps per second

// Function prototypes
void Enable_motor();
void Disable_motor();
int frequencyfromspeed(int rpm);
void SetPWMSpeed(int rpm);
// void ButtonInterrupt();
void processSerialCommand(String command);
void sendResponse(String response);

// Timer helpers
void initStepTimer();
void startStepTimer(uint32_t freq);
void stopStepTimer();
void updateStepTimerFrequency(uint32_t freq);

// ----- Implementation -----

void Enable_motor() {
  Serial.println("enabling motor");
  digitalWrite(n_Enable_Pin, false);
  digitalWrite(n_Sleep_Pin, true);  // Wake up motor driver
  motorEnabled = true;
}

void Disable_motor() {
  Serial.println("disabling motor");
  digitalWrite(n_Enable_Pin, true);
  digitalWrite(n_Sleep_Pin, false);  // Put motor driver to sleep
  motorEnabled = false;
}

int frequencyfromspeed(int rpm) {
  int StepsPerSecond = (rpm * STEPSPERROTATION) / 60;
  return StepsPerSecond;
}

// Replace analogWriteFrequency/analogWrite approach with timer-driven digital pulses
void SetPWMSpeed(int rpm) {
  if (rpm < SPEEDUNDERLIMIT) {
    // stop pulses and disable motor
    stopStepTimer();
    Disable_motor();
    actualSpeed = 0;
    shaking = false;
    shakeState = 3; // home position
    digitalWrite(DIR_Pin, false); // Reset to default direction
    return;
  }

  if (rpm > SPEEDUPPERLIMIT) {
    // ignore request above limit
    return;
  }

  speedremember = rpm;
  actualSpeed = rpm;
  int freq = frequencyfromspeed(rpm); // steps per second

  if (freq <= 0) {
    // nothing to do
    stopStepTimer();
    Disable_motor();
    actualSpeed = 0;
    shaking = false;
    return;
  }

  // Start or update timer to generate STEP pulses at 'freq' Hz
  if (!stepperRunning) {
    initStepTimer();
    startStepTimer(freq);
  } else {
    updateStepTimerFrequency(freq);
  }

  Enable_motor();
  shaking = true;
  shakeState = 0; // active
  lastDirectionChange = millis(); // Initialize timing
}

// Timer initialization (TC4 used as 16-bit timer in MFRQ mode)
void initStepTimer() {
  // Only initialize once (if already initialized, skip)
  // We'll still re-configure CC when starting.
  // Enable the generic clock for TC4/TC5
  if (!(GCLK->CLKCTRL.reg & GCLK_CLKCTRL_CLKEN)) {
    // The check above is not reliable for subsequent calls; we still set up the clock safely.
  }

  // Configure generic clock for TC4/TC5
  GCLK->CLKCTRL.reg = GCLK_CLKCTRL_ID(GCM_TC4_TC5) | GCLK_CLKCTRL_GEN_GCLK0 | GCLK_CLKCTRL_CLKEN;
  while (GCLK->STATUS.bit.SYNCBUSY) {}

  // Reset TC4
  TC4->COUNT16.CTRLA.reg = TC_CTRLA_SWRST;
  while (TC4->COUNT16.CTRLA.bit.SWRST || TC4->COUNT16.STATUS.bit.SYNCBUSY) {}

  // Set 16-bit mode and match frequency wave generation
  TC4->COUNT16.CTRLA.reg = TC_CTRLA_MODE_COUNT16 | TC_CTRLA_WAVEGEN_MFRQ;
  while (TC4->COUNT16.STATUS.bit.SYNCBUSY) {}

  // Clear interrupts and flags
  TC4->COUNT16.INTENCLR.reg = TC_INTENCLR_MASK;
  TC4->COUNT16.INTFLAG.reg = TC_INTFLAG_MASK;

  // Enable IRQ in NVIC
  NVIC_DisableIRQ(TC4_IRQn);
  NVIC_ClearPendingIRQ(TC4_IRQn);
  NVIC_EnableIRQ(TC4_IRQn);
}

// Start timer with given step frequency (Hz)
void startStepTimer(uint32_t freq) {
  if (freq == 0) return;

  // Compute CC value: freq = 48MHz / (2 * (CC + 1))
  // => CC = (48MHz / (2*freq)) - 1
  uint32_t cc = (48000000UL / (2UL * freq));
  if (cc > 0) cc -= 1;
  if (cc > 0xFFFF) cc = 0xFFFF; // limit to 16-bit

  // Write CC and enable interrupt on match
  TC4->COUNT16.CC[0].reg = (uint16_t)cc;
  while (TC4->COUNT16.STATUS.bit.SYNCBUSY) {}

  TC4->COUNT16.INTENSET.reg = TC_INTENSET_MC0; // interrupt on match channel 0

  // Reset counter
  TC4->COUNT16.COUNT.reg = 0;
  while (TC4->COUNT16.STATUS.bit.SYNCBUSY) {}

  // Enable timer (use prescaler DIV1)
  TC4->COUNT16.CTRLA.reg |= TC_CTRLA_PRESCALER_DIV1;
  TC4->COUNT16.CTRLA.reg |= TC_CTRLA_ENABLE;
  while (TC4->COUNT16.STATUS.bit.SYNCBUSY) {}

  stepperRunning = true;
  currentStepFreq = freq;
}

// Update frequency on the fly
void updateStepTimerFrequency(uint32_t freq) {
  if (!stepperRunning) {
    startStepTimer(freq);
    return;
  }
  if (freq == 0) {
    stopStepTimer();
    return;
  }
  uint32_t cc = (48000000UL / (2UL * freq));
  if (cc > 0) cc -= 1;
  if (cc > 0xFFFF) cc = 0xFFFF;

  // Update CC register
  TC4->COUNT16.CC[0].reg = (uint16_t)cc;
  while (TC4->COUNT16.STATUS.bit.SYNCBUSY) {}
  currentStepFreq = freq;
}

// Stop the timer and ensure STEP pin is low
void stopStepTimer() {
  // Disable interrupts
  TC4->COUNT16.INTENCLR.reg = TC_INTENCLR_MASK;
  // Disable timer
  TC4->COUNT16.CTRLA.reg &= ~TC_CTRLA_ENABLE;
  while (TC4->COUNT16.STATUS.bit.SYNCBUSY) {}

  // Clear pending flags
  TC4->COUNT16.INTFLAG.reg = TC_INTFLAG_MASK;

  stepperRunning = false;
  currentStepFreq = 0;
  stepState = false;
  digitalWrite(STEP_Pin, LOW);
}

// TC4 IRQ Handler - toggles STEP pin on each match
extern "C" void TC4_Handler(void) {
  // Check match flag
  if (TC4->COUNT16.INTFLAG.bit.MC0) {
    TC4->COUNT16.INTFLAG.bit.MC0 = 1; // clear flag
    // Toggle step pin
    stepState = !stepState;
    digitalWrite(STEP_Pin, stepState ? HIGH : LOW);
  }
}

void updateShakingDirection() {
  // Only oscillate if in oscillation mode and shaking
  if (!oscillationMode || !shaking) {
    return;
  }

  unsigned long currentTime = millis();

  // Check if it's time to change direction
  if (currentTime - lastDirectionChange >= (unsigned long)shakeInterval) {
    // Toggle direction
    currentDirection = !currentDirection;
    digitalWrite(DIR_Pin, currentDirection);
    lastDirectionChange = currentTime;

    // Optional debug
    // Serial.print("[Oscillate: ");
    // Serial.print(currentDirection ? "CCW" : "CW");
    // Serial.print(" @ ");
    // Serial.print(actualSpeed);
    // Serial.println(" RPM]");
  }
}

// void ButtonInterrupt() {
//   if (millis() <= (first_trigger + debouncetime)) {
//     return;
//   }
//   first_trigger = millis();

//     targetSpeed = 0;
//     SetPWMSpeed(targetSpeed);
//     oscillationMode = false;
//     delay(100); // simulate stopping time
//     sendResponse("ok");
// }

void setup() {
  // Start RS232 serial via HW-044
  Serial1.begin(9600);

  pinMode(STEP_Pin, OUTPUT);
  digitalWrite(STEP_Pin, LOW);
  pinMode(DIR_Pin, OUTPUT);
  digitalWrite(DIR_Pin, false);
  pinMode(n_Enable_Pin, OUTPUT);
  digitalWrite(n_Enable_Pin, true);  // Start disabled
  pinMode(n_Sleep_Pin, OUTPUT);
  digitalWrite(n_Sleep_Pin, false);  // Start in sleep mode
  // pinMode(Button_Pin, INPUT_PULLUP);

  // Timer not started here; will be configured on first SetPWMSpeed() call.
}

void loop() {
  // Process BioShake protocol commands
  readSerialCommand();

  // Update shaking direction if currently shaking
  updateShakingDirection();

  // Handle physical button
  // if (!digitalRead(Button_Pin)) {
  //   ButtonInterrupt();
  // }
}

// --- Helper: map rpm to shake interval (kept from your earlier code) ---
int calculateShakeIntervalFromRPM(int rpm) {
  int interval;
  if (rpm < 50) {
    interval = map(rpm, MIN_RPM, 60, MAX_SHAKE_INTERVAL, 500);
  } else {
    interval = map(rpm, 60, MAX_RPM, 500, MIN_SHAKE_INTERVAL);
  }
  return constrain(interval, MIN_SHAKE_INTERVAL, MAX_SHAKE_INTERVAL);
}
