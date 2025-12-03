#pragma once
#include <Arduino.h>

void Enable_motor();
void Disable_motor();
int frequencyfromspeed(int rpm);
void SetPWMSpeed(int rpm);

void initStepTimer();
void startStepTimer(uint32_t freq);
void stopStepTimer();
void updateStepTimerFrequency(uint32_t freq);

extern volatile bool stepperRunning;
extern volatile uint32_t currentStepFreq;
