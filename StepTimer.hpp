#ifndef STEP_TIMER_HPP
#define STEP_TIMER_HPP

#include <stdint.h>

// Low-level step timer API (TC4)
void initStepTimer();
void startStepTimer(uint32_t freq);
void stopStepTimer();
void updateStepTimerFrequency(uint32_t freq);

#endif // STEP_TIMER_HPP