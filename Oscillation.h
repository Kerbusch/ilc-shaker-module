#pragma once
#include <Arduino.h>

void updateShakingDirection();
int calculateShakeIntervalFromRPM(int rpm);

extern bool currentDirection;
