#pragma once
#include <Arduino.h>

void readSerialCommand();
void processSerialCommand(String command);
void sendResponse(String response);

// Expose globals used in other modules
extern int targetSpeed;
extern bool shaking;
extern bool oscillationMode;
extern int shakeInterval;
