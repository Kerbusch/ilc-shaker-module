//
// Created by daan on 3-12-2025.
//

#ifndef ILC_SHAKER_PROTOCOL_HPP
#define ILC_SHAKER_PROTOCOL_HPP

#include <Arduino.h>
#include "Config.hpp"
#include "MotorControl.hpp"

class Protocol {
public:
    Protocol(MotorControl* motorCtrl) : motorControl(motorCtrl) {}

    void update();

private:
    String serialBuffer = "";

    // pointer to motor control instance
    MotorControl* motorControl;

    void sendResponse(const String &msg);
    void readSerialCommand();
    void processSerialCommand(String command);
};


#endif //ILC_SHAKER_PROTOCOL_HPP
