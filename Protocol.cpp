//
// Created by daan on 3-12-2025.
//

#include "Protocol.hpp"

void Protocol::update() {
    readSerialCommand();
}

// Send response back over Serial1
void Protocol::sendResponse(const String &msg) {
    Serial1.print(msg);
    Serial1.print("\r\n");
}

// Read characters from Serial1 and detect full commands
void Protocol::readSerialCommand() {
    while (Serial1.available()) {
        char c = Serial1.read();

        // Ignore all control characters except CR/LF
        if (c < 0x20 && c != '\r' && c != '\n') {
            continue;
        }

        if (c == '\r' || c == '\n') {
            if (serialBuffer.length() > 0) {
                processSerialCommand(serialBuffer);
                serialBuffer = "";
            }
        } else {
            serialBuffer += c;
        }
    }
}

void Protocol::processSerialCommand(String command) {
//  command.trim();
//	command.toLowerCase();

    // Remove carriage return if present
    command.replace("\r", "");
    command.replace("\n", "");

    // Initialization commands
    if (command == "getDescription") {
        sendResponse(DEVICE_MODEL);
    }

    else if (command == "getErrorList" || command == "gel") {
        sendResponse("{22150; 32022}");
    }

    else if (command == "getSerial") {
        sendResponse("{'e1','e2'}");
    }

    else if (command == "getVersion") {
        sendResponse(FIRMWARE_VERSION);
    }

    else if (command == "info") {
        sendResponse("Device: " + String(DEVICE_MODEL));
        sendResponse("Version: " + String(FIRMWARE_VERSION));
        sendResponse("Status: Ready");
    }

    else if (command == "resetDevice" || command == "reset") {
        sendResponse("ok");
//        NVIC_SystemReset();// Reset the microcontroller
    }

    else if (command == "version" || command == "v") {
        sendResponse(FIRMWARE_VERSION);
    }

    // Shaking control commands
    else if (command.startsWith("shakeOn") || command.startsWith("son")) {
        // Accept optional numeric parameter: "shakeOn120" or "shakeOn 120"
        String param = command;
        param.replace("shakeOn", "");
        param.replace("son", "");
        param.trim();

        // If a speed parameter was provided, set it (validate range)
        if (param.length() > 0) {
            int newSpeed = param.toInt();
            if (newSpeed >= motorControl->getSpeedMin() && newSpeed <= motorControl->getSpeedMax()) {
                motorControl->setTargetSpeed(newSpeed);
                sendResponse("ok:set");
            } else {
                sendResponse("e:badparam");
                return;
            }
        }

        // Now start shaking if target speed is set
        if (motorControl->getTargetSpeed() > 0) {
            Serial1.print("[Protocol] shakeOn: target=");
            Serial1.println(motorControl->getTargetSpeed());
            motorControl->shakeOn();
            sendResponse("ok");
        } else {
            Serial1.println("[Protocol] shakeOn refused: targetSpeed==0");
            sendResponse("e");
        }
    }

    else if (command == "shakeOff" || command == "soff") {
        motorControl->shakeOff();
        sendResponse("ok");
    }
    else if (command == "shakeGoHome" || command == "sgh") {
        motorControl->goHome();
        sendResponse("ok");
    }
    else if (command == "shakeEmergencyOff" || command == "seoff" || command == "shakeoffnonzeropos" || command == "soffnzp") {
        motorControl->stopImmediate();
        sendResponse("ok");
    }

        // Speed get/set commands
    else if (command == "getShakeTargetSpeed" || command == "gsts") {
        sendResponse(String(motorControl->getTargetSpeed()) + ".000000");
    }

    else if (command.startsWith("setShakeTargetSpeed") || command.startsWith("ssts")) {
        String speedStr = command;
        speedStr.replace("setShakeTargetSpeed", "");
        speedStr.replace("ssts", "");
        int speed = speedStr.toInt();

        if (speed >= motorControl->getSpeedMin() && speed <= motorControl->getSpeedMax()) {
            motorControl->setTargetSpeed(speed);
            sendResponse("ok");
        } else {
            sendResponse("e");
        }
    }

    else if (command == "getShakeActualSpeed" || command == "gsas") {
        sendResponse(String(motorControl->getActualSpeed()) + ".000000");
    }

    else if (command == "getShakeMinRpm" || command == "gsmin") {
        sendResponse(String(motorControl->getSpeedMin()) + ".000000");
    }

    else if (command == "getShakeMaxRpm" || command == "gsmax") {
        sendResponse(String(motorControl->getSpeedMax()) + ".000000");
    }

        // State commands
    else if (command == "getShakeState" || command == "gsst") {
        sendResponse(String(motorControl->getShakeState()));
    }

    else if (command == "getShakeStateAsString" || command == "gsstas") {
        // todo: implement string representation of shake state
        sendResponse("STOP");
    }

        // Acceleration commands
    else if (command == "getShakeAcceleration" || command == "gsa") {
        sendResponse(String(motorControl->getAcceleration()));
    }

    else if (command.startsWith("setShakeAcceleration") || command.startsWith("ssa")) {
        String accStr = command;
        accStr.replace("getShakeAcceleration", "");
        accStr.replace("ssa", "");
        int acc = accStr.toInt();

        if (acc >= motorControl->getAccelerationMin() && acc <= motorControl->getAccelerationMax()) {
            motorControl->setAcceleration(acc);
            sendResponse("ok");
        } else {
            sendResponse("e");
        }
    }

    else if (command == "getShakeAccelerationMin" || command == "gsamin") {
        sendResponse(String(motorControl->getAccelerationMin()));
    }

    else if (command == "getShakeAccelerationMax" || command == "gsamax") {
        sendResponse(String(motorControl->getAccelerationMax()));
    }

        // ECO mode (simplified - just stops motor)
    else if (command == "setEcoMode" || command == "sem") {
        motorControl->stopSmooth();
        motorControl->disableMotorPower();
        sendResponse("ok");
    }

    else if (command == "leaveEcoMode" || command == "lem") {
        motorControl->enableMotorPower();
        sendResponse("ok");
    }

        // Custom shake interval commands (extension to Protocol)
//    else if (command == "getshakeinterval") {
//        sendResponse(String(shakeInterval));
//    }
//    else if (command.startsWith("setshakeinterval")) {
//        String intervalStr = command;
//        intervalStr.replace("setshakeinterval", "");
//        int interval = intervalStr.toInt();
//
//        if (interval >= MIN_SHAKE_INTERVAL && interval <= MAX_SHAKE_INTERVAL) {
//            shakeInterval = interval;
//            sendResponse("ok");
//        } else {
//            sendResponse("e");
//        }
//    }
//    else if (command == "getshakemode") {
//        if (oscillationMode) {
//            sendResponse("OSCILLATION");
//        } else {
//            sendResponse("CONTINUOUS");
//        }
//    }

        // Oscillation mode control commands
//    else if (command == "oscillationon" || command == "oscon") {
//        if (targetSpeed > 0) {
//            oscillationMode = true;
//            shakeInterval = calculateShakeIntervalFromRPM(targetSpeed);
//            SetPWMSpeed(targetSpeed);
//            sendResponse("ok");
//        } else {
//            sendResponse("e"); // error: target speed not set
//        }
//    }
//    else if (command == "oscillationoff" || command == "oscoff") {
//        oscillationMode = false;
//        targetSpeed = 0;
//        SetPWMSpeed(targetSpeed);
//        digitalWrite(DIR_Pin, false); // Reset to default direction
//        sendResponse("ok");
//    }
//    else if (command.startsWith("oscillationonwithinterval") || command.startsWith("osconwi")) {
//        String intervalStr = command;
//        intervalStr.replace("oscillationonwithinterval", "");
//        intervalStr.replace("osconwi", "");
//        int interval = intervalStr.toInt();
//
//        if (targetSpeed > 0 && interval >= MIN_SHAKE_INTERVAL && interval <= MAX_SHAKE_INTERVAL) {
//            oscillationMode = true;
//            shakeInterval = interval;
//            SetPWMSpeed(targetSpeed);
//            sendResponse("ok");
//        } else {
//            sendResponse("e");
//        }
//    }
//    else if (command == "getoscillationstate") {
//        sendResponse(oscillationMode ? "1" : "0");
//    }

        // Unknown command
    else {
        sendResponse("unknown"); // unknown command
    }
}
