#include "Protocol.h"

// --------- Global protocol state ---------
int targetSpeed = 0;          // RPM
bool shaking = false;
bool oscillationMode = false;
int shakeInterval = 1000;     // default: 1s direction interval

// Buffer for accumulating serial input
static String serialBuffer = "";

// Send response back over Serial1
void sendResponse(const String &msg) {
    Serial1.print(msg);
    Serial1.print("\r\n");
}

// Read characters from Serial1 and detect full commands
void readSerialCommand() {
    while (Serial1.available()) {
        char c = Serial1.read();

        if (c == '\n' || c == '\r') {
            if (serialBuffer.length() > 0) {
                processSerialCommand(serialBuffer);
                serialBuffer = "";
            }
        } else {
            serialBuffer += c;
        }
    }
}

void processSerialCommand(String command) {
  command.trim();
  command.toLowerCase();

  // Remove carriage return if present
  command.replace("\r", "");
  command.replace("\n", "");

  // Initialization commands
  if (command == "info" || command == "general information") {
    sendResponse("Device: " + String(DEVICE_MODEL));
    sendResponse("Version: " + String(FIRMWARE_VERSION));
    sendResponse("Status: Ready");
  }
  else if (command == "getversion" || command == "v") {
    sendResponse(FIRMWARE_VERSION);
  }
  else if (command == "getdescription") {
    sendResponse(DEVICE_MODEL);
  }
  else if (command == "resetdevice" || command == "reset") {
    sendResponse("ok");
    delay(100);
    // Perform soft reset
    SetPWMSpeed(0);
    targetSpeed = 0;
    shakeState = 3;
  }

  // Shaking control commands
  else if (command == "shakeon" || command == "son") {
    if (targetSpeed > 0) {
      oscillationMode = false;  // Standard mode: continuous rotation
      SetPWMSpeed(targetSpeed);
      sendResponse("ok");
    } else {
      sendResponse("e"); // error: target speed not set
    }
  }
  else if (command == "shakeoff" || command == "soff") {
    targetSpeed = 0;
    SetPWMSpeed(targetSpeed);
    oscillationMode = false;
    delay(100); // simulate stopping time
    sendResponse("ok");
  }
  else if (command == "shakegohome" || command == "sgh") {
    SetPWMSpeed(0);
    shakeState = 3;
    sendResponse("ok");
  }
  else if (command == "shakeemergencyoff" || command == "seoff" || command == "shakeoffnonzeropos" || command == "soffnzp") {
    SetPWMSpeed(0);
    targetSpeed = 0;
    sendResponse("ok");
  }

  // Speed get/set commands
  else if (command == "getshaketargetspeed" || command == "gsts") {
    sendResponse(String(targetSpeed) + ".000000");
  }
  else if (command.startsWith("setshaketargetspeed") || command.startsWith("ssts")) {
    if (shaking)
    {
      sendResponse("e");
    }
    else
    {
      String speedStr = command;
      speedStr.replace("setshaketargetspeed", "");
      speedStr.replace("ssts", "");
      int speed = speedStr.toInt();

      if (speed >= MIN_RPM && speed <= MAX_RPM) {
        targetSpeed = speed;
        sendResponse("ok");
      } else {
        sendResponse("e");
      }
    }
  }
  else if (command == "getshakeactualspeed" || command == "gsas") {
    sendResponse(String(actualSpeed) + ".000000");
  }
  else if (command == "getshakeminrpm" || command == "gsmin") {
    sendResponse(String(MIN_RPM) + ".000000");
  }
  else if (command == "getshakemaxrpm" || command == "gsmax") {
    sendResponse(String(MAX_RPM) + ".000000");
  }

  // State commands
  else if (command == "getshakestate" || command == "gsst") {
    sendResponse(String(shakeState));
  }
  else if (command == "getshakestateasstring" || command == "gsstas") {
    if (shaking) {
      sendResponse("RUN");
    } else {
      sendResponse("STOP");
    }
  }

  // Acceleration commands
  else if (command == "getshakeacceleration" || command == "gsa") {
    sendResponse(String(acceleration));
  }
  else if (command.startsWith("setshakeacceleration") || command.startsWith("ssa")) {
    String accStr = command;
    accStr.replace("setshakeacceleration", "");
    accStr.replace("ssa", "");
    int acc = accStr.toInt();

    if (acc >= MIN_ACC && acc <= MAX_ACC) {
      acceleration = acc;
      sendResponse("ok");
    } else {
      sendResponse("e");
    }
  }
  else if (command == "getshakeaccelerationmin" || command == "gsamin") {
    sendResponse(String(MIN_ACC));
  }
  else if (command == "getshakeaccelerationmax" || command == "gsamax") {
    sendResponse(String(MAX_ACC));
  }

  // ECO mode (simplified - just stops motor)
  else if (command == "setecomode" || command == "sem") {
    SetPWMSpeed(0);
    shakeState = 90;
    sendResponse("ok");
  }
  else if (command == "leaveecomode" || command == "lem") {
    shakeState = 3;
    sendResponse("ok");
  }

  // Custom shake interval commands (extension to protocol)
  else if (command == "getshakeinterval") {
    sendResponse(String(shakeInterval));
  }
  else if (command.startsWith("setshakeinterval")) {
    String intervalStr = command;
    intervalStr.replace("setshakeinterval", "");
    int interval = intervalStr.toInt();

    if (interval >= MIN_SHAKE_INTERVAL && interval <= MAX_SHAKE_INTERVAL) {
      shakeInterval = interval;
      sendResponse("ok");
    } else {
      sendResponse("e");
    }
  }
  else if (command == "getshakemode") {
    if (oscillationMode) {
      sendResponse("OSCILLATION");
    } else {
      sendResponse("CONTINUOUS");
    }
  }

  // Oscillation mode control commands
  else if (command == "oscillationon" || command == "oscon") {
    if (targetSpeed > 0) {
      oscillationMode = true;
      shakeInterval = calculateShakeIntervalFromRPM(targetSpeed);
      SetPWMSpeed(targetSpeed);
      sendResponse("ok");
    } else {
      sendResponse("e"); // error: target speed not set
    }
  }
  else if (command == "oscillationoff" || command == "oscoff") {
    oscillationMode = false;
    targetSpeed = 0;
    SetPWMSpeed(targetSpeed);
    digitalWrite(DIR_Pin, false); // Reset to default direction
    sendResponse("ok");
  }
  else if (command.startsWith("oscillationonwithinterval") || command.startsWith("osconwi")) {
    String intervalStr = command;
    intervalStr.replace("oscillationonwithinterval", "");
    intervalStr.replace("osconwi", "");
    int interval = intervalStr.toInt();

    if (targetSpeed > 0 && interval >= MIN_SHAKE_INTERVAL && interval <= MAX_SHAKE_INTERVAL) {
      oscillationMode = true;
      shakeInterval = interval;
      SetPWMSpeed(targetSpeed);
      sendResponse("ok");
    } else {
      sendResponse("e");
    }
  }
  else if (command == "getoscillationstate") {
    sendResponse(oscillationMode ? "1" : "0");
  }

  // Unknown command
  else {
    sendResponse("u"); // unknown command
  }
}