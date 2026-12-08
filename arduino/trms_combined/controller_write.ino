#include <BLEGamepadClient.h>

XboxController controller;

void setupController() {
  controller.begin();
}

struct StickState {
  float leftStickX;
  float leftStickY;
  float rightStickX;
  float rightStickY;
};

StickState offset = {0, 0, 0, 0};

struct StickState addStates(StickState a, StickState b) {
  return StickState {
    constrain(a.leftStickX - b.leftStickX, -1, 1), constrain(a.leftStickY - b.leftStickY, -1, 1), 
    constrain(a.rightStickX - b.rightStickX, -1, 1), constrain(a.rightStickY - b.rightStickY, -1, 1)
  };
}

int MOVE_AMNT = 1500;
float DEADZONE = 0.05;

void loopWrite() {
  if (controller.isConnected()) {
    XboxControlsState s;
    controller.read(&s);

    if (s.viewButton) {
      offset = {s.leftStickX, s.leftStickY, s.rightStickX, s.rightStickY};
      Serial.printf("Adjusted with offset of %.2f,%.2f,%.2f,%.2f\n",
        offset.leftStickX, offset.leftStickY, offset.rightStickX, offset.rightStickY);
    } else {
      StickState state = StickState { s.leftStickX, s.leftStickY, s.rightStickX, s.rightStickY };
      StickState offsetState = addStates(state, offset);
      Serial.printf("lstick: %.2f,%.2f, rstick: %.2f,%.2f\n",
        offsetState.leftStickX, offsetState.leftStickY, offsetState.rightStickX, offsetState.rightStickY);

      float rotorMovement = constrain(s.leftStickY + s.rightStickY, -2, 2);
      if (abs(rotorMovement) < DEADZONE) rotorMovement = 0;
      float tailMovement = constrain(s.leftStickX + s.rightStickX,-2, 2);
      if (abs(tailMovement) < DEADZONE) tailMovement = 0;
      uint16_t rotorVoltageValue = still_rotor_value + constrain(rotorMovement * MOVE_AMNT, -still_rotor_value, max_value);
      uint16_t tailVoltageValue = still_tail_value + constrain(tailMovement * MOVE_AMNT, -still_rotor_value, max_value);
      Serial.printf("Rotor Voltage: %" PRIu16 " | Tail Voltage: %" PRIu16 "\n", rotorVoltageValue, tailVoltageValue);
      rotorDAC.setVoltage(constrain(rotorVoltageValue, 0, max_value), false);
      tailDAC.setVoltage(constrain(tailVoltageValue, 0, max_value), false);
    }
  } else {
    Serial.println("Not initialized.");
  }
  Serial.printf("Pitch: %" PRIu16 " | Yaw: %" PRIu16 "\n", accumulatedPitch, accumulatedYaw);
  delay(100);
}