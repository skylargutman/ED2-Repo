#include <Wire.h>
#include <Adafruit_MCP4725.h>
#include <inttypes.h>

#define CUSTOM_SDA 32
#define CUSTOM_SCL 33

const uint16_t max_value = 4096-1;
const uint16_t still_rotor_value = 2200;
const uint16_t still_tail_value = 2200;
const uint16_t min_value = 0;

Adafruit_MCP4725 rotorDAC;
Adafruit_MCP4725 tailDAC;

TwoWire customI2C = TwoWire(1);

void setupWrite() {
  bool res = rotorDAC.begin(0x60);
  if (!res) {
    Serial.printf("Failed to init Rotor DAC.");
    while (true) {}
  }
  rotorDAC.setVoltage(still_rotor_value, true);

  customI2C.begin(CUSTOM_SDA, CUSTOM_SCL);
  res = tailDAC.begin(0x60, &customI2C);
  if (!res) {
    Serial.printf("Failed to init Tail DAC.");
    while (true) {}
  }
  tailDAC.setVoltage(still_tail_value, true);

  Serial.println("Done with setup.");
}

int setRotor(int value) {
  value = constrain(value, (int)min_value, (int)max_value);
  rotorDAC.setVoltage(value, false);
  return value;
}

int setTail(int value) {
  value = constrain(value, (int)min_value, (int)max_value);
  tailDAC.setVoltage(value, false);
  return value;
}

/*
void loopWrite() {
  int rotorVoltageValue;
  int tailVoltageValue;

  int tailMag = accumulatedYaw > 0 ? 1 : -1;
  int rotorMag = accumulatedPitch > 0 ? 1 : -1;
  tailVoltageValue = still_value - (((int) accumulatedYaw) * 10) + (tailMag * 100);
  rotorVoltageValue = still_value - (((int) accumulatedPitch) * 50) + (rotorMag * 100);

  if (rotorVoltageValue > max_value) {
    rotorVoltageValue = max_value;
  } else if (rotorVoltageValue < min_value) {
    rotorVoltageValue = min_value;
  }

  if (tailVoltageValue > max_value) {
    tailVoltageValue = max_value;
  } else if (tailVoltageValue < min_value) {
    tailVoltageValue = min_value;
  }

  Serial.printf("Tail Voltage: %" PRIu16 " | Rotor Voltage: %" PRIu16 "\n", tailVoltageValue, rotorVoltageValue);
  rotorDAC.setVoltage(rotorVoltageValue, false);
  tailDAC.setVoltage(tailVoltageValue, false);
}
*/