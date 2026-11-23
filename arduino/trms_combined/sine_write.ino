bool isIncreasing = true;
int rotorVoltageValue = min_value;
int tailVoltageValue = max_value;


void loopWrite() {
  if (isIncreasing) {
    rotorVoltageValue += 1;
    tailVoltageValue -= 1;
  } else {
    rotorVoltageValue -= 1;
    tailVoltageValue += 1;
  }

  if (rotorVoltageValue == max_value) {
    isIncreasing = false;
  } else if (rotorVoltageValue == min_value) {
    isIncreasing = true;
  }

  Serial.printf("Tail Voltage: %" PRIu16 " | Rotor Voltage: %" PRIu16 "\n", tailVoltageValue, rotorVoltageValue);
  rotorDAC.setVoltage(rotorVoltageValue, false);
  tailDAC.setVoltage(tailVoltageValue, false);
}