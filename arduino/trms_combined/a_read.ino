#include <string.h>
#include <inttypes.h>
#include <Adafruit_MCP23X17.h>

Adafruit_MCP23X17 mcp;


//Control Bits
#define BIT0 16  //blue swirly wire
#define BIT1 18  //orange swirly wire
#define BIT2 5   //brown swirly wire

//Encoder Bits 1-8, blue wires
#define E0 7
#define E1 8
#define E2 6
#define E3 9
#define E4 5
#define E5 10
#define E6 4
#define E7 11

//Encoder Bits 9-16, green wires
#define E8 0
#define E9 15
#define E10 1
#define E11 14
#define E12 2
#define E13 13
#define E14 3
#define E15 12

// #define ACCUMULATION_ENABLED

// Grouped Encoder Bits
int yawEncoderBits[8] = { E7, E6, E5, E4, E3, E2, E1, E0 };
int pitchEncoderBits[8] = { E8, E9, E10, E11, E12, E13, E14, E15 };

static volatile int16_t accumulatedPitch = 0;
static volatile int16_t accumulatedYaw = 0;
static volatile uint32_t encoderSampleCount = 0;
static volatile bool printPitchYaw = true;

bool togglePrintPitchYaw() {
	printPitchYaw = !printPitchYaw;
	return printPitchYaw;
}

void setPrintPitchYaw(bool enabled) {
	printPitchYaw = enabled;
}

uint8_t readEncoderBits(int encoderBitsToRead[]) {
	uint8_t combinedValue = 0;

	int sensorValue = 0;
	for (int i = 0; i < 8; i++) {
		sensorValue = mcp.digitalRead(encoderBitsToRead[i]);
		combinedValue <<= 1;
		combinedValue |= sensorValue;
	}

	return combinedValue;
}


int16_t from_parts(uint8_t lower, uint8_t higher) {
	return (int16_t)(((uint16_t)higher << 8) | (uint16_t)lower);
}

void setupRead() {
	Serial.println("Start");

	bool res = mcp.begin_I2C(0x20);
	if (!res) {
		Serial.println("Failed to initialize GPIO Extender");
		while (true) {}
	}

	//Control Bit set to output
	pinMode(BIT0, OUTPUT);
	pinMode(BIT1, OUTPUT);
	pinMode(BIT2, OUTPUT);

	//Encoder bits, set to inputs
	mcp.pinMode(E0, INPUT);
	mcp.pinMode(E1, INPUT);
	mcp.pinMode(E2, INPUT);
	mcp.pinMode(E3, INPUT);
	mcp.pinMode(E4, INPUT);
	mcp.pinMode(E5, INPUT);
	mcp.pinMode(E6, INPUT);
	mcp.pinMode(E7, INPUT);

	//Encoder bits 9-16, set to inpits
	mcp.pinMode(E8, INPUT);
	mcp.pinMode(E9, INPUT);
	mcp.pinMode(E10, INPUT);
	mcp.pinMode(E11, INPUT);
	mcp.pinMode(E12, INPUT);
	mcp.pinMode(E13, INPUT);
	mcp.pinMode(E14, INPUT);
	mcp.pinMode(E15, INPUT);

	xTaskCreate(
	  read_task,
	  "Read Loop Task",
	  4096,
	  NULL,
	  1,
	  NULL);
	  // 1);

	xTaskCreate( //PinnedToCore(
	  print_task,
	  "Print Loop Task",
	  4096,
	  NULL,
	  5,
	  NULL);
	  // 1);
}


int16_t prevd_yaw = 0;
int16_t prevd_pitch = 0;
void print_task(void* params) {
	TickType_t last_time;
	const TickType_t period = pdMS_TO_TICKS(10);

	last_time = xTaskGetTickCount();
	while (true) {
		int16_t debug_yaw = accumulatedYaw;
		int16_t debug_pitch = accumulatedPitch;

		if (printPitchYaw && (debug_yaw != prevd_yaw || debug_pitch != prevd_pitch)) {
			Serial.printf("Yaw: %d | Pitch: %d\n", debug_yaw, debug_pitch);

			prevd_pitch = debug_pitch;
			prevd_yaw = debug_yaw;
		}

		vTaskDelayUntil(&last_time, period);
	}
}


void read_task(void* params) {
	TickType_t last_time;
	const TickType_t period = pdMS_TO_TICKS(3);

	last_time = xTaskGetTickCount();

	int currentStep = 1;
	uint8_t pitchLower = 0;
	uint8_t pitchHigher = 0;
	uint8_t yawLower = 0;
	uint8_t yawHigher = 0;

	while (true) {
		switch (currentStep) {

			// Reset Counters
			case 1:
				// Serial.println("\nSTEP 1: Reset - Expected (110)\n")
				digitalWrite(BIT0, HIGH);
				digitalWrite(BIT1, HIGH);
				#ifdef ACCUMULATION_ENABLED
				digitalWrite(BIT2, LOW);
				#endif
				// Serial.println("\nSTEP 1: Release Reset - Expected (111)\n")
				digitalWrite(BIT2, HIGH);

				break;

			case 2:
				// Serial.println("\nSTEP 2: Unlatch - Expected (111)\n");
				digitalWrite(BIT0, HIGH);
				digitalWrite(BIT1, HIGH);
				digitalWrite(BIT2, HIGH);

				break;

			case 3:
				// Serial.println("\nSTEP 3: Latch for High Byte - Expected (100)\n");
				digitalWrite(BIT0, LOW);
				digitalWrite(BIT1, LOW);
				digitalWrite(BIT2, HIGH);

				break;

			case 4:
				// Serial.println("\nSTEP 4: Read 8 Bit High Byte for Channel 1 (Pitch) - Expected (100) - Bits 1-8\n");
				pitchHigher = readEncoderBits(pitchEncoderBits);
				// Serial.printf("Higher Value: %" PRIu8 "\n", pitchHigher);
				// Serial.println("\nSTEP 5: Read 8 Bit High Byte for Channel 2 (Yaw) - Expected (100) - Bits 9-16\n");
				yawHigher = readEncoderBits(yawEncoderBits);

				break;

			case 5:
				// Serial.println("\nSTEP 6: Latch for Low Byte - Expected (110)\n");
				digitalWrite(BIT0, LOW);
				digitalWrite(BIT1, HIGH);
				digitalWrite(BIT2, HIGH);

				break;

			case 6:
				// Serial.println("\nSTEP 7: Read 8 Bit Low Byte for Channel 1 (Pitch) - Expected (110) - Bits 1-8\n");
				pitchLower = readEncoderBits(pitchEncoderBits);
				// Serial.printf("Lower Value: %" PRIu8 "\n", pitchLower);
				// Serial.println("\nSTEP 8: Read 8 Bit Low Byte for Channel 2 (Yaw) - Expected (110) - Bits 9-16\n");
				yawLower = readEncoderBits(yawEncoderBits);

				break;

			case 7:
				#ifndef ACCUMULATION_ENABLED
				accumulatedPitch = from_parts(pitchLower, pitchHigher);
				accumulatedYaw = from_parts(yawLower, yawHigher);
				#else
				int16_t pitch = from_parts(pitchLower, pitchHigher);
				int16_t yaw = from_parts(yawLower, yawHigher);
				accumulatedPitch += pitch;
				accumulatedYaw += yaw;
				#endif
				encoderSampleCount++;

				// Serial.println("\nSTEP 9: Unlatch - Expected (111)\n");
				digitalWrite(BIT0, HIGH);
				digitalWrite(BIT1, HIGH);
				digitalWrite(BIT2, HIGH);

				break;
		}

		currentStep++;
		if (currentStep > 7) {
			currentStep = 1;
		}

		vTaskDelayUntil(&last_time, period);
	}
}
