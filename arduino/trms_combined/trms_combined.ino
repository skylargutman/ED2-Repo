void setup() {
	Serial.begin(115200);
	Serial.println("-- TRMS --");
	Serial.println("Starting setup...");
	setupRead();
	setupWrite();
	Serial.println("Done with setup!");
}

void loop() {
	loopWrite();
}
