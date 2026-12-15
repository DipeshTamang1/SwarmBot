const int VOLT_PIN = 34;

// Calibrated against your 8.19V multimeter reading (default 5.5370)
float dividerRatio = 5.5370;

float readBatteryVoltage() {
  unsigned long sumMv = 0;
  for (int i = 0; i < 64; i++) {
    sumMv += analogReadMilliVolts(VOLT_PIN);
    delayMicroseconds(200);
  }
  float pinVolts = (sumMv / 64.0) / 1000.0;
  return pinVolts * dividerRatio;
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(12);
  delay(1000);
  Serial.println("=== 2S LI-ION VOLTAGE CALIBRATION TOOL ===");
}

void loop() {
  float measuredV = readBatteryVoltage();
  int rawAdc = analogRead(VOLT_PIN);

  Serial.print("Raw ADC: ");
  Serial.print(rawAdc);
  Serial.print(" | Pin 34: ");
  Serial.print(measuredV / dividerRatio, 3);
  Serial.print(" V | Battery Voltage: ");
  Serial.print(measuredV, 3);
  Serial.println(" V");

  delay(1000);
}
