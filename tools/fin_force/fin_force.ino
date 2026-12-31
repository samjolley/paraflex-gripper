// 49E hall sensor to USB serial at 115200, 20 lines a second: ms, mV, change from zero in mV.
// Wiring: 49E + to 3V3 (not 5V), - to GND, output to PIN. Send z to zero.
const int PIN = 34;  // must be an ADC1 pin: 32 to 39 on a classic ESP32, 1 to 10 on an S3
float zero = 0;

float readMv() {
  uint32_t sum = 0;
  for (int i = 0; i < 256; i++) sum += analogReadMilliVolts(PIN);
  return sum / 256.0;
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  zero = readMv();
  Serial.println("ms,mv,change");
}

void loop() {
  float mv = readMv();
  if (Serial.read() == 'z') zero = mv;
  Serial.printf("%lu,%.1f,%.1f\n", millis(), mv, mv - zero);
  delay(50);
}
