// E220-900T30D configuration from ESP32 DevKit (classic ESP32)
// Wiring:
//   E220 TXD -> GPIO16 (RX2)
//   E220 RXD -> GPIO17 (TX2)
//   E220 M0  -> GPIO18
//   E220 M1  -> GPIO19
//   E220 AUX -> GPIO4
//   E220 VCC -> 5V (external supply, ~1A capable)
//   E220 GND -> GND (common with ESP32)

#define LORA_RX 16
#define LORA_TX 17
#define M0  18
#define M1  19
#define AUX 4

// Same parameters as the ESP32-S3 node so both modules can talk
// ADDH 0x00, ADDL 0x01, REG0 0x62, REG1 0x00, CH 0x10 (866.125 MHz), REG3 0x03, CRYPT 00 00
byte config[] = {0xC0, 0x00, 0x08,
                 0x00, 0x01, 0x62, 0x00, 0x10, 0x03, 0x00, 0x00};

void waitAux() {
  while (digitalRead(AUX) == LOW);
  delay(2);
}

void setMode(int m0, int m1) {
  digitalWrite(M0, m0);
  digitalWrite(M1, m1);
  delay(10);
  waitAux();
}

void printResponse(int len) {
  delay(100);
  for (int i = 0; i < len && Serial2.available(); i++) {
    Serial.printf("%02X ", Serial2.read());
  }
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(9600, SERIAL_8N1, LORA_RX, LORA_TX);

  pinMode(M0, OUTPUT);
  pinMode(M1, OUTPUT);
  pinMode(AUX, INPUT);

  // Configuration mode
  setMode(HIGH, HIGH);

  Serial2.write(config, sizeof(config));
  Serial.print("Write response: ");
  printResponse(11);
  waitAux();

  byte readCmd[] = {0xC1, 0x00, 0x06};
  Serial2.write(readCmd, sizeof(readCmd));
  Serial.print("Read back:      ");
  printResponse(9);

  // Normal mode
  setMode(LOW, LOW);
  Serial.println("Normal mode. Type to transmit.");
}

void loop() {
  if (Serial.available())  Serial2.write(Serial.read());
  if (Serial2.available()) Serial.write(Serial2.read());
}
