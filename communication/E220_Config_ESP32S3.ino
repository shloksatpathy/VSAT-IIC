// E220-900T30D configuration from ESP32-S3
// Wiring:
//   E220 TXD -> GPIO18 (ESP RX)
//   E220 RXD -> GPIO17 (ESP TX)
//   E220 M0  -> GPIO5
//   E220 M1  -> GPIO6
//   E220 AUX -> GPIO7
//   E220 VCC -> 5V (external supply, ~1A capable)
//   E220 GND -> GND (common with ESP32-S3)

#define LORA_RX 18
#define LORA_TX 17
#define M0  5
#define M1  6
#define AUX 7

// ---- Parameters ----
// ADDH, ADDL : module address 0x0001
// REG0 0x62  : UART 9600 | 8N1 | air rate 2.4 kbps
// REG1 0x00  : sub-packet 200 B | ambient RSSI off | 30 dBm
// REG2 0x10  : channel 16 -> 850.125 + 16 = 866.125 MHz
// REG3 0x03  : RSSI byte off | transparent mode | LBT off | WOR 2000 ms
// CRYPT_H/L  : 0x00 0x00 (no key)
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
  for (int i = 0; i < len && Serial1.available(); i++) {
    Serial.printf("%02X ", Serial1.read());
  }
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  Serial1.begin(9600, SERIAL_8N1, LORA_RX, LORA_TX);

  pinMode(M0, OUTPUT);
  pinMode(M1, OUTPUT);
  pinMode(AUX, INPUT);

  // Configuration mode: M0=1, M1=1 (UART fixed at 9600 8N1)
  setMode(HIGH, HIGH);

  // Write and save parameters (C0 = permanent)
  Serial1.write(config, sizeof(config));
  Serial.print("Write response: ");
  printResponse(11);
  waitAux();

  // Read back registers 0x00..0x05
  byte readCmd[] = {0xC1, 0x00, 0x06};
  Serial1.write(readCmd, sizeof(readCmd));
  Serial.print("Read back:      ");
  printResponse(9);

  // Normal mode: M0=0, M1=0
  setMode(LOW, LOW);
  Serial.println("Normal mode. Type to transmit.");
}

void loop() {
  // Transparent bridge: USB serial <-> LoRa
  if (Serial.available())  Serial1.write(Serial.read());
  if (Serial1.available()) Serial.write(Serial1.read());
}
