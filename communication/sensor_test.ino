#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_BMP280.h>
#include <TinyGPSPlus.h>

#define SDA_PIN 8
#define SCL_PIN 9
#define GPS_RX 18      // ESP32 pin wired to L89 TX
#define GPS_TX 17      // ESP32 pin wired to L89 RX
#define GPS_BAUD 115200

Adafruit_MPU6050 mpu;
Adafruit_BMP280 bmp;
TinyGPSPlus gps;

unsigned long t = 0;

void setup() {
  Serial.begin(115200);
  Wire.begin(SDA_PIN, SCL_PIN);
  mpu.begin(0x68);
  bmp.begin(0x76);
  Serial1.begin(GPS_BAUD, SERIAL_8N1, GPS_RX, GPS_TX);
}

void loop() {
  while (Serial1.available()) gps.encode(Serial1.read());

  if (millis() - t > 500) {
    t = millis();

    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);

    Serial.print("ACC ");
    Serial.print(a.acceleration.x); Serial.print(" ");
    Serial.print(a.acceleration.y); Serial.print(" ");
    Serial.print(a.acceleration.z);

    Serial.print(" | GYRO ");
    Serial.print(g.gyro.x); Serial.print(" ");
    Serial.print(g.gyro.y); Serial.print(" ");
    Serial.print(g.gyro.z);

    Serial.print(" | P ");
    Serial.print(bmp.readPressure() / 100.0);
    Serial.print(" hPa  ALT ");
    Serial.print(bmp.readAltitude(1013.25));

    Serial.print(" | SATS ");
    Serial.print(gps.satellites.value());
    Serial.print(" LAT ");
    Serial.print(gps.location.lat(), 6);
    Serial.print(" LON ");
    Serial.print(gps.location.lng(), 6);
    Serial.print(" CHARS ");
    Serial.println(gps.charsProcessed());
  }
}
