#include <Wire.h>

#define SDA_PIN 8
#define SCL_PIN 9

void setup() {
  Serial.begin(115200);
  Wire.begin(SDA_PIN, SCL_PIN);
  delay(500);

  // сканер шины
  for (uint8_t a = 1; a < 127; a++) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) Serial.printf("Найдено устройство: 0x%02X\n", a);
  }

  // ID для VL53L0X (регистр 0xC0)
  Wire.beginTransmission(0x29);
  Wire.write(0xC0);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)0x29, (uint8_t)1);
  uint8_t id0 = Wire.available() ? Wire.read() : 0;
  Serial.printf("Регистр 0xC0 = 0x%02X (0xEE -> VL53L0X)\n", id0);

  // ID для VL53L1X (регистр 0x010F, 16-битный адрес)
  Wire.beginTransmission(0x29);
  Wire.write(0x01); Wire.write(0x0F);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)0x29, (uint8_t)1);
  uint8_t id1 = Wire.available() ? Wire.read() : 0;
  Serial.printf("Регистр 0x010F = 0x%02X (0xEA -> VL53L1X)\n", id1);
}

void loop() {}