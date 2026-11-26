#include <Wire.h>

uint8_t readReg8(uint8_t reg) {
  Wire.beginTransmission(0x29);
  Wire.write(reg);
  Wire.endTransmission();
  Wire.requestFrom(0x29, 1);
  return Wire.read();
}

uint16_t readReg16_L1X(uint16_t reg) {
  Wire.beginTransmission(0x29);
  Wire.write(reg >> 8); Wire.write(reg & 0xFF);
  Wire.endTransmission();
  Wire.requestFrom(0x29, 2);
  uint16_t v = Wire.read() << 8;
  return v | Wire.read();
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Wire.begin(8, 9);
  Serial.printf("L0X ID (reg 0xC0): 0x%02X (ожидается 0xEE)\n", readReg8(0xC0));
  Serial.printf("L1X ID (reg 0x010F): 0x%04X (ожидается 0xEACC)\n", readReg16_L1X(0x010F));
}
void loop() {}