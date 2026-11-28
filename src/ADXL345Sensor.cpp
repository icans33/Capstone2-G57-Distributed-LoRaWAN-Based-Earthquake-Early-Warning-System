#include <Arduino.h>
#include <Wire.h>
#include "AppConfig.h"
#include "ADXL345Sensor.h"

bool ADXL345Sensor::writeReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(Cfg::kAdxlI2cAddress);
  Wire.write(reg); Wire.write(val);
  return Wire.endTransmission() == 0;
}
bool ADXL345Sensor::readRegs(uint8_t reg, uint8_t* dst, uint8_t len) {
  Wire.beginTransmission(Cfg::kAdxlI2cAddress);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(static_cast<int>(Cfg::kAdxlI2cAddress),
                       static_cast<int>(len)) != len) return false;
  for (uint8_t i = 0; i < len; ++i) dst[i] = static_cast<uint8_t>(Wire.read());
  return true;
}
bool ADXL345Sensor::begin() {
  Wire.begin(Cfg::kSda, Cfg::kScl);
  Wire.setClock(Cfg::kI2cHz);
  if (!readRegs(0x00, &id_, 1) || id_ != 0xE5) return false;
  // Standby, normal-power 100 Hz ODR, +/- 16 g with full 13-bit resolution,
  // direct read bypass FIFO. ~3.9 mg/LSB (datasheet, approximate).
  return writeReg(0x2D, 0x00) &&
         writeReg(0x2C, 0x0A) &&
         writeReg(0x31, 0x0B) &&
         writeReg(0x38, 0x00) &&
         writeReg(0x2D, 0x08);
}
bool ADXL345Sensor::read(Eews::Accel& out) {
  uint8_t b[6];
  if (!readRegs(0x32, b, 6)) return false;
  const int16_t x = static_cast<int16_t>((uint16_t(b[1]) << 8) | b[0]);
  const int16_t y = static_cast<int16_t>((uint16_t(b[3]) << 8) | b[2]);
  const int16_t z = static_cast<int16_t>((uint16_t(b[5]) << 8) | b[4]);
  constexpr float kGPerCount = 0.00390625f;
  out = { x*kGPerCount, y*kGPerCount, z*kGPerCount };
  return true;
}
