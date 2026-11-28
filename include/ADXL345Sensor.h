#pragma once
#include <stdint.h>
#include "SignalProcessing.h"
class ADXL345Sensor {
 public:
  bool begin();
  bool read(Eews::Accel& out);
  uint8_t deviceId() const { return id_; }
 private:
  uint8_t id_ = 0;
  bool writeReg(uint8_t reg, uint8_t val);
  bool readRegs(uint8_t reg, uint8_t* data, uint8_t len);
};
