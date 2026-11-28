#pragma once
#include <stdint.h>
class BatteryMonitor {
 public:
  void begin();
  void tick(uint32_t ms);
  uint32_t millivolts() const { return mv_; }
 private:
  uint32_t lastPoll_ = 0;
  uint32_t mv_ = 0;
};
