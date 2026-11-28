#include <Arduino.h>
#include "AppConfig.h"
#include "BatteryMonitor.h"
void BatteryMonitor::begin() {
  pinMode(Cfg::kBatteryAdc, INPUT);
  analogReadResolution(12);
  analogSetPinAttenuation(Cfg::kBatteryAdc, ADC_11db);
}
void BatteryMonitor::tick(uint32_t ms) {
  if (mv_ && (uint32_t)(ms-lastPoll_) < Cfg::kBatteryPollMs) return;
  lastPoll_ = ms;
  // Approximate, calibrated ADC conversion from ESP32 Arduino framework.
  // For accuracy calibrate the complete resistor network with a DMM.
  uint32_t sum = 0;
  for (int i=0; i<8; ++i) sum += analogReadMilliVolts(Cfg::kBatteryAdc);
  mv_ = static_cast<uint32_t>((sum / 8.0f) * Cfg::kBatteryDividerRatio);
}
