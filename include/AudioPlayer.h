#pragma once
#include <Arduino.h>
#include <FS.h>
#include <LittleFS.h>

// Demonstration audio only: plays data/alert.wav as 8000Hz unsigned 8-bit mono PCM.
// PWM audio is not used; ESP32 GPIO25 is a DAC output feeding a suitably
// AC-coupled, attenuated amplifier line input (never a speaker directly).
class AudioPlayer {
 public:
  bool begin();
  bool start();
  void tick();
  bool playing() const { return playing_; }
  void stop();
 private:
  File file_;
  bool mounted_ = false, playing_ = false;
  uint32_t nextSampleUs_ = 0;
  uint8_t samples_[256] = {0};
  size_t valid_ = 0, index_ = 0;
  bool refill();
};
