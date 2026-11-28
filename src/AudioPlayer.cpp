#include "AudioPlayer.h"
#include "AppConfig.h"
#include <string.h>

bool AudioPlayer::begin() {
  if (!Cfg::kAudioEnabled || !Cfg::kInner) return false;
  mounted_ = LittleFS.begin(false);
  if (mounted_) {
    dacWrite(Cfg::kAudioDac, 128);
  }
  return mounted_;
}
bool AudioPlayer::refill() {
  if (!file_ || !file_.available()) return false;
  valid_ = file_.read(samples_, sizeof(samples_)); index_ = 0;
  return valid_ != 0;
}
bool AudioPlayer::start() {
  if (!mounted_) return false;
  stop();
  file_ = LittleFS.open("/alert.wav", "r");
  if (!file_ || file_.size() < 45) { stop(); return false; }
  uint8_t h[44];
  if (file_.read(h, sizeof(h)) != sizeof(h) ||
      memcmp(h, "RIFF", 4) || memcmp(h+8, "WAVE", 4) ||
      memcmp(h+12, "fmt ", 4) || memcmp(h+36, "data", 4) ||
      h[20] != 1 || h[21] != 0 || h[22] != 1 || h[23] != 0 ||
      h[24] != 0x40 || h[25] != 0x1f || h[26] != 0 || h[27] != 0 ||
      h[34] != 8 || h[35] != 0) {
    stop(); return false;
  }
  if (!refill()) { stop(); return false; }
  nextSampleUs_ = micros();
  playing_ = true;
  return true;
}
void AudioPlayer::tick() {
  if (!playing_) return;
  uint32_t now = micros();
  int budget = 12;
  while (playing_ && budget-- > 0 && (int32_t)(now - nextSampleUs_) >= 0) {
    if (index_ >= valid_ && !refill()) { stop(); break; }
    dacWrite(Cfg::kAudioDac, samples_[index_++]);
    nextSampleUs_ += 125; // 8 kHz
  }
  // If the main loop ran too slowly, skip sample deadlines rather than hang.
  if (playing_ && (int32_t)(now - nextSampleUs_) > 3000) nextSampleUs_ = now;
}
void AudioPlayer::stop() {
  playing_ = false;
  if (file_) file_.close();
  valid_ = index_ = 0;
  if (mounted_) dacWrite(Cfg::kAudioDac, 128);
}
