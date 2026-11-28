#pragma once
#include <stdint.h>
#include "RadioLink.h"

struct SourceState {
  uint16_t node = 0;
  uint32_t bootId = 0;
  uint32_t lastSeq = 0;
  uint32_t lastSeenMs = 0;
  uint32_t lastEventMs = 0;
  bool eventInWindow = false;
  bool seen = false;
};
class AlertLogic {
 public:
  enum class Outcome { Ignored, Duplicate, Heartbeat, Candidate, Alarm };
  explicit AlertLogic(uint8_t required) : required_(required) {}
  Outcome ingest(const RadioPacket& p, uint32_t localNow, bool allowTests);
  void tick(uint32_t localNow);
  bool active(uint32_t now) const;
  bool pending() const { return pending_; }
  uint8_t pendingCount() const;
  uint8_t onlineCount(uint32_t now, uint32_t timeoutMs) const;
  void reset();
 private:
  static constexpr int kMaxSources = 8;
  SourceState src_[kMaxSources];
  uint8_t required_;
  bool pending_ = false;
  bool alarm_ = false;
  uint32_t pendingSince_ = 0, alarmSince_ = 0;
  SourceState* get(uint16_t id);
};
