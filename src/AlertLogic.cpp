#include "AlertLogic.h"
#include "AppConfig.h"
#include <string.h>

SourceState* AlertLogic::get(uint16_t id) {
  for (auto& s : src_) if (s.seen && s.node == id) return &s;
  for (auto& s : src_) if (!s.seen) { s.node = id; s.seen = true; return &s; }
  return nullptr;
}
void AlertLogic::reset() { for (auto& s : src_) s = SourceState{}; pending_ = alarm_ = false; }
uint8_t AlertLogic::pendingCount() const {
  uint8_t n = 0;
  for (const auto& s : src_) if (s.eventInWindow) ++n;
  return n;
}
uint8_t AlertLogic::onlineCount(uint32_t now, uint32_t timeoutMs) const {
  uint8_t n = 0;
  for (const auto& s : src_) if (s.seen && (uint32_t)(now - s.lastSeenMs) < timeoutMs) ++n;
  return n;
}
void AlertLogic::tick(uint32_t now) {
  if (pending_ && (uint32_t)(now-pendingSince_) >= Cfg::kEventConfirmationMs) {
    pending_ = false;
    for (auto& s : src_) s.eventInWindow = false;
  }
  if (alarm_ && (uint32_t)(now-alarmSince_) >= Cfg::kAlarmHoldMs) alarm_ = false;
}
bool AlertLogic::active(uint32_t now) const {
  return alarm_ && (uint32_t)(now-alarmSince_) < Cfg::kAlarmHoldMs;
}
AlertLogic::Outcome AlertLogic::ingest(const RadioPacket& p, uint32_t now, bool allowTests) {
  tick(now);
  if (p.nodeId < 100 || p.nodeId >= 200) return Outcome::Ignored; // only outer 100..199
  const bool isEvent = strcmp(p.kind, "EV") == 0;
  const bool isTest = strcmp(p.kind, "TEST") == 0;
  const bool isTelemetry = strcmp(p.kind, "TM") == 0;
  if (isTest && !allowTests) return Outcome::Ignored;
  if (!isEvent && !isTest && !isTelemetry && strcmp(p.kind, "HB") != 0) return Outcome::Ignored;
  SourceState* s = get(p.nodeId);
  if (!s) return Outcome::Ignored;
  if (s->seen && s->bootId == p.bootId && s->lastSeq == p.sequence &&
      s->lastSeenMs != 0) return Outcome::Duplicate;
  // Reject old sequence within the current boot (except a wraparound).
  if (s->lastSeenMs && s->bootId == p.bootId &&
      static_cast<int32_t>(p.sequence - s->lastSeq) <= 0) return Outcome::Duplicate;
  s->bootId = p.bootId; s->lastSeq = p.sequence; s->lastSeenMs = now;
  if (!isEvent && !isTest) return Outcome::Heartbeat;
  if (alarm_) return Outcome::Duplicate;
  if (!pending_) {
    pending_ = true; pendingSince_ = now;
    for (auto& source : src_) source.eventInWindow = false;
  }
  s->eventInWindow = true;
  s->lastEventMs = now;
  if (pendingCount() >= required_) {
    alarm_ = true; alarmSince_ = now; pending_ = false;
    for (auto& source : src_) source.eventInWindow = false;
    return Outcome::Alarm;
  }
  return Outcome::Candidate;
}
