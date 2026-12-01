#include "RadioLink.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <errno.h>
#include <stdint.h>

uint16_t crc16ccitt(const char* s) {
  uint16_t crc = 0xFFFF;
  for (; *s; ++s) {
    crc ^= static_cast<uint16_t>(static_cast<uint8_t>(*s)) << 8;
    for (int i=0; i<8; ++i) crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
  }
  return crc;
}
bool encodePacket(const RadioPacket& p, char* out, size_t len) {
  char body[112];
  int n;
  if (strcmp(p.kind, "TM") == 0) {
    n = snprintf(body, sizeof(body), "EEWS1,TM,%u,%lu,%lu,%lu,%lu,%lu,%ld,%ld,%ld,%lu,%u",
                 static_cast<unsigned>(p.nodeId),
                 static_cast<unsigned long>(p.bootId),
                 static_cast<unsigned long>(p.sequence),
                 static_cast<unsigned long>(p.deviceMs),
                 static_cast<unsigned long>(p.a),
                 static_cast<unsigned long>(p.b),
                 static_cast<long>(p.xMg),
                 static_cast<long>(p.yMg),
                 static_cast<long>(p.zMg),
                 static_cast<unsigned long>(p.batteryMv),
                 static_cast<unsigned>(p.sensorOk));
  } else {
    n = snprintf(body, sizeof(body), "EEWS1,%s,%u,%lu,%lu,%lu,%lu,%lu",
                 p.kind, static_cast<unsigned>(p.nodeId),
                 static_cast<unsigned long>(p.bootId),
                 static_cast<unsigned long>(p.sequence),
                 static_cast<unsigned long>(p.deviceMs),
                 static_cast<unsigned long>(p.a),
                 static_cast<unsigned long>(p.b));
  }
  if (n < 0 || static_cast<size_t>(n) >= sizeof(body)) return false;
  if (!strcmp(p.kind, "ACK")) {
    const int extra = snprintf(body+n, sizeof(body)-n, ",%lu,%lu,%lu",
      (unsigned long)p.unique, (unsigned long)p.duplicates, (unsigned long)p.reordered);
    if (extra < 0 || (size_t)extra >= sizeof(body)-n) return false;
    n += extra;
  }
  if (strcmp(p.kind, "TM") == 0 && p.hasTelemetrySeq) {
    const int extra = snprintf(body + n, sizeof(body) - n, ",%lu",
                               static_cast<unsigned long>(p.telemetrySeq));
    if (extra < 0 || static_cast<size_t>(extra) >= sizeof(body) - n) return false;
  }
  n = snprintf(out, len, "%s,%04X\n", body, crc16ccitt(body));
  return n > 0 && static_cast<size_t>(n) < len;
}
static bool parseU32(const char* s, uint32_t& value) {
  if (!s || !*s || *s == '-' || *s == '+') return false;
  char* end = nullptr;
  errno = 0;
  unsigned long v = strtoul(s, &end, 10);
  if (*end != '\0' || errno == ERANGE || v > UINT32_MAX) return false;
  value = static_cast<uint32_t>(v);
  return true;
}
static bool parseI32(const char* s, int32_t& value) {
  if (!s || !*s || *s == '+') return false;
  char* end = nullptr;
  errno = 0;
  const long parsed = strtol(s, &end, 10);
  if (*end != '\0' || errno == ERANGE || parsed < INT32_MIN || parsed > INT32_MAX) return false;
  value = static_cast<int32_t>(parsed);
  return true;
}
bool decodePacket(const char* input, RadioPacket& p) {
  if (!input || strlen(input) >= 128) return false;
  char buf[128]; strncpy(buf, input, sizeof(buf)-1); buf[sizeof(buf)-1] = 0;
  char* lastComma = strrchr(buf, ',');
  if (!lastComma) return false;
  *lastComma++ = 0;
  if (strlen(lastComma) != 4) return false;
  char* end = nullptr;
  const unsigned long declaredCrc = strtoul(lastComma, &end, 16);
  if (*end != 0 || declaredCrc > 65535UL || declaredCrc != crc16ccitt(buf)) return false;
  char* save = nullptr;
  const char* tok[15] = {0};
  int tokenCount = 0;
  while (tokenCount < 15 && (tok[tokenCount] = strtok_r(tokenCount == 0 ? buf : nullptr, ",", &save))) {
    ++tokenCount;
  }
  if (tokenCount != 8 && tokenCount != 11 && tokenCount != 13 && tokenCount != 14) return false;
  if (strcmp(tok[0], "EEWS1") != 0) return false;
  const bool telemetry = strcmp(tok[1], "TM") == 0;
  const bool ack = !strcmp(tok[1], "ACK");
  const bool ping = !strcmp(tok[1], "PING");
  if (!ack && !ping && !telemetry && strcmp(tok[1], "EV") && strcmp(tok[1], "TEST") && strcmp(tok[1], "HB")) return false;
  if (telemetry ? tokenCount < 13 : tokenCount != (ack ? 11 : 8)) return false;

  uint32_t id, boot, seq, ms, a, b;
  if (!parseU32(tok[2], id) || id > 65535 || id == 0 ||
      !parseU32(tok[3], boot) || !parseU32(tok[4], seq) ||
      !parseU32(tok[5], ms) || !parseU32(tok[6], a) || !parseU32(tok[7], b)) return false;
  p = RadioPacket{};
  strncpy(p.kind, tok[1], 4); p.kind[4] = 0;
  p.nodeId = static_cast<uint16_t>(id);
  p.bootId = boot; p.sequence = seq; p.deviceMs = ms; p.a = a; p.b = b;
  if ((ack || ping) && (!a || !b || b > UINT16_MAX || seq == 0 || seq > 256)) return false;
  if (ack && (!parseU32(tok[8], p.unique) || p.unique > 256 ||
              !parseU32(tok[9], p.duplicates) || !parseU32(tok[10], p.reordered))) return false;
  if (telemetry) {
    uint32_t battery, sensorOk;
    if (!parseI32(tok[8], p.xMg) || !parseI32(tok[9], p.yMg) ||
        !parseI32(tok[10], p.zMg) || !parseU32(tok[11], battery) ||
        !parseU32(tok[12], sensorOk) || sensorOk > 1 ||
        p.xMg < -16000 || p.xMg > 16000 ||
        p.yMg < -16000 || p.yMg > 16000 ||
        p.zMg < -16000 || p.zMg > 16000) return false;
    p.batteryMv = battery;
    p.sensorOk = static_cast<uint8_t>(sensorOk);
    p.hasTelemetrySeq = tokenCount == 14;
    if (p.hasTelemetrySeq && !parseU32(tok[13], p.telemetrySeq)) return false;
  }
  return true;
}

