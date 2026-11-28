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
  char body[96];
  int n = snprintf(body, sizeof(body), "EEWS1,%s,%u,%lu,%lu,%lu,%lu,%lu",
                         p.kind, static_cast<unsigned>(p.nodeId),
                         static_cast<unsigned long>(p.bootId),
                         static_cast<unsigned long>(p.sequence),
                         static_cast<unsigned long>(p.deviceMs),
                         static_cast<unsigned long>(p.a),
                         static_cast<unsigned long>(p.b));
  if (n < 0 || static_cast<size_t>(n) >= sizeof(body)) return false;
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
  const char* tok[8] = {0};
  for (int i=0; i<8; ++i) {
    tok[i] = strtok_r(i == 0 ? buf : nullptr, ",", &save);
    if (!tok[i]) return false;
  }
  if (strtok_r(nullptr, ",", &save) != nullptr || strcmp(tok[0], "EEWS1") != 0) return false;
  if (strcmp(tok[1], "EV") && strcmp(tok[1], "TEST") && strcmp(tok[1], "HB")) return false;
  uint32_t id, boot, seq, ms, a, b;
  if (!parseU32(tok[2], id) || id > 65535 || id == 0 ||
      !parseU32(tok[3], boot) || !parseU32(tok[4], seq) ||
      !parseU32(tok[5], ms) || !parseU32(tok[6], a) || !parseU32(tok[7], b)) return false;
  strncpy(p.kind, tok[1], 4); p.kind[4] = 0;
  p.nodeId = static_cast<uint16_t>(id);
  p.bootId = boot; p.sequence = seq; p.deviceMs = ms; p.a = a; p.b = b;
  return true;
}

