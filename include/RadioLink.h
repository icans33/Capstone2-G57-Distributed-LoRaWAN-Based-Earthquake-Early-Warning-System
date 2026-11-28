#pragma once
#include <stdint.h>
#include <stddef.h>

struct RadioPacket {
  char kind[5] = {0}; // EV, HB, TEST
  uint16_t nodeId = 0;
  uint32_t bootId = 0;
  uint32_t sequence = 0;
  uint32_t deviceMs = 0;
  uint32_t a = 0;    // EV/TEST: horizontal peak mg; HB: battery mV
  uint32_t b = 0;    // EV/TEST: STA/LTA * 100; HB: sensor health bits
};

uint16_t crc16ccitt(const char* text);
bool encodePacket(const RadioPacket& packet, char* out, size_t len);
bool decodePacket(const char* line, RadioPacket& packet);

class RadioLink {
 public:
  bool begin();
  bool send(const RadioPacket& packet);
  bool poll(RadioPacket& received); // Non-blocking; validates CRC and frame
  uint32_t invalidFrames() const { return invalidFrames_; }
 private:
  char buffer_[128] = {0};
  uint8_t used_ = 0;
  uint32_t invalidFrames_ = 0;
};
