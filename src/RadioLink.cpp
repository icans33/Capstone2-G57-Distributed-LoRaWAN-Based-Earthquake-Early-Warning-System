#include <Arduino.h>
#include "AppConfig.h"
#include "RadioLink.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>


bool RadioLink::begin() {
  pinMode(Cfg::kLoraM0, OUTPUT); pinMode(Cfg::kLoraM1, OUTPUT);
  pinMode(Cfg::kLoraAux, INPUT);
  digitalWrite(Cfg::kLoraM0, LOW);
  digitalWrite(Cfg::kLoraM1, LOW); // E220 normal transparent transmission
  Serial2.begin(Cfg::kLoraUartBaud, SERIAL_8N1, Cfg::kLoraRx, Cfg::kLoraTx);
  const uint32_t t0 = millis();
  while (digitalRead(Cfg::kLoraAux) == LOW && millis() - t0 < 3000) delay(2);
  delay(10); // allow E220 to finish transitioning into mode 0
  return digitalRead(Cfg::kLoraAux) == HIGH;
}
bool RadioLink::send(const RadioPacket& packet) {
  if (digitalRead(Cfg::kLoraAux) == LOW) return false; // busy: retry later
  char payload[128];
  if (!encodePacket(packet, payload, sizeof(payload))) return false;
  const size_t len = strlen(payload);
  return Serial2.write(reinterpret_cast<const uint8_t*>(payload), len) == len;
  // This confirms UART buffering only, NOT RF delivery or remote receipt.
}
bool RadioLink::poll(RadioPacket& received) {
  while (true) {
    if (waitingForRssi_) {
      const int raw = Serial2.read();
      if (raw < 0 && millis() - rssiWaitMs_ < 25) return false;
      waitingForRssi_ = false;
      if (pending_.nodeId != 0) {
        received = pending_;
        if (raw >= 0) received.rssiDbm = raw - 256;
        return true;
      }
    }
    if (!Serial2.available()) return false;
    char ch = static_cast<char>(Serial2.read());
    if (ch == '\r') continue;
    if (ch == '\n') {
      buffer_[used_] = 0;
      bool valid = decodePacket(buffer_, received);
      if (!valid) ++invalidFrames_;
      used_ = 0;
      if (Cfg::kPacketRssi) {
        pending_ = valid ? received : RadioPacket{};
        waitingForRssi_ = true;
        rssiWaitMs_ = millis();
      } else if (valid) {
        return true;
      }
    } else if (ch >= 32 && ch <= 126 && used_ < sizeof(buffer_) - 1) {
      buffer_[used_++] = ch;
    } else {
      used_ = 0; ++invalidFrames_;
    }
  }
}
