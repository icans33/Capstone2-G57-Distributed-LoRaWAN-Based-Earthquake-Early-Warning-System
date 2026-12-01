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
  const uint32_t now = millis();
  if (digitalRead(Cfg::kLoraAux) == LOW || now - lastTxMs_ < txGuardMs_) return false;
  char payload[128];
  if (!encodePacket(packet, payload, sizeof(payload))) return false;
  const size_t len = strlen(payload);
  if (Serial2.availableForWrite() < static_cast<int>(len)) return false;
  if (Serial2.write(reinterpret_cast<const uint8_t*>(payload), len) != len) return false;
  // Leave an idle gap after the UART drains so consecutive writes stay separate.
  lastTxMs_ = now;
  txGuardMs_ = (len * 10000 + Cfg::kLoraUartBaud - 1) / Cfg::kLoraUartBaud + 10;
  return true; // UART accepted the frame.
}
bool RadioLink::poll(RadioPacket& received) {
  static const char header[] = "EEWS1,";
  constexpr size_t headerLength = sizeof(header) - 1;
  // Bound work even when the module forwards a long burst of corrupt bytes.
  for (size_t byteBudget = 128; byteBudget > 0; --byteBudget) {
    if (waitingForRssi_) {
      int raw = -1;
      // A following EEWS header indicates another frame inside the RF payload.
      while (suffixPrefix_ < headerLength && Serial2.peek() == header[suffixPrefix_]) {
        Serial2.read();
        ++suffixPrefix_;
      }
      if (suffixPrefix_ == headerLength) {
        memcpy(buffer_, header, headerLength);
        used_ = headerLength;
      } else {
        if (!Serial2.available() && millis() - rssiWaitMs_ < 25) return false;
        if (suffixPrefix_ != 0) {
          raw = header[0];
          // E is also a possible RSSI byte. Retain a following E as header start.
          headerUsed_ = suffixPrefix_ == 2 ? 1 : 0;
        } else {
          raw = Serial2.read();
        }
      }
      suffixPrefix_ = 0;
      waitingForRssi_ = false;
      if (pending_.nodeId != 0) {
        received = pending_;
        if (raw >= 0) received.rssiDbm = raw - 256;
        return true;
      }
    }

    const int ch = Serial2.read();
    if (ch < 0) return false;
    if (used_ == 0) {
      if (ch == header[headerUsed_]) {
        if (++headerUsed_ == headerLength) {
          memcpy(buffer_, header, headerLength);
          used_ = headerLength;
          headerUsed_ = 0;
        }
      } else {
        headerUsed_ = ch == header[0] ? 1 : 0;
      }
      continue;
    }
    if (ch == '\r') continue;
    if (ch == '\n') {
      buffer_[used_] = 0;
      const bool valid = decodePacket(buffer_, received);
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
      buffer_[used_++] = static_cast<char>(ch);
      // A new header after a missing newline supersedes the truncated line.
      if (used_ > headerLength && !memcmp(buffer_ + used_ - headerLength, header, headerLength)) {
        ++invalidFrames_;
        memcpy(buffer_, header, headerLength);
        used_ = headerLength;
      }
    } else {
      used_ = 0;
      headerUsed_ = ch == header[0] ? 1 : 0;
      ++invalidFrames_;
    }
  }
  return false;
}
