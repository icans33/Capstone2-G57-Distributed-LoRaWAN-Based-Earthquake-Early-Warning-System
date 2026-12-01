#include <Arduino.h>
#include "AppConfig.h"
#include "RadioLink.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>


bool RadioLink::begin() {
  pinMode(Cfg::kLoraM0, OUTPUT); pinMode(Cfg::kLoraM1, OUTPUT);
  pinMode(Cfg::kLoraAux, INPUT);
  // Read the receiver's REG3 in configuration mode before enabling its parser.
  // This transaction is read-only and occurs before acquisition starts.
  Serial2.begin(Cfg::kLoraUartBaud, SERIAL_8N1, Cfg::kLoraRx, Cfg::kLoraTx);
  digitalWrite(Cfg::kLoraM0, HIGH);
  digitalWrite(Cfg::kLoraM1, HIGH);
  delay(50);
  const uint32_t readyAt = millis();
  while (!digitalRead(Cfg::kLoraAux) && millis()-readyAt < 300) delay(1);
  packetRssi_ = Cfg::kPacketRssi;
  if (digitalRead(Cfg::kLoraAux)) {
    while (Serial2.available()) Serial2.read();
    const uint8_t readReg3[] = {0xC1, 0x05, 0x01};
    Serial2.write(readReg3, sizeof(readReg3));
    uint8_t response[4]; size_t used = 0;
    const uint32_t started = millis();
    while (used < sizeof(response) && millis()-started < 300) {
      const int b = Serial2.read();
      if (b >= 0) response[used++] = b;
      else delay(1);
    }
    if (used == 4 && !memcmp(response,readReg3,3)) {
      packetRssi_ = (response[3] & 0x80) != 0;
      Serial.printf("LOG,radio,reg3=%02X,packet_rssi=%u,configured_fallback=%u\n",
                    response[3],packetRssi_,Cfg::kPacketRssi);
    } else Serial.println("LOG,radio,reg3_unverified_using_configured_fallback");
  } else Serial.println("LOG,radio,reg3_aux_timeout_using_configured_fallback");
  digitalWrite(Cfg::kLoraM0, LOW);
  digitalWrite(Cfg::kLoraM1, LOW); // E220 normal transparent transmission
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
  if ((!strcmp(packet.kind, "PING") || !strcmp(packet.kind, "ACK")) &&
      Serial2.availableForWrite() < static_cast<int>(len)) return false;
  return Serial2.write(reinterpret_cast<const uint8_t*>(payload), len) == len;
  // This confirms UART buffering only, NOT RF delivery or remote receipt.
}
bool RadioLink::poll(RadioPacket& received) {
  while (true) {
    if (waitingForRssi_) {
      int raw = -1;
      // A coalesced RF payload can contain another application frame before
      // the module's suffix. Keep its header intact, including across polls.
      static const char header[] = "EEWS1,";
      while (headerPrefix_ < sizeof(header)-1 && Serial2.peek() == header[headerPrefix_]) {
        Serial2.read();
        ++headerPrefix_;
      }
      if (headerPrefix_ == sizeof(header)-1) {
        memcpy(buffer_, header, headerPrefix_);
        used_ = headerPrefix_;
      } else {
        if (!Serial2.available() && millis()-rssiWaitMs_ < 25) return false;
        if (headerPrefix_) {
          raw = header[0];
          used_ = headerPrefix_-1;
          memcpy(buffer_, header+1, used_);
        } else raw = Serial2.read();
      }
      headerPrefix_ = 0;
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
      if (packetRssi_) {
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
