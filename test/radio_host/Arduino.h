#pragma once
#include <cstdint>
#include <string>
constexpr int HIGH = 1, LOW = 0, INPUT = 0, OUTPUT = 1, SERIAL_8N1 = 0;
extern uint32_t clockMs;
extern int aux;
inline uint32_t millis() { return clockMs; }
inline void delay(int ms) { clockMs += ms; }
inline int digitalRead(int) { return aux; }
inline void digitalWrite(int, int) {}
inline void pinMode(int, int) {}
struct UART {
  std::string input, output;
  int capacity = 127;
  template<class... Args> void begin(Args...) {}
  int available() const { return input.size(); }
  int peek() const { return input.empty() ? -1 : static_cast<uint8_t>(input.front()); }
  int read() { int byte = peek(); if (byte >= 0) input.erase(0, 1); return byte; }
  int availableForWrite() const { return capacity; }
  size_t write(const uint8_t* data, size_t len) {
    output.append(reinterpret_cast<const char*>(data), len);
    return len;
  }
};
extern UART Serial2;
