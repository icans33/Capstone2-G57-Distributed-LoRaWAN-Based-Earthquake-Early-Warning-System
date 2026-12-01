#pragma once
#include <cstdint>
#include <string>
#include <cstdio>
#include <cstring>
constexpr int HIGH=1,LOW=0,OUTPUT=1,INPUT=0,SERIAL_8N1=0;
extern uint32_t clockMs;
inline uint32_t millis(){return clockMs;}
inline uint32_t micros(){return clockMs*1000;}
inline void delay(int n){clockMs+=n;}
inline int digitalRead(int){return HIGH;}
inline void digitalWrite(int,int){}
inline void pinMode(int,int){}
struct HardwareSerial {
  explicit HardwareSerial(int=0){}
  std::string input,output;
  template<class... A> void begin(A...){}
  void setTxBufferSize(int){}
  int availableForWrite(){return 2048;}
  int available(){return input.size();}
  int peek(){return input.empty()?-1:(unsigned char)input[0];}
  int read(){if(input.empty())return -1;unsigned char b=input[0];input.erase(0,1);return b;}
  size_t write(const uint8_t* bytes,size_t n){if(n==3 && bytes[0]==0xc1) input=std::string("\xc1\x05\x01\x80",4);
    output.append((const char*)bytes,n);return n;}
  template<class... A> void printf(A...){}
  void println(const char*){}
};
extern HardwareSerial Serial,Serial2;
