#include "Arduino.h"
#include "AppConfig.h"
#include "RadioLink.h"
#include <cassert>
#include <cstring>

uint32_t clockMs = 100;
int aux = HIGH;
UART Serial2;

int main() {
  RadioLink radio;
  assert(radio.begin());
  RadioPacket outer;
  strcpy(outer.kind, "EV");
  outer.nodeId = 101;
  outer.bootId = 1;
  outer.sequence = 42;
  char wire[128];
  assert(encodePacket(outer, wire, sizeof(wire)));
  const std::string frame = wire;

  aux = LOW;
  assert(!radio.send(outer));
  aux = HIGH;
  Serial2.capacity = 1;
  assert(!radio.send(outer));
  Serial2.capacity = 127;
  assert(radio.send(outer));
  assert(!radio.send(outer));
  clockMs += 200;
  assert(radio.send(outer));
  assert(Serial2.output == frame + frame);

  RadioPacket received;
  Serial2.input = "noise" + frame.substr(0, frame.size() - 2) + frame;
  if (Cfg::kPacketRssi) Serial2.input += char(0x9c);
  assert(radio.poll(received));
  assert(received.sequence == 42 && received.nodeId == 101);
  assert(received.rssiDbm == (Cfg::kPacketRssi ? -100 : 0));
  assert(radio.invalidFrames() == 1);

  std::string bad = frame;
  bad[bad.size() - 2] = bad[bad.size() - 2] == '0' ? '1' : '0';
  Serial2.input = bad + char(10) + frame + frame;
  if (Cfg::kPacketRssi) Serial2.input += 'E';
  assert(radio.poll(received));
  assert(received.rssiDbm == 0);
  if (Cfg::kPacketRssi) {
    assert(!radio.poll(received));
    clockMs += 25;
  }
  assert(radio.poll(received));
  assert(received.rssiDbm == (Cfg::kPacketRssi ? int('E') - 256 : 0));
  assert(radio.invalidFrames() == 2);

  if (Cfg::kPacketRssi) {
    Serial2.input = frame + "E" + frame + char(0x9c);
    assert(radio.poll(received) && received.rssiDbm == int('E') - 256);
    assert(radio.poll(received) && received.rssiDbm == -100);
    Serial2.input = frame;
    assert(!radio.poll(received));
    clockMs += 25;
    assert(radio.poll(received) && received.rssiDbm == 0);
  }
}
