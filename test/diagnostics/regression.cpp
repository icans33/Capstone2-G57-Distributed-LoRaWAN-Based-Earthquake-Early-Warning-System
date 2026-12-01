// Deterministic host fixtures. Never publish to a live gateway.
#include "../../src/main.cpp"
#include <cassert>
uint32_t clockMs=100;
HardwareSerial Serial,Serial2;
bool AudioPlayer::begin(){return true;} bool AudioPlayer::start(){return true;}
void AudioPlayer::stop(){} void AudioPlayer::tick(){}
bool ADXL345Sensor::begin(){return true;} bool ADXL345Sensor::read(Eews::Accel&){return false;}
void BatteryMonitor::begin(){} void BatteryMonitor::tick(uint32_t){}
int main(){
  assert(radio.begin());
  RadioPacket p;
  p.nodeId=101; p.bootId=42; p.sequence=1; p.a=99; p.b=201; strcpy(p.kind,"PING");
  char wire[128];assert(encodePacket(p,wire,sizeof wire));
  Serial2.input=wire;
  RadioPacket decoded;assert(!radio.poll(decoded)); // newline received, RSSI pending
  Serial2.input.push_back(char(0x9c));assert(radio.poll(decoded));
  assert(decoded.rssiDbm==-100 && decoded.nodeId==101);
  std::string corrupt=wire;corrupt[0]='X'; Serial2.input=corrupt+char(10)+wire+char(13);
  assert(radio.poll(decoded) && decoded.rssiDbm==-243 && radio.invalidFrames()==1);
  Serial2.input=wire;assert(!radio.poll(decoded));clockMs+=25;
  assert(radio.poll(decoded) && decoded.rssiDbm==0);
  Serial2.input=std::string(wire)+wire+char(0x45);
  assert(radio.poll(decoded) && decoded.rssiDbm==0);
  assert(!radio.poll(decoded));clockMs+=25;
  assert(radio.poll(decoded) && decoded.rssiDbm==0x45-256);
  if(Cfg::kInner){
    char start[]="diag 99 101 2 5000";handleCommand(start);
    radioOk=true;bootId=42;tickDiagnostics(clockMs);
    assert(run.sent==1 && run.waiting);
    onPacket(p);assert(!alerts.active(clockMs) && !alerts.pending());
    strcpy(p.kind,"ACK");p.unique=1;p.deviceMs=77;
    assert(encodePacket(p,wire,sizeof wire));wire[strlen(wire)-1]=0;
    assert(decodePacket(wire,decoded) && decoded.unique==1);
    clockMs+=35;onPacket(decoded);onPacket(decoded);
    assert(run.acknowledged==1 && !run.waiting && gatewaySerial.output.find("\"rtt_ms\":35")!=std::string::npos);
    clockMs+=5000;repeatsLeft=1;tickDiagnostics(clockMs);assert(run.sent==1);
    repeatsLeft=0;tickDiagnostics(clockMs);assert(run.sent==2 && run.waiting);
    clockMs+=2000;tickDiagnostics(clockMs);assert(!run.waiting && run.acknowledged==1);
    assert(gatewaySerial.output.find("\"rtt_ms\":null")!=std::string::npos);
    assert(!alerts.active(clockMs) && alerts.onlineCount(clockMs,10000)==0);
    strcpy(p.kind,"EV");onPacket(p);assert(alerts.pending() && !alerts.active(clockMs));
    onPacket(p);assert(alerts.pendingCount()==1);
    p.nodeId=102;onPacket(p);assert(alerts.active(clockMs));
    clockMs+=Cfg::kAlarmHoldMs;alerts.tick(clockMs);assert(!alerts.active(clockMs));
  } else {
    p.nodeId=201;p.b=101;onPacket(p);assert(!replyPending);
    char listen[]="diag listen 99 201";handleCommand(listen);
    p.sequence=2;onPacket(p);onPacket(p);p.sequence=1;onPacket(p);
    assert(replyPending && reply.unique==2 && reply.duplicates==1 && reply.reordered==1);
    repeatsLeft=1;radioOk=true;tickDiagnostics(clockMs);assert(replyPending);
    char stop[]="diag stop";handleCommand(stop);onPacket(p);assert(!replyPending);
  }
  puts("PASS");
}
