#include <Arduino.h>
#include <math.h>
#include <stdio.h>
#include <esp_system.h>
#include <stdlib.h>
#include <string.h>
#include "AppConfig.h"
#include "ADXL345Sensor.h"
#include "SignalProcessing.h"
#include "RadioLink.h"
#include "AlertLogic.h"
#include "BatteryMonitor.h"
#include "AudioPlayer.h"

ADXL345Sensor accel;
Eews::Detector detector;
RadioLink radio;
AlertLogic alerts(Cfg::kRequiredOuterNodes);
BatteryMonitor battery;
AudioPlayer audio;

bool sensorOk = false, radioOk = false, csvOn = true;
uint32_t bootId = 0, packetSeq = 0, sampleCount = 0, sensorErrors = 0;
uint32_t lastSampleUs = 0, lastHeartbeat = 0, lastHealth = 0;
uint32_t lastDetectionMs = 0;
uint32_t eventPgaMg = 0;
int csvDecimation = Cfg::kCsvDecimationDefault;
RadioPacket repeatingEvent;
int repeatsLeft = 0;
uint32_t lastRetryMs = 0;
char command[96] = {0};
uint8_t commandLen = 0;

static uint32_t clampU32(float x) {
  if (x <= 0) return 0;
  if (x > 4294967000.0f) return 4294967000UL;
  return static_cast<uint32_t>(x + 0.5f);
}
static void setOutput(int pin, bool active) {
  const int level = (active == Cfg::kRelayActiveLow) ? LOW : HIGH;
  digitalWrite(pin, level);
}
void printHelp() {
  Serial.println("LOG,help,commands: help | status | csv on | csv off | csv N (1..100) | set ratio N | set minmg N | set consecutive N | test | inject 101 | reset");
  Serial.println("LOG,help,'test'/'inject ID' are bench-only. Never real earthquake reports.");
}
void printStatus() {
  const Eews::DetectorConfig c = detector.config();
  Serial.printf("LOG,status,role=%s,id=%u,boot=%lu,sensor=%u,radio=%u,ratio=%.2f,minmg=%.1f,consecutive=%u,confirm=%u,actuators=%u,rf_tx=%u,radio_bad=%lu,sensor_bad=%lu,batt_mv=%lu,online=%u,alarm=%u\n",
      Cfg::kOuter ? "OUTER" : "INNER", Cfg::kNodeId,
      static_cast<unsigned long>(bootId), sensorOk, radioOk,
      c.ratioThreshold, c.minMotionMg, c.triggerConsecutive,
      Cfg::kRequiredOuterNodes, Cfg::kActuatorsEnabled, Cfg::kRfTxEnabled,
      static_cast<unsigned long>(radio.invalidFrames()),
      static_cast<unsigned long>(sensorErrors),
      static_cast<unsigned long>(battery.millivolts()),
      alerts.onlineCount(millis(), Cfg::kNodeTimeoutMs), alerts.active(millis()));
}
void queueEvent(const char* type, uint32_t mg, uint32_t ratio100) {
  if (!Cfg::kOuter || !radioOk || !Cfg::kRfTxEnabled) {
    Serial.println("LOG,radio,TX_DISABLED;check_Indonesian_RF_requirements_then_enable_build_flag"); return;
  }
  RadioPacket p;
  strncpy(p.kind, type, 4);
  p.nodeId = Cfg::kNodeId; p.bootId = bootId;
  p.sequence = ++packetSeq; p.deviceMs = millis();
  p.a = mg; p.b = ratio100;
  repeatingEvent = p;
  repeatsLeft = Cfg::kRadioCopies;
  lastRetryMs = millis() - Cfg::kRadioRetryMs;
  Serial.printf("EVENT,TX_QUEUED,%lu,%u,%s,%lu,%lu\n", millis(), Cfg::kNodeId,
      type, static_cast<unsigned long>(p.a), static_cast<unsigned long>(p.b));
}
void issueHeartbeat() {
  if (!Cfg::kOuter || !radioOk || !Cfg::kRfTxEnabled || repeatsLeft > 0) return;
  RadioPacket p;
  strncpy(p.kind, "HB", 4);
  p.nodeId = Cfg::kNodeId; p.bootId = bootId; p.sequence = ++packetSeq;
  p.deviceMs = millis(); p.a = battery.millivolts(); p.b = sensorOk ? 1 : 0;
  if (!radio.send(p)) Serial.println("LOG,radio,heartbeat_busy");
}
void doSample() {
  if (!sensorOk) return;
  Eews::Accel a;
  if (!accel.read(a)) { ++sensorErrors; return; }
  const auto r = detector.update(a);
  ++sampleCount;
  if (csvOn && sampleCount % csvDecimation == 0) {
    // Floating-point PGA/MMI is a horizontal acceleration proxy; see README.
    float mmi = Eews::estimatedMmiFromPga(r.peakHorizontalMg * 0.980665f);
    if (isnan(mmi)) {
      Serial.printf("DATA,%u,%lu,%.5f,%.5f,%.5f,%.1f,%.1f,%.2f,%.1f,NA,%d\n",
          Cfg::kNodeId, millis(), a.x, a.y, a.z, r.motionMg,
          r.horizontalMg, r.staLta, r.peakHorizontalMg, r.warm);
    } else {
      Serial.printf("DATA,%u,%lu,%.5f,%.5f,%.5f,%.1f,%.1f,%.2f,%.1f,%.2f,%d\n",
          Cfg::kNodeId, millis(), a.x, a.y, a.z, r.motionMg,
          r.horizontalMg, r.staLta, r.peakHorizontalMg, mmi, r.warm);
    }
  }
  if (Cfg::kOuter && r.triggered &&
      (lastDetectionMs == 0 || (uint32_t)(millis()-lastDetectionMs) > Cfg::kEventCooldownMs)) {
    lastDetectionMs = millis();
    eventPgaMg = clampU32(r.peakHorizontalMg);
    queueEvent("EV", eventPgaMg, clampU32(r.staLta * 100.0f));
    Serial.printf("EVENT,LOCAL_CANDIDATE,%lu,%u,%lu,%.2f\n", millis(), Cfg::kNodeId,
        static_cast<unsigned long>(eventPgaMg), r.staLta);
  }
}
void onPacket(const RadioPacket& p) {
  if (!Cfg::kInner) return;
  auto result = alerts.ingest(p, millis(), Cfg::kDemoCommands);
  const char* label = "IGNORED";
  switch (result) {
    case AlertLogic::Outcome::Ignored: break;
    case AlertLogic::Outcome::Duplicate: label="DUPLICATE"; break;
    case AlertLogic::Outcome::Heartbeat: label="HEARTBEAT"; break;
    case AlertLogic::Outcome::Candidate: label="PENDING"; break;
    case AlertLogic::Outcome::Alarm: label="ALARM"; break;
  }
  if (result != AlertLogic::Outcome::Heartbeat || !csvOn)
    Serial.printf("EVENT,RX_%s,%lu,%u,%s,%lu,%lu,%lu\n", label, millis(), p.nodeId,
        p.kind, static_cast<unsigned long>(p.sequence),
        static_cast<unsigned long>(p.a), static_cast<unsigned long>(p.b));
  if (result == AlertLogic::Outcome::Alarm) {
    if (Cfg::kAudioEnabled && !audio.start()) Serial.println("LOG,audio,asset_missing_or_invalid");
    Serial.println("LOG,alarm,prototype_alarm_not_certified_earthquake_warning");
  }
}
void handleCommand(char* line) {
  if (!strcmp(line, "help")) { printHelp(); return; }
  if (!strcmp(line, "status")) { printStatus(); return; }
  if (!strcmp(line, "reset")) {
    detector.reset(); alerts.reset(); repeatsLeft = 0; lastDetectionMs = 0;
    audio.stop(); Serial.println("LOG,reset,processing_state_cleared"); return;
  }
  if (!strcmp(line, "csv on")) { csvOn = true; Serial.println("LOG,csv,on"); return; }
  if (!strcmp(line, "csv off")) { csvOn = false; Serial.println("LOG,csv,off"); return; }
  int n = 0;
  if (sscanf(line, "csv %d", &n) == 1 && n >= 1 && n <= 100) {
    csvDecimation = n; csvOn = true; Serial.printf("LOG,csv,decimation=%d\n", n); return;
  }
  float x = 0;
  Eews::DetectorConfig c = detector.config();
  if (sscanf(line, "set ratio %f", &x) == 1 && x >= 1.2f && x <= 15) {
    c.ratioThreshold = x; detector.setConfig(c); printStatus(); return;
  }
  if (sscanf(line, "set minmg %f", &x) == 1 && x >= 2 && x <= 2000) {
    c.minMotionMg = x; detector.setConfig(c); printStatus(); return;
  }
  if (sscanf(line, "set consecutive %d", &n) == 1 && n >= 1 && n <= 50) {
    c.triggerConsecutive = static_cast<uint16_t>(n); detector.setConfig(c); printStatus(); return;
  }
  if (Cfg::kInner && Cfg::kDemoCommands && sscanf(line, "inject %d", &n) == 1 && n >= 100 && n < 200) {
    static uint32_t injectionSeq = 0;
    RadioPacket test; strncpy(test.kind, "TEST", 4);
    test.nodeId = static_cast<uint16_t>(n); test.bootId = 99;
    test.sequence = ++injectionSeq; test.deviceMs = millis();
    test.a = 125; test.b = 425;
    Serial.printf("EVENT,LOCAL_INJECTION,%lu,%u,TEST\n", millis(), test.nodeId);
    onPacket(test); return;
  }
  if (!strcmp(line, "test") && Cfg::kDemoCommands && Cfg::kOuter) {
    queueEvent("TEST", 125, 425); return;
  }
  Serial.println("LOG,command,unrecognized_or_not_allowed");
}
void pollConsole() {
  while (Serial.available()) {
    char ch = static_cast<char>(Serial.read());
    if (ch == '\r') continue;
    if (ch == '\n') {
      command[commandLen] = 0;
      if (commandLen) handleCommand(command);
      commandLen = 0;
    } else if (ch >= 32 && ch < 127 && commandLen < sizeof(command)-1) command[commandLen++] = ch;
  }
}
void setup() {
  // For active-low relays, set inactive output BEFORE changing pin direction.
  const int pins[] = {Cfg::kSirenRelay, Cfg::kGasRelay, Cfg::kLiftRelay};
  for (int pin : pins) { digitalWrite(pin, Cfg::kRelayActiveLow ? HIGH : LOW); pinMode(pin, OUTPUT); }
  Serial.begin(Cfg::kConsoleBaud);
  delay(300);
  // BootId changes with each reboot (within limits of esp_random()).
  bootId = esp_random();
  Serial.printf("LOG,boot,EEWS-v1,role=%s,id=%u,boot_id=%lu,demomode=%d\n",
      Cfg::kOuter ? "OUTER" : "INNER", Cfg::kNodeId,
      static_cast<unsigned long>(bootId), Cfg::kDemoCommands);
  Serial.println("LOG,warning,bench_prototype_only;no_certified_P_wave_classification");
  if (!Cfg::kRfTxEnabled) Serial.println("LOG,radio,RF_transmission_is_disabled_by_default_for_regulatory_safety");
  battery.begin();
  sensorOk = accel.begin();
  Serial.printf("LOG,sensor,adxl345=%s,id=0x%02X\n", sensorOk?"ok":"failed", accel.deviceId());
  radioOk = radio.begin();
  Serial.printf("LOG,radio,e220=%s;mode=0;UART=9600;RF_settings_must_match_externally\n", radioOk?"aux_ready":"aux_not_ready");
  if (Cfg::kInner && Cfg::kAudioEnabled) Serial.printf("LOG,audio,littlefs=%s\n", audio.begin()?"ok":"unavailable");
  Serial.println("LOG,csv_header,DATA,node_id,device_ms,ax_g,ay_g,az_g,motion_mg,horizontal_mg,sta_lta,pga_proxy_mg,mmi_proxy,warm");
  lastSampleUs = micros(); lastHeartbeat = millis(); lastHealth = millis();
  printHelp();
}
void loop() {
  pollConsole();
  const uint32_t now = millis();
  battery.tick(now);
  // All LoRa handling is non-blocking. No HTTP/WiFi/LoRaWAN in this prototype.
  RadioPacket rx;
  for (int i=0; i<8 && radio.poll(rx); ++i) onPacket(rx);
  if (Cfg::kInner) {
    alerts.tick(now);
    // Default disabled in all shipped environments. Enabling must be deliberate.
    const bool enable = Cfg::kActuatorsEnabled && alerts.active(now);
    setOutput(Cfg::kSirenRelay, enable);
    setOutput(Cfg::kGasRelay, enable);
    setOutput(Cfg::kLiftRelay, enable);
    audio.tick();
  }
  if (Cfg::kOuter) {
    if (repeatsLeft && (uint32_t)(now-lastRetryMs) >= Cfg::kRadioRetryMs) {
      if (radio.send(repeatingEvent)) {
        --repeatsLeft; lastRetryMs = now;
        Serial.printf("LOG,radio,sent_uart_event_seq=%lu,copies_remaining=%d\n",
           static_cast<unsigned long>(repeatingEvent.sequence), repeatsLeft);
      }
    }
    if ((uint32_t)(now-lastHeartbeat) >= Cfg::kHeartbeatMs) {
      lastHeartbeat = now; issueHeartbeat();
    }
  }
  const uint32_t currentUs = micros();
  if ((uint32_t)(currentUs-lastSampleUs) >= Cfg::kSamplePeriodUs) {
    if ((uint32_t)(currentUs-lastSampleUs) > 2*Cfg::kSamplePeriodUs) {
      Serial.println("LOG,sampling,late_or_dropped_sample");
      lastSampleUs = currentUs;
    } else lastSampleUs += Cfg::kSamplePeriodUs;
    doSample();
  }
  if ((uint32_t)(now-lastHealth) >= Cfg::kTelemetryMs) {
    lastHealth = now;
    Serial.printf("HEALTH,%u,%lu,%lu,%lu,%lu,%u,%u,%u\n", Cfg::kNodeId,
        static_cast<unsigned long>(now), static_cast<unsigned long>(sampleCount),
        static_cast<unsigned long>(sensorErrors), static_cast<unsigned long>(battery.millivolts()),
        sensorOk, alerts.onlineCount(now, Cfg::kNodeTimeoutMs), alerts.active(now));
  }
  delay(0); // yield to ESP32 scheduler without a long blocking sleep
}
