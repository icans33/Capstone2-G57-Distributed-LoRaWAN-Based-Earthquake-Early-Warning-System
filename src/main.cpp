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
HardwareSerial gatewaySerial(1);

bool sensorOk = false, radioOk = false, csvOn = true;
uint32_t bootId = 0, packetSeq = 0, sampleCount = 0, sensorErrors = 0;
uint32_t telemetrySent = 0;
uint32_t lastSampleUs = 0, lastHeartbeat = 0, lastHealth = 0;
uint32_t latestSampleMs = 0;
uint32_t lastDetectionMs = 0;
uint32_t eventPgaMg = 0;
int csvDecimation = Cfg::kCsvDecimationDefault;
RadioPacket repeatingEvent;
int repeatsLeft = 0;
uint32_t lastRetryMs = 0;
uint32_t lastRadioTelemetry = 0, lastGatewayTelemetry = 0, gatewayTelemetrySeq = 0;
char command[96] = {0};
uint8_t commandLen = 0;

struct OuterTelemetry {
  uint16_t nodeId = 0;
  uint32_t sequence = 0, deviceMs = 0, receivedMs = 0;
  int32_t xMg = 0, yMg = 0, zMg = 0;
  uint32_t pgaMg = 0, staLta100 = 0, batteryMv = 0;
  uint32_t boot = 0, telemetrySeq = 0;
  uint64_t packetsReceived = 0, packetsMissing = 0;
  int16_t rssiDbm = 0;
  bool awaitingForward = false;
  bool sensorOk = false;
};
OuterTelemetry outerTelemetry[8];
Eews::Accel latestAccel{};
Eews::MotionResult latestMotion{};
bool haveLatestMotion = false;
size_t outerForwardIndex = 0;

static uint32_t clampU32(float x) {
  if (x <= 0) return 0;
  if (x > 4294967000.0f) return 4294967000UL;
  return static_cast<uint32_t>(x + 0.5f);
}
static int32_t clampI32(float x) {
  if (x < -16000.0f) return -16000;
  if (x > 16000.0f) return 16000;
  return static_cast<int32_t>(x >= 0 ? x + 0.5f : x - 0.5f);
}
static OuterTelemetry* findOuterTelemetry(uint16_t nodeId) {
  for (auto& item : outerTelemetry) if (item.nodeId == nodeId) return &item;
  for (auto& item : outerTelemetry) if (item.nodeId == 0) {
    item.nodeId = nodeId;
    return &item;
  }
  return nullptr;
}
static void rememberOuterTelemetry(const RadioPacket& packet) {
  OuterTelemetry* item = findOuterTelemetry(packet.nodeId);
  if (!item) return;
  if (!packet.hasTelemetrySeq || item->boot != packet.bootId) {
    item->packetsReceived = 0;
    item->packetsMissing = 0;
  }
  if (packet.hasTelemetrySeq) {
    if (item->packetsReceived != 0) {
      const uint32_t step = packet.telemetrySeq - item->telemetrySeq;
      if (step == 0 || step >= 0x80000000UL) return;
      item->packetsMissing += step - 1;
    }
    ++item->packetsReceived;
  }
  item->boot = packet.bootId;
  item->telemetrySeq = packet.telemetrySeq;
  item->rssiDbm = packet.rssiDbm;
  item->awaitingForward = true;
  item->sequence = packet.sequence;
  item->deviceMs = packet.deviceMs;
  item->receivedMs = millis();
  item->xMg = packet.xMg;
  item->yMg = packet.yMg;
  item->zMg = packet.zMg;
  item->pgaMg = packet.a;
  item->staLta100 = packet.b;
  item->batteryMv = packet.batteryMv;
  item->sensorOk = packet.sensorOk != 0;
}
static bool sendGatewayLine(const char* line, size_t length) {
    if (gatewaySerial.availableForWrite() < static_cast<int>(length))
        return false;

    const size_t written = gatewaySerial.write(
        reinterpret_cast<const uint8_t*>(line),
        length
    );

    return written == length;
}
static void publishInnerStatus(uint32_t now, bool sensorReady, const Eews::Accel& accelReading,
                               const Eews::MotionResult& motion) {
  char line[1024];
  const bool alarm = alerts.active(now);
  const bool pending = alerts.pending();
  const char* state = alarm ? "ALARM" : pending ? "PENDING" : "NORMAL";
  int length;
  if (sensorReady) {
    length = snprintf(line, sizeof(line),
        "{\"version\":1,\"type\":\"inner_status\",\"role\":\"INNER\",\"node_id\":\"INNER_NODE_%u\",\"seq\":%lu,\"uptime_ms\":%lu,"
        "\"seismic\":{\"acc_x_g\":%.5f,\"acc_y_g\":%.5f,\"acc_z_g\":%.5f,\"pga_g\":%.3f,\"sta_lta\":%.2f},"
        "\"power\":{\"battery_mv\":%lu},\"status\":{\"system_state\":\"%s\",\"sensor_ok\":true,\"radio_ok\":%s,"
        "\"alert_active\":%s,\"pending_alert\":%s,\"pending_outer_nodes\":%u,\"online_outer_nodes\":%u,"
        "\"actuators_enabled\":%s,\"outputs\":{\"siren_cmd\":%s,\"gas_cutoff_cmd\":%s,\"elevator_cmd\":%s,\"audio_cmd\":false}},"
        "\"communication\":{}}\n",
        Cfg::kNodeId, static_cast<unsigned long>(++gatewayTelemetrySeq),
        static_cast<unsigned long>(now), accelReading.x, accelReading.y, accelReading.z,
        motion.peakHorizontalMg / 1000.0f, motion.staLta,
        static_cast<unsigned long>(battery.millivolts()), state, radioOk ? "true" : "false",
        alarm ? "true" : "false", pending ? "true" : "false", alerts.pendingCount(),
        alerts.onlineCount(now, Cfg::kNodeTimeoutMs), Cfg::kActuatorsEnabled ? "true" : "false",
        Cfg::kActuatorsEnabled && alarm ? "true" : "false",
        Cfg::kActuatorsEnabled && alarm ? "true" : "false",
        Cfg::kActuatorsEnabled && alarm ? "true" : "false");
  } else {
    length = snprintf(line, sizeof(line),
        "{\"version\":1,\"type\":\"inner_status\",\"role\":\"INNER\",\"node_id\":\"INNER_NODE_%u\",\"seq\":%lu,\"uptime_ms\":%lu,"
        "\"seismic\":null,\"power\":{\"battery_mv\":%lu},\"status\":{\"system_state\":\"%s\",\"sensor_ok\":false,\"radio_ok\":%s,"
        "\"alert_active\":%s,\"pending_alert\":%s,\"pending_outer_nodes\":%u,\"online_outer_nodes\":%u,"
        "\"actuators_enabled\":%s,\"outputs\":{\"siren_cmd\":%s,\"gas_cutoff_cmd\":%s,\"elevator_cmd\":%s,\"audio_cmd\":false}},"
        "\"communication\":{}}\n",
        Cfg::kNodeId, static_cast<unsigned long>(++gatewayTelemetrySeq),
        static_cast<unsigned long>(now), static_cast<unsigned long>(battery.millivolts()),
        state, radioOk ? "true" : "false", alarm ? "true" : "false",
        pending ? "true" : "false", alerts.pendingCount(),
        alerts.onlineCount(now, Cfg::kNodeTimeoutMs), Cfg::kActuatorsEnabled ? "true" : "false",
        Cfg::kActuatorsEnabled && alarm ? "true" : "false",
        Cfg::kActuatorsEnabled && alarm ? "true" : "false",
        Cfg::kActuatorsEnabled && alarm ? "true" : "false");
  }
  if (length <= 0) {
    Serial.println("LOG,gateway_uart,serialization_failed");
    return;
}

if (static_cast<size_t>(length) >= sizeof(line)) {
    Serial.printf(
        "LOG,gateway_uart,frame_oversized;required=%d;capacity=%u\n",
        length + 1,
        static_cast<unsigned>(sizeof(line))
    );
    return;
}

if (!sendGatewayLine(line, static_cast<size_t>(length))) {
    Serial.printf(
        "LOG,gateway_uart,tx_buffer_full;length=%d;available=%d\n",
        length,
        gatewaySerial.availableForWrite()
    );
} else {
    Serial.printf(
        "LOG,gateway_uart,tx_ok;seq=%lu;bytes=%d\n",
        static_cast<unsigned long>(gatewayTelemetrySeq),
        length
    );
}
}
static void publishOuterTelemetry(uint32_t now) {
  for (size_t offset = 0; offset < 8; ++offset) {
    const size_t index = (outerForwardIndex + offset) % 8;
    OuterTelemetry& item = outerTelemetry[index];
    if (item.nodeId == 0 || !item.awaitingForward ||
        (uint32_t)(now - item.receivedMs) >= Cfg::kNodeTimeoutMs) continue;
    char line[1024];
    char rssi[8] = "null";
    if (item.rssiDbm != 0) snprintf(rssi, sizeof(rssi), "%d", static_cast<int>(item.rssiDbm));
    char link[160];
    snprintf(link, sizeof(link),
             "{\"link_received_ms\":%lu,\"rssi_dbm\":%s,\"packets_received\":%llu,\"packets_missing\":%llu}",
             static_cast<unsigned long>(item.receivedMs), rssi,
             static_cast<unsigned long long>(item.packetsReceived),
             static_cast<unsigned long long>(item.packetsMissing));
    int length;
    if (item.sensorOk) {
      length = snprintf(line, sizeof(line),
          "{\"version\":1,\"type\":\"outer_telemetry\",\"role\":\"OUTER\",\"node_id\":\"OUTER_NODE_%u\",\"seq\":%lu,\"uptime_ms\":%lu,"
          "\"seismic\":{\"acc_x_g\":%.3f,\"acc_y_g\":%.3f,\"acc_z_g\":%.3f,\"pga_g\":%.3f,\"sta_lta\":%.2f},"
          "\"power\":{\"battery_mv\":%lu},\"status\":{\"sensor_ok\":true,\"radio_ok\":true},"
          "\"communication\":%s}\n",
          item.nodeId, static_cast<unsigned long>(item.sequence), static_cast<unsigned long>(item.deviceMs),
          item.xMg / 1000.0f, item.yMg / 1000.0f, item.zMg / 1000.0f,
          item.pgaMg / 1000.0f, item.staLta100 / 100.0f,
          static_cast<unsigned long>(item.batteryMv), link);
    } else {
      length = snprintf(line, sizeof(line),
          "{\"version\":1,\"type\":\"outer_telemetry\",\"role\":\"OUTER\",\"node_id\":\"OUTER_NODE_%u\",\"seq\":%lu,\"uptime_ms\":%lu,"
          "\"seismic\":null,\"power\":{\"battery_mv\":%lu},\"status\":{\"sensor_ok\":false,\"radio_ok\":true},"
          "\"communication\":%s}\n",
          item.nodeId, static_cast<unsigned long>(item.sequence), static_cast<unsigned long>(item.deviceMs),
          static_cast<unsigned long>(item.batteryMv), link);
    }
    if (length > 0 && static_cast<size_t>(length) < sizeof(line) &&
        sendGatewayLine(line, static_cast<size_t>(length))) {
      item.awaitingForward = false;
      outerForwardIndex = (index + 1) % 8;
    } else if (length > 0 && static_cast<size_t>(length) < sizeof(line)) {
      Serial.println("LOG,gateway_uart,tx_buffer_full;outer_telemetry_queued");
    }
    return;
  }
}
static void issueRadioTelemetry(uint32_t now) {
  if (!Cfg::kOuter || !radioOk || !Cfg::kRfTxEnabled || repeatsLeft > 0 ||
      (uint32_t)(now - lastRadioTelemetry) < Cfg::kRadioTelemetryMs) return;
  lastRadioTelemetry = now;
  RadioPacket packet;
  strncpy(packet.kind, "TM", sizeof(packet.kind) - 1);
  packet.nodeId = Cfg::kNodeId;
  packet.bootId = bootId;
  packet.sequence = ++packetSeq;
  packet.deviceMs = now;
  const bool sampleFresh = haveLatestMotion && (uint32_t)(now - latestSampleMs) < 2000;
  packet.a = sampleFresh ? clampU32(latestMotion.peakHorizontalMg) : 0;
  packet.b = sampleFresh ? clampU32(latestMotion.staLta * 100.0f) : 0;
  packet.xMg = sampleFresh ? clampI32(latestAccel.x * 1000.0f) : 0;
  packet.yMg = sampleFresh ? clampI32(latestAccel.y * 1000.0f) : 0;
  packet.zMg = sampleFresh ? clampI32(latestAccel.z * 1000.0f) : 0;
  packet.batteryMv = battery.millivolts();
  packet.sensorOk = sampleFresh ? 1 : 0;
  packet.hasTelemetrySeq = true;
  packet.telemetrySeq = telemetrySent + 1;
  if (radio.send(packet)) {
    telemetrySent = packet.telemetrySeq;
    Serial.printf("LOG,radio,telemetry_seq=%lu\n", static_cast<unsigned long>(packet.sequence));
  }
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
  latestAccel = a;
  latestMotion = r;
  haveLatestMotion = true;
  latestSampleMs = millis();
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
// INNER initiates one bounded run. OUTER reports receiver totals in each ACK.
struct DiagnosticRun {
  uint32_t session = 0, interval = 0, target = 0, sent = 0, acknowledged = 0;
  uint32_t sentAt = 0;
  uint16_t peer = 0;
  bool waiting = false;
} run;
constexpr uint32_t ackTimeoutMs = 2000;
RadioPacket reply;
bool replyPending = false;
uint32_t replyAt = 0;
uint8_t seen[32] = {};
uint32_t highest = 0, listenSession = 0;
uint16_t listenPeer = 0;

void reportProbe(const RadioPacket* ack, uint32_t now) {
  char extra[200] = "\"rtt_ms\":null,\"receiver_boot\":null,\"unique_rx\":null,\"duplicates\":null,\"reordered\":null,\"rssi_dbm\":null";
  if (ack) {
    char rssi[8] = "null";
    if (ack->rssiDbm) snprintf(rssi,sizeof(rssi),"%d",ack->rssiDbm);
    snprintf(extra,sizeof(extra),"\"rtt_ms\":%lu,\"receiver_boot\":%lu,\"unique_rx\":%lu,\"duplicates\":%lu,\"reordered\":%lu,\"rssi_dbm\":%s",
      (unsigned long)(now-run.sentAt),(unsigned long)ack->deviceMs,(unsigned long)ack->unique,
      (unsigned long)ack->duplicates,(unsigned long)ack->reordered,rssi);
  }
  char line[600];
  int n = snprintf(line,sizeof(line),
    "{\"version\":1,\"type\":\"diagnostic\",\"role\":\"INNER\",\"node_id\":\"INNER_NODE_%u\",\"uptime_ms\":%lu,\"seq\":%lu,\"session\":%lu,\"boot\":%lu,\"peer\":%u,\"acked\":%lu,%s}\n",
    Cfg::kNodeId,(unsigned long)now,(unsigned long)run.sent,(unsigned long)run.session,
    (unsigned long)bootId,run.peer,(unsigned long)run.acknowledged,extra);
  if (n > 0 && size_t(n)<sizeof(line) && !sendGatewayLine(line,n)) Serial.println("LOG,diagnostic,uart_drop");
}
void receiveDiagnostic(const RadioPacket& p, uint32_t now) {
  if (p.b != Cfg::kNodeId || !Cfg::kRfTxEnabled) return;
  if (Cfg::kInner && !strcmp(p.kind,"ACK") && run.waiting && p.nodeId == run.peer &&
      p.bootId == bootId && p.a == run.session && p.sequence == run.sent && now-run.sentAt < ackTimeoutMs) {
    ++run.acknowledged;
    run.waiting = false;
    reportProbe(&p,now);
  }
  if (!Cfg::kOuter || strcmp(p.kind,"PING") || p.a != listenSession || p.nodeId != listenPeer) return;
  if (reply.a != p.a || reply.bootId != p.bootId || reply.b != p.nodeId) {
    reply = RadioPacket{};
    strcpy(reply.kind,"ACK");
    reply.nodeId = Cfg::kNodeId;
    reply.b = p.nodeId;
    reply.a = p.a;
    reply.bootId = p.bootId;
    reply.deviceMs = bootId;
    memset(seen,0,sizeof(seen));
    highest = 0;
  }
  uint32_t index = p.sequence-1;
  uint8_t mask = 1U << (index%8);
  if (seen[index/8] & mask) ++reply.duplicates;
  else {
    seen[index/8] |= mask;
    ++reply.unique;
    if (p.sequence < highest) ++reply.reordered;
    if (p.sequence > highest) highest = p.sequence;
  }
  reply.sequence = p.sequence;
  replyPending = true;
  replyAt = now;
}
void tickDiagnostics(uint32_t now) {
  if (replyPending && now-replyAt >= ackTimeoutMs) replyPending = false;
  if (run.waiting && now-run.sentAt >= ackTimeoutMs) {
    run.waiting = false;
    reportProbe(nullptr,now);
  }
  if (!radioOk || !Cfg::kRfTxEnabled || repeatsLeft || alerts.pending() || alerts.active(now)) return;
  if (replyPending && radio.send(reply)) replyPending = false;
  if (!Cfg::kInner || run.waiting || run.sent >= run.target || now-run.sentAt < run.interval) return;
  RadioPacket ping;
  strcpy(ping.kind,"PING");
  ping.a = run.session; ping.b = run.peer; ping.nodeId = Cfg::kNodeId;
  ping.bootId = bootId; ping.sequence = run.sent + 1;
  if (radio.send(ping)) {
    run.sentAt = now;
    run.waiting = true;
    ++run.sent;
  }
}
void onPacket(const RadioPacket& p) {
  if (!strcmp(p.kind,"PING") || !strcmp(p.kind,"ACK")) { receiveDiagnostic(p,millis()); return; }
  if (!Cfg::kInner) return;
  auto result = alerts.ingest(p, millis(), Cfg::kDemoCommands);
  if (strcmp(p.kind, "TM") == 0 &&
      result != AlertLogic::Outcome::Ignored && result != AlertLogic::Outcome::Duplicate) {
    rememberOuterTelemetry(p);
  }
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
  if (!strcmp(line,"diag status")) {
    if (Cfg::kInner) Serial.printf("DIAG,session=%lu,initiator_boot=%lu,peer=%u,tx=%lu,acked=%lu,waiting=%u\n",
      (unsigned long)run.session,(unsigned long)bootId,run.peer,(unsigned long)run.sent,
      (unsigned long)run.acknowledged,run.waiting);
    else Serial.printf("DIAG,session=%lu,initiator_boot=%lu,receiver_boot=%lu,peer=%lu,highest=%lu,unique=%lu,duplicates=%lu,reordered=%lu\n",
      (unsigned long)reply.a,(unsigned long)reply.bootId,(unsigned long)bootId,(unsigned long)reply.b,
      (unsigned long)highest,(unsigned long)reply.unique,(unsigned long)reply.duplicates,(unsigned long)reply.reordered);
    return;
  }
  unsigned long sid, peer, count, interval;
  char trailing;
  if (Cfg::kOuter && !strcmp(line,"diag stop")) {
    listenSession = 0; replyPending = false; return;
  }
  if (Cfg::kOuter && sscanf(line,"diag listen %lu %lu %c",&sid,&peer,&trailing)==2 &&
      sid && peer && peer <= 65535) {
    listenSession = sid; listenPeer = peer; replyPending = false;
    Serial.println("LOG,diagnostic,listening"); return;
  }
  if (Cfg::kInner && !strcmp(line,"diag stop")) { run.target = run.sent; return; }
  if (Cfg::kInner && sscanf(line,"diag %lu %lu %lu %lu %c",&sid,&peer,&count,&interval,&trailing)==4 &&
      sid && sid != run.session && peer && peer <= 65535 && count && count <= 256 &&
      interval >= 5000 && interval <= 3600000 && !run.waiting && run.sent >= run.target) {
    run = DiagnosticRun{};
    run.session = sid; run.peer = peer; run.target = count; run.interval = interval;
    run.sentAt = millis()-interval;
    Serial.println("LOG,diagnostic,started"); return;
  }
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
  if (Cfg::kInner) {
    gatewaySerial.setTxBufferSize(2048);
    gatewaySerial.begin(115200, SERIAL_8N1, -1, Cfg::kGatewayTx);
  }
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
  if (Cfg::kInner) Serial.printf("LOG,gateway_uart,tx_gpio=%d;baud=115200;format=JSONL-v1\n", Cfg::kGatewayTx);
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
    issueRadioTelemetry(now);
  } else if ((uint32_t)(now - lastGatewayTelemetry) >= Cfg::kTelemetryMs) {
    lastGatewayTelemetry = now;
    const bool sampleFresh = haveLatestMotion && (uint32_t)(now - latestSampleMs) < 2000;
    publishInnerStatus(now, sensorOk && sampleFresh, latestAccel, latestMotion);
    publishOuterTelemetry(now);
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
  tickDiagnostics(millis());
  delay(0); // yield to ESP32 scheduler without a long blocking sleep
}
