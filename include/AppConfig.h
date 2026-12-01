#pragma once
#include <stdint.h>

#ifndef EEWS_NODE_ROLE
#error "Select a PlatformIO environment with EEWS_NODE_ROLE"
#endif
#ifndef EEWS_NODE_ID
#error "Select an EEWS_NODE_ID"
#endif
#ifndef EEWS_REQUIRED_OUTER_NODES
#define EEWS_REQUIRED_OUTER_NODES 1
#endif
#ifndef EEWS_ALLOW_DEMO_COMMANDS
#define EEWS_ALLOW_DEMO_COMMANDS 0
#endif
#ifndef EEWS_ENABLE_ACTUATORS
#define EEWS_ENABLE_ACTUATORS 0
#endif
#ifndef EEWS_RF_TX_ENABLED
#define EEWS_RF_TX_ENABLED 0
#endif
#ifndef EEWS_ENABLE_AUDIO
#define EEWS_ENABLE_AUDIO 0
#endif

namespace Cfg {
#ifndef EEWS_E220_PACKET_RSSI
#define EEWS_E220_PACKET_RSSI 0
#endif
constexpr bool kOuter = (EEWS_NODE_ROLE == 1);
constexpr bool kInner = (EEWS_NODE_ROLE == 2);
constexpr bool kPacketRssi = kInner && EEWS_E220_PACKET_RSSI;
static_assert(kOuter || kInner, "Node role must be 1 (outer) or 2 (inner)");
static_assert(EEWS_REQUIRED_OUTER_NODES >= 1 && EEWS_REQUIRED_OUTER_NODES <= 4,
              "Confirmation threshold must be 1..4");
constexpr uint16_t kNodeId = EEWS_NODE_ID;
constexpr uint8_t kRequiredOuterNodes = EEWS_REQUIRED_OUTER_NODES;
constexpr bool kDemoCommands = (EEWS_ALLOW_DEMO_COMMANDS != 0);
constexpr bool kActuatorsEnabled = (EEWS_ENABLE_ACTUATORS != 0);
constexpr bool kRfTxEnabled = (EEWS_RF_TX_ENABLED != 0);
constexpr bool kAudioEnabled = (EEWS_ENABLE_AUDIO != 0);

// ESP32-WROOM-32 development board GPIO allocation.
constexpr int kSda = 21, kScl = 22;
constexpr int kLoraRx = 16, kLoraTx = 17;
constexpr int kLoraM0 = 4, kLoraM1 = 5, kLoraAux = 18;
constexpr int kSirenRelay = 26, kGasRelay = 27, kLiftRelay = 14;
constexpr int kAudioDac = 25;
constexpr int kGatewayTx = 32; // Inner UART1 TX -> Gateway GPIO25 RX; verify board wiring before power-up
constexpr int kBatteryAdc = 34;
constexpr bool kRelayActiveLow = true; // most LOW-trigger opto relay modules

constexpr uint32_t kConsoleBaud = 115200;
constexpr uint32_t kLoraUartBaud = 9600; // must match E220 parameters
constexpr uint32_t kI2cHz = 400000;
constexpr uint8_t kAdxlI2cAddress = 0x53; // ALT_ADDRESS connected to GND
constexpr uint16_t kSampleHz = 100;       // sensor ODR must match this
constexpr uint32_t kSamplePeriodUs = 1000000UL / kSampleHz;
constexpr uint32_t kHeartbeatMs = 300000; // conservative 5min; verify regulatory RF duty cycle
constexpr uint32_t kTelemetryMs = 1000;
constexpr uint32_t kRadioTelemetryMs = 5000; // Candidate interval; verify E220 airtime and local RF rules
constexpr uint32_t kNodeTimeoutMs = 15000; // telemetry sent every 5s; stale after three missed summaries
constexpr uint32_t kEventConfirmationMs = 8000;
constexpr uint32_t kAlarmHoldMs = 12000;
constexpr uint32_t kEventCooldownMs = 12000;
constexpr uint32_t kRadioRetryMs = 1100; // 3 send attempts per event (not ACKed)
constexpr int kRadioCopies = 3;

// ADC: battery+ -> 100k -> ADC34 -> 100k -> GND. Keep common ground.
constexpr float kBatteryDividerRatio = 2.0f;
constexpr uint32_t kBatteryPollMs = 3000;
// Serial CSV logging 10 samples/s by default, set "csv 1" for 100 samples/s.
constexpr int kCsvDecimationDefault = 10;
}
