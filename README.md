# Capstone2-G57-Distributed-LoRaWAN-Based-Earthquake-Early-Warning-System
 Development of Distributed LoRaWAN-Based Earthquake Early Warning System for FTUI Capstone Project 
## Inner Node to Web Gateway telemetry

The Inner Node's local alert and output loop remains independent of the gateway. When built as the Inner role, it emits a compact JSON Lines status record every second over UART1. For each fresh Outer Node TM packet received over the existing E220 LoRa link, it also forwards that Outer Node's latest summary over the same UART. The gateway sends these records to the dashboard backend; only the gateway uses Wi-Fi.

### Wiring and UART

| Inner Node | Web Gateway | Notes |
|---|---|---|
| GPIO32 TX (`Cfg::kGatewayTx`) | GPIO25 RX (`GATEWAY_RX_PIN`) | UART1, 115200 baud, 8N1, 3.3 V |
| GND | GND | Common reference |

Gateway TX is unused. The configured Inner TX pin is GPIO32 because the currently assigned relays use GPIO26/27/14 and GPIO25 is the reserved audio DAC pin. Verify the physical board and pin allocation before wiring. Do not apply 5 V to ESP32 GPIO. No UART work waits on Wi-Fi or the backend.

### Data and operating notes

- Outer sensor readings are sampled locally; a versioned `TM` summary is sent over LoRa every five seconds when RF transmission is enabled. Event packets keep their existing priority. Confirm E220 airtime and local RF requirements before enabling transmission.
- TM carries node ID, sequence, uptime, raw X/Y/Z in mg, horizontal peak proxy in mg, STA/LTA ×100, battery mV and sensor validity. The Inner Node de-duplicates using the existing LoRa sequence handling.
- The Inner UART stream carries its own status plus each newly received Outer summary as JSONL version 1. Fields include axis values and PGA in g, STA/LTA, battery estimate, sensor/radio state, local alert/pending state and commanded output states. Hardware feedback is not measured.
- `seismic: null` represents unavailable sensor data. Do not interpret it as zero motion or safe/normal.
- `EEWS_ENABLE_AUDIO` is disabled in the PlatformIO environment. GPIO25 stays unused for audio for this build; no audio command is reported as active.
- Battery voltage is the firmware's ADC estimate.

### LoRa link health

Flash the updated Inner firmware before the Outer firmware. The Inner accepts both the old and extended TM format. The extension adds a telemetry-only counter that advances after the Outer hands a complete frame to its radio UART. The Inner counts received summaries and infers missing summaries from gaps in that counter, starting at the first observed summary and resetting when the Outer boot ID changes or when the Inner restarts. The percentage covers routine Outer-to-Inner telemetry. Alert retries and skipped sends do not enter this calculation. During a total outage the last counters stop changing and the dashboard marks the record stale.

For packet RSSI, first enable the appended RSSI byte on the **Inner E220** by setting bit 7 of register `0x05`, preserving its other bits and settings. Then add `-D EEWS_E220_PACKET_RSSI=1` to that Inner PlatformIO environment and flash it to match. The default builds expect RSSI off, matching the existing radio configuration. Leave the Outer radio configuration as it is. Keep the E220 sub-packet length larger than a complete radio frame and verify the appended byte on the bench before field use. The firmware reports the last received packet's RSSI in dBm when available.

See the standalone `IEEWS-Gateway` repository README for JSONL examples, parser limits, API schema, setup and queue behavior. Actual end-to-end hardware communication still needs physical wiring and bench validation.
