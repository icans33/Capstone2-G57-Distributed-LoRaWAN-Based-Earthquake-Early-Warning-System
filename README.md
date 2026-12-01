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

- Outer sensor readings are sampled locally; a versioned `TM` summary is sent over LoRa every five to six seconds when RF transmission is enabled. Event packets keep their existing priority. Confirm E220 airtime and local RF requirements before enabling transmission.
- TM carries node ID, sequence, uptime, raw X/Y/Z in mg, horizontal peak proxy in mg, STA/LTA ×100, battery mV and sensor validity. The Inner Node de-duplicates using the existing LoRa sequence handling.
- The Inner UART stream carries its own status plus each newly received Outer summary as JSONL version 1. Fields include axis values and PGA in g, STA/LTA, battery estimate, sensor/radio state, local alert/pending state and commanded output states. Hardware feedback is not measured.
- `seismic: null` represents unavailable sensor data. Do not interpret it as zero motion or safe/normal.
- `EEWS_ENABLE_AUDIO` is disabled in the PlatformIO environment. GPIO25 stays unused for audio for this build; no audio command is reported as active.
- Battery voltage is the firmware's ADC estimate.

### LoRa link health

Flash the updated Inner firmware before the Outer firmware. The Inner accepts both the old and extended TM format. The extension adds a telemetry-only counter that advances after the Outer hands a complete frame to its radio UART. The Inner counts received summaries and infers missing summaries from gaps in that counter, starting at the first observed summary and resetting when the Outer boot ID changes or when the Inner restarts. The percentage covers routine Outer-to-Inner telemetry. Alert retries and skipped sends do not enter this calculation. During a total outage the last counters stop changing and the dashboard marks the record stale.

For packet RSSI, first enable the appended RSSI byte on the **Inner E220** by setting bit 7 of register `0x05`, preserving its other bits and settings. Then add `-D EEWS_E220_PACKET_RSSI=1` to that Inner PlatformIO environment and flash it to match. The default builds expect RSSI off, matching the existing radio configuration. Leave the Outer radio configuration as it is. Keep the E220 sub-packet length larger than a complete radio frame and verify the appended byte on the bench before field use. The firmware reports the last received packet's RSSI in dBm when available.

See the standalone `IEEWS-Gateway` repository README for JSONL examples, parser limits, API schema, setup and queue behavior. Actual end-to-end hardware communication still needs physical wiring and bench validation.


### LoRa connection and range checks

The operational firmware starts the E220 directly in transparent normal mode. It does
not switch modes to probe registers at startup. Each complete message still uses the
existing EEWS1 CRC and node IDs. The Inner receives periodic Outer telemetry. Normal
operation has no pairing handshake.

AUX and UART congestion defer transmission. Outer telemetry starts at different times
for node IDs 101 and 102, then transmits every 5–6 seconds to reduce repeated RF overlap.
The first alarm attempt remains immediate when the radio is available. Subsequent copies
use 1.1–1.5 second spacing to reduce repeated collisions between two Outer alarms.
The same frame and sequence are reused for each copy.

For an offline maintenance inspection, use the read-only sketch in
`Doc/LoRa_Config.cpp` on a spare controller or during a service interval. The console
shows REG0, REG1, channel and REG3 and repeats the read with `?`. Restore the operational
firmware before service. Confirm matching air rate and channel at both ends, normal
transparent operation, and that the Inner packet-RSSI build flag matches its module.
When packet RSSI is enabled, select a subpacket size of at least 128 bytes for the
existing text protocol. The sketch intentionally leaves the installed radio settings
intact.

The reference configuration already used **2.4 kbps**, the E220-900T30D's documented
minimum, and **30 dBm**. Verify the installed radio settings because the firmware does
not program them. If both radios are configured above 2.4 kbps, a paired maintenance
test at 2.4 kbps may improve sensitivity. Use the authorized channel and power setting.
Firmware scheduling and UART recovery can improve delivery when packets collide or
framing drops them. They do not raise the radio's sensitivity or link budget.
[Ebyte E220-900T30D manual, sections 2.2, 5.6 and 7.2](https://electronilab.co/wp-content/uploads/2023/01/E220-900T30D_UserManual_EN_v1.0-1.pdf)

At short range, first verify advancing Outer telemetry on the Inner console and the
dashboard, then test a controlled vibration and the expected alert confirmation mode.
For distance testing, measure normal telemetry delivery over the same route and interval
with identical radio settings, antennas and mounting. Record transmitted and received
frame counts and capture the Inner `radio_bad` counter. Repeat around and beyond the
previous 600 m point using the same test duration. Compare alarm delivery and the
`HEALTH` sample-count rate with the baseline. Record the measured distance that meets
your required delivery threshold.
