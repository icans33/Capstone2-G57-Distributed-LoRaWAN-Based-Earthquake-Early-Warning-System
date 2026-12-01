#include <Arduino.h>

HardwareSerial E220(2);

#define E220_RX 16
#define E220_TX 17
#define E220_M0 4
#define E220_M1 5
#define E220_AUX 18

bool waitReady(uint32_t timeout = 3000) {
    uint32_t start = millis();
    while (digitalRead(E220_AUX) == LOW) {
        if (millis() - start > timeout) return false;
        delay(1);
    }
    delay(20);
    return true;
}

void enterConfigMode() {
    digitalWrite(E220_M0, HIGH);
    digitalWrite(E220_M1, HIGH);
    delay(50);
    waitReady();
}

void enterNormalMode() {
    digitalWrite(E220_M0, LOW);
    digitalWrite(E220_M1, LOW);
    delay(50);
    waitReady();
}

// Standalone maintenance sketch. Boot only reads the current setting.
bool reg3(bool write, uint8_t& value) {
    uint8_t cmd[] = {uint8_t(write ? 0xC0 : 0xC1), 0x05, 0x01, value};
    uint8_t reply[4];
    if (!waitReady()) return false;
    while (E220.available()) E220.read();
    E220.write(cmd, write ? 4 : 3);
    if (E220.readBytes(reply, 4) != 4 || reply[0] != 0xC1 ||
        reply[1] != 5 || reply[2] != 1 || (write && reply[3] != value)) return false;
    value = reply[3];
    return true;
}
void inspect(char command) {
    enterConfigMode();
    uint8_t value = 0;
    bool ok = reg3(false, value);
    if (ok) Serial.printf("REG3 before: %02X\n", value);
    if (ok && (command == '+' || command == '-')) {
        uint8_t target = command == '+' ? value | 0x80 : value & 0x7F;
        ok = (target == value || reg3(true, target)) && reg3(false, value) && value == target;
    }
    if (ok) Serial.printf("REG3 verified: %02X, EEWS_E220_PACKET_RSSI=%u\n", value, value >> 7);
    else Serial.println("REG3 transaction failed; verify configuration before operation");
    enterNormalMode();
}
void setup() {
    Serial.begin(115200);
    pinMode(E220_M0, OUTPUT); pinMode(E220_M1, OUTPUT); pinMode(E220_AUX, INPUT);
    E220.begin(9600, SERIAL_8N1, E220_RX, E220_TX);
    inspect('?');
}
void loop() {
    const int c = Serial.read();
    if (c == '?' || c == '+' || c == '-') inspect(c);
}
