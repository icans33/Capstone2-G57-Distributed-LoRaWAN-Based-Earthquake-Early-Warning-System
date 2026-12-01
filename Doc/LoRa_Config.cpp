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

bool writePermanentConfig(
    uint8_t addh,
    uint8_t addl,
    uint8_t reg0,
    uint8_t reg1,
    uint8_t reg2,
    uint8_t reg3,
    uint8_t cryptH,
    uint8_t cryptL
) {
    uint8_t cmd[] = {
        0xC0, 0x00, 0x08,
        addh, addl, reg0, reg1, reg2, reg3, cryptH, cryptL
    };

    while (E220.available()) E220.read();

    E220.write(cmd, sizeof(cmd));
    E220.flush();

    uint32_t start = millis();
    uint8_t resp[11];
    int idx = 0;

    while (millis() - start < 2000 && idx < 11) {
        while (E220.available() && idx < 11) {
            resp[idx++] = E220.read();
        }
    }

    Serial.print("Write response: ");
    for (int i = 0; i < idx; i++) {
        Serial.printf("%02X ", resp[i]);
    }
    Serial.println();

    if (idx != sizeof(cmd)) return false;

    if (resp[0] != 0xC1 ||
        resp[1] != 0x00 ||
        resp[2] != 0x08) {
        return false;
    }

    for (int i = 3; i < sizeof(cmd); i++) {
        if (resp[i] != cmd[i]) {
            return false;
        }
    }

    return true;
}

void setup() {
    Serial.begin(115200);
    delay(1000);

    pinMode(E220_M0, OUTPUT);
    pinMode(E220_M1, OUTPUT);
    pinMode(E220_AUX, INPUT);

    E220.begin(9600, SERIAL_8N1, E220_RX, E220_TX);

    enterConfigMode();

    bool ok = writePermanentConfig(
        0x00, 0x01,   // address = 0x0001
        0x62,         // 9600, 8N1, air rate 2.4k
        0x00,         // 200-byte packet, no RSSI noise, 30dBm
        0x12,         // channel
        0x03,         // transparent mode, LBT off, WOR cycle=3
        0x00, 0x00    // encryption key
    );

    if (ok) {
        Serial.println("Config write success.");
    } else {
        Serial.println("Config write failed.");
    }

    enterNormalMode();
    Serial.println("Entered normal mode.");
}

void loop() {
}