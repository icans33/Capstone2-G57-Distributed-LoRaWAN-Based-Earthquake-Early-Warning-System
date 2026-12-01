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

void enterNormalMode() {
    digitalWrite(E220_M0, LOW);
    digitalWrite(E220_M1, LOW);
    delay(50);
    waitReady();
}

// Standalone maintenance sketch. Read only. Never deploy as node firmware.
void inspect() {
    digitalWrite(E220_M0, HIGH);
    digitalWrite(E220_M1, HIGH);
    delay(50);
    if (waitReady()) {
        while (E220.available()) E220.read();
        // REG0 through REG3. Exclude addressing and encryption registers.
        const uint8_t request[] = {0xC1, 0x02, 0x04};
        uint8_t response[7];
        E220.write(request, sizeof(request));
        if (E220.readBytes(response, sizeof(response)) == sizeof(response) &&
            memcmp(response, request, sizeof(request)) == 0) {
            Serial.printf("REG0=%02X REG1=%02X CH=%02X REG3=%02X\n",
                          response[3], response[4], response[5], response[6]);
        } else {
            Serial.println("Configuration readback failed");
        }
    } else {
        Serial.println("AUX stayed busy entering configuration mode");
    }
    enterNormalMode();
}

void setup() {
    Serial.begin(115200);
    pinMode(E220_M0, OUTPUT);
    pinMode(E220_M1, OUTPUT);
    pinMode(E220_AUX, INPUT);
    E220.begin(9600, SERIAL_8N1, E220_RX, E220_TX);
    inspect();
}

void loop() {
    if (Serial.read() == '?') inspect();
}
