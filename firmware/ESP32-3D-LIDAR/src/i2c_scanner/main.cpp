#include <Arduino.h>

static const int kSda = 21;
static const int kScl = 22;
static const int kHalfUs = 40; // ~12 kHz, very gentle for BNO055

static void sdaLow()  { pinMode(kSda, OUTPUT); digitalWrite(kSda, LOW); }
static void sdaHigh() { pinMode(kSda, INPUT_PULLUP); }
static void sclLow()  { pinMode(kScl, OUTPUT); digitalWrite(kScl, LOW); }
static void sclHigh() {
    pinMode(kScl, INPUT_PULLUP);
    // Wait for BNO055 clock stretching (up to 20 ms)
    const uint32_t t0 = micros();
    while (digitalRead(kScl) == LOW && (micros() - t0) < 20000) {
    }
}

static void i2cStart() {
    sdaHigh(); sclHigh(); delayMicroseconds(kHalfUs);
    sdaLow();  delayMicroseconds(kHalfUs);
    sclLow();  delayMicroseconds(kHalfUs);
}

static void i2cStop() {
    sdaLow();  delayMicroseconds(kHalfUs);
    sclHigh(); delayMicroseconds(kHalfUs);
    sdaHigh(); delayMicroseconds(kHalfUs);
}

static bool i2cWriteByte(uint8_t b) {
    for (int i = 7; i >= 0; --i) {
        if (b & (1 << i)) sdaHigh(); else sdaLow();
        delayMicroseconds(kHalfUs);
        sclHigh();
        delayMicroseconds(kHalfUs);
        sclLow();
    }
    // ACK bit
    sdaHigh();
    delayMicroseconds(kHalfUs);
    sclHigh();
    delayMicroseconds(kHalfUs);
    const bool ack = (digitalRead(kSda) == LOW);
    sclLow();
    delayMicroseconds(kHalfUs);
    return ack;
}

static uint8_t i2cReadByte(bool send_ack) {
    uint8_t b = 0;
    sdaHigh();
    for (int i = 7; i >= 0; --i) {
        delayMicroseconds(kHalfUs);
        sclHigh();
        if (digitalRead(kSda)) b |= (1 << i);
        delayMicroseconds(kHalfUs);
        sclLow();
    }
    if (send_ack) sdaLow(); else sdaHigh();
    delayMicroseconds(kHalfUs);
    sclHigh();
    delayMicroseconds(kHalfUs);
    sclLow();
    sdaHigh();
    return b;
}

static void busRecover() {
    sdaHigh();
    for (int i = 0; i < 16; ++i) {
        sclLow();  delayMicroseconds(kHalfUs);
        sclHigh(); delayMicroseconds(kHalfUs);
    }
    i2cStop();
}

void setup() {
    Serial.begin(115200);
    delay(700);
    busRecover();
    Serial.println();
    Serial.println("=== Bit-Banged Software I2C Test (GPIO21=SDA, GPIO22=SCL) ===");
}

void loop() {
    Serial.printf("Idle: SDA=%d SCL=%d | Scanning 0x08..0x77: ",
                  digitalRead(kSda), digitalRead(kScl));
    int found = 0;
    for (uint8_t addr = 0x08; addr <= 0x77; ++addr) {
        i2cStart();
        const bool ack = i2cWriteByte(static_cast<uint8_t>(addr << 1));
        i2cStop();
        if (ack) {
            Serial.printf("0x%02X ", addr);
            ++found;
        }
    }
    if (found == 0) {
        Serial.print("none");
    }
    Serial.println();

    // Try reading BNO055 CHIP_ID (reg 0x00, expect 0xA0) at 0x28 and 0x29
    for (uint8_t addr : {uint8_t(0x28), uint8_t(0x29)}) {
        i2cStart();
        bool a1 = i2cWriteByte(static_cast<uint8_t>(addr << 1));
        bool a2 = a1 && i2cWriteByte(0x00);
        i2cStart(); // repeated start
        bool a3 = a2 && i2cWriteByte(static_cast<uint8_t>((addr << 1) | 1));
        uint8_t val = a3 ? i2cReadByte(false) : 0xFF;
        i2cStop();
        if (a1) {
            Serial.printf("  0x%02X: ack_w=%d ack_reg=%d ack_r=%d CHIP_ID=0x%02X\n",
                          addr, a1, a2, a3, val);
        }
    }

    delay(2000);
}
