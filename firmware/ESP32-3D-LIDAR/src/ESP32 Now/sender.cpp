/*
 * ESP32 DevKit v1 ESP-NOW SENDER for LeiShen M10 LiDAR + Bosch BNO055 IMU
 *
 * Reads the M10 LiDAR over UART2 (460800 bps) and the BNO055 over I2C (100 Hz NDOF)
 * and transmits both streams wirelessly via ESP-NOW to the Receiver ESP32.
 *
 * Setup:
 *   1. Flash receiver.cpp to your Receiver ESP32 first and open Serial Monitor (460800 bps)
 *      to copy its STA MAC address (printed on boot, e.g. "24:6F:28:AB:CD:EF").
 *   2. Paste that MAC address into RECEIVER_MAC_STR below (or leave "FF:FF:FF:FF:FF:FF"
 *      to broadcast to any ESP-NOW receiver on the same channel).
 *   3. Flash sender.cpp to this Sender ESP32 (PlatformIO env: espnow-sender).
 *
 * Hardware Wiring (DOIT ESP32 DEVKIT V1 - Sender):
 *   LeiShen M10 LiDAR (460800 bps, 8N1, 3.3V TTL UART):
 *     M10 TX   -> ESP32 GPIO 16 (RX2)
 *     M10 RX   -> ESP32 GPIO 17 (TX2)   [optional]
 *     M10 GND  -> ESP32 GND
 *     M10 5V   -> External 5V power supply (share GND with ESP32)
 *
 *   Bosch BNO055 9-DOF IMU (I2C, PS0=GND, PS1=GND):
 *     BNO055 VIN -> ESP32 3V3
 *     BNO055 GND -> ESP32 GND
 *     BNO055 SDA -> ESP32 GPIO 21
 *     BNO055 SCL -> ESP32 GPIO 22
 */

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_idf_version.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>
#include <cstdio>
#include <cstring>
#include <cmath>

// ============================================================================
// EASY MAC ADDRESS CONFIGURATION
// Paste your RECEIVER ESP32's MAC address here (format "AA:BB:CC:DD:EE:FF").
// Leave as "FF:FF:FF:FF:FF:FF" to broadcast to any receiver on ESPNOW_CHANNEL.
// ============================================================================
static const char* RECEIVER_MAC_STR = "20:50:0D:E6:DD:30";
static const uint8_t ESPNOW_CHANNEL = 1; // Must match receiver.cpp (1..13)

// ESP-NOW v2 (large packets, up to 1470 bytes) needs ESP-IDF >= 5.4 / Arduino-ESP32 >= 3.2.
// platformio.ini selects the pioarduino platform for the espnow-* environments.
#ifndef ESP_NOW_MAX_DATA_LEN_V2
#error "ESP-NOW v2 large packets unavailable in this core. Build the espnow-* envs with the pioarduino platform (see platformio.ini)."
#endif

namespace {

// ---- Hardware Pins & Peripherals ----
const int kLidarRxPin = 16;   // UART2 RX2 <- M10 TX
const int kLidarTxPin = 17;   // UART2 TX2 -> M10 RX
const uint32_t kLidarBaud = 460800;
const size_t kLidarUartRxBuffer = 4096;

const int kI2cSdaPin = 21;
const int kI2cSclPin = 22;
const uint32_t kI2cClockHz = 50000;  // 50 kHz avoids BNO055 clock-stretching timeouts on ESP32
const uint16_t kI2cTimeoutMs = 100;

const int kStatusLedPin = 2;  // Onboard blue LED on DOIT ESP32 DevKit v1

// ---- "M1" Wire Framing Constants (shared with receiver.cpp & desktop app) ----
const uint8_t kFrameMagic0 = 0x4D; // 'M'
const uint8_t kFrameMagic1 = 0x31; // '1'
const uint8_t kTypeLidarRaw = 0x01;
const uint8_t kTypeImuQuat = 0x02;
const uint8_t kTypeHeartbeat = 0x03;
const size_t kFrameHeaderSize = 8;

// ESP-NOW v2 max packet size is 1470 bytes -> 8-byte header + up to 1462-byte payload.
// Both ESP32s must run ESP-NOW v2 (a v1 receiver silently drops packets > 250 bytes).
const size_t kEspNowMaxLen = ESP_NOW_MAX_DATA_LEN_V2;
const size_t kLidarMaxChunkBytes = kEspNowMaxLen - kFrameHeaderSize;
const size_t kLidarFlushThreshold = 92 * 12; // 12 full 92-byte M10 frames (1104 B)
const uint32_t kLidarFlushIntervalMs = 15;   // bounds added latency when the stream is slow

const uint32_t kImuIntervalMs = 10;        // 100 Hz BNO055 quaternion stream
const uint32_t kBnoRetryIntervalMs = 3000;
const uint32_t kHeartbeatIntervalMs = 1000;

// ---- Global State ----
uint8_t g_receiver_mac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
bool g_espnow_ready = false;

Adafruit_BNO055 g_bno_primary(55, 0x28, &Wire);
Adafruit_BNO055 g_bno_secondary(56, 0x29, &Wire);
Adafruit_BNO055* g_bno = nullptr;

uint8_t g_lidar_pkt_buf[kFrameHeaderSize + kLidarMaxChunkBytes];
size_t g_lidar_payload_len = 0;
uint32_t g_lidar_chunk_start_ms = 0;
uint32_t g_last_lidar_rx_ms = 0;

uint16_t g_seq_lidar = 0;
uint16_t g_seq_imu = 0;
uint16_t g_seq_heartbeat = 0;

uint32_t g_total_lidar_bytes_tx = 0;
uint32_t g_total_imu_pkts_tx = 0;
uint32_t g_send_queue_errors = 0;
volatile uint32_t g_tx_ack_ok = 0;
volatile uint32_t g_tx_ack_fail = 0;

uint32_t g_last_imu_ms = 0;
uint32_t g_last_bno_retry_ms = 0;
uint32_t g_bno_retry_count = 0;
uint32_t g_last_heartbeat_ms = 0;
uint32_t g_last_led_toggle_ms = 0;
bool g_led_state = false;

inline void writeLe16(uint8_t* dst, uint16_t value) {
    dst[0] = static_cast<uint8_t>(value & 0xFF);
    dst[1] = static_cast<uint8_t>((value >> 8) & 0xFF);
}

inline void writeLe32(uint8_t* dst, uint32_t value) {
    dst[0] = static_cast<uint8_t>(value & 0xFF);
    dst[1] = static_cast<uint8_t>((value >> 8) & 0xFF);
    dst[2] = static_cast<uint8_t>((value >> 16) & 0xFF);
    dst[3] = static_cast<uint8_t>((value >> 24) & 0xFF);
}

inline void writeLeFloat(uint8_t* dst, float value) {
    uint32_t bits = 0;
    std::memcpy(&bits, &value, sizeof(bits));
    writeLe32(dst, bits);
}

void writeFrameHeader(uint8_t* dst, uint8_t type, uint16_t seq, uint16_t payload_len) {
    dst[0] = kFrameMagic0;
    dst[1] = kFrameMagic1;
    dst[2] = type;
    dst[3] = 0x00;
    writeLe16(dst + 4, seq);
    writeLe16(dst + 6, payload_len);
}

bool parseMacString(const char* mac_str, uint8_t out_mac[6]) {
    if (mac_str == nullptr) {
        return false;
    }
    unsigned int b[6] = {};
    int parsed = std::sscanf(
        mac_str, "%x:%x:%x:%x:%x:%x",
        &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]);
    if (parsed != 6) {
        parsed = std::sscanf(
            mac_str, "%x-%x-%x-%x-%x-%x",
            &b[0], &b[1], &b[2], &b[3], &b[4], &b[5]);
    }
    if (parsed != 6) {
        return false;
    }
    for (int i = 0; i < 6; ++i) {
        if (b[i] > 0xFF) {
            return false;
        }
        out_mac[i] = static_cast<uint8_t>(b[i]);
    }
    return true;
}

// First argument differs between IDF versions (MAC pointer vs. tx-info struct pointer);
// it is unused, so accept a generic pointer and cast when registering.
void onEspNowSend(const void* /*mac_or_tx_info*/, esp_now_send_status_t status) {
    if (status == ESP_NOW_SEND_SUCCESS) {
        g_tx_ack_ok = g_tx_ack_ok + 1;
    } else {
        g_tx_ack_fail = g_tx_ack_fail + 1;
    }
}

bool sendEspNowPacket(const uint8_t* data, size_t len) {
    if (!g_espnow_ready || len == 0 || len > kEspNowMaxLen) {
        return false;
    }

    esp_err_t res = esp_now_send(g_receiver_mac, data, len);
    if (res == ESP_ERR_ESPNOW_NO_MEM) {
        // Brief back-off if the ESP-NOW TX queue is momentarily full
        delayMicroseconds(500);
        res = esp_now_send(g_receiver_mac, data, len);
    }
    if (res != ESP_OK) {
        ++g_send_queue_errors;
        return false;
    }
    return true;
}

bool setupEspNow() {
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    WiFi.setSleep(false);

    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
    esp_wifi_set_promiscuous(false);

    if (!parseMacString(RECEIVER_MAC_STR, g_receiver_mac)) {
        Serial.printf("[ESP-NOW] Invalid RECEIVER_MAC_STR '%s'; falling back to broadcast.\n",
                      RECEIVER_MAC_STR);
        std::memset(g_receiver_mac, 0xFF, sizeof(g_receiver_mac));
    }

    if (esp_now_init() != ESP_OK) {
        Serial.println("[ESP-NOW] ERROR: esp_now_init() failed!");
        return false;
    }

    esp_now_register_send_cb(reinterpret_cast<esp_now_send_cb_t>(onEspNowSend));

    uint32_t espnow_version = 0;
    if (esp_now_get_version(&espnow_version) != ESP_OK || espnow_version < 2) {
        Serial.printf("[ESP-NOW] WARNING: ESP-NOW v%lu active; v2 large packets unavailable!\n",
                      static_cast<unsigned long>(espnow_version));
    }

    esp_now_peer_info_t peer_info;
    std::memset(&peer_info, 0, sizeof(peer_info));
    std::memcpy(peer_info.peer_addr, g_receiver_mac, 6);
    peer_info.channel = ESPNOW_CHANNEL;
    peer_info.encrypt = false;

    if (esp_now_add_peer(&peer_info) != ESP_OK) {
        Serial.println("[ESP-NOW] ERROR: esp_now_add_peer() failed!");
        return false;
    }

    Serial.println("==========================================");
    Serial.println("  ESP32 M10 LiDAR + BNO055 ESP-NOW SENDER");
    Serial.println("==========================================");
    Serial.printf("This Sender MAC : %s\n", WiFi.macAddress().c_str());
    Serial.printf("Receiver MAC    : %02X:%02X:%02X:%02X:%02X:%02X\n",
                  g_receiver_mac[0], g_receiver_mac[1], g_receiver_mac[2],
                  g_receiver_mac[3], g_receiver_mac[4], g_receiver_mac[5]);
    Serial.printf("Wi-Fi Channel   : %u\n", static_cast<unsigned>(ESPNOW_CHANNEL));
    Serial.printf("ESP-NOW version : v%lu (max packet %u bytes)\n",
                  static_cast<unsigned long>(espnow_version), static_cast<unsigned>(kEspNowMaxLen));
    Serial.println("==========================================");
    return true;
}

void initI2cBus() {
    Wire.end();
    delay(10);
    Wire.begin(kI2cSdaPin, kI2cSclPin, kI2cClockHz);
    Wire.setTimeOut(kI2cTimeoutMs);
}

uint8_t probeI2cAddress(uint8_t addr) {
    Wire.beginTransmission(addr);
    return Wire.endTransmission(true);
}

void logI2cScanDiagnostics(uint8_t err28, uint8_t err29) {
    Serial.printf("[BNO055] Retry #%lu: not detected on SDA=%d SCL=%d (0x28 err=%u, 0x29 err=%u). I2C scan:",
                  static_cast<unsigned long>(g_bno_retry_count),
                  kI2cSdaPin, kI2cSclPin,
                  static_cast<unsigned>(err28),
                  static_cast<unsigned>(err29));
    int found = 0;
    for (uint8_t addr = 0x08; addr <= 0x77; ++addr) {
        if (probeI2cAddress(addr) == 0) {
            Serial.printf(" 0x%02X", static_cast<unsigned>(addr));
            ++found;
        }
    }
    if (found == 0) {
        Serial.println(" none (check VIN=3V3, GND, SDA=21, SCL=22, PS0=GND, PS1=GND)");
    } else {
        Serial.println();
    }
}

bool tryInitBno055() {
    const uint8_t err28 = probeI2cAddress(0x28);
    if (err28 == 0 && g_bno_primary.begin(OPERATION_MODE_NDOF)) {
        g_bno = &g_bno_primary;
        delay(100);
        g_bno->setExtCrystalUse(true);
        Serial.println("[BNO055] Initialized at I2C 0x28 (NDOF mode)");
        return true;
    }

    const uint8_t err29 = probeI2cAddress(0x29);
    if (err29 == 0 && g_bno_secondary.begin(OPERATION_MODE_NDOF)) {
        g_bno = &g_bno_secondary;
        delay(100);
        g_bno->setExtCrystalUse(true);
        Serial.println("[BNO055] Initialized at I2C 0x29 (NDOF mode)");
        return true;
    }

    // Recover the ESP32 I2C peripheral if a clock-stretch timeout locked the bus
    if (err28 == 5 || err29 == 5) {
        initI2cBus();
    }

    ++g_bno_retry_count;
    logI2cScanDiagnostics(err28, err29);
    g_bno = nullptr;
    return false;
}

void flushLidarChunk() {
    if (g_lidar_payload_len == 0) {
        return;
    }

    writeFrameHeader(
        g_lidar_pkt_buf,
        kTypeLidarRaw,
        g_seq_lidar++,
        static_cast<uint16_t>(g_lidar_payload_len));

    if (sendEspNowPacket(g_lidar_pkt_buf, kFrameHeaderSize + g_lidar_payload_len)) {
        g_total_lidar_bytes_tx += static_cast<uint32_t>(g_lidar_payload_len);
    }

    g_lidar_payload_len = 0;
}

void serviceLidarUart(uint32_t now_ms) {
    int avail = Serial2.available();
    while (avail > 0) {
        if (g_lidar_payload_len == 0) {
            g_lidar_chunk_start_ms = now_ms;
        }

        const size_t space = kLidarMaxChunkBytes - g_lidar_payload_len;
        const size_t to_read = (static_cast<size_t>(avail) < space)
            ? static_cast<size_t>(avail)
            : space;

        const size_t got = Serial2.readBytes(
            g_lidar_pkt_buf + kFrameHeaderSize + g_lidar_payload_len,
            to_read);

        if (got > 0) {
            g_lidar_payload_len += got;
            g_last_lidar_rx_ms = now_ms;
        }

        if (g_lidar_payload_len >= kLidarFlushThreshold) {
            flushLidarChunk();
        }

        avail = Serial2.available();
    }

    if (g_lidar_payload_len > 0 && (now_ms - g_lidar_chunk_start_ms) >= kLidarFlushIntervalMs) {
        flushLidarChunk();
    }
}

void serviceBno055(uint32_t now_ms) {
    if (g_bno == nullptr) {
        if (now_ms - g_last_bno_retry_ms >= kBnoRetryIntervalMs) {
            g_last_bno_retry_ms = now_ms;
            tryInitBno055();
        }
        return;
    }

    if (now_ms - g_last_imu_ms < kImuIntervalMs) {
        return;
    }
    g_last_imu_ms = now_ms;

    const imu::Quaternion q = g_bno->getQuat();
    const double norm_sq = q.w() * q.w() + q.x() * q.x() + q.y() * q.y() + q.z() * q.z();
    if (norm_sq < 1e-4 || std::isnan(norm_sq)) {
        return;
    }

    uint8_t cal_sys = 0, cal_gyro = 0, cal_accel = 0, cal_mag = 0;
    g_bno->getCalibration(&cal_sys, &cal_gyro, &cal_accel, &cal_mag);

    uint8_t pkt[kFrameHeaderSize + 20];
    writeFrameHeader(pkt, kTypeImuQuat, g_seq_imu++, 20);
    writeLeFloat(pkt + 8, static_cast<float>(q.w()));
    writeLeFloat(pkt + 12, static_cast<float>(q.x()));
    writeLeFloat(pkt + 16, static_cast<float>(q.y()));
    writeLeFloat(pkt + 20, static_cast<float>(q.z()));
    pkt[24] = cal_sys;
    pkt[25] = cal_gyro;
    pkt[26] = cal_accel;
    pkt[27] = cal_mag;

    if (sendEspNowPacket(pkt, sizeof(pkt))) {
        ++g_total_imu_pkts_tx;
    }
}

void serviceHeartbeatAndLed(uint32_t now_ms) {
    const bool lidar_active = (g_last_lidar_rx_ms != 0) && ((now_ms - g_last_lidar_rx_ms) < 2000);

    // LED blinks fast when streaming LiDAR, slow when idle
    const uint32_t blink_ms = lidar_active ? 150 : 600;
    if (now_ms - g_last_led_toggle_ms >= blink_ms) {
        g_last_led_toggle_ms = now_ms;
        g_led_state = !g_led_state;
        digitalWrite(kStatusLedPin, g_led_state ? HIGH : LOW);
    }

    if (now_ms - g_last_heartbeat_ms < kHeartbeatIntervalMs) {
        return;
    }
    g_last_heartbeat_ms = now_ms;

    uint8_t hb[kFrameHeaderSize + 16];
    writeFrameHeader(hb, kTypeHeartbeat, g_seq_heartbeat++, 16);
    hb[8] = (g_bno != nullptr) ? 1 : 0;
    hb[9] = lidar_active ? 1 : 0;
    hb[10] = 1; // link/peer active marker
    hb[11] = 0;
    writeLe32(hb + 12, now_ms);
    writeLe32(hb + 16, g_total_lidar_bytes_tx);
    writeLe32(hb + 20, g_total_imu_pkts_tx);

    sendEspNowPacket(hb, sizeof(hb));

    Serial.printf(
        "[SENDER] LiDAR=%s (%lu B TX) BNO055=%s (%lu pkts TX) AckOK=%lu AckFail=%lu QErr=%lu\n",
        lidar_active ? "ACTIVE" : "IDLE",
        static_cast<unsigned long>(g_total_lidar_bytes_tx),
        (g_bno != nullptr) ? "OK" : "MISSING",
        static_cast<unsigned long>(g_total_imu_pkts_tx),
        static_cast<unsigned long>(g_tx_ack_ok),
        static_cast<unsigned long>(g_tx_ack_fail),
        static_cast<unsigned long>(g_send_queue_errors));
}

} // namespace

void setup() {
    pinMode(kStatusLedPin, OUTPUT);
    digitalWrite(kStatusLedPin, LOW);

    Serial.begin(115200);
    delay(200);

    // Initialize M10 LiDAR UART2 (460800 bps, 4 KB RX buffer)
    Serial2.setRxBufferSize(kLidarUartRxBuffer);
    Serial2.begin(kLidarBaud, SERIAL_8N1, kLidarRxPin, kLidarTxPin);
    Serial.printf("[M10] UART2 initialized on RX=GPIO%d TX=GPIO%d @ %lu bps\n",
                  kLidarRxPin, kLidarTxPin, static_cast<unsigned long>(kLidarBaud));

    // Initialize BNO055 over I2C (50 kHz + clock-stretch timeout; allow 700 ms for BNO055 POR)
    delay(500);
    initI2cBus();
    tryInitBno055();

    g_espnow_ready = setupEspNow();

    const uint32_t now_ms = millis();
    g_last_imu_ms = now_ms;
    g_last_bno_retry_ms = now_ms;
    g_last_heartbeat_ms = now_ms;
}

void loop() {
    const uint32_t now_ms = millis();
    serviceLidarUart(now_ms);
    serviceBno055(now_ms);
    serviceHeartbeatAndLed(now_ms);
}
