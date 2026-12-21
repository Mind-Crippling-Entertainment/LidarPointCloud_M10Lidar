/*
 * ESP32 DevKit v1 Wi-Fi Access Point Bridge for LeiShen M10 LiDAR + Bosch BNO055 IMU
 *
 * Network Configuration:
 *   - Wi-Fi Mode : Access Point (SoftAP)
 *   - SSID       : ESP32-M10-LIDAR
 *   - Password   : lidar1234
 *   - ESP32 IP   : 10.10.1.1 / 255.255.255.0 (DHCP starts at 10.10.1.2)
 *   - Target IP  : 10.10.1.2 (UDP port 5000)
 *
 * Hardware Wiring (DOIT ESP32 DEVKIT V1):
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
 *
 * UDP Packet Wire Format (Little-Endian, 8-byte header + payload):
 *   Byte 0..1 : Magic 0x4D 0x31 ("M1")
 *   Byte 2    : Type  0x01 = Raw M10 LiDAR UART bytes
 *                     0x02 = BNO055 Quaternion + Calibration (20 bytes)
 *                     0x03 = ESP32 Heartbeat / Telemetry (16 bytes)
 *   Byte 3    : Flags (0x00)
 *   Byte 4..5 : Sequence number (uint16_t LE)
 *   Byte 6..7 : Payload length in bytes (uint16_t LE)
 *   Byte 8..  : Payload
 */

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>
#include <utility/imumaths.h>
#include <cstring>
#include <cmath>

namespace {

// ---- Wi-Fi Access Point & UDP Target Configuration ----
const char* kWifiSsid = "ESP32-M10-LIDAR";
const char* kWifiPassword = "lidar1234"; // Minimum 8 characters for WPA2
const int kWifiChannel = 6;
const int kWifiMaxClients = 4;

const IPAddress kApIp(10, 10, 1, 1);
const IPAddress kApGateway(10, 10, 1, 1);
const IPAddress kApSubnet(255, 255, 255, 0);

const IPAddress kDestIp(10, 10, 1, 2);
const uint16_t kDestUdpPort = 5000;

// ---- Hardware Pin & Peripheral Configuration ----
const int kLidarRxPin = 16;   // UART2 RX2 <- M10 TX
const int kLidarTxPin = 17;   // UART2 TX2 -> M10 RX
const uint32_t kLidarBaud = 460800;
const size_t kLidarUartRxBuffer = 4096;

const int kI2cSdaPin = 21;
const int kI2cSclPin = 22;
const uint32_t kI2cClockHz = 100000; // 100 kHz for reliable BNO055 clock stretching
const uint16_t kI2cTimeoutMs = 50;

const int kStatusLedPin = 2;  // Onboard blue LED on DOIT ESP32 DevKit v1

// ---- Protocol Framing Constants ----
const uint8_t kFrameMagic0 = 0x4D; // 'M'
const uint8_t kFrameMagic1 = 0x31; // '1'
const uint8_t kTypeLidarRaw = 0x01;
const uint8_t kTypeImuQuat = 0x02;
const uint8_t kTypeHeartbeat = 0x03;
const size_t kFrameHeaderSize = 8;

const size_t kLidarMaxChunkBytes = 920; // 10 x 92-byte M10 frames; well under 1472-byte MTU
const size_t kLidarFlushThreshold = 512;
const uint32_t kLidarFlushIntervalMs = 5;

const uint32_t kImuIntervalMs = 10;        // 100 Hz BNO055 quaternion stream
const uint32_t kBnoRetryIntervalMs = 3000; // Retry BNO055 init if not present at boot
const uint32_t kHeartbeatIntervalMs = 1000;

// ---- Global State ----
WiFiUDP g_udp;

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
uint32_t g_udp_tx_errors = 0;

uint32_t g_last_imu_ms = 0;
uint32_t g_last_bno_retry_ms = 0;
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
    dst[3] = 0x00; // flags
    writeLe16(dst + 4, seq);
    writeLe16(dst + 6, payload_len);
}

bool sendUdpBuffer(const uint8_t* data, size_t len) {
    if (WiFi.softAPgetStationNum() == 0) {
        return false;
    }
    if (!g_udp.beginPacket(kDestIp, kDestUdpPort)) {
        ++g_udp_tx_errors;
        return false;
    }
    const size_t written = g_udp.write(data, len);
    if (!g_udp.endPacket() || written != len) {
        ++g_udp_tx_errors;
        return false;
    }
    return true;
}

bool tryInitBno055() {
    if (g_bno_primary.begin(OPERATION_MODE_NDOF)) {
        g_bno = &g_bno_primary;
        delay(100);
        g_bno->setExtCrystalUse(true);
        Serial.println("[BNO055] Initialized at I2C 0x28 (NDOF mode)");
        return true;
    }
    if (g_bno_secondary.begin(OPERATION_MODE_NDOF)) {
        g_bno = &g_bno_secondary;
        delay(100);
        g_bno->setExtCrystalUse(true);
        Serial.println("[BNO055] Initialized at I2C 0x29 (NDOF mode)");
        return true;
    }
    g_bno = nullptr;
    return false;
}

void setupWifiAccessPoint() {
    WiFi.persistent(false);
    WiFi.mode(WIFI_AP);
    WiFi.setSleep(false);

    const bool ap_started = WiFi.softAP(
        kWifiSsid,
        kWifiPassword,
        kWifiChannel,
        /*ssid_hidden=*/false,
        kWifiMaxClients);

    delay(100);

    const bool cfg_ok = WiFi.softAPConfig(kApIp, kApGateway, kApSubnet);

    Serial.println("==========================================");
    Serial.println("  ESP32 M10 LiDAR + BNO055 Wi-Fi Bridge");
    Serial.println("==========================================");
    Serial.printf("SoftAP start   : %s\n", ap_started ? "OK" : "FAILED");
    Serial.printf("SoftAP config  : %s\n", cfg_ok ? "OK" : "FAILED");
    Serial.printf("Wi-Fi SSID     : %s\n", kWifiSsid);
    Serial.printf("Wi-Fi Password : %s\n", kWifiPassword);
    Serial.printf("ESP32 AP IP    : %s\n", WiFi.softAPIP().toString().c_str());
    Serial.printf("UDP Target     : %s:%u\n", kDestIp.toString().c_str(), kDestUdpPort);
    Serial.println("==========================================");

    g_udp.begin(kDestUdpPort);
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

    if (sendUdpBuffer(g_lidar_pkt_buf, kFrameHeaderSize + g_lidar_payload_len)) {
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
            if (!tryInitBno055()) {
                Serial.println("[BNO055] Not detected on I2C (0x28/0x29). Retrying in 3s...");
            }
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

    if (sendUdpBuffer(pkt, sizeof(pkt))) {
        ++g_total_imu_pkts_tx;
    }
}

void serviceHeartbeatAndLed(uint32_t now_ms) {
    const uint8_t stations = WiFi.softAPgetStationNum();

    // LED indicator: solid ON when a client is connected, slow blink while waiting
    if (stations > 0) {
        if (!g_led_state) {
            g_led_state = true;
            digitalWrite(kStatusLedPin, HIGH);
        }
    } else if (now_ms - g_last_led_toggle_ms >= 500) {
        g_last_led_toggle_ms = now_ms;
        g_led_state = !g_led_state;
        digitalWrite(kStatusLedPin, g_led_state ? HIGH : LOW);
    }

    if (now_ms - g_last_heartbeat_ms < kHeartbeatIntervalMs) {
        return;
    }
    g_last_heartbeat_ms = now_ms;

    const bool lidar_active = (g_last_lidar_rx_ms != 0) && ((now_ms - g_last_lidar_rx_ms) < 2000);

    uint8_t hb[kFrameHeaderSize + 16];
    writeFrameHeader(hb, kTypeHeartbeat, g_seq_heartbeat++, 16);
    hb[8] = (g_bno != nullptr) ? 1 : 0;
    hb[9] = lidar_active ? 1 : 0;
    hb[10] = stations;
    hb[11] = 0;
    writeLe32(hb + 12, now_ms);
    writeLe32(hb + 16, g_total_lidar_bytes_tx);
    writeLe32(hb + 20, g_total_imu_pkts_tx);

    sendUdpBuffer(hb, sizeof(hb));

    Serial.printf(
        "[STATUS] AP=%s Clients=%u LiDAR=%s (%lu B TX) BNO055=%s (%lu pkts TX) UdpErr=%lu\n",
        WiFi.softAPIP().toString().c_str(),
        static_cast<unsigned>(stations),
        lidar_active ? "ACTIVE" : "IDLE",
        static_cast<unsigned long>(g_total_lidar_bytes_tx),
        (g_bno != nullptr) ? "OK" : "MISSING",
        static_cast<unsigned long>(g_total_imu_pkts_tx),
        static_cast<unsigned long>(g_udp_tx_errors));
}

} // namespace

void setup() {
    pinMode(kStatusLedPin, OUTPUT);
    digitalWrite(kStatusLedPin, LOW);

    Serial.begin(115200);
    delay(200);

    // Initialize M10 LiDAR UART2 with large RX ring buffer for 460800 bps burst tolerance
    Serial2.setRxBufferSize(kLidarUartRxBuffer);
    Serial2.begin(kLidarBaud, SERIAL_8N1, kLidarRxPin, kLidarTxPin);
    Serial.printf("[M10] UART2 initialized on RX=GPIO%d TX=GPIO%d @ %lu bps\n",
                  kLidarRxPin, kLidarTxPin, static_cast<unsigned long>(kLidarBaud));

    // Initialize BNO055 over I2C (100 kHz + generous timeout for clock stretching)
    Wire.begin(kI2cSdaPin, kI2cSclPin);
    Wire.setClock(kI2cClockHz);
    Wire.setTimeOut(kI2cTimeoutMs);
    if (!tryInitBno055()) {
        Serial.println("[BNO055] Warning: Not detected on I2C (SDA=21, SCL=22). Will keep retrying.");
    }

    // Start Wi-Fi SoftAP (10.10.1.1) and UDP sender targeting 10.10.1.2:5000
    setupWifiAccessPoint();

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
