/*
 * ESP32 DevKit v1 ESP-NOW RECEIVER -> USB Serial Bridge for M10 LiDAR + BNO055 GUI App
 *
 * Receives framed M10 LiDAR + BNO055 IMU packets wirelessly over ESP-NOW from sender.cpp
 * and forwards them over USB Serial at 460800 bps directly to m10_lidar_viewer.
 *
 * Setup:
 *   1. Flash receiver.cpp to your Receiver ESP32 (PlatformIO env: espnow-receiver).
 *   2. Open Serial Monitor at 460800 bps briefly to read this board's MAC address
 *      (printed on boot, e.g. "# ESP-NOW Receiver MAC: 24:6F:28:AB:CD:EF"), then close
 *      Serial Monitor so the COM port is free for m10_lidar_viewer.
 *   3. Paste that MAC address into RECEIVER_MAC_STR in sender.cpp.
 *   4. Optionally paste your Sender ESP32's MAC into SENDER_MAC_STR below to accept
 *      packets only from that board (leave "FF:FF:FF:FF:FF:FF" to accept any sender).
 *   5. In m10_lidar_viewer, select this ESP32's COM port in "LiDAR Port" and click Connect
 *      (or run: m10_lidar_viewer --port COMx). Both M10 LiDAR and BNO055 IMU auto-connect!
 *
 * USB Serial Bridge Frame Format (460800 bps, 8N1):
 *   [0xAA, 0x55] + [M1 packet (8-byte header + payload)] + [CRC-8/SMBUS over M1 packet]
 */

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_idf_version.h>
#include <cstdio>
#include <cstring>

// ============================================================================
// EASY MAC ADDRESS CONFIGURATION
// Leave as "FF:FF:FF:FF:FF:FF" to accept data from ANY ESP-NOW sender,
// or paste your SENDER ESP32's MAC address here (format "AA:BB:CC:DD:EE:FF")
// to filter incoming packets to only that sender.
// ============================================================================
static const char* SENDER_MAC_STR = "58:2A:BD:D4:CC:74";
static const uint8_t ESPNOW_CHANNEL = 1; // Must match sender.cpp (1..13)

// ESP-NOW v2 (large packets, up to 1470 bytes) needs ESP-IDF >= 5.4 / Arduino-ESP32 >= 3.2.
// platformio.ini selects the pioarduino platform for the espnow-* environments.
#ifndef ESP_NOW_MAX_DATA_LEN_V2
#error "ESP-NOW v2 large packets unavailable in this core. Build the espnow-* envs with the pioarduino platform (see platformio.ini)."
#endif

namespace {

// ---- USB Serial & Hardware Constants ----
const uint32_t kUsbSerialBaud = 460800; // Matches m10_lidar_viewer default LiDAR baud rate
const size_t kUsbTxBufferSize = 8192;
const int kStatusLedPin = 2;            // Onboard blue LED on DOIT ESP32 DevKit v1

// ---- Bridge Serial Frame Constants (matches desktop app src/wifi_udp.cpp) ----
const uint8_t kSerialSync0 = 0xAA;
const uint8_t kSerialSync1 = 0x55;
const uint8_t kFrameMagic0 = 0x4D; // 'M'
const uint8_t kFrameMagic1 = 0x31; // '1'
const size_t kFrameHeaderSize = 8;
const size_t kMaxEspNowLen = ESP_NOW_MAX_DATA_LEN_V2; // 1470-byte ESP-NOW v2 packets

// Lock-free-style ring queue between Wi-Fi RX callback and loop() USB writer
const size_t kRxQueueSlots = 24; // 24 x ~1.5 KB = ~35 KB

struct RxSlot {
    uint16_t len;
    uint8_t data[kMaxEspNowLen];
};

RxSlot g_rx_queue[kRxQueueSlots];
volatile size_t g_q_head = 0;
volatile size_t g_q_tail = 0;
volatile uint32_t g_q_dropped = 0;
volatile uint32_t g_last_rx_ms = 0;

portMUX_TYPE g_queue_mux = portMUX_INITIALIZER_UNLOCKED;

uint8_t g_allowed_sender_mac[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
bool g_filter_by_sender_mac = false;

uint32_t g_last_led_toggle_ms = 0;
bool g_led_state = false;

uint8_t computeCrc8(const uint8_t* data, size_t len) {
    uint8_t crc = 0x00;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) {
            if (crc & 0x80) {
                crc = static_cast<uint8_t>((crc << 1) ^ 0x07);
            } else {
                crc = static_cast<uint8_t>(crc << 1);
            }
        }
    }
    return crc;
}

bool isBroadcastMac(const uint8_t mac[6]) {
    for (int i = 0; i < 6; ++i) {
        if (mac[i] != 0xFF) {
            return false;
        }
    }
    return true;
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

void enqueueReceivedPacket(const uint8_t* src_mac, const uint8_t* data, int len) {
    if (data == nullptr || len < static_cast<int>(kFrameHeaderSize) ||
        len > static_cast<int>(kMaxEspNowLen)) {
        return;
    }

    if (g_filter_by_sender_mac && src_mac != nullptr &&
        std::memcmp(src_mac, g_allowed_sender_mac, 6) != 0) {
        return;
    }

    // Only forward valid "M1" packets
    if (data[0] != kFrameMagic0 || data[1] != kFrameMagic1) {
        return;
    }

    portENTER_CRITICAL(&g_queue_mux);
    const size_t next_head = (g_q_head + 1) % kRxQueueSlots;
    if (next_head == g_q_tail) {
        g_q_dropped = g_q_dropped + 1;
    } else {
        g_rx_queue[g_q_head].len = static_cast<uint16_t>(len);
        std::memcpy(g_rx_queue[g_q_head].data, data, static_cast<size_t>(len));
        g_q_head = next_head;
        g_last_rx_ms = millis();
    }
    portEXIT_CRITICAL(&g_queue_mux);
}

#if defined(ESP_IDF_VERSION) && (ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 0, 0))
void onEspNowRecv(const esp_now_recv_info_t* recv_info, const uint8_t* data, int len) {
    const uint8_t* src_mac = (recv_info != nullptr) ? recv_info->src_addr : nullptr;
    enqueueReceivedPacket(src_mac, data, len);
}
#else
void onEspNowRecv(const uint8_t* mac_addr, const uint8_t* data, int len) {
    enqueueReceivedPacket(mac_addr, data, len);
}
#endif

bool setupEspNowReceiver() {
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    WiFi.setSleep(false);

    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
    esp_wifi_set_promiscuous(false);

    if (parseMacString(SENDER_MAC_STR, g_allowed_sender_mac) &&
        !isBroadcastMac(g_allowed_sender_mac)) {
        g_filter_by_sender_mac = true;
    } else {
        std::memset(g_allowed_sender_mac, 0xFF, sizeof(g_allowed_sender_mac));
        g_filter_by_sender_mac = false;
    }

    if (esp_now_init() != ESP_OK) {
        Serial.println("# ERROR: esp_now_init() failed!");
        return false;
    }

    esp_now_register_recv_cb(onEspNowRecv);

    uint32_t espnow_version = 0;
    if (esp_now_get_version(&espnow_version) != ESP_OK || espnow_version < 2) {
        Serial.printf("# WARNING: ESP-NOW v%lu active; v2 large packets unavailable!\r\n",
                      static_cast<unsigned long>(espnow_version));
    } else {
        Serial.printf("# ESP-NOW v%lu (max packet %u bytes)\r\n",
                      static_cast<unsigned long>(espnow_version),
                      static_cast<unsigned>(kMaxEspNowLen));
    }

    // Register specific sender MAC as a peer when configured
    if (g_filter_by_sender_mac) {
        esp_now_peer_info_t peer_info;
        std::memset(&peer_info, 0, sizeof(peer_info));
        std::memcpy(peer_info.peer_addr, g_allowed_sender_mac, 6);
        peer_info.channel = ESPNOW_CHANNEL;
        peer_info.encrypt = false;
        esp_now_add_peer(&peer_info);
    }

    // Print startup banner (harmless to m10_lidar_viewer sync parser; handy in Serial Monitor)
    Serial.printf("# ESP-NOW Receiver MAC: %s (Channel %u)\r\n",
                  WiFi.macAddress().c_str(),
                  static_cast<unsigned>(ESPNOW_CHANNEL));
    if (g_filter_by_sender_mac) {
        Serial.printf("# Filtering Sender MAC: %02X:%02X:%02X:%02X:%02X:%02X\r\n",
                      g_allowed_sender_mac[0], g_allowed_sender_mac[1], g_allowed_sender_mac[2],
                      g_allowed_sender_mac[3], g_allowed_sender_mac[4], g_allowed_sender_mac[5]);
    } else {
        Serial.println("# Accepting ESP-NOW packets from ANY sender (FF:FF:FF:FF:FF:FF)");
    }
    return true;
}

} // namespace

void setup() {
    pinMode(kStatusLedPin, OUTPUT);
    digitalWrite(kStatusLedPin, LOW);

    Serial.setTxBufferSize(kUsbTxBufferSize);
    Serial.begin(kUsbSerialBaud);
    delay(200);

    setupEspNowReceiver();
}

void loop() {
    // Drain all queued ESP-NOW packets and write framed records to USB Serial
    uint8_t tx_buf[2 + kMaxEspNowLen + 1];

    while (true) {
        uint16_t pkt_len = 0;

        portENTER_CRITICAL(&g_queue_mux);
        if (g_q_tail != g_q_head) {
            pkt_len = g_rx_queue[g_q_tail].len;
            std::memcpy(tx_buf + 2, g_rx_queue[g_q_tail].data, pkt_len);
            g_q_tail = (g_q_tail + 1) % kRxQueueSlots;
        }
        portEXIT_CRITICAL(&g_queue_mux);

        if (pkt_len == 0) {
            break;
        }

        tx_buf[0] = kSerialSync0;
        tx_buf[1] = kSerialSync1;
        tx_buf[2 + pkt_len] = computeCrc8(tx_buf + 2, pkt_len);
        Serial.write(tx_buf, 2 + pkt_len + 1);
    }

    // Status LED: solid ON when receiving ESP-NOW packets, slow blink while waiting
    const uint32_t now_ms = millis();
    const bool rx_active = (g_last_rx_ms != 0) && ((now_ms - g_last_rx_ms) < 1000);
    if (rx_active) {
        if (!g_led_state) {
            g_led_state = true;
            digitalWrite(kStatusLedPin, HIGH);
        }
    } else if (now_ms - g_last_led_toggle_ms >= 500) {
        g_last_led_toggle_ms = now_ms;
        g_led_state = !g_led_state;
        digitalWrite(kStatusLedPin, g_led_state ? HIGH : LOW);
    }
}
