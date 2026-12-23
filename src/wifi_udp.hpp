#pragma once

#include "bno055_imu.hpp"

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace m10 {

// ESP32 Wi-Fi Access Point & UDP streaming defaults
inline constexpr const char* kWifiDefaultApIp = "10.10.1.1";
inline constexpr const char* kWifiDefaultBindIp = "10.10.1.2";
inline constexpr std::uint16_t kWifiDefaultUdpPort = 5000;
inline constexpr const char* kWifiDefaultDropdownLabel = "WiFi UDP (10.10.1.2:5000)";

// Wire protocol constants (matches firmware/ESP32-3D-LIDAR/src/main.cpp)
inline constexpr std::uint8_t kWifiFrameMagic0 = 0x4D; // 'M'
inline constexpr std::uint8_t kWifiFrameMagic1 = 0x31; // '1'
inline constexpr std::uint8_t kSerialBridgeSync0 = 0xAA;
inline constexpr std::uint8_t kSerialBridgeSync1 = 0x55;
inline constexpr std::size_t kWifiFrameHeaderSize = 8;
inline constexpr std::size_t kWifiImuPayloadSize = 20;
inline constexpr std::size_t kWifiHeartbeatPayloadSize = 16;
// ESP-NOW v2 carries up to 1470 bytes per packet -> 1470 - 8-byte "M1" header = 1462 payload.
inline constexpr std::size_t kSerialBridgeMaxPayload = 1462;

enum class WifiPacketType : std::uint8_t {
    LidarRaw = 0x01,
    ImuQuat = 0x02,
    Heartbeat = 0x03,
};

struct WifiFrameView {
    WifiPacketType type = WifiPacketType::LidarRaw;
    std::uint8_t flags = 0;
    std::uint16_t seq = 0;
    const std::uint8_t* payload = nullptr;
    std::size_t payload_len = 0;
};

struct WifiHeartbeat {
    bool bno_ok = false;
    bool lidar_active = false;
    std::uint8_t station_count = 0;
    std::uint32_t uptime_ms = 0;
    std::uint32_t lidar_bytes_tx = 0;
    std::uint32_t imu_packets_tx = 0;
};

// Parses a port/endpoint string from the GUI dropdown or CLI into a Wi-Fi UDP bind IP & port.
// Supported forms:
//   - "WiFi UDP (10.10.1.2:5000)"
//   - "wifi" / "udp"
//   - "wifi:5000" / "udp://5000"
//   - "udp://10.10.1.2:5000" / "10.10.1.2:5000"
// Returns false for serial port names (e.g. "COM3", "/dev/ttyUSB0") or "Simulated".
bool parseWifiEndpointSpec(
    const std::string& spec,
    std::string& out_bind_ip,
    std::uint16_t& out_port);

// Parses an ESP-NOW receiver (USB bridge) selection into its serial port name.
// Supported forms: "ESP-NOW Receiver (COM5)", "espnow:COM5", "espnow://COM5".
// Returns false for plain serial ports, Wi-Fi endpoints, or an empty port name.
bool parseEspNowPortSpec(const std::string& spec, std::string& out_serial_port);

// Formats the GUI dropdown label for an ESP-NOW receiver on the given serial port.
std::string formatEspNowPortLabel(const std::string& serial_port);

// Formats a standard GUI dropdown label for a Wi-Fi UDP endpoint.
std::string formatWifiEndpointLabel(const std::string& bind_ip, std::uint16_t port);

// Parses an incoming ESP32 framed UDP datagram ("M1" header + payload).
bool parseWifiDatagram(
    const std::uint8_t* data,
    std::size_t length,
    WifiFrameView& out_frame);

// Parses a 20-byte WifiPacketType::ImuQuat payload into an ImuSample.
bool parseWifiImuPayload(
    const std::uint8_t* payload,
    std::size_t length,
    ImuSample& out_sample);

// Parses a 16-byte WifiPacketType::Heartbeat payload.
bool parseWifiHeartbeatPayload(
    const std::uint8_t* payload,
    std::size_t length,
    WifiHeartbeat& out_hb);

// Serialization helpers (matching firmware wire format; useful for tests and tools).
std::vector<std::uint8_t> serializeWifiLidarDatagram(
    std::uint16_t seq,
    const std::uint8_t* raw_lidar_bytes,
    std::size_t length);

std::vector<std::uint8_t> serializeWifiImuDatagram(
    std::uint16_t seq,
    float qw, float qx, float qy, float qz,
    std::uint8_t cal_sys,
    std::uint8_t cal_gyro,
    std::uint8_t cal_accel,
    std::uint8_t cal_mag);

std::vector<std::uint8_t> serializeWifiHeartbeatDatagram(
    std::uint16_t seq,
    const WifiHeartbeat& hb);

// CRC-8/SMBUS (poly 0x07, init 0x00) used by the ESP-NOW -> USB Serial bridge framing.
std::uint8_t computeBridgeCrc8(const std::uint8_t* data, std::size_t length);

// Wraps an "M1" packet in [0xAA, 0x55] + packet + [CRC-8] for USB Serial streaming.
std::vector<std::uint8_t> wrapSerialBridgeFrame(const std::vector<std::uint8_t>& m1_packet);

struct SerialBridgeFrame {
    WifiPacketType type = WifiPacketType::LidarRaw;
    std::uint8_t flags = 0;
    std::uint16_t seq = 0;
    std::vector<std::uint8_t> payload;
};

// Synchronizes and decodes [0xAA, 0x55, 'M', '1', ..., CRC-8] frames over a USB Serial stream
// emitted by firmware/ESP32-3D-LIDAR/src/ESP32 Now/receiver.cpp.
class SerialBridgeStreamParser {
public:
    void feed(
        const std::uint8_t* data,
        std::size_t length,
        std::vector<SerialBridgeFrame>& out_frames);
    void reset();

    std::size_t parsedFrames() const { return parsed_frames_; }
    std::size_t droppedBytes() const { return dropped_bytes_; }

private:
    std::vector<std::uint8_t> buffer_;
    std::size_t parsed_frames_ = 0;
    std::size_t dropped_bytes_ = 0;
};

// Cross-platform UDP socket receiver (Winsock2 on Windows, POSIX sockets on Linux).
class UdpReceiver {
public:
    UdpReceiver() = default;
    ~UdpReceiver();

    UdpReceiver(const UdpReceiver&) = delete;
    UdpReceiver& operator=(const UdpReceiver&) = delete;

    // Binds a UDP socket on bind_ip:port (or INADDR_ANY if bind_ip is empty/"0.0.0.0").
    // If binding a specific IP fails because the interface is not yet assigned that IP
    // (e.g. PC hasn't joined the ESP32 Wi-Fi AP yet), falls back to 0.0.0.0:port and
    // reports out_bound_ip = "0.0.0.0".
    bool open(
        const std::string& bind_ip,
        std::uint16_t port,
        std::string& out_bound_ip,
        std::string& out_error);

    void close();
    bool isOpen() const;
    std::uint16_t boundPort() const;

    // Receives one UDP datagram with a ~50 ms timeout.
    // Returns > 0 (bytes received), 0 (timeout), or -1 (fatal socket error).
    int receive(
        std::uint8_t* buffer,
        std::size_t max_bytes,
        std::string& out_sender_ip,
        std::uint16_t& out_sender_port,
        std::string& out_error);

private:
#ifdef _WIN32
    std::uintptr_t sock_ = static_cast<std::uintptr_t>(~0ULL); // INVALID_SOCKET
    bool wsa_initialized_ = false;
#else
    int sock_ = -1;
#endif
    std::uint16_t bound_port_ = 0;
};

} // namespace m10
