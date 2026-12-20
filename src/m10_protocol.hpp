#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace m10 {

// LeiShen M10 Data Output Protocol V1.0 constants
// Note: Some M10 firmware revisions append a 2-byte 0xFA 0xFB tail (92 bytes total)
// after the 90-byte payload described in the V1.0 PDF. M10StreamParser auto-detects both.
inline constexpr std::size_t kPacketSize = 90;
inline constexpr std::size_t kPacketSizeWithTail = 92;
inline constexpr std::uint8_t kHeaderByte0 = 0xA5;
inline constexpr std::uint8_t kHeaderByte1 = 0x5A;
inline constexpr std::uint8_t kTailByte0 = 0xFA;
inline constexpr std::uint8_t kTailByte1 = 0xFB;
inline constexpr std::size_t kPointsPerPacket = 42;
inline constexpr double kAngleSpanDeg = 15.0;
inline constexpr double kAngleStepDeg = kAngleSpanDeg / static_cast<double>(kPointsPerPacket);
inline constexpr double kSpeedNumerator = 2500000.0;
inline constexpr std::uint16_t kMaxRawAngle = 36000; // 360.00 deg
inline constexpr std::uint32_t kDefaultBaudRate = 460800;

struct M10Packet {
    std::uint16_t raw_angle = 0;        // Hundredths of a degree (0..36000)
    double start_angle_deg = 0.0;       // Normalized to [0, 360)
    std::uint16_t raw_speed_time = 0;   // Tooth-to-tooth time count
    double speed_rpm = 0.0;             // 2500000.0 / raw_speed_time
    double speed_hz = 0.0;              // speed_rpm / 60.0
    std::array<std::uint16_t, kPointsPerPacket> distances_mm{};
};

struct LidarPoint {
    double angle_deg = 0.0;
    float distance_m = 0.0f;
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
};

// Parse a single 90-byte M10 packet. Returns false if header or angle is invalid.
bool parsePacket(const std::uint8_t* data, std::size_t length, M10Packet& out_packet);

// Convert a parsed packet's 42 distance readings into 3D Cartesian points (meters).
// Readings outside [min_distance_mm, max_distance_mm] are skipped (0 = invalid).
void packetToPoints(
    const M10Packet& packet,
    std::vector<LidarPoint>& out_points,
    std::uint16_t min_distance_mm = 1,
    std::uint16_t max_distance_mm = 65534);

// Stream parser that synchronizes on 0xA5 0x5A headers across arbitrary serial read chunks.
class M10StreamParser {
public:
    void feed(const std::uint8_t* data, std::size_t length, std::vector<M10Packet>& out_packets);

    // Flush a final 90-byte packet at EOF (without requiring a trailing next-packet header).
    void flush(std::vector<M10Packet>& out_packets);

    void reset();

    std::size_t droppedBytes() const { return dropped_bytes_; }
    std::size_t parsedPackets() const { return parsed_packets_; }
    std::size_t bufferedBytes() const { return buffer_.size(); }

private:
    std::vector<std::uint8_t> buffer_;
    std::size_t dropped_bytes_ = 0;
    std::size_t parsed_packets_ = 0;
};

// Accumulates 15-degree packets into complete 360-degree scans.
class ScanAccumulator {
public:
    // Feed a parsed packet. Returns true when a full 360-degree scan completes
    // and writes the completed scan points into out_completed_scan.
    bool addPacket(const M10Packet& packet, std::vector<LidarPoint>& out_completed_scan);

    const std::vector<LidarPoint>& currentPartialScan() const { return current_scan_; }

    void reset();

private:
    bool has_prev_angle_ = false;
    double prev_start_angle_deg_ = 0.0;
    std::vector<LidarPoint> current_scan_;
};

// Helper to serialize an M10Packet back into the exact 90-byte big-endian protocol wire format
// (useful for testing and simulation).
std::array<std::uint8_t, kPacketSize> serializePacket(
    std::uint16_t raw_angle,
    std::uint16_t raw_speed_time,
    const std::array<std::uint16_t, kPointsPerPacket>& distances_mm);

// Formats raw serial bytes into a classic 16-byte-per-row hex + ASCII dump with CRLF line endings
// suitable for display in a Windows console/edit control.
std::string formatHexDump(
    const std::uint8_t* data,
    std::size_t length,
    std::uint64_t base_offset = 0);

} // namespace m10
