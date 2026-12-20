#include "m10_protocol.hpp"

#include <cmath>
#include <cstdio>
#include <cstring>

namespace m10 {

namespace {

constexpr double kPi = 3.14159265358979323846;

inline std::uint16_t readBigEndianU16(const std::uint8_t* ptr) {
    return static_cast<std::uint16_t>((static_cast<std::uint16_t>(ptr[0]) << 8) |
                                      static_cast<std::uint16_t>(ptr[1]));
}

inline void writeBigEndianU16(std::uint8_t* ptr, std::uint16_t value) {
    ptr[0] = static_cast<std::uint8_t>((value >> 8) & 0xFF);
    ptr[1] = static_cast<std::uint8_t>(value & 0xFF);
}

inline double normalizeAngleDeg(double deg) {
    double wrapped = std::fmod(deg, 360.0);
    if (wrapped < 0.0) {
        wrapped += 360.0;
    }
    // Avoid -0.0
    if (wrapped == 0.0 || wrapped >= 360.0) {
        wrapped = 0.0;
    }
    return wrapped;
}

} // namespace

bool parsePacket(const std::uint8_t* data, std::size_t length, M10Packet& out_packet) {
    if (data == nullptr || length < kPacketSize) {
        return false;
    }
    if (data[0] != kHeaderByte0 || data[1] != kHeaderByte1) {
        return false;
    }

    const std::uint16_t raw_angle = readBigEndianU16(data + 2);
    if (raw_angle > kMaxRawAngle) {
        return false;
    }

    const std::uint16_t raw_speed_time = readBigEndianU16(data + 4);

    out_packet.raw_angle = raw_angle;
    out_packet.start_angle_deg = normalizeAngleDeg(static_cast<double>(raw_angle) / 100.0);
    out_packet.raw_speed_time = raw_speed_time;

    if (raw_speed_time > 0) {
        out_packet.speed_rpm = kSpeedNumerator / static_cast<double>(raw_speed_time);
        out_packet.speed_hz = out_packet.speed_rpm / 60.0;
    } else {
        out_packet.speed_rpm = 0.0;
        out_packet.speed_hz = 0.0;
    }

    for (std::size_t i = 0; i < kPointsPerPacket; ++i) {
        out_packet.distances_mm[i] = readBigEndianU16(data + 6 + (i * 2));
    }

    return true;
}

void packetToPoints(
    const M10Packet& packet,
    std::vector<LidarPoint>& out_points,
    std::uint16_t min_distance_mm,
    std::uint16_t max_distance_mm) {
    out_points.reserve(out_points.size() + kPointsPerPacket);

    for (std::size_t i = 0; i < kPointsPerPacket; ++i) {
        const std::uint16_t dist_mm = packet.distances_mm[i];
        if (dist_mm < min_distance_mm || dist_mm > max_distance_mm) {
            continue;
        }

        const double angle_deg = normalizeAngleDeg(
            packet.start_angle_deg + static_cast<double>(i) * kAngleStepDeg);
        const double angle_rad = angle_deg * (kPi / 180.0);
        const float dist_m = static_cast<float>(dist_mm) * 0.001f;

        LidarPoint pt;
        pt.angle_deg = angle_deg;
        pt.distance_m = dist_m;
        pt.x = dist_m * static_cast<float>(std::cos(angle_rad));
        pt.y = dist_m * static_cast<float>(std::sin(angle_rad));
        pt.z = 0.0f;
        out_points.push_back(pt);
    }
}

void M10StreamParser::feed(
    const std::uint8_t* data,
    std::size_t length,
    std::vector<M10Packet>& out_packets) {
    if (data != nullptr && length > 0) {
        buffer_.insert(buffer_.end(), data, data + length);
    }

    // Auto-detect both M10 framing variants using lookahead to the next 0xA5 0x5A header:
    //  1) 92-byte frame: [A5 5A ... 90 bytes ...][FA FB][A5 5A ...]
    //  2) 90-byte frame: [A5 5A ... 90 bytes ...][A5 5A ...]
    // Require at least kPacketSizeWithTail + 2 (94) bytes before deciding so we never
    // drop a valid 92-byte frame while waiting for its trailing next-header bytes.
    std::size_t pos = 0;
    while (buffer_.size() - pos >= kPacketSizeWithTail + 2) {
        if (buffer_[pos] != kHeaderByte0 || buffer_[pos + 1] != kHeaderByte1) {
            ++pos;
            ++dropped_bytes_;
            continue;
        }

        std::size_t frame_stride = 0;
        if (buffer_[pos + kPacketSize] == kTailByte0 &&
            buffer_[pos + kPacketSize + 1] == kTailByte1 &&
            buffer_[pos + kPacketSizeWithTail] == kHeaderByte0 &&
            buffer_[pos + kPacketSizeWithTail + 1] == kHeaderByte1) {
            frame_stride = kPacketSizeWithTail;
        } else if (buffer_[pos + kPacketSize] == kHeaderByte0 &&
                   buffer_[pos + kPacketSize + 1] == kHeaderByte1) {
            frame_stride = kPacketSize;
        } else {
            ++pos;
            ++dropped_bytes_;
            continue;
        }

        M10Packet packet;
        if (parsePacket(buffer_.data() + pos, kPacketSize, packet)) {
            out_packets.push_back(packet);
            ++parsed_packets_;
            pos += frame_stride;
        } else {
            ++pos;
            ++dropped_bytes_;
        }
    }

    if (pos > 0) {
        buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(pos));
    }
}

void M10StreamParser::flush(std::vector<M10Packet>& out_packets) {
    std::size_t pos = 0;
    while (buffer_.size() - pos >= kPacketSize) {
        if (buffer_[pos] == kHeaderByte0 && buffer_[pos + 1] == kHeaderByte1) {
            M10Packet packet;
            if (parsePacket(buffer_.data() + pos, kPacketSize, packet)) {
                out_packets.push_back(packet);
                ++parsed_packets_;
                if (buffer_.size() - pos >= kPacketSizeWithTail &&
                    buffer_[pos + kPacketSize] == kTailByte0 &&
                    buffer_[pos + kPacketSize + 1] == kTailByte1) {
                    pos += kPacketSizeWithTail;
                } else {
                    pos += kPacketSize;
                }
                continue;
            }
        }
        ++pos;
        ++dropped_bytes_;
    }

    if (pos > 0) {
        buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(pos));
    }
}

void M10StreamParser::reset() {
    buffer_.clear();
    dropped_bytes_ = 0;
    parsed_packets_ = 0;
}

bool ScanAccumulator::addPacket(
    const M10Packet& packet,
    std::vector<LidarPoint>& out_completed_scan) {
    bool completed = false;

    // A new 360-degree revolution starts when start_angle_deg wraps around
    // (e.g. 345 deg -> 0 deg).
    if (has_prev_angle_ && packet.start_angle_deg < prev_start_angle_deg_) {
        if (!current_scan_.empty()) {
            out_completed_scan = std::move(current_scan_);
            current_scan_.clear();
            completed = true;
        }
    }

    packetToPoints(packet, current_scan_);
    prev_start_angle_deg_ = packet.start_angle_deg;
    has_prev_angle_ = true;

    return completed;
}

void ScanAccumulator::reset() {
    has_prev_angle_ = false;
    prev_start_angle_deg_ = 0.0;
    current_scan_.clear();
}

std::array<std::uint8_t, kPacketSize> serializePacket(
    std::uint16_t raw_angle,
    std::uint16_t raw_speed_time,
    const std::array<std::uint16_t, kPointsPerPacket>& distances_mm) {
    std::array<std::uint8_t, kPacketSize> buf{};
    buf[0] = kHeaderByte0;
    buf[1] = kHeaderByte1;
    writeBigEndianU16(buf.data() + 2, raw_angle);
    writeBigEndianU16(buf.data() + 4, raw_speed_time);
    for (std::size_t i = 0; i < kPointsPerPacket; ++i) {
        writeBigEndianU16(buf.data() + 6 + (i * 2), distances_mm[i]);
    }
    return buf;
}

std::string formatHexDump(
    const std::uint8_t* data,
    std::size_t length,
    std::uint64_t base_offset) {
    if (data == nullptr || length == 0) {
        return {};
    }

    constexpr std::size_t kBytesPerRow = 16;
    const std::size_t rows = (length + kBytesPerRow - 1) / kBytesPerRow;
    std::string out;
    out.reserve(rows * 82);

    char hex_buf[16];
    for (std::size_t row_start = 0; row_start < length; row_start += kBytesPerRow) {
        const std::uint64_t offset = base_offset + row_start;
        std::snprintf(hex_buf, sizeof(hex_buf), "%08llX: ", static_cast<unsigned long long>(offset));
        out.append(hex_buf);

        const std::size_t row_len = (length - row_start < kBytesPerRow)
            ? (length - row_start)
            : kBytesPerRow;

        for (std::size_t i = 0; i < kBytesPerRow; ++i) {
            if (i == 8) {
                out.push_back(' ');
            }
            if (i < row_len) {
                std::snprintf(hex_buf, sizeof(hex_buf), "%02X ", data[row_start + i]);
                out.append(hex_buf);
            } else {
                out.append("   ");
            }
        }

        out.append(" |");
        for (std::size_t i = 0; i < row_len; ++i) {
            const std::uint8_t b = data[row_start + i];
            out.push_back((b >= 0x20 && b <= 0x7E) ? static_cast<char>(b) : '.');
        }
        for (std::size_t i = row_len; i < kBytesPerRow; ++i) {
            out.push_back(' ');
        }
        out.append("|\r\n");
    }

    return out;
}

} // namespace m10
