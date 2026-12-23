#include "wifi_udp.hpp"

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <cerrno>
#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>
#endif

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>

namespace m10 {

namespace {

inline std::uint16_t readLe16(const std::uint8_t* p) {
    return static_cast<std::uint16_t>(
        static_cast<std::uint16_t>(p[0]) | (static_cast<std::uint16_t>(p[1]) << 8));
}

inline std::uint32_t readLe32(const std::uint8_t* p) {
    return static_cast<std::uint32_t>(p[0]) |
           (static_cast<std::uint32_t>(p[1]) << 8) |
           (static_cast<std::uint32_t>(p[2]) << 16) |
           (static_cast<std::uint32_t>(p[3]) << 24);
}

inline float readLeFloat(const std::uint8_t* p) {
    const std::uint32_t bits = readLe32(p);
    float val = 0.0f;
    std::memcpy(&val, &bits, sizeof(val));
    return val;
}

inline void writeLe16(std::uint8_t* p, std::uint16_t v) {
    p[0] = static_cast<std::uint8_t>(v & 0xFF);
    p[1] = static_cast<std::uint8_t>((v >> 8) & 0xFF);
}

inline void writeLe32(std::uint8_t* p, std::uint32_t v) {
    p[0] = static_cast<std::uint8_t>(v & 0xFF);
    p[1] = static_cast<std::uint8_t>((v >> 8) & 0xFF);
    p[2] = static_cast<std::uint8_t>((v >> 16) & 0xFF);
    p[3] = static_cast<std::uint8_t>((v >> 24) & 0xFF);
}

inline void writeLeFloat(std::uint8_t* p, float v) {
    std::uint32_t bits = 0;
    std::memcpy(&bits, &v, sizeof(bits));
    writeLe32(p, bits);
}

std::string trim(const std::string& s) {
    std::size_t a = 0;
    while (a < s.size() && std::isspace(static_cast<unsigned char>(s[a]))) {
        ++a;
    }
    std::size_t b = s.size();
    while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) {
        --b;
    }
    return s.substr(a, b - a);
}

std::string toLower(std::string s) {
    for (char& c : s) {
        c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
    }
    return s;
}

bool isValidIpv4(const std::string& ip) {
    in_addr addr{};
    return inet_pton(AF_INET, ip.c_str(), &addr) == 1;
}

bool parsePortNumber(const std::string& s, std::uint16_t& out_port) {
    if (s.empty()) {
        return false;
    }
    for (char c : s) {
        if (!std::isdigit(static_cast<unsigned char>(c))) {
            return false;
        }
    }
    try {
        const unsigned long val = std::stoul(s);
        if (val == 0 || val > 65535) {
            return false;
        }
        out_port = static_cast<std::uint16_t>(val);
        return true;
    } catch (...) {
        return false;
    }
}

bool parseHostAndPort(const std::string& host_port, std::string& out_ip, std::uint16_t& out_port) {
    const std::size_t colon = host_port.rfind(':');
    if (colon == std::string::npos) {
        if (parsePortNumber(host_port, out_port)) {
            out_ip = "0.0.0.0";
            return true;
        }
        if (isValidIpv4(host_port)) {
            out_ip = host_port;
            out_port = kWifiDefaultUdpPort;
            return true;
        }
        return false;
    }

    const std::string host = trim(host_port.substr(0, colon));
    const std::string port_str = trim(host_port.substr(colon + 1));
    if (!parsePortNumber(port_str, out_port)) {
        return false;
    }

    if (host.empty() || host == "*" || toLower(host) == "any") {
        out_ip = "0.0.0.0";
        return true;
    }
    if (isValidIpv4(host)) {
        out_ip = host;
        return true;
    }
    return false;
}

std::string formatSocketError(int code) {
#ifdef _WIN32
    char* msg_buf = nullptr;
    const DWORD len = FormatMessageA(
        FORMAT_MESSAGE_ALLOCATE_BUFFER | FORMAT_MESSAGE_FROM_SYSTEM | FORMAT_MESSAGE_IGNORE_INSERTS,
        nullptr,
        static_cast<DWORD>(code),
        MAKELANGID(LANG_NEUTRAL, SUBLANG_DEFAULT),
        reinterpret_cast<LPSTR>(&msg_buf),
        0,
        nullptr);
    std::string result = "WSA error " + std::to_string(code);
    if (len > 0 && msg_buf != nullptr) {
        result += " (" + trim(std::string(msg_buf, len)) + ")";
        LocalFree(msg_buf);
    }
    return result;
#else
    return "Socket error " + std::to_string(code) + " (" + std::strerror(code) + ")";
#endif
}

} // namespace

bool parseWifiEndpointSpec(
    const std::string& spec,
    std::string& out_bind_ip,
    std::uint16_t& out_port) {
    const std::string trimmed = trim(spec);
    if (trimmed.empty()) {
        return false;
    }

    const std::string lower = toLower(trimmed);

    // Exact or shorthand labels
    if (lower == "wifi" || lower == "wi-fi" || lower == "udp" || lower == "esp32") {
        out_bind_ip = kWifiDefaultBindIp;
        out_port = kWifiDefaultUdpPort;
        return true;
    }

    // "WiFi UDP (10.10.1.2:5000)" or "WiFi UDP (Port 5000)"
    if (lower.rfind("wifi", 0) == 0 || lower.rfind("wi-fi", 0) == 0) {
        const std::size_t lparen = trimmed.find('(');
        const std::size_t rparen = trimmed.rfind(')');
        if (lparen != std::string::npos && rparen != std::string::npos && rparen > lparen + 1) {
            std::string inner = trim(trimmed.substr(lparen + 1, rparen - lparen - 1));
            const std::string inner_lower = toLower(inner);
            if (inner_lower.rfind("port ", 0) == 0) {
                inner = trim(inner.substr(5));
            }
            return parseHostAndPort(inner, out_bind_ip, out_port);
        }
        const std::size_t colon = trimmed.find(':');
        if (colon != std::string::npos) {
            const std::string rest = trim(trimmed.substr(colon + 1));
            if (parsePortNumber(rest, out_port)) {
                out_bind_ip = kWifiDefaultBindIp;
                return true;
            }
            return parseHostAndPort(rest, out_bind_ip, out_port);
        }
        out_bind_ip = kWifiDefaultBindIp;
        out_port = kWifiDefaultUdpPort;
        return true;
    }

    // "udp://10.10.1.2:5000" or "udp://5000" or "udp:5000"
    if (lower.rfind("udp://", 0) == 0) {
        return parseHostAndPort(trim(trimmed.substr(6)), out_bind_ip, out_port);
    }
    if (lower.rfind("udp:", 0) == 0) {
        return parseHostAndPort(trim(trimmed.substr(4)), out_bind_ip, out_port);
    }

    // Bare IPv4:port like "10.10.1.2:5000"
    if (trimmed.find('.') != std::string::npos && trimmed.find(':') != std::string::npos) {
        return parseHostAndPort(trimmed, out_bind_ip, out_port);
    }

    return false;
}

bool parseEspNowPortSpec(const std::string& spec, std::string& out_serial_port) {
    const std::string trimmed = trim(spec);
    const std::string lower = toLower(trimmed);

    std::string port;
    if (lower.rfind("esp-now receiver", 0) == 0 || lower.rfind("espnow receiver", 0) == 0) {
        const std::size_t lparen = trimmed.find('(');
        const std::size_t rparen = trimmed.rfind(')');
        if (lparen == std::string::npos || rparen == std::string::npos || rparen <= lparen + 1) {
            return false;
        }
        port = trim(trimmed.substr(lparen + 1, rparen - lparen - 1));
    } else if (lower.rfind("espnow://", 0) == 0) {
        port = trim(trimmed.substr(9));
    } else if (lower.rfind("espnow:", 0) == 0) {
        port = trim(trimmed.substr(7));
    } else {
        return false;
    }

    if (port.empty()) {
        return false;
    }
    out_serial_port = port;
    return true;
}

std::string formatEspNowPortLabel(const std::string& serial_port) {
    return "ESP-NOW Receiver (" + serial_port + ")";
}

std::string formatWifiEndpointLabel(const std::string& bind_ip, std::uint16_t port) {
    const std::string ip = bind_ip.empty() ? std::string(kWifiDefaultBindIp) : bind_ip;
    return "WiFi UDP (" + ip + ":" + std::to_string(port) + ")";
}

bool parseWifiDatagram(
    const std::uint8_t* data,
    std::size_t length,
    WifiFrameView& out_frame) {
    if (data == nullptr || length < kWifiFrameHeaderSize) {
        return false;
    }
    if (data[0] != kWifiFrameMagic0 || data[1] != kWifiFrameMagic1) {
        return false;
    }

    const std::uint8_t raw_type = data[2];
    if (raw_type != static_cast<std::uint8_t>(WifiPacketType::LidarRaw) &&
        raw_type != static_cast<std::uint8_t>(WifiPacketType::ImuQuat) &&
        raw_type != static_cast<std::uint8_t>(WifiPacketType::Heartbeat)) {
        return false;
    }

    const std::uint16_t payload_len = readLe16(data + 6);
    if (kWifiFrameHeaderSize + payload_len > length) {
        return false;
    }

    out_frame.type = static_cast<WifiPacketType>(raw_type);
    out_frame.flags = data[3];
    out_frame.seq = readLe16(data + 4);
    out_frame.payload = data + kWifiFrameHeaderSize;
    out_frame.payload_len = payload_len;
    return true;
}

bool parseWifiImuPayload(
    const std::uint8_t* payload,
    std::size_t length,
    ImuSample& out_sample) {
    if (payload == nullptr || length < kWifiImuPayloadSize) {
        return false;
    }

    const double qw = static_cast<double>(readLeFloat(payload + 0));
    const double qx = static_cast<double>(readLeFloat(payload + 4));
    const double qy = static_cast<double>(readLeFloat(payload + 8));
    const double qz = static_cast<double>(readLeFloat(payload + 12));

    if (!std::isfinite(qw) || !std::isfinite(qx) || !std::isfinite(qy) || !std::isfinite(qz)) {
        return false;
    }
    const double norm_sq = qw * qw + qx * qx + qy * qy + qz * qz;
    if (norm_sq < 1e-6) {
        return false;
    }

    out_sample.quat = normalizeQuaternion(Quaternion{qw, qx, qy, qz});
    quaternionToEulerDeg(
        out_sample.quat,
        out_sample.roll_deg,
        out_sample.pitch_deg,
        out_sample.yaw_deg);
    out_sample.cal_sys = static_cast<std::uint8_t>(std::min<int>(payload[16], 3));
    out_sample.cal_gyro = static_cast<std::uint8_t>(std::min<int>(payload[17], 3));
    out_sample.cal_accel = static_cast<std::uint8_t>(std::min<int>(payload[18], 3));
    out_sample.cal_mag = static_cast<std::uint8_t>(std::min<int>(payload[19], 3));
    out_sample.valid = true;
    return true;
}

bool parseWifiHeartbeatPayload(
    const std::uint8_t* payload,
    std::size_t length,
    WifiHeartbeat& out_hb) {
    if (payload == nullptr || length < kWifiHeartbeatPayloadSize) {
        return false;
    }
    out_hb.bno_ok = (payload[0] != 0);
    out_hb.lidar_active = (payload[1] != 0);
    out_hb.station_count = payload[2];
    out_hb.uptime_ms = readLe32(payload + 4);
    out_hb.lidar_bytes_tx = readLe32(payload + 8);
    out_hb.imu_packets_tx = readLe32(payload + 12);
    return true;
}

std::vector<std::uint8_t> serializeWifiLidarDatagram(
    std::uint16_t seq,
    const std::uint8_t* raw_lidar_bytes,
    std::size_t length) {
    std::vector<std::uint8_t> buf(kWifiFrameHeaderSize + length, 0);
    buf[0] = kWifiFrameMagic0;
    buf[1] = kWifiFrameMagic1;
    buf[2] = static_cast<std::uint8_t>(WifiPacketType::LidarRaw);
    buf[3] = 0;
    writeLe16(buf.data() + 4, seq);
    writeLe16(buf.data() + 6, static_cast<std::uint16_t>(length));
    if (raw_lidar_bytes != nullptr && length > 0) {
        std::memcpy(buf.data() + kWifiFrameHeaderSize, raw_lidar_bytes, length);
    }
    return buf;
}

std::vector<std::uint8_t> serializeWifiImuDatagram(
    std::uint16_t seq,
    float qw, float qx, float qy, float qz,
    std::uint8_t cal_sys,
    std::uint8_t cal_gyro,
    std::uint8_t cal_accel,
    std::uint8_t cal_mag) {
    std::vector<std::uint8_t> buf(kWifiFrameHeaderSize + kWifiImuPayloadSize, 0);
    buf[0] = kWifiFrameMagic0;
    buf[1] = kWifiFrameMagic1;
    buf[2] = static_cast<std::uint8_t>(WifiPacketType::ImuQuat);
    buf[3] = 0;
    writeLe16(buf.data() + 4, seq);
    writeLe16(buf.data() + 6, static_cast<std::uint16_t>(kWifiImuPayloadSize));
    writeLeFloat(buf.data() + 8, qw);
    writeLeFloat(buf.data() + 12, qx);
    writeLeFloat(buf.data() + 16, qy);
    writeLeFloat(buf.data() + 20, qz);
    buf[24] = cal_sys;
    buf[25] = cal_gyro;
    buf[26] = cal_accel;
    buf[27] = cal_mag;
    return buf;
}

std::vector<std::uint8_t> serializeWifiHeartbeatDatagram(
    std::uint16_t seq,
    const WifiHeartbeat& hb) {
    std::vector<std::uint8_t> buf(kWifiFrameHeaderSize + kWifiHeartbeatPayloadSize, 0);
    buf[0] = kWifiFrameMagic0;
    buf[1] = kWifiFrameMagic1;
    buf[2] = static_cast<std::uint8_t>(WifiPacketType::Heartbeat);
    buf[3] = 0;
    writeLe16(buf.data() + 4, seq);
    writeLe16(buf.data() + 6, static_cast<std::uint16_t>(kWifiHeartbeatPayloadSize));
    buf[8] = hb.bno_ok ? 1 : 0;
    buf[9] = hb.lidar_active ? 1 : 0;
    buf[10] = hb.station_count;
    buf[11] = 0;
    writeLe32(buf.data() + 12, hb.uptime_ms);
    writeLe32(buf.data() + 16, hb.lidar_bytes_tx);
    writeLe32(buf.data() + 20, hb.imu_packets_tx);
    return buf;
}

std::uint8_t computeBridgeCrc8(const std::uint8_t* data, std::size_t length) {
    std::uint8_t crc = 0x00;
    if (data == nullptr) {
        return crc;
    }
    for (std::size_t i = 0; i < length; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) {
            if (crc & 0x80) {
                crc = static_cast<std::uint8_t>((crc << 1) ^ 0x07);
            } else {
                crc = static_cast<std::uint8_t>(crc << 1);
            }
        }
    }
    return crc;
}

std::vector<std::uint8_t> wrapSerialBridgeFrame(const std::vector<std::uint8_t>& m1_packet) {
    std::vector<std::uint8_t> out;
    out.reserve(2 + m1_packet.size() + 1);
    out.push_back(kSerialBridgeSync0);
    out.push_back(kSerialBridgeSync1);
    out.insert(out.end(), m1_packet.begin(), m1_packet.end());
    out.push_back(computeBridgeCrc8(m1_packet.data(), m1_packet.size()));
    return out;
}

void SerialBridgeStreamParser::feed(
    const std::uint8_t* data,
    std::size_t length,
    std::vector<SerialBridgeFrame>& out_frames) {
    if (data != nullptr && length > 0) {
        buffer_.insert(buffer_.end(), data, data + length);
    }

    constexpr std::size_t kMinFrameBytes = 2 + kWifiFrameHeaderSize + 1;
    std::size_t pos = 0;

    while (buffer_.size() - pos >= kMinFrameBytes) {
        if (buffer_[pos] != kSerialBridgeSync0 ||
            buffer_[pos + 1] != kSerialBridgeSync1 ||
            buffer_[pos + 2] != kWifiFrameMagic0 ||
            buffer_[pos + 3] != kWifiFrameMagic1) {
            ++pos;
            ++dropped_bytes_;
            continue;
        }

        const std::uint8_t raw_type = buffer_[pos + 4];
        const std::uint16_t payload_len = readLe16(buffer_.data() + pos + 8);

        bool meta_valid = false;
        if (raw_type == static_cast<std::uint8_t>(WifiPacketType::LidarRaw)) {
            meta_valid = (payload_len > 0 && payload_len <= kSerialBridgeMaxPayload);
        } else if (raw_type == static_cast<std::uint8_t>(WifiPacketType::ImuQuat)) {
            meta_valid = (payload_len == kWifiImuPayloadSize);
        } else if (raw_type == static_cast<std::uint8_t>(WifiPacketType::Heartbeat)) {
            meta_valid = (payload_len == kWifiHeartbeatPayloadSize);
        }

        if (!meta_valid) {
            ++pos;
            ++dropped_bytes_;
            continue;
        }

        const std::size_t m1_len = kWifiFrameHeaderSize + payload_len;
        const std::size_t total_len = 2 + m1_len + 1;
        if (buffer_.size() - pos < total_len) {
            // Wait for the rest of this frame to arrive
            break;
        }

        const std::uint8_t* m1_ptr = buffer_.data() + pos + 2;
        const std::uint8_t expected_crc = computeBridgeCrc8(m1_ptr, m1_len);
        const std::uint8_t actual_crc = buffer_[pos + 2 + m1_len];
        if (expected_crc != actual_crc) {
            ++pos;
            ++dropped_bytes_;
            continue;
        }

        SerialBridgeFrame frame;
        frame.type = static_cast<WifiPacketType>(raw_type);
        frame.flags = buffer_[pos + 5];
        frame.seq = readLe16(buffer_.data() + pos + 6);
        frame.payload.assign(m1_ptr + kWifiFrameHeaderSize, m1_ptr + m1_len);
        out_frames.push_back(std::move(frame));

        ++parsed_frames_;
        pos += total_len;
    }

    if (pos > 0) {
        buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(pos));
    }

    // Keep residual buffer bounded if feeding non-bridge data (e.g. raw M10 stream)
    constexpr std::size_t kMaxResidual = 2 + kWifiFrameHeaderSize + kSerialBridgeMaxPayload + 1;
    if (buffer_.size() > kMaxResidual) {
        const std::size_t drop = buffer_.size() - kMaxResidual;
        buffer_.erase(buffer_.begin(), buffer_.begin() + static_cast<std::ptrdiff_t>(drop));
        dropped_bytes_ += drop;
    }
}

void SerialBridgeStreamParser::reset() {
    buffer_.clear();
    parsed_frames_ = 0;
    dropped_bytes_ = 0;
}

UdpReceiver::~UdpReceiver() {
    close();
}

bool UdpReceiver::open(
    const std::string& bind_ip,
    std::uint16_t port,
    std::string& out_bound_ip,
    std::string& out_error) {
    close();

#ifdef _WIN32
    WSADATA wsa{};
    const int wsa_err = WSAStartup(MAKEWORD(2, 2), &wsa);
    if (wsa_err != 0) {
        out_error = "WSAStartup failed: " + formatSocketError(wsa_err);
        return false;
    }
    wsa_initialized_ = true;

    SOCKET s = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s == INVALID_SOCKET) {
        out_error = "Failed to create UDP socket: " + formatSocketError(WSAGetLastError());
        close();
        return false;
    }
    sock_ = static_cast<std::uintptr_t>(s);

    BOOL reuse = TRUE;
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&reuse), sizeof(reuse));

    int rcvbuf = 262144;
    setsockopt(s, SOL_SOCKET, SO_RCVBUF, reinterpret_cast<const char*>(&rcvbuf), sizeof(rcvbuf));

    DWORD timeout_ms = 50;
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&timeout_ms), sizeof(timeout_ms));
#else
    int s = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (s < 0) {
        out_error = "Failed to create UDP socket: " + formatSocketError(errno);
        return false;
    }
    sock_ = s;

    int reuse = 1;
    setsockopt(s, SOL_SOCKET, SO_REUSEADDR, &reuse, sizeof(reuse));

    int rcvbuf = 262144;
    setsockopt(s, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));

    struct timeval tv{};
    tv.tv_sec = 0;
    tv.tv_usec = 50000; // 50 ms
    setsockopt(s, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
#endif

    auto tryBind = [&](const std::string& ip_str, int& err_code) -> bool {
        sockaddr_in addr{};
        addr.sin_family = AF_INET;
        addr.sin_port = htons(port);
        if (ip_str.empty() || ip_str == "0.0.0.0") {
            addr.sin_addr.s_addr = htonl(INADDR_ANY);
        } else if (inet_pton(AF_INET, ip_str.c_str(), &addr.sin_addr) != 1) {
            err_code = -1;
            return false;
        }

        if (::bind(s, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) == 0) {
            return true;
        }
#ifdef _WIN32
        err_code = WSAGetLastError();
#else
        err_code = errno;
#endif
        return false;
    };

    const bool specific_ip = !bind_ip.empty() && bind_ip != "0.0.0.0";
    int bind_err = 0;
    if (specific_ip) {
        if (tryBind(bind_ip, bind_err)) {
            out_bound_ip = bind_ip;
        } else {
#ifdef _WIN32
            const bool addr_not_avail = (bind_err == WSAEADDRNOTAVAIL);
#else
            const bool addr_not_avail = (bind_err == EADDRNOTAVAIL);
#endif
            if (addr_not_avail) {
                int fallback_err = 0;
                if (tryBind("0.0.0.0", fallback_err)) {
                    out_bound_ip = "0.0.0.0";
                } else {
                    out_error = "Failed to bind UDP port " + std::to_string(port) + ": " +
                                formatSocketError(fallback_err);
                    close();
                    return false;
                }
            } else {
                out_error = "Failed to bind UDP " + bind_ip + ":" + std::to_string(port) + ": " +
                            (bind_err == -1 ? "invalid IPv4 address" : formatSocketError(bind_err));
                close();
                return false;
            }
        }
    } else {
        if (tryBind("0.0.0.0", bind_err)) {
            out_bound_ip = "0.0.0.0";
        } else {
            out_error = "Failed to bind UDP port " + std::to_string(port) + ": " +
                        formatSocketError(bind_err);
            close();
            return false;
        }
    }

    // Query actual bound port (supports port == 0 ephemeral port in unit tests)
    sockaddr_in actual{};
#ifdef _WIN32
    int actual_len = sizeof(actual);
#else
    socklen_t actual_len = sizeof(actual);
#endif
    if (getsockname(s, reinterpret_cast<sockaddr*>(&actual), &actual_len) == 0) {
        bound_port_ = ntohs(actual.sin_port);
    } else {
        bound_port_ = port;
    }

    return true;
}

void UdpReceiver::close() {
#ifdef _WIN32
    if (sock_ != static_cast<std::uintptr_t>(INVALID_SOCKET)) {
        closesocket(static_cast<SOCKET>(sock_));
        sock_ = static_cast<std::uintptr_t>(INVALID_SOCKET);
    }
    if (wsa_initialized_) {
        WSACleanup();
        wsa_initialized_ = false;
    }
#else
    if (sock_ >= 0) {
        ::close(sock_);
        sock_ = -1;
    }
#endif
    bound_port_ = 0;
}

bool UdpReceiver::isOpen() const {
#ifdef _WIN32
    return sock_ != static_cast<std::uintptr_t>(INVALID_SOCKET);
#else
    return sock_ >= 0;
#endif
}

std::uint16_t UdpReceiver::boundPort() const {
    return bound_port_;
}

int UdpReceiver::receive(
    std::uint8_t* buffer,
    std::size_t max_bytes,
    std::string& out_sender_ip,
    std::uint16_t& out_sender_port,
    std::string& out_error) {
    if (!isOpen() || buffer == nullptr || max_bytes == 0) {
        out_error = "UDP socket is not open.";
        return -1;
    }

    sockaddr_in from{};
#ifdef _WIN32
    int from_len = sizeof(from);
    const int n = recvfrom(
        static_cast<SOCKET>(sock_),
        reinterpret_cast<char*>(buffer),
        static_cast<int>(max_bytes),
        0,
        reinterpret_cast<sockaddr*>(&from),
        &from_len);
    if (n == SOCKET_ERROR) {
        const int err = WSAGetLastError();
        if (err == WSAETIMEDOUT || err == WSAEWOULDBLOCK) {
            return 0;
        }
        // Ignore ICMP Port Unreachable noise on Windows UDP sockets
        if (err == WSAECONNRESET) {
            return 0;
        }
        out_error = "UDP recvfrom failed: " + formatSocketError(err);
        return -1;
    }
#else
    socklen_t from_len = sizeof(from);
    const ssize_t n = recvfrom(
        sock_,
        buffer,
        max_bytes,
        0,
        reinterpret_cast<sockaddr*>(&from),
        &from_len);
    if (n < 0) {
        const int err = errno;
        if (err == EAGAIN || err == EWOULDBLOCK || err == EINTR) {
            return 0;
        }
        out_error = "UDP recvfrom failed: " + formatSocketError(err);
        return -1;
    }
#endif

    char ip_buf[INET_ADDRSTRLEN]{};
    if (inet_ntop(AF_INET, &from.sin_addr, ip_buf, sizeof(ip_buf)) != nullptr) {
        out_sender_ip = ip_buf;
    } else {
        out_sender_ip.clear();
    }
    out_sender_port = ntohs(from.sin_port);
    return static_cast<int>(n);
}

} // namespace m10
