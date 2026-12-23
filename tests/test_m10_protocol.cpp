#include "bno055_imu.hpp"
#include "lidar_mapper.hpp"
#include "m10_protocol.hpp"
#include "serial_port.hpp"
#include "wifi_udp.hpp"

#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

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
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <iostream>
#include <vector>

namespace {

int g_failures = 0;

void check(bool condition, const char* msg) {
    if (!condition) {
        std::cerr << "[FAIL] " << msg << "\n";
        ++g_failures;
    } else {
        std::cout << "[PASS] " << msg << "\n";
    }
}

bool approxEqual(double a, double b, double eps = 1e-3) {
    return std::abs(a - b) <= eps;
}

void testPdfReferenceExamples() {
    // Verify exact examples from M10 Data Output Protocol V1.0 PDF:
    // - Header: 0xA5 0x5A
    // - angle_CodedDisc: 0x8C 0xA0 = 36000 -> 360 deg (= 0 deg)
    // - speed: 0x10 0x68 = 4200 -> 2500000 / 4200 = 595.238 RPM (~10 Hz)
    // - distance: 0x13 0x88 = 5000 -> 5.0 meters
    std::array<std::uint16_t, m10::kPointsPerPacket> distances{};
    distances.fill(0);
    distances[0] = 0x1388; // 5000 mm = 5.0 m

    auto raw = m10::serializePacket(0x8CA0, 0x1068, distances);
    check(raw.size() == 90, "Packet length is exactly 90 bytes");
    check(raw[0] == 0xA5 && raw[1] == 0x5A, "Frame header is 0xA5 0x5A");
    check(raw[2] == 0x8C && raw[3] == 0xA0, "Big-endian angle 0x8C 0xA0");
    check(raw[4] == 0x10 && raw[5] == 0x68, "Big-endian speed 0x10 0x68");
    check(raw[6] == 0x13 && raw[7] == 0x88, "Big-endian Distance_1 0x13 0x88");

    m10::M10Packet pkt;
    check(m10::parsePacket(raw.data(), raw.size(), pkt), "parsePacket succeeds on PDF example");
    check(pkt.raw_angle == 36000, "raw_angle == 36000");
    check(approxEqual(pkt.start_angle_deg, 0.0, 1e-6), "360 deg wraps to 0 deg");
    check(pkt.raw_speed_time == 4200, "raw_speed_time == 4200");
    check(approxEqual(pkt.speed_rpm, 595.238, 0.01), "speed_rpm ~= 595.238 RPM");
    check(approxEqual(pkt.speed_hz, 9.9206, 0.01), "speed_hz ~= 9.92 Hz (~10 Hz)");
    check(pkt.distances_mm[0] == 5000, "Distance_1 == 5000 mm");

    std::vector<m10::LidarPoint> pts;
    m10::packetToPoints(pkt, pts);
    check(pts.size() == 1, "Zero distances filtered out, 1 valid point kept");
    check(approxEqual(pts[0].distance_m, 5.0, 1e-4), "Point distance == 5.0 m");
    check(approxEqual(pts[0].x, 5.0, 1e-4) && approxEqual(pts[0].y, 0.0, 1e-4),
          "Point at 0 deg maps to (5.0, 0.0, 0.0)");
}

void testStreamSynchronizationWithFalseHeader() {
    // Embed random garbage + a false 0xA5 0x5A inside a payload distance (0xA55A = 42330 mm)
    std::vector<std::uint8_t> stream = {0x00, 0xFF, 0xA5, 0x5A, 0x99, 0x99, 0x12, 0x34};

    std::array<std::uint16_t, m10::kPointsPerPacket> d1{};
    d1.fill(2000);
    d1[10] = 0xA55A; // False header inside payload!
    auto p1 = m10::serializePacket(0, 4200, d1);

    std::array<std::uint16_t, m10::kPointsPerPacket> d2{};
    d2.fill(3000);
    auto p2 = m10::serializePacket(1500, 4200, d2);

    std::array<std::uint16_t, m10::kPointsPerPacket> d3{};
    d3.fill(4000);
    auto p3 = m10::serializePacket(3000, 4200, d3);

    stream.insert(stream.end(), p1.begin(), p1.end());
    stream.insert(stream.end(), p2.begin(), p2.end());
    stream.insert(stream.end(), p3.begin(), p3.end());

    // Feed in awkward 13-byte chunks to simulate fragmented serial reads
    m10::M10StreamParser parser;
    std::vector<m10::M10Packet> parsed;
    for (std::size_t off = 0; off < stream.size(); off += 13) {
        const std::size_t chunk = std::min<std::size_t>(13, stream.size() - off);
        parser.feed(stream.data() + off, chunk, parsed);
    }
    parser.flush(parsed);

    check(parsed.size() == 3, "Stream parser recovered all 3 valid packets despite noise & false header");
    if (parsed.size() == 3) {
        check(parsed[0].raw_angle == 0 && parsed[0].distances_mm[10] == 0xA55A,
              "Packet 0 angle & payload preserved");
        check(parsed[1].raw_angle == 1500 && parsed[1].distances_mm[0] == 3000,
              "Packet 1 angle 15.0 deg & distance 3000 mm");
        check(parsed[2].raw_angle == 3000 && parsed[2].distances_mm[0] == 4000,
              "Packet 2 angle 30.0 deg & distance 4000 mm");
    }
}

void testFullScanAndPcdRoundTrip() {
    m10::ScanAccumulator accum;
    std::vector<m10::LidarPoint> completed;
    bool got_scan = false;

    // Feed 25 sectors: 0, 15, 30, ..., 345, then 0 (triggers completion of 24-sector 360-deg scan)
    for (int sector = 0; sector <= 24; ++sector) {
        std::array<std::uint16_t, m10::kPointsPerPacket> dists{};
        dists.fill(2500); // 2.5m circle
        const std::uint16_t raw_angle = static_cast<std::uint16_t>((sector % 24) * 1500);
        auto raw = m10::serializePacket(raw_angle, 4200, dists);
        m10::M10Packet pkt;
        m10::parsePacket(raw.data(), raw.size(), pkt);

        if (accum.addPacket(pkt, completed)) {
            got_scan = true;
        }
    }

    check(got_scan, "ScanAccumulator detected 360-deg wrap-around");
    check(completed.size() == 24 * 42, "Full scan contains 24 * 42 = 1008 points");

    // Save to PCD and reload with PCL to verify valid Point Cloud Library file
    pcl::PointCloud<pcl::PointXYZ> out_cloud;
    out_cloud.points.reserve(completed.size());
    for (const auto& p : completed) {
        out_cloud.points.emplace_back(p.x, p.y, p.z);
    }
    out_cloud.width = static_cast<std::uint32_t>(out_cloud.points.size());
    out_cloud.height = 1;
    out_cloud.is_dense = true;

    const std::string pcd_path = "test_m10_output.pcd";
    check(pcl::io::savePCDFileBinary(pcd_path, out_cloud) == 0, "pcl::io::savePCDFileBinary succeeded");

    pcl::PointCloud<pcl::PointXYZ> loaded;
    check(pcl::io::loadPCDFile<pcl::PointXYZ>(pcd_path, loaded) == 0, "pcl::io::loadPCDFile succeeded");
    check(loaded.size() == 1008, "Reloaded PCD has 1008 points");

    if (!loaded.empty()) {
        // First point at 0 deg, 2.5m -> (2.5, 0, 0)
        check(approxEqual(loaded.points[0].x, 2.5, 1e-3) && approxEqual(loaded.points[0].y, 0.0, 1e-3),
              "Reloaded point 0 at (2.5, 0, 0)");
        // Sector 6 is 90 deg (index 6 * 42 = 252) -> (0, 2.5, 0)
        check(approxEqual(loaded.points[6 * 42].x, 0.0, 1e-3) &&
              approxEqual(loaded.points[6 * 42].y, 2.5, 1e-3),
              "Reloaded point at 90 deg is (0, 2.5, 0)");
    }

    std::remove(pcd_path.c_str());
}

void testComPortSortingAndEnumeration() {
    std::vector<std::string> ports = {"COM10", "COM3", "COM2", "COM12", "COM3", "COM1"};
    m10::sortSerialPortNames(ports);
    check(ports.size() == 5, "Duplicate COM port removed during sort");
    check(ports[0] == "COM1" && ports[1] == "COM2" && ports[2] == "COM3" &&
              ports[3] == "COM10" && ports[4] == "COM12",
          "COM ports sorted naturally (COM2 before COM10)");

    std::vector<std::string> linux_ports = {"/dev/ttyUSB10", "/dev/ttyUSB2", "/dev/ttyACM0", "/dev/ttyUSB1"};
    m10::sortSerialPortNames(linux_ports);
    check(linux_ports[0] == "/dev/ttyACM0" && linux_ports[1] == "/dev/ttyUSB1" &&
              linux_ports[2] == "/dev/ttyUSB2" && linux_ports[3] == "/dev/ttyUSB10",
          "Linux serial ports sorted naturally (ttyUSB2 before ttyUSB10)");

    // Ensure platform enumeration runs cleanly without throwing
    const auto detected = m10::enumerateSerialPorts();
    std::cout << "[INFO] Detected " << detected.size() << " serial port(s) on this machine:";
    for (const auto& p : detected) {
        std::cout << " " << p;
    }
    std::cout << "\n";
}

void test92ByteFramesWithFaFbTail() {
    // Verify 92-byte M10 hardware frames ending with 0xFA 0xFB tail (e.g. actual M10 output)
    std::vector<std::uint8_t> stream = {0xFF, 0xFF, 0xFA, 0xFB}; // leading partial tail noise

    for (int s = 0; s < 3; ++s) {
        std::array<std::uint16_t, m10::kPointsPerPacket> d{};
        d.fill(2700);
        d[41] = 0xFFFF; // 42nd reading invalid marker
        const auto p = m10::serializePacket(static_cast<std::uint16_t>(18800 + s * 1500), 4137, d);
        stream.insert(stream.end(), p.begin(), p.end());
        stream.push_back(0xFA);
        stream.push_back(0xFB);
    }

    m10::M10StreamParser parser;
    std::vector<m10::M10Packet> parsed;
    for (std::size_t off = 0; off < stream.size(); off += 17) {
        const std::size_t chunk = std::min<std::size_t>(17, stream.size() - off);
        parser.feed(stream.data() + off, chunk, parsed);
    }
    parser.flush(parsed);

    check(parsed.size() == 3, "Stream parser handles 92-byte frames with 0xFA 0xFB tail");
    if (parsed.size() == 3) {
        check(approxEqual(parsed[0].start_angle_deg, 188.0, 1e-4), "92-byte packet 0 angle == 188.0 deg");
        check(approxEqual(parsed[1].start_angle_deg, 203.0, 1e-4), "92-byte packet 1 angle == 203.0 deg");
        check(approxEqual(parsed[2].start_angle_deg, 218.0, 1e-4), "92-byte packet 2 angle == 218.0 deg");
        std::vector<m10::LidarPoint> pts;
        m10::packetToPoints(parsed[0], pts);
        check(pts.size() == 41, "0xFFFF distance filtered out, 41 valid points kept");
    }
}

void testHexDumpFormatting() {
    const std::uint8_t sample[] = {
        0xA5, 0x5A, 0x8C, 0xA0, 0x10, 0x68, 0x13, 0x88,
        0x48, 0x65, 0x6C, 0x6C, 0x6F, 0x00, 0xFF, 0x21,
        0x01, 0x02
    };
    const std::string dump = m10::formatHexDump(sample, sizeof(sample), 0x100);
    check(dump.find("00000100: A5 5A 8C A0 10 68 13 88  48 65 6C 6C 6F 00 FF 21  |.Z...h..Hello..!|\r\n") !=
              std::string::npos,
          "Hex dump row 0 formats offset, grouped hex, and ASCII preview with CRLF");
    check(dump.find("00000110: 01 02 ") != std::string::npos,
          "Hex dump row 1 formats trailing partial row cleanly");
}

void testBno055ParsingAndMath() {
    m10::ImuSample s1;
    check(m10::parseBno055CsvLine("QUAT,0.7071068,0.0,0.0,0.7071068,3,3,2,3", s1),
          "BNO055 QUAT CSV line parses");
    check(approxEqual(s1.yaw_deg, 90.0, 0.1) && approxEqual(s1.pitch_deg, 0.0, 0.1),
          "BNO055 90-deg yaw quaternion decodes to yaw ~= 90 deg");
    check(s1.cal_sys == 3 && s1.cal_gyro == 3 && s1.cal_accel == 2 && s1.cal_mag == 3,
          "BNO055 calibration nibbles parsed");

    float rx = 0.0f, ry = 0.0f, rz = 0.0f;
    m10::rotatePointByQuaternion(s1.quat, 2.0f, 0.0f, 0.0f, rx, ry, rz);
    check(approxEqual(rx, 0.0, 1e-3) && approxEqual(ry, 2.0, 1e-3) && approxEqual(rz, 0.0, 1e-3),
          "Rotating (2,0,0) by +90 deg yaw produces (0,2,0)");

    m10::ImuSample s2;
    check(m10::parseBno055CsvLine("EULER,0.0,45.0,0.0,3,3,3,3", s2),
          "BNO055 EULER CSV line parses");
    m10::rotatePointByQuaternion(s2.quat, 1.0f, 0.0f, 0.0f, rx, ry, rz);
    check(approxEqual(rx, 0.7071, 1e-2) && approxEqual(rz, -0.7071, 1e-2),
          "Rotating (1,0,0) by +45 deg pitch maps into 3D XZ plane");

    // Test Bosch BNO055 native UART 8-byte little-endian quaternion (identity = 16384 = 0x4000)
    const std::uint8_t uart_id[8] = {0x00, 0x40, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
    m10::ImuSample s3;
    check(m10::parseBno055UartQuaternion(uart_id, sizeof(uart_id), 0xFC, s3),
          "BNO055 native UART quaternion decodes");
    check(approxEqual(s3.quat.w, 1.0, 1e-4) && s3.cal_sys == 3 && s3.cal_gyro == 3 && s3.cal_accel == 3,
          "BNO055 UART identity quaternion and CALIB_STAT byte match");
}

void testSlam2DAndTilt3DMappers() {
    constexpr double kPi = 3.14159265358979323846;

    // Synthesize a 6m x 4m rectangular room scan from pose (sx, sy, yaw_rad)
    auto makeRoomScan = [&](double sx, double sy, double yaw_rad) {
        std::vector<m10::LidarPoint> pts;
        for (int i = 0; i < 360; ++i) {
            const double local_a = static_cast<double>(i) * (kPi / 180.0);
            const double world_a = local_a + yaw_rad;
            const double dx = std::cos(world_a);
            const double dy = std::sin(world_a);

            double dist = 1e9;
            if (std::abs(dx) > 1e-6) {
                const double tx = ((dx > 0.0 ? 3.0 : -3.0) - sx) / dx;
                if (tx > 0.05) dist = std::min(dist, tx);
            }
            if (std::abs(dy) > 1e-6) {
                const double ty = ((dy > 0.0 ? 2.0 : -2.0) - sy) / dy;
                if (ty > 0.05) dist = std::min(dist, ty);
            }
            m10::LidarPoint lp;
            lp.angle_deg = static_cast<double>(i);
            lp.distance_m = static_cast<float>(dist);
            lp.x = static_cast<float>(dist * std::cos(local_a));
            lp.y = static_cast<float>(dist * std::sin(local_a));
            lp.z = 0.0f;
            pts.push_back(lp);
        }
        return pts;
    };

    m10::Slam2DMapper slam;
    const auto scan0 = makeRoomScan(0.0, 0.0, 0.0);
    m10::ImuSample imu0{};
    imu0.quat = m10::eulerDegToQuaternion(0.0, 0.0, 0.0);
    imu0.yaw_deg = 0.0;
    imu0.valid = true;

    check(slam.addScan(scan0, &imu0), "Slam2DMapper initializes on first scan");

    const double true_x = 0.25;
    const double true_y = -0.15;
    const double true_yaw_deg = 12.0;
    const auto scan1 = makeRoomScan(true_x, true_y, true_yaw_deg * (kPi / 180.0));
    m10::ImuSample imu1{};
    imu1.quat = m10::eulerDegToQuaternion(0.0, 0.0, true_yaw_deg);
    imu1.yaw_deg = true_yaw_deg;
    imu1.valid = true;

    check(slam.addScan(scan1, &imu1), "Slam2DMapper registers moved + rotated scan");
    const auto st = slam.stats();
    check(approxEqual(st.pose.x, true_x, 0.04) && approxEqual(st.pose.y, true_y, 0.04),
          "Slam2DMapper recovers 2D translation within 4 cm");
    check(approxEqual(st.pose.yaw_rad * (180.0 / kPi), true_yaw_deg, 1.5),
          "Slam2DMapper recovers 2D yaw within 1.5 deg");
    check(slam.trajectory().size() >= 2, "Slam2DMapper records trajectory waypoints");

    // Verify 3D Tilt-Sweep mapper lifts pitched 2D scan into non-zero Z coordinates
    m10::Tilt3DMapper tilt3d;
    m10::ImuSample pitched{};
    pitched.quat = m10::eulerDegToQuaternion(0.0, 35.0, 0.0);
    pitched.pitch_deg = 35.0;
    pitched.valid = true;
    tilt3d.addPoints(scan0, pitched);
    float min_z = 1e9f, max_z = -1e9f;
    for (const auto& p : tilt3d.mapPoints()) {
        min_z = std::min(min_z, p.z);
        max_z = std::max(max_z, p.z);
    }
    check(!tilt3d.mapPoints().empty() && (max_z - min_z) > 1.0f,
          "Tilt3DMapper sweeps pitched 2D scan into 3D Z elevation");
}

void testWifiEndpointAndFraming() {
    std::string ip;
    std::uint16_t port = 0;

    check(m10::parseWifiEndpointSpec("WiFi UDP (10.10.1.2:5000)", ip, port) &&
              ip == "10.10.1.2" && port == 5000,
          "parseWifiEndpointSpec parses default GUI dropdown label");
    check(m10::parseWifiEndpointSpec("wifi", ip, port) &&
              ip == "10.10.1.2" && port == 5000,
          "parseWifiEndpointSpec parses 'wifi' shorthand");
    check(m10::parseWifiEndpointSpec("udp://5555", ip, port) &&
              ip == "0.0.0.0" && port == 5555,
          "parseWifiEndpointSpec parses udp://PORT");
    check(m10::parseWifiEndpointSpec("udp://10.10.1.2:6000", ip, port) &&
              ip == "10.10.1.2" && port == 6000,
          "parseWifiEndpointSpec parses udp://IP:PORT");
    check(!m10::parseWifiEndpointSpec("COM3", ip, port) &&
              !m10::parseWifiEndpointSpec("/dev/ttyUSB0", ip, port) &&
              !m10::parseWifiEndpointSpec("Simulated", ip, port),
          "parseWifiEndpointSpec rejects serial ports and Simulated");

    // LiDAR datagram round-trip
    std::array<std::uint16_t, m10::kPointsPerPacket> dists{};
    dists.fill(3200);
    const auto raw_m10 = m10::serializePacket(1500, 4200, dists);
    const auto lidar_dgram = m10::serializeWifiLidarDatagram(42, raw_m10.data(), raw_m10.size());
    m10::WifiFrameView frame;
    check(m10::parseWifiDatagram(lidar_dgram.data(), lidar_dgram.size(), frame),
          "parseWifiDatagram parses LiDAR frame");
    check(frame.type == m10::WifiPacketType::LidarRaw && frame.seq == 42 &&
              frame.payload_len == m10::kPacketSize,
          "LiDAR Wi-Fi frame header fields match");

    // IMU datagram round-trip
    const auto imu_dgram = m10::serializeWifiImuDatagram(
        7, 0.7071068f, 0.0f, 0.0f, 0.7071068f, 3, 3, 2, 3);
    check(m10::parseWifiDatagram(imu_dgram.data(), imu_dgram.size(), frame) &&
              frame.type == m10::WifiPacketType::ImuQuat && frame.seq == 7,
          "parseWifiDatagram parses IMU frame");
    m10::ImuSample imu_sample;
    check(m10::parseWifiImuPayload(frame.payload, frame.payload_len, imu_sample),
          "parseWifiImuPayload decodes 20-byte quaternion + calibration payload");
    check(approxEqual(imu_sample.yaw_deg, 90.0, 0.1) &&
              imu_sample.cal_sys == 3 && imu_sample.cal_gyro == 3 &&
              imu_sample.cal_accel == 2 && imu_sample.cal_mag == 3,
          "Wi-Fi IMU quaternion yaw (~90 deg) and calibration status match");

    // Heartbeat datagram round-trip
    m10::WifiHeartbeat hb_in{};
    hb_in.bno_ok = true;
    hb_in.lidar_active = true;
    hb_in.station_count = 1;
    hb_in.uptime_ms = 123456;
    hb_in.lidar_bytes_tx = 987654;
    hb_in.imu_packets_tx = 1234;
    const auto hb_dgram = m10::serializeWifiHeartbeatDatagram(99, hb_in);
    check(m10::parseWifiDatagram(hb_dgram.data(), hb_dgram.size(), frame) &&
              frame.type == m10::WifiPacketType::Heartbeat,
          "parseWifiDatagram parses Heartbeat frame");
    m10::WifiHeartbeat hb_out{};
    check(m10::parseWifiHeartbeatPayload(frame.payload, frame.payload_len, hb_out) &&
              hb_out.bno_ok && hb_out.lidar_active && hb_out.station_count == 1 &&
              hb_out.uptime_ms == 123456 && hb_out.lidar_bytes_tx == 987654 &&
              hb_out.imu_packets_tx == 1234,
          "parseWifiHeartbeatPayload decodes all fields accurately");

    // Live localhost UDP loopback test through UdpReceiver
    m10::UdpReceiver rx;
    std::string bound_ip;
    std::string err;
    check(rx.open("127.0.0.1", 0, bound_ip, err) && rx.boundPort() != 0,
          "UdpReceiver opens and binds localhost ephemeral UDP port");

    if (rx.isOpen()) {
        sockaddr_in dst{};
        dst.sin_family = AF_INET;
        dst.sin_port = htons(rx.boundPort());
        inet_pton(AF_INET, "127.0.0.1", &dst.sin_addr);

#ifdef _WIN32
        SOCKET tx = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (tx != INVALID_SOCKET) {
            sendto(tx, reinterpret_cast<const char*>(imu_dgram.data()),
                   static_cast<int>(imu_dgram.size()), 0,
                   reinterpret_cast<const sockaddr*>(&dst), sizeof(dst));
            closesocket(tx);
        }
#else
        int tx = ::socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (tx >= 0) {
            sendto(tx, imu_dgram.data(), imu_dgram.size(), 0,
                   reinterpret_cast<const sockaddr*>(&dst), sizeof(dst));
            ::close(tx);
        }
#endif

        std::uint8_t rx_buf[512]{};
        std::string sender_ip;
        std::uint16_t sender_port = 0;
        const int n = rx.receive(rx_buf, sizeof(rx_buf), sender_ip, sender_port, err);
        m10::WifiFrameView rx_frame;
        m10::ImuSample rx_imu;
        check(n == static_cast<int>(imu_dgram.size()) && sender_ip == "127.0.0.1" &&
                  m10::parseWifiDatagram(rx_buf, static_cast<std::size_t>(n), rx_frame) &&
                  m10::parseWifiImuPayload(rx_frame.payload, rx_frame.payload_len, rx_imu) &&
                  approxEqual(rx_imu.yaw_deg, 90.0, 0.1),
              "UdpReceiver receives and decodes live loopback UDP IMU datagram");
        rx.close();
    }
}

void testEspNowSerialBridgeParser() {
    // Prefix with Receiver startup ASCII banner + garbage + corrupted CRC frame
    std::vector<std::uint8_t> stream;
    const std::string banner = "# ESP-NOW Receiver MAC: 24:6F:28:AB:CD:EF (Channel 1)\r\n";
    stream.insert(stream.end(), banner.begin(), banner.end());

    // Build a valid LiDAR frame, IMU frame, and Heartbeat frame wrapped for USB Serial
    std::array<std::uint16_t, m10::kPointsPerPacket> dists{};
    dists.fill(4000);
    const auto raw_m10 = m10::serializePacket(3000, 4200, dists);
    const auto f_lidar = m10::wrapSerialBridgeFrame(
        m10::serializeWifiLidarDatagram(1, raw_m10.data(), raw_m10.size()));
    const auto f_imu = m10::wrapSerialBridgeFrame(
        m10::serializeWifiImuDatagram(2, 0.7071068f, 0.0f, 0.0f, 0.7071068f, 3, 3, 3, 3));
    m10::WifiHeartbeat hb{};
    hb.bno_ok = true;
    hb.lidar_active = true;
    hb.station_count = 1;
    hb.uptime_ms = 5500;
    const auto f_hb = m10::wrapSerialBridgeFrame(m10::serializeWifiHeartbeatDatagram(3, hb));

    // Corrupt one copy of f_imu (flip last byte = CRC) and put it before the valid ones
    auto f_bad_crc = f_imu;
    f_bad_crc.back() ^= 0xFF;

    stream.insert(stream.end(), f_bad_crc.begin(), f_bad_crc.end());
    stream.insert(stream.end(), f_lidar.begin(), f_lidar.end());
    stream.insert(stream.end(), f_imu.begin(), f_imu.end());
    stream.insert(stream.end(), f_hb.begin(), f_hb.end());

    // Feed in fragmented 11-byte chunks (simulating arbitrary USB Serial reads)
    m10::SerialBridgeStreamParser parser;
    std::vector<m10::SerialBridgeFrame> out;
    for (std::size_t off = 0; off < stream.size(); off += 11) {
        const std::size_t chunk = std::min<std::size_t>(11, stream.size() - off);
        parser.feed(stream.data() + off, chunk, out);
    }

    check(out.size() == 3, "SerialBridgeStreamParser recovers 3 valid frames & rejects bad CRC");
    if (out.size() == 3) {
        check(out[0].type == m10::WifiPacketType::LidarRaw && out[0].payload.size() == m10::kPacketSize,
              "Bridge frame 0 is raw M10 LiDAR payload");
        m10::ImuSample s;
        check(out[1].type == m10::WifiPacketType::ImuQuat &&
                  m10::parseWifiImuPayload(out[1].payload.data(), out[1].payload.size(), s) &&
                  approxEqual(s.yaw_deg, 90.0, 0.1),
              "Bridge frame 1 decodes BNO055 quaternion over USB serial");
        m10::WifiHeartbeat hb_out{};
        check(out[2].type == m10::WifiPacketType::Heartbeat &&
                  m10::parseWifiHeartbeatPayload(out[2].payload.data(), out[2].payload.size(), hb_out) &&
                  hb_out.bno_ok && hb_out.lidar_active && hb_out.uptime_ms == 5500,
              "Bridge frame 2 decodes ESP-NOW heartbeat");
    }

    // Ensure raw M10 packets do NOT falsely trigger SerialBridgeStreamParser
    m10::SerialBridgeStreamParser raw_check;
    std::vector<m10::SerialBridgeFrame> false_frames;
    for (int i = 0; i < 24; ++i) {
        const auto pkt = m10::serializePacket(static_cast<std::uint16_t>(i * 1500), 4200, dists);
        raw_check.feed(pkt.data(), pkt.size(), false_frames);
    }
    check(false_frames.empty(), "Raw M10 serial stream does not false-trigger SerialBridgeStreamParser");
}

void testEspNowV2LargePacketsAndPortSpec() {
    // ESP-NOW v2: 1470-byte packet = 8-byte M1 header + 1462-byte LiDAR payload
    std::vector<std::uint8_t> big(m10::kSerialBridgeMaxPayload);
    for (std::size_t i = 0; i < big.size(); ++i) {
        big[i] = static_cast<std::uint8_t>(i * 7 + 3);
    }
    check(m10::kSerialBridgeMaxPayload + m10::kWifiFrameHeaderSize == 1470,
          "Bridge max payload matches ESP-NOW v2 limit (1470 B)");
    const auto frame = m10::wrapSerialBridgeFrame(
        m10::serializeWifiLidarDatagram(9, big.data(), big.size()));

    m10::SerialBridgeStreamParser parser;
    std::vector<m10::SerialBridgeFrame> out;
    for (std::size_t off = 0; off < frame.size(); off += 61) {
        parser.feed(frame.data() + off, std::min<std::size_t>(61, frame.size() - off), out);
    }
    check(out.size() == 1 && out[0].payload == big,
          "Bridge parser decodes a full 1462-byte ESP-NOW v2 payload");

    // GUI dropdown entry / CLI spec for the ESP-NOW receiver on a single COM port
    std::string port;
    check(m10::parseEspNowPortSpec(m10::formatEspNowPortLabel("COM5"), port) && port == "COM5",
          "ESP-NOW dropdown label round-trips to its COM port");
    check(m10::parseEspNowPortSpec("espnow:/dev/ttyUSB0", port) && port == "/dev/ttyUSB0",
          "espnow:<port> spec parses");
    check(!m10::parseEspNowPortSpec("COM5", port) &&
              !m10::parseEspNowPortSpec("WiFi UDP (10.10.1.2:5000)", port) &&
              !m10::parseEspNowPortSpec("espnow:", port),
          "Plain COM / Wi-Fi / empty specs are not ESP-NOW selections");
}

} // namespace

int main() {
    testPdfReferenceExamples();
    testStreamSynchronizationWithFalseHeader();
    testFullScanAndPcdRoundTrip();
    test92ByteFramesWithFaFbTail();
    testComPortSortingAndEnumeration();
    testHexDumpFormatting();
    testBno055ParsingAndMath();
    testSlam2DAndTilt3DMappers();
    testWifiEndpointAndFraming();
    testEspNowSerialBridgeParser();
    testEspNowV2LargePacketsAndPortSpec();

    if (g_failures > 0) {
        std::cerr << "\n" << g_failures << " test(s) FAILED.\n";
        return 1;
    }
    std::cout << "\nAll M10 protocol and PCL PCD tests PASSED.\n";
    return 0;
}
