#include "m10_protocol.hpp"
#include "serial_port.hpp"

#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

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

} // namespace

int main() {
    testPdfReferenceExamples();
    testStreamSynchronizationWithFalseHeader();
    testFullScanAndPcdRoundTrip();
    test92ByteFramesWithFaFbTail();
    testComPortSortingAndEnumeration();
    testHexDumpFormatting();

    if (g_failures > 0) {
        std::cerr << "\n" << g_failures << " test(s) FAILED.\n";
        return 1;
    }
    std::cout << "\nAll M10 protocol and PCL PCD tests PASSED.\n";
    return 0;
}
