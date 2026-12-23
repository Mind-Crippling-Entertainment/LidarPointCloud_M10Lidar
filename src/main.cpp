#include "bno055_imu.hpp"
#include "gui_window.hpp"
#include "lidar_mapper.hpp"
#include "m10_protocol.hpp"
#include "serial_port.hpp"
#include "wifi_udp.hpp"

#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/visualization/pcl_visualizer.h>

#include <vtkRenderWindow.h>
#include <vtkRenderWindowInteractor.h>
#include <vtkRenderer.h>
#include <vtkSmartPointer.h>

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <deque>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr const char* kSimulatedPortLabel = "Simulated";

std::atomic<bool> g_running{true};

void signalHandler(int) {
    g_running.store(false);
}

bool equalsIgnoreCase(const std::string& a, const std::string& b) {
    if (a.size() != b.size()) {
        return false;
    }
    for (std::size_t i = 0; i < a.size(); ++i) {
        if (std::tolower(static_cast<unsigned char>(a[i])) !=
            std::tolower(static_cast<unsigned char>(b[i]))) {
            return false;
        }
    }
    return true;
}

const char* mappingModeName(m10::MappingMode mode) {
    switch (mode) {
        case m10::MappingMode::LiveScan:    return "Live 360 deg Scan";
        case m10::MappingMode::Accumulate:  return "Accumulate (Static)";
        case m10::MappingMode::Slam2D:      return "2D Moving SLAM";
        case m10::MappingMode::TiltSweep3D: return "3D Tilt-Sweep (IMU)";
    }
    return "Unknown";
}

struct AppConfig {
    std::string port = m10::kWifiDefaultDropdownLabel;
    bool port_specified = false;
    std::uint32_t baud_rate = m10::kDefaultBaudRate; // 460800 bps per M10 PDF Section 2.1
    bool wifi = true;
    std::string wifi_bind_ip = m10::kWifiDefaultBindIp;
    std::uint16_t wifi_udp_port = m10::kWifiDefaultUdpPort;
    std::string imu_port;
    m10::ImuProtocol imu_protocol = m10::ImuProtocol::CsvBridge;
    std::uint32_t imu_baud = 115200;
    std::string output_pcd = "lidar_pointcloud.pcd";
    bool ascii_pcd = false;
    m10::MappingMode mode = m10::MappingMode::LiveScan;
    bool simulate = false;
    bool no_gui = false;
    std::size_t max_accumulated_points = 200000;
    std::size_t save_every_scans = 0;
    std::size_t max_scans = 0;
};

void printUsage(const char* exe_name) {
    std::cout
        << "LeiShen M10 LiDAR + BNO055 SLAM & 3D Point Cloud Viewer\n"
        << "Usage: " << exe_name << " [options]\n\n"
        << "Options:\n"
        << "  --wifi                  Receive M10 + BNO055 over ESP32 Wi-Fi UDP (default: 10.10.1.2:5000)\n"
        << "  --bind-ip <IP>          Local IPv4 to bind for Wi-Fi UDP (default: 10.10.1.2; fallback 0.0.0.0)\n"
        << "  --udp-port <PORT>       UDP port to listen on for ESP32 data (default: 5000)\n"
        << "  --port <NAME>           Serial port (e.g. " << m10::defaultSerialPort()
        << ") or Wi-Fi spec (e.g. udp://10.10.1.2:5000)\n"
        << "  --espnow <COM>          Receive M10 + BNO055 via the ESP-NOW v2 receiver ESP32 on one USB serial port\n"
        << "  --baud <RATE>           LiDAR serial baud rate (default: 460800)\n"
        << "  --imu-port <NAME>       Optional USB BNO055 IMU serial port (e.g. COM4 or /dev/ttyACM0)\n"
        << "  --imu-protocol <P>      IMU protocol: csv (Arduino/ESP32) or uart (native BNO055)\n"
        << "  --imu-baud <RATE>       IMU baud rate (default: 115200)\n"
        << "  --mode <M>              Mapping mode: live | accumulate | slam2d | tilt3d\n"
        << "  --accumulate            Shorthand for --mode accumulate\n"
        << "  --output <FILE.pcd>     Output PCL .pcd file path (default: lidar_pointcloud.pcd)\n"
        << "  --ascii                 Save PCD in ASCII format instead of binary\n"
        << "  --max-accumulated <N>   Max points in static accumulate mode (default: 200000)\n"
        << "  --save-every <N>        Auto-save PCD every N completed 360-deg scans\n"
        << "  --max-scans <N>         Stop automatically after N completed 360-deg scans\n"
        << "  --no-gui                Run without visual window (headless capture to PCD)\n"
        << "  --simulate              Start in simulated M10 + BNO055 stream mode\n"
        << "  -h, --help              Show this help message\n";
}

bool parseArgs(int argc, char** argv, AppConfig& cfg) {
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "-h" || arg == "--help") {
            printUsage(argv[0]);
            return false;
        } else if (arg == "--wifi") {
            cfg.wifi = true;
            cfg.port_specified = false;
        } else if (arg == "--bind-ip" && i + 1 < argc) {
            cfg.wifi_bind_ip = argv[++i];
            cfg.wifi = true;
            cfg.port_specified = false;
        } else if (arg == "--udp-port" && i + 1 < argc) {
            cfg.wifi_udp_port = static_cast<std::uint16_t>(std::stoul(argv[++i]));
            cfg.wifi = true;
            cfg.port_specified = false;
        } else if (arg == "--port" && i + 1 < argc) {
            cfg.port = argv[++i];
            cfg.port_specified = true;
            cfg.wifi = false;
        } else if (arg == "--espnow" && i + 1 < argc) {
            cfg.port = m10::formatEspNowPortLabel(argv[++i]);
            cfg.port_specified = true;
            cfg.wifi = false;
        } else if (arg == "--baud" && i + 1 < argc) {
            cfg.baud_rate = static_cast<std::uint32_t>(std::stoul(argv[++i]));
        } else if (arg == "--imu-port" && i + 1 < argc) {
            cfg.imu_port = argv[++i];
        } else if (arg == "--imu-protocol" && i + 1 < argc) {
            const std::string p = argv[++i];
            if (equalsIgnoreCase(p, "uart")) {
                cfg.imu_protocol = m10::ImuProtocol::NativeUart;
            } else {
                cfg.imu_protocol = m10::ImuProtocol::CsvBridge;
            }
        } else if (arg == "--imu-baud" && i + 1 < argc) {
            cfg.imu_baud = static_cast<std::uint32_t>(std::stoul(argv[++i]));
        } else if (arg == "--mode" && i + 1 < argc) {
            const std::string m = argv[++i];
            if (equalsIgnoreCase(m, "accumulate")) {
                cfg.mode = m10::MappingMode::Accumulate;
            } else if (equalsIgnoreCase(m, "slam2d") || equalsIgnoreCase(m, "slam")) {
                cfg.mode = m10::MappingMode::Slam2D;
            } else if (equalsIgnoreCase(m, "tilt3d") || equalsIgnoreCase(m, "3d")) {
                cfg.mode = m10::MappingMode::TiltSweep3D;
            } else {
                cfg.mode = m10::MappingMode::LiveScan;
            }
        } else if (arg == "--output" && i + 1 < argc) {
            cfg.output_pcd = argv[++i];
        } else if (arg == "--ascii") {
            cfg.ascii_pcd = true;
        } else if (arg == "--accumulate") {
            cfg.mode = m10::MappingMode::Accumulate;
        } else if (arg == "--max-accumulated" && i + 1 < argc) {
            cfg.max_accumulated_points = static_cast<std::size_t>(std::stoull(argv[++i]));
        } else if (arg == "--save-every" && i + 1 < argc) {
            cfg.save_every_scans = static_cast<std::size_t>(std::stoull(argv[++i]));
        } else if (arg == "--max-scans" && i + 1 < argc) {
            cfg.max_scans = static_cast<std::size_t>(std::stoull(argv[++i]));
        } else if (arg == "--no-gui") {
            cfg.no_gui = true;
        } else if (arg == "--simulate") {
            cfg.simulate = true;
        } else {
            std::cerr << "Unknown or incomplete argument: " << arg << "\n";
            printUsage(argv[0]);
            return false;
        }
    }
    return true;
}

void scalarToRgb(float t_in, std::uint8_t& r, std::uint8_t& g, std::uint8_t& b) {
    const float clamped = std::clamp(t_in, 0.0f, 1.0f);
    float rf = 0.0f, gf = 0.0f, bf = 0.0f;

    if (clamped < 0.33f) {
        const float t = clamped / 0.33f;
        rf = 0.1f * (1.0f - t);
        gf = 0.85f + 0.15f * t;
        bf = 1.0f - 0.6f * t;
    } else if (clamped < 0.66f) {
        const float t = (clamped - 0.33f) / 0.33f;
        rf = 0.1f + 0.9f * t;
        gf = 1.0f - 0.1f * t;
        bf = 0.4f * (1.0f - t);
    } else {
        const float t = (clamped - 0.66f) / 0.34f;
        rf = 1.0f;
        gf = 0.9f * (1.0f - t);
        bf = 0.1f * t;
    }

    r = static_cast<std::uint8_t>(std::clamp(rf * 255.0f, 0.0f, 255.0f));
    g = static_cast<std::uint8_t>(std::clamp(gf * 255.0f, 0.0f, 255.0f));
    b = static_cast<std::uint8_t>(std::clamp(bf * 255.0f, 0.0f, 255.0f));
}

pcl::PointCloud<pcl::PointXYZ>::Ptr toPclXyz(const std::vector<m10::LidarPoint>& pts) {
    auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
    cloud->points.reserve(pts.size());
    for (const auto& p : pts) {
        cloud->points.emplace_back(p.x, p.y, p.z);
    }
    cloud->width = static_cast<std::uint32_t>(cloud->points.size());
    cloud->height = 1;
    cloud->is_dense = true;
    return cloud;
}

pcl::PointCloud<pcl::PointXYZRGB>::Ptr toPclXyzRgb(
    const std::vector<m10::LidarPoint>& pts,
    bool color_by_height) {
    auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZRGB>>();
    cloud->points.reserve(pts.size());
    for (const auto& p : pts) {
        pcl::PointXYZRGB pt;
        pt.x = p.x;
        pt.y = p.y;
        pt.z = p.z;
        const float t = color_by_height ? ((p.z + 1.5f) / 3.5f) : (p.distance_m / 10.0f);
        scalarToRgb(t, pt.r, pt.g, pt.b);
        cloud->points.push_back(pt);
    }
    cloud->width = static_cast<std::uint32_t>(cloud->points.size());
    cloud->height = 1;
    cloud->is_dense = true;
    return cloud;
}

bool savePointCloudToPcd(
    const std::string& path,
    const std::vector<m10::LidarPoint>& pts,
    bool ascii,
    std::string& out_status) {
    if (pts.empty()) {
        out_status = "No points available to save yet.";
        return false;
    }

    auto cloud = toPclXyz(pts);
    int res = 0;
    if (ascii) {
        res = pcl::io::savePCDFileASCII(path, *cloud);
    } else {
        res = pcl::io::savePCDFileBinary(path, *cloud);
    }

    if (res != 0) {
        out_status = "Failed to save PCD file to '" + path + "'";
        return false;
    }

    std::ostringstream oss;
    oss << "Saved " << cloud->size() << " points to " << path
        << (ascii ? " (ASCII)" : " (Binary)");
    out_status = oss.str();
    std::cout << "[PCD] " << out_status << "\n";
    return true;
}

struct SharedLidarState {
    static constexpr std::size_t kMaxHexRingBytes = 2048;

    std::mutex mtx;
    std::vector<m10::LidarPoint> latest_scan;
    std::vector<m10::LidarPoint> accumulated_points;
    std::vector<m10::LidarPoint> slam_map_points;
    std::vector<m10::Pose2D> slam_trajectory;
    m10::SlamStats slam_stats{};
    std::vector<m10::LidarPoint> tilt3d_points;

    std::deque<std::uint8_t> raw_rx_ring;
    std::uint64_t total_rx_bytes = 0;
    std::uint64_t raw_rx_start_offset = 0;
    std::uint64_t hex_revision = 0;

    double speed_rpm = 0.0;
    double speed_hz = 0.0;
    std::size_t packet_count = 0;
    std::size_t scan_count = 0;
    std::size_t dropped_bytes = 0;
    std::uint64_t revision = 0;
    bool has_completed_scan = false;
    m10::MappingMode mode = m10::MappingMode::LiveScan;
    bool connected = false;
    std::string active_port;
    std::string output_pcd = "lidar_pointcloud.pcd";
    std::string connection_status = "Disconnected — select a LiDAR port and click Connect.";
    std::string last_save_status;
    bool saved_initial_pcd = false;
    bool reset_mappers_requested = false;
};

const std::vector<m10::LidarPoint>& activePointsLocked(const SharedLidarState& state) {
    switch (state.mode) {
        case m10::MappingMode::LiveScan:
            return state.latest_scan;
        case m10::MappingMode::Accumulate:
            return state.accumulated_points.empty() ? state.latest_scan : state.accumulated_points;
        case m10::MappingMode::Slam2D:
            return state.slam_map_points.empty() ? state.latest_scan : state.slam_map_points;
        case m10::MappingMode::TiltSweep3D:
            return state.tilt3d_points.empty() ? state.latest_scan : state.tilt3d_points;
    }
    return state.latest_scan;
}

void appendRawRxBytes(SharedLidarState& state, const std::uint8_t* data, std::size_t length) {
    if (data == nullptr || length == 0) {
        return;
    }

    std::lock_guard<std::mutex> lock(state.mtx);
    state.total_rx_bytes += length;

    if (length >= SharedLidarState::kMaxHexRingBytes) {
        const std::size_t keep_from = length - SharedLidarState::kMaxHexRingBytes;
        state.raw_rx_ring.assign(data + keep_from, data + length);
        state.raw_rx_start_offset = state.total_rx_bytes - SharedLidarState::kMaxHexRingBytes;
    } else {
        if (state.raw_rx_ring.empty()) {
            state.raw_rx_start_offset = state.total_rx_bytes - length;
        }
        state.raw_rx_ring.insert(state.raw_rx_ring.end(), data, data + length);
        if (state.raw_rx_ring.size() > SharedLidarState::kMaxHexRingBytes) {
            const std::size_t drop = state.raw_rx_ring.size() - SharedLidarState::kMaxHexRingBytes;
            state.raw_rx_ring.erase(
                state.raw_rx_ring.begin(),
                state.raw_rx_ring.begin() + static_cast<std::ptrdiff_t>(drop));
            state.raw_rx_start_offset += drop;
        }
    }

    ++state.hex_revision;
}

// Raycasts a realistic virtual 3D room (floor, ceiling, walls, pillars) from an arbitrary
// moving pose + 3D orientation so all 4 mapping modes (including 2D Moving SLAM and
// 3D Tilt-Sweep) can be tested live without hardware attached.
std::array<std::uint8_t, m10::kPacketSize> generateSimulatedPacket(
    int sector_idx,
    double sim_time_sec,
    m10::MappingMode mode,
    m10::Bno055Worker& imu_worker) {
    const std::uint16_t raw_angle = static_cast<std::uint16_t>((sector_idx % 24) * 1500);
    const std::uint16_t raw_speed_time = 4200; // ~595.24 RPM / ~10 Hz

    // Room bounds: x in [-4.5, 4.5], y in [-3.0, 3.0], z in [-1.2, 1.8]
    constexpr double x_min = -4.5, x_max = 4.5;
    constexpr double y_min = -3.0, y_max = 3.0;
    constexpr double z_min = -1.2, z_max = 1.8;

    // Sensor pose & orientation depend on active mapping mode
    double sx = 0.0, sy = 0.0, sz = 0.0;
    double roll_deg = 0.0, pitch_deg = 0.0, yaw_deg = 0.0;

    if (mode == m10::MappingMode::Slam2D) {
        // Walk smoothly along a gentle figure-8 / loop path while turning
        const double omega = 0.25;
        sx = 1.6 * std::sin(sim_time_sec * omega);
        sy = 0.9 * std::sin(sim_time_sec * omega * 2.0);
        yaw_deg = 25.0 * std::sin(sim_time_sec * 0.35);
    } else if (mode == m10::MappingMode::TiltSweep3D) {
        // Nod pitch smoothly from -40 deg to +40 deg while rotating yaw gently
        pitch_deg = 40.0 * std::sin(sim_time_sec * 0.55);
        roll_deg = 8.0 * std::sin(sim_time_sec * 0.30);
        yaw_deg = 15.0 * std::sin(sim_time_sec * 0.20);
    }

    const m10::Quaternion sim_q = m10::eulerDegToQuaternion(roll_deg, pitch_deg, yaw_deg);
    m10::ImuSample sim_imu{};
    sim_imu.quat = sim_q;
    sim_imu.roll_deg = roll_deg;
    sim_imu.pitch_deg = pitch_deg;
    sim_imu.yaw_deg = yaw_deg;
    sim_imu.cal_sys = 3;
    sim_imu.cal_gyro = 3;
    sim_imu.cal_accel = 3;
    sim_imu.cal_mag = 3;
    sim_imu.valid = true;
    imu_worker.setSimulatedOrientation(sim_imu);

    // Three pillars inside the room for rich geometric features
    struct Pillar { double cx, cy, r; };
    constexpr Pillar pillars[] = {
        {-2.0,  1.2, 0.28},
        { 2.1, -1.1, 0.32},
        { 0.4,  1.7, 0.24},
    };

    auto rayCylinderHit = [](double ox, double oy, double dx, double dy,
                             double cx, double cy, double r) -> double {
        const double a = dx * dx + dy * dy;
        if (a < 1e-8) return 1e9;
        const double fx = ox - cx;
        const double fy = oy - cy;
        const double b = 2.0 * (fx * dx + fy * dy);
        const double c = fx * fx + fy * fy - r * r;
        const double disc = b * b - 4.0 * a * c;
        if (disc < 0.0) return 1e9;
        const double t = (-b - std::sqrt(disc)) / (2.0 * a);
        return (t > 0.05) ? t : 1e9;
    };

    std::array<std::uint16_t, m10::kPointsPerPacket> distances{};
    const double start_deg = static_cast<double>(raw_angle) / 100.0;

    for (std::size_t i = 0; i < m10::kPointsPerPacket; ++i) {
        const double angle_rad = (start_deg + static_cast<double>(i) * m10::kAngleStepDeg) * kDegToRad;
        const float lx = static_cast<float>(std::cos(angle_rad));
        const float ly = static_cast<float>(std::sin(angle_rad));

        float wx_f = lx, wy_f = ly, wz_f = 0.0f;
        m10::rotatePointByQuaternion(sim_q, lx, ly, 0.0f, wx_f, wy_f, wz_f);
        const double dx = static_cast<double>(wx_f);
        const double dy = static_cast<double>(wy_f);
        const double dz = static_cast<double>(wz_f);

        double dist = 1e9;
        if (std::abs(dx) > 1e-6) {
            const double tx = ((dx > 0.0 ? x_max : x_min) - sx) / dx;
            if (tx > 0.05) dist = std::min(dist, tx);
        }
        if (std::abs(dy) > 1e-6) {
            const double ty = ((dy > 0.0 ? y_max : y_min) - sy) / dy;
            if (ty > 0.05) dist = std::min(dist, ty);
        }
        if (std::abs(dz) > 1e-6) {
            const double tz = ((dz > 0.0 ? z_max : z_min) - sz) / dz;
            if (tz > 0.05) dist = std::min(dist, tz);
        }

        for (const auto& p : pillars) {
            dist = std::min(dist, rayCylinderHit(sx, sy, dx, dy, p.cx, p.cy, p.r));
        }

        distances[i] = static_cast<std::uint16_t>(std::clamp(dist * 1000.0, 50.0, 25000.0));
    }

    return m10::serializePacket(raw_angle, raw_speed_time, distances);
}

void processPackets(
    const std::vector<m10::M10Packet>& packets,
    const AppConfig& cfg,
    m10::M10StreamParser& parser,
    m10::ScanAccumulator& accumulator,
    m10::Slam2DMapper& slam2d,
    m10::Tilt3DMapper& tilt3d,
    m10::Bno055Worker& imu_worker,
    SharedLidarState& state) {
    if (packets.empty()) {
        return;
    }

    bool need_reset = false;
    m10::MappingMode current_mode = m10::MappingMode::LiveScan;
    {
        std::lock_guard<std::mutex> lock(state.mtx);
        need_reset = state.reset_mappers_requested;
        state.reset_mappers_requested = false;
        current_mode = state.mode;
    }
    if (need_reset) {
        slam2d.reset();
        tilt3d.reset();
    }

    for (const auto& pkt : packets) {
        // In 3D Tilt-Sweep mode, transform each 15-deg packet immediately with live BNO055 quaternion
        if (current_mode == m10::MappingMode::TiltSweep3D) {
            std::vector<m10::LidarPoint> pkt_pts;
            m10::packetToPoints(pkt, pkt_pts);
            const m10::ImuSample imu = imu_worker.latestRelativeSample();
            tilt3d.addPoints(pkt_pts, imu);
            std::lock_guard<std::mutex> lock(state.mtx);
            state.tilt3d_points = tilt3d.mapPoints();
            state.speed_rpm = pkt.speed_rpm;
            state.speed_hz = pkt.speed_hz;
            state.packet_count = parser.parsedPackets();
            state.dropped_bytes = parser.droppedBytes();
            ++state.revision;
        }

        std::vector<m10::LidarPoint> completed_scan;
        const bool scan_done = accumulator.addPacket(pkt, completed_scan);

        bool should_auto_save = false;
        std::vector<m10::LidarPoint> snapshot_to_save;
        std::string save_path;

        if (scan_done && current_mode == m10::MappingMode::Slam2D) {
            const m10::ImuSample imu = imu_worker.latestRelativeSample();
            slam2d.addScan(completed_scan, imu.valid ? &imu : nullptr);
        }

        {
            std::lock_guard<std::mutex> lock(state.mtx);
            current_mode = state.mode;
            state.speed_rpm = pkt.speed_rpm;
            state.speed_hz = pkt.speed_hz;
            state.packet_count = parser.parsedPackets();
            state.dropped_bytes = parser.droppedBytes();

            if (scan_done) {
                ++state.scan_count;
                state.has_completed_scan = true;
                state.latest_scan = std::move(completed_scan);

                if (current_mode == m10::MappingMode::Accumulate) {
                    state.accumulated_points.insert(
                        state.accumulated_points.end(),
                        state.latest_scan.begin(),
                        state.latest_scan.end());
                    if (state.accumulated_points.size() > cfg.max_accumulated_points) {
                        const std::size_t excess =
                            state.accumulated_points.size() - cfg.max_accumulated_points;
                        state.accumulated_points.erase(
                            state.accumulated_points.begin(),
                            state.accumulated_points.begin() + static_cast<std::ptrdiff_t>(excess));
                    }
                } else if (current_mode == m10::MappingMode::Slam2D) {
                    state.slam_map_points = slam2d.mapPoints();
                    state.slam_trajectory = slam2d.trajectory();
                    state.slam_stats = slam2d.stats();
                }

                const bool hit_first_scan = !state.saved_initial_pcd && cfg.save_every_scans == 0;
                const bool hit_periodic =
                    cfg.save_every_scans > 0 && (state.scan_count % cfg.save_every_scans == 0);
                if (hit_first_scan || hit_periodic) {
                    should_auto_save = true;
                    state.saved_initial_pcd = true;
                    save_path = state.output_pcd;
                    snapshot_to_save = activePointsLocked(state);
                }

                if (cfg.max_scans > 0 && state.scan_count >= cfg.max_scans) {
                    g_running.store(false);
                }
            } else if (!state.has_completed_scan) {
                state.latest_scan = accumulator.currentPartialScan();
            }

            ++state.revision;
        }

        if (should_auto_save) {
            std::string status;
            savePointCloudToPcd(save_path, snapshot_to_save, cfg.ascii_pcd, status);
            std::lock_guard<std::mutex> lock(state.mtx);
            state.last_save_status = status;
            ++state.revision;
        }
    }
}

class LidarAcquisitionWorker {
public:
    LidarAcquisitionWorker(
        const AppConfig& cfg,
        SharedLidarState& state,
        m10::Bno055Worker& imu_worker)
        : cfg_(cfg), state_(state), imu_worker_(imu_worker) {}

    ~LidarAcquisitionWorker() {
        stop();
    }

    bool connect(const std::string& port_name, std::string& out_error) {
        stop();

        if (port_name.empty()) {
            out_error = "Please select or enter a serial port or Wi-Fi UDP endpoint.";
            setDisconnectedStatus(out_error);
            return false;
        }

        const bool is_sim = equalsIgnoreCase(port_name, kSimulatedPortLabel);
        std::string wifi_bind_ip;
        std::uint16_t wifi_port = m10::kWifiDefaultUdpPort;
        const bool is_wifi = !is_sim && m10::parseWifiEndpointSpec(port_name, wifi_bind_ip, wifi_port);
        std::string espnow_serial;
        const bool is_espnow = !is_sim && !is_wifi && m10::parseEspNowPortSpec(port_name, espnow_serial);
        // Serial port actually opened (the ESP-NOW dropdown entry wraps a plain COM port).
        const std::string link_name = is_espnow ? espnow_serial : port_name;

        std::string bound_ip;
        std::string conn_label;
        std::string active_label;

        if (is_sim) {
            std::cout << "Running in simulated M10 + BNO055 mode...\n";
            active_label = kSimulatedPortLabel;
            conn_label = "Connected: Simulated M10 + BNO055 Stream (10 Hz)";
        } else if (is_wifi) {
            std::cout << "Opening Wi-Fi UDP receiver on " << wifi_bind_ip << ":" << wifi_port
                      << " (ESP32 AP " << m10::kWifiDefaultApIp << ")...\n";
            if (!udp_.open(wifi_bind_ip, wifi_port, bound_ip, out_error)) {
                std::cerr << "Error: " << out_error << "\n";
                setDisconnectedStatus(out_error);
                return false;
            }
            active_label = port_name;
            if (bound_ip == wifi_bind_ip) {
                conn_label = "Connected: WiFi UDP " + bound_ip + ":" + std::to_string(wifi_port) +
                             " — waiting for ESP32 (" + m10::kWifiDefaultApIp + ")...";
            } else {
                conn_label = "Listening: WiFi UDP :" + std::to_string(wifi_port) +
                             " (0.0.0.0 — join ESP32-M10-LIDAR Wi-Fi for 10.10.1.2)";
            }
            std::cout << conn_label << "\n";
            imu_worker_.setExternalStatus(
                "WiFi",
                "IMU (WiFi): Listening on UDP :" + std::to_string(wifi_port) + " for ESP32 BNO055...");
        } else {
            std::cout << "Opening " << link_name << " at " << cfg_.baud_rate << " bps (8N1)...\n";
            if (!serial_.open(link_name, cfg_.baud_rate, out_error)) {
                std::cerr << "Error: " << out_error << "\n";
                setDisconnectedStatus(out_error);
                return false;
            }
            active_label = port_name;
            if (is_espnow) {
                std::cout << "Connected to ESP-NOW receiver on " << link_name
                          << ". Waiting for Sender ESP32 (M10 + BNO055)...\n";
                conn_label = "Connected: ESP-NOW Receiver " + link_name +
                             " — waiting for Sender ESP32...";
                imu_worker_.setExternalStatus(
                    "ESP-NOW " + link_name,
                    "IMU (ESP-NOW " + link_name + "): Listening for BNO055...");
            } else {
                std::cout << "Connected to " << link_name << ". Reading M10 point cloud stream...\n";
                conn_label = "Connected: " + link_name + " @ " + std::to_string(cfg_.baud_rate) + " bps (8N1)";
            }
        }

        {
            std::lock_guard<std::mutex> lock(state_.mtx);
            state_.latest_scan.clear();
            state_.raw_rx_ring.clear();
            state_.total_rx_bytes = 0;
            state_.raw_rx_start_offset = 0;
            ++state_.hex_revision;
            state_.speed_rpm = 0.0;
            state_.speed_hz = 0.0;
            state_.packet_count = 0;
            state_.scan_count = 0;
            state_.dropped_bytes = 0;
            state_.has_completed_scan = false;
            state_.reset_mappers_requested = true;
            state_.connected = true;
            state_.active_port = active_label;
            state_.connection_status = conn_label;
            ++state_.revision;
        }

        worker_running_.store(true);
        worker_thread_ = std::thread([this, is_sim, is_wifi, is_espnow, wifi_port, bound_ip, link_name]() {
            m10::M10StreamParser parser;
            m10::ScanAccumulator accumulator;
            m10::Slam2DMapper slam2d;
            m10::Tilt3DMapper tilt3d;
            std::vector<m10::M10Packet> packets;

            if (is_sim) {
                int sector = 0;
                const auto start_time = std::chrono::steady_clock::now();
                while (worker_running_.load() && g_running.load()) {
                    m10::MappingMode cur_mode;
                    {
                        std::lock_guard<std::mutex> lock(state_.mtx);
                        cur_mode = state_.mode;
                    }
                    const double elapsed =
                        std::chrono::duration<double>(std::chrono::steady_clock::now() - start_time).count();
                    auto raw_pkt = generateSimulatedPacket(sector++, elapsed, cur_mode, imu_worker_);
                    appendRawRxBytes(state_, raw_pkt.data(), raw_pkt.size());
                    packets.clear();
                    parser.feed(raw_pkt.data(), raw_pkt.size(), packets);
                    processPackets(packets, cfg_, parser, accumulator, slam2d, tilt3d, imu_worker_, state_);
                    std::this_thread::sleep_for(std::chrono::milliseconds(4));
                }
            } else if (is_wifi) {
                std::uint8_t rx_buf[2048];
                std::string sender_ip;
                std::uint16_t sender_port = 0;
                std::string err;
                bool received_lidar_data = false;

                while (worker_running_.load() && g_running.load()) {
                    const int n = udp_.receive(rx_buf, sizeof(rx_buf), sender_ip, sender_port, err);
                    if (n < 0) {
                        std::cerr << "\nWi-Fi UDP read error: " << err << "\n";
                        std::lock_guard<std::mutex> lock(state_.mtx);
                        state_.connected = false;
                        state_.active_port.clear();
                        state_.connection_status = "Wi-Fi UDP Error: " + err;
                        ++state_.revision;
                        break;
                    }
                    if (n == 0) {
                        continue;
                    }

                    const std::string peer_label = sender_ip.empty() ? std::string("ESP32") : sender_ip;
                    m10::WifiFrameView frame;
                    if (m10::parseWifiDatagram(rx_buf, static_cast<std::size_t>(n), frame)) {
                        if (frame.type == m10::WifiPacketType::LidarRaw && frame.payload_len > 0) {
                            if (!received_lidar_data) {
                                received_lidar_data = true;
                                std::lock_guard<std::mutex> lock(state_.mtx);
                                state_.connection_status =
                                    "Connected: WiFi UDP " + bound_ip + ":" + std::to_string(wifi_port) +
                                    " <- ESP32 (" + peer_label + ")";
                                ++state_.revision;
                            }
                            appendRawRxBytes(state_, frame.payload, frame.payload_len);
                            packets.clear();
                            parser.feed(frame.payload, frame.payload_len, packets);
                            processPackets(packets, cfg_, parser, accumulator, slam2d, tilt3d, imu_worker_, state_);
                        } else if (frame.type == m10::WifiPacketType::ImuQuat) {
                            m10::ImuSample imu_sample;
                            if (m10::parseWifiImuPayload(frame.payload, frame.payload_len, imu_sample)) {
                                imu_worker_.setExternalOrientation(imu_sample, "WiFi " + peer_label);
                            }
                        } else if (frame.type == m10::WifiPacketType::Heartbeat) {
                            m10::WifiHeartbeat hb;
                            if (m10::parseWifiHeartbeatPayload(frame.payload, frame.payload_len, hb)) {
                                if (!hb.bno_ok) {
                                    imu_worker_.setExternalStatus(
                                        "WiFi " + peer_label,
                                        "IMU (WiFi " + peer_label + "): BNO055 not detected on ESP32 I2C");
                                }
                                if (!received_lidar_data) {
                                    std::lock_guard<std::mutex> lock(state_.mtx);
                                    state_.connection_status =
                                        "Connected: WiFi UDP " + bound_ip + ":" + std::to_string(wifi_port) +
                                        " <- ESP32 (" + peer_label + ")" +
                                        (hb.lidar_active ? "" : " [waiting for M10 UART]");
                                    ++state_.revision;
                                }
                            }
                        }
                    } else if (n >= 2 &&
                               rx_buf[0] == m10::kHeaderByte0 &&
                               rx_buf[1] == m10::kHeaderByte1) {
                        // Fallback: raw unframed M10 LiDAR bytes over UDP
                        if (!received_lidar_data) {
                            received_lidar_data = true;
                            std::lock_guard<std::mutex> lock(state_.mtx);
                            state_.connection_status =
                                "Connected: WiFi UDP " + bound_ip + ":" + std::to_string(wifi_port) +
                                " <- " + peer_label + " (raw M10)";
                            ++state_.revision;
                        }
                        appendRawRxBytes(state_, rx_buf, static_cast<std::size_t>(n));
                        packets.clear();
                        parser.feed(rx_buf, static_cast<std::size_t>(n), packets);
                        processPackets(packets, cfg_, parser, accumulator, slam2d, tilt3d, imu_worker_, state_);
                    } else if (n >= 5) {
                        // Fallback: ASCII CSV BNO055 datagram ("QUAT,..." or "EULER,...")
                        m10::ImuSample imu_sample;
                        if (m10::parseBno055CsvLine(
                                std::string(reinterpret_cast<const char*>(rx_buf), static_cast<std::size_t>(n)),
                                imu_sample)) {
                            imu_worker_.setExternalOrientation(imu_sample, "WiFi " + peer_label);
                        }
                    }
                }
            } else {
                std::uint8_t rx_buf[4096];
                std::string err;
                m10::SerialBridgeStreamParser bridge_parser;
                std::vector<m10::SerialBridgeFrame> bridge_frames;
                bool bridge_mode = is_espnow; // ESP-NOW entry forces bridge framing (others auto-detect)
                bool bridge_lidar_received = false;

                auto handleBridgeFrames = [&]() {
                    for (const auto& f : bridge_frames) {
                        if (f.type == m10::WifiPacketType::LidarRaw && !f.payload.empty()) {
                            if (!bridge_lidar_received) {
                                bridge_lidar_received = true;
                                std::lock_guard<std::mutex> lock(state_.mtx);
                                state_.connection_status =
                                    "Connected: " + link_name + " (ESP-NOW Bridge: M10 + BNO055)";
                                ++state_.revision;
                            }
                            appendRawRxBytes(state_, f.payload.data(), f.payload.size());
                            packets.clear();
                            parser.feed(f.payload.data(), f.payload.size(), packets);
                            processPackets(packets, cfg_, parser, accumulator, slam2d, tilt3d, imu_worker_, state_);
                        } else if (f.type == m10::WifiPacketType::ImuQuat) {
                            m10::ImuSample imu_sample;
                            if (m10::parseWifiImuPayload(f.payload.data(), f.payload.size(), imu_sample)) {
                                imu_worker_.setExternalOrientation(imu_sample, "ESP-NOW " + link_name);
                            }
                        } else if (f.type == m10::WifiPacketType::Heartbeat) {
                            m10::WifiHeartbeat hb;
                            if (m10::parseWifiHeartbeatPayload(f.payload.data(), f.payload.size(), hb)) {
                                if (!hb.bno_ok) {
                                    imu_worker_.setExternalStatus(
                                        "ESP-NOW " + link_name,
                                        "IMU (ESP-NOW " + link_name + "): BNO055 not detected on Sender ESP32 I2C");
                                }
                                if (!bridge_lidar_received) {
                                    std::lock_guard<std::mutex> lock(state_.mtx);
                                    state_.connection_status =
                                        "Connected: " + link_name + " (ESP-NOW Bridge)" +
                                        (hb.lidar_active ? "" : " [waiting for M10 UART on Sender]");
                                    ++state_.revision;
                                }
                            }
                        }
                    }
                };

                while (worker_running_.load() && g_running.load()) {
                    const int n = serial_.read(rx_buf, sizeof(rx_buf), err);
                    if (n < 0) {
                        std::cerr << "\nSerial read error: " << err << "\n";
                        std::lock_guard<std::mutex> lock(state_.mtx);
                        state_.connected = false;
                        state_.active_port.clear();
                        state_.connection_status = "Read Error: " + err;
                        ++state_.revision;
                        break;
                    }
                    if (n == 0) {
                        continue;
                    }

                    bridge_frames.clear();
                    bridge_parser.feed(rx_buf, static_cast<std::size_t>(n), bridge_frames);

                    if (!bridge_mode && !bridge_frames.empty()) {
                        bridge_mode = true;
                        parser.reset();
                        accumulator.reset();
                        {
                            std::lock_guard<std::mutex> lock(state_.mtx);
                            state_.raw_rx_ring.clear();
                            state_.total_rx_bytes = 0;
                            state_.raw_rx_start_offset = 0;
                            ++state_.hex_revision;
                            state_.connection_status =
                                "Connected: " + link_name + " (ESP-NOW Bridge: M10 + BNO055)";
                            ++state_.revision;
                        }
                        imu_worker_.setExternalStatus(
                            "ESP-NOW " + link_name,
                            "IMU (ESP-NOW " + link_name + "): Listening for BNO055...");
                    }

                    if (bridge_mode) {
                        handleBridgeFrames();
                    } else {
                        appendRawRxBytes(state_, rx_buf, static_cast<std::size_t>(n));
                        packets.clear();
                        parser.feed(rx_buf, static_cast<std::size_t>(n), packets);
                        processPackets(packets, cfg_, parser, accumulator, slam2d, tilt3d, imu_worker_, state_);
                    }
                }
            }
        });

        return true;
    }

    void disconnect(const std::string& reason = "Disconnected — select WiFi UDP or a serial port and click Connect.") {
        stop();
        setDisconnectedStatus(reason);
    }

    void stop() {
        worker_running_.store(false);
        if (worker_thread_.joinable()) {
            worker_thread_.join();
        }
        serial_.close();
        udp_.close();
        imu_worker_.clearExternalSource();
    }

private:
    void setDisconnectedStatus(const std::string& msg) {
        std::lock_guard<std::mutex> lock(state_.mtx);
        state_.connected = false;
        state_.active_port.clear();
        state_.speed_rpm = 0.0;
        state_.speed_hz = 0.0;
        state_.connection_status = msg;
        ++state_.revision;
    }

    const AppConfig& cfg_;
    SharedLidarState& state_;
    m10::Bno055Worker& imu_worker_;
    m10::SerialPort serial_;
    m10::UdpReceiver udp_;
    std::atomic<bool> worker_running_{false};
    std::thread worker_thread_;
};

std::vector<std::string> buildPortDropdownList(const std::string& preferred_port, bool include_special_sources) {
    std::vector<std::string> ports = m10::enumerateSerialPorts();
    std::string dummy_ip;
    std::uint16_t dummy_port = 0;
    const bool preferred_is_wifi = m10::parseWifiEndpointSpec(preferred_port, dummy_ip, dummy_port);
    std::string dummy_serial;
    const bool preferred_is_espnow = m10::parseEspNowPortSpec(preferred_port, dummy_serial);

    if (!preferred_port.empty() &&
        !equalsIgnoreCase(preferred_port, kSimulatedPortLabel) &&
        !preferred_is_wifi && !preferred_is_espnow) {
        const bool already_present = std::any_of(
            ports.begin(), ports.end(),
            [&](const std::string& p) { return equalsIgnoreCase(p, preferred_port); });
        if (!already_present) {
            ports.push_back(preferred_port);
            m10::sortSerialPortNames(ports);
        }
    }

    if (include_special_sources) {
        std::vector<std::string> combined;
        if (preferred_is_wifi && !equalsIgnoreCase(preferred_port, m10::kWifiDefaultDropdownLabel)) {
            combined.push_back(preferred_port);
        }
        combined.push_back(m10::kWifiDefaultDropdownLabel);
        // One-click "ESP-NOW Receiver (COMx)" entry for every serial port, listed before the
        // plain COM ports (which remain available for a direct M10 / auto-detected bridge).
        bool preferred_espnow_listed = !preferred_is_espnow;
        for (const auto& p : ports) {
            const std::string label = m10::formatEspNowPortLabel(p);
            if (preferred_is_espnow && equalsIgnoreCase(label, preferred_port)) {
                preferred_espnow_listed = true;
            }
            combined.push_back(label);
        }
        if (!preferred_espnow_listed) {
            combined.push_back(preferred_port);
        }
        combined.insert(combined.end(), ports.begin(), ports.end());
        combined.push_back(kSimulatedPortLabel);
        return combined;
    }
    return ports;
}

void addReferenceGrid(pcl::visualization::PCLVisualizer& viewer) {
    const std::vector<float> radii = {1.0f, 2.0f, 4.0f, 6.0f, 8.0f, 10.0f};
    constexpr int kSegments = 96;

    for (float radius : radii) {
        auto ring = std::make_shared<pcl::PointCloud<pcl::PointXYZ>>();
        ring->points.reserve(kSegments);
        for (int i = 0; i < kSegments; ++i) {
            const double angle = (2.0 * kPi * i) / static_cast<double>(kSegments);
            ring->points.emplace_back(
                radius * static_cast<float>(std::cos(angle)),
                radius * static_cast<float>(std::sin(angle)),
                -0.01f);
        }
        const std::string id = "range_ring_" + std::to_string(static_cast<int>(radius));
        viewer.addPolygon<pcl::PointXYZ>(ring, 0.25, 0.30, 0.36, id);
        viewer.setShapeRenderingProperties(
            pcl::visualization::PCL_VISUALIZER_LINE_WIDTH, 1.0, id);

        pcl::PointXYZ label_pos(radius + 0.08f, 0.08f, 0.0f);
        const std::string label = std::to_string(static_cast<int>(radius)) + "m";
        viewer.addText3D(label, label_pos, 0.18, 0.45, 0.52, 0.60, "ring_label_" + label);
    }

    viewer.addLine(pcl::PointXYZ(-10.0f, 0.0f, -0.01f), pcl::PointXYZ(10.0f, 0.0f, -0.01f),
                   0.22, 0.25, 0.30, "axis_x_line");
    viewer.addLine(pcl::PointXYZ(0.0f, -10.0f, -0.01f), pcl::PointXYZ(0.0f, 10.0f, -0.01f),
                   0.22, 0.25, 0.30, "axis_y_line");

    viewer.addCoordinateSystem(0.5, "lidar_origin");
}

void setTopDownCamera(pcl::visualization::PCLVisualizer& viewer) {
    viewer.setCameraPosition(
        0.0, 0.0, 12.0,
        0.0, 0.0, 0.0,
        0.0, 1.0, 0.0);
}

void setIsometric3DCamera(pcl::visualization::PCLVisualizer& viewer) {
    viewer.setCameraPosition(
        7.5, -7.5, 5.5,
        0.0, 0.0, 0.2,
        0.0, 0.0, 1.0);
}

std::string formatImuBarText(const m10::Bno055Worker& imu_worker) {
    if (!imu_worker.isConnected()) {
        return imu_worker.statusText();
    }
    const m10::ImuSample s = imu_worker.latestRelativeSample();
    if (!s.valid) {
        return imu_worker.statusText() + " — waiting for orientation...";
    }
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(1)
        << "IMU (" << imu_worker.activePort() << "):  "
        << "Yaw: " << std::showpos << s.yaw_deg << " deg   "
        << "Pitch: " << s.pitch_deg << " deg   "
        << "Roll: " << s.roll_deg << " deg   "
        << std::noshowpos
        << "Cal(S/G/A/M): "
        << static_cast<int>(s.cal_sys) << "/"
        << static_cast<int>(s.cal_gyro) << "/"
        << static_cast<int>(s.cal_accel) << "/"
        << static_cast<int>(s.cal_mag);
    return oss.str();
}

} // namespace

int main(int argc, char** argv) {
    AppConfig cfg;
    if (!parseArgs(argc, argv, cfg)) {
        return 0;
    }

    std::signal(SIGINT, signalHandler);

    SharedLidarState state;
    state.mode = cfg.mode;
    state.output_pcd = cfg.output_pcd;

    m10::Bno055Worker imu_worker;
    if (!cfg.imu_port.empty() && !cfg.simulate) {
        std::string imu_err;
        if (!imu_worker.connect(cfg.imu_port, cfg.imu_protocol, cfg.imu_baud, imu_err)) {
            std::cerr << "IMU Warning: " << imu_err << "\n";
        }
    }

    LidarAcquisitionWorker worker(cfg, state, imu_worker);
    std::string initial_port;
    if (cfg.simulate) {
        initial_port = kSimulatedPortLabel;
    } else if (cfg.port_specified) {
        initial_port = cfg.port;
    } else {
        initial_port = m10::formatWifiEndpointLabel(cfg.wifi_bind_ip, cfg.wifi_udp_port);
    }

    if (cfg.no_gui) {
        std::string err;
        if (!worker.connect(initial_port, err)) {
            std::cerr << "Tip: pass --port <PORT> to select another port, or --simulate to test.\n";
            return 1;
        }
        std::cout << "Running in headless (--no-gui) mode [" << mappingModeName(cfg.mode)
                  << "]. Press Ctrl+C to stop and save PCD.\n";
        while (g_running.load()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    } else {
        m10::GuiWindow gui;
        std::unique_ptr<pcl::visualization::PCLVisualizer> viewer;

        auto triggerSave = [&](const std::string& path_override) {
            std::vector<m10::LidarPoint> snapshot;
            std::string target_path;
            {
                std::lock_guard<std::mutex> lock(state.mtx);
                if (!path_override.empty()) {
                    state.output_pcd = path_override;
                }
                target_path = state.output_pcd;
                snapshot = activePointsLocked(state);
            }
            std::string status;
            savePointCloudToPcd(target_path, snapshot, cfg.ascii_pcd, status);
            std::lock_guard<std::mutex> lock(state.mtx);
            state.last_save_status = status;
            ++state.revision;
        };

        auto syncGuiTitleAndState = [&]() {
            bool is_conn = false;
            std::string act_port;
            m10::MappingMode cur_mode;
            {
                std::lock_guard<std::mutex> lock(state.mtx);
                is_conn = state.connected;
                act_port = state.active_port;
                cur_mode = state.mode;
            }
            gui.setConnectionState(is_conn, act_port);
            gui.setImuConnectionState(imu_worker.isConnected(), imu_worker.activePort());
            if (is_conn && !act_port.empty()) {
                gui.setWindowTitle(
                    "LeiShen M10 LiDAR Viewer (" + act_port + ") — " + mappingModeName(cur_mode));
            } else {
                gui.setWindowTitle("LeiShen M10 LiDAR Viewer (Disconnected)");
            }
        };

        auto applyModeChange = [&](int mode_idx) {
            const auto new_mode = static_cast<m10::MappingMode>(std::clamp(mode_idx, 0, 3));
            {
                std::lock_guard<std::mutex> lock(state.mtx);
                state.mode = new_mode;
                if (new_mode == m10::MappingMode::Accumulate && state.accumulated_points.empty()) {
                    state.accumulated_points = state.latest_scan;
                }
                if (new_mode == m10::MappingMode::Slam2D || new_mode == m10::MappingMode::TiltSweep3D) {
                    state.reset_mappers_requested = true;
                    state.slam_map_points.clear();
                    state.slam_trajectory.clear();
                    state.tilt3d_points.clear();
                }
                ++state.revision;
            }
            if (viewer) {
                if (new_mode == m10::MappingMode::TiltSweep3D) {
                    setIsometric3DCamera(*viewer);
                } else {
                    setTopDownCamera(*viewer);
                }
                gui.render();
            }
            syncGuiTitleAndState();
        };

        m10::GuiCallbacks callbacks;
        callbacks.on_refresh_ports = [&]() {
            const std::string cur_lidar = gui.selectedPort();
            const std::string cur_imu = gui.selectedImuPort();
            gui.setPortList(buildPortDropdownList(cur_lidar, true), cur_lidar);
            gui.setImuPortList(buildPortDropdownList(cur_imu, false), cur_imu);
            syncGuiTitleAndState();
        };
        callbacks.on_connect_or_disconnect = [&](const std::string& chosen_port) {
            bool currently_connected = false;
            std::string current_active;
            {
                std::lock_guard<std::mutex> lock(state.mtx);
                currently_connected = state.connected;
                current_active = state.active_port;
            }
            if (currently_connected && equalsIgnoreCase(chosen_port, current_active)) {
                worker.disconnect();
            } else {
                std::string err;
                worker.connect(chosen_port, err);
            }
            syncGuiTitleAndState();
        };
        callbacks.on_imu_connect_or_disconnect = [&](const std::string& chosen_imu_port, int proto_idx) {
            if (imu_worker.isConnected() &&
                equalsIgnoreCase(chosen_imu_port, imu_worker.activePort())) {
                imu_worker.disconnect();
            } else {
                std::string err;
                const auto proto = (proto_idx == 1) ? m10::ImuProtocol::NativeUart
                                                    : m10::ImuProtocol::CsvBridge;
                imu_worker.connect(chosen_imu_port, proto, cfg.imu_baud, err);
            }
            gui.setImuStatusText(formatImuBarText(imu_worker));
            syncGuiTitleAndState();
        };
        callbacks.on_imu_zero = [&]() {
            imu_worker.tare();
            gui.setImuStatusText(formatImuBarText(imu_worker));
        };
        callbacks.on_mapping_mode_changed = [&](int mode_idx) {
            applyModeChange(mode_idx);
        };
        callbacks.on_save_pcd = [&]() {
            triggerSave("");
        };
        callbacks.on_save_pcd_as = [&](const std::string& new_path) {
            triggerSave(new_path);
        };
        callbacks.on_clear_points = [&]() {
            std::lock_guard<std::mutex> lock(state.mtx);
            state.accumulated_points.clear();
            state.slam_map_points.clear();
            state.slam_trajectory.clear();
            state.tilt3d_points.clear();
            state.reset_mappers_requested = true;
            ++state.revision;
        };
        callbacks.on_reset_view = [&]() {
            if (viewer) {
                m10::MappingMode cur_mode;
                {
                    std::lock_guard<std::mutex> lock(state.mtx);
                    cur_mode = state.mode;
                }
                if (cur_mode == m10::MappingMode::TiltSweep3D) {
                    setIsometric3DCamera(*viewer);
                } else {
                    setTopDownCamera(*viewer);
                }
                gui.render();
            }
        };
        callbacks.on_clear_hex_console = [&]() {
            std::lock_guard<std::mutex> lock(state.mtx);
            state.raw_rx_ring.clear();
            state.raw_rx_start_offset = state.total_rx_bytes;
            ++state.hex_revision;
        };

        if (!gui.create("LeiShen M10 LiDAR Point Cloud Viewer", 1280, 880, std::move(callbacks))) {
            std::cerr << "Error: Failed to create GUI window.\n";
            return 1;
        }

        // Populate detected serial ports in both LiDAR and IMU dropdowns
        gui.setPortList(buildPortDropdownList(initial_port, true), initial_port);
        const auto imu_ports = buildPortDropdownList(cfg.imu_port, false);
        std::string initial_imu_sel = cfg.imu_port;
        if (initial_imu_sel.empty()) {
            for (const auto& p : imu_ports) {
                if (!equalsIgnoreCase(p, initial_port)) {
                    initial_imu_sel = p;
                    break;
                }
            }
        }
        gui.setImuPortList(imu_ports, initial_imu_sel);
        gui.setImuProtocol(cfg.imu_protocol == m10::ImuProtocol::NativeUart ? 1 : 0);
        gui.setMappingMode(static_cast<int>(cfg.mode));
        gui.show();

        auto renderer = vtkSmartPointer<vtkRenderer>::New();
        auto render_window = gui.renderWindow();
        auto interactor = gui.interactor();

        viewer = std::make_unique<pcl::visualization::PCLVisualizer>(
            renderer, render_window, "M10 LiDAR", /*create_interactor=*/false);
        viewer->setupInteractor(interactor, render_window);
        gui.initializeInteractor();

        viewer->setBackgroundColor(0.06, 0.07, 0.09);
        addReferenceGrid(*viewer);
        if (cfg.mode == m10::MappingMode::TiltSweep3D) {
            setIsometric3DCamera(*viewer);
        } else {
            setTopDownCamera(*viewer);
        }

        auto display_cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZRGB>>();
        viewer->addPointCloud<pcl::PointXYZRGB>(display_cloud, "lidar_cloud");
        viewer->setPointCloudRenderingProperties(
            pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 4.0, "lidar_cloud");

        viewer->addText("Initializing...", 12, 64, 14, 0.92, 0.95, 1.0, "hud_status");
        viewer->addText(
            "[1-4] Mode  [S] Save PCD  [C] Clear Map  [Z] Zero IMU  [R] Reset View  [Q] Save & Quit",
            12, 14, 13, 0.72, 0.78, 0.85, "hud_controls");
        viewer->addText("", 12, 38, 13, 0.45, 0.95, 0.65, "hud_save");

        std::atomic<bool> kb_save_requested{false};
        std::atomic<bool> kb_reset_requested{false};
        std::atomic<bool> kb_zero_imu_requested{false};
        std::atomic<int> kb_mode_requested{-1};

        viewer->registerKeyboardCallback(
            [&](const pcl::visualization::KeyboardEvent& event) {
                if (!event.keyDown()) {
                    return;
                }
                const std::string key = event.getKeySym();
                if (key == "s" || key == "S") {
                    kb_save_requested.store(true);
                } else if (key == "1") {
                    kb_mode_requested.store(0);
                } else if (key == "2") {
                    kb_mode_requested.store(1);
                } else if (key == "3") {
                    kb_mode_requested.store(2);
                } else if (key == "4") {
                    kb_mode_requested.store(3);
                } else if (key == "c" || key == "C") {
                    std::lock_guard<std::mutex> lock(state.mtx);
                    state.accumulated_points.clear();
                    state.slam_map_points.clear();
                    state.slam_trajectory.clear();
                    state.tilt3d_points.clear();
                    state.reset_mappers_requested = true;
                    ++state.revision;
                } else if (key == "z" || key == "Z") {
                    kb_zero_imu_requested.store(true);
                } else if (key == "r" || key == "R") {
                    kb_reset_requested.store(true);
                } else if (key == "q" || key == "Q") {
                    g_running.store(false);
                }
            });

        {
            std::string err;
            worker.connect(initial_port, err);
            syncGuiTitleAndState();
        }

        gui.render();

        std::uint64_t last_rendered_revision = 0;
        std::uint64_t last_rendered_hex_revision = 0;
        std::uint64_t last_rate_rx_bytes = 0;
        double current_rx_kbps = 0.0;
        auto last_ui_refresh = std::chrono::steady_clock::now() - std::chrono::milliseconds(200);
        bool last_gui_connected = false;
        std::string last_gui_active_port;
        std::size_t drawn_traj_segments = 0;
        bool has_pose_sphere = false;

        auto clearTrajectoryVisuals = [&]() {
            for (std::size_t i = 0; i < drawn_traj_segments; ++i) {
                viewer->removeShape("traj_seg_" + std::to_string(i));
            }
            drawn_traj_segments = 0;
            if (has_pose_sphere) {
                viewer->removeShape("lidar_pose_marker");
                has_pose_sphere = false;
            }
        };

        while (g_running.load() && gui.pumpEvents(16)) {
            const int req_mode = kb_mode_requested.exchange(-1);
            if (req_mode >= 0) {
                gui.setMappingMode(req_mode);
                applyModeChange(req_mode);
            }

            if (kb_zero_imu_requested.exchange(false)) {
                imu_worker.tare();
                gui.setImuStatusText(formatImuBarText(imu_worker));
            }

            if (kb_reset_requested.exchange(false)) {
                m10::MappingMode cur_mode;
                {
                    std::lock_guard<std::mutex> lock(state.mtx);
                    cur_mode = state.mode;
                }
                if (cur_mode == m10::MappingMode::TiltSweep3D) {
                    setIsometric3DCamera(*viewer);
                } else {
                    setTopDownCamera(*viewer);
                }
                gui.render();
            }

            if (kb_save_requested.exchange(false)) {
                triggerSave("");
            }

            std::uint64_t current_rev = 0;
            std::vector<m10::LidarPoint> points_to_draw;
            std::vector<m10::Pose2D> traj_copy;
            m10::SlamStats slam_stats_copy{};
            double rpm = 0.0;
            double hz = 0.0;
            std::size_t pkt_cnt = 0;
            std::size_t scan_cnt = 0;
            m10::MappingMode cur_mode = m10::MappingMode::LiveScan;
            bool is_conn = false;
            std::string act_port;
            std::string out_pcd;
            std::string conn_status;
            std::string save_status;

            {
                std::lock_guard<std::mutex> lock(state.mtx);
                current_rev = state.revision;
                if (current_rev != last_rendered_revision) {
                    cur_mode = state.mode;
                    points_to_draw = activePointsLocked(state);
                    traj_copy = state.slam_trajectory;
                    slam_stats_copy = state.slam_stats;
                    rpm = state.speed_rpm;
                    hz = state.speed_hz;
                    pkt_cnt = state.packet_count;
                    scan_cnt = state.scan_count;
                    is_conn = state.connected;
                    act_port = state.active_port;
                    out_pcd = state.output_pcd;
                    conn_status = state.connection_status;
                    save_status = state.last_save_status;
                }
            }

            if (current_rev != last_rendered_revision) {
                last_rendered_revision = current_rev;

                if (is_conn != last_gui_connected || act_port != last_gui_active_port) {
                    last_gui_connected = is_conn;
                    last_gui_active_port = act_port;
                    syncGuiTitleAndState();
                }

                const bool color_by_height = (cur_mode == m10::MappingMode::TiltSweep3D);
                display_cloud = toPclXyzRgb(points_to_draw, color_by_height);
                viewer->updatePointCloud<pcl::PointXYZRGB>(display_cloud, "lidar_cloud");

                // Draw live SLAM trajectory & sensor pose marker when in 2D Moving SLAM mode
                if (cur_mode == m10::MappingMode::Slam2D && !traj_copy.empty()) {
                    if (traj_copy.size() < drawn_traj_segments + 1) {
                        clearTrajectoryVisuals();
                    }
                    for (std::size_t i = drawn_traj_segments; i + 1 < traj_copy.size(); ++i) {
                        const pcl::PointXYZ p0(
                            static_cast<float>(traj_copy[i].x),
                            static_cast<float>(traj_copy[i].y), 0.02f);
                        const pcl::PointXYZ p1(
                            static_cast<float>(traj_copy[i + 1].x),
                            static_cast<float>(traj_copy[i + 1].y), 0.02f);
                        const std::string seg_id = "traj_seg_" + std::to_string(i);
                        viewer->addLine(p0, p1, 1.0, 0.25, 0.75, seg_id);
                        viewer->setShapeRenderingProperties(
                            pcl::visualization::PCL_VISUALIZER_LINE_WIDTH, 2.5, seg_id);
                    }
                    drawn_traj_segments = (traj_copy.size() > 0) ? (traj_copy.size() - 1) : 0;

                    const pcl::PointXYZ cur_pos(
                        static_cast<float>(slam_stats_copy.pose.x),
                        static_cast<float>(slam_stats_copy.pose.y), 0.04f);
                    if (has_pose_sphere) {
                        viewer->removeShape("lidar_pose_marker");
                    }
                    viewer->addSphere(cur_pos, 0.08, 1.0, 0.92, 0.2, "lidar_pose_marker");
                    has_pose_sphere = true;
                } else if (drawn_traj_segments > 0 || has_pose_sphere) {
                    clearTrajectoryVisuals();
                }

                std::ostringstream hud;
                hud << conn_status << "\n"
                    << std::fixed << std::setprecision(1)
                    << "Speed: " << rpm << " RPM (" << std::setprecision(2) << hz << " Hz)  |  "
                    << "Points: " << display_cloud->size() << "  |  "
                    << "Scans: " << scan_cnt << "  |  "
                    << "Packets: " << pkt_cnt << "\n"
                    << "Mode: " << mappingModeName(cur_mode);

                if (cur_mode == m10::MappingMode::Slam2D) {
                    hud << " (" << (slam_stats_copy.imu_assisted ? "IMU+ICP" : "LiDAR-ICP") << ")"
                        << "  |  Pose: (" << std::setprecision(2) << slam_stats_copy.pose.x << "m, "
                        << slam_stats_copy.pose.y << "m, "
                        << std::setprecision(1) << (slam_stats_copy.pose.yaw_rad * kRadToDeg) << " deg)"
                        << (slam_stats_copy.tracking_ok ? "" : "  [TRACKING LOST]");
                } else if (cur_mode == m10::MappingMode::TiltSweep3D && !imu_worker.isConnected()) {
                    hud << "  [Connect BNO055 IMU above to sweep in 3D]";
                }
                hud << "  |  Output: " << out_pcd;

                viewer->updateText(hud.str(), 12, 64, 14, 0.92, 0.95, 1.0, "hud_status");
                viewer->updateText(save_status, 12, 38, 13, 0.45, 0.95, 0.65, "hud_save");

                gui.render();
            }

            // Refresh Hex Console & IMU toolbar status at ~6 Hz
            const auto now = std::chrono::steady_clock::now();
            const double elapsed_sec = std::chrono::duration<double>(now - last_ui_refresh).count();
            if (elapsed_sec >= 0.15) {
                gui.setImuStatusText(formatImuBarText(imu_worker));
                gui.setImuConnectionState(imu_worker.isConnected(), imu_worker.activePort());

                std::uint64_t cur_hex_rev = 0;
                std::uint64_t total_rx = 0;
                std::uint64_t start_off = 0;
                bool hex_conn = false;
                std::string hex_port;
                std::vector<std::uint8_t> raw_copy;

                {
                    std::lock_guard<std::mutex> lock(state.mtx);
                    cur_hex_rev = state.hex_revision;
                    total_rx = state.total_rx_bytes;
                    start_off = state.raw_rx_start_offset;
                    hex_conn = state.connected;
                    hex_port = state.active_port;
                    if (gui.isHexConsoleVisible() && !gui.isHexConsolePaused() &&
                        cur_hex_rev != last_rendered_hex_revision) {
                        raw_copy.assign(state.raw_rx_ring.begin(), state.raw_rx_ring.end());
                    }
                }

                if (total_rx >= last_rate_rx_bytes) {
                    current_rx_kbps =
                        static_cast<double>(total_rx - last_rate_rx_bytes) / (elapsed_sec * 1024.0);
                } else {
                    current_rx_kbps = 0.0;
                }
                last_rate_rx_bytes = total_rx;
                last_ui_refresh = now;

                if (gui.isHexConsoleVisible()) {
                    std::string tmp_ip;
                    std::uint16_t tmp_port = 0;
                    const bool is_wifi_hex = m10::parseWifiEndpointSpec(hex_port, tmp_ip, tmp_port);
                    std::ostringstream hdr;
                    hdr << (is_wifi_hex ? "Wi-Fi UDP RX Hex Console" : "Serial RX Hex Console");
                    if (hex_conn && !hex_port.empty()) {
                        hdr << " (" << hex_port << ")";
                    } else {
                        hdr << " (Disconnected)";
                    }
                    hdr << "  |  Total RX: " << total_rx << " bytes"
                        << "  |  Rate: " << std::fixed << std::setprecision(1) << current_rx_kbps << " KB/s";
                    if (gui.isHexConsolePaused()) {
                        hdr << "  [PAUSED]";
                    }
                    gui.setHexConsoleHeader(hdr.str());

                    if (!gui.isHexConsolePaused() && cur_hex_rev != last_rendered_hex_revision) {
                        last_rendered_hex_revision = cur_hex_rev;
                        if (raw_copy.empty()) {
                            const std::string wait_msg = hex_conn
                                ? ("Waiting for raw M10 bytes on " + hex_port + "...\r\n")
                                : "Disconnected. Select WiFi UDP (10.10.1.2:5000) or a COM port and click Connect.\r\n";
                            gui.setHexConsoleText(wait_msg, false);
                        } else {
                            gui.setHexConsoleText(
                                m10::formatHexDump(raw_copy.data(), raw_copy.size(), start_off),
                                true);
                        }
                    }
                }
            }
        }

        g_running.store(false);

        viewer.reset();
        interactor = nullptr;
        render_window = nullptr;
        gui.close();
    }

    worker.stop();
    imu_worker.stop();

    std::vector<m10::LidarPoint> final_points;
    std::string final_path;
    {
        std::lock_guard<std::mutex> lock(state.mtx);
        final_path = state.output_pcd;
        final_points = activePointsLocked(state);
    }

    if (!final_points.empty()) {
        std::string status;
        savePointCloudToPcd(final_path, final_points, cfg.ascii_pcd, status);
    } else {
        std::cout << "No valid LiDAR points received; PCD file not written.\n";
    }

    return 0;
}
