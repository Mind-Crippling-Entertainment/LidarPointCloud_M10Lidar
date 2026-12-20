#include "gui_window.hpp"
#include "m10_protocol.hpp"
#include "serial_port.hpp"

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

struct AppConfig {
    std::string port = m10::defaultSerialPort(); // COM3 on Windows, /dev/ttyUSB0 on Linux
    std::uint32_t baud_rate = m10::kDefaultBaudRate; // 460800 bps per M10 PDF Section 2.1
    std::string output_pcd = "lidar_pointcloud.pcd";
    bool ascii_pcd = false;
    bool accumulate_mode = false;
    bool simulate = false;
    bool no_gui = false;
    std::size_t max_accumulated_points = 200000;
    std::size_t save_every_scans = 0; // 0 = auto-save on first scan, manual Save/'S', and exit
    std::size_t max_scans = 0;        // 0 = run indefinitely until window closed / Ctrl+C
};

void printUsage(const char* exe_name) {
    std::cout
        << "LeiShen M10 LiDAR Point Cloud Builder & Visualizer\n"
        << "Usage: " << exe_name << " [options]\n\n"
        << "Options:\n"
        << "  --port <NAME>           Initial serial port (default: " << m10::defaultSerialPort() << ")\n"
        << "  --baud <RATE>           Baud rate (default: 460800)\n"
        << "  --output <FILE.pcd>     Output PCL .pcd file path (default: lidar_pointcloud.pcd)\n"
        << "  --ascii                 Save PCD in ASCII format instead of binary\n"
        << "  --accumulate            Accumulate scans instead of showing single 360-deg frame\n"
        << "  --max-accumulated <N>   Max points kept in accumulate mode (default: 200000)\n"
        << "  --save-every <N>        Auto-save PCD every N completed 360-deg scans\n"
        << "  --max-scans <N>         Stop automatically after N completed 360-deg scans\n"
        << "  --no-gui                Run without visual window (headless capture to PCD)\n"
        << "  --simulate              Start in simulated M10 serial stream mode\n"
        << "  -h, --help              Show this help message\n";
}

bool parseArgs(int argc, char** argv, AppConfig& cfg) {
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "-h" || arg == "--help") {
            printUsage(argv[0]);
            return false;
        } else if (arg == "--port" && i + 1 < argc) {
            cfg.port = argv[++i];
        } else if (arg == "--baud" && i + 1 < argc) {
            cfg.baud_rate = static_cast<std::uint32_t>(std::stoul(argv[++i]));
        } else if (arg == "--output" && i + 1 < argc) {
            cfg.output_pcd = argv[++i];
        } else if (arg == "--ascii") {
            cfg.ascii_pcd = true;
        } else if (arg == "--accumulate") {
            cfg.accumulate_mode = true;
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

// Map distance in meters to an intuitive RGB gradient (cyan -> green -> yellow -> red)
void distanceToRgb(float dist_m, std::uint8_t& r, std::uint8_t& g, std::uint8_t& b) {
    const float clamped = std::clamp(dist_m / 10.0f, 0.0f, 1.0f);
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

pcl::PointCloud<pcl::PointXYZRGB>::Ptr toPclXyzRgb(const std::vector<m10::LidarPoint>& pts) {
    auto cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZRGB>>();
    cloud->points.reserve(pts.size());
    for (const auto& p : pts) {
        pcl::PointXYZRGB pt;
        pt.x = p.x;
        pt.y = p.y;
        pt.z = p.z;
        distanceToRgb(p.distance_m, pt.r, pt.g, pt.b);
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
    static constexpr std::size_t kMaxHexRingBytes = 2048; // 128 lines x 16 bytes/line

    std::mutex mtx;
    std::vector<m10::LidarPoint> latest_scan;
    std::vector<m10::LidarPoint> accumulated_points;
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
    bool accumulate_mode = false;
    bool connected = false;
    std::string active_port;
    std::string output_pcd = "lidar_pointcloud.pcd";
    std::string connection_status = "Disconnected — select a COM port and click Connect.";
    std::string last_save_status;
    bool saved_initial_pcd = false;
};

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

// Generates realistic M10 90-byte packets for a 7m x 5m room with two pillars and a moving target
std::array<std::uint8_t, m10::kPacketSize> generateSimulatedPacket(
    int sector_idx,
    double sim_time_sec) {
    const std::uint16_t raw_angle = static_cast<std::uint16_t>((sector_idx % 24) * 1500);
    const std::uint16_t raw_speed_time = 4200; // ~595.24 RPM / ~10 Hz (PDF example)

    std::array<std::uint16_t, m10::kPointsPerPacket> distances{};

    constexpr double x_min = -3.5, x_max = 3.5;
    constexpr double y_min = -2.5, y_max = 2.5;

    const double obs_x = 1.4 * std::cos(sim_time_sec * 0.6);
    const double obs_y = 1.4 * std::sin(sim_time_sec * 0.6);
    constexpr double obs_r = 0.22;

    constexpr double p1_x = -1.6, p1_y = 1.1, p1_r = 0.25;
    constexpr double p2_x = 1.8, p2_y = -1.2, p2_r = 0.30;

    auto rayCircleHit = [](double dx, double dy, double cx, double cy, double r) -> double {
        const double b = -(dx * cx + dy * cy);
        const double c = cx * cx + cy * cy - r * r;
        const double disc = b * b - c;
        if (disc < 0.0) {
            return 1e9;
        }
        const double t = -b - std::sqrt(disc);
        return (t > 0.05) ? t : 1e9;
    };

    const double start_deg = static_cast<double>(raw_angle) / 100.0;
    for (std::size_t i = 0; i < m10::kPointsPerPacket; ++i) {
        const double angle_rad = (start_deg + static_cast<double>(i) * m10::kAngleStepDeg) * (kPi / 180.0);
        const double dx = std::cos(angle_rad);
        const double dy = std::sin(angle_rad);

        double dist = 1e9;
        if (std::abs(dx) > 1e-6) {
            const double tx = (dx > 0.0 ? x_max : x_min) / dx;
            if (tx > 0.0) dist = std::min(dist, tx);
        }
        if (std::abs(dy) > 1e-6) {
            const double ty = (dy > 0.0 ? y_max : y_min) / dy;
            if (ty > 0.0) dist = std::min(dist, ty);
        }

        dist = std::min(dist, rayCircleHit(dx, dy, obs_x, obs_y, obs_r));
        dist = std::min(dist, rayCircleHit(dx, dy, p1_x, p1_y, p1_r));
        dist = std::min(dist, rayCircleHit(dx, dy, p2_x, p2_y, p2_r));

        const auto mm = static_cast<std::uint16_t>(std::clamp(dist * 1000.0, 50.0, 25000.0));
        distances[i] = mm;
    }

    return m10::serializePacket(raw_angle, raw_speed_time, distances);
}

void processPackets(
    const std::vector<m10::M10Packet>& packets,
    const AppConfig& cfg,
    m10::M10StreamParser& parser,
    m10::ScanAccumulator& accumulator,
    SharedLidarState& state) {
    if (packets.empty()) {
        return;
    }

    for (const auto& pkt : packets) {
        std::vector<m10::LidarPoint> completed_scan;
        const bool scan_done = accumulator.addPacket(pkt, completed_scan);

        bool should_auto_save = false;
        std::vector<m10::LidarPoint> snapshot_to_save;
        std::string save_path;

        {
            std::lock_guard<std::mutex> lock(state.mtx);
            state.speed_rpm = pkt.speed_rpm;
            state.speed_hz = pkt.speed_hz;
            state.packet_count = parser.parsedPackets();
            state.dropped_bytes = parser.droppedBytes();

            if (scan_done) {
                ++state.scan_count;
                state.has_completed_scan = true;
                state.latest_scan = std::move(completed_scan);

                if (state.accumulate_mode) {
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
                }

                const bool hit_first_scan = !state.saved_initial_pcd && cfg.save_every_scans == 0;
                const bool hit_periodic =
                    cfg.save_every_scans > 0 && (state.scan_count % cfg.save_every_scans == 0);
                if (hit_first_scan || hit_periodic) {
                    should_auto_save = true;
                    state.saved_initial_pcd = true;
                    save_path = state.output_pcd;
                    snapshot_to_save = state.accumulate_mode ? state.accumulated_points
                                                             : state.latest_scan;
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

// Manages dynamic connection/disconnection/switching between COM ports (or simulation)
class LidarAcquisitionWorker {
public:
    LidarAcquisitionWorker(const AppConfig& cfg, SharedLidarState& state)
        : cfg_(cfg), state_(state) {}

    ~LidarAcquisitionWorker() {
        stop();
    }

    bool connect(const std::string& port_name, std::string& out_error) {
        stop();

        if (port_name.empty()) {
            out_error = "Please select or enter a COM port name (e.g. COM3).";
            setDisconnectedStatus(out_error);
            return false;
        }

        const bool is_sim = equalsIgnoreCase(port_name, kSimulatedPortLabel);
        if (!is_sim) {
            std::cout << "Opening " << port_name << " at " << cfg_.baud_rate << " bps (8N1)...\n";
            if (!serial_.open(port_name, cfg_.baud_rate, out_error)) {
                std::cerr << "Error: " << out_error << "\n";
                setDisconnectedStatus(out_error);
                return false;
            }
            std::cout << "Connected to " << port_name << ". Reading M10 point cloud stream...\n";
        } else {
            std::cout << "Running in simulated M10 mode (virtual 90-byte protocol stream)...\n";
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
            state_.connected = true;
            state_.active_port = is_sim ? kSimulatedPortLabel : port_name;
            state_.connection_status = is_sim
                ? "Connected: Simulated M10 Stream (10 Hz)"
                : ("Connected: " + port_name + " @ " + std::to_string(cfg_.baud_rate) + " bps (8N1)");
            ++state_.revision;
        }

        worker_running_.store(true);
        worker_thread_ = std::thread([this, is_sim]() {
            m10::M10StreamParser parser;
            m10::ScanAccumulator accumulator;
            std::vector<m10::M10Packet> packets;

            if (is_sim) {
                int sector = 0;
                const auto start_time = std::chrono::steady_clock::now();
                while (worker_running_.load() && g_running.load()) {
                    const double elapsed =
                        std::chrono::duration<double>(std::chrono::steady_clock::now() - start_time).count();
                    auto raw_pkt = generateSimulatedPacket(sector++, elapsed);
                    appendRawRxBytes(state_, raw_pkt.data(), raw_pkt.size());
                    packets.clear();
                    parser.feed(raw_pkt.data(), raw_pkt.size(), packets);
                    processPackets(packets, cfg_, parser, accumulator, state_);
                    std::this_thread::sleep_for(std::chrono::milliseconds(4));
                }
            } else {
                std::uint8_t rx_buf[4096];
                std::string err;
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

                    appendRawRxBytes(state_, rx_buf, static_cast<std::size_t>(n));
                    packets.clear();
                    parser.feed(rx_buf, static_cast<std::size_t>(n), packets);
                    processPackets(packets, cfg_, parser, accumulator, state_);
                }
            }
        });

        return true;
    }

    void disconnect(const std::string& reason = "Disconnected — select a COM port and click Connect.") {
        stop();
        setDisconnectedStatus(reason);
    }

    void stop() {
        worker_running_.store(false);
        if (worker_thread_.joinable()) {
            worker_thread_.join();
        }
        serial_.close();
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
    m10::SerialPort serial_;
    std::atomic<bool> worker_running_{false};
    std::thread worker_thread_;
};

std::vector<std::string> buildPortDropdownList(const std::string& preferred_port) {
    std::vector<std::string> ports = m10::enumerateSerialPorts();
    if (!preferred_port.empty() && !equalsIgnoreCase(preferred_port, kSimulatedPortLabel)) {
        const bool already_present = std::any_of(
            ports.begin(), ports.end(),
            [&](const std::string& p) { return equalsIgnoreCase(p, preferred_port); });
        if (!already_present) {
            ports.push_back(preferred_port);
            m10::sortSerialPortNames(ports);
        }
    }
    ports.push_back(kSimulatedPortLabel);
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

} // namespace

int main(int argc, char** argv) {
    AppConfig cfg;
    if (!parseArgs(argc, argv, cfg)) {
        return 0;
    }

    std::signal(SIGINT, signalHandler);

    SharedLidarState state;
    state.accumulate_mode = cfg.accumulate_mode;
    state.output_pcd = cfg.output_pcd;

    LidarAcquisitionWorker worker(cfg, state);

    const std::string initial_port = cfg.simulate ? std::string(kSimulatedPortLabel) : cfg.port;

    if (cfg.no_gui) {
        std::string err;
        if (!worker.connect(initial_port, err)) {
            std::cerr << "Tip: pass --port COMx to select another port, or --simulate to test.\n";
            return 1;
        }
        std::cout << "Running in headless (--no-gui) mode. Press Ctrl+C to stop and save PCD.\n";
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
                snapshot = state.accumulate_mode ? state.accumulated_points : state.latest_scan;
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
            {
                std::lock_guard<std::mutex> lock(state.mtx);
                is_conn = state.connected;
                act_port = state.active_port;
            }
            gui.setConnectionState(is_conn, act_port);
            if (is_conn && !act_port.empty()) {
                gui.setWindowTitle("LeiShen M10 LiDAR Point Cloud Viewer (" + act_port + ")");
            } else {
                gui.setWindowTitle("LeiShen M10 LiDAR Point Cloud Viewer (Disconnected)");
            }
        };

        m10::GuiCallbacks callbacks;
        callbacks.on_refresh_ports = [&]() {
            const std::string current = gui.selectedPort();
            const auto ports = buildPortDropdownList(current);
            gui.setPortList(ports, current);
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
        callbacks.on_save_pcd = [&]() {
            triggerSave("");
        };
        callbacks.on_save_pcd_as = [&](const std::string& new_path) {
            triggerSave(new_path);
        };
        callbacks.on_toggle_accumulate = [&](bool accum) {
            std::lock_guard<std::mutex> lock(state.mtx);
            state.accumulate_mode = accum;
            if (state.accumulate_mode && state.accumulated_points.empty()) {
                state.accumulated_points = state.latest_scan;
            }
            ++state.revision;
        };
        callbacks.on_clear_points = [&]() {
            std::lock_guard<std::mutex> lock(state.mtx);
            state.accumulated_points.clear();
            ++state.revision;
        };
        callbacks.on_reset_view = [&]() {
            if (viewer) {
                setTopDownCamera(*viewer);
                gui.render();
            }
        };
        callbacks.on_clear_hex_console = [&]() {
            std::lock_guard<std::mutex> lock(state.mtx);
            state.raw_rx_ring.clear();
            state.raw_rx_start_offset = state.total_rx_bytes;
            ++state.hex_revision;
        };

        if (!gui.create("LeiShen M10 LiDAR Point Cloud Viewer", 1280, 840, std::move(callbacks))) {
            std::cerr << "Error: Failed to create GUI window.\n";
            return 1;
        }

        // Populate detected serial ports in the toolbar dropdown
        const auto available_ports = buildPortDropdownList(initial_port);
        gui.setPortList(available_ports, initial_port);
        gui.setAccumulateChecked(cfg.accumulate_mode);
        gui.show();

        // Embed PCLVisualizer inside the GUI window's hosted VTK render window
        auto renderer = vtkSmartPointer<vtkRenderer>::New();
        auto render_window = gui.renderWindow();
        auto interactor = gui.interactor();

        viewer = std::make_unique<pcl::visualization::PCLVisualizer>(
            renderer, render_window, "M10 LiDAR", /*create_interactor=*/false);
        viewer->setupInteractor(interactor, render_window);
        gui.initializeInteractor();

        viewer->setBackgroundColor(0.06, 0.07, 0.09);
        addReferenceGrid(*viewer);
        setTopDownCamera(*viewer);

        auto display_cloud = std::make_shared<pcl::PointCloud<pcl::PointXYZRGB>>();
        viewer->addPointCloud<pcl::PointXYZRGB>(display_cloud, "lidar_cloud");
        viewer->setPointCloudRenderingProperties(
            pcl::visualization::PCL_VISUALIZER_POINT_SIZE, 4.0, "lidar_cloud");

        viewer->addText("Initializing...", 12, 64, 14, 0.92, 0.95, 1.0, "hud_status");
        viewer->addText(
            "[S] Save PCD   [A] Toggle Accumulate   [C] Clear   [R] Reset Top-Down View   [Q] Save & Quit",
            12, 14, 13, 0.72, 0.78, 0.85, "hud_controls");
        viewer->addText("", 12, 38, 13, 0.45, 0.95, 0.65, "hud_save");

        std::atomic<bool> kb_save_requested{false};
        std::atomic<bool> kb_reset_requested{false};
        std::atomic<bool> kb_accum_sync_needed{false};

        viewer->registerKeyboardCallback(
            [&](const pcl::visualization::KeyboardEvent& event) {
                if (!event.keyDown()) {
                    return;
                }
                const std::string key = event.getKeySym();
                if (key == "s" || key == "S") {
                    kb_save_requested.store(true);
                } else if (key == "a" || key == "A") {
                    std::lock_guard<std::mutex> lock(state.mtx);
                    state.accumulate_mode = !state.accumulate_mode;
                    if (state.accumulate_mode && state.accumulated_points.empty()) {
                        state.accumulated_points = state.latest_scan;
                    }
                    ++state.revision;
                    kb_accum_sync_needed.store(true);
                } else if (key == "c" || key == "C") {
                    std::lock_guard<std::mutex> lock(state.mtx);
                    state.accumulated_points.clear();
                    ++state.revision;
                } else if (key == "r" || key == "R") {
                    kb_reset_requested.store(true);
                } else if (key == "q" || key == "Q") {
                    g_running.store(false);
                }
            });

        // Attempt auto-connect to the initial port (default COM3); if unavailable, keep GUI open
        // so the user can choose another COM port from the dropdown.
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
        auto last_hex_refresh = std::chrono::steady_clock::now() - std::chrono::milliseconds(200);
        bool last_gui_connected = false;
        std::string last_gui_active_port;

        while (g_running.load() && gui.pumpEvents(16)) {
            if (kb_reset_requested.exchange(false)) {
                setTopDownCamera(*viewer);
                gui.render();
            }

            if (kb_save_requested.exchange(false)) {
                triggerSave("");
            }

            if (kb_accum_sync_needed.exchange(false)) {
                bool accum = false;
                {
                    std::lock_guard<std::mutex> lock(state.mtx);
                    accum = state.accumulate_mode;
                }
                gui.setAccumulateChecked(accum);
            }

            std::uint64_t current_rev = 0;
            std::vector<m10::LidarPoint> points_to_draw;
            double rpm = 0.0;
            double hz = 0.0;
            std::size_t pkt_cnt = 0;
            std::size_t scan_cnt = 0;
            bool accum = false;
            bool is_conn = false;
            std::string act_port;
            std::string out_pcd;
            std::string conn_status;
            std::string save_status;

            {
                std::lock_guard<std::mutex> lock(state.mtx);
                current_rev = state.revision;
                if (current_rev != last_rendered_revision) {
                    points_to_draw = state.accumulate_mode ? state.accumulated_points : state.latest_scan;
                    rpm = state.speed_rpm;
                    hz = state.speed_hz;
                    pkt_cnt = state.packet_count;
                    scan_cnt = state.scan_count;
                    accum = state.accumulate_mode;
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

                display_cloud = toPclXyzRgb(points_to_draw);
                viewer->updatePointCloud<pcl::PointXYZRGB>(display_cloud, "lidar_cloud");

                std::ostringstream hud;
                hud << conn_status << "\n"
                    << std::fixed << std::setprecision(1)
                    << "Speed: " << rpm << " RPM (" << std::setprecision(2) << hz << " Hz)  |  "
                    << "Points: " << display_cloud->size() << "  |  "
                    << "Scans: " << scan_cnt << "  |  "
                    << "Packets: " << pkt_cnt << "\n"
                    << "Mode: " << (accum ? "Accumulate" : "Live 360 deg Scan")
                    << "  |  Output: " << out_pcd;

                viewer->updateText(hud.str(), 12, 64, 14, 0.92, 0.95, 1.0, "hud_status");
                viewer->updateText(save_status, 12, 38, 13, 0.45, 0.95, 0.65, "hud_save");

                gui.render();
            }

            // Refresh Hex Console at ~6 Hz so high-speed 460800 bps data stays readable & smooth
            const auto now = std::chrono::steady_clock::now();
            const double elapsed_sec = std::chrono::duration<double>(now - last_hex_refresh).count();
            if (elapsed_sec >= 0.15) {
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
                last_hex_refresh = now;

                if (gui.isHexConsoleVisible()) {
                    std::ostringstream hdr;
                    hdr << "Serial RX Hex Console";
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
                                ? ("Waiting for raw bytes on " + hex_port + "...\r\n")
                                : "Disconnected. Select a COM port and click Connect to view incoming hex bytes.\r\n";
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

        // Tear down VTK / OpenGL objects cleanly before destroying the host window
        viewer.reset();
        interactor = nullptr;
        render_window = nullptr;
        gui.close();
    }

    worker.stop();

    // Save final point cloud on exit if we received points
    std::vector<m10::LidarPoint> final_points;
    std::string final_path;
    {
        std::lock_guard<std::mutex> lock(state.mtx);
        final_path = state.output_pcd;
        final_points = (state.accumulate_mode && !state.accumulated_points.empty())
            ? state.accumulated_points
            : state.latest_scan;
    }

    if (!final_points.empty()) {
        std::string status;
        savePointCloudToPcd(final_path, final_points, cfg.ascii_pcd, status);
    } else {
        std::cout << "No valid LiDAR points received; PCD file not written.\n";
    }

    return 0;
}
