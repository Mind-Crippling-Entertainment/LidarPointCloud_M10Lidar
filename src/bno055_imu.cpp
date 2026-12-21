#include "bno055_imu.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <sstream>
#include <vector>

namespace m10 {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kBno055QuatScale = 1.0 / 16384.0; // 2^-14 per Bosch BNO055 datasheet

// BNO055 UART register addresses & constants
constexpr std::uint8_t kUartStartByte = 0xAA;
constexpr std::uint8_t kUartCmdWrite = 0x00;
constexpr std::uint8_t kUartCmdRead = 0x01;
constexpr std::uint8_t kUartRespReadOk = 0xBB;
constexpr std::uint8_t kUartRespAck = 0xEE;
constexpr std::uint8_t kUartAckWriteSuccess = 0x01;

constexpr std::uint8_t kRegPageId = 0x07;
constexpr std::uint8_t kRegQuatDataWLsb = 0x20;
constexpr std::uint8_t kRegCalibStat = 0x35;
constexpr std::uint8_t kRegOprMode = 0x3D;
constexpr std::uint8_t kRegPwrMode = 0x3E;

constexpr std::uint8_t kModeConfig = 0x00;
constexpr std::uint8_t kModeNdof = 0x0C;
constexpr std::uint8_t kPwrNormal = 0x00;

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

std::string toUpper(std::string s) {
    for (char& c : s) {
        c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    }
    return s;
}

std::int16_t readLittleEndianI16(const std::uint8_t* p) {
    return static_cast<std::int16_t>(
        static_cast<std::uint16_t>(p[0]) | (static_cast<std::uint16_t>(p[1]) << 8));
}

} // namespace

Quaternion normalizeQuaternion(const Quaternion& q) {
    const double norm = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
    if (norm < 1e-12) {
        return Quaternion{1.0, 0.0, 0.0, 0.0};
    }
    return Quaternion{q.w / norm, q.x / norm, q.y / norm, q.z / norm};
}

Quaternion quaternionConjugate(const Quaternion& q) {
    return Quaternion{q.w, -q.x, -q.y, -q.z};
}

Quaternion quaternionMultiply(const Quaternion& a, const Quaternion& b) {
    return Quaternion{
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}

void quaternionToEulerDeg(
    const Quaternion& q_in,
    double& out_roll_deg,
    double& out_pitch_deg,
    double& out_yaw_deg) {
    const Quaternion q = normalizeQuaternion(q_in);

    // Roll (X-axis rotation)
    const double sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z);
    const double cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
    out_roll_deg = std::atan2(sinr_cosp, cosr_cosp) * kRadToDeg;

    // Pitch (Y-axis rotation)
    const double sinp = std::clamp(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0);
    out_pitch_deg = std::asin(sinp) * kRadToDeg;

    // Yaw (Z-axis rotation)
    const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    out_yaw_deg = std::atan2(siny_cosp, cosy_cosp) * kRadToDeg;
}

Quaternion eulerDegToQuaternion(double roll_deg, double pitch_deg, double yaw_deg) {
    const double cr = std::cos(roll_deg * 0.5 * kDegToRad);
    const double sr = std::sin(roll_deg * 0.5 * kDegToRad);
    const double cp = std::cos(pitch_deg * 0.5 * kDegToRad);
    const double sp = std::sin(pitch_deg * 0.5 * kDegToRad);
    const double cy = std::cos(yaw_deg * 0.5 * kDegToRad);
    const double sy = std::sin(yaw_deg * 0.5 * kDegToRad);

    return normalizeQuaternion(Quaternion{
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy});
}

void rotatePointByQuaternion(
    const Quaternion& q_in,
    float x, float y, float z,
    float& out_x, float& out_y, float& out_z) {
    const Quaternion q = normalizeQuaternion(q_in);
    const double xx = q.x * q.x;
    const double yy = q.y * q.y;
    const double zz = q.z * q.z;
    const double xy = q.x * q.y;
    const double xz = q.x * q.z;
    const double yz = q.y * q.z;
    const double wx = q.w * q.x;
    const double wy = q.w * q.y;
    const double wz = q.w * q.z;

    const double dx = static_cast<double>(x);
    const double dy = static_cast<double>(y);
    const double dz = static_cast<double>(z);

    out_x = static_cast<float>((1.0 - 2.0 * (yy + zz)) * dx + 2.0 * (xy - wz) * dy + 2.0 * (xz + wy) * dz);
    out_y = static_cast<float>(2.0 * (xy + wz) * dx + (1.0 - 2.0 * (xx + zz)) * dy + 2.0 * (yz - wx) * dz);
    out_z = static_cast<float>(2.0 * (xz - wy) * dx + 2.0 * (yz + wx) * dy + (1.0 - 2.0 * (xx + yy)) * dz);
}

bool parseBno055CsvLine(const std::string& line, ImuSample& out_sample) {
    const std::string cleaned = trim(line);
    if (cleaned.empty() || cleaned[0] == '#') {
        return false;
    }

    std::vector<std::string> tokens;
    std::stringstream ss(cleaned);
    std::string item;
    while (std::getline(ss, item, ',')) {
        tokens.push_back(trim(item));
    }
    if (tokens.size() < 4) {
        return false;
    }

    const std::string tag = toUpper(tokens[0]);
    try {
        if (tag == "QUAT" && tokens.size() >= 5) {
            Quaternion q{
                std::stod(tokens[1]),
                std::stod(tokens[2]),
                std::stod(tokens[3]),
                std::stod(tokens[4])};
            const double norm_sq = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
            if (norm_sq < 1e-6) {
                return false;
            }
            out_sample.quat = normalizeQuaternion(q);
            quaternionToEulerDeg(
                out_sample.quat,
                out_sample.roll_deg,
                out_sample.pitch_deg,
                out_sample.yaw_deg);
            if (tokens.size() >= 9) {
                out_sample.cal_sys = static_cast<std::uint8_t>(std::clamp(std::stoi(tokens[5]), 0, 3));
                out_sample.cal_gyro = static_cast<std::uint8_t>(std::clamp(std::stoi(tokens[6]), 0, 3));
                out_sample.cal_accel = static_cast<std::uint8_t>(std::clamp(std::stoi(tokens[7]), 0, 3));
                out_sample.cal_mag = static_cast<std::uint8_t>(std::clamp(std::stoi(tokens[8]), 0, 3));
            }
            out_sample.valid = true;
            return true;
        }

        if (tag == "EULER" && tokens.size() >= 4) {
            const double yaw = std::stod(tokens[1]);
            const double pitch = std::stod(tokens[2]);
            const double roll = std::stod(tokens[3]);
            out_sample.quat = eulerDegToQuaternion(roll, pitch, yaw);
            out_sample.roll_deg = roll;
            out_sample.pitch_deg = pitch;
            out_sample.yaw_deg = yaw;
            if (tokens.size() >= 8) {
                out_sample.cal_sys = static_cast<std::uint8_t>(std::clamp(std::stoi(tokens[4]), 0, 3));
                out_sample.cal_gyro = static_cast<std::uint8_t>(std::clamp(std::stoi(tokens[5]), 0, 3));
                out_sample.cal_accel = static_cast<std::uint8_t>(std::clamp(std::stoi(tokens[6]), 0, 3));
                out_sample.cal_mag = static_cast<std::uint8_t>(std::clamp(std::stoi(tokens[7]), 0, 3));
            }
            out_sample.valid = true;
            return true;
        }
    } catch (...) {
        return false;
    }

    return false;
}

bool parseBno055UartQuaternion(
    const std::uint8_t* quat_bytes_8,
    std::size_t length,
    std::uint8_t calib_stat_byte,
    ImuSample& out_sample) {
    if (quat_bytes_8 == nullptr || length < 8) {
        return false;
    }

    Quaternion q{
        static_cast<double>(readLittleEndianI16(quat_bytes_8 + 0)) * kBno055QuatScale,
        static_cast<double>(readLittleEndianI16(quat_bytes_8 + 2)) * kBno055QuatScale,
        static_cast<double>(readLittleEndianI16(quat_bytes_8 + 4)) * kBno055QuatScale,
        static_cast<double>(readLittleEndianI16(quat_bytes_8 + 6)) * kBno055QuatScale};

    const double norm_sq = q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z;
    if (norm_sq < 1e-6) {
        return false;
    }

    out_sample.quat = normalizeQuaternion(q);
    quaternionToEulerDeg(
        out_sample.quat,
        out_sample.roll_deg,
        out_sample.pitch_deg,
        out_sample.yaw_deg);
    out_sample.cal_sys = static_cast<std::uint8_t>((calib_stat_byte >> 6) & 0x03);
    out_sample.cal_gyro = static_cast<std::uint8_t>((calib_stat_byte >> 4) & 0x03);
    out_sample.cal_accel = static_cast<std::uint8_t>((calib_stat_byte >> 2) & 0x03);
    out_sample.cal_mag = static_cast<std::uint8_t>(calib_stat_byte & 0x03);
    out_sample.valid = true;
    return true;
}

Bno055Worker::~Bno055Worker() {
    stop();
}

bool Bno055Worker::connect(
    const std::string& port_name,
    ImuProtocol protocol,
    std::uint32_t baud_rate,
    std::string& out_error) {
    stop();

    if (port_name.empty()) {
        out_error = "Please select a serial port for the BNO055 IMU.";
        std::lock_guard<std::mutex> lock(mtx_);
        status_text_ = "IMU Error: " + out_error;
        return false;
    }

    if (!serial_.open(port_name, baud_rate, out_error)) {
        std::lock_guard<std::mutex> lock(mtx_);
        connected_ = false;
        external_source_ = false;
        active_port_.clear();
        status_text_ = "IMU Error: " + out_error;
        return false;
    }

    {
        std::lock_guard<std::mutex> lock(mtx_);
        connected_ = true;
        external_source_ = false;
        has_tare_ = false;
        latest_raw_ = ImuSample{};
        latest_rel_ = ImuSample{};
        active_port_ = port_name;
        status_text_ = "IMU Connected: " + port_name + " (" +
                       (protocol == ImuProtocol::NativeUart ? "BNO055 UART" : "CSV Bridge") + ")";
    }

    running_.store(true);
    thread_ = std::thread([this, protocol]() {
        if (protocol == ImuProtocol::NativeUart) {
            runNativeUartLoop();
        } else {
            runCsvLoop();
        }
    });
    return true;
}

void Bno055Worker::setSimulatedOrientation(const ImuSample& sample) {
    setExternalOrientation(sample, "Simulated");
}

void Bno055Worker::setExternalOrientation(const ImuSample& sample, const std::string& source_label) {
    std::lock_guard<std::mutex> lock(mtx_);
    if (connected_ && !external_source_) {
        // A physical serial IMU is explicitly connected; do not override it.
        return;
    }
    if (!connected_ || !external_source_ || active_port_ != source_label) {
        const bool source_changed = !connected_ || !external_source_;
        connected_ = true;
        external_source_ = true;
        active_port_ = source_label;
        status_text_ = "IMU: " + source_label;
        if (source_changed) {
            has_tare_ = false;
        }
    }
    latest_raw_ = sample;
    if (!has_tare_ && sample.valid) {
        tare_inv_ = quaternionConjugate(normalizeQuaternion(sample.quat));
        has_tare_ = true;
    }
    if (sample.valid) {
        ImuSample rel = sample;
        rel.quat = normalizeQuaternion(quaternionMultiply(tare_inv_, sample.quat));
        quaternionToEulerDeg(rel.quat, rel.roll_deg, rel.pitch_deg, rel.yaw_deg);
        latest_rel_ = rel;
    }
}

void Bno055Worker::setExternalStatus(const std::string& source_label, const std::string& status_text) {
    std::lock_guard<std::mutex> lock(mtx_);
    if (connected_ && !external_source_) {
        return;
    }
    connected_ = true;
    external_source_ = true;
    active_port_ = source_label;
    status_text_ = status_text;
}

void Bno055Worker::clearExternalSource() {
    std::lock_guard<std::mutex> lock(mtx_);
    if (!external_source_) {
        return;
    }
    connected_ = false;
    external_source_ = false;
    has_tare_ = false;
    active_port_.clear();
    latest_raw_ = ImuSample{};
    latest_rel_ = ImuSample{};
    status_text_ = "IMU: Disconnected";
}

void Bno055Worker::disconnect() {
    stop();
    std::lock_guard<std::mutex> lock(mtx_);
    connected_ = false;
    external_source_ = false;
    has_tare_ = false;
    active_port_.clear();
    latest_raw_ = ImuSample{};
    latest_rel_ = ImuSample{};
    status_text_ = "IMU: Disconnected";
}

void Bno055Worker::stop() {
    running_.store(false);
    if (thread_.joinable()) {
        thread_.join();
    }
    serial_.close();
}

void Bno055Worker::tare() {
    std::lock_guard<std::mutex> lock(mtx_);
    if (latest_raw_.valid) {
        tare_inv_ = quaternionConjugate(normalizeQuaternion(latest_raw_.quat));
        has_tare_ = true;
        ImuSample rel = latest_raw_;
        rel.quat = Quaternion{1.0, 0.0, 0.0, 0.0};
        rel.roll_deg = 0.0;
        rel.pitch_deg = 0.0;
        rel.yaw_deg = 0.0;
        latest_rel_ = rel;
    } else {
        has_tare_ = false;
    }
}

bool Bno055Worker::isConnected() const {
    std::lock_guard<std::mutex> lock(mtx_);
    return connected_;
}

bool Bno055Worker::isSerialConnected() const {
    std::lock_guard<std::mutex> lock(mtx_);
    return connected_ && !external_source_;
}

std::string Bno055Worker::activePort() const {
    std::lock_guard<std::mutex> lock(mtx_);
    return active_port_;
}

std::string Bno055Worker::statusText() const {
    std::lock_guard<std::mutex> lock(mtx_);
    return status_text_;
}

ImuSample Bno055Worker::latestRelativeSample() const {
    std::lock_guard<std::mutex> lock(mtx_);
    return latest_rel_;
}

void Bno055Worker::updateSample(const ImuSample& raw) {
    std::lock_guard<std::mutex> lock(mtx_);
    latest_raw_ = raw;
    if (!has_tare_) {
        tare_inv_ = quaternionConjugate(normalizeQuaternion(raw.quat));
        has_tare_ = true;
    }
    ImuSample rel = raw;
    rel.quat = normalizeQuaternion(quaternionMultiply(tare_inv_, raw.quat));
    quaternionToEulerDeg(rel.quat, rel.roll_deg, rel.pitch_deg, rel.yaw_deg);
    latest_rel_ = rel;
}

void Bno055Worker::runCsvLoop() {
    std::uint8_t buf[512];
    std::string line_buf;
    std::string err;

    while (running_.load()) {
        const int n = serial_.read(buf, sizeof(buf), err);
        if (n < 0) {
            std::lock_guard<std::mutex> lock(mtx_);
            connected_ = false;
            active_port_.clear();
            status_text_ = "IMU Read Error: " + err;
            break;
        }
        if (n == 0) {
            continue;
        }

        for (int i = 0; i < n; ++i) {
            const char ch = static_cast<char>(buf[i]);
            if (ch == '\n' || ch == '\r') {
                if (!line_buf.empty()) {
                    ImuSample sample;
                    if (parseBno055CsvLine(line_buf, sample)) {
                        updateSample(sample);
                    }
                    line_buf.clear();
                }
            } else if (line_buf.size() < 256) {
                line_buf.push_back(ch);
            }
        }
    }
}

bool Bno055Worker::uartWriteRegister(std::uint8_t reg, std::uint8_t value) {
    const std::uint8_t cmd[5] = {kUartStartByte, kUartCmdWrite, reg, 1, value};
    std::string err;
    for (int attempt = 0; attempt < 5 && running_.load(); ++attempt) {
        if (serial_.write(cmd, sizeof(cmd), err) != sizeof(cmd)) {
            return false;
        }
        std::uint8_t resp[2]{};
        std::size_t got = 0;
        for (int tries = 0; tries < 4 && got < 2 && running_.load(); ++tries) {
            const int n = serial_.read(resp + got, 2 - got, err);
            if (n < 0) return false;
            got += static_cast<std::size_t>(n);
        }
        if (got == 2 && resp[0] == kUartRespAck && resp[1] == kUartAckWriteSuccess) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return false;
}

bool Bno055Worker::uartReadRegisters(std::uint8_t reg, std::uint8_t* out_buf, std::uint8_t len) {
    const std::uint8_t cmd[4] = {kUartStartByte, kUartCmdRead, reg, len};
    std::string err;
    for (int attempt = 0; attempt < 3 && running_.load(); ++attempt) {
        if (serial_.write(cmd, sizeof(cmd), err) != sizeof(cmd)) {
            return false;
        }
        std::uint8_t hdr[2]{};
        std::size_t got = 0;
        for (int tries = 0; tries < 4 && got < 2 && running_.load(); ++tries) {
            const int n = serial_.read(hdr + got, 2 - got, err);
            if (n < 0) return false;
            got += static_cast<std::size_t>(n);
        }
        if (got == 2 && hdr[0] == kUartRespReadOk && hdr[1] == len) {
            std::size_t body_got = 0;
            for (int tries = 0; tries < 5 && body_got < len && running_.load(); ++tries) {
                const int n = serial_.read(out_buf + body_got, len - body_got, err);
                if (n < 0) return false;
                body_got += static_cast<std::size_t>(n);
            }
            if (body_got == len) {
                return true;
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return false;
}

void Bno055Worker::runNativeUartLoop() {
    // Initialize Bosch BNO055 into 9-DOF NDOF sensor fusion mode over native UART
    uartWriteRegister(kRegOprMode, kModeConfig);
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
    uartWriteRegister(kRegPwrMode, kPwrNormal);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
    uartWriteRegister(kRegPageId, 0x00);
    const bool ok = uartWriteRegister(kRegOprMode, kModeNdof);
    std::this_thread::sleep_for(std::chrono::milliseconds(25));

    if (!ok && running_.load()) {
        std::lock_guard<std::mutex> lock(mtx_);
        status_text_ = "IMU Warning: BNO055 UART init did not ACK (check PS1=3.3V, PS0=GND, TX/RX)";
    }

    int cal_divider = 0;
    std::uint8_t last_calib = 0;

    while (running_.load()) {
        std::uint8_t quat_bytes[8]{};
        if (uartReadRegisters(kRegQuatDataWLsb, quat_bytes, 8)) {
            if (++cal_divider >= 10) {
                cal_divider = 0;
                uartReadRegisters(kRegCalibStat, &last_calib, 1);
            }
            ImuSample sample;
            if (parseBno055UartQuaternion(quat_bytes, sizeof(quat_bytes), last_calib, sample)) {
                updateSample(sample);
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10)); // ~100 Hz
    }
}

} // namespace m10
