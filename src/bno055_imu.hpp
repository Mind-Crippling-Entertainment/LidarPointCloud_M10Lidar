#pragma once

#include "serial_port.hpp"

#include <atomic>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <thread>

namespace m10 {

enum class ImuProtocol {
    CsvBridge = 0,  // 115200 bps ASCII CSV from Arduino/ESP32 ("QUAT,w,x,y,z,s,g,a,m")
    NativeUart = 1, // 115200 bps Bosch BNO055 binary UART protocol (PS1=HIGH, PS0=LOW)
};

struct Quaternion {
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

struct ImuSample {
    Quaternion quat{};
    double roll_deg = 0.0;
    double pitch_deg = 0.0;
    double yaw_deg = 0.0;
    std::uint8_t cal_sys = 0;
    std::uint8_t cal_gyro = 0;
    std::uint8_t cal_accel = 0;
    std::uint8_t cal_mag = 0;
    bool valid = false;
};

// Pure quaternion / Euler math helpers
Quaternion normalizeQuaternion(const Quaternion& q);
Quaternion quaternionConjugate(const Quaternion& q);
Quaternion quaternionMultiply(const Quaternion& a, const Quaternion& b);
void quaternionToEulerDeg(
    const Quaternion& q,
    double& out_roll_deg,
    double& out_pitch_deg,
    double& out_yaw_deg);
Quaternion eulerDegToQuaternion(double roll_deg, double pitch_deg, double yaw_deg);
void rotatePointByQuaternion(
    const Quaternion& q,
    float x, float y, float z,
    float& out_x, float& out_y, float& out_z);

// Parses ASCII CSV lines emitted by firmware/bno055_serial_bridge:
//   QUAT,w,x,y,z[,cal_sys,cal_gyro,cal_accel,cal_mag]
//   EULER,yaw_deg,pitch_deg,roll_deg[,cal_sys,cal_gyro,cal_accel,cal_mag]
bool parseBno055CsvLine(const std::string& line, ImuSample& out_sample);

// Parses 8 raw little-endian bytes from BNO055 QUA_DATA (0x20..0x27) + optional CALIB_STAT (0x35).
bool parseBno055UartQuaternion(
    const std::uint8_t* quat_bytes_8,
    std::size_t length,
    std::uint8_t calib_stat_byte,
    ImuSample& out_sample);

// Background BNO055 serial reader supporting both Arduino CSV bridge and native BNO055 UART.
class Bno055Worker {
public:
    Bno055Worker() = default;
    ~Bno055Worker();

    Bno055Worker(const Bno055Worker&) = delete;
    Bno055Worker& operator=(const Bno055Worker&) = delete;

    bool connect(
        const std::string& port_name,
        ImuProtocol protocol,
        std::uint32_t baud_rate,
        std::string& out_error);

    // Inject a synthetic orientation directly (used by --simulate mode).
    void setSimulatedOrientation(const ImuSample& sample);

    // Inject an orientation sample from an external transport (e.g., ESP32 Wi-Fi UDP).
    // Ignored if a physical serial IMU is currently connected.
    void setExternalOrientation(const ImuSample& sample, const std::string& source_label);
    void setExternalStatus(const std::string& source_label, const std::string& status_text);
    void clearExternalSource();

    void disconnect();
    void stop();

    // Sets the current raw orientation as the zero/tare reference (roll=pitch=yaw=0).
    void tare();

    bool isConnected() const;
    bool isSerialConnected() const;
    std::string activePort() const;
    std::string statusText() const;

    // Returns the latest orientation relative to the tared zero quaternion.
    ImuSample latestRelativeSample() const;

private:
    void runCsvLoop();
    void runNativeUartLoop();
    void updateSample(const ImuSample& raw);

    bool uartWriteRegister(std::uint8_t reg, std::uint8_t value);
    bool uartReadRegisters(std::uint8_t reg, std::uint8_t* out_buf, std::uint8_t len);

    SerialPort serial_;
    std::atomic<bool> running_{false};
    std::thread thread_;

    mutable std::mutex mtx_;
    bool connected_ = false;
    bool external_source_ = false;
    bool has_tare_ = false;
    Quaternion tare_inv_{};
    ImuSample latest_raw_{};
    ImuSample latest_rel_{};
    std::string active_port_;
    std::string status_text_ = "IMU: Disconnected";
};

} // namespace m10
