#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

namespace m10 {

// Returns the platform default serial port ("COM3" on Windows, "/dev/ttyUSB0" on Linux).
std::string defaultSerialPort();

// Returns a naturally sorted list of available serial ports
// (e.g. "COM3", "COM10" on Windows; "/dev/ttyUSB0", "/dev/ttyACM0" on Linux).
std::vector<std::string> enumerateSerialPorts();

// Sorts serial port names naturally (COM2 before COM10, ttyUSB2 before ttyUSB10).
void sortSerialPortNames(std::vector<std::string>& ports);

class SerialPort {
public:
    SerialPort() = default;
    ~SerialPort();

    SerialPort(const SerialPort&) = delete;
    SerialPort& operator=(const SerialPort&) = delete;

    // Opens a serial port (e.g. "COM3" or "/dev/ttyUSB0") configured for 8N1 at the given baud rate.
    bool open(const std::string& port_name, std::uint32_t baud_rate, std::string& out_error);
    void close();

    bool isOpen() const;

    // Reads up to max_bytes into buffer. Returns number of bytes read, or -1 on fatal error.
    // A return value of 0 indicates a read timeout with no bytes currently available.
    int read(std::uint8_t* buffer, std::size_t max_bytes, std::string& out_error);

    // Writes length bytes to the open serial port. Returns bytes written, or -1 on error.
    int write(const std::uint8_t* data, std::size_t length, std::string& out_error);

private:
#ifdef _WIN32
    void* handle_ = nullptr; // Win32 HANDLE (stored as void* to keep windows.h out of header)
#else
    int fd_ = -1;
#endif
};

} // namespace m10
