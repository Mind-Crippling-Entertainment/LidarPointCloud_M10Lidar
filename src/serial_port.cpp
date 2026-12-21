#include "serial_port.hpp"

#include <algorithm>
#include <cctype>
#include <cstring>
#include <sstream>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#else
#include <cerrno>
#include <dirent.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>
#endif

namespace m10 {

namespace {

// Splits a port name into (prefix, trailing_number) for natural sorting:
// e.g. "COM10" -> ("com", 10), "/dev/ttyUSB2" -> ("/dev/ttyusb", 2).
void splitPortName(const std::string& port_name, std::string& out_prefix, int& out_num) {
    std::string s = port_name;
    if (s.rfind("\\\\.\\", 0) == 0) {
        s = s.substr(4);
    }

    std::size_t num_start = s.size();
    while (num_start > 0 && std::isdigit(static_cast<unsigned char>(s[num_start - 1]))) {
        --num_start;
    }

    out_prefix = s.substr(0, num_start);
    for (char& ch : out_prefix) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }

    if (num_start < s.size()) {
        try {
            out_num = std::stoi(s.substr(num_start));
            return;
        } catch (...) {
        }
    }
    out_num = -1;
}

#ifdef _WIN32

std::string formatWin32Error(DWORD err) {
    char* msg_buf = nullptr;
    const DWORD size = FormatMessageA(
        FORMAT_MESSAGE_ALLOCATE_BUFFER | FORMAT_MESSAGE_FROM_SYSTEM | FORMAT_MESSAGE_IGNORE_INSERTS,
        nullptr,
        err,
        MAKELANGID(LANG_NEUTRAL, SUBLANG_DEFAULT),
        reinterpret_cast<LPSTR>(&msg_buf),
        0,
        nullptr);

    std::ostringstream oss;
    oss << "Win32 error " << err;
    if (size > 0 && msg_buf != nullptr) {
        std::string text(msg_buf, size);
        while (!text.empty() && (text.back() == '\r' || text.back() == '\n')) {
            text.pop_back();
        }
        oss << ": " << text;
        LocalFree(msg_buf);
    }
    return oss.str();
}

std::string normalizePortPath(const std::string& port_name) {
    if (port_name.rfind("\\\\.\\", 0) == 0) {
        return port_name;
    }
    return "\\\\.\\" + port_name;
}

#else

bool baudRateToSpeed(std::uint32_t baud_rate, speed_t& out_speed) {
    switch (baud_rate) {
        case 9600:    out_speed = B9600; return true;
        case 19200:   out_speed = B19200; return true;
        case 38400:   out_speed = B38400; return true;
        case 57600:   out_speed = B57600; return true;
        case 115200:  out_speed = B115200; return true;
        case 230400:  out_speed = B230400; return true;
#ifdef B460800
        case 460800:  out_speed = B460800; return true;
#endif
#ifdef B500000
        case 500000:  out_speed = B500000; return true;
#endif
#ifdef B576000
        case 576000:  out_speed = B576000; return true;
#endif
#ifdef B921600
        case 921600:  out_speed = B921600; return true;
#endif
#ifdef B1000000
        case 1000000: out_speed = B1000000; return true;
#endif
#ifdef B1152000
        case 1152000: out_speed = B1152000; return true;
#endif
        default:
            return false;
    }
}

bool startsWith(const std::string& s, const char* prefix) {
    const std::size_t n = std::strlen(prefix);
    return s.size() >= n && s.compare(0, n, prefix) == 0;
}

#endif

} // namespace

std::string defaultSerialPort() {
#ifdef _WIN32
    return "COM3";
#else
    return "/dev/ttyUSB0";
#endif
}

void sortSerialPortNames(std::vector<std::string>& ports) {
    std::sort(ports.begin(), ports.end(), [](const std::string& a, const std::string& b) {
        std::string pa, pb;
        int na = -1, nb = -1;
        splitPortName(a, pa, na);
        splitPortName(b, pb, nb);
        if (pa != pb) {
            return pa < pb;
        }
        if (na >= 0 && nb >= 0) {
            return na < nb;
        }
        return a < b;
    });
    ports.erase(std::unique(ports.begin(), ports.end()), ports.end());
}

#ifdef _WIN32

std::vector<std::string> enumerateSerialPorts() {
    std::vector<std::string> ports;

    HKEY hkey = nullptr;
    if (RegOpenKeyExA(
            HKEY_LOCAL_MACHINE,
            "HARDWARE\\DEVICEMAP\\SERIALCOMM",
            0,
            KEY_READ,
            &hkey) != ERROR_SUCCESS) {
        return ports;
    }

    DWORD index = 0;
    char value_name[256];
    BYTE data[256];

    while (true) {
        DWORD name_len = static_cast<DWORD>(sizeof(value_name));
        DWORD data_len = static_cast<DWORD>(sizeof(data));
        DWORD type = 0;

        const LONG res = RegEnumValueA(
            hkey,
            index++,
            value_name,
            &name_len,
            nullptr,
            &type,
            data,
            &data_len);

        if (res == ERROR_NO_MORE_ITEMS) {
            break;
        }
        if (res == ERROR_SUCCESS && type == REG_SZ && data_len > 0) {
            std::string port(reinterpret_cast<const char*>(data));
            if (!port.empty()) {
                ports.push_back(std::move(port));
            }
        }
    }

    RegCloseKey(hkey);
    sortSerialPortNames(ports);
    return ports;
}

SerialPort::~SerialPort() {
    close();
}

bool SerialPort::open(
    const std::string& port_name,
    std::uint32_t baud_rate,
    std::string& out_error) {
    close();

    const std::string device_path = normalizePortPath(port_name);
    HANDLE h = CreateFileA(
        device_path.c_str(),
        GENERIC_READ | GENERIC_WRITE,
        0,
        nullptr,
        OPEN_EXISTING,
        FILE_ATTRIBUTE_NORMAL,
        nullptr);

    if (h == INVALID_HANDLE_VALUE) {
        out_error = "Failed to open serial port '" + port_name + "' (" +
                    formatWin32Error(GetLastError()) + ")";
        return false;
    }

    // Large receive buffer for 460800 bps streaming
    SetupComm(h, 65536, 4096);

    DCB dcb{};
    dcb.DCBlength = sizeof(DCB);
    if (!GetCommState(h, &dcb)) {
        out_error = "GetCommState failed (" + formatWin32Error(GetLastError()) + ")";
        CloseHandle(h);
        return false;
    }

    // M10 Serial Port Configuration (Section 2.1): 460800 bps, 8N1, no flow control
    dcb.BaudRate = baud_rate;
    dcb.ByteSize = 8;
    dcb.Parity = NOPARITY;
    dcb.StopBits = ONESTOPBIT;
    dcb.fBinary = TRUE;
    dcb.fParity = FALSE;
    dcb.fOutxCtsFlow = FALSE;
    dcb.fOutxDsrFlow = FALSE;
    dcb.fDtrControl = DTR_CONTROL_ENABLE;
    dcb.fDsrSensitivity = FALSE;
    dcb.fTXContinueOnXoff = FALSE;
    dcb.fOutX = FALSE;
    dcb.fInX = FALSE;
    dcb.fErrorChar = FALSE;
    dcb.fNull = FALSE;
    dcb.fRtsControl = RTS_CONTROL_ENABLE;
    dcb.fAbortOnError = FALSE;

    if (!SetCommState(h, &dcb)) {
        out_error = "SetCommState failed for " + std::to_string(baud_rate) + " 8N1 (" +
                    formatWin32Error(GetLastError()) + ")";
        CloseHandle(h);
        return false;
    }

    COMMTIMEOUTS timeouts{};
    timeouts.ReadIntervalTimeout = 10;
    timeouts.ReadTotalTimeoutMultiplier = 0;
    timeouts.ReadTotalTimeoutConstant = 50;
    timeouts.WriteTotalTimeoutMultiplier = 0;
    timeouts.WriteTotalTimeoutConstant = 50;

    if (!SetCommTimeouts(h, &timeouts)) {
        out_error = "SetCommTimeouts failed (" + formatWin32Error(GetLastError()) + ")";
        CloseHandle(h);
        return false;
    }

    PurgeComm(h, PURGE_RXCLEAR | PURGE_TXCLEAR | PURGE_RXABORT | PURGE_TXABORT);

    handle_ = static_cast<void*>(h);
    return true;
}

void SerialPort::close() {
    if (handle_ != nullptr) {
        CloseHandle(static_cast<HANDLE>(handle_));
        handle_ = nullptr;
    }
}

bool SerialPort::isOpen() const {
    return handle_ != nullptr;
}

int SerialPort::read(std::uint8_t* buffer, std::size_t max_bytes, std::string& out_error) {
    if (handle_ == nullptr) {
        out_error = "Serial port is not open";
        return -1;
    }

    DWORD bytes_read = 0;
    const BOOL ok = ReadFile(
        static_cast<HANDLE>(handle_),
        buffer,
        static_cast<DWORD>(max_bytes),
        &bytes_read,
        nullptr);

    if (!ok) {
        out_error = "ReadFile failed (" + formatWin32Error(GetLastError()) + ")";
        return -1;
    }

    return static_cast<int>(bytes_read);
}

int SerialPort::write(const std::uint8_t* data, std::size_t length, std::string& out_error) {
    if (handle_ == nullptr) {
        out_error = "Serial port is not open";
        return -1;
    }
    if (data == nullptr || length == 0) {
        return 0;
    }

    DWORD bytes_written = 0;
    const BOOL ok = WriteFile(
        static_cast<HANDLE>(handle_),
        data,
        static_cast<DWORD>(length),
        &bytes_written,
        nullptr);

    if (!ok) {
        out_error = "WriteFile failed (" + formatWin32Error(GetLastError()) + ")";
        return -1;
    }

    return static_cast<int>(bytes_written);
}

#else

std::vector<std::string> enumerateSerialPorts() {
    std::vector<std::string> ports;
    DIR* dir = ::opendir("/dev");
    if (!dir) {
        return ports;
    }

    while (const struct dirent* ent = ::readdir(dir)) {
        const std::string name = ent->d_name;
        if (startsWith(name, "ttyUSB") ||
            startsWith(name, "ttyACM") ||
            startsWith(name, "ttyAMA") ||
            startsWith(name, "rfcomm")) {
            ports.push_back("/dev/" + name);
        }
    }

    ::closedir(dir);
    sortSerialPortNames(ports);
    return ports;
}

SerialPort::~SerialPort() {
    close();
}

bool SerialPort::open(
    const std::string& port_name,
    std::uint32_t baud_rate,
    std::string& out_error) {
    close();

    speed_t speed{};
    if (!baudRateToSpeed(baud_rate, speed)) {
        out_error = "Unsupported POSIX baud rate: " + std::to_string(baud_rate);
        return false;
    }

    const int fd = ::open(port_name.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        out_error = "Failed to open serial port '" + port_name + "': " + std::strerror(errno);
        return false;
    }

    struct termios tty{};
    if (::tcgetattr(fd, &tty) != 0) {
        out_error = "tcgetattr failed on '" + port_name + "': " + std::strerror(errno);
        ::close(fd);
        return false;
    }

    // Raw 8N1 serial configuration (M10 Section 2.1: 460800 bps, 8N1, no flow control)
    ::cfmakeraw(&tty);
    tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
    tty.c_cflag &= ~(PARENB | PARODD | CSTOPB);
#ifdef CRTSCTS
    tty.c_cflag &= ~CRTSCTS;
#endif
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_iflag &= ~(IXON | IXOFF | IXANY);
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;

    if (::cfsetispeed(&tty, speed) != 0 || ::cfsetospeed(&tty, speed) != 0) {
        out_error = "Failed to set baud rate " + std::to_string(baud_rate) + ": " + std::strerror(errno);
        ::close(fd);
        return false;
    }

    if (::tcsetattr(fd, TCSANOW, &tty) != 0) {
        out_error = "tcsetattr failed on '" + port_name + "': " + std::strerror(errno);
        ::close(fd);
        return false;
    }

    ::tcflush(fd, TCIOFLUSH);
    fd_ = fd;
    return true;
}

void SerialPort::close() {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

bool SerialPort::isOpen() const {
    return fd_ >= 0;
}

int SerialPort::read(std::uint8_t* buffer, std::size_t max_bytes, std::string& out_error) {
    if (fd_ < 0) {
        out_error = "Serial port is not open";
        return -1;
    }

    struct pollfd pfd{};
    pfd.fd = fd_;
    pfd.events = POLLIN;

    const int poll_res = ::poll(&pfd, 1, 50);
    if (poll_res < 0) {
        if (errno == EINTR) {
            return 0;
        }
        out_error = std::string("poll failed: ") + std::strerror(errno);
        return -1;
    }
    if (poll_res == 0) {
        return 0; // Timeout, no bytes yet
    }
    if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
        out_error = "Serial port disconnected or error occurred";
        return -1;
    }

    const ssize_t n = ::read(fd_, buffer, max_bytes);
    if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
            return 0;
        }
        out_error = std::string("read failed: ") + std::strerror(errno);
        return -1;
    }

    return static_cast<int>(n);
}

int SerialPort::write(const std::uint8_t* data, std::size_t length, std::string& out_error) {
    if (fd_ < 0) {
        out_error = "Serial port is not open";
        return -1;
    }
    if (data == nullptr || length == 0) {
        return 0;
    }

    std::size_t total_written = 0;
    while (total_written < length) {
        const ssize_t n = ::write(fd_, data + total_written, length - total_written);
        if (n < 0) {
            if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
                struct pollfd pfd{};
                pfd.fd = fd_;
                pfd.events = POLLOUT;
                if (::poll(&pfd, 1, 50) <= 0) {
                    break;
                }
                continue;
            }
            out_error = std::string("write failed: ") + std::strerror(errno);
            return -1;
        }
        total_written += static_cast<std::size_t>(n);
    }

    return static_cast<int>(total_written);
}

#endif

} // namespace m10
