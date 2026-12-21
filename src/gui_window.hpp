#pragma once

#include <vtkRenderWindow.h>
#include <vtkRenderWindowInteractor.h>
#include <vtkSmartPointer.h>

#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace m10 {

struct GuiCallbacks {
    std::function<void(const std::string& port)> on_connect_or_disconnect;
    std::function<void()> on_refresh_ports;
    std::function<void()> on_save_pcd;
    std::function<void(const std::string& new_path)> on_save_pcd_as;
    std::function<void(int mode_index)> on_mapping_mode_changed;
    std::function<void()> on_clear_points;
    std::function<void()> on_reset_view;
    std::function<void()> on_clear_hex_console;
    std::function<void(const std::string& imu_port, int imu_protocol_index)> on_imu_connect_or_disconnect;
    std::function<void()> on_imu_zero;
};

class GuiWindow {
public:
    GuiWindow() = default;
    ~GuiWindow();

    GuiWindow(const GuiWindow&) = delete;
    GuiWindow& operator=(const GuiWindow&) = delete;

    bool create(const std::string& title, int width, int height, GuiCallbacks callbacks);
    void show();
    void close();

    bool isClosed() const;

    // Embedded VTK render window and interactor hosted inside the GUI viewport.
    vtkSmartPointer<vtkRenderWindow> renderWindow() const;
    vtkSmartPointer<vtkRenderWindowInteractor> interactor() const;
    void initializeInteractor();
    void render();

    // LiDAR serial port dropdown & connection state
    void setPortList(const std::vector<std::string>& ports, const std::string& selected_port);
    std::string selectedPort() const;
    void setConnectionState(bool connected, const std::string& active_port);

    // BNO055 IMU toolbar controls
    void setImuPortList(const std::vector<std::string>& ports, const std::string& selected_port);
    std::string selectedImuPort() const;
    int selectedImuProtocol() const;
    void setImuProtocol(int protocol_index);
    void setImuConnectionState(bool connected, const std::string& active_port);
    void setImuStatusText(const std::string& status_text);

    // Mapping mode dropdown (0=Live 360, 1=Accumulate, 2=2D Moving SLAM, 3=3D Tilt-Sweep)
    void setMappingMode(int mode_index);
    void setWindowTitle(const std::string& title);

    // Hex console panel controls
    void setHexConsoleText(const std::string& text, bool scroll_to_bottom = true);
    void setHexConsoleHeader(const std::string& header_text);
    bool isHexConsoleVisible() const;
    bool isHexConsolePaused() const;

    // Pumps pending GUI events and waits up to wait_ms if idle.
    // Returns false when the window has been closed.
    bool pumpEvents(std::uint32_t wait_ms);

private:
    struct Impl;
    Impl* impl_ = nullptr;
};

} // namespace m10
