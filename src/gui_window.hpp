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
    std::function<void(bool accumulate)> on_toggle_accumulate;
    std::function<void()> on_clear_points;
    std::function<void()> on_reset_view;
    std::function<void()> on_clear_hex_console;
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

    // Update the serial port dropdown options and selected port.
    void setPortList(const std::vector<std::string>& ports, const std::string& selected_port);
    std::string selectedPort() const;

    // Reflect connection state on the Connect/Disconnect button and window title.
    void setConnectionState(bool connected, const std::string& active_port);
    void setAccumulateChecked(bool checked);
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
