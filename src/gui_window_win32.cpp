#include "gui_window.hpp"

#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <commdlg.h>

#include <algorithm>
#include <cstring>

namespace m10 {

namespace {

constexpr int kToolbarRow1Height = 42;
constexpr int kToolbarRow2Height = 38;
constexpr int kToolbarTotalHeight = kToolbarRow1Height + kToolbarRow2Height;
constexpr int kConsoleHeaderHeight = 28;
constexpr int kConsoleTotalHeight = 200;

constexpr int kIdPortCombo = 1001;
constexpr int kIdRefreshBtn = 1002;
constexpr int kIdConnectBtn = 1003;
constexpr int kIdModeCombo = 1004;
constexpr int kIdSaveBtn = 1005;
constexpr int kIdSaveAsBtn = 1006;
constexpr int kIdClearBtn = 1007;
constexpr int kIdResetBtn = 1008;
constexpr int kIdHexToggleCheck = 1009;
constexpr int kIdHexPauseBtn = 1010;
constexpr int kIdHexClearBtn = 1011;
constexpr int kIdHexEdit = 1012;

constexpr int kIdImuPortCombo = 1020;
constexpr int kIdImuProtoCombo = 1021;
constexpr int kIdImuConnectBtn = 1022;
constexpr int kIdImuZeroBtn = 1023;

std::string trimWhitespace(const std::string& s) {
    std::size_t start = 0;
    while (start < s.size() && (s[start] == ' ' || s[start] == '\t' || s[start] == '\r' || s[start] == '\n')) {
        ++start;
    }
    std::size_t end = s.size();
    while (end > start && (s[end - 1] == ' ' || s[end - 1] == '\t' || s[end - 1] == '\r' || s[end - 1] == '\n')) {
        --end;
    }
    return s.substr(start, end - start);
}

std::string getComboText(HWND combo) {
    const int len = GetWindowTextLengthA(combo);
    if (len <= 0) {
        return {};
    }
    std::string buf(static_cast<std::size_t>(len) + 1, '\0');
    GetWindowTextA(combo, buf.data(), len + 1);
    buf.resize(std::strlen(buf.c_str()));
    return trimWhitespace(buf);
}

bool promptSavePcdPath(HWND owner, std::string& out_path) {
    char file_buf[MAX_PATH] = "lidar_pointcloud.pcd";
    OPENFILENAMEA ofn{};
    ofn.lStructSize = sizeof(ofn);
    ofn.hwndOwner = owner;
    ofn.lpstrFilter = "PCL Point Cloud (*.pcd)\0*.pcd\0All Files (*.*)\0*.*\0";
    ofn.lpstrFile = file_buf;
    ofn.nMaxFile = MAX_PATH;
    ofn.lpstrDefExt = "pcd";
    ofn.lpstrTitle = "Save Point Cloud As";
    ofn.Flags = OFN_OVERWRITEPROMPT | OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR;

    if (GetSaveFileNameA(&ofn)) {
        out_path = file_buf;
        return true;
    }
    return false;
}

} // namespace

struct GuiWindow::Impl {
    HWND main_hwnd = nullptr;
    HWND viewport_hwnd = nullptr;

    // Row 1: LiDAR & Mapping controls
    HWND port_label = nullptr;
    HWND port_combo = nullptr;
    HWND refresh_btn = nullptr;
    HWND connect_btn = nullptr;
    HWND mode_label = nullptr;
    HWND mode_combo = nullptr;
    HWND save_btn = nullptr;
    HWND save_as_btn = nullptr;
    HWND clear_btn = nullptr;
    HWND reset_btn = nullptr;
    HWND hex_toggle_check = nullptr;

    // Row 2: BNO055 IMU controls
    HWND imu_port_label = nullptr;
    HWND imu_port_combo = nullptr;
    HWND imu_proto_combo = nullptr;
    HWND imu_connect_btn = nullptr;
    HWND imu_zero_btn = nullptr;
    HWND imu_status_label = nullptr;

    // Docked Hex Console controls
    HWND hex_header_label = nullptr;
    HWND hex_pause_btn = nullptr;
    HWND hex_clear_btn = nullptr;
    HWND hex_edit = nullptr;

    HFONT ui_font = nullptr;
    HFONT mono_font = nullptr;
    HBRUSH toolbar_brush = nullptr;
    HBRUSH console_header_brush = nullptr;
    HBRUSH console_bg_brush = nullptr;

    vtkSmartPointer<vtkRenderWindow> render_window;
    vtkSmartPointer<vtkRenderWindowInteractor> interactor;

    GuiCallbacks callbacks;
    bool closed = false;
    bool connected = false;
    bool imu_connected = false;
    bool hex_visible = true;
    bool hex_paused = false;
    bool vtk_initialized = false;
    std::string active_port;
    std::string active_imu_port;
    int viewport_w = 1280;
    int viewport_h = 560;
    int imu_status_x = 560;

    void updateConnectButtonLabel() {
        if (!connect_btn) {
            return;
        }
        const std::string chosen = getComboText(port_combo);
        if (connected && !active_port.empty() && _stricmp(chosen.c_str(), active_port.c_str()) == 0) {
            SetWindowTextA(connect_btn, "Disconnect");
        } else {
            SetWindowTextA(connect_btn, "Connect");
        }
    }

    void updateImuConnectButtonLabel() {
        if (!imu_connect_btn) {
            return;
        }
        const std::string chosen = getComboText(imu_port_combo);
        if (imu_connected && !active_imu_port.empty() &&
            _stricmp(chosen.c_str(), active_imu_port.c_str()) == 0) {
            SetWindowTextA(imu_connect_btn, "Disconnect IMU");
        } else {
            SetWindowTextA(imu_connect_btn, "Connect IMU");
        }
    }

    void updateConsoleVisibility() {
        const int cmd = hex_visible ? SW_SHOW : SW_HIDE;
        if (hex_header_label) ShowWindow(hex_header_label, cmd);
        if (hex_pause_btn) ShowWindow(hex_pause_btn, cmd);
        if (hex_clear_btn) ShowWindow(hex_clear_btn, cmd);
        if (hex_edit) ShowWindow(hex_edit, cmd);
    }

    void layoutChildren(int client_w, int client_h) {
        const int w = std::max(1, client_w);
        const int console_h = (hex_visible && client_h > kToolbarTotalHeight + kConsoleTotalHeight + 80)
            ? kConsoleTotalHeight
            : (hex_visible ? std::max(0, (client_h - kToolbarTotalHeight) / 3) : 0);

        if (imu_status_label) {
            const int status_w = std::max(100, w - imu_status_x - 10);
            MoveWindow(imu_status_label, imu_status_x, kToolbarRow1Height + 6, status_w, 26, TRUE);
        }

        viewport_w = w;
        viewport_h = std::max(1, client_h - kToolbarTotalHeight - console_h);

        if (viewport_hwnd) {
            MoveWindow(viewport_hwnd, 0, kToolbarTotalHeight, viewport_w, viewport_h, TRUE);
        }

        if (hex_visible && console_h > kConsoleHeaderHeight) {
            const int header_y = kToolbarTotalHeight + viewport_h;
            const int btn_clear_w = 78;
            const int btn_pause_w = 72;
            const int pad = 8;
            const int clear_x = std::max(pad, w - btn_clear_w - pad);
            const int pause_x = std::max(pad, clear_x - btn_pause_w - 6);
            const int label_w = std::max(40, pause_x - pad - 6);

            if (hex_header_label) {
                MoveWindow(hex_header_label, pad, header_y + 3, label_w, kConsoleHeaderHeight - 6, TRUE);
            }
            if (hex_pause_btn) {
                MoveWindow(hex_pause_btn, pause_x, header_y + 2, btn_pause_w, kConsoleHeaderHeight - 4, TRUE);
            }
            if (hex_clear_btn) {
                MoveWindow(hex_clear_btn, clear_x, header_y + 2, btn_clear_w, kConsoleHeaderHeight - 4, TRUE);
            }
            if (hex_edit) {
                const int edit_y = header_y + kConsoleHeaderHeight;
                const int edit_h = std::max(1, console_h - kConsoleHeaderHeight);
                MoveWindow(hex_edit, 0, edit_y, w, edit_h, TRUE);
            }
        }

        if (vtk_initialized && render_window && viewport_w > 0 && viewport_h > 0) {
            render_window->SetSize(viewport_w, viewport_h);
            if (interactor && interactor->GetRenderWindow() != nullptr) {
                interactor->UpdateSize(viewport_w, viewport_h);
            }
            render_window->Render();
        }
    }

    static LRESULT CALLBACK mainWndProc(HWND hwnd, UINT msg, WPARAM wparam, LPARAM lparam) {
        Impl* self = reinterpret_cast<Impl*>(GetWindowLongPtrA(hwnd, GWLP_USERDATA));

        if (msg == WM_NCCREATE) {
            auto* cs = reinterpret_cast<CREATESTRUCTA*>(lparam);
            self = static_cast<Impl*>(cs->lpCreateParams);
            SetWindowLongPtrA(hwnd, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(self));
            return TRUE;
        }

        if (!self) {
            return DefWindowProcA(hwnd, msg, wparam, lparam);
        }

        switch (msg) {
            case WM_SIZE: {
                if (wparam != SIZE_MINIMIZED) {
                    const int w = LOWORD(lparam);
                    const int h = HIWORD(lparam);
                    self->layoutChildren(w, h);
                }
                return 0;
            }
            case WM_CTLCOLORSTATIC: {
                HDC hdc = reinterpret_cast<HDC>(wparam);
                HWND ctrl = reinterpret_cast<HWND>(lparam);
                if (ctrl == self->hex_edit) {
                    SetBkColor(hdc, RGB(18, 22, 28));
                    SetTextColor(hdc, RGB(165, 230, 185));
                    return reinterpret_cast<LRESULT>(self->console_bg_brush);
                }
                if (ctrl == self->hex_header_label) {
                    SetBkMode(hdc, OPAQUE);
                    SetBkColor(hdc, RGB(230, 234, 240));
                    SetTextColor(hdc, RGB(30, 36, 44));
                    return reinterpret_cast<LRESULT>(self->console_header_brush);
                }
                SetBkMode(hdc, OPAQUE);
                SetBkColor(hdc, RGB(240, 242, 246));
                SetTextColor(hdc, RGB(30, 34, 40));
                return reinterpret_cast<LRESULT>(self->toolbar_brush);
            }
            case WM_CTLCOLORBTN: {
                HDC hdc = reinterpret_cast<HDC>(wparam);
                SetBkMode(hdc, TRANSPARENT);
                SetTextColor(hdc, RGB(30, 34, 40));
                return reinterpret_cast<LRESULT>(self->toolbar_brush);
            }
            case WM_COMMAND: {
                const int ctrl_id = LOWORD(wparam);
                const int notif = HIWORD(wparam);

                if (ctrl_id == kIdPortCombo &&
                    (notif == CBN_SELCHANGE || notif == CBN_EDITCHANGE)) {
                    if (notif == CBN_SELCHANGE) {
                        const LRESULT idx = SendMessageA(self->port_combo, CB_GETCURSEL, 0, 0);
                        if (idx != CB_ERR) {
                            char item_buf[128]{};
                            SendMessageA(self->port_combo, CB_GETLBTEXT, static_cast<WPARAM>(idx),
                                         reinterpret_cast<LPARAM>(item_buf));
                            SetWindowTextA(self->port_combo, item_buf);
                        }
                    }
                    self->updateConnectButtonLabel();
                    return 0;
                }

                if (ctrl_id == kIdImuPortCombo &&
                    (notif == CBN_SELCHANGE || notif == CBN_EDITCHANGE)) {
                    if (notif == CBN_SELCHANGE) {
                        const LRESULT idx = SendMessageA(self->imu_port_combo, CB_GETCURSEL, 0, 0);
                        if (idx != CB_ERR) {
                            char item_buf[128]{};
                            SendMessageA(self->imu_port_combo, CB_GETLBTEXT, static_cast<WPARAM>(idx),
                                         reinterpret_cast<LPARAM>(item_buf));
                            SetWindowTextA(self->imu_port_combo, item_buf);
                        }
                    }
                    self->updateImuConnectButtonLabel();
                    return 0;
                }

                if (ctrl_id == kIdModeCombo && notif == CBN_SELCHANGE) {
                    const LRESULT idx = SendMessageA(self->mode_combo, CB_GETCURSEL, 0, 0);
                    if (idx != CB_ERR && self->callbacks.on_mapping_mode_changed) {
                        self->callbacks.on_mapping_mode_changed(static_cast<int>(idx));
                    }
                    return 0;
                }

                if (notif == BN_CLICKED) {
                    switch (ctrl_id) {
                        case kIdRefreshBtn:
                            if (self->callbacks.on_refresh_ports) {
                                self->callbacks.on_refresh_ports();
                            }
                            return 0;
                        case kIdConnectBtn:
                            if (self->callbacks.on_connect_or_disconnect) {
                                self->callbacks.on_connect_or_disconnect(getComboText(self->port_combo));
                            }
                            return 0;
                        case kIdImuConnectBtn:
                            if (self->callbacks.on_imu_connect_or_disconnect) {
                                const int proto = static_cast<int>(
                                    SendMessageA(self->imu_proto_combo, CB_GETCURSEL, 0, 0));
                                self->callbacks.on_imu_connect_or_disconnect(
                                    getComboText(self->imu_port_combo), std::max(0, proto));
                            }
                            return 0;
                        case kIdImuZeroBtn:
                            if (self->callbacks.on_imu_zero) {
                                self->callbacks.on_imu_zero();
                            }
                            return 0;
                        case kIdSaveBtn:
                            if (self->callbacks.on_save_pcd) {
                                self->callbacks.on_save_pcd();
                            }
                            return 0;
                        case kIdSaveAsBtn: {
                            std::string chosen_path;
                            if (promptSavePcdPath(self->main_hwnd, chosen_path)) {
                                if (self->callbacks.on_save_pcd_as) {
                                    self->callbacks.on_save_pcd_as(chosen_path);
                                }
                            }
                            return 0;
                        }
                        case kIdClearBtn:
                            if (self->callbacks.on_clear_points) {
                                self->callbacks.on_clear_points();
                            }
                            return 0;
                        case kIdResetBtn:
                            if (self->callbacks.on_reset_view) {
                                self->callbacks.on_reset_view();
                            }
                            return 0;
                        case kIdHexToggleCheck: {
                            self->hex_visible =
                                (SendMessageA(self->hex_toggle_check, BM_GETCHECK, 0, 0) == BST_CHECKED);
                            self->updateConsoleVisibility();
                            RECT rc{};
                            GetClientRect(self->main_hwnd, &rc);
                            self->layoutChildren(rc.right - rc.left, rc.bottom - rc.top);
                            InvalidateRect(self->main_hwnd, nullptr, TRUE);
                            return 0;
                        }
                        case kIdHexPauseBtn: {
                            self->hex_paused = !self->hex_paused;
                            SetWindowTextA(self->hex_pause_btn, self->hex_paused ? "Resume" : "Pause");
                            return 0;
                        }
                        case kIdHexClearBtn: {
                            if (self->hex_edit) {
                                SetWindowTextA(self->hex_edit, "");
                            }
                            if (self->callbacks.on_clear_hex_console) {
                                self->callbacks.on_clear_hex_console();
                            }
                            return 0;
                        }
                        default:
                            break;
                    }
                }
                break;
            }
            case WM_CLOSE:
                self->closed = true;
                DestroyWindow(hwnd);
                return 0;
            case WM_DESTROY:
                self->closed = true;
                self->main_hwnd = nullptr;
                self->viewport_hwnd = nullptr;
                PostQuitMessage(0);
                return 0;
            default:
                break;
        }

        return DefWindowProcA(hwnd, msg, wparam, lparam);
    }

    static LRESULT CALLBACK viewportWndProc(HWND hwnd, UINT msg, WPARAM wparam, LPARAM lparam) {
        if (msg == WM_ERASEBKGND) {
            return 1;
        }
        return DefWindowProcA(hwnd, msg, wparam, lparam);
    }
};

GuiWindow::~GuiWindow() {
    close();
    if (impl_) {
        if (impl_->ui_font) DeleteObject(impl_->ui_font);
        if (impl_->mono_font) DeleteObject(impl_->mono_font);
        if (impl_->toolbar_brush) DeleteObject(impl_->toolbar_brush);
        if (impl_->console_header_brush) DeleteObject(impl_->console_header_brush);
        if (impl_->console_bg_brush) DeleteObject(impl_->console_bg_brush);
        delete impl_;
        impl_ = nullptr;
    }
}

bool GuiWindow::create(const std::string& title, int width, int height, GuiCallbacks callbacks) {
    if (impl_) {
        return false;
    }
    impl_ = new Impl();
    impl_->callbacks = std::move(callbacks);

    HINSTANCE hinst = GetModuleHandleA(nullptr);
    impl_->toolbar_brush = CreateSolidBrush(RGB(240, 242, 246));
    impl_->console_header_brush = CreateSolidBrush(RGB(230, 234, 240));
    impl_->console_bg_brush = CreateSolidBrush(RGB(18, 22, 28));

    WNDCLASSEXA wc{};
    wc.cbSize = sizeof(wc);
    wc.style = CS_HREDRAW | CS_VREDRAW;
    wc.lpfnWndProc = Impl::mainWndProc;
    wc.hInstance = hinst;
    wc.hCursor = LoadCursorA(nullptr, IDC_ARROW);
    wc.hbrBackground = impl_->toolbar_brush;
    wc.lpszClassName = "M10LidarMainWindowClass";
    RegisterClassExA(&wc);

    WNDCLASSEXA vp_wc{};
    vp_wc.cbSize = sizeof(vp_wc);
    vp_wc.style = CS_OWNDC;
    vp_wc.lpfnWndProc = Impl::viewportWndProc;
    vp_wc.hInstance = hinst;
    vp_wc.hCursor = LoadCursorA(nullptr, IDC_ARROW);
    vp_wc.hbrBackground = static_cast<HBRUSH>(GetStockObject(BLACK_BRUSH));
    vp_wc.lpszClassName = "M10LidarViewportClass";
    RegisterClassExA(&vp_wc);

    RECT rect{0, 0, width, height};
    AdjustWindowRect(&rect, WS_OVERLAPPEDWINDOW, FALSE);

    impl_->main_hwnd = CreateWindowExA(
        0,
        wc.lpszClassName,
        title.c_str(),
        WS_OVERLAPPEDWINDOW | WS_CLIPCHILDREN,
        CW_USEDEFAULT,
        CW_USEDEFAULT,
        rect.right - rect.left,
        rect.bottom - rect.top,
        nullptr,
        nullptr,
        hinst,
        impl_);

    if (!impl_->main_hwnd) {
        return false;
    }

    NONCLIENTMETRICSA ncm{};
    ncm.cbSize = sizeof(ncm);
    if (SystemParametersInfoA(SPI_GETNONCLIENTMETRICS, sizeof(ncm), &ncm, 0)) {
        impl_->ui_font = CreateFontIndirectA(&ncm.lfMessageFont);
    } else {
        impl_->ui_font = static_cast<HFONT>(GetStockObject(DEFAULT_GUI_FONT));
    }

    HDC screen_dc = GetDC(impl_->main_hwnd);
    const int mono_height = -MulDiv(9, GetDeviceCaps(screen_dc, LOGPIXELSY), 72);
    ReleaseDC(impl_->main_hwnd, screen_dc);
    impl_->mono_font = CreateFontA(
        mono_height, 0, 0, 0, FW_NORMAL, FALSE, FALSE, FALSE,
        ANSI_CHARSET, OUT_DEFAULT_PRECIS, CLIP_DEFAULT_PRECIS,
        CLEARTYPE_QUALITY, FIXED_PITCH | FF_MODERN, "Consolas");

    auto setUiFont = [&](HWND ctrl) {
        if (ctrl && impl_->ui_font) {
            SendMessageA(ctrl, WM_SETFONT, reinterpret_cast<WPARAM>(impl_->ui_font), TRUE);
        }
    };

    // Row 1: LiDAR & Mapping Mode controls
    int x = 10;
    const int y1 = 8;
    const int h = 26;

    impl_->port_label = CreateWindowExA(
        0, "STATIC", "LiDAR Port:", WS_CHILD | WS_VISIBLE | SS_CENTERIMAGE,
        x, y1, 68, h, impl_->main_hwnd, nullptr, hinst, nullptr);
    setUiFont(impl_->port_label);
    x += 72;

    impl_->port_combo = CreateWindowExA(
        0, "COMBOBOX", "",
        WS_CHILD | WS_VISIBLE | WS_TABSTOP | CBS_DROPDOWN | CBS_AUTOHSCROLL | WS_VSCROLL,
        x, y1, 174, 220, impl_->main_hwnd,
        reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdPortCombo)), hinst, nullptr);
    setUiFont(impl_->port_combo);
    x += 180;

    impl_->refresh_btn = CreateWindowExA(
        0, "BUTTON", "Refresh",
        WS_CHILD | WS_VISIBLE | WS_TABSTOP | BS_PUSHBUTTON,
        x, y1, 66, h, impl_->main_hwnd,
        reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdRefreshBtn)), hinst, nullptr);
    setUiFont(impl_->refresh_btn);
    x += 72;

    impl_->connect_btn = CreateWindowExA(
        0, "BUTTON", "Connect",
        WS_CHILD | WS_VISIBLE | WS_TABSTOP | BS_PUSHBUTTON,
        x, y1, 82, h, impl_->main_hwnd,
        reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdConnectBtn)), hinst, nullptr);
    setUiFont(impl_->connect_btn);
    x += 94;

    impl_->mode_label = CreateWindowExA(
        0, "STATIC", "Mode:", WS_CHILD | WS_VISIBLE | SS_CENTERIMAGE,
        x, y1, 40, h, impl_->main_hwnd, nullptr, hinst, nullptr);
    setUiFont(impl_->mode_label);
    x += 44;

    impl_->mode_combo = CreateWindowExA(
        0, "COMBOBOX", "",
        WS_CHILD | WS_VISIBLE | WS_TABSTOP | CBS_DROPDOWNLIST | WS_VSCROLL,
        x, y1, 148, 220, impl_->main_hwnd,
        reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdModeCombo)), hinst, nullptr);
    setUiFont(impl_->mode_combo);
    SendMessageA(impl_->mode_combo, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>("Live 360 deg Scan"));
    SendMessageA(impl_->mode_combo, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>("Accumulate (Static)"));
    SendMessageA(impl_->mode_combo, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>("2D Moving SLAM"));
    SendMessageA(impl_->mode_combo, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>("3D Tilt-Sweep (IMU)"));
    SendMessageA(impl_->mode_combo, CB_SETCURSEL, 0, 0);
    x += 158;

    impl_->save_btn = CreateWindowExA(
        0, "BUTTON", "Save PCD",
        WS_CHILD | WS_VISIBLE | WS_TABSTOP | BS_PUSHBUTTON,
        x, y1, 78, h, impl_->main_hwnd,
        reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdSaveBtn)), hinst, nullptr);
    setUiFont(impl_->save_btn);
    x += 84;

    impl_->save_as_btn = CreateWindowExA(
        0, "BUTTON", "Save As...",
        WS_CHILD | WS_VISIBLE | WS_TABSTOP | BS_PUSHBUTTON,
        x, y1, 76, h, impl_->main_hwnd,
        reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdSaveAsBtn)), hinst, nullptr);
    setUiFont(impl_->save_as_btn);
    x += 86;

    impl_->clear_btn = CreateWindowExA(
        0, "BUTTON", "Clear Map",
        WS_CHILD | WS_VISIBLE | WS_TABSTOP | BS_PUSHBUTTON,
        x, y1, 78, h, impl_->main_hwnd,
        reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdClearBtn)), hinst, nullptr);
    setUiFont(impl_->clear_btn);
    x += 84;

    impl_->reset_btn = CreateWindowExA(
        0, "BUTTON", "Reset View",
        WS_CHILD | WS_VISIBLE | WS_TABSTOP | BS_PUSHBUTTON,
        x, y1, 84, h, impl_->main_hwnd,
        reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdResetBtn)), hinst, nullptr);
    setUiFont(impl_->reset_btn);
    x += 94;

    impl_->hex_toggle_check = CreateWindowExA(
        0, "BUTTON", "Hex Console",
        WS_CHILD | WS_VISIBLE | WS_TABSTOP | BS_AUTOCHECKBOX,
        x, y1, 98, h, impl_->main_hwnd,
        reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdHexToggleCheck)), hinst, nullptr);
    setUiFont(impl_->hex_toggle_check);
    SendMessageA(impl_->hex_toggle_check, BM_SETCHECK, BST_CHECKED, 0);

    // Row 2: BNO055 IMU controls
    int x2 = 10;
    const int y2 = kToolbarRow1Height + 6;

    impl_->imu_port_label = CreateWindowExA(
        0, "STATIC", "BNO055 IMU:", WS_CHILD | WS_VISIBLE | SS_CENTERIMAGE,
        x2, y2, 76, h, impl_->main_hwnd, nullptr, hinst, nullptr);
    setUiFont(impl_->imu_port_label);
    x2 += 80;

    impl_->imu_port_combo = CreateWindowExA(
        0, "COMBOBOX", "",
        WS_CHILD | WS_VISIBLE | WS_TABSTOP | CBS_DROPDOWN | CBS_AUTOHSCROLL | WS_VSCROLL,
        x2, y2, 110, 220, impl_->main_hwnd,
        reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdImuPortCombo)), hinst, nullptr);
    setUiFont(impl_->imu_port_combo);
    x2 += 116;

    impl_->imu_proto_combo = CreateWindowExA(
        0, "COMBOBOX", "",
        WS_CHILD | WS_VISIBLE | WS_TABSTOP | CBS_DROPDOWNLIST | WS_VSCROLL,
        x2, y2, 140, 160, impl_->main_hwnd,
        reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdImuProtoCombo)), hinst, nullptr);
    setUiFont(impl_->imu_proto_combo);
    SendMessageA(impl_->imu_proto_combo, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>("CSV Bridge (115200)"));
    SendMessageA(impl_->imu_proto_combo, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>("BNO055 UART (115200)"));
    SendMessageA(impl_->imu_proto_combo, CB_SETCURSEL, 0, 0);
    x2 += 146;

    impl_->imu_connect_btn = CreateWindowExA(
        0, "BUTTON", "Connect IMU",
        WS_CHILD | WS_VISIBLE | WS_TABSTOP | BS_PUSHBUTTON,
        x2, y2, 102, h, impl_->main_hwnd,
        reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdImuConnectBtn)), hinst, nullptr);
    setUiFont(impl_->imu_connect_btn);
    x2 += 108;

    impl_->imu_zero_btn = CreateWindowExA(
        0, "BUTTON", "Zero IMU",
        WS_CHILD | WS_VISIBLE | WS_TABSTOP | BS_PUSHBUTTON,
        x2, y2, 74, h, impl_->main_hwnd,
        reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdImuZeroBtn)), hinst, nullptr);
    setUiFont(impl_->imu_zero_btn);
    x2 += 84;

    impl_->imu_status_x = x2;
    impl_->imu_status_label = CreateWindowExA(
        0, "STATIC", "IMU: Disconnected (optional for 2D SLAM, required for 3D Tilt-Sweep)",
        WS_CHILD | WS_VISIBLE | SS_CENTERIMAGE | SS_LEFTNOWORDWRAP,
        x2, y2, 500, h, impl_->main_hwnd, nullptr, hinst, nullptr);
    setUiFont(impl_->imu_status_label);

    impl_->viewport_hwnd = CreateWindowExA(
        0,
        vp_wc.lpszClassName,
        "",
        WS_CHILD | WS_VISIBLE | WS_CLIPSIBLINGS | WS_CLIPCHILDREN,
        0,
        kToolbarTotalHeight,
        100,
        100,
        impl_->main_hwnd,
        nullptr,
        hinst,
        nullptr);

    impl_->hex_header_label = CreateWindowExA(
        0, "STATIC", "Serial RX Hex Console  |  Waiting for COM port data...",
        WS_CHILD | WS_VISIBLE | SS_CENTERIMAGE | SS_LEFTNOWORDWRAP,
        0, 0, 100, kConsoleHeaderHeight, impl_->main_hwnd, nullptr, hinst, nullptr);
    setUiFont(impl_->hex_header_label);

    impl_->hex_pause_btn = CreateWindowExA(
        0, "BUTTON", "Pause",
        WS_CHILD | WS_VISIBLE | WS_TABSTOP | BS_PUSHBUTTON,
        0, 0, 72, kConsoleHeaderHeight - 4, impl_->main_hwnd,
        reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdHexPauseBtn)), hinst, nullptr);
    setUiFont(impl_->hex_pause_btn);

    impl_->hex_clear_btn = CreateWindowExA(
        0, "BUTTON", "Clear Log",
        WS_CHILD | WS_VISIBLE | WS_TABSTOP | BS_PUSHBUTTON,
        0, 0, 78, kConsoleHeaderHeight - 4, impl_->main_hwnd,
        reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdHexClearBtn)), hinst, nullptr);
    setUiFont(impl_->hex_clear_btn);

    impl_->hex_edit = CreateWindowExA(
        WS_EX_CLIENTEDGE,
        "EDIT",
        "Waiting for serial data...\r\n",
        WS_CHILD | WS_VISIBLE | WS_VSCROLL | ES_MULTILINE | ES_READONLY | ES_AUTOVSCROLL,
        0, 0, 100, 100,
        impl_->main_hwnd,
        reinterpret_cast<HMENU>(static_cast<INT_PTR>(kIdHexEdit)),
        hinst,
        nullptr);
    if (impl_->hex_edit && impl_->mono_font) {
        SendMessageA(impl_->hex_edit, WM_SETFONT, reinterpret_cast<WPARAM>(impl_->mono_font), TRUE);
        SendMessageA(impl_->hex_edit, EM_SETLIMITTEXT, 262144, 0);
    }

    RECT client{};
    GetClientRect(impl_->main_hwnd, &client);
    impl_->layoutChildren(client.right - client.left, client.bottom - client.top);

    if (!impl_->viewport_hwnd) {
        return false;
    }

    impl_->render_window = vtkSmartPointer<vtkRenderWindow>::New();
    impl_->render_window->SetParentId(static_cast<void*>(impl_->viewport_hwnd));
    impl_->render_window->SetPosition(0, 0);
    impl_->render_window->SetSize(impl_->viewport_w, impl_->viewport_h);
    impl_->interactor = vtkSmartPointer<vtkRenderWindowInteractor>::New();

    return true;
}

void GuiWindow::show() {
    if (impl_ && impl_->main_hwnd) {
        ShowWindow(impl_->main_hwnd, SW_SHOW);
        UpdateWindow(impl_->main_hwnd);
    }
}

void GuiWindow::close() {
    if (impl_) {
        impl_->vtk_initialized = false;
        impl_->interactor = nullptr;
        impl_->render_window = nullptr;
        if (impl_->main_hwnd) {
            DestroyWindow(impl_->main_hwnd);
            impl_->main_hwnd = nullptr;
            impl_->viewport_hwnd = nullptr;
        }
        impl_->closed = true;
    }
}

bool GuiWindow::isClosed() const {
    return !impl_ || impl_->closed || impl_->main_hwnd == nullptr;
}

vtkSmartPointer<vtkRenderWindow> GuiWindow::renderWindow() const {
    return impl_ ? impl_->render_window : nullptr;
}

vtkSmartPointer<vtkRenderWindowInteractor> GuiWindow::interactor() const {
    return impl_ ? impl_->interactor : nullptr;
}

void GuiWindow::initializeInteractor() {
    if (impl_ && impl_->render_window && impl_->interactor) {
        impl_->render_window->SetSize(impl_->viewport_w, impl_->viewport_h);
        impl_->interactor->Initialize();
        impl_->vtk_initialized = true;
    }
}

void GuiWindow::render() {
    if (impl_ && impl_->render_window) {
        impl_->render_window->Render();
    }
}

void GuiWindow::setPortList(const std::vector<std::string>& ports, const std::string& selected_port) {
    if (!impl_ || !impl_->port_combo) {
        return;
    }

    SendMessageA(impl_->port_combo, CB_RESETCONTENT, 0, 0);
    int selected_idx = -1;
    for (const auto& p : ports) {
        const LRESULT idx = SendMessageA(
            impl_->port_combo, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>(p.c_str()));
        if (!selected_port.empty() && _stricmp(p.c_str(), selected_port.c_str()) == 0) {
            selected_idx = static_cast<int>(idx);
        }
    }

    if (selected_idx >= 0) {
        SendMessageA(impl_->port_combo, CB_SETCURSEL, static_cast<WPARAM>(selected_idx), 0);
    } else if (!selected_port.empty()) {
        SetWindowTextA(impl_->port_combo, selected_port.c_str());
    } else if (!ports.empty()) {
        SendMessageA(impl_->port_combo, CB_SETCURSEL, 0, 0);
    }

    impl_->updateConnectButtonLabel();
}

std::string GuiWindow::selectedPort() const {
    return (impl_ && impl_->port_combo) ? getComboText(impl_->port_combo) : std::string{};
}

void GuiWindow::setConnectionState(bool connected, const std::string& active_port) {
    if (!impl_) return;
    impl_->connected = connected;
    impl_->active_port = active_port;
    impl_->updateConnectButtonLabel();
}

void GuiWindow::setImuPortList(const std::vector<std::string>& ports, const std::string& selected_port) {
    if (!impl_ || !impl_->imu_port_combo) {
        return;
    }

    SendMessageA(impl_->imu_port_combo, CB_RESETCONTENT, 0, 0);
    int selected_idx = -1;
    for (const auto& p : ports) {
        const LRESULT idx = SendMessageA(
            impl_->imu_port_combo, CB_ADDSTRING, 0, reinterpret_cast<LPARAM>(p.c_str()));
        if (!selected_port.empty() && _stricmp(p.c_str(), selected_port.c_str()) == 0) {
            selected_idx = static_cast<int>(idx);
        }
    }

    if (selected_idx >= 0) {
        SendMessageA(impl_->imu_port_combo, CB_SETCURSEL, static_cast<WPARAM>(selected_idx), 0);
    } else if (!selected_port.empty()) {
        SetWindowTextA(impl_->imu_port_combo, selected_port.c_str());
    } else if (!ports.empty()) {
        SendMessageA(impl_->imu_port_combo, CB_SETCURSEL, 0, 0);
    }

    impl_->updateImuConnectButtonLabel();
}

std::string GuiWindow::selectedImuPort() const {
    return (impl_ && impl_->imu_port_combo) ? getComboText(impl_->imu_port_combo) : std::string{};
}

int GuiWindow::selectedImuProtocol() const {
    if (!impl_ || !impl_->imu_proto_combo) return 0;
    const LRESULT idx = SendMessageA(impl_->imu_proto_combo, CB_GETCURSEL, 0, 0);
    return (idx == CB_ERR) ? 0 : static_cast<int>(idx);
}

void GuiWindow::setImuProtocol(int protocol_index) {
    if (impl_ && impl_->imu_proto_combo) {
        SendMessageA(impl_->imu_proto_combo, CB_SETCURSEL, static_cast<WPARAM>(protocol_index), 0);
    }
}

void GuiWindow::setImuConnectionState(bool connected, const std::string& active_port) {
    if (!impl_) return;
    impl_->imu_connected = connected;
    impl_->active_imu_port = active_port;
    impl_->updateImuConnectButtonLabel();
}

void GuiWindow::setImuStatusText(const std::string& status_text) {
    if (impl_ && impl_->imu_status_label) {
        SetWindowTextA(impl_->imu_status_label, status_text.c_str());
    }
}

void GuiWindow::setMappingMode(int mode_index) {
    if (impl_ && impl_->mode_combo) {
        SendMessageA(impl_->mode_combo, CB_SETCURSEL, static_cast<WPARAM>(mode_index), 0);
    }
}

void GuiWindow::setWindowTitle(const std::string& title) {
    if (impl_ && impl_->main_hwnd) {
        SetWindowTextA(impl_->main_hwnd, title.c_str());
    }
}

void GuiWindow::setHexConsoleText(const std::string& text, bool scroll_to_bottom) {
    if (!impl_ || !impl_->hex_edit) {
        return;
    }
    SendMessageA(impl_->hex_edit, WM_SETREDRAW, FALSE, 0);
    SetWindowTextA(impl_->hex_edit, text.c_str());
    if (scroll_to_bottom && !text.empty()) {
        const int len = static_cast<int>(text.size());
        SendMessageA(impl_->hex_edit, EM_SETSEL, static_cast<WPARAM>(len), static_cast<LPARAM>(len));
        SendMessageA(impl_->hex_edit, EM_SCROLLCARET, 0, 0);
    }
    SendMessageA(impl_->hex_edit, WM_SETREDRAW, TRUE, 0);
    InvalidateRect(impl_->hex_edit, nullptr, TRUE);
}

void GuiWindow::setHexConsoleHeader(const std::string& header_text) {
    if (impl_ && impl_->hex_header_label) {
        SetWindowTextA(impl_->hex_header_label, header_text.c_str());
    }
}

bool GuiWindow::isHexConsoleVisible() const {
    return impl_ && impl_->hex_visible;
}

bool GuiWindow::isHexConsolePaused() const {
    return impl_ && impl_->hex_paused;
}

bool GuiWindow::pumpEvents(std::uint32_t wait_ms) {
    if (isClosed()) {
        return false;
    }

    MSG msg{};
    bool got_msg = false;
    while (PeekMessageA(&msg, nullptr, 0, 0, PM_REMOVE)) {
        got_msg = true;
        if (msg.message == WM_QUIT) {
            if (impl_) {
                impl_->closed = true;
            }
            return false;
        }
        TranslateMessage(&msg);
        DispatchMessageA(&msg);
    }

    if (!got_msg && wait_ms > 0 && !isClosed()) {
        MsgWaitForMultipleObjects(0, nullptr, FALSE, wait_ms, QS_ALLINPUT);
        while (PeekMessageA(&msg, nullptr, 0, 0, PM_REMOVE)) {
            if (msg.message == WM_QUIT) {
                if (impl_) {
                    impl_->closed = true;
                }
                return false;
            }
            TranslateMessage(&msg);
            DispatchMessageA(&msg);
        }
    }

    return !isClosed();
}

} // namespace m10
