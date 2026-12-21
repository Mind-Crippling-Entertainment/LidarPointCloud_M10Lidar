#include "gui_window.hpp"

#include <QVTKOpenGLNativeWidget.h>
#include <vtkGenericOpenGLRenderWindow.h>

#include <QApplication>
#include <QCheckBox>
#include <QCloseEvent>
#include <QComboBox>
#include <QFileDialog>
#include <QFontDatabase>
#include <QHBoxLayout>
#include <QLabel>
#include <QMainWindow>
#include <QPlainTextEdit>
#include <QPushButton>
#include <QScrollBar>
#include <QSignalBlocker>
#include <QSplitter>
#include <QSurfaceFormat>
#include <QVBoxLayout>
#include <QWidget>

#include <algorithm>
#include <chrono>
#include <memory>
#include <thread>

namespace m10 {

namespace {

class LidarMainWindow : public QMainWindow {
public:
    explicit LidarMainWindow(bool* closed_flag, QWidget* parent = nullptr)
        : QMainWindow(parent), closed_flag_(closed_flag) {}

protected:
    void closeEvent(QCloseEvent* event) override {
        if (closed_flag_) {
            *closed_flag_ = true;
        }
        QMainWindow::closeEvent(event);
    }

private:
    bool* closed_flag_ = nullptr;
};

} // namespace

struct GuiWindow::Impl {
    int dummy_argc = 1;
    char dummy_arg0[32] = "m10_lidar_viewer";
    char* dummy_argv[2] = {dummy_arg0, nullptr};

    std::unique_ptr<QApplication> app;
    std::unique_ptr<LidarMainWindow> window;

    // Row 1: LiDAR & Mapping Mode controls
    QComboBox* port_combo = nullptr;
    QPushButton* refresh_btn = nullptr;
    QPushButton* connect_btn = nullptr;
    QComboBox* mode_combo = nullptr;
    QPushButton* save_btn = nullptr;
    QPushButton* save_as_btn = nullptr;
    QPushButton* clear_btn = nullptr;
    QPushButton* reset_btn = nullptr;
    QCheckBox* hex_toggle_check = nullptr;

    // Row 2: BNO055 IMU controls
    QComboBox* imu_port_combo = nullptr;
    QComboBox* imu_proto_combo = nullptr;
    QPushButton* imu_connect_btn = nullptr;
    QPushButton* imu_zero_btn = nullptr;
    QLabel* imu_status_label = nullptr;

    QVTKOpenGLNativeWidget* vtk_widget = nullptr;
    QWidget* console_panel = nullptr;
    QLabel* hex_header_label = nullptr;
    QPushButton* hex_pause_btn = nullptr;
    QPushButton* hex_clear_btn = nullptr;
    QPlainTextEdit* hex_edit = nullptr;

    vtkSmartPointer<vtkGenericOpenGLRenderWindow> render_window;

    GuiCallbacks callbacks;
    bool closed = false;
    bool connected = false;
    bool imu_connected = false;
    bool hex_visible = true;
    bool hex_paused = false;
    std::string active_port;
    std::string active_imu_port;

    void updateConnectButtonLabel() {
        if (!connect_btn || !port_combo) {
            return;
        }
        const QString chosen = port_combo->currentText().trimmed();
        const QString active = QString::fromStdString(active_port);
        if (connected && !active.isEmpty() && chosen.compare(active, Qt::CaseInsensitive) == 0) {
            connect_btn->setText("Disconnect");
        } else {
            connect_btn->setText("Connect");
        }
    }

    void updateImuConnectButtonLabel() {
        if (!imu_connect_btn || !imu_port_combo) {
            return;
        }
        const QString chosen = imu_port_combo->currentText().trimmed();
        const QString active = QString::fromStdString(active_imu_port);
        if (imu_connected && !active.isEmpty() && chosen.compare(active, Qt::CaseInsensitive) == 0) {
            imu_connect_btn->setText("Disconnect IMU");
        } else {
            imu_connect_btn->setText("Connect IMU");
        }
    }
};

GuiWindow::~GuiWindow() {
    close();
    delete impl_;
    impl_ = nullptr;
}

bool GuiWindow::create(const std::string& title, int width, int height, GuiCallbacks callbacks) {
    if (impl_) {
        return false;
    }
    impl_ = new Impl();
    impl_->callbacks = std::move(callbacks);

    QSurfaceFormat::setDefaultFormat(QVTKOpenGLNativeWidget::defaultFormat());

    if (!QApplication::instance()) {
        impl_->app = std::make_unique<QApplication>(impl_->dummy_argc, impl_->dummy_argv);
    }

    impl_->window = std::make_unique<LidarMainWindow>(&impl_->closed);
    impl_->window->setWindowTitle(QString::fromStdString(title));
    impl_->window->resize(width, height);

    auto* central = new QWidget(impl_->window.get());
    auto* root_layout = new QVBoxLayout(central);
    root_layout->setContentsMargins(0, 0, 0, 0);
    root_layout->setSpacing(0);

    // Row 1: LiDAR & Mapping Mode toolbar
    auto* toolbar1 = new QWidget(central);
    toolbar1->setFixedHeight(42);
    auto* tb1 = new QHBoxLayout(toolbar1);
    tb1->setContentsMargins(10, 5, 10, 5);
    tb1->setSpacing(6);

    impl_->port_combo = new QComboBox(toolbar1);
    impl_->port_combo->setEditable(true);
    impl_->port_combo->setMinimumWidth(185);

    impl_->refresh_btn = new QPushButton("Refresh", toolbar1);
    impl_->connect_btn = new QPushButton("Connect", toolbar1);

    impl_->mode_combo = new QComboBox(toolbar1);
    impl_->mode_combo->addItem("Live 360 deg Scan");
    impl_->mode_combo->addItem("Accumulate (Static)");
    impl_->mode_combo->addItem("2D Moving SLAM");
    impl_->mode_combo->addItem("3D Tilt-Sweep (IMU)");

    impl_->save_btn = new QPushButton("Save PCD", toolbar1);
    impl_->save_as_btn = new QPushButton("Save As...", toolbar1);
    impl_->clear_btn = new QPushButton("Clear Map", toolbar1);
    impl_->reset_btn = new QPushButton("Reset View", toolbar1);
    impl_->hex_toggle_check = new QCheckBox("Hex Console", toolbar1);
    impl_->hex_toggle_check->setChecked(true);

    tb1->addWidget(new QLabel("LiDAR Port:", toolbar1));
    tb1->addWidget(impl_->port_combo);
    tb1->addWidget(impl_->refresh_btn);
    tb1->addWidget(impl_->connect_btn);
    tb1->addSpacing(8);
    tb1->addWidget(new QLabel("Mode:", toolbar1));
    tb1->addWidget(impl_->mode_combo);
    tb1->addSpacing(8);
    tb1->addWidget(impl_->save_btn);
    tb1->addWidget(impl_->save_as_btn);
    tb1->addWidget(impl_->clear_btn);
    tb1->addWidget(impl_->reset_btn);
    tb1->addSpacing(6);
    tb1->addWidget(impl_->hex_toggle_check);
    tb1->addStretch(1);
    root_layout->addWidget(toolbar1);

    // Row 2: BNO055 IMU toolbar
    auto* toolbar2 = new QWidget(central);
    toolbar2->setFixedHeight(38);
    auto* tb2 = new QHBoxLayout(toolbar2);
    tb2->setContentsMargins(10, 3, 10, 5);
    tb2->setSpacing(6);

    impl_->imu_port_combo = new QComboBox(toolbar2);
    impl_->imu_port_combo->setEditable(true);
    impl_->imu_port_combo->setMinimumWidth(145);

    impl_->imu_proto_combo = new QComboBox(toolbar2);
    impl_->imu_proto_combo->addItem("CSV Bridge (115200)");
    impl_->imu_proto_combo->addItem("BNO055 UART (115200)");

    impl_->imu_connect_btn = new QPushButton("Connect IMU", toolbar2);
    impl_->imu_zero_btn = new QPushButton("Zero IMU", toolbar2);
    impl_->imu_status_label = new QLabel(
        "IMU: Disconnected (optional for 2D SLAM, required for 3D Tilt-Sweep)", toolbar2);

    tb2->addWidget(new QLabel("BNO055 IMU:", toolbar2));
    tb2->addWidget(impl_->imu_port_combo);
    tb2->addWidget(impl_->imu_proto_combo);
    tb2->addWidget(impl_->imu_connect_btn);
    tb2->addWidget(impl_->imu_zero_btn);
    tb2->addSpacing(8);
    tb2->addWidget(impl_->imu_status_label, 1);
    root_layout->addWidget(toolbar2);

    // Vertical splitter: 3D VTK viewport on top, docked Hex Console on bottom
    auto* splitter = new QSplitter(Qt::Vertical, central);

    impl_->vtk_widget = new QVTKOpenGLNativeWidget(splitter);
    impl_->render_window = vtkSmartPointer<vtkGenericOpenGLRenderWindow>::New();
    impl_->vtk_widget->setRenderWindow(impl_->render_window);
    splitter->addWidget(impl_->vtk_widget);

    impl_->console_panel = new QWidget(splitter);
    auto* console_layout = new QVBoxLayout(impl_->console_panel);
    console_layout->setContentsMargins(0, 0, 0, 0);
    console_layout->setSpacing(0);

    auto* console_header = new QWidget(impl_->console_panel);
    console_header->setFixedHeight(30);
    auto* hdr_layout = new QHBoxLayout(console_header);
    hdr_layout->setContentsMargins(8, 2, 8, 2);
    hdr_layout->setSpacing(6);

    impl_->hex_header_label = new QLabel("Serial RX Hex Console  |  Waiting for serial data...", console_header);
    impl_->hex_pause_btn = new QPushButton("Pause", console_header);
    impl_->hex_clear_btn = new QPushButton("Clear Log", console_header);
    impl_->hex_pause_btn->setFixedWidth(78);
    impl_->hex_clear_btn->setFixedWidth(84);

    hdr_layout->addWidget(impl_->hex_header_label, 1);
    hdr_layout->addWidget(impl_->hex_pause_btn);
    hdr_layout->addWidget(impl_->hex_clear_btn);
    console_layout->addWidget(console_header);

    impl_->hex_edit = new QPlainTextEdit(impl_->console_panel);
    impl_->hex_edit->setReadOnly(true);
    impl_->hex_edit->setLineWrapMode(QPlainTextEdit::NoWrap);
    impl_->hex_edit->setFont(QFontDatabase::systemFont(QFontDatabase::FixedFont));
    impl_->hex_edit->setStyleSheet(
        "QPlainTextEdit { background-color: #12161C; color: #A5E6B9; border: none; }");
    impl_->hex_edit->setPlainText("Waiting for serial data...\n");
    console_layout->addWidget(impl_->hex_edit, 1);

    splitter->addWidget(impl_->console_panel);
    splitter->setStretchFactor(0, 3);
    splitter->setStretchFactor(1, 1);
    splitter->setSizes({std::max(300, height - 290), 200});

    root_layout->addWidget(splitter, 1);
    impl_->window->setCentralWidget(central);

    // Wire signals to callbacks
    QObject::connect(impl_->port_combo, &QComboBox::currentTextChanged, [this](const QString&) {
        impl_->updateConnectButtonLabel();
    });
    QObject::connect(impl_->imu_port_combo, &QComboBox::currentTextChanged, [this](const QString&) {
        impl_->updateImuConnectButtonLabel();
    });
    QObject::connect(impl_->refresh_btn, &QPushButton::clicked, [this]() {
        if (impl_->callbacks.on_refresh_ports) {
            impl_->callbacks.on_refresh_ports();
        }
    });
    QObject::connect(impl_->connect_btn, &QPushButton::clicked, [this]() {
        if (impl_->callbacks.on_connect_or_disconnect) {
            impl_->callbacks.on_connect_or_disconnect(selectedPort());
        }
    });
    QObject::connect(impl_->imu_connect_btn, &QPushButton::clicked, [this]() {
        if (impl_->callbacks.on_imu_connect_or_disconnect) {
            impl_->callbacks.on_imu_connect_or_disconnect(selectedImuPort(), selectedImuProtocol());
        }
    });
    QObject::connect(impl_->imu_zero_btn, &QPushButton::clicked, [this]() {
        if (impl_->callbacks.on_imu_zero) {
            impl_->callbacks.on_imu_zero();
        }
    });
    QObject::connect(impl_->mode_combo, qOverload<int>(&QComboBox::currentIndexChanged), [this](int idx) {
        if (idx >= 0 && impl_->callbacks.on_mapping_mode_changed) {
            impl_->callbacks.on_mapping_mode_changed(idx);
        }
    });
    QObject::connect(impl_->save_btn, &QPushButton::clicked, [this]() {
        if (impl_->callbacks.on_save_pcd) {
            impl_->callbacks.on_save_pcd();
        }
    });
    QObject::connect(impl_->save_as_btn, &QPushButton::clicked, [this]() {
        const QString path = QFileDialog::getSaveFileName(
            impl_->window.get(),
            "Save Point Cloud As",
            "lidar_pointcloud.pcd",
            "PCL Point Cloud (*.pcd);;All Files (*)");
        if (!path.isEmpty() && impl_->callbacks.on_save_pcd_as) {
            impl_->callbacks.on_save_pcd_as(path.toStdString());
        }
    });
    QObject::connect(impl_->clear_btn, &QPushButton::clicked, [this]() {
        if (impl_->callbacks.on_clear_points) {
            impl_->callbacks.on_clear_points();
        }
    });
    QObject::connect(impl_->reset_btn, &QPushButton::clicked, [this]() {
        if (impl_->callbacks.on_reset_view) {
            impl_->callbacks.on_reset_view();
        }
    });
    QObject::connect(impl_->hex_toggle_check, &QCheckBox::toggled, [this](bool visible) {
        impl_->hex_visible = visible;
        if (impl_->console_panel) {
            impl_->console_panel->setVisible(visible);
        }
    });
    QObject::connect(impl_->hex_pause_btn, &QPushButton::clicked, [this]() {
        impl_->hex_paused = !impl_->hex_paused;
        impl_->hex_pause_btn->setText(impl_->hex_paused ? "Resume" : "Pause");
    });
    QObject::connect(impl_->hex_clear_btn, &QPushButton::clicked, [this]() {
        if (impl_->hex_edit) {
            impl_->hex_edit->clear();
        }
        if (impl_->callbacks.on_clear_hex_console) {
            impl_->callbacks.on_clear_hex_console();
        }
    });

    return true;
}

void GuiWindow::show() {
    if (impl_ && impl_->window) {
        impl_->window->show();
    }
}

void GuiWindow::close() {
    if (impl_) {
        impl_->closed = true;
        if (impl_->window) {
            impl_->window->close();
            impl_->window.reset();
        }
        impl_->render_window = nullptr;
        impl_->app.reset();
    }
}

bool GuiWindow::isClosed() const {
    return !impl_ || impl_->closed || !impl_->window;
}

vtkSmartPointer<vtkRenderWindow> GuiWindow::renderWindow() const {
    return impl_ ? vtkSmartPointer<vtkRenderWindow>(impl_->render_window) : nullptr;
}

vtkSmartPointer<vtkRenderWindowInteractor> GuiWindow::interactor() const {
    return (impl_ && impl_->render_window) ? impl_->render_window->GetInteractor() : nullptr;
}

void GuiWindow::initializeInteractor() {
    // QVTKOpenGLNativeWidget manages QVTKInteractor initialization automatically.
}

void GuiWindow::render() {
    if (impl_ && impl_->render_window) {
        impl_->render_window->Render();
    }
}

void GuiWindow::setPortList(const std::vector<std::string>& ports, const std::string& selected_port) {
    if (!impl_ || !impl_->port_combo) return;

    QSignalBlocker blocker(impl_->port_combo);
    impl_->port_combo->clear();
    int selected_idx = -1;
    const QString target = QString::fromStdString(selected_port);

    for (std::size_t i = 0; i < ports.size(); ++i) {
        const QString item = QString::fromStdString(ports[i]);
        impl_->port_combo->addItem(item);
        if (!target.isEmpty() && item.compare(target, Qt::CaseInsensitive) == 0) {
            selected_idx = static_cast<int>(i);
        }
    }

    if (selected_idx >= 0) {
        impl_->port_combo->setCurrentIndex(selected_idx);
    } else if (!target.isEmpty()) {
        impl_->port_combo->setEditText(target);
    } else if (!ports.empty()) {
        impl_->port_combo->setCurrentIndex(0);
    }

    impl_->updateConnectButtonLabel();
}

std::string GuiWindow::selectedPort() const {
    return (impl_ && impl_->port_combo) ? impl_->port_combo->currentText().trimmed().toStdString()
                                        : std::string{};
}

void GuiWindow::setConnectionState(bool connected, const std::string& active_port) {
    if (!impl_) return;
    impl_->connected = connected;
    impl_->active_port = active_port;
    impl_->updateConnectButtonLabel();
}

void GuiWindow::setImuPortList(const std::vector<std::string>& ports, const std::string& selected_port) {
    if (!impl_ || !impl_->imu_port_combo) return;

    QSignalBlocker blocker(impl_->imu_port_combo);
    impl_->imu_port_combo->clear();
    int selected_idx = -1;
    const QString target = QString::fromStdString(selected_port);

    for (std::size_t i = 0; i < ports.size(); ++i) {
        const QString item = QString::fromStdString(ports[i]);
        impl_->imu_port_combo->addItem(item);
        if (!target.isEmpty() && item.compare(target, Qt::CaseInsensitive) == 0) {
            selected_idx = static_cast<int>(i);
        }
    }

    if (selected_idx >= 0) {
        impl_->imu_port_combo->setCurrentIndex(selected_idx);
    } else if (!target.isEmpty()) {
        impl_->imu_port_combo->setEditText(target);
    } else if (!ports.empty()) {
        impl_->imu_port_combo->setCurrentIndex(0);
    }

    impl_->updateImuConnectButtonLabel();
}

std::string GuiWindow::selectedImuPort() const {
    return (impl_ && impl_->imu_port_combo) ? impl_->imu_port_combo->currentText().trimmed().toStdString()
                                            : std::string{};
}

int GuiWindow::selectedImuProtocol() const {
    return (impl_ && impl_->imu_proto_combo) ? std::max(0, impl_->imu_proto_combo->currentIndex()) : 0;
}

void GuiWindow::setImuProtocol(int protocol_index) {
    if (impl_ && impl_->imu_proto_combo) {
        QSignalBlocker blocker(impl_->imu_proto_combo);
        impl_->imu_proto_combo->setCurrentIndex(protocol_index);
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
        impl_->imu_status_label->setText(QString::fromStdString(status_text));
    }
}

void GuiWindow::setMappingMode(int mode_index) {
    if (impl_ && impl_->mode_combo) {
        QSignalBlocker blocker(impl_->mode_combo);
        impl_->mode_combo->setCurrentIndex(mode_index);
    }
}

void GuiWindow::setWindowTitle(const std::string& title) {
    if (impl_ && impl_->window) {
        impl_->window->setWindowTitle(QString::fromStdString(title));
    }
}

void GuiWindow::setHexConsoleText(const std::string& text, bool scroll_to_bottom) {
    if (!impl_ || !impl_->hex_edit) return;
    impl_->hex_edit->setPlainText(QString::fromStdString(text));
    if (scroll_to_bottom) {
        if (auto* sb = impl_->hex_edit->verticalScrollBar()) {
            sb->setValue(sb->maximum());
        }
    }
}

void GuiWindow::setHexConsoleHeader(const std::string& header_text) {
    if (impl_ && impl_->hex_header_label) {
        impl_->hex_header_label->setText(QString::fromStdString(header_text));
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
    QApplication::processEvents(QEventLoop::AllEvents, static_cast<int>(wait_ms));
    if (!isClosed() && wait_ms > 0) {
        std::this_thread::sleep_for(std::chrono::milliseconds(wait_ms));
        QApplication::processEvents(QEventLoop::AllEvents, 4);
    }
    return !isClosed();
}

} // namespace m10
