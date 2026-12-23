# LeiShen M10 LiDAR + BNO055 SLAM & 3D Point Cloud Viewer

Cross-platform C++17 application (Windows & Linux) + **ESP32 DevKit v1 Wi-Fi Access Point firmware** that streams data from a **LeiShen M10 LiDAR** and **Bosch BNO055 9-DOF IMU** over Wi-Fi UDP (or direct USB serial), builds **Point Cloud Library (PCL)** `.pcd` files, and visualizes live scans, **2D Moving SLAM floorplan maps**, and **3D Tilt-Sweep clouds** alongside a live RX Hex Console.

---

## Wireless ESP32 DevKit v1 Setup (Wi-Fi AP: `10.10.1.1` → `10.10.1.2`)

The PlatformIO project in [firmware/ESP32-3D-LIDAR](firmware/ESP32-3D-LIDAR) turns a **DOIT ESP32 DEVKIT V1** into a standalone Wi-Fi Access Point that reads both the **LeiShen M10 LiDAR** (`UART2 @ 460800 bps`) and **Bosch BNO055 IMU** (`I2C @ 100 kHz, 100 Hz NDOF`) and streams them over UDP to your PC.

### 1. Hardware Wiring (ESP32 DevKit v1)

| Component | Pin | ESP32 DevKit v1 Pin | Notes |
| :--- | :--- | :--- | :--- |
| **M10 LiDAR** | `TX` | **`GPIO 16` (`RX2`)** | `460800` bps, `8N1`, 3.3V TTL |
| **M10 LiDAR** | `RX` | **`GPIO 17` (`TX2`)** | Optional |
| **M10 LiDAR** | `5V` / `GND` | External `5V` + shared `GND` | Power M10 from a dedicated 5V rail |
| **BNO055 IMU** | `VIN` | **`3V3`** | Keep `PS0 = GND`, `PS1 = GND` (I2C mode) |
| **BNO055 IMU** | `GND` | **`GND`** | Common ground with ESP32 & M10 |
| **BNO055 IMU** | `SDA` | **`GPIO 21`** | Default ESP32 I2C SDA |
| **BNO055 IMU** | `SCL` | **`GPIO 22`** | Default ESP32 I2C SCL (auto-detects `0x28` or `0x29`) |

### 2. Flash the ESP32 Firmware (PlatformIO)

```bash
cd firmware/ESP32-3D-LIDAR

# Wi-Fi Access Point mode (10.10.1.1 -> 10.10.1.2:5000):
pio run -e esp32-wifi --target upload
pio device monitor -e esp32-wifi

# OR ESP-NOW two-board mode (Sender -> Receiver over USB Serial @ 460800 bps):
pio run -e espnow-receiver --target upload
pio run -e espnow-sender --target upload
```

### ESP-NOW Mode (`firmware/ESP32-3D-LIDAR/src/ESP32 Now/`)

For ultra-low-latency point-to-point wireless streaming without switching your PC's Wi-Fi network:
1. **Automatic MAC Pairing & Flashing** (runs automatically before compiling/uploading `espnow-sender` or `espnow-receiver`; skipped for `esp32-wifi`):
   - **Two ESP32s plugged in at once (Fully Automatic):** Plug both boards into USB and run PlatformIO Upload (or VS Code Task **`Pair & Upload ESP-NOW Boards (Sender + Receiver)`**). `scripts/espnow_mac_sync.py` runs `esptool.py read_mac` on both boards, writes the Receiver's MAC into `sender.cpp` (`RECEIVER_MAC_STR`) and the Sender's MAC into `receiver.cpp` (`SENDER_MAC_STR`), and compiles & flashes both boards to their respective COM ports automatically.
   - **One ESP32 plugged in at a time (Guided):** Plug in Board 1 and click Upload. The script reads Board 1's MAC via `esptool.py read_mac`, writes it into the opposite sketch, prompts you to plug in Board 2, reads Board 2's MAC, writes it into Board 1's sketch, flashes Board 2 while connected, and then prompts you to plug Board 1 back in to flash Board 1.
   - *(Optional)* Set `ESPNOW_SKIP_MAC_SYNC=1` (or pass `-SkipMacSync` to `scripts/pio_active.ps1`) to bypass auto-pairing on a single-board re-flash.
2. **Sender Wiring**: Wire the M10 LiDAR (`GPIO 16/17`) and BNO055 (`GPIO 21/22`) to the Sender ESP32.
3. **ESP-NOW v2 large packets**: both boards use ESP-NOW v2 (up to 1470-byte packets, ~1462 B of M10 data each). This needs ESP-IDF 5.4+ / Arduino-ESP32 3.x, so the `espnow-*` PlatformIO envs use the pioarduino platform (downloaded automatically on first build). The firmware fails to compile on older cores, and both boards print `ESP-NOW v2` on boot (Serial Monitor).
4. **Desktop GUI**: Plug the Receiver ESP32 into your PC, pick **`ESP-NOW Receiver (COMx)`** in the **`LiDAR Port`** dropdown, and click **`Connect`** (or launch `m10_lidar_viewer --espnow COMx`). A single COM port carries both M10 and BNO055 data. The viewer automatically detects the ESP-NOW USB bridge stream and activates **both** the M10 point cloud and the BNO055 IMU over that single USB cable!

### 3. Connect Your PC to the ESP32 Wi-Fi & Launch the GUI

- **Wi-Fi SSID**: `ESP32-M10-LIDAR`
- **Wi-Fi Password**: `lidar1234`
- **ESP32 AP IP**: `10.10.1.1` (Subnet `255.255.255.0`)
- **PC IP**: `10.10.1.2` (assigned automatically as the first DHCP client by the ESP32 SoftAP, or set statically)
- **UDP Stream**: `10.10.1.1` → `10.10.1.2:5000` (carries both raw M10 LiDAR frames and 100 Hz BNO055 quaternions)

Launch `m10_lidar_viewer` (it defaults to **`WiFi UDP (10.10.1.2:5000)`**, or pass `--wifi` / `--udp-port 5000`). Both the M10 point cloud and the BNO055 orientation bar will activate automatically — click **`Zero IMU`** once level and switch **`Mode`** to **`2D Moving SLAM`** or **`3D Tilt-Sweep (IMU)`**.

> **Windows Firewall Note:** If prompted by Windows Defender Firewall on first launch, allow `m10_lidar_viewer.exe` on Private/Public networks so incoming UDP packets on port `5000` are accepted.

---

## Mapping Modes (Selectable in GUI or via `--mode`)

1. **Live 360° Scan (`--mode live`)**: Shows the latest single 360° revolution in local coordinates.
2. **Accumulate (Static) (`--mode accumulate`)**: Accumulates scans in place without pose tracking.
3. **2D Moving SLAM (`--mode slam2d`)**: Walk or roll the LiDAR while keeping it roughly level. Uses PCL 2D scan-to-map ICP (`TransformationEstimation2D`) + 3 cm `VoxelGrid` map fusion, renders your live **trajectory path** (magenta) and **current sensor pose** (yellow sphere), and automatically uses **BNO055 yaw & tilt leveling** when connected (or LiDAR-only ICP when no IMU is attached).
4. **3D Tilt-Sweep (IMU) (`--mode tilt3d`)**: Connect a BNO055 rigidly to the M10 and smoothly tilt/nod/rotate the assembly to sweep a full **3D point cloud** colored by height (`Z`).

---

## BNO055 Wiring & Firmware Setup

Mount the **BNO055** rigidly to the M10 LiDAR base (ideally with the BNO055 `+X` axis aligned to the LiDAR's `0°` forward mark and `+Z` pointing up). Choose **either** connection method below — both are supported directly in the GUI's **BNO055 IMU** bar:

### Option 1 (Recommended): Arduino / ESP32 / RP2040 USB Serial Bridge

1. **Wire BNO055 over I2C** (leave `PS0` and `PS1` LOW / unconnected on most breakouts):

   | BNO055 Pin | Arduino Uno / Nano | ESP32 | Raspberry Pi Pico |
   | :--- | :--- | :--- | :--- |
   | `VIN` | `5V` or `3.3V` | `3.3V` | `3V3` |
   | `GND` | `GND` | `GND` | `GND` |
   | `SDA` | `A4` | `GPIO 21` | `GP4` |
   | `SCL` | `A5` | `GPIO 22` | `GP5` |

2. **Install the Arduino Library**: In Arduino IDE -> Library Manager, install **`Adafruit BNO055`** (and its dependency `Adafruit Unified Sensor`).
3. **Upload the Bridge Sketch**: Open and flash [firmware/bno055_serial_bridge/bno055_serial_bridge.ino](firmware/bno055_serial_bridge/bno055_serial_bridge.ino). It streams fused 9-DOF NDOF quaternions + calibration status at `115200` bps (`100 Hz`):
   ```text
   QUAT,<w>,<x>,<y>,<z>,<cal_sys>,<cal_gyro>,<cal_accel>,<cal_mag>
   ```
4. **Connect in the Viewer**: Select the Arduino/ESP32 port in the **`BNO055 IMU`** dropdown, leave protocol on **`CSV Bridge (115200)`**, click **`Connect IMU`**, then click **`Zero IMU`** once level.

### Option 2 (No Microcontroller): Direct USB-to-UART Adapter (CP2102 / FTDI / CH340)

The BNO055 includes a built-in `115200` bps UART mode when `PS1` is pulled HIGH:

| BNO055 Pin | Connect To |
| :--- | :--- |
| `VIN` | `3.3V` (use a 3.3V logic USB-UART adapter!) |
| `GND` | `GND` |
| `PS1` | **`3.3V` (HIGH)** — enables UART mode |
| `PS0` | **`GND` (LOW)** |
| `SDA` *(UART RX)* | USB-UART **`TX`** |
| `SCL` *(UART TX)* | USB-UART **`RX`** |

In the viewer's **`BNO055 IMU`** bar, pick the adapter's serial port, switch protocol to **`BNO055 UART (115200)`**, and click **`Connect IMU`**.

> **Calibration Tip:** Move the BNO055 gently in a figure-8 and hold it still for a second until `Cal(S/G/A/M)` in the IMU bar climbs toward `3/3/3/3`, then click **`Zero IMU`** before starting a sweep or SLAM run.

---

## Protocol Implementation (`M10 Data output protocal V1.0.pdf`)

- **LiDAR Serial Port**: `COM3` on Windows / `/dev/ttyUSB0` on Linux (selectable in the GUI or via `--port`), `460800` bps, `8N1`.
- **Frame Format** (auto-detects both **90-byte** PDF V1.0 frames and **92-byte** hardware frames ending with `0xFA 0xFB`, big-endian):
  - `Byte_0..1`: Frame header `0xA5 0x5A`
  - `Byte_2..3`: `angle_CodedDisc` in hundredths of a degree (`0..36000`, stepping every `15°`)
  - `Byte_4..5`: `speed` time count; `RPM = 2500000 / time` (`Hz = RPM / 60`)
  - `Byte_6..89`: `Distance_1..Distance_42` (42 distances in millimeters across `15°`, `15° / 42` per point)
  - `Byte_90..91` *(optional)*: Frame tail `0xFA 0xFB`

---

## Building & Running on Linux (Ubuntu / Debian / WSL)

### 1. Install Dependencies

Tested on Ubuntu 26.04 with PCL built from source, VTK 9.5, and Qt 6 (Qt 5 is also auto-detected on older Ubuntu releases):

```bash
sudo apt-get update
sudo apt-get install -y \
    build-essential \
    cmake \
    git \
    pkg-config \
    libeigen3-dev \
    libflann-dev \
    libboost-all-dev \
    libqhull-dev \
    liblz4-dev \
    libvtk9-dev \
    libvtk9-qt-dev \
    qt6-base-dev
```
*(On distros where `libvtk9-qt-dev` links against Qt 5, install `qtbase5-dev` instead of `qt6-base-dev`.)*

### 2. Build Using the Linux Build Script

```bash
chmod +x build_linux.sh

# Clones & builds latest PCL from source (into ./.pcl/install), builds viewer (./build-linux), and runs unit tests
./build_linux.sh

# Or install Ubuntu/Debian prerequisites and build PCL + viewer in one step:
./build_linux.sh --install-deps
```

Script options:
- `--build-dir <DIR>`: Custom build directory (default: `./build-linux`). **WSL2 tip:** if your repo is on `/mnt/c` or `/mnt/i`, pass `--build-dir /tmp/m10-build` for much faster builds on native Linux ext4.
- `--rebuild-pcl`: Pull latest upstream PCL source and rebuild PCL from scratch.
- `--pcl-dir <DIR>`: Use an existing PCL CMake config directory instead of building PCL from source.
- `--build-type <Release|Debug>`, `--clean`, `--no-test`, `-j <N>`.

### 3. Manual CMake Build (Linux)

```bash
cmake -S . -B build-linux -DCMAKE_BUILD_TYPE=Release
cmake --build build-linux --parallel "$(nproc)"
ctest --test-dir build-linux --output-on-failure
```

### 4. Run on Linux

Grant serial port access once (log out and back in after running):

```bash
sudo usermod -aG dialout "$USER"
```

```bash
# Live LiDAR + BNO055 2D Moving SLAM
./build-linux/m10_lidar_viewer --port /dev/ttyUSB0 --imu-port /dev/ttyACM0 --mode slam2d

# Preview 2D Moving SLAM or 3D Tilt-Sweep without hardware attached
./build-linux/m10_lidar_viewer --simulate --mode slam2d
./build-linux/m10_lidar_viewer --simulate --mode tilt3d
```

> **WSL2 Note:** WSLg supports running the Qt+VTK GUI window directly. To access physical USB devices inside WSL2, attach them with [`usbipd-win`](https://learn.microsoft.com/windows/wsl/connect-usb) so they appear as `/dev/ttyUSB*` or `/dev/ttyACM*`.

---

## Building & Running on Windows

### Build Using the Windows Build Script

Requires Visual Studio (MSVC) and Git. If PCL is not already installed on your machine, the script automatically clones the latest `vcpkg` into `.vcpkg/` and builds the latest **PCL (`pcl[visualization]:x64-windows`)** from source before compiling the viewer.

```powershell
# Build (Release) and run unit tests (outputs to .\build)
powershell -ExecutionPolicy Bypass -File .\build_windows.ps1

# Optional flags:
powershell -ExecutionPolicy Bypass -File .\build_windows.ps1 -BuildType Debug -Clean -NoTest -Jobs 8
```

### Manual CMake Build (Windows)

```powershell
cmd /c "`"C:\Program Files\Microsoft Visual Studio\18\Community\VC\Auxiliary\Build\vcvars64.bat`" && `"C:\Program Files\Microsoft Visual Studio\18\Community\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe`" -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_MAKE_PROGRAM=`"C:/Program Files/Microsoft Visual Studio/18/Community/Common7/IDE/CommonExtensions/Microsoft/CMake/Ninja/ninja.exe`""
cmd /c "`"C:\Program Files\Microsoft Visual Studio\18\Community\VC\Auxiliary\Build\vcvars64.bat`" && `"C:\Program Files\Microsoft Visual Studio\18\Community\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe`" --build build"
```

### Run on Windows

```powershell
# Default: listens on WiFi UDP (10.10.1.2:5000) for ESP32 M10 + BNO055 stream
.\build\m10_lidar_viewer.exe

# Explicit Wi-Fi UDP mode (optional custom port)
.\build\m10_lidar_viewer.exe --wifi --mode tilt3d

# Direct USB serial mode: opens COM3 (460800 8N1) with BNO055 on COM4
.\build\m10_lidar_viewer.exe --port COM3 --imu-port COM4 --mode slam2d

# Preview moving 2D SLAM or 3D Tilt-Sweep before wiring hardware
.\build\m10_lidar_viewer.exe --simulate --mode slam2d
.\build\m10_lidar_viewer.exe --simulate --mode tilt3d

# Run all unit tests
.\build\test_m10_protocol.exe
```

---

## Visualizer Window Controls

**Row 1 (LiDAR & Mapping):**
- **`LiDAR Port`** dropdown + **`Refresh`** + **`Connect` / `Disconnect`**
- **`Mode`** dropdown: `Live 360 deg Scan`, `Accumulate (Static)`, `2D Moving SLAM`, `3D Tilt-Sweep (IMU)`
- **`Save PCD`** / **`Save As...`** / **`Clear Map`** / **`Reset View`** / **`Hex Console`** toggle

**Row 2 (BNO055 IMU):**
- **`BNO055 IMU`** port dropdown + protocol selector (`CSV Bridge (115200)` / `BNO055 UART (115200)`)
- **`Connect IMU` / `Disconnect IMU`** + **`Zero IMU`** + live `Yaw / Pitch / Roll` & `Cal(S/G/A/M)` readout

**Bottom Serial RX Hex Console:**
- Live raw hex + ASCII dump of incoming LiDAR serial bytes, `Total RX`, `KB/s`, **`Pause` / `Resume`**, and **`Clear Log`**.

**Viewport Keyboard & Mouse Shortcuts:**
- **`1`–`4`**: Switch mapping mode (`1` Live, `2` Accumulate, `3` 2D Moving SLAM, `4` 3D Tilt-Sweep)
- **`S`**: Save current point cloud / map to `.pcd`
- **`C`**: Clear current map / trajectory
- **`Z`**: Zero / tare BNO055 orientation
- **`R`**: Reset camera (top-down for 2D modes, 3D isometric for 3D Tilt-Sweep)
- **`Q`** (or close window): Save final `.pcd` file and exit
- **Mouse**: Left-drag to rotate, middle-drag/Shift+drag to pan, scroll to zoom
