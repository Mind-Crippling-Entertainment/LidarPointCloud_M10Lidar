# LeiShen M10 LiDAR Point Cloud Builder & Visualizer

Cross-platform C++17 application (Windows & Linux) that reads raw serial packets from a **LeiShen M10 LiDAR**, converts the 360° scan into a **Point Cloud Library (PCL)** `.pcd` file, and renders live LiDAR readings in an interactive 3D/2D `PCLVisualizer` window with a live serial RX hex console.

## Protocol Implementation (`M10 Data output protocal V1.0.pdf`)

- **Serial Port**: `COM3` on Windows / `/dev/ttyUSB0` on Linux (selectable in the GUI or via `--port`), `460800` bps, `8` data bits, `NONE` parity, `1` stop bit (`8N1`).
- **Frame Format** (auto-detects both **90-byte** PDF V1.0 frames and **92-byte** hardware frames ending with `0xFA 0xFB`, big-endian):
  - `Byte_0..1`: Frame header `0xA5 0x5A`
  - `Byte_2..3`: `angle_CodedDisc` in hundredths of a degree (`0..36000`, incrementing every `15°`)
  - `Byte_4..5`: `speed` time count; motor speed `RPM = 2500000 / time` (`Hz = RPM / 60`)
  - `Byte_6..89`: `Distance_1..Distance_42` (42 distances in millimeters across the `15°` sector, `15° / 42` per point)
  - `Byte_90..91` *(optional)*: Frame tail `0xFA 0xFB`
- **Cartesian Mapping**:
  - `distance_m = distance_mm / 1000.0`
  - `x = distance_m * cos(angle_rad)`, `y = distance_m * sin(angle_rad)`, `z = 0.0`

---

## Building & Running on Linux (Ubuntu / Debian / WSL)

### 1. Install Dependencies

On Ubuntu / Debian (tested on Ubuntu 26.04 with PCL 1.15, VTK 9.5, and Qt 6; Qt 5 is also automatically detected on older Ubuntu releases):

```bash
sudo apt-get update
sudo apt-get install -y \
    build-essential \
    cmake \
    pkg-config \
    libpcl-dev \
    libvtk9-dev \
    libvtk9-qt-dev \
    qt6-base-dev
```
*(If your distro's `libvtk9-qt-dev` links against Qt 5 instead of Qt 6, install `qtbase5-dev` instead of `qt6-base-dev` — `CMakeLists.txt` automatically detects whichever is installed.)*

### 2. Build Using the Linux Build Script

```bash
chmod +x build_linux.sh

# Build (Release) and run unit tests (outputs to ./build-linux)
./build_linux.sh

# Or install Ubuntu/Debian dependencies and build in one step:
./build_linux.sh --install-deps
```

Common script options:
- `--build-dir <DIR>`: Custom build directory (default: `./build-linux`). **WSL2 tip:** if your repo is on `/mnt/c` or `/mnt/i`, pass `--build-dir /tmp/m10-build` for much faster builds on native Linux ext4.
- `--build-type <Release|Debug>`: Select CMake build type (default: `Release`).
- `--clean`: Wipe the build directory before configuring.
- `--no-test`: Skip running `ctest` after compiling.
- `-j <N>`: Set parallel build jobs.

### 3. Manual CMake Build (Linux)

```bash
cmake -S . -B build-linux -DCMAKE_BUILD_TYPE=Release
cmake --build build-linux --parallel "$(nproc)"
ctest --test-dir build-linux --output-on-failure
```

### 4. Run on Linux

Grant your user serial port access once (log out and back in after running):

```bash
sudo usermod -aG dialout "$USER"
```

Then run the viewer:

```bash
# Read from /dev/ttyUSB0 (460800 8N1), open Qt+VTK visualizer, and save lidar_pointcloud.pcd
./build-linux/m10_lidar_viewer --port /dev/ttyUSB0

# Preview the GUI & PCD output with simulated M10 packets (no hardware needed)
./build-linux/m10_lidar_viewer --simulate

# Headless capture to ASCII PCD
./build-linux/m10_lidar_viewer --port /dev/ttyUSB0 --no-gui --max-scans 5 --output scan.pcd --ascii
```

> **WSL2 Note:** WSLg supports running the Qt+VTK GUI window directly. To access a physical USB LiDAR inside WSL2, attach the USB-to-serial adapter using [`usbipd-win`](https://learn.microsoft.com/windows/wsl/connect-usb) so it appears as `/dev/ttyUSB0`.

---

## Building & Running on Windows

### Build from Source

Requires Visual Studio (MSVC) and PCL (`PCL_ROOT` environment variable, e.g., `C:\Program Files\PCL 1.15.1`).

```powershell
cmd /c "`"C:\Program Files\Microsoft Visual Studio\18\Community\VC\Auxiliary\Build\vcvars64.bat`" && `"C:\Program Files\Microsoft Visual Studio\18\Community\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe`" -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_MAKE_PROGRAM=`"C:/Program Files/Microsoft Visual Studio/18/Community/Common7/IDE/CommonExtensions/Microsoft/CMake/Ninja/ninja.exe`""
cmd /c "`"C:\Program Files\Microsoft Visual Studio\18\Community\VC\Auxiliary\Build\vcvars64.bat`" && `"C:\Program Files\Microsoft Visual Studio\18\Community\Common7\IDE\CommonExtensions\Microsoft\CMake\CMake\bin\cmake.exe`" --build build"
```

### Run on Windows

Default mode opens `COM3` at `460800` bps, launches the Win32 + PCL visual window, and writes `lidar_pointcloud.pcd`:

```powershell
.\build\m10_lidar_viewer.exe

# Save ASCII PCD instead of binary, custom output path
.\build\m10_lidar_viewer.exe --port COM3 --output scan.pcd --ascii

# Accumulate multiple 360-degree scans into a denser cloud
.\build\m10_lidar_viewer.exe --accumulate --save-every 10 --output room.pcd

# Preview the visual window & PCD generation without hardware attached
.\build\m10_lidar_viewer.exe --simulate
```

Run protocol & PCD round-trip unit tests:

```powershell
.\build\test_m10_protocol.exe
```

---

## Visualizer Window Controls

**Top Toolbar:**
- **Port dropdown**: Select any detected serial port (`COMx` on Windows, `/dev/ttyUSB*` / `/dev/ttyACM*` on Linux), type one manually, or choose `Simulated`
- **`Refresh`**: Re-scan serial ports after plugging in or unplugging the LiDAR
- **`Connect` / `Disconnect`**: Connect to the selected serial port (`460800` 8N1), switch ports at runtime, or disconnect
- **`Save PCD`** / **`Save As...`**: Save the current point cloud immediately or choose a custom `.pcd` output path
- **`Accumulate`** / **`Clear`** / **`Reset View`**: Toggle scan accumulation, clear points, or reset to top-down 2D view
- **`Hex Console`**: Show/hide the docked bottom Serial RX Hex Console

**Bottom Serial RX Hex Console:**
- Displays raw bytes received directly from the selected serial port in 16-byte hex + ASCII rows (`offset: hex bytes |ASCII|`), making `A5 5A` headers and packet bytes easy to verify.
- Shows live total received bytes (`Total RX`) and throughput (`KB/s`).
- **`Pause` / `Resume`**: Freeze the console output to inspect or copy bytes (`Ctrl+C`) without stopping LiDAR capture.
- **`Clear Log`**: Clear the current console buffer.

**Viewport Keyboard & Mouse Shortcuts:**
- **`S`**: Save current point cloud immediately to the `.pcd` file
- **`A`**: Toggle between **Live 360° Scan** and **Accumulate** mode
- **`C`**: Clear accumulated points
- **`R`**: Reset camera to top-down 2D view centered on the LiDAR
- **`Q`** (or close window): Save final `.pcd` file and exit
- **Mouse**: Left-drag to rotate, middle-drag/Shift+drag to pan, scroll to zoom
