#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="${SCRIPT_DIR}/build-linux"
BUILD_TYPE="Release"
INSTALL_DEPS=0
CLEAN_BUILD=0
RUN_TESTS=1
JOBS="$(nproc 2>/dev/null || echo 4)"

usage() {
    cat <<EOF
Usage: ./build_linux.sh [options]

Options:
  --install-deps       Install required Ubuntu/Debian packages via apt-get
  --build-dir <DIR>    Build directory (default: ./build-linux)
  --build-type <TYPE>  CMake build type: Release or Debug (default: Release)
  --clean              Remove the build directory before configuring
  --no-test            Skip running unit tests after building
  -j, --jobs <N>       Parallel build jobs (default: ${JOBS})
  -h, --help           Show this help message
EOF
}

while [[ $# -gt 0 ]]; do
    case "$1" in
        --install-deps)
            INSTALL_DEPS=1
            shift
            ;;
        --build-dir)
            BUILD_DIR="$2"
            shift 2
            ;;
        --build-type)
            BUILD_TYPE="$2"
            shift 2
            ;;
        --clean)
            CLEAN_BUILD=1
            shift
            ;;
        --no-test)
            RUN_TESTS=0
            shift
            ;;
        -j|--jobs)
            JOBS="$2"
            shift 2
            ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "Unknown option: $1" >&2
            usage
            exit 1
            ;;
    esac
done

if [[ "${INSTALL_DEPS}" -eq 1 ]]; then
    if ! command -v apt-get >/dev/null 2>&1; then
        echo "Error: --install-deps currently supports Ubuntu/Debian (apt-get)." >&2
        echo "Install CMake, a C++17 compiler, PCL, VTK (with Qt support), and Qt5/Qt6 manually." >&2
        exit 1
    fi

    echo "==> Installing Linux build dependencies via apt-get..."
    QT_PKG="qt6-base-dev"
    if ! apt-cache show qt6-base-dev >/dev/null 2>&1; then
        QT_PKG="qtbase5-dev"
    fi

    sudo apt-get update
    sudo apt-get install -y \
        build-essential \
        cmake \
        pkg-config \
        libpcl-dev \
        libvtk9-dev \
        libvtk9-qt-dev \
        "${QT_PKG}"
fi

if [[ "${CLEAN_BUILD}" -eq 1 ]]; then
    echo "==> Cleaning ${BUILD_DIR}..."
    rm -rf "${BUILD_DIR}"
fi

GENERATOR_ARGS=()
if command -v ninja >/dev/null 2>&1; then
    GENERATOR_ARGS=(-G Ninja)
fi

echo "==> Configuring CMake (${BUILD_TYPE}) in ${BUILD_DIR}..."
cmake -S "${SCRIPT_DIR}" -B "${BUILD_DIR}" \
    "${GENERATOR_ARGS[@]}" \
    -DCMAKE_BUILD_TYPE="${BUILD_TYPE}"

echo "==> Building with ${JOBS} job(s)..."
cmake --build "${BUILD_DIR}" --parallel "${JOBS}"

if [[ "${RUN_TESTS}" -eq 1 ]]; then
    echo "==> Running unit tests..."
    ctest --test-dir "${BUILD_DIR}" --output-on-failure
fi

echo ""
echo "Build complete!"
echo "  Viewer binary : ${BUILD_DIR}/m10_lidar_viewer"
echo "  Test binary   : ${BUILD_DIR}/test_m10_protocol"
echo ""
echo "Run with hardware (ensure user is in 'dialout' group):"
echo "  ${BUILD_DIR}/m10_lidar_viewer --port /dev/ttyUSB0"
echo "Or preview with simulated M10 LiDAR stream:"
echo "  ${BUILD_DIR}/m10_lidar_viewer --simulate"
