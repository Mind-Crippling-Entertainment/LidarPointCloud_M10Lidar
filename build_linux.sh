#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="${SCRIPT_DIR}/build-linux"
BUILD_TYPE="Release"
INSTALL_DEPS=0
CLEAN_BUILD=0
REBUILD_PCL=0
RUN_TESTS=1
PCL_DIR_OVERRIDE=""
PCL_WORK_DIR="${SCRIPT_DIR}/.pcl"
JOBS="$(nproc 2>/dev/null || echo 4)"

usage() {
    cat <<EOF
Usage: ./build_linux.sh [options]

Builds PCL from latest upstream source (into ./.pcl/install) if not already
built, then configures, compiles, and tests M10LidarPointCloud.

Options:
  --install-deps       Install required Ubuntu/Debian build prerequisites via apt-get
  --build-dir <DIR>    Build directory (default: ./build-linux)
  --build-type <TYPE>  CMake build type: Release or Debug (default: Release)
  --pcl-dir <DIR>      Use an existing PCL CMake config directory instead of building PCL
  --rebuild-pcl        Pull latest PCL source and rebuild PCL from scratch
  --clean              Remove the app build directory before configuring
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
        --pcl-dir)
            PCL_DIR_OVERRIDE="$2"
            shift 2
            ;;
        --rebuild-pcl)
            REBUILD_PCL=1
            shift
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
        echo "Install git, CMake, a C++17 compiler, Eigen3, FLANN, Boost, Qhull, LZ4, VTK (with Qt support), and Qt5/Qt6 manually." >&2
        exit 1
    fi

    echo "==> Installing Linux build prerequisites (for PCL from source + viewer) via apt-get..."
    QT_PKG="qt6-base-dev"
    if ! apt-cache show qt6-base-dev >/dev/null 2>&1; then
        QT_PKG="qtbase5-dev"
    fi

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
        "${QT_PKG}"
fi

GENERATOR_ARGS=()
if command -v ninja >/dev/null 2>&1; then
    GENERATOR_ARGS=(-G Ninja)
fi

PCL_SRC_DIR="${PCL_WORK_DIR}/src"
PCL_BUILD_DIR="${PCL_WORK_DIR}/build"
PCL_INSTALL_DIR="${PCL_WORK_DIR}/install"
PCL_CMAKE_ARGS=()

find_pcl_config_dir() {
    local prefix="$1"
    local found
    found="$(find "${prefix}" -maxdepth 4 -name "PCLConfig.cmake" 2>/dev/null | head -n 1 || true)"
    if [[ -n "${found}" ]]; then
        dirname "${found}"
    fi
}

if [[ -n "${PCL_DIR_OVERRIDE}" ]]; then
    echo "==> Using custom PCL_DIR: ${PCL_DIR_OVERRIDE}"
    PCL_CMAKE_ARGS=(-DPCL_DIR="${PCL_DIR_OVERRIDE}")
else
    PCL_CONFIG_DIR="$(find_pcl_config_dir "${PCL_INSTALL_DIR}")"

    if [[ -z "${PCL_CONFIG_DIR}" || "${REBUILD_PCL}" -eq 1 ]]; then
        if ! command -v git >/dev/null 2>&1; then
            echo "Error: git is required to fetch PCL source." >&2
            exit 1
        fi

        mkdir -p "${PCL_WORK_DIR}"
        if [[ ! -d "${PCL_SRC_DIR}/.git" ]]; then
            echo "==> Cloning latest PCL source into ${PCL_SRC_DIR}..."
            git clone --depth 1 https://github.com/PointCloudLibrary/pcl.git "${PCL_SRC_DIR}"
        else
            echo "==> Updating PCL source in ${PCL_SRC_DIR}..."
            git -C "${PCL_SRC_DIR}" pull --ff-only || echo "Warning: git pull failed; using existing PCL checkout."
        fi

        if [[ "${REBUILD_PCL}" -eq 1 ]]; then
            rm -rf "${PCL_BUILD_DIR}" "${PCL_INSTALL_DIR}"
        fi

        echo "==> Configuring PCL from source (${BUILD_TYPE})..."
        cmake -S "${PCL_SRC_DIR}" -B "${PCL_BUILD_DIR}" \
            "${GENERATOR_ARGS[@]}" \
            -DCMAKE_BUILD_TYPE="${BUILD_TYPE}" \
            -DCMAKE_INSTALL_PREFIX="${PCL_INSTALL_DIR}" \
            -DCMAKE_INSTALL_LIBDIR=lib \
            -DBUILD_visualization=ON \
            -DBUILD_apps=OFF \
            -DBUILD_examples=OFF \
            -DBUILD_tools=OFF \
            -DBUILD_global_tests=OFF

        echo "==> Building & installing PCL with ${JOBS} job(s)..."
        cmake --build "${PCL_BUILD_DIR}" --parallel "${JOBS}"
        cmake --install "${PCL_BUILD_DIR}"

        PCL_CONFIG_DIR="$(find_pcl_config_dir "${PCL_INSTALL_DIR}")"
        if [[ -z "${PCL_CONFIG_DIR}" ]]; then
            echo "Error: PCL build finished, but PCLConfig.cmake was not found in ${PCL_INSTALL_DIR}." >&2
            exit 1
        fi
    else
        echo "==> Using locally built PCL from ${PCL_INSTALL_DIR}"
    fi

    PCL_CMAKE_ARGS=(
        -DPCL_DIR="${PCL_CONFIG_DIR}"
        -DCMAKE_PREFIX_PATH="${PCL_INSTALL_DIR}"
        -DCMAKE_BUILD_RPATH="${PCL_INSTALL_DIR}/lib"
    )
fi

if [[ "${CLEAN_BUILD}" -eq 1 ]]; then
    echo "==> Cleaning ${BUILD_DIR}..."
    rm -rf "${BUILD_DIR}"
fi

echo "==> Configuring CMake (${BUILD_TYPE}) in ${BUILD_DIR}..."
cmake -S "${SCRIPT_DIR}" -B "${BUILD_DIR}" \
    "${GENERATOR_ARGS[@]}" \
    -DCMAKE_BUILD_TYPE="${BUILD_TYPE}" \
    "${PCL_CMAKE_ARGS[@]}"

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
