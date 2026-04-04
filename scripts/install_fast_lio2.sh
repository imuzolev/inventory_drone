#!/usr/bin/env bash
# Copyright 2024 Drone New Method Project
# SPDX-License-Identifier: Apache-2.0
#
# install_fast_lio2.sh — Clone and build FAST-LIO2 (ROS 2 Humble) in WSL.
#
# Usage:
#   bash scripts/install_fast_lio2.sh
#
# Notes:
#   - Upstream ROS 2 port is branch **ROS2** (ament_cmake), not `main` (ROS1/catkin).
#   - FAST_LIO depends on **livox_ros_driver2** at build time; that driver needs
#     **Livox-SDK2** installed under /usr/local.
#   - Git clone on drvfs (/mnt/c/...) is unreliable; sources are stored under
#     ~/fast_lio_build/ (ext4) and symlinked into src/.

set -euo pipefail

WORKSPACE_ROOT="/mnt/c/CORTEXIS/Drone_new_method"
SRC_DIR="${WORKSPACE_ROOT}/src"
NATIVE_ROOT="${HOME}/fast_lio_build"
FAST_LIO_REPO="https://github.com/hku-mars/FAST_LIO.git"
FAST_LIO_BRANCH="ROS2"
FAST_LIO_NATIVE="${NATIVE_ROOT}/FAST_LIO"
LIVOX_DRIVER_REPO="https://github.com/Livox-SDK/livox_ros_driver2.git"
LIVOX_DRIVER_NATIVE="${NATIVE_ROOT}/livox_ros_driver2"
LIVOX_SDK_REPO="https://github.com/Livox-SDK/Livox-SDK2.git"
LIVOX_SDK_NATIVE="${NATIVE_ROOT}/Livox-SDK2"

FAST_LIO_LINK="${SRC_DIR}/FAST_LIO"
LIVOX_LINK="${SRC_DIR}/livox_ros_driver2"

echo "================================================================"
echo " FAST-LIO2 installation for Drone New Method project"
echo " Workspace: ${WORKSPACE_ROOT}"
echo " Native sources: ${NATIVE_ROOT}"
echo "================================================================"

mkdir -p "${NATIVE_ROOT}"

# ── Step 1: System dependencies ──────────────────────────────────────────
echo ""
echo "[1/6] Installing system dependencies..."
sudo apt-get update -qq
sudo apt-get install -y \
    git \
    build-essential \
    cmake \
    libeigen3-dev \
    libpcl-dev \
    ros-humble-pcl-ros \
    ros-humble-pcl-conversions

# ── Step 2: Livox SDK (system library for livox_ros_driver2) ─────────────
echo ""
echo "[2/6] Livox-SDK2 (install to /usr/local)..."
if [ ! -f /usr/local/lib/liblivox_lidar_sdk_shared.so ]; then
    if [ ! -d "${LIVOX_SDK_NATIVE}/.git" ]; then
        rm -rf "${LIVOX_SDK_NATIVE}"
        git clone --depth 1 "${LIVOX_SDK_REPO}" "${LIVOX_SDK_NATIVE}"
    fi
    cmake -S "${LIVOX_SDK_NATIVE}" -B "${LIVOX_SDK_NATIVE}/build" -DCMAKE_BUILD_TYPE=Release
    cmake --build "${LIVOX_SDK_NATIVE}/build" -j"$(nproc)"
    sudo cmake --install "${LIVOX_SDK_NATIVE}/build"
else
    echo "  liblivox_lidar_sdk_shared.so already present — skipping SDK build."
fi

# ── Step 3: Clone FAST_LIO (ROS2 branch) on ext4 ───────────────────────────
echo ""
echo "[3/6] Cloning FAST_LIO branch ${FAST_LIO_BRANCH}..."
if [ -d "${FAST_LIO_NATIVE}/.git" ]; then
    git -C "${FAST_LIO_NATIVE}" fetch origin "${FAST_LIO_BRANCH}"
    git -C "${FAST_LIO_NATIVE}" checkout "${FAST_LIO_BRANCH}"
    git -C "${FAST_LIO_NATIVE}" pull --ff-only origin "${FAST_LIO_BRANCH}"
    git -C "${FAST_LIO_NATIVE}" submodule update --init --recursive
else
    rm -rf "${FAST_LIO_NATIVE}"
    git clone -b "${FAST_LIO_BRANCH}" --recurse-submodules \
        "${FAST_LIO_REPO}" "${FAST_LIO_NATIVE}"
fi

# ── Step 4: Clone livox_ros_driver2 on ext4 ────────────────────────────────
echo ""
echo "[4/6] Cloning livox_ros_driver2..."
if [ -d "${LIVOX_DRIVER_NATIVE}/.git" ]; then
    git -C "${LIVOX_DRIVER_NATIVE}" pull --ff-only
else
    rm -rf "${LIVOX_DRIVER_NATIVE}"
    git clone --depth 1 "${LIVOX_DRIVER_REPO}" "${LIVOX_DRIVER_NATIVE}"
fi
cp -f "${LIVOX_DRIVER_NATIVE}/package_ROS2.xml" "${LIVOX_DRIVER_NATIVE}/package.xml"

# ── Step 5: Symlink into workspace src/ ───────────────────────────────────
echo ""
echo "[5/6] Symlinking into ${SRC_DIR}..."
mkdir -p "${SRC_DIR}"
ln -sfn "${FAST_LIO_NATIVE}" "${FAST_LIO_LINK}"
ln -sfn "${LIVOX_DRIVER_NATIVE}" "${LIVOX_LINK}"

# ── Step 6: Build ─────────────────────────────────────────────────────────
echo ""
echo "[6/6] Building livox_ros_driver2, fast_lio, fast_lio2_wrapper..."
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
if [ -f "${WORKSPACE_ROOT}/install/setup.bash" ]; then
    # shellcheck disable=SC1091
    source "${WORKSPACE_ROOT}/install/setup.bash"
fi

cd "${WORKSPACE_ROOT}"

colcon build \
    --symlink-install \
    --packages-select livox_ros_driver2 \
    --cmake-args \
        -DROS_EDITION=ROS2 \
        -DHUMBLE_ROS=humble \
        -DCMAKE_BUILD_TYPE=Release

# shellcheck disable=SC1091
source "${WORKSPACE_ROOT}/install/setup.bash"

colcon build \
    --symlink-install \
    --packages-select fast_lio fast_lio2_wrapper \
    --cmake-args -DCMAKE_BUILD_TYPE=Release

echo ""
echo "================================================================"
echo " Build complete!"
echo ""
echo " To verify installation:"
echo "   source ${WORKSPACE_ROOT}/install/setup.bash"
echo "   ros2 pkg list | grep fast_lio"
echo "   ros2 run fast_lio fastlio_mapping --help"
echo ""
echo " To launch SLAM pipeline:"
echo "   ros2 launch fast_lio2_wrapper fast_lio2.launch.py launch_fast_lio:=true"
echo ""
echo " Verification topics:"
echo "   ros2 topic echo /drone/slam/pose"
echo "   ros2 topic echo /drone/slam/health"
echo "================================================================"
