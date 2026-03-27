#!/usr/bin/env bash
# Copyright 2024 Drone New Method Project
# SPDX-License-Identifier: Apache-2.0
#
# install_fast_lio2.sh — Clone and build FAST-LIO2 in the WSL workspace.
#
# Usage:
#   bash scripts/install_fast_lio2.sh
#
# Prerequisites (WSL Ubuntu 22.04 + ROS 2 Humble):
#   sudo apt update
#   sudo apt install -y git build-essential cmake \
#       ros-humble-pcl-ros ros-humble-pcl-conversions
#
# FAST-LIO2 depends on:
#   - Eigen3  (apt: libeigen3-dev)
#   - PCL     (apt: libpcl-dev)
#   - ikd-Tree (submodule inside FAST_LIO repo)

set -euo pipefail

WORKSPACE_ROOT="/mnt/c/CORTEXIS/Drone_new_method"
SRC_DIR="${WORKSPACE_ROOT}/src"
FAST_LIO_REPO="https://github.com/hku-mars/FAST_LIO.git"
FAST_LIO_DIR="${SRC_DIR}/FAST_LIO"

echo "================================================================"
echo " FAST-LIO2 installation for Drone New Method project"
echo " Workspace: ${WORKSPACE_ROOT}"
echo "================================================================"

# ── Step 1: System dependencies ──────────────────────────────────────────
echo ""
echo "[1/4] Installing system dependencies..."
sudo apt-get update -qq
sudo apt-get install -y \
    git \
    build-essential \
    cmake \
    libeigen3-dev \
    libpcl-dev \
    ros-humble-pcl-ros \
    ros-humble-pcl-conversions

# ── Step 2: Clone FAST_LIO with submodules ────────────────────────────────
echo ""
echo "[2/4] Cloning FAST-LIO2 repository..."
if [ -d "${FAST_LIO_DIR}" ]; then
    echo "  FAST_LIO directory already exists — pulling latest changes"
    git -C "${FAST_LIO_DIR}" pull --ff-only
    git -C "${FAST_LIO_DIR}" submodule update --init --recursive
else
    git clone \
        --recurse-submodules \
        "${FAST_LIO_REPO}" \
        "${FAST_LIO_DIR}"
fi

# ── Step 3: Source ROS 2 environment ─────────────────────────────────────
echo ""
echo "[3/4] Sourcing ROS 2 Humble environment..."
# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash

# ── Step 4: Build ─────────────────────────────────────────────────────────
echo ""
echo "[4/4] Building fast_lio and fast_lio2_wrapper with colcon..."
cd "${WORKSPACE_ROOT}"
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
echo ""
echo " To launch SLAM pipeline:"
echo "   ros2 launch fast_lio2_wrapper fast_lio2.launch.py launch_fast_lio:=true"
echo ""
echo " Verification topics:"
echo "   ros2 topic echo /drone/slam/pose"
echo "   ros2 topic echo /drone/slam/health"
echo "================================================================"
