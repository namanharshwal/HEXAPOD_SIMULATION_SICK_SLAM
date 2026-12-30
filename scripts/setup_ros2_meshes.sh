#!/usr/bin/env bash
# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
# Shares the single source-of-truth URDF & 69 STL meshes from ros1_ws into ros2_ws
# (rewrites package://hexapod_spider_description -> package://hexapod_ros2_description).
set -e
REPO_ROOT="$(cd "$(dirname "$0")/.." && pwd)"
SRC="$REPO_ROOT/ros1_ws/src/hexapod_spider_description"
DST="$REPO_ROOT/ros2_ws/src/hexapod_ros2_description"

mkdir -p "$DST/urdf"
rm -rf "$DST/meshes"
ln -s "$SRC/meshes" "$DST/meshes"
sed 's|package://hexapod_spider_description|package://hexapod_ros2_description|g' \
  "$SRC/urdf/hexapod_spider_description.urdf" > "$DST/urdf/hexapod_spider_description.urdf"
echo "[setup_ros2_meshes] Linked meshes/ and generated ROS 2 URDF in $DST"
