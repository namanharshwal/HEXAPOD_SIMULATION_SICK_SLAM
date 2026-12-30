#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
Zero-Dependency Real Map & 3D OctoMap PointCloud2 Publisher (ROS 1).
Loads saved real-world .pgm/.yaml maps and .bt OctoMap binary trees directly!
Publishes:
  - /map                          (nav_msgs/OccupancyGrid, latched)
  - /octomap_point_cloud_centers  (sensor_msgs/PointCloud2, RGB height-colored, latched)
  - TF: map -> odom               (identity static transform)
"""

import os
import struct
import sys
import numpy as np
import rospy
import tf2_ros
import yaml
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import PointCloud2, PointField

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
from octomap_bt_decoder import decode_octomap_bt, load_pgm


def height_to_rgb_packed(z_arr: np.ndarray) -> np.ndarray:
    """Map height Z (0.2..2.0 m) -> vibrant cyan/emerald/amber/magenta packed float RGB."""
    zmin = float(np.percentile(z_arr, 2))
    zmax = float(np.percentile(z_arr, 98))
    t = np.clip((z_arr - zmin) / max(1e-4, zmax - zmin), 0.0, 1.0)
    r = np.clip(1.8 * t - 0.3, 0.0, 1.0)
    g = np.clip(1.0 - np.abs(2.0 * t - 1.0) * 0.85, 0.0, 1.0)
    b = np.clip(1.0 - 1.6 * t, 0.0, 1.0)
    ri = (r * 255.0).astype(np.uint32)
    gi = (g * 255.0).astype(np.uint32)
    bi = (b * 255.0).astype(np.uint32)
    rgb_u32 = (ri << 16) | (gi << 8) | bi
    return rgb_u32.view(np.float32)


def load_occupancy_grid(yaml_path: str) -> OccupancyGrid:
    meta = yaml.safe_load(open(yaml_path, "r"))
    pgm_path = os.path.join(os.path.dirname(yaml_path), meta["image"])
    res = float(meta["resolution"])
    ox, oy = float(meta["origin"][0]), float(meta["origin"][1])
    img = load_pgm(pgm_path)
    # ROS OccupancyGrid row 0 = bottom (y_min), so flip vertically!
    img_flip = np.flipud(img)
    H, W = img_flip.shape
    occ_th = float(meta.get("occupied_thresh", 0.65)) * 255.0
    free_th = float(meta.get("free_thresh", 0.196)) * 255.0
    grid = np.full((H, W), -1, dtype=np.int8)
    prob = (255.0 - img_flip.astype(np.float32))
    grid[prob >= occ_th] = 100
    grid[prob <= free_th] = 0

    msg = OccupancyGrid()
    msg.header.frame_id = "map"
    msg.info.resolution = res
    msg.info.width = W
    msg.info.height = H
    msg.info.origin.position.x = ox
    msg.info.origin.position.y = oy
    msg.info.origin.orientation.w = 1.0
    msg.data = grid.flatten().tolist()
    return msg


def build_pointcloud2(pts: np.ndarray, frame_id: str = "map") -> PointCloud2:
    rgb = height_to_rgb_packed(pts[:, 2])
    packed = np.empty(len(pts), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<f4")])
    packed["x"] = pts[:, 0]
    packed["y"] = pts[:, 1]
    packed["z"] = pts[:, 2]
    packed["rgb"] = rgb

    msg = PointCloud2()
    msg.header.frame_id = frame_id
    msg.height = 1
    msg.width = len(pts)
    msg.fields = [
        PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
        PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
        PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        PointField(name="rgb", offset=12, datatype=PointField.FLOAT32, count=1),
    ]
    msg.is_bigendian = False
    msg.point_step = 16
    msg.row_step = 16 * len(pts)
    msg.is_dense = True
    msg.data = packed.tobytes()
    return msg


def main():
    rospy.init_node("map_and_pointcloud_publisher", anonymous=False)
    default_base = os.path.abspath(os.path.join(HERE, ".."))
    map_yaml = rospy.get_param("~map_yaml", os.path.join(default_base, "maps", "lab_505_marik_center.yaml"))
    bt_path = rospy.get_param("~octomap_bt", os.path.join(default_base, "pointcloud", "lab_505_marik_center.bt"))
    max_pts = int(rospy.get_param("~max_points", 45000))

    grid_msg = load_occupancy_grid(map_yaml)
    pts, res = decode_octomap_bt(bt_path, max_points=max_pts)
    # Keep indoor floor-to-ceiling slice clean for viewing (filter rare stray noise)
    pc_msg = build_pointcloud2(pts, frame_id="map")

    pub_map = rospy.Publisher("/map", OccupancyGrid, queue_size=1, latch=True)
    pub_pc = rospy.Publisher("/octomap_point_cloud_centers", PointCloud2, queue_size=1, latch=True)
    static_br = tf2_ros.StaticTransformBroadcaster()

    tf_msg = TransformStamped()
    tf_msg.header.stamp = rospy.Time.now()
    tf_msg.header.frame_id = "map"
    tf_msg.child_frame_id = "odom"
    tf_msg.transform.rotation.w = 1.0
    static_br.sendTransform(tf_msg)

    grid_msg.header.stamp = rospy.Time.now()
    pc_msg.header.stamp = rospy.Time.now()
    pub_map.publish(grid_msg)
    pub_pc.publish(pc_msg)

    rospy.loginfo(
        "PUBLISHED real map (%dx%d @ %.2fm) + OctoMap 3D cloud (%d pts from %s)!",
        grid_msg.info.width, grid_msg.info.height, grid_msg.info.resolution,
        len(pts), os.path.basename(bt_path),
    )

    # Republish gently every 2.0 s so late-joining RViz always catches it cleanly
    rate = rospy.Rate(0.5)
    while not rospy.is_shutdown():
        now = rospy.Time.now()
        grid_msg.header.stamp = now
        pc_msg.header.stamp = now
        pub_map.publish(grid_msg)
        pub_pc.publish(pc_msg)
        rate.sleep()


if __name__ == "__main__":
    main()
