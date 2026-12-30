#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
Autonomous A* Waypoint Navigation + Real-Robot-Data Gesture Mission Node (ROS 1).

Plans collision-free A* paths across the real saved occupancy map (lab_505_marik_center.pgm),
drives the 18-DOF REV 3.0 hexapod smoothly along the path using bob-free Pentapod Wave IK,
performs safe real-robot gestures & flush 11-spike sitting/standing at each waypoint,
and syncs pose + joints live inside BOTH Gazebo (with live SICK /scan!) and RViz!
"""

import heapq
import math
import os
import sys
import numpy as np
import rospy
import tf2_ros
import yaml
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Path
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)
from octomap_bt_decoder import load_pgm

REPO_ROOT = os.path.abspath(os.path.join(HERE, "..", "..", "..", ".."))
MJ_DIR = os.path.join(REPO_ROOT, "mujoco_rl")
if MJ_DIR not in sys.path:
    sys.path.insert(0, MJ_DIR)

from hardware_params import (
    DEFAULT_STAND_Y_M, DEFAULT_STAND_Z_M, DEFAULT_STRIDE_T_M, DEFAULT_STRIDE_X_M,
    DEFAULT_STRIDE_Y_M, L_COXA_LEGACY, L_THIGH_LEGACY, L_TIBIA_LEGACY,
    LEGACY_LEG_THETA, LEGS, REV3_JOINTS, STAND_POSE_REV3,
    SWING_DUTY_CYCLE, WAVE_OFFSETS_REV3,
)
from sit_stand_controller import BASE_SPIKE_HEIGHT_M, SIT_POSE_REV3, STAND_HEIGHT_M, quintic_scurve, z_to_vertical_tibia_joints
from gestures_library import GESTURES
from seated_gestures_library import SEATED_GESTURES


def _solve_legacy_ik(x_in: float, y_in: float, z_in: float):
    """Exact Law-of-Cosines IK (self-contained so ROS 1 needs no gymnasium/mujoco)."""
    d_in = math.sqrt(x_in * x_in + y_in * y_in) - L_COXA_LEGACY
    l_in = min(math.sqrt(d_in * d_in + z_in * z_in), L_THIGH_LEGACY + L_TIBIA_LEGACY - 0.001)
    alpha_in = math.atan2(z_in, d_in)
    val2 = (L_THIGH_LEGACY**2 + l_in**2 - L_TIBIA_LEGACY**2) / (2.0 * L_THIGH_LEGACY * l_in)
    thigh_in = alpha_in - math.acos(max(-1.0, min(1.0, val2)))
    val = (L_THIGH_LEGACY**2 + L_TIBIA_LEGACY**2 - l_in**2) / (2.0 * L_THIGH_LEGACY * L_TIBIA_LEGACY)
    tibia_in = -(math.pi - math.acos(max(-1.0, min(1.0, val))))
    return math.atan2(x_in, y_in), thigh_in, tibia_in


_BASE_C1, _BASE_THIGH, _BASE_TIBIA = _solve_legacy_ik(0.0, DEFAULT_STAND_Y_M, DEFAULT_STAND_Z_M)
REV3_TO_LEGACY_LEG = {"fl": "lf", "ml": "lm", "rl": "lr", "fr": "rf", "mr": "rm", "rr": "rr"}

try:
    from gazebo_msgs.msg import ModelState
    from gazebo_msgs.srv import (
        GetLinkProperties, GetModelProperties, SetLinkProperties,
        SetModelConfiguration, SetModelState,
    )
    HAS_GZ_MSGS = True
except ImportError:
    HAS_GZ_MSGS = False


# Exact fixed-joint offset from hexapod_spider_description.urdf (base_footprint -> base_link)
BASE_FOOTPRINT_TO_BASE_LINK_Z = 0.188862


def _binary_dilate_numpy(mask: np.ndarray, iterations: int) -> np.ndarray:
    """Zero-dependency 8-connected binary dilation using pure NumPy."""
    out = mask.astype(bool).copy()
    for _ in range(iterations):
        p = np.pad(out, 1, mode="constant", constant_values=False)
        out = (
            p[:-2, :-2] | p[:-2, 1:-1] | p[:-2, 2:]
            | p[1:-1, :-2] | p[1:-1, 1:-1] | p[1:-1, 2:]
            | p[2:, :-2] | p[2:, 1:-1] | p[2:, 2:]
        )
    return out


# Real-world Lab 505 Marik Center verified collision-free waypoints (clearance >= 1.18 m!)
MISSION_WAYPOINTS = [
    ("WP0_HOME",  3.0, -1.5, "start_sit_stand", "HOME: Sit flush (11 spikes) -> Stand (0° tibia)"),
    ("WP1_EAST",  6.2,  3.5, "wave_right",      "WP1: Reception Greeting — Right Paw Wave"),
    ("WP2_NORTH", 4.5, 10.5, "sit_double_wave", "WP2: Demo Zone — Sit + Double Wave + Clap"),
    ("WP3_WEST",  1.6,  3.5, "salute_scan",     "WP3: Pillar Patrol — Salute + 360° LiDAR Scan"),
    ("WP0_HOME",  3.0, -1.5, "return_sit",      "HOME: Autonomous Return -> Sit Flush (Done!)"),
]


def bob_free_wave(vx, vy, vt, cycle, swing_h=0.048):
    out = np.empty(18, dtype=np.float64)
    active = abs(vx) > 0.01 or abs(vy) > 0.01 or abs(vt) > 0.01
    for li, leg in enumerate(LEGS):
        ll = REV3_TO_LEGACY_LEG[leg]
        lc = (cycle - WAVE_OFFSETS_REV3[leg]) % 1.0
        is_sw = lc < SWING_DUTY_CYCLE
        ph = (lc / SWING_DUTY_CYCLE) if is_sw else ((lc - SWING_DUTY_CYCLE) / (1.0 - SWING_DUTY_CYCLE))
        sw = (-math.cos(ph * math.pi) if is_sw else math.cos(ph * math.pi)) if active else 0.0
        lf = (0.5 * (1.0 - math.cos(2.0 * math.pi * ph)) * swing_h) if (is_sw and active) else 0.0
        dx = sw * (-vy) * DEFAULT_STRIDE_Y_M
        dy = sw * vx * DEFAULT_STRIDE_X_M
        th = LEGACY_LEG_THETA[ll]
        ly = dx * math.cos(th) + dy * math.sin(th)
        lx = dx * (-math.sin(th)) + dy * math.cos(th) + sw * vt * DEFAULT_STRIDE_T_M
        c1, thk, tik = _solve_legacy_ik(lx, DEFAULT_STAND_Y_M + ly, DEFAULT_STAND_Z_M - lf)
        i = li * 3
        out[i + 0] = STAND_POSE_REV3[i + 0] + (c1 - _BASE_C1)
        out[i + 1] = STAND_POSE_REV3[i + 1] + (thk - _BASE_THIGH)
        out[i + 2] = STAND_POSE_REV3[i + 2] - (tik - _BASE_TIBIA)
    return out


class AStarPlanner:
    def __init__(self, yaml_path: str, inflate_m: float = 0.40):
        meta = yaml.safe_load(open(yaml_path, "r"))
        pgm = os.path.join(os.path.dirname(yaml_path), meta["image"])
        self.res = float(meta["resolution"])
        self.ox, self.oy = float(meta["origin"][0]), float(meta["origin"][1])
        img = load_pgm(pgm)
        self.H, self.W = img.shape
        self.occ = img < 120
        rad_px = max(1, int(round(inflate_m / self.res)))
        self.blocked = _binary_dilate_numpy(self.occ, iterations=rad_px)

    def w2rc(self, x, y):
        c = int(round((x - self.ox) / self.res - 0.5))
        r = int(round(self.H - 1 - ((y - self.oy) / self.res - 0.5)))
        return max(0, min(self.H - 1, r)), max(0, min(self.W - 1, c))

    def rc2w(self, r, c):
        x = self.ox + (c + 0.5) * self.res
        y = self.oy + (self.H - 1 - r + 0.5) * self.res
        return x, y

    def plan(self, start_xy, goal_xy, step_stride=3):
        sr, sc = self.w2rc(*start_xy)
        gr, gc = self.w2rc(*goal_xy)
        # 8-connected A*
        pq = [(0.0, 0.0, (sr, sc))]
        came = {}
        gscore = {(sr, sc): 0.0}
        nbrs = [(-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
                (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414)]
        found = None
        while pq:
            _, g, cur = heapq.heappop(pq)
            if cur == (gr, gc):
                found = cur
                break
            if g > gscore.get(cur, 1e18):
                continue
            for dr, dc, cost in nbrs:
                nr, nc = cur[0] + dr, cur[1] + dc
                if 0 <= nr < self.H and 0 <= nc < self.W:
                    if self.blocked[nr, nc] and (nr, nc) != (gr, gc) and (nr, nc) != (sr, sc):
                        continue
                    ng = g + cost
                    if ng < gscore.get((nr, nc), 1e18):
                        gscore[(nr, nc)] = ng
                        came[(nr, nc)] = cur
                        h = math.hypot(nr - gr, nc - gc)
                        heapq.heappush(pq, (ng + h, ng, (nr, nc)))
        if found is None:
            return [start_xy, goal_xy]
        path = []
        node = found
        while node is not None:
            path.append(self.rc2w(*node))
            node = came.get(node)
        path.reverse()
        # Smooth & subsample nicely
        smoothed = path[::step_stride]
        if smoothed[-1] != path[-1]:
            smoothed.append(path[-1])
        return smoothed


class AutonomousHexapodMission:
    def __init__(self):
        rospy.init_node("autonomous_waypoint_mission", anonymous=False)
        default_yaml = os.path.abspath(os.path.join(HERE, "..", "maps", "lab_505_marik_center.yaml"))
        map_yaml = rospy.get_param("~map_yaml", default_yaml)
        self.use_gazebo = bool(rospy.get_param("~use_gazebo", True))
        self.sim_speed = float(rospy.get_param("~nav_speed_m_s", 0.55))  # crisp demo pace
        self.loop_mission = bool(rospy.get_param("~loop", False))

        self.planner = AStarPlanner(map_yaml, inflate_m=0.42)
        self.tf_br = tf2_ros.TransformBroadcaster()
        self.pub_js = rospy.Publisher("/hexapod/joint_states", JointState, queue_size=5)
        self.pub_path = rospy.Publisher("/planned_path", Path, queue_size=1, latch=True)
        self.pub_trail = rospy.Publisher("/robot_trail", Path, queue_size=1)
        self.pub_markers = rospy.Publisher("/mission_markers", MarkerArray, queue_size=1, latch=True)
        self.pub_status = rospy.Publisher("/mission_status", String, queue_size=1, latch=True)
        self.pub_status_marker = rospy.Publisher("/robot_status_marker", Marker, queue_size=1)
        self.simulate_scan = bool(rospy.get_param("~simulate_scan", False))
        self.pub_scan = rospy.Publisher("/scan", LaserScan, queue_size=2) if self.simulate_scan else None
        self._scan_angles = np.linspace(-math.pi, math.pi, 360, endpoint=False, dtype=np.float32)
        self._scan_ranges_grid = np.arange(0.15, 16.0, self.planner.res, dtype=np.float32)
        self._scan_cos = np.cos(self._scan_angles)
        self._scan_sin = np.sin(self._scan_angles)
        self._scan_rng = np.random.default_rng(7)
        self._emit_count = 0
        self.status_text = "Initializing Lab 505 Autonomous Mission..."

        # Optional Gazebo live pose & joint sync
        self.gz_set_state = None
        self.gz_set_cfg = None
        if self.use_gazebo and HAS_GZ_MSGS:
            try:
                rospy.loginfo("Waiting for Gazebo /gazebo/set_model_state (up to 25 s)...")
                rospy.wait_for_service("/gazebo/set_model_state", timeout=25.0)
                self.gz_set_state = rospy.ServiceProxy("/gazebo/set_model_state", SetModelState)
                try:
                    rospy.wait_for_service("/gazebo/set_model_configuration", timeout=5.0)
                    self.gz_set_cfg = rospy.ServiceProxy("/gazebo/set_model_configuration", SetModelConfiguration)
                except Exception:
                    pass
                # Disable gravity on hexapod links only so kinematic replay stays crisp with zero slump
                # while keeping world gravity (-9.81) intact and live Gazebo SICK /scan ticking at full rate!
                try:
                    rospy.wait_for_service("/gazebo/get_model_properties", timeout=5.0)
                    rospy.wait_for_service("/gazebo/get_link_properties", timeout=5.0)
                    rospy.wait_for_service("/gazebo/set_link_properties", timeout=5.0)
                    get_mp = rospy.ServiceProxy("/gazebo/get_model_properties", GetModelProperties)
                    get_lp = rospy.ServiceProxy("/gazebo/get_link_properties", GetLinkProperties)
                    set_lp = rospy.ServiceProxy("/gazebo/set_link_properties", SetLinkProperties)
                    # Wait briefly until spawn_hexapod registers the model
                    for _ in range(30):
                        mp = get_mp("hexapod_spider")
                        if mp.success and mp.body_names:
                            for bn in mp.body_names:
                                full_name = f"hexapod_spider::{bn}"
                                lp = get_lp(full_name)
                                if lp.success:
                                    set_lp(
                                        full_name, lp.com, False,
                                        lp.mass, lp.ixx, lp.ixy, lp.ixz,
                                        lp.iyy, lp.iyz, lp.izz,
                                    )
                            rospy.loginfo("Disabled link gravity on %d hexapod links for crisp kinematic sync.", len(mp.body_names))
                            break
                        rospy.sleep(0.5)
                except Exception as e:
                    rospy.logwarn("Could not disable hexapod link gravity (%s); continuing.", str(e))
                rospy.loginfo("Connected to Gazebo model sync services!")
            except Exception as e:
                rospy.logwarn("Gazebo services not found (%s) — running RViz-only visualization.", str(e))

        # Precompute complete multi-waypoint A* route
        self.legs_paths = []
        full_pts = []
        for i in range(len(MISSION_WAYPOINTS) - 1):
            p0 = (MISSION_WAYPOINTS[i][1], MISSION_WAYPOINTS[i][2])
            p1 = (MISSION_WAYPOINTS[i + 1][1], MISSION_WAYPOINTS[i + 1][2])
            seg = self.planner.plan(p0, p1, step_stride=3)
            self.legs_paths.append(seg)
            full_pts.extend(seg)
        self.full_path_msg = self._make_path(full_pts)
        self.trail_msg = Path()
        self.trail_msg.header.frame_id = "map"
        self.markers_msg = self._build_markers()

        # State
        self.x, self.y, self.z = MISSION_WAYPOINTS[0][1], MISSION_WAYPOINTS[0][2], BASE_SPIKE_HEIGHT_M
        self.yaw = math.atan2(MISSION_WAYPOINTS[1][2] - self.y, MISSION_WAYPOINTS[1][1] - self.x)
        self.q = SIT_POSE_REV3.copy()
        self.cycle = 0.0
        self.dt = 0.04  # 25 Hz ultra-smooth update
        self.pub_path.publish(self.full_path_msg)
        self.pub_markers.publish(self.markers_msg)

    def _make_path(self, pts_xy):
        msg = Path()
        msg.header.frame_id = "map"
        msg.header.stamp = rospy.Time.now()
        for px, py in pts_xy:
            ps = PoseStamped()
            ps.header.frame_id = "map"
            ps.pose.position.x = px
            ps.pose.position.y = py
            ps.pose.position.z = 0.04
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        return msg

    def _build_markers(self):
        ma = MarkerArray()
        colors = [
            (0.0, 0.9, 0.65),
            (0.2, 0.75, 1.0),
            (1.0, 0.55, 0.15),
            (0.85, 0.35, 1.0),
        ]
        for idx, (name, wx, wy, task, desc) in enumerate(MISSION_WAYPOINTS[:-1]):
            col = colors[idx % len(colors)]
            m = Marker()
            m.header.frame_id = "map"
            m.ns = "waypoints"
            m.id = idx
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = wx
            m.pose.position.y = wy
            m.pose.position.z = 0.02
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = 0.70
            m.scale.z = 0.04
            m.color = ColorRGBA(col[0], col[1], col[2], 0.78)
            ma.markers.append(m)

            t = Marker()
            t.header.frame_id = "map"
            t.ns = "wp_labels"
            t.id = 100 + idx
            t.type = Marker.TEXT_VIEW_FACING
            t.action = Marker.ADD
            t.pose.position.x = wx
            t.pose.position.y = wy
            t.pose.position.z = 0.75
            t.pose.orientation.w = 1.0
            t.scale.z = 0.42
            t.color = ColorRGBA(0.06, 0.10, 0.22, 1.0)
            t.text = name.replace("_", " ")
            ma.markers.append(t)
        return ma

    def set_status(self, text: str):
        self.status_text = text
        rospy.loginfo("[MISSION] %s", text)
        self.pub_status.publish(String(data=text))

    def emit(self, record_trail=False):
        now = rospy.Time.now()
        qz, qw = math.sin(self.yaw * 0.5), math.cos(self.yaw * 0.5)
        z_fp = self.z - BASE_FOOTPRINT_TO_BASE_LINK_Z

        # 1. TF: odom -> base_footprint (exact offset so spikes & feet touch Z=0.000 m!)
        tf_msg = TransformStamped()
        tf_msg.header.stamp = now
        tf_msg.header.frame_id = "odom"
        tf_msg.child_frame_id = "base_footprint"
        tf_msg.transform.translation.x = self.x
        tf_msg.transform.translation.y = self.y
        tf_msg.transform.translation.z = z_fp
        tf_msg.transform.rotation.z = qz
        tf_msg.transform.rotation.w = qw
        self.tf_br.sendTransform(tf_msg)

        # 2. JointState for robot_state_publisher & RViz
        js = JointState()
        js.header.stamp = now
        js.name = list(REV3_JOINTS)
        js.position = [float(v) for v in self.q]
        self.pub_js.publish(js)

        # 2b. Floating live mission status label above robot in RViz
        sm = Marker()
        sm.header.frame_id = "map"
        sm.header.stamp = now
        sm.ns = "robot_status"
        sm.id = 999
        sm.type = Marker.TEXT_VIEW_FACING
        sm.action = Marker.ADD
        sm.pose.position.x = self.x
        sm.pose.position.y = self.y
        sm.pose.position.z = self.z + 1.50
        sm.pose.orientation.w = 1.0
        sm.scale.z = 0.44
        sm.color = ColorRGBA(0.88, 0.12, 0.22, 1.0)
        sm.text = self.status_text
        self.pub_status_marker.publish(sm)

        # 2c. Optional ray-cast SICK multiScan136 2D /scan against exact real Lab 505 map (10 Hz)
        self._emit_count += 1
        if self.pub_scan is not None and (self._emit_count % 2 == 0):
            self._publish_raycast_scan(now)

        # 3. Trail ribbon
        if record_trail:
            ps = PoseStamped()
            ps.header.frame_id = "map"
            ps.header.stamp = now
            ps.pose.position.x = self.x
            ps.pose.position.y = self.y
            ps.pose.position.z = 0.05
            ps.pose.orientation.w = 1.0
            self.trail_msg.poses.append(ps)
            if len(self.trail_msg.poses) > 1500:
                self.trail_msg.poses = self.trail_msg.poses[-1500:]
            self.trail_msg.header.stamp = now
            self.pub_trail.publish(self.trail_msg)

        # 4. Sync live Gazebo model pose + joint configuration (keeps live SICK /scan accurate!)
        if self.gz_set_state is not None:
            ms = ModelState()
            ms.model_name = "hexapod_spider"
            ms.reference_frame = "world"
            ms.pose.position.x = self.x
            ms.pose.position.y = self.y
            ms.pose.position.z = z_fp
            ms.pose.orientation.z = qz
            ms.pose.orientation.w = qw
            try:
                self.gz_set_state(ms)
            except Exception:
                pass
        if self.gz_set_cfg is not None:
            try:
                self.gz_set_cfg("hexapod_spider", "robot_description", list(REV3_JOINTS), [float(v) for v in self.q])
            except Exception:
                pass

    def _publish_raycast_scan(self, now):
        """Vectorized 360-beam 2D SICK multiScan136 LiDAR ray-cast on the real occupancy grid."""
        ang = self._scan_angles + float(self.yaw)
        ca = np.cos(ang)[:, None]
        sa = np.sin(ang)[:, None]
        d = self._scan_ranges_grid[None, :]
        wx = self.x + ca * d
        wy = self.y + sa * d
        cols = np.round((wx - self.planner.ox) / self.planner.res - 0.5).astype(np.int32)
        rows = np.round(self.planner.H - 1 - ((wy - self.planner.oy) / self.planner.res - 0.5)).astype(np.int32)
        inside = (rows >= 0) & (rows < self.planner.H) & (cols >= 0) & (cols < self.planner.W)
        hits = np.zeros_like(inside)
        hits[inside] = self.planner.occ[rows[inside], cols[inside]]
        hit_any = hits.any(axis=1)
        first_idx = np.argmax(hits, axis=1)
        ranges = np.where(hit_any, self._scan_ranges_grid[first_idx], np.inf).astype(np.float32)
        ranges = np.where(hit_any, ranges + self._scan_rng.normal(0.0, 0.01, size=ranges.shape).astype(np.float32), ranges)

        scan = LaserScan()
        scan.header.stamp = now
        scan.header.frame_id = "lidar_link"
        scan.angle_min = -math.pi
        scan.angle_max = math.pi - (2.0 * math.pi / len(self._scan_angles))
        scan.angle_increment = 2.0 * math.pi / len(self._scan_angles)
        scan.range_min = 0.05
        scan.range_max = 30.0
        scan.ranges = ranges.tolist()
        self.pub_scan.publish(scan)

    def sleep_and_emit(self, dur_s, pose_fn, record_trail=False):
        rate = rospy.Rate(1.0 / self.dt)
        steps = max(1, int(round(dur_s / self.dt)))
        for k in range(steps):
            if rospy.is_shutdown():
                return
            t = k * self.dt
            self.q = pose_fn(t, dur_s)
            self.emit(record_trail=record_trail)
            rate.sleep()

    def do_stand_up(self):
        def _up(t, d):
            p = t / d
            if p <= 0.25:
                s = quintic_scurve(p / 0.25)
                self.z = BASE_SPIKE_HEIGHT_M
                return (1.0 - s) * SIT_POSE_REV3 + s * z_to_vertical_tibia_joints(BASE_SPIKE_HEIGHT_M)
            s = quintic_scurve((p - 0.25) / 0.75)
            self.z = BASE_SPIKE_HEIGHT_M + s * (STAND_HEIGHT_M - BASE_SPIKE_HEIGHT_M)
            return z_to_vertical_tibia_joints(self.z)
        self.sleep_and_emit(2.6, _up)

    def do_sit_down(self):
        def _dn(t, d):
            p = t / d
            if p <= 0.75:
                s = quintic_scurve(p / 0.75)
                self.z = STAND_HEIGHT_M - s * (STAND_HEIGHT_M - BASE_SPIKE_HEIGHT_M)
                return z_to_vertical_tibia_joints(self.z)
            s = quintic_scurve((p - 0.75) / 0.25)
            self.z = BASE_SPIKE_HEIGHT_M
            return (1.0 - s) * z_to_vertical_tibia_joints(BASE_SPIKE_HEIGHT_M) + s * SIT_POSE_REV3
        self.sleep_and_emit(2.6, _dn)

    def follow_path(self, pts_xy):
        rate = rospy.Rate(1.0 / self.dt)
        idx = 1
        while idx < len(pts_xy) and not rospy.is_shutdown():
            tx, ty = pts_xy[idx]
            dx, dy = tx - self.x, ty - self.y
            dist = math.hypot(dx, dy)
            if dist < 0.08:
                idx += 1
                continue
            target_yaw = math.atan2(dy, dx)
            err = ((target_yaw - self.yaw + math.pi) % (2.0 * math.pi)) - math.pi
            max_dyaw = 1.6 * self.dt
            self.yaw += max(-max_dyaw, min(max_dyaw, err))
            step = min(dist, self.sim_speed * self.dt)
            if abs(err) < 0.6:
                self.x += math.cos(self.yaw) * step
                self.y += math.sin(self.yaw) * step
            self.z = STAND_HEIGHT_M
            self.cycle = (self.cycle + self.dt * 1.15) % 1.0
            vx = 1.0 if abs(err) < 0.6 else 0.0
            vt = max(-1.0, min(1.0, err * 1.5))
            self.q = bob_free_wave(vx, 0.0, vt, self.cycle)
            self.emit(record_trail=True)
            rate.sleep()

    def do_task(self, task_id: str, desc: str):
        self.set_status(desc)
        if task_id == "start_sit_stand":
            self.sleep_and_emit(1.6, lambda t, d: SIT_POSE_REV3.copy())
            self.do_stand_up()
            self.sleep_and_emit(0.6, lambda t, d: STAND_POSE_REV3.copy())
        elif task_id == "wave_right":
            fn, dur, _ = GESTURES["wave_right_hand"]
            self.sleep_and_emit(dur, fn)
        elif task_id == "sit_double_wave":
            self.do_sit_down()
            fn1, d1, _ = SEATED_GESTURES["sit_double_wave"]
            fn2, d2, _ = SEATED_GESTURES["sit_clap_happy"]
            self.sleep_and_emit(d1, fn1)
            self.sleep_and_emit(d2, fn2)
            self.do_stand_up()
        elif task_id == "salute_scan":
            fn, dur, _ = GESTURES["salute_right"]
            self.sleep_and_emit(dur, fn)
            # Smooth 360° SICK LiDAR scan rotation in place
            start_yaw = self.yaw
            rate = rospy.Rate(1.0 / self.dt)
            steps = int(round(3.6 / self.dt))
            for k in range(steps):
                if rospy.is_shutdown():
                    break
                p = quintic_scurve(k / float(steps))
                self.yaw = start_yaw + 2.0 * math.pi * p
                self.cycle = (self.cycle + self.dt * 1.0) % 1.0
                self.q = bob_free_wave(0.0, 0.0, 1.0, self.cycle)
                self.emit()
                rate.sleep()
        elif task_id == "return_sit":
            self.do_sit_down()
            self.sleep_and_emit(2.4, lambda t, d: SIT_POSE_REV3.copy())

    def run(self):
        rospy.sleep(1.5)
        while not rospy.is_shutdown():
            self.pub_path.publish(self.full_path_msg)
            self.pub_markers.publish(self.markers_msg)
            self.do_task(MISSION_WAYPOINTS[0][3], MISSION_WAYPOINTS[0][4])
            for i in range(len(self.legs_paths)):
                if rospy.is_shutdown():
                    break
                next_wp = MISSION_WAYPOINTS[i + 1]
                self.set_status("NAVIGATING A* -> %s (%.1fm, %.1fm)" % (next_wp[0], next_wp[1], next_wp[2]))
                self.follow_path(self.legs_paths[i])
                self.do_task(next_wp[3], next_wp[4])
            if not self.loop_mission:
                self.set_status("MISSION COMPLETE — All waypoints & gestures finished safely!")
                rospy.spin()
                break


if __name__ == "__main__":
    try:
        AutonomousHexapodMission().run()
    except rospy.ROSInterruptException:
        pass
