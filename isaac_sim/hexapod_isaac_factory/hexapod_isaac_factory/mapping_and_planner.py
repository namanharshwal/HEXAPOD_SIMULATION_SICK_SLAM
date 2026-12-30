#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
Live 3D Voxel Point Cloud Accumulator, 2D Occupancy Grid Mapper, Inflated A* Planner,
and ROS-Compatible Map (.pgm/.yaml) + Color Point Cloud (.ply) Exporter.
Pure Python + NumPy (zero extra dependencies!).
"""

from __future__ import annotations

import heapq
import math
from pathlib import Path
import numpy as np


def height_to_rgb(z_arr: np.ndarray, zmin: float = 0.05, zmax: float = 3.6) -> np.ndarray:
    """Vibrant cyan (floor) -> emerald (racks/conveyors) -> amber/magenta (ceiling) RGB [0..1]."""
    t = np.clip((z_arr - zmin) / max(1e-4, zmax - zmin), 0.0, 1.0)
    r = np.clip(1.9 * t - 0.35, 0.0, 1.0)
    g = np.clip(1.0 - np.abs(2.0 * t - 1.0) * 0.85, 0.0, 1.0)
    b = np.clip(1.0 - 1.55 * t, 0.0, 1.0)
    return np.stack([r, g, b], axis=1).astype(np.float32)


def _dilate_numpy(mask: np.ndarray, iterations: int) -> np.ndarray:
    out = mask.astype(bool).copy()
    for _ in range(iterations):
        p = np.pad(out, 1, mode="constant", constant_values=False)
        out = (
            p[:-2, :-2] | p[:-2, 1:-1] | p[:-2, 2:]
            | p[1:-1, :-2] | p[1:-1, 1:-1] | p[1:-1, 2:]
            | p[2:, :-2] | p[2:, 1:-1] | p[2:, 2:]
        )
    return out


class LiveFactoryMapper:
    def __init__(
        self,
        xmin: float = -4.5,
        xmax: float = 16.5,
        ymin: float = -8.5,
        ymax: float = 8.5,
        res_2d: float = 0.10,
        voxel_3d: float = 0.12,
        max_display_pts: int = 32000,
    ):
        self.xmin, self.xmax = float(xmin), float(xmax)
        self.ymin, self.ymax = float(ymin), float(ymax)
        self.res = float(res_2d)
        self.voxel = float(voxel_3d)
        self.max_display_pts = int(max_display_pts)

        self.W = int(round((self.xmax - self.xmin) / self.res))
        self.H = int(round((self.ymax - self.ymin) / self.res))
        # -1 unknown, 0 free, 100 occupied
        self.occ_grid = np.full((self.H, self.W), -1, dtype=np.int8)
        self.hit_counts = np.zeros((self.H, self.W), dtype=np.int32)
        self.free_counts = np.zeros((self.H, self.W), dtype=np.int32)

        # Voxel-hashed 3D global point cloud (dict[(ix,iy,iz)] -> (x,y,z))
        self.voxels: dict[tuple[int, int, int], tuple[float, float, float]] = {}
        self.dirty = False

    def w2rc(self, x: float, y: float) -> tuple[int, int]:
        c = int(round((x - self.xmin) / self.res - 0.5))
        r = int(round(self.H - 1 - ((y - self.ymin) / self.res - 0.5)))
        return max(0, min(self.H - 1, r)), max(0, min(self.W - 1, c))

    def rc2w(self, r: int, c: int) -> tuple[float, float]:
        x = self.xmin + (c + 0.5) * self.res
        y = self.ymin + (self.H - 1 - r + 0.5) * self.res
        return x, y

    def integrate_scan(self, pts_world: np.ndarray, sensor_xy: tuple[float, float]):
        """Accumulate world-frame 3D MultiScan hits into both 3D voxel map & 2D OccupancyGrid."""
        if pts_world is None or len(pts_world) == 0:
            return
        pts = np.asarray(pts_world, dtype=np.float32).reshape(-1, 3)
        finite = np.isfinite(pts).all(axis=1)
        pts = pts[finite]
        if len(pts) == 0:
            return
        # Filter to factory interior bounds + clean floor-to-ceiling slice
        in_box = (
            (pts[:, 0] >= self.xmin) & (pts[:, 0] <= self.xmax)
            & (pts[:, 1] >= self.ymin) & (pts[:, 1] <= self.ymax)
            & (pts[:, 2] >= 0.04) & (pts[:, 2] <= 4.35)
        )
        pts = pts[in_box]
        if len(pts) == 0:
            return

        # Drop self-returns right around the robot chassis
        sx, sy = sensor_xy
        d2 = (pts[:, 0] - sx) ** 2 + (pts[:, 1] - sy) ** 2
        pts = pts[d2 > 0.42 * 0.42]
        if len(pts) == 0:
            return

        # 1. Insert into 3D voxel hash (subsample for speed if huge scan)
        if len(pts) > 2800:
            pts_3d = pts[:: max(1, len(pts) // 2800)]
        else:
            pts_3d = pts
        keys = np.floor(pts_3d / self.voxel).astype(np.int32)
        for k, p in zip(keys, pts_3d):
            kt = (int(k[0]), int(k[1]), int(k[2]))
            if kt not in self.voxels:
                self.voxels[kt] = (float(p[0]), float(p[1]), float(p[2]))
                self.dirty = True

        # 2. Update 2D OccupancyGrid using clean obstacle band (0.25 m .. 2.20 m)
        band = (pts[:, 2] >= 0.25) & (pts[:, 2] <= 2.20)
        obs = pts[band]
        if len(obs) > 0:
            sr, sc = self.w2rc(sx, sy)
            obs_sub = obs[:: max(1, len(obs) // 360)]
            for ox, oy in obs_sub[:, :2]:
                hr, hc = self.w2rc(float(ox), float(oy))
                steps = max(2, int(max(abs(hr - sr), abs(hc - sc))))
                rs = np.linspace(sr, hr, steps, endpoint=False).astype(np.int32)
                cs = np.linspace(sc, hc, steps, endpoint=False).astype(np.int32)
                self.free_counts[rs, cs] += 1
            oc = np.clip(np.round((obs[:, 0] - self.xmin) / self.res - 0.5).astype(np.int32), 0, self.W - 1)
            orw = np.clip(np.round(self.H - 1 - ((obs[:, 1] - self.ymin) / self.res - 0.5)).astype(np.int32), 0, self.H - 1)
            np.add.at(self.hit_counts, (orw, oc), 1)

            occ_mask = self.hit_counts >= 1
            free_mask = (self.free_counts >= 1) & (~occ_mask)
            self.occ_grid[free_mask] = 0
            self.occ_grid[occ_mask] = 100

    def get_display_cloud(self, z_min: float = 0.22, z_max: float = 3.55) -> tuple[np.ndarray, np.ndarray]:
        if not self.voxels:
            return np.zeros((0, 3), dtype=np.float32), np.zeros((0, 3), dtype=np.float32)
        arr = np.array(list(self.voxels.values()), dtype=np.float32)
        keep = (arr[:, 2] >= z_min) & (arr[:, 2] <= z_max)
        arr = arr[keep]
        if len(arr) == 0:
            return np.zeros((0, 3), dtype=np.float32), np.zeros((0, 3), dtype=np.float32)
        if len(arr) > self.max_display_pts:
            step = max(1, len(arr) // self.max_display_pts)
            arr = arr[::step][: self.max_display_pts]
        cols = height_to_rgb(arr[:, 2], zmin=z_min, zmax=z_max)
        return arr, cols

    def coverage_pct(self) -> float:
        known = int(np.sum(self.occ_grid >= 0))
        interior_cells = max(1.0, ((self.xmax - self.xmin - 1.0) * (self.ymax - self.ymin - 1.0)) / (self.res * self.res))
        return min(100.0, 100.0 * known / interior_cells)

    def plan_astar(self, start_xy, goal_xy, inflate_m: float = 0.58, step_stride: int = 3):
        occ = self.occ_grid == 100
        rad = max(1, int(round(inflate_m / self.res)))
        blocked = _dilate_numpy(occ, rad)
        sr, sc = self.w2rc(*start_xy)
        gr, gc = self.w2rc(*goal_xy)
        pq = [(0.0, 0.0, (sr, sc))]
        came = {}
        gs = {(sr, sc): 0.0}
        nbrs = [
            (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
            (-1, -1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (1, 1, 1.414),
        ]
        found = None
        while pq:
            _, g, cur = heapq.heappop(pq)
            if cur == (gr, gc):
                found = cur
                break
            if g > gs.get(cur, 1e18):
                continue
            for dr, dc, c_step in nbrs:
                nr, nc = cur[0] + dr, cur[1] + dc
                if 0 <= nr < self.H and 0 <= nc < self.W:
                    if blocked[nr, nc] and (nr, nc) != (gr, gc) and (nr, nc) != (sr, sc):
                        continue
                    # Prefer free mapped cells over unknown slightly
                    extra = 0.25 if self.occ_grid[nr, nc] == -1 else 0.0
                    ng = g + c_step + extra
                    if ng < gs.get((nr, nc), 1e18):
                        gs[(nr, nc)] = ng
                        came[(nr, nc)] = cur
                        heapq.heappush(pq, (ng + math.hypot(nr - gr, nc - gc), ng, (nr, nc)))
        if found is None:
            return [start_xy, goal_xy]
        pts = []
        n = found
        while n is not None:
            pts.append(self.rc2w(*n))
            n = came.get(n)
        pts.reverse()
        out = pts[::step_stride]
        if out[-1] != pts[-1]:
            out.append(pts[-1])
        return out

    def save_map_and_cloud(self, out_dir: str | Path):
        out = Path(out_dir)
        out.mkdir(parents=True, exist_ok=True)
        # 1. ROS-standard PGM + YAML
        pgm = np.full((self.H, self.W), 205, dtype=np.uint8)
        pgm[self.occ_grid == 0] = 254
        pgm[self.occ_grid == 100] = 0
        pgm_path = out / "factory_map.pgm"
        with open(pgm_path, "wb") as f:
            f.write(f"P5\n{self.W} {self.H}\n255\n".encode("ascii"))
            f.write(pgm.tobytes())

        yaml_path = out / "factory_map.yaml"
        yaml_path.write_text(
            "image: factory_map.pgm\n"
            f"resolution: {self.res:.3f}\n"
            f"origin: [{self.xmin:.3f}, {self.ymin:.3f}, 0.0]\n"
            "negate: 0\n"
            "occupied_thresh: 0.65\n"
            "free_thresh: 0.196\n"
        )

        # 2. Height-colored 3D PLY point cloud
        pts, cols = self.get_display_cloud()
        ply_path = out / "factory_pointcloud_3d.ply"
        if len(pts) > 0:
            rgb_u8 = np.clip(cols * 255.0, 0, 255).astype(np.uint8)
            with open(ply_path, "w") as f:
                f.write("ply\nformat ascii 1.0\n")
                f.write(f"element vertex {len(pts)}\n")
                f.write("property float x\nproperty float y\nproperty float z\n")
                f.write("property uchar red\nproperty uchar green\nproperty uchar blue\n")
                f.write("end_header\n")
                for (x, y, z), (r, g, b) in zip(pts, rgb_u8):
                    f.write(f"{x:.3f} {y:.3f} {z:.3f} {int(r)} {int(g)} {int(b)}\n")
        return pgm_path, yaml_path, ply_path
