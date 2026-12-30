#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 Naman Harshwal (ETHICAL ROBOTICS)
# SPDX-License-Identifier: LicenseRef-Proprietary-All-Rights-Reserved
"""
Pure-Python OctoMap Binary Tree (.bt) Decoder (zero external C++ deps!).
Decodes exact occupied voxel centers (x, y, z) from any standard OcTree .bt file.
"""

import numpy as np


def decode_octomap_bt(path: str, max_points: int = 0):
    """Return (points_Nx3_float32, resolution_m)."""
    with open(path, "rb") as f:
        raw = f.read()
    idx = raw.index(b"\ndata\n")
    header = raw[:idx].decode("ascii", errors="ignore")
    data = raw[idx + 6 :]
    res = 0.05
    for line in header.splitlines():
        if line.startswith("res "):
            res = float(line.split()[1])

    depth = 16
    origin = 1 << (depth - 1)  # 32768
    pts = []
    if len(data) < 2:
        return np.zeros((0, 3), dtype=np.float32), res

    # Standard OctoMap root key starts at (0, 0, 0), subtracting origin (32768)
    stack = [(0, 0, 0, 0, 0, data[0] | (data[1] << 8))]
    pos = 2
    while stack:
        lvl, kx, ky, kz, ci, bits = stack[-1]
        if ci == 8:
            stack.pop()
            continue
        stack[-1] = (lvl, kx, ky, kz, ci + 1, bits)
        state = (bits >> (2 * ci)) & 3
        if state == 0:
            continue
        half = 1 << (depth - 1 - lvl)
        cx = kx + (half if (ci & 1) else 0)
        cy = ky + (half if (ci & 2) else 0)
        cz = kz + (half if (ci & 4) else 0)
        if state == 2:
            wx = (cx - origin + half * 0.5) * res
            wy = (cy - origin + half * 0.5) * res
            wz = (cz - origin + half * 0.5) * res
            pts.append((wx, wy, wz))
        elif state == 3:
            if pos + 2 > len(data):
                break
            nbits = data[pos] | (data[pos + 1] << 8)
            pos += 2
            stack.append((lvl + 1, cx, cy, cz, 0, nbits))

    arr = np.array(pts, dtype=np.float32)
    if max_points > 0 and len(arr) > max_points:
        rng = np.random.default_rng(42)
        idx = np.sort(rng.choice(len(arr), size=max_points, replace=False))
        arr = arr[idx]
    return arr, res


def load_pgm(path: str) -> np.ndarray:
    """Zero-dependency binary (P5) or ASCII (P2) PGM image loader -> uint8 HxW array."""
    with open(path, "rb") as f:
        tokens = []
        while len(tokens) < 4:
            line = f.readline()
            if not line:
                break
            stripped = line.split(b"#", 1)[0].strip()
            if stripped:
                tokens.extend(stripped.split())
        magic, w, h, maxval = tokens[0], int(tokens[1]), int(tokens[2]), int(tokens[3])
        if magic == b"P5":
            dtype = np.uint8 if maxval < 256 else ">u2"
            data = np.frombuffer(f.read(), dtype=dtype)
            img = data[: w * h].reshape((h, w))
            if maxval >= 256:
                img = (img.astype(np.float32) * (255.0 / maxval)).astype(np.uint8)
            return img.astype(np.uint8)
        elif magic == b"P2":
            vals = np.fromstring(f.read().decode("ascii", errors="ignore"), sep=" ", dtype=np.int32)
            return np.clip(vals[: w * h] * (255.0 / max(1, maxval)), 0, 255).astype(np.uint8).reshape((h, w))
        else:
            raise ValueError(f"Unsupported PGM format {magic!r} in {path}")


if __name__ == "__main__":
    import sys
    p = sys.argv[1]
    pts, res = decode_octomap_bt(p)
    print(f"{p}: {len(pts)} points @ {res} m")
    if len(pts):
        print(f"  X=[{pts[:,0].min():.2f}, {pts[:,0].max():.2f}] "
              f"Y=[{pts[:,1].min():.2f}, {pts[:,1].max():.2f}] "
              f"Z=[{pts[:,2].min():.2f}, {pts[:,2].max():.2f}]")
