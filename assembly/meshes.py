"""Triangle meshes for the parts that primitives cannot show well.

Each function returns (points Nx3, triangles Mx3) in the part's own frame.
"""
from __future__ import annotations

import math

import numpy as np


def _prism(outline_xy: np.ndarray, z0: float, z1: float):
    """Extrude a convex-ish closed outline (counter-clockwise) between z0 and z1, with caps."""
    n = len(outline_xy)
    bottom = np.column_stack([outline_xy, np.full(n, z0)])
    top = np.column_stack([outline_xy, np.full(n, z1)])
    pts = np.vstack([bottom, top, [[*outline_xy.mean(0), z0]], [[*outline_xy.mean(0), z1]]])
    cb, ct = 2 * n, 2 * n + 1
    tris = []
    for i in range(n):
        j = (i + 1) % n
        tris += [(i, j, n + j), (i, n + j, n + i)]          # side
        tris += [(cb, j, i), (ct, n + i, n + j)]             # caps
    return pts, np.array(tris)


def rounded_rect(half_x: float, half_y: float, r: float, z0: float, z1: float, seg=8):
    pts = []
    for cx, cy, a0 in [(half_x - r, half_y - r, 0), (-half_x + r, half_y - r, 90),
                       (-half_x + r, -half_y + r, 180), (half_x - r, -half_y + r, 270)]:
        for k in range(seg + 1):
            a = math.radians(a0 + 90 * k / seg)
            pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return _prism(np.array(pts), z0, z1)


def _revolve_y(profile, n=72):
    """Revolve a closed (r, y) profile about the y axis. Returns points, triangles."""
    m = len(profile)
    pts = []
    for k in range(n):
        a = 2 * math.pi * k / n
        for r, y in profile:
            pts.append((r * math.cos(a), y, r * math.sin(a)))
    tris = []
    for k in range(n):
        k2 = (k + 1) % n
        for i in range(m):
            i2 = (i + 1) % m
            a, b, c, d = k * m + i, k * m + i2, k2 * m + i2, k2 * m + i
            tris += [(a, b, c), (a, c, d)]
    return np.array(pts), np.array(tris)


def tyre(r_out: float, half_w: float, r_in: float, lugs=24, n=96):
    """Rubber tyre with a lug tread. Axle along y. The outer radius steps between lugs."""
    pts, tris = [], []
    # Ring outline at angle a: inner radius, then shoulders and tread.
    def section(a):
        lug = (math.floor(a / (2 * math.pi) * lugs * 2) % 2) == 0
        ro = r_out if lug else r_out - 0.0018
        sh = r_out - 0.004
        return [(r_in, -half_w), (sh, -half_w), (ro, -half_w * 0.82), (ro, half_w * 0.82),
                (sh, half_w), (r_in, half_w)]
    m = 6
    for k in range(n):
        a = 2 * math.pi * (k + 0.5) / n
        for r, y in section(a):
            pts.append((r * math.cos(a), y, r * math.sin(a)))
    for k in range(n):
        k2 = (k + 1) % n
        for i in range(m):
            i2 = (i + 1) % m
            a, b, c, d = k * m + i, k * m + i2, k2 * m + i2, k2 * m + i
            tris += [(a, b, c), (a, c, d)]
    return np.array(pts), np.array(tris)


def hub(r: float, half_w: float, spokes=6):
    """Yellow plastic hub: rim, centre boss with the D-hole, and spokes. Axle along y."""
    rim = _revolve_y([(r - 0.0025, -half_w), (r, -half_w), (r, half_w), (r - 0.0025, half_w)], n=72)
    boss = _revolve_y([(0.0029, -half_w * 0.9), (0.0065, -half_w * 0.9),
                       (0.0065, half_w * 0.9), (0.0029, half_w * 0.9)], n=36)
    parts = [rim, boss]
    for s in range(spokes):
        a = 2 * math.pi * s / spokes
        # A flat spoke from the boss to the rim, 3 mm thick, at the outer face (y > 0).
        L0, L1, w2 = 0.006, r - 0.002, 0.0028
        c, sn = math.cos(a), math.sin(a)
        corners = []
        for L, sgn in [(L0, -1), (L1, -1), (L1, 1), (L0, 1)]:
            corners.append((L * c - sgn * w2 * sn, L * sn + sgn * w2 * c))
        p, t = _prism(np.array(corners), 0.0, 1.0)
        # _prism extrudes along z; map (x, y, z) -> (x, y-ish thickness, z) with axle along y.
        q = np.column_stack([p[:, 0], half_w * 0.15 + p[:, 2] * half_w * 0.5, p[:, 1]])
        parts.append((q, t))
    return merge(parts)


def merge(parts):
    pts, tris, off = [], [], 0
    for p, t in parts:
        pts.append(p)
        tris.append(t + off)
        off += len(p)
    return np.vstack(pts), np.vstack(tris)


def face_normals_flat(points, tris):
    """Per face-vertex normals (flat shading) for USD 'faceVarying' normals."""
    a, b, c = points[tris[:, 0]], points[tris[:, 1]], points[tris[:, 2]]
    n = np.cross(b - a, c - a)
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    return np.repeat(n, 3, axis=0)


def vertex_normals_smooth(points, tris):
    n = np.zeros_like(points)
    a, b, c = points[tris[:, 0]], points[tris[:, 1]], points[tris[:, 2]]
    fn = np.cross(b - a, c - a)
    for k in range(3):
        np.add.at(n, tris[:, k], fn)
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-12)
    return n
