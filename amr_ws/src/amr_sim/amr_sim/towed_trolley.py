"""A towed trolley as the rear lidar sees it, SIM ONLY (rear lidar in the simulator, 2026-12-22). Pure.

The study file (profiles/rear/rear_scan_fields.json) gives each trolley type's wheels at a hitch angle of
0; only wheels cut the scan plane. The hitch angle follows the vehicle's TRUE motion, so amr_base.rear_fields
has to find it from odometry as on the floor.
"""

from __future__ import annotations

import math

import numpy as np


class TowedTrolley:
    def __init__(self, doc: dict, kind: str) -> None:
        types = doc["trolley_1_reference"]["types"]
        if kind not in types:
            raise ValueError(f"trolley type {kind!r}: one of {', '.join(sorted(types))}")
        hook = doc["case_selection"]["hook_geometry"]
        self.pivot = hook["pivot_agv_xy_mm"][0] / 1000.0
        self.stop = math.radians(hook["mechanical_limit_deg"])
        self.wheels, fixed = [], []  # (x, y, radius) from the pivot, trolley frame, metres
        for w in types[kind]["wheels_agv_frame"]:
            if w["shape"] == "circle":
                (x, y), r = w["centre_xy_mm"], w["radius_mm"]
            else:
                pts = np.asarray(w["corners_xy_mm"], dtype=float)
                (x, y), r = pts.mean(axis=0), float(np.ptp(pts, axis=0).max()) / 2
                fixed.append(self.pivot - x / 1000.0)
            self.wheels.append((x / 1000.0 - self.pivot, y / 1000.0, r / 1000.0))
        self.length = sum(fixed) / len(fixed)
        self.phi = 0.0  # AGV heading minus trolley heading, rad

    def move(self, dt: float, v: float, w: float) -> None:
        pull = v * math.sin(self.phi) + self.pivot * w * math.cos(self.phi)
        self.phi = min(max(self.phi + dt * (w - pull / self.length), -self.stop), self.stop)

    def ranges(self, angles, laser_x: float, laser_y: float, laser_yaw: float):
        """Range per beam to the nearest wheel (inf: none). `angles` in the laser frame."""
        c, s = math.cos(-self.phi), math.sin(-self.phi)
        a = np.asarray(angles) + laser_yaw
        ca, sa = np.cos(a), np.sin(a)
        out = np.full(len(a), np.inf)
        for wx, wy, r in self.wheels:
            dx = self.pivot + c * wx - s * wy - laser_x
            dy = s * wx + c * wy - laser_y
            along, off = dx * ca + dy * sa, dx * sa - dy * ca
            hit = (np.abs(off) < r) & (along > 0.0)
            out[hit] = np.minimum(out[hit], along[hit] - np.sqrt(r * r - off[hit] ** 2))
        return out
