"""The rear software monitoring fields (rear-lidar-brief, 2026-12-22). Pure and clock-fed: no ROS.

NOT a safety function: SICK does not intend the data output for safety use. Nothing here permits
motion, and every kind of missing, stale or incomplete data reads occupied.

  Fields         the per-beam radii of config/rear_scan_fields.json (the study's reference shape)
  HitchEstimate  bounds on the AGV-to-trolley-1 angle from the wheel odometry; no sensor exists
  RearFields     picks straight or turning, evaluates each scan, debounces, says stale

Angles. ROS (the driver): 0 = scanner front = AGV straight back, counterclockwise. SICK device angle =
ROS + 90. AGV frame angle = SICK + 90 = ROS + 180. Beams are mapped by ANGLE, never by index.
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass

import numpy as np

TURNING, STRAIGHT = 1, 2  # RearFieldState.CASE_*
CASE_NAMES = {TURNING: "turning", STRAIGHT: "straight"}
SCHEMA = "evoty.rear_scan_fields"
STRAIGHT_CHOICES = ("straight_trimmed", "straight")
MOVING_MPS, MOVING_RADPS = 0.02, 0.05
ODOM_GAP_S = 0.25  # wheel motion may have been missed: the angle is unknown again


@dataclass(frozen=True)
class Params:
    straight_name: str = "straight_trimmed"
    leave_deg: float = 4.0  # the study's hard limit is 5.0; earlier covers angle error and delay
    min_beams: int = 5
    on_scans: int = 2
    off_s: float = 0.5
    stale_s: float = 0.15
    stop_reset_s: float = 5.0  # standing this long, a trolley may have been hitched or moved by hand

    @classmethod
    def from_profile(cls, c) -> Params:
        return cls(c.REAR_FIELD_STRAIGHT, c.REAR_FIELD_LEAVE_DEG, c.REAR_FIELD_MIN_BEAMS,
                   c.REAR_FIELD_ON_SCANS, c.REAR_FIELD_OFF_S, c.REAR_FIELD_STALE_S,
                   c.REAR_HITCH_RESET_STOP_S)


class Fields:
    """The study file, checked. radius(case, sick_deg) is the field's reach along each beam."""

    def __init__(self, d: dict, straight_name: str = "straight_trimmed") -> None:
        if d.get("schema") != SCHEMA or d["units"]["length"] != "mm" or d["units"]["angle"] != "deg":
            raise ValueError(f"not a {SCHEMA} file in mm and deg")
        sc = d["scanner"]
        self.step = float(sc["beam_step_deg"])
        self.first_deg, self.last_deg = (float(x) for x in sc["usable_sick_angle_deg"])
        first, last = sc["usable_beam_index"]
        pools = {**d["fields"], **d["optional_fields"]}
        self._mm = {}
        for case, name in ((TURNING, "turning"), (STRAIGHT, straight_name)):
            r = pools[name]["radius_mm_by_beam"]
            v = np.asarray(r["values"], dtype=float)
            if (r["first_beam_index"], r["last_beam_index"], len(v)) != (first, last, last - first + 1):
                raise ValueError(f"field {name}: its beams are not the usable beams {first}..{last}")
            if not (np.isfinite(v).all() and (v > 0).all()):
                raise ValueError(f"field {name}: a radius is not a positive number")
            self._mm[case] = v
        sel, hook = d["case_selection"], d["case_selection"]["hook_geometry"]
        self.enter_deg = float(sel["thresholds_deg"]["enter_straight_at_or_below"])
        self.hard_leave_deg = float(sel["thresholds_deg"]["leave_straight_no_later_than"])
        self.pivot_x_m = hook["pivot_agv_xy_mm"][0] / 1000.0
        self.limit_rad = math.radians(hook["mechanical_limit_deg"])
        # Pivot to the fixed rear wheels, the shortest and longest trolley type.
        lengths = []
        for t in d["trolley_1_reference"]["types"].values():
            for w in t["wheels_agv_frame"]:
                if w["kind"].startswith("fixed"):
                    xs = [p[0] for p in w["corners_xy_mm"]]
                    lengths.append(self.pivot_x_m - sum(xs) / len(xs) / 1000.0)
        self.trolley_m = (min(lengths), max(lengths))

    @classmethod
    def load(cls, path: str, straight_name: str = "straight_trimmed") -> Fields:
        with open(path, encoding="utf-8") as fh:
            return cls(json.load(fh), straight_name)

    def radius_m(self, case: int, sick_deg):
        i = np.rint((np.asarray(sick_deg) - self.first_deg) / self.step).astype(int)
        v = self._mm[case]
        return v[np.clip(i, 0, len(v) - 1)] / 1000.0


class HitchEstimate:
    """Bounds [lo, hi] on phi1 = AGV heading minus trolley 1 heading (rad, positive = left turn).

    The trolley is a single-axle trailer: its fixed wheels do not slip sideways, so
        d phi = w - (v sin phi + a w cos phi) / L      a = pivot ahead of the axle, L = pivot to wheels
    Two paths of this equation never cross, so carrying the two ends with the worst L keeps every
    possible angle between them. Unknown = the full mechanical range; driving forward narrows it by
    itself (e-fold per trolley length), reversing widens it. Fitted or not does not matter: with no
    trolley the result is only cautious."""

    def __init__(self, fields: Fields, stop_reset_s: float) -> None:
        self.a, (self.l_min, self.l_max), self.limit = fields.pivot_x_m, fields.trolley_m, fields.limit_rad
        self.stop_reset_s = stop_reset_s
        self._t = self._still_t = None
        self.v = self.w = 0.0
        self.reset()

    def reset(self) -> None:
        self.lo, self.hi = -self.limit, self.limit

    @property
    def moving(self) -> bool:
        return abs(self.v) > MOVING_MPS or abs(self.w) > MOVING_RADPS

    def worst_deg(self) -> float:
        return math.degrees(max(abs(self.lo), abs(self.hi)))

    def _rate(self, phi: float, pick) -> float:
        lat = self.v * math.sin(phi) + self.a * self.w * math.cos(phi)
        return pick(self.w - lat / self.l_min, self.w - lat / self.l_max)

    def odom(self, now: float, v: float, w: float) -> None:
        dt = None if self._t is None else now - self._t
        self._t = now
        if not (math.isfinite(v) and math.isfinite(w)):
            self.v = self.w = 0.0
            self.reset()
            return
        self.v, self.w = v, w
        if dt is None or not 0.0 <= dt <= ODOM_GAP_S:
            self.reset()
            return
        if self.moving:
            self._still_t = None
        else:
            self._still_t = now if self._still_t is None else self._still_t
            if now - self._still_t >= self.stop_reset_s:
                self.reset()
                return
        lo = self.lo + dt * self._rate(self.lo, min)
        hi = self.hi + dt * self._rate(self.hi, max)
        self.lo = min(max(lo, -self.limit), self.limit)
        self.hi = min(max(hi, -self.limit), self.limit)

    def tick(self, now: float) -> None:
        """Odometry gone silent: the angle is unknown, and nothing says it moves."""
        if self._t is None or now - self._t > ODOM_GAP_S:
            self.v = self.w = 0.0
            self.reset()


@dataclass(frozen=True)
class Reading:
    case: int
    occupied: bool
    data_ok: bool
    warning: bool
    beams: int
    nearest_m: float
    nearest_agv_deg: float
    detail: str


def longest_run(hit) -> tuple[int, int]:
    """(start, length) of the longest run of True."""
    edges = np.flatnonzero(np.diff(np.concatenate(([False], hit, [False])).astype(np.int8)))
    if not len(edges):
        return 0, 0
    starts, lengths = edges[::2], edges[1::2] - edges[::2]
    k = int(np.argmax(lengths))
    return int(starts[k]), int(lengths[k])


class RearFields:
    def __init__(self, fields: Fields, p: Params) -> None:
        if not fields.enter_deg < p.leave_deg <= fields.hard_leave_deg:
            raise ValueError(f"leave angle {p.leave_deg} deg: must be above {fields.enter_deg} and at most "
                             f"{fields.hard_leave_deg} (the study's limits)")
        self.f, self.p = fields, p
        self.hitch = HitchEstimate(fields, p.stop_reset_s)
        self.case = TURNING
        self._scan_t = None
        self._bad = "no scan yet"
        self._hits = 0
        self._hit_t = None
        self._occupied = True
        self._seen = False  # occupied by beams, not by missing data: what the operator is told
        self._run = (0, math.nan, math.nan)
        self._grid_key = self._grid = None

    def odom(self, now: float, v: float, w: float) -> None:
        self.hitch.odom(now, v, w)
        self._select()

    def _select(self) -> None:
        worst = self.hitch.worst_deg()
        if worst <= self.f.enter_deg:
            case = STRAIGHT
        elif worst >= self.p.leave_deg:
            case = TURNING
        else:
            case = self.case
        if case != self.case:
            self.case, self._hits = case, 0

    def _beams(self, n: int, angle_min: float, inc: float):
        """Which beams are usable, their SICK angles and radii; kept while the scan layout stays."""
        key = (n, angle_min, inc)
        if key != self._grid_key:
            sick = np.degrees(angle_min + np.arange(n) * inc) + 90.0
            half = self.f.step / 2 + 1e-3
            idx = np.flatnonzero((sick >= self.f.first_deg - half) & (sick <= self.f.last_deg + half))
            use = sick[idx]
            whole = (len(use) > 1 and abs(math.degrees(inc) - self.f.step) < 1e-3
                     and use[0] <= self.f.first_deg + half and use[-1] >= self.f.last_deg - half)
            radii = {c: self.f.radius_m(c, use) for c in CASE_NAMES}
            self._grid_key, self._grid = key, (idx, use, radii, whole)
        return self._grid

    def scan(self, now: float, ranges, angle_min: float, inc: float, range_min: float) -> None:
        r = np.asarray(ranges, dtype=float)
        idx, sick, radii, whole = self._beams(len(r), angle_min, inc)
        self._scan_t = now
        if not whole:
            self._bad = "the scan does not cover the field's angles"
            return
        self._bad = ""
        d = r[idx]
        # A beam with no valid distance is never clear; inf is a valid "nothing there".
        invalid = np.isnan(d) | (d < range_min)
        start, n = longest_run(invalid | (d < radii[self.case]))
        self._run = (0, math.nan, math.nan)
        if n:
            part = np.where(invalid[start:start + n], np.inf, d[start:start + n])
            k = int(np.argmin(part))
            near = float(part[k])
            self._run = (n, near if math.isfinite(near) else math.nan, float(sick[start + k]) + 90.0)
        if n >= self.p.min_beams:
            self._hits += 1
            self._hit_t = now
            if self._hits >= self.p.on_scans:
                self._occupied = self._seen = True
        else:
            self._hits = 0
            if self._hit_t is None or now - self._hit_t >= self.p.off_s:
                self._occupied = self._seen = False

    def read(self, now: float, auto: bool) -> Reading:
        self.hitch.tick(now)
        self._select()
        detail = self._bad
        if self._scan_t is not None and now - self._scan_t > self.p.stale_s:
            detail = "no scan for longer than rear.field_stale_s"
        if detail:
            # Coming back from a data loss needs the full clear time, as after a detection.
            self._occupied, self._seen, self._hits, self._hit_t = True, False, 0, now
            return Reading(self.case, True, False, False, 0, math.nan, math.nan, detail)
        n, near, deg = self._run
        return Reading(self.case, self._occupied, True, self._seen and auto and self.hitch.moving,
                       n, near, deg, "")
